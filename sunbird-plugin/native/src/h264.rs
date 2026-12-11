//! The streams' H.264 as Phoenix gives it to NVIDIA's parser (see [`crate::nvdec`]), decoded here with Cisco's
//! OpenH264, which Phoenix downloads for itself, so the picture can be read when Phoenix decodes it on the graphics
//! card only.
//!
//! Each stream keeps what came since its last key frame, so that decoding can begin at once when the app asks rather
//! than at the next key frame, which a stream may send rarely.

use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use crate::frame::Nv12;

/// `cudaVideoCodec_H264`.
pub const CODEC_H264: u32 = 4;
/// What one stream keeps since its key frame, at most; past it, it waits for the next.
const MOST_KEPT: usize = 48 << 20;
/// How long a stream's rate is measured over, and how long it counts as shown after its last frame.
const RATE_OVER: Duration = Duration::from_secs(2);

/// The NAL unit types in an Annex B packet.
pub fn nal_types(data: &[u8]) -> impl Iterator<Item = u8> + '_ {
    nal_units(data).filter_map(|n| n.first().map(|b| b & 0x1f))
}

/// The NAL units of an Annex B packet, without their start codes.
pub fn nal_units(data: &[u8]) -> impl Iterator<Item = &[u8]> + '_ {
    let mut at = start_after(data, 0);
    std::iter::from_fn(move || {
        let start = at?;
        let next = start_after(data, start);
        // The unit ends where the next start code begins (with its leading zero, if it has four bytes).
        let end = next.map_or(data.len(), |n| {
            let e = n - 3;
            if e > start && data[e - 1] == 0 { e - 1 } else { e }
        });
        at = next;
        Some(&data[start..end])
    })
}

/// Where the unit after the first start code at or after `from` begins.
fn start_after(data: &[u8], from: usize) -> Option<usize> {
    memchr::memmem::find(data.get(from..)?, &[0, 0, 1]).map(|p| from + p + 3)
}

const IDR: u8 = 5;
const SPS: u8 = 7;
const PPS: u8 = 8;

/// One stream, by NVIDIA parser.
#[derive(Default)]
pub struct Stream {
    pub codec: Option<u32>,
    /// The last sequence and picture parameter sets, with start codes, for a key frame that comes without them.
    headers: Vec<u8>,
    /// Packets since the last key frame, the first of them with the headers.
    pub kept: Vec<Vec<u8>>,
    kept_bytes: usize,
    /// When packets came, and their sizes, over [`RATE_OVER`].
    recent: VecDeque<(Instant, usize)>,
    pub packets: u64,
}

impl Stream {
    /// A stream whose parser was made for `codec`.
    pub fn of(codec: u32) -> Self {
        Self { codec: Some(codec), ..Default::default() }
    }

    /// Whether it looks like H.264: said so when its parser was made, or else seen to carry H.264 headers.
    pub fn is_h264(&self) -> bool {
        self.codec.map_or(!self.headers.is_empty(), |c| c == CODEC_H264)
    }
    pub fn has_key(&self) -> bool {
        !self.kept.is_empty()
    }
    /// Bytes a second lately.
    pub fn rate(&self, now: Instant) -> usize {
        self.recent.iter().filter(|(t, _)| now.duration_since(*t) < RATE_OVER).map(|r| r.1).sum::<usize>()
            / RATE_OVER.as_secs() as usize
    }
    /// Nothing came for a minute: the stream is gone without its parser saying so.
    pub fn gone(&self, now: Instant) -> bool {
        self.recent.back().is_some_and(|(t, _)| now.duration_since(*t) > Duration::from_secs(60))
    }
    pub fn shown(&self, now: Instant) -> bool {
        self.recent.back().is_some_and(|(t, _)| now.duration_since(*t) < RATE_OVER)
    }

    /// Takes a packet; returns it as it should be decoded (with the headers before a key frame that lacks them), and
    /// whether it is a key frame.
    pub fn take(&mut self, packet: Vec<u8>, now: Instant) -> (Vec<u8>, bool) {
        self.packets += 1;
        self.recent.push_back((now, packet.len()));
        while self.recent.front().is_some_and(|(t, _)| now.duration_since(*t) >= RATE_OVER) {
            self.recent.pop_front();
        }
        let types: Vec<u8> = nal_types(&packet).collect();
        if types.iter().any(|&t| t == SPS || t == PPS) {
            self.headers.clear();
            for unit in nal_units(&packet).filter(|u| u.first().is_some_and(|b| matches!(b & 0x1f, SPS | PPS))) {
                self.headers.extend_from_slice(&[0, 0, 0, 1]);
                self.headers.extend_from_slice(unit);
            }
        }
        let key = types.contains(&IDR);
        let packet = if key && !types.contains(&SPS) && !self.headers.is_empty() {
            [self.headers.as_slice(), &packet].concat()
        } else {
            packet
        };
        if key {
            self.kept.clear();
            self.kept_bytes = 0;
        }
        if (key || self.has_key()) && self.kept_bytes + packet.len() <= MOST_KEPT {
            self.kept_bytes += packet.len();
            self.kept.push(packet.clone());
        } else if !key {
            // Too long since the key frame to keep: wait for the next one.
            self.kept.clear();
            self.kept_bytes = 0;
        }
        (packet, key)
    }
}

/// The stream to read: the H.264 one with the most data lately, which is the largest or busiest picture.
pub fn chosen(streams: &HashMap<usize, Stream>, now: Instant) -> Option<usize> {
    streams.iter().filter(|(_, s)| s.is_h264() && s.shown(now)).max_by_key(|(_, s)| s.rate(now)).map(|(p, _)| *p)
}

/// Cisco's OpenH264 as Phoenix downloaded it: `<data>/discord-phoenix/openh264/libopenh264-*.so`, newest name first.
pub fn openh264_path() -> Option<PathBuf> {
    let data = std::env::var_os("XDG_DATA_HOME")
        .map(PathBuf::from)
        .filter(|p| p.is_absolute())
        .or_else(|| std::env::var_os("HOME").map(|h| PathBuf::from(h).join(".local/share")))?;
    let dir = data.join("discord-phoenix/openh264");
    let mut found: Vec<PathBuf> = std::fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("libopenh264-") && n.ends_with(".so"))
        })
        .collect();
    found.sort();
    found.pop()
}

/// A decoder of one stream, through OpenH264.
pub struct Decoder(openh264::decoder::Decoder);

/// What OpenH264 made of one packet.
pub struct Decoded {
    pub picture: Option<Nv12>,
    /// OpenH264's own state (`DECODING_STATE`) when not clean: a lost reference, concealed data and so on. The
    /// picture, if any, is still the best OpenH264 has, as NVIDIA's decoder would show it.
    pub trouble: Option<i32>,
}

impl Decoder {
    /// Loads OpenH264 from `path`, only if it is one of Cisco's own builds, which the `openh264` crate knows by hash.
    pub fn new(path: &std::path::Path) -> Result<Self, String> {
        let api =
            openh264::OpenH264API::from_blob_path(path).map_err(|e| format!("OpenH264 at {}: {e}", path.display()))?;
        let mut decoder = openh264::decoder::Decoder::with_api_config(api, openh264::decoder::DecoderConfig::new())
            .map_err(|e| format!("OpenH264 did not start: {e}"))?;
        // The crate turns concealment off, which stops every picture after one lost packet until the next key frame,
        // and Discord's streams lose packets and seldom send key frames. OpenH264's own default copies what was lost
        // from the pictures before.
        let mut concealment: openh264_sys2::DECODER_OPTION =
            openh264_sys2::ERROR_CON_SLICE_MV_COPY_CROSS_IDR_FREEZE_RES_CHANGE as openh264_sys2::DECODER_OPTION;
        // SAFETY: an option OpenH264 documents, with a value of the type it reads.
        let set = unsafe {
            decoder.raw_api().set_option(openh264_sys2::DECODER_OPTION_ERROR_CON_IDC, (&raw mut concealment).cast())
        };
        if set != 0 {
            return Err(format!("OpenH264 refused error concealment ({set})"));
        }
        Ok(Self(decoder))
    }

    /// Decodes one packet of whole frames; copies out the picture only if `keep`, as copying a large one costs.
    pub fn decode(&mut self, packet: &[u8], keep: bool) -> Result<Decoded, String> {
        let len = i32::try_from(packet.len()).map_err(|_| "a packet too large to decode".to_string())?;
        let mut dst = [std::ptr::null_mut::<u8>(); 3];
        let mut info = openh264_sys2::SBufferInfo::default();
        // SAFETY: `packet` is `len` readable bytes; `dst` and `info` are where OpenH264 writes the picture it has.
        let state =
            unsafe { self.0.raw_api().decode_frame_no_delay(packet.as_ptr(), len, dst.as_mut_ptr(), &raw mut info) };
        let trouble = (state != openh264_sys2::dsErrorFree).then_some(state as i32);
        if info.iBufferStatus != 1 || dst.iter().any(|p| p.is_null()) {
            return if state & openh264_sys2::dsBitstreamError != 0 && state & openh264_sys2::dsDataErrorConcealed == 0 {
                Err(format!("the stream did not decode (OpenH264 state {state})"))
            } else {
                Ok(Decoded { picture: None, trouble })
            };
        }
        if !keep {
            return Ok(Decoded { picture: None, trouble });
        }
        // SAFETY: OpenH264 filled the system buffer, the union's only member, for a ready picture.
        let buffer = unsafe { info.UsrData.sSystemBuffer };
        let (w, h) = (usize::try_from(buffer.iWidth).unwrap_or(0), usize::try_from(buffer.iHeight).unwrap_or(0));
        let (ys, cs) =
            (usize::try_from(buffer.iStride[0]).unwrap_or(0), usize::try_from(buffer.iStride[1]).unwrap_or(0));
        let (cw, ch) = (w.div_ceil(2), h.div_ceil(2));
        if w == 0 || h == 0 || ys < w || cs < cw {
            return Err(format!("OpenH264 gave a {w}x{h} picture with strides {ys} and {cs}"));
        }
        // SAFETY: the three planes OpenH264 holds until the next call: luma `h` rows of `ys`, chroma `ch` rows of `cs`.
        let (yp, up, vp) = unsafe {
            (
                std::slice::from_raw_parts(dst[0], ys * (h - 1) + w),
                std::slice::from_raw_parts(dst[1], cs * (ch - 1) + cw),
                std::slice::from_raw_parts(dst[2], cs * (ch - 1) + cw),
            )
        };
        let mut y = Vec::with_capacity(w * h);
        for r in 0..h {
            y.extend_from_slice(&yp[r * ys..r * ys + w]);
        }
        let mut uv = Vec::with_capacity(cw * 2 * ch);
        for r in 0..ch {
            let (u, v) = (&up[r * cs..r * cs + cw], &vp[r * cs..r * cs + cw]);
            for c in 0..cw {
                uv.push(u[c]);
                uv.push(v[c]);
            }
        }
        Ok(Decoded { picture: Some(Nv12 { w, h, y, uv }), trouble })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nal_units_split_on_three_and_four_byte_start_codes() {
        let data = [0, 0, 0, 1, 0x67, 1, 2, 0, 0, 1, 0x68, 3, 0, 0, 0, 1, 0x65, 4, 5];
        let units: Vec<&[u8]> = nal_units(&data).collect();
        assert_eq!(units, [&[0x67, 1, 2][..], &[0x68, 3], &[0x65, 4, 5]]);
        assert_eq!(nal_types(&data).collect::<Vec<_>>(), [SPS, PPS, IDR]);
        assert_eq!(nal_units(&[1, 2, 3]).count(), 0);
    }

    #[test]
    fn a_stream_keeps_from_its_key_frame_with_its_headers() {
        let now = Instant::now();
        let mut s = Stream { codec: Some(CODEC_H264), ..Default::default() };
        // Before any key frame nothing is kept.
        s.take(vec![0, 0, 1, 0x41, 9], now);
        assert!(!s.has_key());
        let (first, key) = s.take(vec![0, 0, 1, 0x67, 1, 0, 0, 1, 0x68, 2, 0, 0, 1, 0x65, 3], now);
        assert!(key);
        assert_eq!(first, [0, 0, 1, 0x67, 1, 0, 0, 1, 0x68, 2, 0, 0, 1, 0x65, 3]);
        s.take(vec![0, 0, 1, 0x41, 4], now);
        assert_eq!(s.kept.len(), 2);
        // A later key frame without headers gets them, and starts again.
        let (again, key) = s.take(vec![0, 0, 1, 0x65, 5], now);
        assert!(key);
        assert_eq!(again, [0, 0, 0, 1, 0x67, 1, 0, 0, 0, 1, 0x68, 2, 0, 0, 1, 0x65, 5]);
        assert_eq!(s.kept, [again]);
    }

    #[test]
    fn the_busiest_h264_stream_is_chosen() {
        let now = Instant::now();
        let mut streams = HashMap::new();
        for (parser, codec, bytes) in [(1, Some(CODEC_H264), 100), (2, Some(CODEC_H264), 5000), (3, Some(8), 90000)] {
            let mut s = Stream { codec, ..Default::default() };
            s.take(vec![0; bytes], now);
            streams.insert(parser, s);
        }
        assert_eq!(chosen(&streams, now), Some(2));
        assert_eq!(chosen(&streams, now + Duration::from_secs(5)), None);
    }

    /// Encodes pictures with Cisco's OpenH264 where Phoenix downloaded it, then reads them back as the capture does:
    /// from the frames kept since the key frame. Elsewhere it says so and passes.
    #[test]
    fn a_stream_from_its_key_frame_decodes_to_its_pictures() {
        use openh264::encoder::{Encoder, EncoderConfig};
        use openh264::formats::YUVBuffer;
        let Some(path) = openh264_path() else {
            eprintln!("no OpenH264 from Phoenix here; skipped");
            return;
        };
        let api = openh264::OpenH264API::from_blob_path(&path).unwrap();
        let mut encoder = Encoder::with_api_config(api, EncoderConfig::new()).unwrap();
        let (w, h) = (64, 48);
        let now = Instant::now();
        let mut stream = Stream { codec: Some(CODEC_H264), ..Default::default() };
        for i in 0..10u8 {
            // Grey that gets lighter, with the left half dark.
            let mut rgb = vec![0u8; w * h * 3];
            for (p, px) in rgb.chunks_mut(3).enumerate() {
                let v = if p % w < w / 2 { 30 } else { 100 + i * 10 };
                px.fill(v);
            }
            let yuv = YUVBuffer::from_rgb8_source(openh264::formats::RgbSliceU8::new(&rgb, (w, h)));
            let packet = encoder.encode(&yuv).unwrap().to_vec();
            stream.take(packet, now);
        }
        assert!(stream.has_key());
        let mut decoder = Decoder::new(&path).unwrap();
        let mut last = None;
        for p in stream.kept.clone() {
            last = decoder.decode(&p, true).unwrap().picture.or(last);
        }
        let p = last.expect("a picture");
        assert_eq!((p.w, p.h), (w, h));
        let (left, right) = (p.y[h / 2 * w + 4], p.y[h / 2 * w + w - 4]);
        assert!(left < 60 && right > 150, "left {left}, right {right}");
    }
}
