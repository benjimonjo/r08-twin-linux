//! Pictures for the app, as the Equicord plugin packs them (`equicord-plugin/r08Twin/picture.ts`): little-endian u32
//! width, height and count, then x, y, width and height of each part, then each part's RGBA pixels.

use crate::frame::Nv12;

/// What the app wants of the stream (`watch` in `src/bridge.rs`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Watch {
    pub stream: String,
    pub fps: f64,
    /// Scale the picture to this size.
    pub size: Option<[u32; 2]>,
    /// Parts of the scaled picture as x, y, width and height; none means all of it.
    pub regions: Vec<[f64; 4]>,
}

impl Watch {
    /// From the app's answer; `None` when it wants no picture.
    pub fn from_json(v: &serde_json::Value) -> Option<Self> {
        let stream = v["stream"].as_str()?.to_owned();
        let size = v["size"].as_array().and_then(|s| Some([s.first()?.as_u64()? as u32, s.get(1)?.as_u64()? as u32]));
        let regions = v["regions"]
            .as_array()
            .map(|rs| {
                rs.iter()
                    .filter_map(|r| {
                        let r = r.as_array()?;
                        Some([r.first()?.as_f64()?, r.get(1)?.as_f64()?, r.get(2)?.as_f64()?, r.get(3)?.as_f64()?])
                    })
                    .collect()
            })
            .unwrap_or_default();
        Some(Self {
            stream,
            fps: v["fps"].as_f64().unwrap_or(2.0),
            size: size.filter(|s| s[0] > 0 && s[1] > 0),
            regions,
        })
    }
}

/// Round to whole pixels and cut off what lies outside the picture, as `clip` in `picture.ts`.
fn clip([x, y, w, h]: [f64; 4], width: u32, height: u32) -> [u32; 4] {
    let (width, height) = (f64::from(width), f64::from(height));
    let left = x.round().clamp(0.0, width);
    let top = y.round().clamp(0.0, height);
    let right = (x + w).round().max(left).min(width);
    let bottom = (y + h).round().max(top).min(height);
    [left as u32, top as u32, (right - left) as u32, (bottom - top) as u32]
}

pub fn pack(p: &Nv12, watch: &Watch) -> Vec<u8> {
    let [w, h] = watch.size.unwrap_or([p.w as u32, p.h as u32]);
    let all = [[0.0, 0.0, f64::from(w), f64::from(h)]];
    let parts: Vec<[u32; 4]> = (if watch.regions.is_empty() { &all[..] } else { &watch.regions[..] })
        .iter()
        .map(|&r| clip(r, w, h))
        .filter(|r| r[2] > 0 && r[3] > 0)
        .take(8)
        .collect();
    let mut out =
        Vec::with_capacity(12 + parts.len() * 16 + parts.iter().map(|r| r[2] * r[3] * 4).sum::<u32>() as usize);
    for n in [w, h, parts.len() as u32].into_iter().chain(parts.iter().flatten().copied()) {
        out.extend_from_slice(&n.to_le_bytes());
    }
    let sample = Sampler::new(p, w, h);
    for [x, y, pw, ph] in parts {
        for row in y..y + ph {
            for col in x..x + pw {
                out.extend_from_slice(&sample.rgba(col, row));
            }
        }
    }
    out
}

/// Reads the picture at the scaled size, bilinearly, in BT.709 (HD) or BT.601 colours with video's limited range.
struct Sampler<'a> {
    p: &'a Nv12,
    sx: f32,
    sy: f32,
    /// Red from V, green from U and V, blue from U.
    rv: f32,
    gu: f32,
    gv: f32,
    bu: f32,
}

impl<'a> Sampler<'a> {
    fn new(p: &'a Nv12, w: u32, h: u32) -> Self {
        let (kr, kb) = if p.h >= 720 { (0.2126, 0.0722) } else { (0.299, 0.114) };
        let kg = 1.0 - kr - kb;
        let c = 255.0 / 224.0;
        Self {
            p,
            sx: p.w as f32 / w as f32,
            sy: p.h as f32 / h as f32,
            rv: 2.0 * (1.0 - kr) * c,
            gu: 2.0 * kb * (1.0 - kb) / kg * c,
            gv: 2.0 * kr * (1.0 - kr) / kg * c,
            bu: 2.0 * (1.0 - kb) * c,
        }
    }

    /// Bilinear sample of channel `ch` of a plane of `pw` x `ph` pixels with `channels` bytes each, rows `row` bytes
    /// apart, at pixel-centre coordinates.
    fn bilinear(plane: &[u8], (pw, ph, row, channels): (usize, usize, usize, usize), ch: usize, x: f32, y: f32) -> f32 {
        let x = (x - 0.5).clamp(0.0, (pw - 1) as f32);
        let y = (y - 0.5).clamp(0.0, (ph - 1) as f32);
        let (x0, y0) = (x as usize, y as usize);
        let (x1, y1) = ((x0 + 1).min(pw - 1), (y0 + 1).min(ph - 1));
        let (fx, fy) = (x - x0 as f32, y - y0 as f32);
        let at = |cx: usize, cy: usize| f32::from(plane[cy * row + cx * channels + ch]);
        let top = at(x0, y0) + (at(x1, y0) - at(x0, y0)) * fx;
        let bottom = at(x0, y1) + (at(x1, y1) - at(x0, y1)) * fx;
        top + (bottom - top) * fy
    }

    fn rgba(&self, col: u32, row: u32) -> [u8; 4] {
        let p = self.p;
        let (x, y) = ((col as f32 + 0.5) * self.sx, (row as f32 + 0.5) * self.sy);
        let (cw, chh) = (p.w.div_ceil(2), p.h.div_ceil(2));
        let luma = Self::bilinear(&p.y, (p.w, p.h, p.w, 1), 0, x, y);
        let u = Self::bilinear(&p.uv, (cw, chh, p.uv_row(), 2), 0, x / 2.0, y / 2.0) - 128.0;
        let v = Self::bilinear(&p.uv, (cw, chh, p.uv_row(), 2), 1, x / 2.0, y / 2.0) - 128.0;
        let l = (luma - 16.0) * (255.0 / 219.0);
        let to = |c: f32| c.round().clamp(0.0, 255.0) as u8;
        [to(l + self.rv * v), to(l - self.gu * u - self.gv * v), to(l + self.bu * u), 255]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A picture of one colour, in limited-range BT.601 for small pictures.
    fn flat(w: usize, h: usize, yuv: [u8; 3]) -> Nv12 {
        Nv12 { w, h, y: vec![yuv[0]; w * h], uv: [yuv[1], yuv[2]].repeat(w.div_ceil(2) * h.div_ceil(2)) }
    }
    fn numbers(data: &[u8], count: usize) -> Vec<u32> {
        data.chunks(4).take(count).map(|c| u32::from_le_bytes(c.try_into().unwrap())).collect()
    }

    #[test]
    fn grey_white_and_red_come_out_so() {
        let watch = Watch::default();
        for (yuv, rgb) in
            [([126, 128, 128], [128, 128, 128]), ([235, 128, 128], [255, 255, 255]), ([81, 90, 240], [255, 0, 0])]
        {
            let out = pack(&flat(4, 2, yuv), &watch);
            assert_eq!(numbers(&out, 7), [4, 2, 1, 0, 0, 4, 2]);
            for (got, want) in out[28..32].iter().zip(rgb) {
                assert!(got.abs_diff(want) <= 2, "{yuv:?} gave {:?}, not {rgb:?}", &out[28..32]);
            }
            assert_eq!(out.len(), 28 + 4 * 2 * 4);
        }
    }

    #[test]
    fn parts_of_the_scaled_picture_are_cut_out_as_the_equicord_plugin_does() {
        let mut p = flat(8, 4, [16, 128, 128]);
        // The right half white.
        for r in 0..4 {
            p.y[r * 8 + 4..r * 8 + 8].fill(235);
        }
        let watch = Watch {
            stream: "s".into(),
            fps: 1.0,
            size: Some([4, 2]),
            regions: vec![[-1.0, 0.0, 2.4, 9.0], [3.0, 1.0, 5.0, 1.0], [9.0, 9.0, 1.0, 1.0]],
        };
        let out = pack(&p, &watch);
        assert_eq!(numbers(&out, 11), [4, 2, 2, 0, 0, 1, 2, 3, 1, 1, 1]);
        let pixels = &out[44..];
        assert_eq!(pixels.len(), (2 + 1) * 4);
        assert_eq!(pixels[0], 0);
        assert_eq!(pixels[4], 0);
        assert_eq!(pixels[8], 255);
    }

    #[test]
    fn the_apps_watch_message_is_understood() {
        let v = serde_json::json!({"type": "watch", "stream": "guild:1:2:3", "fps": 5.0, "size": [1280, 720],
            "regions": [[1, 2, 3, 4]]});
        let w = Watch::from_json(&v).unwrap();
        assert_eq!(
            w,
            Watch {
                stream: "guild:1:2:3".into(),
                fps: 5.0,
                size: Some([1280, 720]),
                regions: vec![[1.0, 2.0, 3.0, 4.0]]
            }
        );
        assert_eq!(Watch::from_json(&serde_json::json!({"type": "watch", "stream": null})), None);
    }
}
