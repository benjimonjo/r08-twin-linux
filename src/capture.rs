//! Screen capture. Wayland desktops are asked through their ScreenCast portal and send the picture over PipeWire; on X11
//! sessions, which often have no portal, the picture comes straight from the X server (see [`crate::x11`]).
use crate::reader::Frame;
use crate::x11;
use anyhow::{Context, Result, bail};
use ashpd::desktop::PersistMode;
use ashpd::desktop::screencast::{CursorMode, Screencast, SelectSourcesOptions, SourceType};
use pipewire as pw;
use pw::spa;
use spa::param::ParamType;
use spa::param::format::{FormatProperties, MediaSubtype, MediaType};
use spa::param::video::{VideoFormat, VideoInfoRaw};
use spa::pod::{Object, Pod, Property, Value, object, property};
use spa::utils::{Choice, ChoiceEnum, ChoiceFlags, Fraction, Id, Rectangle, SpaTypes};
use std::cell::RefCell;
use std::os::fd::OwnedFd;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// A picture from Discord counts as live for this long.
const FEED_TIMEOUT: Duration = Duration::from_secs(2);

#[derive(Clone, Debug, PartialEq)]
pub enum CaptureState {
    Off,
    /// The desktop is asking the user what to share.
    Asking,
    Running,
    /// Sharing a window that has no picture right now, e.g. because it is minimised.
    Hidden,
    Failed(String),
}

/// Where the picture comes from.
pub enum Source {
    /// Ask the desktop. The token reopens an earlier share without asking.
    Portal(Option<String>),
    X11(x11::Target),
}

struct Shared {
    frame: Mutex<Option<Arc<Frame>>>,
    state: Mutex<CaptureState>,
    /// New permission token to remember.
    token: Mutex<Option<String>>,
    stop: AtomicBool,
    /// When the last picture from Discord came. `None` for other sources.
    fed: Mutex<Option<Instant>>,
    /// The same for the last one that was the whole picture, not only the numbers.
    whole: Mutex<Option<Instant>>,
}

impl Shared {
    fn new(frame: Option<Frame>, state: CaptureState) -> Arc<Self> {
        Arc::new(Self {
            frame: Mutex::new(frame.map(Arc::new)),
            state: Mutex::new(state),
            token: Mutex::new(None),
            stop: AtomicBool::new(false),
            fed: Mutex::new(None),
            whole: Mutex::new(None),
        })
    }
    /// Without a live picture there must be no readings, so `None` also removes the last one.
    fn publish(&self, frame: Option<Frame>) {
        *self.state.lock().unwrap() = if frame.is_some() { CaptureState::Running } else { CaptureState::Hidden };
        *self.frame.lock().unwrap() = frame.map(Arc::new);
    }
    fn stopped(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }
}

/// A running (or starting) screen share. Dropping it ends the share.
pub struct Capture(Arc<Shared>);

impl Capture {
    /// Returns at once; watch [`Capture::state`].
    pub fn start(source: Source) -> Self {
        let shared = Shared::new(None, CaptureState::Asking);
        let s = shared.clone();
        std::thread::spawn(move || {
            let result = match source {
                Source::Portal(token) => pollster::block_on(portal(&s, token.as_deref())),
                Source::X11(target) => x11::capture(&target, || s.stopped(), |f| s.publish(f)),
            };
            *s.frame.lock().unwrap() = None;
            *s.state.lock().unwrap() = match result {
                Ok(()) => CaptureState::Off,
                Err(e) => CaptureState::Failed(format!("{e:#}")),
            };
        });
        Self(shared)
    }

    /// A still picture instead of a live share, for trying out the reader.
    pub fn still(frame: Frame) -> Self {
        Self(Shared::new(Some(frame), CaptureState::Running))
    }

    /// Pictures that the Discord plugin sends.
    pub fn discord() -> (Self, Feed) {
        let shared = Shared::new(None, CaptureState::Hidden);
        *shared.fed.lock().unwrap() = Some(Instant::now());
        (Self(shared.clone()), Feed(shared))
    }

    /// The pictures come from Discord, each one only once.
    pub fn is_discord(&self) -> bool {
        self.0.fed.lock().unwrap().is_some()
    }
    fn expired(&self) -> bool {
        self.0.fed.lock().unwrap().is_some_and(|t| t.elapsed() > FEED_TIMEOUT)
    }

    pub fn frame(&self) -> Option<Arc<Frame>> {
        // An old picture must not look like a robot that stands still.
        if self.expired() { None } else { self.0.frame.lock().unwrap().clone() }
    }
    /// The whole picture, not older than `since` if it comes from Discord, which usually sends only the numbers.
    pub fn whole_frame(&self, since: Instant) -> Option<Arc<Frame>> {
        let whole = !self.is_discord() || self.0.whole.lock().unwrap().is_some_and(|t| t >= since);
        self.frame().filter(|_| whole)
    }
    pub fn state(&self) -> CaptureState {
        if self.expired() { CaptureState::Hidden } else { self.0.state.lock().unwrap().clone() }
    }
    pub fn take_token(&self) -> Option<String> {
        self.0.token.lock().unwrap().take()
    }
}

impl Drop for Capture {
    fn drop(&mut self) {
        self.0.stop.store(true, Ordering::Relaxed);
    }
}

/// Where the bridge puts the pictures from Discord.
#[derive(Clone)]
pub struct Feed(Arc<Shared>);

impl Feed {
    /// Take in a message from the plugin (see `picture.ts`). Parts that it does not contain stay as they were.
    pub fn put(&self, data: &[u8]) -> Option<()> {
        let number = |i: usize| Some(u32::from_le_bytes(data.get(i * 4..i * 4 + 4)?.try_into().ok()?) as usize);
        let (w, h, count) = (number(0)?, number(1)?, number(2)?);
        if w == 0 || h == 0 || w > 8192 || h > 8192 || count > 8 {
            return None;
        }
        let mut frame = match &*self.0.frame.lock().unwrap() {
            Some(old) if (old.w, old.h) == (w, h) => Frame::clone(old),
            _ => Frame { w, h, bgra: vec![0; w * h * 4] },
        };
        let mut at = (3 + count * 4) * 4;
        let mut whole = false;
        for part in 0..count {
            let [x, y, pw, ph] = [0, 1, 2, 3].map(|i| number(3 + part * 4 + i));
            let (x, y, pw, ph) = (x?, y?, pw?, ph?);
            if pw == 0 || x + pw > w || y + ph > h {
                return None;
            }
            whole |= (pw, ph) == (w, h);
            for (row, pixels) in data.get(at..at + pw * ph * 4)?.chunks_exact(pw * 4).enumerate() {
                let start = ((y + row) * w + x) * 4;
                for (to, p) in frame.bgra[start..start + pw * 4].chunks_exact_mut(4).zip(pixels.chunks_exact(4)) {
                    to.copy_from_slice(&[p[2], p[1], p[0], 255]);
                }
            }
            at += pw * ph * 4;
        }
        self.0.publish(Some(frame));
        if whole {
            *self.0.whole.lock().unwrap() = Some(Instant::now());
        }
        *self.0.fed.lock().unwrap() = Some(Instant::now());
        Some(())
    }
}

async fn portal(s: &Arc<Shared>, token: Option<&str>) -> Result<()> {
    let portal = Screencast::new().await.context("the desktop has no screen sharing portal")?;
    let session = portal.create_session(Default::default()).await?;
    portal
        .select_sources(
            &session,
            SelectSourcesOptions::default()
                .set_cursor_mode(CursorMode::HIDDEN)
                .set_sources(SourceType::MONITOR | SourceType::WINDOW)
                .set_multiple(false)
                .set_persist_mode(PersistMode::ExplicitlyRevoked)
                .set_restore_token(token),
        )
        .await?;
    let streams =
        portal.start(&session, None, Default::default()).await?.response().context("screen sharing was not allowed")?;
    *s.token.lock().unwrap() = streams.restore_token().map(str::to_owned);
    let node = streams.streams().first().context("nothing was selected to share")?.pipe_wire_node_id();
    let fd = portal.open_pipe_wire_remote(&session, Default::default()).await?;

    let played = play(s, Some(fd), node);
    let _ = session.close().await;
    played
}

/// Byte positions of blue, green and red in a pixel, and its size.
fn layout(f: VideoFormat) -> Option<([usize; 3], usize)> {
    Some(match f {
        VideoFormat::BGRx | VideoFormat::BGRA => ([0, 1, 2], 4),
        VideoFormat::RGBx | VideoFormat::RGBA => ([2, 1, 0], 4),
        VideoFormat::xRGB | VideoFormat::ARGB => ([3, 2, 1], 4),
        VideoFormat::xBGR | VideoFormat::ABGR => ([1, 2, 3], 4),
        VideoFormat::BGR => ([0, 1, 2], 3),
        VideoFormat::RGB => ([2, 1, 0], 3),
        _ => return None,
    })
}

/// Copy the `[x, y, w, h]` part of a picture whose rows are `stride` bytes apart.
pub(crate) fn copy_frame(
    data: &[u8],
    stride: usize,
    (order, size): ([usize; 3], usize),
    [x, y, w, h]: [usize; 4],
) -> Option<Frame> {
    if w == 0 || h == 0 || stride < (x + w) * size {
        return None;
    }
    let mut bgra = Vec::with_capacity(w * h * 4);
    for row in y..y + h {
        let start = row * stride + x * size;
        let row = data.get(start..start + w * size)?;
        bgra.extend(row.chunks_exact(size).flat_map(|p| [p[order[0]], p[order[1]], p[order[2]], 255]));
    }
    Some(Frame { w, h, bgra })
}

fn pod(object: Object) -> Result<Vec<u8>> {
    let out = spa::pod::serialize::PodSerializer::serialize(std::io::Cursor::new(Vec::new()), &Value::Object(object));
    Ok(out.context("could not describe the picture format")?.0.into_inner())
}

/// The pictures we can read. Without a "modifier" the desktop sends plain memory, not graphics card buffers.
fn wanted_format(limit_rate: bool) -> Object {
    let mut o = object!(
        SpaTypes::ObjectParamFormat,
        ParamType::EnumFormat,
        property!(FormatProperties::MediaType, Id, MediaType::Video),
        property!(FormatProperties::MediaSubtype, Id, MediaSubtype::Raw),
        property!(
            FormatProperties::VideoFormat,
            Choice,
            Enum,
            Id,
            VideoFormat::BGRx,
            VideoFormat::BGRx,
            VideoFormat::BGRA,
            VideoFormat::RGBx,
            VideoFormat::RGBA,
            VideoFormat::xRGB,
            VideoFormat::ARGB,
            VideoFormat::xBGR,
            VideoFormat::ABGR,
            VideoFormat::BGR,
            VideoFormat::RGB,
        ),
        property!(
            FormatProperties::VideoSize,
            Choice,
            Range,
            Rectangle,
            Rectangle { width: 1920, height: 1080 },
            Rectangle { width: 1, height: 1 },
            Rectangle { width: 16384, height: 16384 }
        ),
        property!(
            FormatProperties::VideoFramerate,
            Choice,
            Range,
            Fraction,
            Fraction { num: 30, denom: 1 },
            Fraction { num: 0, denom: 1 },
            Fraction { num: 1000, denom: 1 }
        ),
    );
    if limit_rate {
        o.properties.push(property!(
            FormatProperties::VideoMaxFramerate,
            Choice,
            Range,
            Fraction,
            Fraction { num: 30, denom: 1 },
            Fraction { num: 1, denom: 1 },
            Fraction { num: 30, denom: 1 }
        ));
    }
    o
}

/// Ask for buffers in ordinary memory, and for the part of the picture that a shared window fills.
fn wanted_buffers() -> [Object; 2] {
    let memory = (1 << spa::sys::SPA_DATA_MemPtr) | (1 << spa::sys::SPA_DATA_MemFd);
    let kinds = Choice(ChoiceFlags::empty(), ChoiceEnum::Flags { default: memory, flags: vec![] });
    [
        Object {
            type_: SpaTypes::ObjectParamBuffers.as_raw(),
            id: ParamType::Buffers.as_raw(),
            properties: vec![Property::new(
                spa::sys::SPA_PARAM_BUFFERS_dataType,
                Value::Choice(spa::pod::ChoiceValue::Int(kinds)),
            )],
        },
        Object {
            type_: SpaTypes::ObjectParamMeta.as_raw(),
            id: ParamType::Meta.as_raw(),
            properties: vec![
                Property::new(spa::sys::SPA_PARAM_META_type, Value::Id(Id(spa::sys::SPA_META_VideoCrop))),
                Property::new(spa::sys::SPA_PARAM_META_size, Value::Int(size_of::<spa::sys::spa_meta_region>() as i32)),
            ],
        },
    ]
}

fn read_buffer(buffer: &mut pw::buffer::Buffer, info: &VideoInfoRaw) -> Option<Frame> {
    use spa::buffer::{ChunkFlags, meta::MetaVideoCrop};
    let (w, h) = (info.size().width as usize, info.size().height as usize);
    let crop = buffer.find_meta::<MetaVideoCrop>().map(|m| m.meta_region()).filter(|r| r.is_valid());
    let part = crop.map_or([0, 0, w, h], |r| {
        let (x, y) = ((r.position().x.max(0) as usize).min(w), (r.position().y.max(0) as usize).min(h));
        [x, y, (r.size().width as usize).min(w - x), (r.size().height as usize).min(h - y)]
    });
    let layout = layout(info.format())?;
    let data = buffer.datas_mut().first_mut()?;
    let chunk = data.chunk();
    // Desktops send empty buffers when only the mouse pointer moved.
    if chunk.size() == 0 || chunk.flags().contains(ChunkFlags::CORRUPTED) {
        return None;
    }
    let (offset, stride) = (chunk.offset() as usize, chunk.stride());
    let stride = if stride > 0 { stride as usize } else { w * layout.1 };
    copy_frame(data.data()?.get(offset..)?, stride, layout, part)
}

/// Receive the PipeWire node's pictures until the share ends or [`Capture`] is dropped.
fn play(s: &Arc<Shared>, remote: Option<OwnedFd>, node: u32) -> Result<()> {
    pw::init();
    let main = pw::main_loop::MainLoopRc::new(None)?;
    let context = pw::context::ContextRc::new(&main, None)?;
    let core = match remote {
        Some(fd) => context.connect_fd_rc(fd, None),
        None => context.connect_rc(None),
    }
    .context("could not connect to PipeWire")?;

    // Why the share is over.
    let ended: Rc<RefCell<Option<String>>> = Rc::default();
    let end = |e: &Rc<RefCell<Option<String>>>, why: String| _ = e.borrow_mut().get_or_insert(why);
    let e = ended.clone();
    let _core_events = core
        .add_listener_local()
        .error(move |id, _, _, message| {
            if id == pw::core::PW_ID_CORE {
                end(&e, format!("PipeWire: {message}"));
            }
        })
        .register();
    // A still picture sends nothing, so silence does not tell us that the window was closed. This does.
    let registry = core.get_registry_rc()?;
    let e = ended.clone();
    let _globals = registry
        .add_listener_local()
        .global_remove(move |id| {
            if id == node {
                end(&e, "the screen share ended".into());
            }
        })
        .register();

    let stream = pw::stream::StreamBox::new(
        &core,
        "r08-twin",
        pw::properties::properties! {
            *pw::keys::MEDIA_TYPE => "Video",
            *pw::keys::MEDIA_CATEGORY => "Capture",
            *pw::keys::MEDIA_ROLE => "Screen",
        },
    )?;
    let (e, out) = (ended.clone(), s.clone());
    let _events = stream
        .add_local_listener_with_user_data(None::<VideoInfoRaw>)
        .state_changed(move |_, _, old, new| match new {
            pw::stream::StreamState::Error(why) => end(&e, format!("screen share stopped: {why}")),
            pw::stream::StreamState::Unconnected if old != pw::stream::StreamState::Connecting => {
                end(&e, "the screen share ended".into())
            }
            _ => {}
        })
        .param_changed(|stream, info, id, param| {
            if id != ParamType::Format.as_raw() {
                return;
            }
            let mut new = VideoInfoRaw::default();
            *info = param.and_then(|p| new.parse(p).ok()).map(|_| new);
            if info.is_some()
                && let Ok(bytes) = wanted_buffers().into_iter().map(pod).collect::<Result<Vec<_>>>()
            {
                let mut params: Vec<&Pod> = bytes.iter().filter_map(|b| Pod::from_bytes(b)).collect();
                let _ = stream.update_params(&mut params);
            }
        })
        .process(move |stream, info| {
            let mut newest = None;
            while let Some(mut buffer) = stream.dequeue_buffer() {
                newest = info.as_ref().and_then(|i| read_buffer(&mut buffer, i)).or(newest);
            }
            if newest.is_some() {
                out.publish(newest);
            }
        })
        .register()?;

    // Not every desktop knows the frame rate limit, so there is also a version without it.
    let formats = [pod(wanted_format(true))?, pod(wanted_format(false))?];
    let mut params: Vec<&Pod> = formats.iter().filter_map(|b| Pod::from_bytes(b)).collect();
    use pw::stream::StreamFlags as F;
    stream
        .connect(
            spa::utils::Direction::Input,
            Some(node),
            F::AUTOCONNECT | F::MAP_BUFFERS | F::DONT_RECONNECT,
            &mut params,
        )
        .context("could not start the screen share stream")?;
    while !s.stopped() {
        main.loop_().iterate(pw::loop_::Timeout::Finite(std::time::Duration::from_millis(200)));
        if let Some(why) = ended.borrow_mut().take() {
            bail!(why);
        }
    }
    Ok(())
}

pub fn load_still(path: &std::path::Path) -> Result<Frame> {
    let img = image::open(path).with_context(|| format!("could not open {}", path.display()))?.to_rgb8();
    if img.width() == 0 || img.height() == 0 {
        bail!("the picture is empty");
    }
    Ok(Frame {
        w: img.width() as usize,
        h: img.height() as usize,
        bgra: img.pixels().flat_map(|p| [p[2], p[1], p[0], 255]).collect(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn copies_every_byte_order_with_padding_and_crop() {
        for f in [
            VideoFormat::BGRx,
            VideoFormat::RGBA,
            VideoFormat::xRGB,
            VideoFormat::ABGR,
            VideoFormat::BGR,
            VideoFormat::RGB,
        ] {
            let (order, size) = layout(f).unwrap();
            // 3 x 2 pixels with 5 bytes of padding; each pixel is (10 x, 20 y, 30).
            let stride = 3 * size + 5;
            let mut data = vec![77; stride * 2];
            for (x, y) in (0..3).flat_map(|x| [(x, 0), (x, 1)]) {
                let p = &mut data[y * stride + x * size..][..size];
                (p[order[2]], p[order[1]], p[order[0]]) = (10 * x as u8, 20 * y as u8, 30);
            }
            let f = copy_frame(&data, stride, (order, size), [1, 1, 2, 1]).unwrap();
            assert_eq!((f.w, f.h, f.bgra.len()), (2, 1, 8));
            assert_eq!((f.pixel(0, 0), f.pixel(1, 0)), ([10, 20, 30], [20, 20, 30]));
            // Anything that does not fit is refused.
            assert!(copy_frame(&data, stride, (order, size), [0, 0, 3, 3]).is_none());
            assert!(copy_frame(&data, 2 * size, (order, size), [0, 0, 3, 1]).is_none());
        }
        assert!(layout(VideoFormat::NV12).is_none());
    }

    /// Needs PipeWire and GStreamer's tools: `cargo test pipewire -- --ignored`
    #[test]
    #[ignore]
    fn receives_from_pipewire_and_notices_the_end() {
        use std::process::{Command, Stdio};
        use std::time::{Duration, Instant};
        for format in ["BGRx", "RGBA", "RGB"] {
            let name = format!("r08-test-{}-{format}", std::process::id());
            let caps = format!("video/x-raw,format={format},width=322,height=50,framerate=60/1");
            let props = format!("stream-properties=props,media.class=Video/Source,node.name={name}");
            let mut source = Command::new("gst-launch-1.0")
                .args(["-q", "videotestsrc", "pattern=red", "is-live=true", "!", &caps, "!", "pipewiresink"])
                .args(["mode=provide", &props])
                .stdout(Stdio::null())
                .spawn()
                .unwrap();
            let t = Instant::now();
            let node = loop {
                assert!(t.elapsed() < Duration::from_secs(10), "no test source");
                std::thread::sleep(Duration::from_millis(200));
                let dump = Command::new("pw-dump").output().unwrap().stdout;
                let all: serde_json::Value = serde_json::from_slice(&dump).unwrap_or_default();
                let found = all.as_array().into_iter().flatten().find(|o| o["info"]["props"]["node.name"] == name);
                if let Some(id) = found.and_then(|o| o["id"].as_u64()) {
                    break id as u32;
                }
            };
            let s = Shared::new(None, CaptureState::Asking);
            let s2 = s.clone();
            let player = std::thread::spawn(move || play(&s2, None, node));
            let t = Instant::now();
            let f = loop {
                if let Some(f) = s.frame.lock().unwrap().clone() {
                    break f;
                }
                assert!(t.elapsed() < Duration::from_secs(5) && !player.is_finished(), "no picture for {format}");
                std::thread::sleep(Duration::from_millis(20));
            };
            assert_eq!((f.w, f.h), (322, 50));
            assert_eq!((f.pixel(0, 0), f.pixel(321, 49)), ([255, 0, 0], [255, 0, 0]));
            source.kill().unwrap();
            source.wait().unwrap();
            let t = Instant::now();
            while !player.is_finished() {
                assert!(t.elapsed() < Duration::from_secs(3), "did not notice the end");
                std::thread::sleep(Duration::from_millis(20));
            }
            eprintln!("{format}: {:#}", player.join().unwrap().unwrap_err());
        }
    }

    #[test]
    fn tells_a_whole_picture_from_one_with_only_the_numbers() {
        let (capture, feed) = Capture::discord();
        let start = Instant::now();
        let message = |w: u32, h: u32| {
            let head = [4, 2, 1, 0, 0, w, h];
            let mut m: Vec<u8> = head.iter().flat_map(|n: &u32| n.to_le_bytes()).collect();
            m.resize(m.len() + (w * h * 4) as usize, 7);
            m
        };
        feed.put(&message(2, 1)).unwrap();
        assert!(capture.frame().is_some() && capture.whole_frame(start).is_none());
        feed.put(&message(4, 2)).unwrap();
        assert!(capture.whole_frame(start).is_some());
        assert!(capture.whole_frame(Instant::now()).is_none(), "an older one does not count");
    }
}
