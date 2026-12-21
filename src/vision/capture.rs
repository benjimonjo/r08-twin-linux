//! Screen capture. Wayland desktops are asked through their ScreenCast portal and send the picture over PipeWire (see
//! [`crate::portal`]); X11 sessions, Windows and macOS take it from a screen or window chosen in the app's own menu (see
//! [`crate::screens`]).
use crate::reader::Frame;
use crate::screens;
use anyhow::{Context, Result, bail};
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
    /// Ask the desktop. The token reopens an earlier share without asking. Linux only.
    Portal(Option<String>),
    /// A screen or window chosen in the app's own menu.
    Screen(screens::Target),
}

pub(crate) struct Shared {
    pub(crate) frame: Mutex<Option<Arc<Frame>>>,
    pub(crate) state: Mutex<CaptureState>,
    /// New permission token to remember.
    pub(crate) token: Mutex<Option<String>>,
    stop: AtomicBool,
    /// When the last picture from Discord came. `None` for other sources.
    fed: Mutex<Option<Instant>>,
    /// The same for the last one that was the whole picture, not only the numbers.
    whole: Mutex<Option<Instant>>,
}

impl Shared {
    pub(crate) fn new(frame: Option<Frame>, state: CaptureState) -> Arc<Self> {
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
    pub(crate) fn publish(&self, frame: Option<Frame>) {
        *self.state.lock().unwrap() = if frame.is_some() { CaptureState::Running } else { CaptureState::Hidden };
        *self.frame.lock().unwrap() = frame.map(Arc::new);
    }
    pub(crate) fn stopped(&self) -> bool {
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
                Source::Portal(token) => portal(&s, token),
                Source::Screen(target) => screens::capture(&target, || s.stopped(), |f| s.publish(f)),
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
    /// When the last whole picture came from Discord; `None` for other sources, whose pictures are always whole.
    pub fn whole_at(&self) -> Option<Instant> {
        *self.0.whole.lock().unwrap()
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

#[cfg(target_os = "linux")]
fn portal(s: &Arc<Shared>, token: Option<String>) -> Result<()> {
    pollster::block_on(crate::portal::share(s, token.as_deref()))
}

#[cfg(not(target_os = "linux"))]
fn portal(_: &Arc<Shared>, _: Option<String>) -> Result<()> {
    bail!("this system has no screen sharing portal; choose a screen or window in the menu instead")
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
    fn copies_with_padding_and_crop() {
        // 3 x 2 pixels, red green blue alpha, with 5 bytes of padding; each pixel is (10 x, 20 y, 30).
        let stride = 3 * 4 + 5;
        let mut data = vec![77; stride * 2];
        for (x, y) in (0..3).flat_map(|x| [(x, 0), (x, 1)]) {
            data[y * stride + x * 4..][..3].copy_from_slice(&[10 * x as u8, 20 * y as u8, 30]);
        }
        let f = copy_frame(&data, stride, ([2, 1, 0], 4), [1, 1, 2, 1]).unwrap();
        assert_eq!((f.w, f.h, f.bgra.len()), (2, 1, 8));
        assert_eq!((f.pixel(0, 0), f.pixel(1, 0)), ([10, 20, 30], [20, 20, 30]));
        assert!(copy_frame(&data, stride, ([2, 1, 0], 4), [0, 0, 3, 3]).is_none());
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
