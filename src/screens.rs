//! Screens and windows to take the picture from, with the app's own menu to choose one.
//!
//! On Linux that is the X server (see [`crate::x11`]); Wayland desktops use their portal's dialog instead, see
//! [`crate::capture`]. On Windows and macOS the system's own capture is used, through `xcap`. Both kinds keep the same
//! [`Target`], so a saved choice reads the same everywhere.
#[cfg(target_os = "linux")]
pub use crate::x11::{Target, capture, session, targets};

#[cfg(not(target_os = "linux"))]
pub use other::{Target, capture, session, targets};

#[cfg(not(target_os = "linux"))]
mod other {
    use crate::capture::copy_frame;
    use crate::reader::Frame;
    use anyhow::{Context, Result, bail};
    use serde::{Deserialize, Serialize};
    use std::time::{Duration, Instant};

    /// Pictures per second.
    const RATE: f64 = 20.0;

    #[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
    pub enum Target {
        /// The main monitor. A picture of all monitors together is not offered: they can differ in scale.
        Desktop,
        Monitor(String),
        Window {
            title: String,
            /// The program's name.
            class: String,
            /// Only valid while the window exists, so it is not saved.
            #[serde(skip)]
            id: u32,
        },
    }

    impl Target {
        pub fn label(&self) -> String {
            match self {
                Self::Desktop => "Main monitor".into(),
                Self::Monitor(m) => format!("Monitor {m}"),
                Self::Window { title, class, .. } if title.is_empty() => class.clone(),
                Self::Window { title, class, .. } if class.is_empty() => title.clone(),
                Self::Window { title, class, .. } => format!("{title} — {class}"),
            }
        }
    }

    /// Windows and macOS have no screen-share dialog for other programs to use, so the app always offers its own menu.
    pub fn session() -> bool {
        true
    }

    fn monitor_name(m: &xcap::Monitor) -> String {
        m.friendly_name().ok().filter(|n| !n.trim().is_empty()).or_else(|| m.name().ok()).unwrap_or_default()
    }

    fn windows() -> Result<Vec<(Target, xcap::Window)>> {
        let all = xcap::Window::all().context("could not list the windows")?;
        Ok(all
            .into_iter()
            .filter(|w| w.width().unwrap_or(0) > 1 && w.height().unwrap_or(0) > 1)
            .filter_map(|w| {
                let title = w.title().unwrap_or_default();
                let class = w.app_name().unwrap_or_default();
                if title.is_empty() && class.is_empty() {
                    return None;
                }
                Some((Target::Window { title, class, id: w.id().ok()? }, w))
            })
            // The app's own window would only show itself.
            .filter(|(t, _)| !matches!(t, Target::Window { title, .. } if title == "R08 Twin"))
            .collect())
    }

    /// Everything that can be captured.
    pub fn targets() -> Result<Vec<Target>> {
        let mut v = vec![Target::Desktop];
        let monitors = xcap::Monitor::all().unwrap_or_default();
        if monitors.len() > 1 {
            v.extend(monitors.iter().map(|m| Target::Monitor(monitor_name(m))));
        }
        v.extend(windows()?.into_iter().map(|(t, _)| t));
        Ok(v)
    }

    /// The remembered window: the same one, or else the one with the same title, or the program's only window.
    fn find_window(all: Vec<(Target, xcap::Window)>, title: &str, class: &str, id: u32) -> Option<xcap::Window> {
        let ids: Vec<Target> = all.iter().map(|(t, _)| t.clone()).collect();
        let found = crate::screens::find_window(&ids, title, class, id)?;
        all.into_iter().find_map(|(t, w)| matches!(t, Target::Window { id, .. } if id == found).then_some(w))
    }

    fn frame(image: xcap::image::RgbaImage) -> Option<Frame> {
        let (w, h) = (image.width() as usize, image.height() as usize);
        // xcap gives red, green, blue, alpha; a Frame keeps blue first.
        copy_frame(image.as_raw(), w * 4, ([2, 1, 0], 4), [0, 0, w, h])
    }

    enum Grabber {
        Monitor(xcap::Monitor),
        Window(xcap::Window),
    }

    impl Grabber {
        fn new(target: &Target) -> Result<Self> {
            Ok(match target {
                Target::Desktop => {
                    let all = xcap::Monitor::all().context("could not list the monitors")?;
                    let main = all.iter().position(|m| m.is_primary().unwrap_or(false)).unwrap_or(0);
                    Self::Monitor(all.into_iter().nth(main).context("there is no monitor")?)
                }
                Target::Monitor(name) => {
                    let all = xcap::Monitor::all().context("could not list the monitors")?;
                    Self::Monitor(
                        all.into_iter().find(|m| monitor_name(m) == *name).context("the monitor is not connected")?,
                    )
                }
                Target::Window { title, class, id } => Self::Window(
                    find_window(windows()?, title, class, *id)
                        .with_context(|| format!("the window “{}” is not open", target.label()))?,
                ),
            })
        }

        /// `None` while the window is not shown.
        fn grab(&self) -> Result<Option<Frame>> {
            match self {
                Self::Monitor(m) => Ok(frame(m.capture_image().context("could not take a picture of the screen")?)),
                Self::Window(w) => {
                    if w.is_minimized().unwrap_or(false) {
                        return Ok(None);
                    }
                    Ok(frame(w.capture_image().context(PERMISSION)?))
                }
            }
        }

        fn gone(&self) -> bool {
            match self {
                Self::Monitor(_) => false,
                Self::Window(w) => {
                    let id = w.id().ok();
                    xcap::Window::all().is_ok_and(|all| !all.iter().any(|o| o.id().ok() == id))
                }
            }
        }
    }

    #[cfg(target_os = "macos")]
    const PERMISSION: &str = "could not take a picture of the window. Allow R08 Twin in System Settings › Privacy & \
                              Security › Screen & System Audio Recording, then open it again";
    #[cfg(not(target_os = "macos"))]
    const PERMISSION: &str = "could not take a picture of the window";

    /// Take pictures until `stopped`. `None` is published while there is nothing to see.
    pub fn capture(target: &Target, stopped: impl Fn() -> bool, publish: impl Fn(Option<Frame>)) -> Result<()> {
        let grabber = Grabber::new(target)?;
        let mut failures = 0;
        while !stopped() {
            let t = Instant::now();
            match grabber.grab() {
                Ok(f) => {
                    failures = 0;
                    publish(f);
                }
                // One failure is normal while a window or monitor changes its size.
                Err(e) => {
                    failures += 1;
                    publish(None);
                    if grabber.gone() {
                        bail!("the window was closed");
                    }
                    if failures > 3 * RATE as u32 {
                        return Err(e);
                    }
                }
            }
            std::thread::sleep(Duration::from_secs_f64(1.0 / RATE).saturating_sub(t.elapsed()));
        }
        Ok(())
    }
}

/// Of the windows in `all`, the remembered one: the same one, or else the one with the same title, or the program's
/// only window. `None` unless it is clear which one.
pub(crate) fn find_window(all: &[Target], title: &str, class: &str, id: u32) -> Option<u32> {
    let matching = |f: &dyn Fn(&str, &str, u32) -> bool| {
        let mut hits = all.iter().filter_map(|t| match t {
            Target::Window { title, class, id } if f(title, class, *id) => Some(*id),
            _ => None,
        });
        hits.next().filter(|_| hits.next().is_none())
    };
    matching(&|_, c, i| i == id && c == class)
        .or_else(|| matching(&|t, c, _| t == title && c == class))
        .or_else(|| matching(&|_, c, _| c == class))
}
