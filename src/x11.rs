//! Screens and windows of an X11 session, read straight from the X server.
use crate::capture::copy_frame;
use crate::reader::Frame;
use anyhow::{Context, Result, bail};
use serde::{Deserialize, Serialize};
use std::time::{Duration, Instant};
use x11rb::connection::Connection;
use x11rb::protocol::composite::{ConnectionExt as _, Redirect};
use x11rb::protocol::randr::ConnectionExt as _;
use x11rb::protocol::xproto::{AtomEnum, ConnectionExt as _, ImageFormat, ImageOrder, MapState, Window};
use x11rb::rust_connection::RustConnection;

/// Pictures per second.
const RATE: f64 = 20.0;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Target {
    /// All monitors together.
    Desktop,
    Monitor(String),
    Window {
        title: String,
        class: String,
        /// Only valid while the window exists, so it is not saved.
        #[serde(skip)]
        id: u32,
    },
}

impl Target {
    pub fn label(&self) -> String {
        match self {
            Self::Desktop => "Whole desktop".into(),
            Self::Monitor(m) => format!("Monitor {m}"),
            Self::Window { title, class, .. } if title.is_empty() => class.clone(),
            Self::Window { title, .. } => title.clone(),
        }
    }
}

/// Is this an X11 session (and not Wayland, which also has an X server for old programs)?
pub fn session() -> bool {
    let set = |k| std::env::var_os(k).is_some_and(|v| !v.is_empty());
    set("DISPLAY") && !set("WAYLAND_DISPLAY") && !set("WAYLAND_SOCKET")
}

fn connect() -> Result<(RustConnection, Window)> {
    let (c, screen) = x11rb::connect(None).context("could not connect to the X server")?;
    let root = c.setup().roots[screen].root;
    Ok((c, root))
}

fn text(c: &RustConnection, w: Window, property: u32) -> Option<Vec<u8>> {
    let r = c.get_property(false, w, property, AtomEnum::ANY, 0, 1024).ok()?.reply().ok()?;
    (r.format == 8 && !r.value.is_empty()).then_some(r.value)
}

fn windows(c: &RustConnection, root: Window) -> Result<Vec<Target>> {
    let atom = |name: &[u8]| anyhow::Ok(c.intern_atom(false, name)?.reply()?.atom);
    let (list, net_name) = (atom(b"_NET_CLIENT_LIST")?, atom(b"_NET_WM_NAME")?);
    let reply = c.get_property(false, root, list, AtomEnum::WINDOW, 0, 4096)?.reply()?;
    let ids: Vec<u32> = reply.value32().into_iter().flatten().collect();
    Ok(ids
        .into_iter()
        .map(|id| {
            let title = text(c, id, net_name).or_else(|| text(c, id, AtomEnum::WM_NAME.into())).unwrap_or_default();
            // Two names, each ending in a zero byte; the second one is the program.
            let class = text(c, id, AtomEnum::WM_CLASS.into()).unwrap_or_default();
            let class = class.split(|b| *b == 0).nth(1).unwrap_or_default();
            let s = |b: &[u8]| String::from_utf8_lossy(b).into_owned();
            Target::Window { title: s(&title), class: s(class), id }
        })
        .filter(|t| !matches!(t, Target::Window { title, class, .. } if title.is_empty() && class.is_empty()))
        .collect())
}

/// Name and `[x, y, w, h]` of each monitor.
fn monitors(c: &RustConnection, root: Window) -> Result<Vec<(String, [i32; 4])>> {
    let mut v = Vec::new();
    for m in c.randr_get_monitors(root, true)?.reply()?.monitors {
        let name = String::from_utf8_lossy(&c.get_atom_name(m.name)?.reply()?.name).into_owned();
        v.push((name, [m.x as i32, m.y as i32, m.width as i32, m.height as i32]));
    }
    Ok(v)
}

/// Everything that can be captured.
pub fn targets() -> Result<Vec<Target>> {
    let (c, root) = connect()?;
    let mut v = vec![Target::Desktop];
    // Old X servers have no monitor list.
    v.extend(monitors(&c, root).unwrap_or_default().into_iter().map(|(name, _)| Target::Monitor(name)));
    v.extend(windows(&c, root)?);
    Ok(v)
}

/// The remembered window: the same one, or else the one with the same title, or the program's only window.
fn find_window(all: &[Target], title: &str, class: &str, id: u32) -> Option<u32> {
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

/// The `[x, y, w, h]` part of a window or pixmap.
fn grab(c: &RustConnection, from: u32, [x, y, w, h]: [i32; 4]) -> Result<Frame> {
    let image = c.get_image(ImageFormat::Z_PIXMAP, from, x as i16, y as i16, w as u16, h as u16, !0)?.reply()?;
    let setup = c.setup();
    let format = setup.pixmap_formats.iter().find(|f| f.depth == image.depth).context("unknown picture format")?;
    if !matches!(image.depth, 24 | 32) || !matches!(format.bits_per_pixel, 24 | 32) {
        bail!("the X server uses {} bits of colour; only 24 is supported", image.depth);
    }
    let size = format.bits_per_pixel as usize / 8;
    let order =
        if setup.image_byte_order == ImageOrder::LSB_FIRST { [0, 1, 2] } else { [size - 1, size - 2, size - 3] };
    let pad = format.scanline_pad as usize / 8;
    let (w, h) = (w as usize, h as usize);
    copy_frame(&image.data, (w * size).next_multiple_of(pad), (order, size), [0, 0, w, h])
        .context("the X server sent an incomplete picture")
}

/// Takes pictures of one window, also while other windows cover it if the server can do that.
struct WindowGrabber<'c> {
    c: &'c RustConnection,
    id: Window,
    composite: bool,
}

impl<'c> WindowGrabber<'c> {
    fn new(c: &'c RustConnection, id: Window) -> Result<Self> {
        let composite = c.composite_query_version(0, 4).ok().and_then(|r| r.reply().ok()).is_some()
            && c.composite_redirect_window(id, Redirect::AUTOMATIC)?.check().is_ok();
        Ok(Self { c, id, composite })
    }

    /// `None` while the window is not shown.
    fn grab(&self) -> Result<Option<Frame>> {
        let c = self.c;
        let Ok(a) = c.get_window_attributes(self.id)?.reply() else { bail!("the window was closed") };
        if a.map_state != MapState::VIEWABLE {
            return Ok(None);
        }
        let Ok(g) = c.get_geometry(self.id)?.reply() else { bail!("the window was closed") };
        let (w, h, border) = (g.width as i32, g.height as i32, g.border_width as i32);
        if self.composite {
            let pixmap = c.generate_id()?;
            if c.composite_name_window_pixmap(self.id, pixmap)?.check().is_ok() {
                // The pixmap includes the window's border.
                let frame = grab(c, pixmap, [border, border, w, h]);
                c.free_pixmap(pixmap)?;
                return frame.map(Some);
            }
        }
        grab(c, self.id, [0, 0, w, h]).map(Some)
    }
}

/// Take pictures until `stopped`. `None` is published while there is nothing to see.
pub fn capture(target: &Target, stopped: impl Fn() -> bool, publish: impl Fn(Option<Frame>)) -> Result<()> {
    let (c, root) = connect()?;
    let window = match target {
        Target::Window { title, class, id } => {
            let id = find_window(&windows(&c, root)?, title, class, *id)
                .with_context(|| format!("the window “{}” is not open", target.label()))?;
            Some(WindowGrabber::new(&c, id)?)
        }
        _ => None,
    };
    let mut failures = 0;
    while !stopped() {
        let t = Instant::now();
        let frame = match (&window, target) {
            (Some(w), _) => w.grab(),
            (None, Target::Monitor(name)) => {
                let all = monitors(&c, root)?;
                let (_, part) = all.iter().find(|(n, _)| n == name).context("the monitor is not connected")?;
                grab(&c, root, *part).map(Some)
            }
            _ => {
                let g = c.get_geometry(root)?.reply()?;
                grab(&c, root, [0, 0, g.width as i32, g.height as i32]).map(Some)
            }
        };
        match frame {
            Ok(f) => {
                failures = 0;
                publish(f);
            }
            // One failure is normal while a window or monitor changes its size.
            Err(e) => {
                failures += 1;
                publish(None);
                let gone =
                    window.as_ref().is_some_and(|w| c.get_window_attributes(w.id).map_or(true, |r| r.reply().is_err()));
                if gone || failures > 3 * RATE as u32 {
                    return Err(e);
                }
            }
        }
        std::thread::sleep(Duration::from_secs_f64(1.0 / RATE).saturating_sub(t.elapsed()));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use x11rb::protocol::xproto::{ConfigureWindowAux, CreateWindowAux, WindowClass};
    use x11rb::wrapper::ConnectionExt as _;

    fn w(title: &str, class: &str, id: u32) -> Target {
        Target::Window { title: title.into(), class: class.into(), id }
    }

    #[test]
    fn finds_a_remembered_window_only_when_it_is_clear_which_one() {
        let all = [Target::Desktop, w("#robot", "discord", 1), w("a", "firefox", 2), w("b", "firefox", 3)];
        assert_eq!(find_window(&all, "#general", "discord", 0), Some(1));
        assert_eq!(find_window(&all, "b", "firefox", 0), Some(3));
        assert_eq!(find_window(&all, "new title", "firefox", 2), Some(2));
        assert_eq!(find_window(&all, "c", "firefox", 0), None);
        // The id now belongs to another program.
        assert_eq!(find_window(&all, "x", "gone", 1), None);
    }

    /// Needs an X server: `cargo test x_server -- --ignored`
    #[test]
    #[ignore]
    fn captures_a_covered_window_from_the_x_server() {
        let (c, root) = connect().unwrap();
        let make = |color: u32| {
            let id = c.generate_id().unwrap();
            let aux = CreateWindowAux::new().background_pixel(color).override_redirect(1);
            c.create_window(0, id, root, 40, 40, 201, 60, 0, WindowClass::INPUT_OUTPUT, 0, &aux).unwrap();
            c.map_window(id).unwrap();
            c.sync().unwrap();
            id
        };
        let below = make(0xff8000);
        let g = WindowGrabber::new(&c, below).unwrap();
        assert!(g.composite);
        make(0x0000ff);
        std::thread::sleep(Duration::from_millis(300));
        let f = g.grab().unwrap().unwrap();
        assert_eq!((f.w, f.h, f.pixel(0, 0), f.pixel(200, 59)), (201, 60, [255, 128, 0], [255, 128, 0]));
        c.configure_window(below, &ConfigureWindowAux::new().width(120)).unwrap();
        c.sync().unwrap();
        assert_eq!(g.grab().unwrap().unwrap().w, 120);
        c.unmap_window(below).unwrap();
        c.sync().unwrap();
        assert!(g.grab().unwrap().is_none());
        c.destroy_window(below).unwrap();
        c.sync().unwrap();
        assert!(g.grab().is_err());
        assert!(targets().unwrap().contains(&Target::Desktop));
    }
}
