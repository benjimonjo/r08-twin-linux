//! The window.
use crate::backup::{self, Backup};
use crate::bindings::{self, Bindings};
use crate::camera;
use crate::capture::{Capture, CaptureState, Source};
use crate::chrome;
use crate::cloth::Cloth;
use crate::common::*;
use crate::config::{self, Config, DiscordStream, Waypoint};
use crate::core::{self, Core, SharedCore};
use crate::detect::{Found, MappingMode};
use crate::digits::DigitBank;
use crate::files;
use crate::gamepad::{self, Layer, PadConfig, PadMode};
use crate::guide::{Level, Mode};
use crate::items::{self, Item, Taught};
use crate::kinematics::{self as k, IkSolution, Joints};
use crate::limits;
use crate::model::{self, Camera, Vertex};
use crate::objects::{Object, parse_points};
use crate::pad_view::PadView;
use crate::planner::{describe_plan, fmt_step, plan_presses};
use crate::plugin_setup;
use crate::reader::{Frame, OtherState, Region, split_cells, to_gray};
use crate::render::{Renderer, Scene};
use crate::routes::{self, Leg, Route, Setup};
use crate::sequence::{Next, Run, Step};
use crate::update::{self, Install, Stage, Updater};
use crate::{ai, desktop, diagnostics, screens, sim::Sim};
use eframe::egui::{self, Align2, Color32, CornerRadius, FontId, RichText, Sense, Stroke, Ui, pos2, vec2};
use eframe::egui_glow;
use std::path::PathBuf;
use std::sync::mpsc::{Receiver, channel};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Forget what the controller asked for if the window does not get to it within this time (s).
const PAD_ASK_KEEP: f64 = 0.6;
/// How long a question to the AI waits for a picture.
const AI_PICTURE_WAIT: Duration = Duration::from_secs(4);
const BG: Color32 = Color32::from_rgb(0x13, 0x15, 0x1a);
const PANEL: Color32 = Color32::from_rgb(0x19, 0x1c, 0x22);
const CARD: Color32 = Color32::from_rgb(0x1f, 0x23, 0x2b);
const LINE: Color32 = Color32::from_rgb(0x30, 0x36, 0x41);
const TEXT: Color32 = Color32::from_rgb(0xe8, 0xe9, 0xed);
const MUTED: Color32 = Color32::from_rgb(0x9a, 0xa2, 0xaf);
const YELLOW: Color32 = Color32::from_rgb(0xf2, 0xc2, 0x30);
const GREEN: Color32 = Color32::from_rgb(0x4f, 0xbf, 0x7a);
const AMBER: Color32 = Color32::from_rgb(0xf0, 0xa0, 0x20);
const RED: Color32 = Color32::from_rgb(0xe5, 0x53, 0x4b);
const BLUE: Color32 = Color32::from_rgb(0x4a, 0x9e, 0xf0);

#[derive(Default)]
pub struct Options {
    /// Use a pretend robot.
    pub sim: bool,
    /// Read this picture instead of sharing the screen.
    pub image: Option<PathBuf>,
    pub config_dir: PathBuf,
}

/// What a plan depends on.
type PlanFor = (Pose, Target, usize, Settings);
/// What the drawn paths are for: the route's stops; the move to the target when none runs (from, to, joints); the
/// panel's step size; the settings.
type PathsFor = (Vec<Pose>, Option<(Pose, Pose, Option<Joints>)>, usize, Settings);
/// The paths the spike's tip takes as planned: between the route's stops, and for the move.
type Paths = (Vec<Vec<[f64; 3]>>, Vec<[f64; 3]>);
type PadSets = (Bindings, Vec<Bindings>);
type V3 = nalgebra::Vector3<f64>;
/// What the check of a route's legs depends on.
type LegsFor = (Option<Pose>, Vec<Pose>, usize, Settings);

/// A file with routes that is being imported: one of its routes goes into a route that is there, or becomes a new
/// one under a name the user gives it.
struct Import {
    setup: Setup,
    /// Which of the file's routes.
    route: usize,
    /// Name for a new route.
    name: String,
}

#[derive(Default)]
struct SetupWizard {
    page: u8,
    client: Option<plugin_setup::Client>,
    staged: Option<PathBuf>,
    note: Option<(String, bool)>,
    path_copied: bool,
    plugin_video: bool,
}

struct OllamaCheck {
    url: String,
    model: String,
    result: Option<Result<ai::OllamaStatus, String>>,
}

fn ollama_check_matches(check: Option<&OllamaCheck>, settings: &Settings) -> bool {
    check.is_some_and(|check| check.url == settings.ai_url && check.model == settings.ai_model)
}

fn ollama_check_ui(ui: &mut Ui, check: Option<&OllamaCheck>, settings: &Settings) {
    let Some(check) = check else { return };
    if !ollama_check_matches(Some(check), settings) {
        ui.colored_label(AMBER, "The model or address changed since this check. Check again in Settings → Local AI.");
        return;
    }
    match &check.result {
        None => {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label("Checking Ollama and installed models…");
            });
        }
        Some(Err(error)) => {
            ui.colored_label(RED, error);
        }
        Some(Ok(status)) if status.models.is_empty() => {
            ui.colored_label(
                AMBER,
                "Ollama is running, but no models are installed. Install one with `ollama pull qwen3.5:4b`.",
            );
        }
        Some(Ok(status)) => {
            ui.colored_label(GREEN, "Ollama is running.");
            ui.label(RichText::new(format!("Installed models: {}", status.models.join(", "))).color(MUTED).size(12.0));
            if !status.selected_model_installed {
                ui.colored_label(
                    AMBER,
                    format!(
                        "The selected model “{}” is not installed. Camera calibration needs an installed vision model.",
                        check.model
                    ),
                );
            } else if status.selected_model_supports_vision == Some(false) {
                ui.colored_label(
                    AMBER,
                    format!(
                        "The selected model “{}” cannot process images. Camera calibration will look for an installed vision model.",
                        check.model
                    ),
                );
            } else if status.selected_model_supports_vision == Some(true) {
                ui.label(RichText::new("The selected model can process images.").color(MUTED).size(12.0));
            } else {
                ui.colored_label(AMBER, "Could not verify whether the selected model can process images.");
            }
        }
    }
}

fn free_route_name(routes: &[Route], wanted: &str) -> String {
    routes::free_name(wanted, |n| routes.iter().any(|r| r.name == n))
}

/// "2 waypoints and 1 object", leaving out what there are none of.
fn counted(what: &[(usize, &str)]) -> String {
    let parts: Vec<String> = what
        .iter()
        .filter(|(k, _)| *k > 0)
        .map(|&(k, one)| format!("{k} {one}{}", if k == 1 { "" } else { "s" }))
        .collect();
    match parts.as_slice() {
        [] => "nothing new".into(),
        [one] => one.clone(),
        [rest @ .., last] => format!("{} and {last}", rest.join(", ")),
    }
}

/// A handle on the 3D view being dragged.
#[derive(Clone, Copy)]
enum Grab {
    /// Joint `i`'s ring: its angle when grabbed (degrees), and where round the ring it was grabbed (radians), if the
    /// ring is not seen edge on.
    Joint { i: usize, start_deg: f64, start_round: Option<f64>, start_x: f32 },
    /// The tip: where it was when the drag started or last switched between across and up and down (Shift), where the
    /// mouse was then, on the floor's level through the tip if it meets it, and whether it moves up and down.
    Tip { start: V3, from: Option<V3>, from_px: [f64; 2], up: bool },
}

/// How far back along the forearm from the wrist J4's ring is drawn (m).
const J4_BEFORE_WRIST_M: f64 = 0.35;
/// How big the joint rings are drawn (m), and their colours.
const RING_M: [f64; 6] = [0.55, 0.42, 0.36, 0.26, 0.21, 0.17];
const RING_COLORS: [Color32; 6] = [
    Color32::from_rgb(0xe8, 0x6a, 0x6a),
    Color32::from_rgb(0x6a, 0xd0, 0x8a),
    Color32::from_rgb(0x6a, 0xa8, 0xf0),
    Color32::from_rgb(0xe8, 0xc0, 0x50),
    Color32::from_rgb(0xc0, 0x80, 0xe8),
    Color32::from_rgb(0x60, 0xd8, 0xd8),
];

#[derive(Clone, Copy, PartialEq)]
enum Tab {
    Move,
    Map,
    Stream,
    Setup,
    Log,
    /// Takes up the whole window.
    Controller,
}

#[derive(Clone, Copy, PartialEq)]
enum ChatFilter {
    All,
    BotsAndStreamers,
    Positions,
}

#[derive(Clone, Copy, PartialEq)]
enum Pick {
    Table,
    Banner,
}

/// An object being recorded.
/// The base's corners being placed on the picture, for camera `cam` (0..1 across, down), and the one being dragged.
/// A route played on the twin before it is run: which, from where, and how far into it.
struct RoutePreview {
    route: String,
    /// The route's stops, where it starts (the robot's pose when the preview was asked for), the panel's step size
    /// and the settings: what the answer is for.
    of: (Vec<Pose>, Option<Pose>, usize, Settings),
    done: Option<routes::Preview>,
    job: Option<Receiver<routes::Preview>>,
    t: f64,
    playing: bool,
    speed: f64,
}

/// What undo and redo take back: the waypoints, the routes and the mapped objects.
type Edited = (Vec<Waypoint>, Vec<Route>, Vec<Object>);

struct BaseDraw {
    cam: usize,
    corners: Vec<[f64; 2]>,
    held: Option<usize>,
    outline: bool,
    plate: bool,
    tracing: bool,
}

#[derive(Clone, Copy)]
struct PlateCornerCapture {
    cam: usize,
    first: Option<([f64; 3], usize)>,
}

type SurveyAnswer = Result<(camera::plate::Survey, usize), String>;

/// Looking for earlier pictures of a camera's view, away from the window.
struct EarlierJob {
    name: String,
    /// Why the camera is worked out again, after its name.
    what: String,
    /// The view on the stream when it was asked for.
    view: Vec<u8>,
    found: Receiver<Option<EarlierPictures>>,
}

/// Pictures of the arm, and where they were saved if they are not from this run of the app.
type EarlierPictures = (Vec<camera::ArmPicture>, Option<std::path::PathBuf>);

struct CameraJobResult {
    tried: camera::ArmTry,
    detail: String,
    points: Option<Vec<camera::Point>>,
}

/// How near a corner a press picks it up to move it (screen pixels).
const PICK_PX: f32 = 12.0;
/// How far the picture zooms in at most.
const MOST_ZOOM: f32 = 12.0;
const TRACE_SPACING_PX: f32 = 4.0;
const MAX_BASE_OUTLINE_POINTS: usize = 128;

/// The base's corners that show, in order along it, whatever order they were placed in. None with fewer than two, or
/// two on top of each other.
fn ordered_corners(c: &[[f64; 2]]) -> Option<Vec<[f64; 2]>> {
    let n = c.len();
    let apart = (0..n).all(|i| (i + 1..n).all(|j| (c[i][0] - c[j][0]).hypot(c[i][1] - c[j][1]) > 1e-4));
    if !(2..=4).contains(&n) || !apart {
        return None;
    }
    let mut sorted = c.to_vec();
    if n >= 3 {
        let mid = [c.iter().map(|p| p[0]).sum::<f64>() / n as f64, c.iter().map(|p| p[1]).sum::<f64>() / n as f64];
        let angle = |a: &[f64; 2]| (a[1] - mid[1]).atan2(a[0] - mid[0]);
        sorted.sort_by(|a, b| angle(a).total_cmp(&angle(b)));
    } else {
        sorted.sort_by(|a, b| a[0].total_cmp(&b[0]));
    }
    Some(sorted)
}

fn ordered_outline(points: &[[f64; 2]]) -> Option<Vec<[f64; 2]>> {
    if !(5..=MAX_BASE_OUTLINE_POINTS).contains(&points.len()) {
        return None;
    }
    let mut outline = Vec::with_capacity(points.len());
    for &point in points {
        if outline.last().is_none_or(|last: &[f64; 2]| (point[0] - last[0]).hypot(point[1] - last[1]) > 1e-4) {
            outline.push(point);
        }
    }
    if outline.len() > 1 {
        let (first, last) = (outline[0], *outline.last()?);
        if (first[0] - last[0]).hypot(first[1] - last[1]) <= 1e-4 {
            outline.pop();
        }
    }
    if outline.len() < 5 {
        return None;
    }
    let area = (0..outline.len())
        .map(|i| {
            let a = outline[i];
            let b = outline[(i + 1) % outline.len()];
            a[0] * b[1] - b[0] * a[1]
        })
        .sum::<f64>()
        .abs()
        * 0.5;
    (area > 1e-5).then_some(outline)
}

fn ordered_plate(points: &[[f64; 2]]) -> Option<[[f64; 2]; 4]> {
    if points.len() != 4 || points.iter().flatten().any(|v| !v.is_finite()) {
        return None;
    }
    let turns: [f64; 4] = std::array::from_fn(|i| {
        let a = points[i];
        let b = points[(i + 1) % 4];
        let c = points[(i + 2) % 4];
        (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
    });
    let convex = turns.iter().all(|v| *v > 1e-6) || turns.iter().all(|v| *v < -1e-6);
    convex.then(|| points.try_into().ok()).flatten()
}

fn closest_plate_corner(at: [f64; 2], plate: &[[f64; 2]; 4], aspect: f64) -> usize {
    let mut closest = 0;
    let mut distance = f64::INFINITY;
    for (i, corner) in plate.iter().enumerate() {
        let candidate = ((at[0] - corner[0]) * aspect).hypot(at[1] - corner[1]);
        if candidate < distance {
            closest = i;
            distance = candidate;
        }
    }
    closest
}

struct Draft {
    plate: bool,
    text: String,
    size: f64,
    inner: f64,
}

/// Hold the lock that says this copy of the app is running with these settings. Err(true) if another copy holds it,
/// Err(false) if it cannot be told. The lock goes when the file is closed, also when the app crashes.
fn hold_running(dir: &std::path::Path) -> Result<std::fs::File, bool> {
    let file = std::fs::OpenOptions::new()
        .create(true)
        .truncate(false)
        .write(true)
        .open(dir.join("running.lock"))
        .map_err(|_| false)?;
    match file.try_lock() {
        Ok(()) => Ok(file),
        Err(std::fs::TryLockError::WouldBlock) => Err(true),
        Err(_) => Err(false),
    }
}

/// Set when a later copy asked this one to come forward.
static SHOW_ASKED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Where the copy holding the lock listens for later copies.
fn show_socket(dir: &std::path::Path) -> PathBuf {
    dir.join("running.sock")
}

/// Ask the copy that holds the lock to come forward. True if it answered; copies from before 0.1.8 do not listen.
fn ask_open_copy_to_show(dir: &std::path::Path) -> bool {
    use std::io::{Read, Write};
    let Ok(mut s) = crate::ipc::UnixStream::connect(show_socket(dir)) else { return false };
    let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
    let _ = s.set_write_timeout(Some(Duration::from_secs(2)));
    let mut reply = [0u8; 2];
    s.write_all(b"show\n").is_ok() && s.read_exact(&mut reply).is_ok() && &reply == b"ok"
}

/// Listen for later copies asking this one to come forward, and wake the window when one does. Only for the copy that
/// holds the lock, so a socket left behind by one that crashed is its own to replace.
fn listen_for_show(dir: &std::path::Path, ctx: egui::Context) -> std::io::Result<()> {
    use std::io::{Read, Write};
    let path = show_socket(dir);
    let _ = std::fs::remove_file(&path);
    let listener = crate::ipc::UnixListener::bind(&path)?;
    std::thread::Builder::new().name("show".into()).spawn(move || {
        for mut s in listener.incoming().flatten() {
            let _ = s.set_read_timeout(Some(Duration::from_secs(2)));
            let mut asked = [0u8; 5];
            if s.read_exact(&mut asked).is_ok() && &asked == b"show\n" {
                SHOW_ASKED.store(true, std::sync::atomic::Ordering::Relaxed);
                ctx.request_repaint();
                let _ = s.write_all(b"ok");
            }
        }
    })?;
    Ok(())
}

/// Another process of this app runs for this user, of any version. Linux only; elsewhere, none is found.
#[cfg(not(target_os = "linux"))]
fn other_copy_running() -> bool {
    false
}

/// Another process of this app runs for this user, of any version. Linux only; elsewhere, none is found.
#[cfg(target_os = "linux")]
fn other_copy_running() -> bool {
    let me = std::process::id().to_string();
    let Ok(uid) = std::fs::metadata("/proc/self").map(|m| std::os::unix::fs::MetadataExt::uid(&m)) else {
        return false;
    };
    let Ok(entries) = std::fs::read_dir("/proc") else { return false };
    entries.flatten().any(|e| {
        let name = e.file_name();
        let pid = name.to_string_lossy();
        pid.bytes().all(|b| b.is_ascii_digit())
            && pid != me
            && e.metadata().is_ok_and(|m| std::os::unix::fs::MetadataExt::uid(&m) == uid)
            && std::fs::read_to_string(e.path().join("comm")).is_ok_and(|c| c.trim_end() == "r08-twin")
    })
}

/// The name of the picture tour's run.
const TOUR: &str = "Camera pictures";

pub struct App {
    core: SharedCore,
    bank: Arc<Mutex<DigitBank>>,
    cfg: Config,
    saved: Config,
    save_at: f64,
    /// Where the config lives. `None` when it must not be written.
    dir: Option<PathBuf>,
    renderer: Option<Arc<Mutex<Renderer>>>,
    cloth: Cloth,
    /// What to draw of it, and its version then.
    sheet: (Arc<Vec<Vertex>>, u64),
    camera: Camera,
    tab: Tab,
    /// The settings window is open.
    settings_open: bool,
    /// The plugin port being typed in the settings, applied with Enter or "Use".
    port_text: String,

    q_vis: Joints,
    q_speed: f64,
    trail: Vec<nalgebra::Vector3<f64>>,
    trail_seq: u64,
    last_t: f64,
    follow: bool,

    fields: [String; 6],
    relative: bool,
    /// The target is typed as joint angles (degrees), which the pose they give is worked out from; and what to say
    /// about it.
    by_joints: bool,
    /// The tip of the target can be dragged on the 3D view; the handle being dragged; typed joints changed by a drag.
    drag_tip: bool,
    grab: Option<Grab>,
    joints_dirty: bool,
    joint_fields: [f64; 6],
    joint_note: (String, bool),
    /// The target fields as the typed joints last filled them in: once they are otherwise, the joints follow them.
    joints_for: [String; 6],
    ghost: Option<(Pose, IkSolution)>,
    /// The running move's planned path for the spike's tip, while one runs.
    move_path: Option<Vec<[f64; 3]>>,

    ai_prompt: String,
    /// What the AI said about its last suggestion.
    ai_note: String,
    /// Since when the AI's question waits for a whole picture from the camera.
    ai_waits: Option<Instant>,
    ai_reply: Option<Receiver<anyhow::Result<ai::Suggestion>>>,
    waypoint_name: String,
    /// The route shown under the waypoints, and the name typed for a new one.
    route_sel: Option<usize>,
    route_name: String,
    run: Option<Run>,
    /// The joint-limit check of the shown route's legs, and the one being worked out.
    route_legs: Option<(LegsFor, Vec<Option<Leg>>)>,
    route_job: Option<Receiver<(LegsFor, Vec<Option<Leg>>)>>,
    setup_file: Option<Receiver<anyhow::Result<files::Done<Setup>>>>,
    setup_wizard: Option<SetupWizard>,
    ollama_check: Option<OllamaCheck>,
    ollama_check_job: Option<Receiver<Result<ai::OllamaStatus, String>>>,
    /// What happened to the last export or import, and whether it went well.
    setup_note: (String, bool),
    /// A file with routes, waiting to be told where its route goes.
    import: Option<Import>,
    selected: Option<usize>,
    /// Name and depth typed for a new item, and the item picked in the list.
    item_name: String,
    item_depth: f64,
    item_sel: Option<usize>,
    /// The ends of a hole touched so far, for a new item.
    hole_ends: [Option<[f64; 3]>; 2],
    /// The pick-up being worked out: the item, and the way to do it if there is one.
    pick_job: Option<Receiver<(String, Option<items::Pick>)>>,
    draft: Option<Draft>,
    map_error: String,
    /// Recent live pictures per camera, for learning a background reference.
    learn_frames: std::collections::HashMap<usize, Vec<crate::imgproc::Gray>>,

    /// How objects are mapped from camera views into 3D space.
    mapping_mode: MappingMode,
    /// What the last detection found in the yard, so the next picture can keep the same things' ids steady.
    map_found: Vec<Found>,
    pick: Pick,
    x11_targets: Vec<screens::Target>,
    drag_from: Option<egui::Pos2>,
    /// The camera being worked out, the name typed for a new one, and whether clicks on the picture add its points.
    cam_sel: Option<usize>,
    cam_name: String,
    cam_clicking: bool,
    plate_corner_capture: Option<PlateCornerCapture>,
    /// The base being drawn round on the picture.
    base_draw: Option<BaseDraw>,
    /// How far the picture on the Setup tab is zoomed in (1 is all of it), and which part of it is in the middle.
    view_zoom: f32,
    view_mid: egui::Vec2,
    /// Undo and redo for the waypoints, routes and mapped objects.
    history: crate::undo::History<Edited>,
    /// How well each camera lined up the twin with the arm at the last pose it stood still at: the share of the arm
    /// near yellow, when, and at how many poses in a row it was low.
    alignment: std::collections::HashMap<String, (f64, Instant, u32)>,
    /// A whole picture is wanted to look at the arm standing still.
    want_look: bool,
    /// Clicks on the spike's tip to check the cameras with, which do not change them.
    tip_checks: Vec<camera::TipSighting>,
    /// The last look for the tool plate's bolts and rim: the camera's name, the picture's size, and what was found.
    bolts: Option<(String, [usize; 2], crate::flange::Finding, crate::flange::Rim)>,
    /// The next click on the picture is one of those.
    tip_check_click: bool,
    /// The route being played on the twin, if one is.
    preview: Option<RoutePreview>,
    /// The robot's moves, as seen on the stream.
    moves: crate::moves::Watch,
    /// A move from those played again on the twin: which (when it began), how far into it, and whether it plays.
    replay: Option<(u64, f64, bool)>,
    /// The list of keys and mouse actions is open.
    help_open: bool,
    /// Moving about with the keyboard: the focused control is outlined, until the mouse is used.
    keyboard_nav: bool,
    /// The picture's view, small and grey, to know which camera shows it.
    view_thumb: Vec<u8>,
    /// Points on the robot's surface, to draw it on the picture: part, and where in its frame.
    cam_dots: Vec<(usize, V3)>,
    /// What the next click on the picture is: the spike's tip or a joint.
    cam_mark: camera::Mark,
    /// Pictures of the arm standing still, by camera name, and how many came since the camera was last made better.
    arm_pics: std::collections::HashMap<String, (Vec<camera::ArmPicture>, usize)>,
    /// What the last try at making each camera better by the arm came to, by camera name.
    arm_tried: std::collections::HashMap<String, String>,
    /// The joints the arm has stood still at, since when, and whether its picture there was looked at.
    still: Option<(Joints, Instant, bool)>,
    /// Take arm picture was pressed.
    arm_take: bool,
    /// The picture tour: where its poses come from (none: around the arm), a press of Start or Stop, the camera it is
    /// for, and the next step, held back until the picture at this stop is taken (or given up on) since then.
    tour_from: Option<String>,
    /// The picture tour's own stops: the arm's Z their heights are counted from, and that a move of it stopped short,
    /// so they are counted again from the arm's Z once it is read.
    tour_base_z: Option<f64>,
    tour_rebase: bool,
    tour_press: Option<bool>,
    tour_cam: String,
    tour_wait: Option<(Next, Instant)>,
    tour_kept: bool,
    /// The tour waits at each stop for a click on the spike's tip instead of an arm picture; the click came; skip the
    /// stop without one.
    tour_click: bool,
    /// The camera number the jog panel shows, as of this frame.
    panel_cam: Option<u32>,
    /// The waypoints, for AI tools.
    mcp_waypoints: Arc<Mutex<Vec<Waypoint>>>,
    tour_clicked: bool,
    tour_skip: bool,
    /// The window's title as last set, to set it only when it changes.
    title: String,
    /// A camera being made better from them: its name, its clicks then, and the answer.
    arm_job: Option<(String, Vec<camera::Point>, usize, Receiver<CameraJobResult>)>,
    /// The plate being surveyed for a camera again, how far along it is, and the answer: the survey and from how many
    /// calibrations.
    survey_job: Option<(String, Arc<std::sync::atomic::AtomicU32>, Receiver<SurveyAnswer>)>,
    /// Earlier pictures being looked for, to work a camera out from them again.
    earlier_job: Option<EarlierJob>,
    /// Calibrating this camera automatically in its reset view; the tour's pictures work it out from the start; the job
    /// running is the one that works it out.
    auto_cal: Option<String>,
    camera_reset_wait: bool,
    /// A camera whose lens was just set or forgotten: worked out again from its pictures, if they are still there.
    lens_set: Option<usize>,
    /// The lens of the camera whose zoom is being edited, as it was when the edit began.
    lens_before: Option<(usize, Option<f64>)>,
    auto_job: bool,
    /// The zoom of a camera that is calibrated before it is set up, if known.
    new_cam_zoom: Option<f64>,
    /// How far along working it out is, 0 to 1, as the bits of an f32.
    auto_progress: Arc<std::sync::atomic::AtomicU32>,
    texture: Option<egui::TextureHandle>,
    texture_t: f64,
    teach: [String; 6],
    teach_result: String,
    /// Show only chat that names a position, or that comes from bots and streamers.
    chat_filter: ChatFilter,
    /// A chat message being written, and the channel it goes to (its id).
    say_text: String,
    say_channel: Option<String>,

    pad_view: PadView,
    /// Unrounded target while the controller moves it.
    /// The last plan that was checked against the joint limits, and the one being checked.
    plan: Option<(PlanFor, limits::Plan)>,
    plan_job: Option<Receiver<(PlanFor, limits::Plan)>>,
    /// The planned paths to draw, what they are for, and the ones being worked out.
    paths: Option<(PathsFor, Paths)>,
    paths_job: Option<Receiver<(PathsFor, Paths)>>,
    pad_target: [Option<f64>; 6],
    /// Name in the field for saving bindings.
    pad_name: String,
    /// What happened to the bindings last, and whether it went well.
    pad_note: (String, bool),
    /// Bindings and saved sets before and after the last change made as a whole.
    pad_undo: Option<[PadSets; 2]>,
    pad_file: Option<Receiver<anyhow::Result<bindings::Done>>>,

    updater: Updater,
    backup_file: Option<Receiver<anyhow::Result<files::Done<Backup>>>>,
    /// A backup that was opened, waiting for the user to confirm the restore.
    backup_open: Option<Backup>,
    /// What happened to the last backup or restore, and whether it went well.
    backup_note: (String, bool),
    /// When the diagnostics were last copied, to say so for a moment.
    copied_at: f64,
}

impl App {
    pub fn new(cc: &eframe::CreationContext<'_>, opts: Options) -> anyhow::Result<Self> {
        style(&cc.egui_ctx);
        let mut notes: Vec<(Level, String)> = Vec::new();
        let mut dir = Some(opts.config_dir.clone());
        std::fs::create_dir_all(&opts.config_dir)?;
        let bank = DigitBank::open(Some(opts.config_dir.join("digits.npz")));
        let mut first_start = false;
        let cfg = match Config::load(&opts.config_dir) {
            Ok(Some(c)) => c,
            Ok(None) => {
                first_start = true;
                Config::default()
            }
            Err(e) => {
                notes.push((Level::Bad, format!("{e:#}. Using defaults; changes will not be saved.")));
                dir = None;
                Config::default()
            }
        };

        cc.egui_ctx.set_zoom_factor(ui_scale(cfg.settings.ui_scale));
        let mut core = Core::new(cfg.settings.clone(), cfg.level);
        if let Some(d) = &dir {
            core.keep_refusals_in(d.join(crate::refusals::FILE));
        }
        (core.table, core.banner) = (cfg.table, cfg.banner);
        core.pad_cfg = cfg.pad.clone();
        for (l, t) in notes {
            core.log(l, t);
        }
        if opts.sim {
            let start = cfg.waypoints.first().map_or([60.0, 0.0, -18.0, 180.0, -3.0, 0.0], |w| w.pose);
            core.sim = Some(Sim::new(start, cfg.level));
            core.log(Level::Info, "Simulation: nothing is sent to the real robot.");
        } else {
            core.listen(cfg.settings.bridge_port, 0.0);
            if let Some(path) = &opts.image {
                core.capture = Some(Capture::still(crate::capture::load_still(path)?));
            } else if let Some(s) = cfg.discord.as_ref().filter(|_| cfg.use_discord) {
                core.use_discord(s);
            } else if screens::session() {
                core.capture = cfg.x11_target.clone().map(|t| Capture::start(Source::Screen(t)));
            } else if let Some(token) = &cfg.capture_token {
                core.capture = Some(Capture::start(Source::Portal(Some(token.clone()))));
            }
        }

        let cloth = Cloth::new();
        let renderer = cc.gl.as_ref().and_then(|gl| match Renderer::new(gl) {
            Ok(r) => Some(Arc::new(Mutex::new(r))),
            Err(e) => {
                core.log(Level::Bad, format!("No 3D view: {e}"));
                None
            }
        });

        let (core, bank) = (Arc::new(Mutex::new(core)), Arc::new(Mutex::new(bank)));
        let ctx = cc.egui_ctx.clone();
        core::spawn(&core, &bank, move || ctx.request_repaint());
        let ctx = cc.egui_ctx.clone();
        gamepad::spawn(&core, move || ctx.request_repaint());
        // AI tools reach the copy that holds the settings' lock.
        let mcp_waypoints = Arc::new(Mutex::new(cfg.waypoints.clone()));
        if RUNNING.get().is_some()
            && let Err(e) = crate::mcp::listen(&opts.config_dir, core.clone(), mcp_waypoints.clone())
        {
            core.lock().unwrap().log(Level::Warn, format!("AI tools cannot reach the app: {e}"));
        }
        let history = crate::undo::History::new((cfg.waypoints.clone(), cfg.routes.clone(), cfg.objects.clone()));
        let setup_wizard = (dir.is_some() && !opts.sim && !cfg.setup_wizard_done)
            .then(|| SetupWizard { plugin_video: cfg.use_discord, ..SetupWizard::default() });
        let tab = if setup_wizard.is_some() { Tab::Setup } else { Tab::Move };
        Ok(Self {
            core,
            bank,
            // Anything taken over on the first start still has to be written.
            saved: if first_start { Config::default() } else { cfg.clone() },
            cfg,
            save_at: 0.0,
            dir,
            renderer,
            sheet: (Arc::new(cloth.vertices()), cloth.version),
            cloth,
            camera: Camera::default(),
            tab,
            settings_open: false,
            port_text: String::new(),
            q_vis: [0.0, 0.0, 0.0, 0.0, -0.6, 0.0],
            q_speed: 0.0,
            trail: vec![],
            trail_seq: 0,
            last_t: clock(),
            follow: false,
            fields: Default::default(),
            relative: false,
            by_joints: false,
            drag_tip: false,
            grab: None,
            joints_dirty: false,
            joint_fields: [0.0; 6],
            joint_note: (String::new(), true),
            joints_for: Default::default(),
            ghost: None,
            move_path: None,
            ai_prompt: String::new(),
            ai_note: String::new(),
            ai_waits: None,
            ai_reply: None,
            waypoint_name: String::new(),
            route_sel: None,
            route_name: String::new(),
            run: None,
            route_legs: None,
            route_job: None,
            setup_file: None,
            setup_wizard,
            ollama_check: None,
            ollama_check_job: None,
            setup_note: Default::default(),
            import: None,
            selected: None,
            item_name: String::new(),
            item_depth: 3.0,
            item_sel: None,
            hole_ends: [None; 2],
            pick_job: None,
            draft: None,
            map_error: String::new(),
            learn_frames: Default::default(),
            mapping_mode: MappingMode::Plane,
            map_found: Vec::new(),
            pick: Pick::Table,
            x11_targets: vec![],
            drag_from: None,
            cam_sel: None,
            cam_name: String::new(),
            cam_clicking: false,
            plate_corner_capture: None,
            base_draw: None,
            view_zoom: 1.0,
            view_mid: vec2(0.5, 0.5),
            help_open: false,
            keyboard_nav: false,
            preview: None,
            moves: Default::default(),
            replay: None,
            alignment: Default::default(),
            want_look: false,
            tip_checks: Vec::new(),
            bolts: None,
            tip_check_click: false,
            history,
            view_thumb: Vec::new(),
            cam_dots: Vec::new(),
            cam_mark: camera::Mark::Tip,
            arm_pics: Default::default(),
            arm_tried: Default::default(),
            still: None,
            arm_take: false,
            tour_from: None,
            tour_base_z: None,
            tour_rebase: false,
            tour_press: None,
            tour_cam: String::new(),
            tour_wait: None,
            tour_kept: false,
            tour_click: false,
            panel_cam: None,
            mcp_waypoints,
            tour_clicked: false,
            tour_skip: false,
            title: String::new(),
            arm_job: None,
            survey_job: None,
            earlier_job: None,
            auto_cal: None,
            camera_reset_wait: false,
            lens_set: None,
            lens_before: None,
            auto_job: false,
            new_cam_zoom: None,
            auto_progress: Arc::default(),
            texture: None,
            texture_t: 0.0,
            teach: Default::default(),
            teach_result: String::new(),
            chat_filter: ChatFilter::All,
            say_text: String::new(),
            say_channel: None,
            pad_view: PadView::default(),
            plan: None,
            plan_job: None,
            paths: None,
            paths_job: None,
            pad_target: [None; 6],
            pad_name: String::new(),
            pad_note: Default::default(),
            pad_undo: None,
            pad_file: None,
            updater: Updater::new(Install::detect()),
            backup_file: None,
            backup_open: None,
            backup_note: Default::default(),
            copied_at: f64::NEG_INFINITY,
        })
    }

    // ---------------------------------------------------------------- targets

    fn target(&self, pose: Option<Pose>) -> Result<Target, String> {
        let mut t: Target = [None; 6];
        for i in 0..6 {
            let raw = self.fields[i].trim().replace(',', ".").replace('−', "-");
            if raw.is_empty() {
                continue;
            }
            let mut v: f64 =
                raw.parse().ok().filter(|v: &f64| v.is_finite()).ok_or(format!("{raw} is not a number"))?;
            if self.relative {
                v += pose.ok_or("Relative moves need a readable pose")?[i];
            }
            if i < 3 && v.abs() > 150.0 {
                return Err(format!("{} = {v} is out of range", AXES[i]));
            }
            t[i] = Some(if i < 3 { v } else { wrap180(v) });
        }
        Ok(whole_orientation(t, pose.as_ref()))
    }

    /// A relative target, and angles left to keep, follow the pose. Once a move to it starts, it is where the move goes:
    /// show that, so that it stays put while the robot gets there instead of running ahead.
    fn hold_target(&mut self, t: &Target) {
        self.set_fields(t);
    }

    /// The rings of the typed joints, while By joints is on: joint, middle, axis and size, in the base frame.
    fn rings(&self) -> Vec<(usize, V3, V3, f64)> {
        if !self.by_joints {
            return vec![];
        }
        let fk = k::forward(&self.joint_fields.map(f64::to_radians));
        // J4 turns the wrist about the forearm: its ring is on the forearm just short of the wrist, which is what it
        // turns. J6 turns the tool plate at the end of the wrist. Their axes cross the others elsewhere.
        let flange = fk.frames[6].fixed_view::<3, 1>(0, 3).into_owned();
        let wrist = fk.joint_pos[4] - fk.joint_axis[3] * J4_BEFORE_WRIST_M;
        let at = |i: usize| match i {
            3 => wrist,
            5 => flange,
            _ => fk.joint_pos[i],
        };
        (0..6).map(|i| (i, at(i), fk.joint_axis[i], RING_M[i])).collect()
    }

    /// The target's tip, while Drag tip is on: the typed X, Y and Z, the robot's where one is empty, base frame.
    fn tip_handle(&self, pose: Option<Pose>) -> Option<V3> {
        if !self.drag_tip {
            return None;
        }
        let pose = pose?;
        let at: [f64; 3] = std::array::from_fn(|i| match self.fields[i].trim().parse::<f64>() {
            Ok(v) if self.relative => pose[i] + v,
            Ok(v) => v,
            Err(_) => pose[i],
        });
        Some(k::world_to_base(at))
    }

    /// A press on a handle starts dragging it. True if one was grabbed.
    fn grab_handle(
        &mut self,
        ui: &Ui,
        resp: &egui::Response,
        core: &Core,
        pose: Option<Pose>,
        view: &model::View,
        vrect: egui::Rect,
    ) -> bool {
        if !resp.drag_started_by(egui::PointerButton::Primary) || core.guide.active() {
            return false;
        }
        let Some(o) = ui.input(|i| i.pointer.press_origin()) else { return false };
        let (x, y) = ((o.x - vrect.min.x) as f64, (o.y - vrect.min.y) as f64);
        let near = |v: &V3| view.project(v).map(|[a, b]| (a as f64 - x).hypot(b as f64 - y));
        // The tip first: it is small, and may be inside a ring.
        if let Some(tip) = self.tip_handle(pose).filter(|t| near(t).is_some_and(|d| d < 14.0)) {
            let up = ui.input(|i| i.modifiers.shift);
            let from = view.on_plane(x, y, &tip, &V3::z());
            if self.relative {
                // Absolute from here on: the drag says where, not how far.
                let p = pose.expect("the tip needs a pose");
                for i in 0..6 {
                    if let Ok(v) = self.fields[i].trim().parse::<f64>() {
                        self.fields[i] = fmt_axis(i, p[i] + v);
                    }
                }
                self.relative = false;
            }
            self.grab = Some(Grab::Tip { start: tip, from, from_px: [x, y], up });
            return true;
        }
        let hit = self
            .rings()
            .into_iter()
            .filter_map(|(i, c, axis, r)| {
                let pts = ring_points(&c, &axis, r);
                let d = pts.windows(2).map(|w| (w[0], w[1])).filter_map(|(a, b)| {
                    let (a, b) = (view.project(&a)?, view.project(&b)?);
                    Some(point_to_segment([x, y], a, b))
                });
                d.fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.min(v)))).map(|d| (d, i, c, axis))
            })
            .filter(|(d, ..)| *d < 9.0)
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let Some((_, i, c, axis)) = hit else { return false };
        self.grab = Some(Grab::Joint {
            i,
            start_deg: self.joint_fields[i],
            start_round: ring_round(view, x, y, &c, &axis),
            start_x: o.x,
        });
        true
    }

    /// While a handle is dragged, move what it holds; let go, drop it.
    fn drag_handle(&mut self, ui: &Ui, core: &Core, pose: Option<Pose>, view: &model::View, vrect: egui::Rect) {
        let Some(grab) = self.grab else { return };
        let (down, at) = ui.input(|i| (i.pointer.primary_down(), i.pointer.interact_pos()));
        if !down || core.guide.active() {
            self.grab = None;
            return;
        }
        let Some(at) = at else { return };
        let (x, y) = ((at.x - vrect.min.x) as f64, (at.y - vrect.min.y) as f64);
        match grab {
            Grab::Joint { i, start_deg, start_round, start_x } => {
                let rings = self.rings();
                let Some(&(_, c, axis, _)) = rings.get(i) else { return self.grab = None };
                let turn = match (start_round, ring_round(view, x, y, &c, &axis)) {
                    (Some(a), Some(b)) => wrap180((b - a).to_degrees()),
                    // Seen edge on: by how far across the mouse went.
                    _ => (at.x - start_x) as f64 * 0.4,
                };
                let (lo, hi) = k::joint_limits_deg();
                let deg = ((start_deg + turn) * 2.0).round() / 2.0;
                let deg = deg.clamp(lo[i], hi[i]);
                if deg != self.joint_fields[i] {
                    self.joint_fields[i] = deg;
                    self.joints_dirty = true;
                }
            }
            Grab::Tip { start, from, from_px, up } => {
                let shift = ui.input(|i| i.modifiers.shift);
                if shift != up {
                    // Shift pressed or let go during the drag: on from where the tip is now, the other way.
                    let Some(now) = self.tip_handle(pose) else { return };
                    let from = view.on_plane(x, y, &now, &V3::z());
                    self.grab = Some(Grab::Tip { start: now, from, from_px: [x, y], up: shift });
                    return;
                }
                let to = if up {
                    // Up and down by how far the mouse went up the picture, at the tip's distance: this works from any
                    // side, unlike a plane, which a view from above sees edge on.
                    let dz = (from_px[1] - y) * view.metres_per_pixel(&start);
                    V3::new(start.x, start.y, start.z + dz)
                } else {
                    let (Some(from), Some(p)) = (from, view.on_plane(x, y, &start, &V3::z())) else { return };
                    V3::new(start.x + p.x - from.x, start.y + p.y - from.y, start.z)
                };
                let panel = (to - k::world_origin()) / crate::common::INCH;
                for i in 0..3 {
                    self.fields[i] = fmt_axis(i, panel[i]);
                }
            }
        }
    }

    /// The handles: the typed joints' rings and the target's tip.
    fn draw_handles(&self, p: &egui::Painter, view: &model::View, vrect: egui::Rect, pose: Option<Pose>, busy: bool) {
        let at = |v: &V3| view.project(v).map(|[x, y]| vrect.min + vec2(x, y));
        let held = |j: usize| matches!(self.grab, Some(Grab::Joint { i, .. }) if i == j);
        // Labels kept clear of each other and of the tip's handle: each moved down until it is clear.
        let mut taken: Vec<egui::Rect> = Vec::new();
        let tip_at = self.tip_handle(pose).and_then(|t| at(&t));
        if let Some(t) = tip_at {
            taken.push(egui::Rect::from_center_size(t, vec2(24.0, 24.0)));
        }
        let mut label = |text: String, want: egui::Pos2, color: Color32| {
            let galley = p.layout_no_wrap(text, FontId::proportional(12.0), color);
            let mut r = egui::Rect::from_min_size(want, galley.size()).expand(2.0);
            for _ in 0..30 {
                if !taken.iter().any(|t| t.intersects(r)) {
                    break;
                }
                r = r.translate(vec2(0.0, galley.size().y + 2.0));
            }
            taken.push(r);
            p.rect_filled(r, 3.0, Color32::from_black_alpha(140));
            p.galley(r.min + vec2(2.0, 2.0), galley, color);
        };
        // The tip's own words first: they are next to where the mouse is.
        if let (Some(t), Some(Grab::Tip { up, .. })) = (tip_at, self.grab) {
            let text = if up { "up and down" } else { "across (Shift: up and down)" };
            label(text.into(), t + vec2(14.0, 10.0), if busy { MUTED } else { Color32::WHITE });
        }
        for (i, c, axis, r) in self.rings() {
            let color = if busy { MUTED } else { RING_COLORS[i] };
            let width = if held(i) { 3.5 } else { 2.0 };
            let pts: Vec<_> = ring_points(&c, &axis, r).iter().map(at).collect();
            for w in pts.windows(2) {
                if let (Some(a), Some(b)) = (w[0], w[1]) {
                    p.line_segment([a, b], Stroke::new(width, color));
                }
            }
            // At the top of its ring, as seen.
            if let Some(top) = pts.iter().flatten().min_by(|a, b| a.y.total_cmp(&b.y)) {
                label(format!("J{} {:+.1}°", i + 1, self.joint_fields[i]), *top + vec2(4.0, -18.0), color);
            }
        }
        // How to use them, small, in the bottom right corner: the target's numbers are along the bottom left.
        let mut hints = Vec::new();
        if self.drag_tip {
            hints.push("Drag the white handle at the tip: across the floor. Shift + drag: up and down.");
        }
        if self.by_joints {
            hints.push("Drag a joint's ring round to turn it.");
        }
        if !hints.is_empty() {
            hints.push(if busy {
                "The handles wait while a move runs."
            } else {
                "Drag anywhere else to turn the view."
            });
            let font = FontId::proportional(12.0);
            let galley = p.layout(hints.join("\n"), font, TEXT, 380.0);
            let at = vrect.right_bottom() - vec2(10.0, 10.0) - galley.size();
            let back = egui::Rect::from_min_size(at, galley.size()).expand(6.0);
            p.rect_filled(back, 4.0, Color32::from_black_alpha(170));
            p.galley(at, galley, TEXT);
        }
        if let Some(tip) = self.tip_handle(pose).and_then(|t| at(&t)) {
            let color = if busy { MUTED } else { Color32::WHITE };
            let holding = matches!(self.grab, Some(Grab::Tip { .. }));
            p.circle_stroke(tip, if holding { 10.0 } else { 8.0 }, Stroke::new(2.0, color));
            p.circle_filled(tip, 3.0, color);
        }
    }

    /// The joint angles to type the target as, and what the pose they give is like.
    fn joints_ui(&mut self, ui: &mut Ui, core: &Core, running: bool) {
        let (lo, hi) = k::joint_limits_deg();
        let mut changed = false;
        for row in 0..2 {
            ui.horizontal(|ui| {
                for i in row * 3..row * 3 + 3 {
                    ui.add_sized([20.0, 22.0], egui::Label::new(RichText::new(format!("J{}", i + 1)).color(MUTED)));
                    let value = egui::DragValue::new(&mut self.joint_fields[i])
                        .range(lo[i]..=hi[i])
                        .speed(0.5)
                        .max_decimals(1)
                        .suffix("°");
                    changed |= ui.add_enabled(!running, value).changed();
                }
            });
        }
        ui.horizontal(|ui| {
            if ui.add_enabled(!running, egui::Button::new("From the model now")).clicked() {
                self.joint_fields = core.guide.joints.unwrap_or(self.q_vis).map(f64::to_degrees);
                changed = true;
            }
            ui.label(RichText::new("within the joint limits").color(MUTED).size(12.0));
        });
        if changed {
            self.joints_to_fields(core);
        }
        let (text, good) = &self.joint_note;
        if !text.is_empty() {
            ui.colored_label(if *good { MUTED } else { AMBER }, text);
        }
    }

    /// Fill the target in with the pose the typed joints give, and say whether the robot can get there that way.
    fn joints_to_fields(&mut self, core: &Core) {
        let q: Joints = self.joint_fields.map(f64::to_radians);
        let pose = k::pose_of(&q);
        self.set_fields(&pose.map(Some));
        self.joints_for = self.fields.clone();
        let shown: Pose = std::array::from_fn(|i| self.fields[i].parse().unwrap_or(pose[i]));
        let at = format!(
            "X {:+.1} Y {:+.1} Z {:+.1} in, Xa {:+.0}° Ya {:+.0}° Za {:+.0}°",
            shown[0], shown[1], shown[2], shown[3], shown[4], shown[5]
        );
        let off = limits::outside_box(&shown);
        if off > 0.0 {
            self.joint_note =
                (format!("They put the tip at {at}: {off:.1} in outside the box the controller keeps it in."), false);
            return;
        }
        // The robot moves its tip, not its joints: from where the arm is, the model may get there another way.
        let now = core.guide.joints.unwrap_or(self.q_vis);
        let there = k::solve_ik(&k::pose_to_target(&shown), Some(&now));
        let apart: Vec<String> = (0..6)
            .filter(|&i| wrap180((there.q[i] - q[i]).to_degrees()).abs() > 3.0)
            .map(|i| format!("J{} {:+.0}°", i + 1, there.q[i].to_degrees()))
            .collect();
        self.joint_note = if !there.reachable() {
            (format!("They put the tip at {at}, but the model cannot work out how to reach it from here."), false)
        } else if apart.is_empty() {
            (format!("They put the tip at {at}."), true)
        } else {
            (
                format!(
                    "They put the tip at {at}. The robot moves its tip, not its joints, so from where the arm is it \
                     would get there with {}.",
                    apart.join(", ")
                ),
                false,
            )
        };
    }

    fn set_fields(&mut self, t: &Target) {
        self.relative = false;
        self.fields = std::array::from_fn(|i| t[i].map(|v| fmt_axis(i, v)).unwrap_or_default());
    }

    /// The plan with its joint limits checked. That takes too long for every frame, so it is `None` until it is done.
    fn checked_plan(&mut self, ui: &Ui, core: &Core, pose: &Pose, target: &Target) -> Option<limits::Plan> {
        let wanted = (*pose, *target, core.guide.panel.level, core.settings.clone());
        if let Some(done) = self.plan_job.as_ref().and_then(|r| r.try_recv().ok()) {
            self.plan_job = None;
            self.plan = Some(done);
        }
        if let Some((_, plan)) = self.plan.as_ref().filter(|(of, _)| *of == wanted) {
            return Some(plan.clone());
        }
        if self.plan_job.is_none() {
            let (tx, rx) = channel();
            let (near, ctx) = (core.guide.joints, ui.ctx().clone());
            std::thread::spawn(move || {
                let plan = limits::plan(&wanted.0, &wanted.1, wanted.2, &wanted.3, near.as_ref());
                _ = tx.send((wanted, plan));
                ctx.request_repaint();
            });
            self.plan_job = Some(rx);
        }
        None
    }

    /// The route's stops to draw: the running one's, or the one picked.
    fn route_stops(&self) -> Vec<Pose> {
        match &self.run {
            Some(run) => run.steps.iter().map(|s| s.pose).collect(),
            None => {
                let route = self.route_sel.and_then(|i| self.cfg.routes.get(i));
                let ws = route.and_then(|r| r.resolve(&self.cfg.waypoints).ok()).unwrap_or_default();
                ws.iter().map(|w| w.pose).collect()
            }
        }
    }

    /// Keep the planned paths in step: between the route's stops, and from the robot to the target. Planning takes
    /// too long for every frame, so it is done away from the window, and the paths from before are drawn meanwhile.
    fn update_paths(&mut self, ctx: &egui::Context, core: &Core, pose: Option<Pose>) {
        let to_target = match (&self.ghost, pose) {
            (Some((to, _)), Some(from)) if !core.guide.active() => Some((from, *to, core.guide.joints)),
            _ => None,
        };
        let wanted = (self.route_stops(), to_target, core.guide.panel.level, core.settings.clone());
        if let Some(done) = self.paths_job.as_ref().and_then(|r| r.try_recv().ok()) {
            self.paths_job = None;
            self.paths = Some(done);
        }
        if self.paths_job.is_some() || self.paths.as_ref().is_some_and(|(of, _)| *of == wanted) {
            return;
        }
        let (tx, rx) = channel();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let (stops, to_target, level, s) = &wanted;
            let mut legs = Vec::new();
            let mut at = *level;
            for w in stops.windows(2) {
                let plan = limits::plan(&w[0], &w[1].map(Some), at, s, None);
                let (path, after) = crate::planner::tip_path(&w[0], &plan.presses, at);
                legs.push(path);
                at = after;
            }
            let to = match to_target {
                Some((from, to, near)) => {
                    let plan = limits::plan(from, &to.map(Some), *level, s, near.as_ref());
                    crate::planner::tip_path(from, &plan.presses, *level).0
                }
                None => vec![],
            };
            _ = tx.send((wanted, (legs, to)));
            ctx.request_repaint();
        });
        self.paths_job = Some(rx);
    }

    /// Keep the translucent target arm in step with the fields.
    fn update_ghost(&mut self, pose: Option<Pose>, target: &Result<Target, String>) {
        let full = match (pose, target) {
            (Some(p), Ok(t)) if t.iter().any(Option::is_some) => std::array::from_fn(|i| t[i].unwrap_or(p[i])),
            _ => {
                self.ghost = None;
                return self.joints_follow();
            }
        };
        if self.ghost.as_ref().is_none_or(|(p, _)| *p != full) {
            self.ghost = Some((full, k::solve_ik(&k::pose_to_target(&full), Some(&self.q_vis))));
        }
        self.joints_follow();
    }

    /// The typed joints, and their rings, follow a target set some other way: with none, they are the arm's as it is;
    /// set otherwise, the model's joints there. Not while a ring is turned.
    fn joints_follow(&mut self) {
        // With no target they stay with the arm as it moves.
        let none = self.fields.iter().all(|f| f.trim().is_empty());
        if !self.by_joints || matches!(self.grab, Some(Grab::Joint { .. })) || (self.fields == self.joints_for && !none)
        {
            return;
        }
        let q = self.ghost.as_ref().map_or(self.q_vis, |(_, s)| s.q);
        self.joint_fields = q.map(|a| (a.to_degrees() * 10.0).round() / 10.0);
        self.joints_for = self.fields.clone();
        self.joint_note = (String::new(), true);
    }

    // ---------------------------------------------------------------- controller

    /// Move the 3D view and the target with the sticks. Returns true while something is held.
    fn apply_pad(&mut self, core: &Core, dt: f64) -> bool {
        let out = &core.pad.out;
        let [orbit_x, orbit_y, pan_x, pan_y, zoom] = out.view.map(|v| v * dt);
        self.camera.orbit(orbit_x * 220.0, orbit_y * 220.0);
        if pan_x != 0.0 || pan_y != 0.0 {
            self.camera.pan(-pan_x * 500.0, pan_y * 500.0, 800.0);
            self.follow = false;
        }
        self.camera.zoom(zoom * 8.0);

        let target_mode = self.cfg.pad.mode == PadMode::Target && !core.guide.active();
        if target_mode
            && out.jog != [0.0; 6]
            && let Some(pose) = core.obs.pose
            && let Ok(t) = self.target(Some(pose))
        {
            if self.relative {
                self.set_fields(&t);
            }
            for i in (0..6).filter(|&i| out.jog[i] != 0.0) {
                let v = self.pad_target[i].or(t[i]).unwrap_or(pose[i]);
                let v = v + out.jog[i] * dt * if i < 3 { 10.0 } else { 40.0 };
                let v = if i < 3 { v.clamp(-150.0, 150.0) } else { wrap180(v) };
                self.pad_target[i] = Some(v);
                self.fields[i] = fmt_axis(i, v);
            }
        }
        (0..6).filter(|&i| out.jog[i] == 0.0).for_each(|i| self.pad_target[i] = None);
        out.jog != [0.0; 6] || out.view != [0.0; 5]
    }

    fn pad_sets(&self) -> PadSets {
        (Bindings::of(&self.cfg.pad, ""), self.cfg.pad_sets.clone())
    }

    /// Change the bindings as a whole, so that it can be undone.
    fn change_bindings(&mut self, change: impl FnOnce(&mut Self)) {
        let before = self.pad_sets();
        change(self);
        self.pad_undo = Some([before, self.pad_sets()]);
    }

    fn use_bindings(&mut self, b: &Bindings) {
        b.apply(&mut self.cfg.pad);
        self.pad_name = if b.name == bindings::DEFAULT { String::new() } else { b.name.clone() };
        let warn = if b.can_abort() { "" } else { " They have no button for ABORT." };
        self.pad_note = (format!("Using “{}”.{warn}", b.name), b.can_abort());
    }

    fn import_bindings(&mut self, b: Bindings) {
        self.change_bindings(|app| {
            let name = bindings::add(&mut app.cfg.pad_sets, b.clone());
            app.use_bindings(&b.named(name));
        });
        self.pad_note.0.insert_str(0, "Imported. ");
    }

    /// Choose, save, export and import sets of bindings.
    fn bindings_row(&mut self, ui: &mut Ui) {
        if let Some(done) = self.pad_file.as_ref().and_then(|r| r.try_recv().ok()) {
            self.pad_file = None;
            match done {
                Ok(bindings::Done::Opened(b)) => self.import_bindings(*b),
                Ok(bindings::Done::Saved(path)) => self.pad_note = (format!("Exported to {}", path.display()), true),
                Ok(bindings::Done::Cancelled) => {}
                Err(e) => self.pad_note = (format!("That did not work: {e:#}."), false),
            }
        }
        let dropped = ui.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_path_buf()));
        if let Some(path) = dropped {
            match bindings::read(&path) {
                Ok(b) => self.import_bindings(b),
                Err(e) => self.pad_note = (format!("That did not work: {e:#}."), false),
            }
        }

        let default = Bindings::of(&PadConfig::default(), bindings::DEFAULT);
        let in_use = |b: &&Bindings| b.matches(&self.cfg.pad);
        let sets = &self.cfg.pad_sets;
        let current = sets.iter().filter(in_use).find(|b| b.name == self.pad_name);
        let current = current.or(Some(&default).filter(in_use)).or(sets.iter().find(in_use)).map(|b| b.name.clone());
        ui.horizontal_wrapped(|ui| {
            ui.label("Bindings");
            let mut pick = None;
            let shown = current.as_deref().unwrap_or("Not saved");
            egui::ComboBox::from_id_salt("pad-set").width(150.0).selected_text(shown).show_ui(ui, |ui| {
                for b in [&default].into_iter().chain(&self.cfg.pad_sets) {
                    if ui.selectable_label(current.as_ref() == Some(&b.name), &b.name).clicked() {
                        pick = Some(b.clone());
                    }
                }
            });
            if let Some(b) = pick {
                self.change_bindings(|app| app.use_bindings(&b));
            }

            ui.separator();
            ui.add(egui::TextEdit::singleline(&mut self.pad_name).hint_text("Name").desired_width(130.0));
            let name = bindings::clean_name(&self.pad_name);
            let saved = self.cfg.pad_sets.iter().find(|b| b.name == name);
            let exists = saved.is_some();
            let news = saved.is_none_or(|b| !b.matches(&self.cfg.pad));
            let can_save = !name.is_empty() && name != bindings::DEFAULT && news;
            let label = if exists { "Save over it" } else { "Save" };
            if ui
                .add_enabled(can_save, egui::Button::new(label))
                .on_disabled_hover_text("Type a new name, or change the bindings first")
                .clicked()
            {
                let b = Bindings::of(&self.cfg.pad, &name);
                self.change_bindings(|app| bindings::keep(&mut app.cfg.pad_sets, b));
                self.pad_note = (format!("Saved as “{name}”."), true);
                self.pad_name = name.clone();
            }
            if ui.add_enabled(exists, egui::Button::new("Delete")).clicked() {
                self.change_bindings(|app| app.cfg.pad_sets.retain(|b| b.name != name));
                self.pad_note = (format!("Deleted “{name}”. The controller still works as before."), true);
            }

            ui.separator();
            let idle = self.pad_file.is_none();
            let ctx = ui.ctx().clone();
            let mut start = |job: Box<dyn FnOnce() -> anyhow::Result<bindings::Done> + Send>| {
                let (tx, rx) = channel();
                let ctx = ctx.clone();
                std::thread::spawn(move || {
                    _ = tx.send(job());
                    ctx.request_repaint();
                });
                self.pad_file = Some(rx);
            };
            if ui.add_enabled(idle, egui::Button::new("Export…")).on_hover_text("Save them as a file").clicked() {
                let name = [current.unwrap_or_default(), name].into_iter().find(|n| !n.is_empty());
                let b = Bindings::of(&self.cfg.pad, name.as_deref().unwrap_or("Bindings"));
                let dir = self.dir.clone().unwrap_or_else(config::dir).join("bindings");
                start(Box::new(move || bindings::export(&b, &dir)));
            }
            if ui.add_enabled(idle, egui::Button::new("Import…")).on_hover_text("Use bindings from a file").clicked()
            {
                start(Box::new(bindings::import));
            }

            // Only as long as nothing else was changed since.
            if self.pad_undo.as_ref().is_some_and(|[before, after]| *after == self.pad_sets() && before != after)
                && ui.button("Undo").clicked()
                && let Some([(b, sets), _]) = self.pad_undo.take()
            {
                b.apply(&mut self.cfg.pad);
                self.cfg.pad_sets = sets;
                self.pad_note = ("Undone.".into(), true);
            }
            let (text, good) = &self.pad_note;
            ui.colored_label(if *good { MUTED } else { AMBER }, text);
        });
    }

    fn controller_page(&mut self, ui: &mut Ui, core: &mut Core) {
        let held = core.pad.out.layer;
        let layer = if held == Layer::Position { self.pad_view.layer } else { held };
        egui::Panel::top("pad-bar").frame(egui::Frame::new().fill(PANEL).inner_margin(10)).show(ui, |ui| {
            let c = &mut self.cfg.pad;
            ui.horizontal(|ui| {
                if ui.button("‹ Back").clicked() {
                    self.tab = Tab::Move;
                }
                ui.checkbox(&mut c.enabled, "Use controller");
                let shown = c.device.clone().unwrap_or_else(|| match &core.pad.state {
                    Some(s) => format!("Automatic: {}", s.name),
                    None => "Automatic".into(),
                });
                egui::ComboBox::from_id_salt("pad").width(240.0).selected_text(shown).show_ui(ui, |ui| {
                    ui.selectable_value(&mut c.device, None, "Automatic (the one being used)");
                    for n in &core.pad.names {
                        ui.selectable_value(&mut c.device, Some(n.clone()), n);
                    }
                });
                match (&core.pad.error, &core.pad.state) {
                    (Some(e), _) => ui.colored_label(RED, e),
                    (None, None) => ui.colored_label(AMBER, "Not connected"),
                    _ => ui.colored_label(GREEN, "Connected"),
                };
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let abort = egui::Button::new(RichText::new("ABORT").strong().color(Color32::WHITE))
                        .fill(Color32::from_rgb(0xb3, 0x2b, 0x24));
                    if ui.add_sized([110.0, 28.0], abort).clicked() {
                        core.abort();
                    }
                });
            });
            ui.horizontal_wrapped(|ui| {
                ui.label("Jogging");
                ui.selectable_value(&mut c.mode, PadMode::Target, "moves the target only")
                    .on_hover_text("Nothing is sent to the robot until you start the move yourself");
                ui.selectable_value(&mut c.mode, PadMode::Press, "presses the panel").on_hover_text(
                    "Moves the robot: panel presses for as long as a stick or button is held, each axis again once \
                     its last move should be done",
                );
                ui.separator();
                ui.label("Stick threshold");
                ui.add(egui::DragValue::new(&mut c.threshold).range(0.1..=0.95).speed(0.01));
                ui.add_enabled_ui(c.mode == PadMode::Press, |ui| {
                    ui.label("Presses at least");
                    ui.add(egui::DragValue::new(&mut c.repeat).range(0.3..=10.0).speed(0.02).suffix(" s"))
                        .on_hover_text(
                            "Never less than the least time between presses in the settings. A held axis is \
                             pressed again only once the robot should be done with its last press, from the joint \
                             speeds; several held axes take turns.",
                        );
                    ui.label("apart");
                    ui.checkbox(&mut c.wait_idle, "Wait for the robot to stop");
                });
            });
            self.bindings_row(ui);
            ui.horizontal(|ui| {
                ui.label("Sticks");
                for l in Layer::ALL {
                    if ui.selectable_label(layer == l, l.name()).clicked() {
                        self.pad_view.layer = l;
                    }
                }
                ui.colored_label(
                    MUTED,
                    "The sticks switch to Angle or View while that “hold” button is down. Buttons always do the same.",
                );
            });
        });
        egui::Panel::bottom("pad-log").frame(egui::Frame::new().fill(PANEL).inner_margin(8)).show(ui, |ui| {
            let text = core.log.back().map_or("", |l| l.text.as_str());
            ui.colored_label(MUTED, text);
        });
        egui::CentralPanel::default().frame(egui::Frame::new().fill(BG)).show(ui, |ui| {
            self.pad_view.show(ui, &mut self.cfg.pad, core.pad.state.as_ref(), layer);
        });
    }

    // ---------------------------------------------------------------- drawn arm

    /// Ease the drawn arm towards the solved joints. Returns true while it is moving.
    fn animate(&mut self, live: Option<&IkSolution>, dt: f64) -> bool {
        let Some(live) = live else { return false };
        let goal = k::unwrap_to(live.q, Some(&self.q_vis));
        let diff: Joints = std::array::from_fn(|i| goal[i] - self.q_vis[i]);
        let biggest = diff.iter().fold(0.0f64, |m, d| m.max(d.abs()));
        if biggest < 2e-4 {
            self.q_speed = 0.0;
            return false;
        }
        let s = &self.cfg.settings;
        let smooth = s.pose_smoothing.clamp(0.05, 1.0);
        let wanted = s.viz_deg_s.to_radians().min(biggest * (4.0 + 12.0 * smooth));
        let accel = (120.0 + 180.0 * smooth).to_radians() * dt;
        self.q_speed += (wanted - self.q_speed).clamp(-accel, accel);
        let step = (self.q_speed * dt / biggest).min(1.0);
        (0..6).for_each(|i| self.q_vis[i] += diff[i] * step);
        true
    }

    fn viewport(&mut self, ui: &mut Ui, core: &Core, raw_pose: Option<Pose>, picture: Option<Arc<Frame>>) {
        let (rect, resp) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        resp.widget_info(|| {
            egui::WidgetInfo::labeled(egui::Role::Image, true, "The robot in 3D: drag to turn, scroll to zoom")
        });
        let p = ui.painter_at(rect);
        p.rect_filled(rect, 0.0, Color32::from_rgb(0x12, 0x15, 0x1a));

        // With the camera's picture: the twin over it as that camera sees it, or, in 3D, the picture laid on the models and
        // the view free.
        let picture = picture.filter(|_| self.cfg.camera_view);
        // Also looks which camera the stream shows.
        let texture = picture.as_ref().map(|f| self.picture_texture(ui.ctx(), f));
        let fit = self
            .shown_camera(&self.view_thumb)
            .filter(|_| picture.is_some())
            .and_then(|i| Some((self.cfg.cameras[i].fit.clone()?, self.cfg.cameras[i].aspect)))
            .filter(|(f, _)| camera::believable(f));
        let on_camera = picture.as_ref().filter(|_| !self.cfg.camera_projection);
        let note = if !self.cfg.camera_view || fit.is_some() {
            None
        } else if picture.is_none() {
            Some("No picture: share the stream on the Setup tab.")
        } else if self.cfg.cameras.iter().any(|c| c.fit.is_some()) {
            Some("The camera on the stream is not one that is set up: see 4. Cameras on the Setup tab.")
        } else {
            Some("No camera is set up yet: see 4. Cameras on the Setup tab.")
        };
        let (vrect, view) = match (on_camera, texture) {
            (Some(frame), Some(texture)) => {
                let scale = (rect.width() / frame.w as f32).min(rect.height() / frame.h as f32);
                let vrect =
                    Align2::CENTER_CENTER.align_size_within_rect(vec2(frame.w as f32, frame.h as f32) * scale, rect);
                let full = egui::Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0));
                p.image(texture, vrect, full, Color32::WHITE);
                let view = fit.as_ref().map(|(f, a)| f.view(*a, vrect.width() as f64, vrect.height() as f64));
                (vrect, view)
            }
            _ => {
                let d = resp.drag_delta();
                let view = self.camera.view(rect.width() as f64, rect.height() as f64);
                if self.grab.is_some() || self.grab_handle(ui, &resp, core, raw_pose, &view, rect) {
                    // A handle is dragged, not the view.
                } else if resp.dragged_by(egui::PointerButton::Primary) && !ui.input(|i| i.modifiers.shift) {
                    self.camera.orbit(d.x as f64, d.y as f64);
                } else if resp.dragged() {
                    self.camera.pan(d.x as f64, d.y as f64, rect.height() as f64);
                    self.follow = false;
                }
                if resp.hovered() {
                    self.camera.zoom(ui.input(|i| i.smooth_scroll_delta().y) as f64 / 50.0);
                }
                (rect, Some(self.camera.view(rect.width() as f64, rect.height() as f64)))
            }
        };
        let on_camera = on_camera.is_some();
        let show_note = || {
            let Some(text) = note else { return };
            p.text(
                rect.center_bottom() + vec2(0.0, -40.0),
                Align2::CENTER_CENTER,
                text,
                FontId::proportional(14.0),
                AMBER,
            );
        };
        let Some(view) = view else {
            show_note();
            return self.view_bar(ui, rect);
        };
        if on_camera && self.grab.is_none() {
            self.grab_handle(ui, &resp, core, raw_pose, &view, vrect);
        }
        self.drag_handle(ui, core, raw_pose, &view, vrect);
        if std::mem::take(&mut self.joints_dirty) {
            self.joints_to_fields(core);
        }
        let mut objects = Vec::new();
        let show_objects = !on_camera || self.cfg.settings.overlay_objects;
        for (i, o) in self.cfg.objects.iter().enumerate().filter(|_| show_objects) {
            model::object_mesh(o, self.selected == Some(i), &mut objects);
        }
        let ghost_color = if self.ghost.as_ref().is_some_and(|g| g.1.reachable()) { GREEN } else { AMBER };

        let scene = Scene {
            view: view.clone(),
            joints: self.q_vis,
            // The route played, if it is; else the target.
            ghost: self.preview_joints().map(|q| (q, [0.35, 0.6, 1.0])).or_else(|| {
                self.ghost
                    .as_ref()
                    .map(|(_, s)| (s.q, [ghost_color.r(), ghost_color.g(), ghost_color.b()].map(|c| c as f32 / 255.0)))
            }),
            objects,
            sheet: self.sheet.clone(),
            axes: self.cfg.settings.show_axes,
            reach: self.cfg.settings.show_reach,
            see_through: on_camera,
            twin_alpha: self.cfg.settings.overlay_alpha,
            robot: !on_camera || self.cfg.settings.overlay_robot,
            picture: fit.filter(|_| !on_camera),
        };
        if let Some(r) = self.renderer.clone() {
            p.add(egui::PaintCallback {
                rect: vrect,
                callback: Arc::new(egui_glow::CallbackFn::new(move |_, painter| {
                    let texture = texture.filter(|_| scene.picture.is_some()).and_then(|t| painter.texture(t));
                    r.lock().unwrap().paint(painter.gl(), &scene, texture);
                })),
            });
        }

        // Over the scene, which would cover it.
        show_note();

        let at = |v: &nalgebra::Vector3<f64>| view.project(v).map(|[x, y]| vrect.min + vec2(x, y));
        let small = FontId::proportional(12.0);
        if self.cfg.settings.show_axes {
            // Each axis by its letter too, not by its colour alone.
            let tip = k::forward(&self.q_vis).tip;
            for (k, name) in ["X", "Y", "Z"].into_iter().enumerate() {
                let mut end = tip;
                end[k] += model::AXIS_LENGTH * 1.12;
                if let Some(e) = at(&end) {
                    let c = model::AXIS_COLORS[k];
                    p.text(
                        e,
                        Align2::CENTER_CENTER,
                        name,
                        FontId::proportional(13.0),
                        Color32::from_rgb(c[0], c[1], c[2]),
                    );
                }
            }
        }
        if on_camera && self.cfg.settings.overlay_base {
            self.base_on_picture(&p, vrect);
        }
        self.draw_handles(&p, &view, vrect, raw_pose, core.guide.active());
        if self.cfg.settings.show_trail {
            for w in self.trail.windows(2) {
                if let (Some(a), Some(b)) = (at(&w[0]), at(&w[1])) {
                    p.line_segment([a, b], Stroke::new(1.5, YELLOW.gamma_multiply(0.6)));
                }
            }
        }
        for o in self.cfg.objects.iter().filter(|o| o.size().is_some()) {
            if let Some(c) = at(&o.center()) {
                p.text(c, Align2::CENTER_CENTER, o.name(), small.clone(), TEXT);
            }
        }
        let picking = self.run.as_ref().filter(|r| r.pick).map(|r| r.name.clone());
        for (i, it) in self.cfg.items.iter().enumerate().filter(|_| show_objects) {
            let lit = self.item_sel == Some(i) || picking.as_deref() == Some(it.name.as_str());
            let color = if lit { YELLOW } else { Color32::from_rgb(0xf0, 0x9a, 0x38) };
            let (a, b) = it.line();
            let base = |v: nalgebra::Vector3<f64>| k::world_to_base([v.x, v.y, v.z]);
            if let (Some(a), Some(b)) = (at(&base(a)), at(&base(b))) {
                // The hole, or the part of the spike in the item, with a circle where the spike may enter.
                p.line_segment([a, b], Stroke::new(3.0, color));
                p.circle_stroke(a, 5.0, Stroke::new(1.5, color));
                if matches!(it.taught, Taught::Hole { .. }) {
                    p.circle_stroke(b, 5.0, Stroke::new(1.5, color));
                }
                p.text(a + vec2(8.0, -8.0), Align2::LEFT_BOTTOM, &it.name, small.clone(), color);
            }
        }
        for end in self.hole_ends.iter().flatten() {
            if let Some(c) = at(&k::world_to_base(*end)) {
                p.circle_filled(c, 4.0, YELLOW);
            }
        }
        let picked: Vec<[f64; 3]> = match (&self.draft, self.selected) {
            (Some(d), _) => parse_points(&d.text).unwrap_or_default(),
            (None, Some(i)) => self.cfg.objects.get(i).map(|o| o.points().to_vec()).unwrap_or_default(),
            _ => vec![],
        };
        for (i, pt) in picked.iter().enumerate() {
            if let Some(c) = at(&k::world_to_base(*pt)) {
                p.circle_filled(c, 4.0, YELLOW);
                p.text(c + vec2(7.0, 0.0), Align2::LEFT_CENTER, i + 1, small.clone(), YELLOW);
            }
        }
        // The route loaded, or the one running: its stops at the spike's tip, joined by the paths the planner would
        // take between them, in the target's colour. And the move: from where the robot was to the target.
        let route_color = if self.ghost.is_some() { ghost_color } else { GREEN };
        let stops: Vec<[f64; 3]> = self.route_stops().iter().map(|s| [s[0], s[1], s[2]]).collect();
        let next = self.run.as_ref().map(|r| r.at);
        let spots: Vec<Option<egui::Pos2>> = stops.iter().map(|s| at(&k::world_to_base(*s))).collect();
        let (legs, to_target) = self.paths.as_ref().map(|(_, p)| p.clone()).unwrap_or_default();
        let draw_path = |path: &[[f64; 3]], color: Color32| {
            let points: Vec<Option<egui::Pos2>> = path.iter().map(|s| at(&k::world_to_base(*s))).collect();
            for w in points.windows(2) {
                if let (Some(a), Some(b)) = (w[0], w[1]) {
                    p.line_segment([a, b], Stroke::new(2.0, color.gamma_multiply(0.8)));
                }
            }
        };
        if legs.len() + 1 == stops.len() {
            legs.iter().for_each(|leg| draw_path(leg, route_color));
        } else {
            // Not worked out yet: straight between the stops.
            for w in spots.windows(2) {
                if let (Some(a), Some(b)) = (w[0], w[1]) {
                    p.line_segment([a, b], Stroke::new(2.0, route_color.gamma_multiply(0.5)));
                }
            }
        }
        let path = self.move_path.clone().unwrap_or(to_target);
        draw_path(&path, ghost_color);
        if let Some(start) = path.first().and_then(|s| at(&k::world_to_base(*s))) {
            p.circle_stroke(start, 4.0, Stroke::new(1.5, ghost_color));
        }
        for (i, c) in spots.iter().enumerate() {
            let Some(c) = *c else { continue };
            p.circle_filled(c, 4.5, route_color);
            if next == Some(i) {
                p.circle_stroke(c, 8.0, Stroke::new(2.0, route_color));
            }
            p.text(c + vec2(7.0, -7.0), Align2::LEFT_BOTTOM, i + 1, small.clone(), route_color);
        }
        if let (Some(tip), true) = (at(&k::forward(&self.q_vis).tip), raw_pose.is_some()) {
            p.circle_stroke(tip, 6.0, Stroke::new(2.0, YELLOW));
        }
        if let Some((pose, s)) = &self.ghost {
            if let Some(tip) = at(&k::forward(&s.q).tip) {
                p.circle_stroke(tip, 6.0, Stroke::new(2.0, ghost_color));
            }
            let note = if s.reachable() { "" } else { "   (the model cannot reach this)" };
            let text: Vec<String> = (0..6).map(|i| format!("{} {}", AXES[i], fmt_axis(i, pose[i]))).collect();
            p.text(
                rect.left_bottom() + vec2(14.0, -14.0),
                Align2::LEFT_BOTTOM,
                format!("Target  {}{note}", text.join("  ")),
                FontId::proportional(13.0),
                ghost_color,
            );
        }

        self.view_bar(ui, rect);
    }

    /// View buttons over the 3D view.
    fn view_bar(&mut self, ui: &mut Ui, rect: egui::Rect) {
        let bar = egui::Rect::from_min_size(rect.min + vec2(10.0, 10.0), vec2(rect.width() - 20.0, 28.0));
        ui.scope_builder(egui::UiBuilder::new().max_rect(bar), |ui| {
            ui.horizontal(|ui| {
                ui.toggle_value(&mut self.cfg.camera_view, "On camera").on_hover_text(
                    "The stream's picture with the twin over it, as the camera sees it. Needs the camera set up under \
                     4. Cameras on the Setup tab.",
                );

                if self.cfg.camera_view {
                    ui.toggle_value(&mut self.cfg.camera_projection, "3D Project").on_hover_text(
                        "The camera's picture laid on the robot, the plate, the ground and the objects in the 3D view, \
                         which turns and zooms freely. What the camera cannot see keeps its own colour. Things that are \
                         not modelled lie flat on the ground: they are where they touch it nearest the camera.",
                    );
                }

                let joints = ui.toggle_value(&mut self.by_joints, "Joints").on_hover_text(
                    "Rings on the joints, to turn each by dragging it round: the target is the pose they give. The same \
                     as By joints under Go to pose on the Move tab, where the angles can be typed too.",
                );
                if joints.changed() && self.by_joints {
                    // Taken from the target, or the arm now, on the next frame.
                    self.joints_for = std::array::from_fn(|_| "\0".into());
                }
                ui.toggle_value(&mut self.drag_tip, "Drag tip").on_hover_text(
                    "Drag the target's tip about with the mouse: across the floor, or up and down with Shift held. \
                     The target is filled in as it goes; start the move as usual. With By joints on (Go to pose), \
                     drag a joint's ring to turn it.",
                );
                if self.cfg.camera_view {
                    ui.menu_button("Overlay", |ui| self.overlay_menu(ui)).response.on_hover_text(
                        "What is drawn over the camera's picture, and how",
                    );
                    if let Some((text, low)) = self.shown_camera(&self.view_thumb).and_then(|i| self.alignment_text(i)) {
                        let color = if low { AMBER } else { TEXT };
                        ui.label(RichText::new(text).color(color).size(12.0).background_color(Color32::from_black_alpha(150)));
                    }
                    return;
                }
                for (name, azim, elev) in Camera::PRESETS {
                    if ui.button(name).clicked() {
                        (self.camera.azim, self.camera.elev) = (azim, elev);
                    }
                }
                if ui.button("Reset").clicked() {
                    self.camera = Camera::default();
                    self.follow = false;
                }
                ui.toggle_value(&mut self.follow, "Follow tool");
                ui.toggle_value(&mut self.cfg.settings.show_trail, "Trail");
                ui.toggle_value(&mut self.cfg.settings.show_axes, "Axes");
                ui.toggle_value(&mut self.cfg.settings.show_reach, "Reach").on_hover_text(
                    "Where the robot can reach. Green: where the spike's tip can go pointing straight down, within the \
                     joint limits, outlined every 10° round J1. Orange: the box the robot's controller keeps the tip \
                     in. The tip can go where it is inside both.",
                );
            });
        });
    }

    /// Look at the waypoints, routes and objects for changes, and take Ctrl Z and Ctrl Shift Z (or Ctrl Y) for them.
    /// Not while typing, where the text field takes them, nor while a route or move runs on them.
    fn undo_keys(&mut self, ctx: &egui::Context, core: &mut Core, now: f64) {
        let (undo, redo) = if ctx.egui_wants_keyboard_input() {
            (false, false)
        } else {
            ctx.input_mut(|i| {
                let redo = i.consume_key(egui::Modifiers::COMMAND | egui::Modifiers::SHIFT, egui::Key::Z)
                    || i.consume_key(egui::Modifiers::COMMAND, egui::Key::Y);
                (i.consume_key(egui::Modifiers::COMMAND, egui::Key::Z), redo)
            })
        };
        self.undo_redo(core, undo, redo, now);
    }

    /// Undo or redo, if asked and it can be; then look for changes. Buttons and keys both come here.
    fn undo_redo(&mut self, core: &mut Core, undo: bool, redo: bool, now: f64) {
        if (undo || redo) && (self.run.is_some() || core.guide.active()) {
            core.log(Level::Warn, "Not undone: a route or move is running. Stop it first.");
        } else if undo || redo {
            let back = if undo { self.history.undo() } else { self.history.redo() };
            match back {
                Some((w, r, o)) => {
                    (self.cfg.waypoints, self.cfg.routes, self.cfg.objects) = (w, r, o);
                    self.selected = self.selected.filter(|&i| i < self.cfg.objects.len());
                    self.route_sel = self.route_sel.filter(|&i| i < self.cfg.routes.len());
                    core.log(Level::Info, if undo { "Undone." } else { "Redone." });
                }
                None => core.log(Level::Info, if undo { "Nothing to undo." } else { "Nothing to redo." }),
            }
        }
        let now_is = self.history.current();
        let same = now_is.0 == self.cfg.waypoints && now_is.1 == self.cfg.routes && now_is.2 == self.cfg.objects;
        if !same || self.history.pending() {
            let it = (self.cfg.waypoints.clone(), self.cfg.routes.clone(), self.cfg.objects.clone());
            self.history.look(&it, now);
        }
    }

    /// F1 or ? opens the list of keys and mouse actions; it is also under the ? in the window bar.
    fn keys_help(&mut self, ctx: &egui::Context) {
        if !ctx.egui_wants_keyboard_input() {
            let asked = ctx.input_mut(|i| {
                i.consume_key(egui::Modifiers::NONE, egui::Key::F1)
                    || i.events.iter().any(|e| matches!(e, egui::Event::Text(t) if t == "?"))
            });
            if asked {
                self.help_open = !self.help_open;
            }
        }
        let mut open = self.help_open;
        egui::Window::new("Keys and mouse").open(&mut open).collapsible(false).resizable(false).show(ctx, |ui| {
            let section = |ui: &mut Ui, title: &str, rows: &[(&str, &str)]| {
                ui.label(RichText::new(title).strong());
                egui::Grid::new(title).num_columns(2).spacing([16.0, 4.0]).striped(true).show(ui, |ui| {
                    for (keys, what) in rows {
                        ui.label(RichText::new(*keys).monospace().color(YELLOW));
                        ui.label(*what);
                        ui.end_row();
                    }
                });
                ui.add_space(8.0);
            };
            section(ui, "While a move runs", &[("Esc", "Abort the move"), ("Space", "Pause, or go on")]);
            section(
                ui,
                "Anywhere",
                &[
                    ("Tab, Shift Tab", "Next or previous control; the one in use is outlined"),
                    ("Enter, Space", "Press the outlined control"),
                    ("Ctrl Z", "Undo a change to the waypoints, routes or objects"),
                    ("Ctrl Shift Z, Ctrl Y", "Redo it"),
                    ("Ctrl +, Ctrl −", "Bigger or smaller text and controls"),
                    ("Ctrl 0", "Text and controls as the desktop sets them"),
                    ("F1, ?", "This list"),
                ],
            );
            section(
                ui,
                "3D view",
                &[
                    ("Drag", "Turn the view"),
                    ("Shift drag, right drag", "Move the view"),
                    ("Scroll", "Zoom"),
                    ("Drag a ring", "Turn that joint (Joints on)"),
                    ("Drag the tip", "Move the target across the floor (Drag tip on)"),
                    ("Shift drag the tip", "Move the target up and down"),
                ],
            );
            section(
                ui,
                "Camera picture (Setup tab)",
                &[
                    ("Click", "Mark a point or a corner"),
                    ("Scroll, pinch", "Zoom in about the pointer"),
                    ("Right drag", "Move about when zoomed in"),
                    ("Middle click", "Back to the whole picture"),
                ],
            );
            ui.label(RichText::new("The controller's buttons are on the Controller tab.").color(MUTED).size(12.0));
        });
        self.help_open = open;
    }

    /// Outline the focused control while moving about with the keyboard, so that it is plain which one keys act on.
    fn focus_ring(&mut self, ctx: &egui::Context) {
        let (keys, pointer) = ctx.input(|i| {
            let keys = i.events.iter().any(|e| {
                matches!(
                    e,
                    egui::Event::Key {
                        key: egui::Key::Tab
                            | egui::Key::ArrowUp
                            | egui::Key::ArrowDown
                            | egui::Key::ArrowLeft
                            | egui::Key::ArrowRight,
                        pressed: true,
                        ..
                    }
                )
            });
            (keys, i.pointer.any_pressed())
        });
        if keys {
            self.keyboard_nav = true;
        }
        if pointer {
            self.keyboard_nav = false;
        }
        if self.keyboard_nav
            && let Some(id) = ctx.memory(|m| m.focused())
            && let Some(r) = ctx.read_response(id)
        {
            let painter = ctx.layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::unique("focus-ring")));
            painter.rect_stroke(r.rect.expand(2.0), 4.0, Stroke::new(2.0, YELLOW), egui::StrokeKind::Outside);
        }
    }

    /// What is drawn over a camera's picture: here and on the Setup tab's picture alike.
    fn overlay_menu(&mut self, ui: &mut Ui) {
        let s = &mut self.cfg.settings;
        ui.horizontal(|ui| {
            ui.label("Twin");
            let mut pct = (s.overlay_alpha * 100.0).round();
            if ui.add(egui::Slider::new(&mut pct, 0.0..=95.0).step_by(5.0).suffix(" %")).changed() {
                s.overlay_alpha = pct / 100.0;
            }
        })
        .response
        .on_hover_text("How opaque the twin is over the picture: lower to see the real robot through it");
        ui.checkbox(&mut s.overlay_robot, "Robot");
        ui.checkbox(&mut s.overlay_objects, "Objects and items");
        ui.checkbox(&mut s.overlay_base, "Base outline").on_hover_text(
            "Where the camera puts the robot's base. For a traced outline, pink points are the matched mesh locations \
             and the links show their distance from the green trace.",
        );
        ui.checkbox(&mut s.show_axes, "Tip axes");
        ui.checkbox(&mut s.show_trail, "Trail");
        ui.separator();
        ui.checkbox(&mut s.safe_colors, "Colour-blind-safe colours")
            .on_hover_text("Orange and blue instead of green and pink where colours mean something on the picture");
    }

    // ---------------------------------------------------------------- tabs

    fn move_tab(&mut self, ui: &mut Ui, core: &mut Core, target: &Result<Target, String>) {
        let pose = core.obs.pose;
        let running = core.guide.active();

        self.run_status(ui, core);
        card(ui, "Go to pose", |ui| {
            for row in 0..2 {
                ui.horizontal(|ui| {
                    for i in row * 3..row * 3 + 3 {
                        ui.add_sized([20.0, 22.0], egui::Label::new(RichText::new(AXES[i]).color(MUTED)));
                        ui.add_enabled_ui(!running, |ui| {
                            ui.add_sized(
                                [90.0, 22.0],
                                egui::TextEdit::singleline(&mut self.fields[i]).hint_text("keep"),
                            );
                        });
                    }
                });
            }
            ui.horizontal(|ui| {
                ui.add_enabled(!running, egui::Checkbox::new(&mut self.relative, "Relative"));
                if ui.add_enabled(pose.is_some() && !running, egui::Button::new("Use current")).clicked() {
                    self.set_fields(&pose.unwrap().map(Some));
                }
                if ui.add_enabled(!running, egui::Button::new("Clear")).clicked() {
                    self.fields = Default::default();
                }
                let tip = "Type joint angles instead: the pose they give is worked out and filled in above, and the \
                           robot goes there with its X–Za buttons as usual";
                if ui
                    .add_enabled(!running, egui::Checkbox::new(&mut self.by_joints, "By joints"))
                    .on_hover_text(tip)
                    .changed()
                    && self.by_joints
                {
                    self.joint_fields = core.guide.joints.unwrap_or(self.q_vis).map(f64::to_degrees);
                    self.joints_to_fields(core);
                }
            });
            if self.by_joints {
                self.joints_ui(ui, core, running);
            }
            ui.horizontal(|ui| {
                ui.label("Panel step");
                let from_panel = core.obs.step.is_some();
                ui.add_enabled_ui(!running && !from_panel, |ui| {
                    egui::ComboBox::from_id_salt("step").selected_text(fmt_step(core.guide.panel.level)).show_ui(
                        ui,
                        |ui| {
                            for l in 0..STEP_LEVELS.len() {
                                ui.selectable_value(&mut core.guide.panel.level, l, fmt_step(l));
                            }
                        },
                    );
                });
                ui.label(
                    RichText::new(if from_panel { "read from the panel" } else { "set this to what the panel shows" })
                        .color(MUTED),
                );
            });

            let has_target = target.as_ref().is_ok_and(|t| t.iter().any(Option::is_some));
            let mut plan = vec![];
            let mut checked = None;
            if let (Some(p), Ok(t), false) = (pose, target, running) {
                plan = plan_presses(&p, t, core.guide.panel.level, &core.settings);
                checked = self.checked_plan(ui, core, &p, t).filter(|_| !plan.is_empty());
                plan = checked.as_ref().map_or(plan, |c| c.presses.clone());
            }
            let beyond = checked.as_ref().and_then(|c| c.blocked(&core.settings)).map(str::to_owned);
            if running {
                // The status card below has the details.
            } else if let Err(e) = target {
                ui.colored_label(RED, e);
            } else if pose.is_none() {
                ui.colored_label(MUTED, "Waiting for a readable pose. See Setup.");
            } else if !has_target {
                ui.colored_label(MUTED, "Type where the tool tip should go. Empty fields stay as they are.");
            } else if plan.is_empty() {
                ui.colored_label(GREEN, "Already there.");
            } else {
                ui.label(format!("{} presses", plan.len()));
                ui.label(RichText::new(describe_plan(&plan)).color(MUTED).size(12.0));
                let stop = checked.as_ref().and_then(|c| c.check.as_ref()?.stop.as_deref());
                match (&checked, &beyond, stop) {
                    (None, ..) => ui.colored_label(MUTED, "Checking the joint limits…"),
                    (_, Some(why), _) => ui.colored_label(RED, format!("Too close to a joint limit: {why}")),
                    (.., Some(why)) => ui.colored_label(AMBER, format!("The joint limits are off in Setup. {why}")),
                    (Some(c), ..) if c.check.is_none() => ui.colored_label(
                        AMBER,
                        "The model does not fit the robot's pose, so its joints were not checked.",
                    ),
                    (Some(c), ..) => match c.warning(&core.settings) {
                        Some(n) => ui.colored_label(AMBER, format!("This move brings {}.", n.text())),
                        None => ui.colored_label(MUTED, "All joints stay clear of their limits."),
                    },
                };
            }
            let ready = !plan.is_empty() && beyond.is_none();
            let blocker = core.go_blocker();
            let (state_blocker, role_blocker) = (core.state_blocker(), core.role_blocker());
            ui.horizontal(|ui| {
                if ui
                    .add_enabled(ready && state_blocker.or(role_blocker).is_none(), primary("Guide me"))
                    .on_hover_text("Shows the next button; you press it")
                    .clicked()
                {
                    let t = *target.as_ref().unwrap();
                    self.hold_target(&t);
                    core.start_job(t, Mode::Assist);
                }
                let again = core.vote_asked(clock());
                let label = if again { primary("Yes, press for me") } else { egui::Button::new("Press for me") };
                let auto = ui.add_enabled(ready && blocker.is_none(), label);
                if auto.on_hover_text("Presses the panel buttons itself and checks every move").clicked() {
                    let t = *target.as_ref().unwrap();
                    self.hold_target(&t);
                    core.go(t, clock());
                }
            });
            if let Some(why) = state_blocker {
                ui.colored_label(RED, format!("Moving is blocked: {why}"));
            } else if let (Some(_), None) = (role_blocker, blocker) {
                ui.colored_label(
                    AMBER,
                    "You do not have the Stream Controller role. “Press for me” votes for you first, and starts \
                     when the role comes.",
                );
            } else if let Some(why) = role_blocker.and(blocker) {
                ui.colored_label(RED, format!("Moving is blocked: {why}"));
            } else if let Some(why) = blocker {
                ui.label(RichText::new(format!("“Press for me” is off: {why}")).color(MUTED).size(12.0));
            }
        });

        card(ui, "Progress", |ui| {
            let (title, detail) = &core.guide.banner;
            let color = match title.as_str() {
                "Target reached" | "Picture taken" => GREEN,
                "Needs attention" => RED,
                "Stopped" | "Not started" | "Paused" => AMBER,
                _ if running => YELLOW,
                _ => TEXT,
            };
            ui.label(RichText::new(title).size(18.0).strong().color(color));
            if !detail.is_empty() {
                ui.label(detail);
            }
            if running {
                let (i, n) = core.guide.progress();
                ui.add(egui::ProgressBar::new(i as f32 / n.max(1) as f32).desired_height(6.0).fill(YELLOW));
                ui.horizontal(|ui| {
                    let paused = core.guide.paused();
                    let pause = if paused { primary("Resume") } else { primary("Pause") };
                    let tip = if paused {
                        "Plans again from where the robot is now and carries on (Space)"
                    } else {
                        "Presses nothing more until you resume. The move already sent still finishes (Space)"
                    };
                    if ui.add_sized([110.0, 32.0], pause).on_hover_text(tip).clicked() {
                        core.toggle_pause();
                    }
                    let cancel = egui::Button::new("Cancel").min_size(vec2(80.0, 32.0));
                    if ui.add(cancel).on_hover_text("Ends the job. The move already sent still finishes").clicked() {
                        core.stop_job();
                    }
                    let abort = egui::Button::new(RichText::new("ABORT").strong().color(Color32::WHITE))
                        .fill(Color32::from_rgb(0xb3, 0x2b, 0x24))
                        .min_size(vec2(110.0, 32.0));
                    if ui.add(abort).on_hover_text("Ends the job and stops the robot now (Esc)").clicked() {
                        core.abort();
                    }
                });
                if core.guide.paused() && !core.guide.holding() {
                    ui.colored_label(AMBER, "Pausing: the robot finishes the move it was given.");
                } else if core.guide.banner.0 == "Needs attention" {
                    ui.label(
                        RichText::new(
                            "Nothing more is pressed. Check the robot, then Resume to go on from where it is, \
                             Cancel to end the job, or ABORT to stop the robot.",
                        )
                        .color(MUTED)
                        .size(12.0),
                    );
                }
                ui.horizontal(|ui| {
                    let blind = core.plugin.is_none() && core.sim.is_none();
                    if blind && core.guide.expected().is_some() && ui.add(primary("I pressed it")).clicked() {
                        core.confirm_expected();
                    }
                });
            }
        });

        card(ui, "Panel", |ui| {
            let abort = egui::Button::new(RichText::new("ABORT").strong().color(Color32::WHITE))
                .fill(Color32::from_rgb(0xb3, 0x2b, 0x24));
            if ui.add_sized([ui.available_width(), 32.0], abort).clicked() {
                core.abort();
            }
            let usable = core.press_blocker().is_none()
                && (!running || (core.sim.is_some() && core.guide.mode() == Mode::Assist));
            let next = core.guide.expected();
            ui.add_enabled_ui(usable, |ui| {
                let mut pad = |ui: &mut Ui, name: &str| {
                    let mut b = egui::Button::new(name.replace('-', "−")).min_size(vec2(56.0, 26.0));
                    if next.as_deref() == Some(name) {
                        b = b.stroke(Stroke::new(2.0, YELLOW));
                    }
                    let can = !crate::panel::moves_robot(name) || core.state_blocker().is_none();
                    if ui.add_enabled(can, b).clicked() {
                        core.manual_press(name);
                    }
                };
                egui::Grid::new("jog").spacing([6.0, 6.0]).show(ui, |ui| {
                    for sign in ["+", "-"] {
                        AXES.iter().for_each(|a| pad(ui, &format!("{a}{sign}")));
                        ui.end_row();
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    for b in ["Step+", "Step-", "Safe J23", "Safe J1456", "Back Up"] {
                        pad(ui, b);
                    }
                });
                ui.collapsing("Camera", |ui| {
                    ui.horizontal_wrapped(|ui| {
                        for b in [
                            "Cam Up",
                            "Cam Down",
                            "Cam Left",
                            "Cam Right",
                            "Zoom+",
                            "Zoom-",
                            "Cam Step+",
                            "Cam Step-",
                            "Switch Camera",
                            "Reset Camera",
                        ] {
                            pad(ui, b);
                        }
                    });
                });
            });
        });

        card(ui, "Waypoints", |ui| {
            let route = self.route_sel.filter(|&i| i < self.cfg.routes.len());
            let mut delete = None;
            for i in 0..self.cfg.waypoints.len() {
                ui.horizontal(|ui| {
                    let w = self.cfg.waypoints[i].clone();
                    if ui.add_enabled(!running, egui::Button::new("Load")).clicked() {
                        self.set_fields(&w.pose.map(Some));
                    }
                    if icon_button(ui, "×", "Delete").clicked() {
                        delete = Some(i);
                    }
                    if let Some(r) = route {
                        let tip = format!("Add to the route “{}”", self.cfg.routes[r].name);
                        if icon_button(ui, "+", &tip).clicked() {
                            self.cfg.routes[r].stops.push(w.name.clone());
                        }
                    }
                    let at: Vec<String> = (0..6).map(|i| fmt_axis(i, w.pose[i])).collect();
                    ui.label(&w.name).on_hover_text(at.join("  "));
                });
            }
            if let Some(i) = delete {
                self.cfg.waypoints.remove(i);
            }
            ui.horizontal(|ui| {
                ui.add(egui::TextEdit::singleline(&mut self.waypoint_name).hint_text("Name").desired_width(160.0));
                let name = self.waypoint_name.trim().to_owned();
                let taken = self.cfg.waypoints.iter().any(|w| w.name == name);
                let ok = pose.is_some() && !name.is_empty() && !taken;
                let save = ui.add_enabled(ok, egui::Button::new("Save current pose"));
                if save.on_disabled_hover_text("Needs a readable pose and a new name").clicked() {
                    self.waypoint_name.clear();
                    self.cfg.waypoints.push(Waypoint { name, pose: pose.unwrap() });
                }
            });
            ui.separator();
            self.routes(ui, core, running);
            ui.separator();
            self.setup_files(ui);
        });

        card(ui, "Ask local AI for a pose", |ui| {
            ui.add(
                egui::TextEdit::multiline(&mut self.ai_prompt)
                    .desired_rows(2)
                    .desired_width(f32::INFINITY)
                    .hint_text("e.g. raise the tool 10 inches and level it"),
            );
            ui.horizontal(|ui| {
                let asking = self.ai_reply.is_some() || self.ai_waits.is_some();
                let idle = !asking && !self.ai_prompt.trim().is_empty() && !running;
                if ui.add_enabled(idle, egui::Button::new("Suggest")).clicked() {
                    self.ai_waits = Some(Instant::now());
                }
                ui.add_enabled(!asking, egui::Checkbox::new(&mut self.cfg.settings.ai_look, "Show it the camera"))
                    .on_hover_text(
                        "Sends one picture of the robot stream along with your question, to the AI address in Setup. The \
                         mapped objects are always sent.",
                    );
                if asking {
                    ui.spinner();
                }
            });
            ui.horizontal(|ui| {
                let hint = if self.ai_waits.is_some() {
                    "Waiting for a picture from the camera."
                } else if self.ai_reply.is_some() {
                    "The first answer takes longer: Ollama and the model are started."
                } else {
                    "Only fills in the fields above."
                };
                ui.label(RichText::new(hint).color(MUTED).size(12.0));
            });
            if !self.ai_note.is_empty() {
                ui.label(RichText::new(&self.ai_note).italics());
            }
        });
        self.ask_ai(ui.ctx(), core, pose);
        if let Some(reply) = self.ai_reply.as_ref().and_then(|r| r.try_recv().ok()) {
            self.ai_reply = None;
            match reply {
                Ok(a) if !running => {
                    self.set_fields(&a.target);
                    if !a.info.is_empty() {
                        core.log(Level::Info, format!("AI: {}", a.info));
                    }
                    let why = if a.note.is_empty() { String::new() } else { format!(" It says: {}", a.note) };
                    core.log(Level::Info, format!("The AI suggested a pose. Check it before you start.{why}"));
                    self.ai_note = format!("{}\n{}", a.note, a.info).trim().to_owned();
                }
                Ok(_) => {}
                Err(e) => core.log(Level::Bad, format!("AI: {e:#}")),
            }
        }
    }

    /// Choose, make and run routes through the waypoints.
    fn routes(&mut self, ui: &mut Ui, core: &mut Core, running: bool) {
        let mut sel = self.route_sel.filter(|&i| i < self.cfg.routes.len());
        let (mut undo, mut redo) = (false, false);
        ui.horizontal_wrapped(|ui| {
            ui.label("Route");
            let shown = sel.map_or("None", |i| self.cfg.routes[i].name.as_str()).to_owned();
            egui::ComboBox::from_id_salt("route").width(130.0).selected_text(shown).show_ui(ui, |ui| {
                ui.selectable_value(&mut sel, None, "None");
                for (i, r) in self.cfg.routes.iter().enumerate() {
                    ui.selectable_value(&mut sel, Some(i), &r.name);
                }
            });
            ui.add(egui::TextEdit::singleline(&mut self.route_name).hint_text("New route").desired_width(110.0));
            let name = self.route_name.trim().to_owned();
            let free = !name.is_empty() && !self.cfg.routes.iter().any(|r| r.name == name);
            if ui.add_enabled(free, egui::Button::new("Make")).clicked() {
                self.cfg.routes.push(Route { name, stops: vec![] });
                self.route_name.clear();
                sel = Some(self.cfg.routes.len() - 1);
            }
            if let Some(i) = sel
                && ui.add_enabled(self.run.is_none(), egui::Button::new("Delete route")).clicked()
            {
                self.cfg.routes.remove(i);
                sel = None;
            }
            let free = self.run.is_none() && !running;
            undo = ui
                .add_enabled(free && self.history.can_undo(), egui::Button::new("Undo"))
                .on_hover_text("Undo the last change to the waypoints, routes or objects (Ctrl Z)")
                .clicked();
            redo = ui
                .add_enabled(free && self.history.can_redo(), egui::Button::new("Redo"))
                .on_hover_text("Redo what was undone (Ctrl Shift Z)")
                .clicked();
        });
        if undo || redo {
            self.route_sel = sel;
            self.undo_redo(core, undo, redo, clock());
            sel = self.route_sel;
        }
        self.route_sel = sel;
        let Some(ri) = sel else {
            if self.cfg.routes.is_empty() {
                ui.label(
                    RichText::new("A route goes through waypoints in order, one move at a time.")
                        .color(MUTED)
                        .size(12.0),
                );
            }
            return;
        };
        let route = self.cfg.routes[ri].clone();
        let run_at = self.run.as_ref().filter(|r| !r.pick && r.name == route.name).map(|r| r.at);
        let stops = match route.resolve(&self.cfg.waypoints) {
            Ok(ws) => Some(ws.iter().map(|w| w.pose).collect::<Vec<Pose>>()),
            Err(missing) => {
                ui.colored_label(RED, format!("It goes to “{missing}”, which was deleted. Remove that stop."));
                None
            }
        };
        let from = run_at.unwrap_or(0);
        let legs = stops.as_ref().and_then(|p| self.checked_legs(ui, core, &p[from.min(p.len())..]));
        if route.stops.is_empty() {
            ui.label(RichText::new("Add waypoints with the + next to them.").color(MUTED).size(12.0));
        }
        let (mut remove, mut up) = (None, None);
        for (j, name) in route.stops.iter().enumerate() {
            ui.horizontal(|ui| {
                ui.add_enabled_ui(run_at.is_none(), |ui| {
                    if icon_button(ui, "×", "Remove this stop").clicked() {
                        remove = Some(j);
                    }
                    if icon_button_enabled(ui, j > 0, "▲", "Earlier").clicked() {
                        up = Some(j);
                    }
                });
                let leg = j.checked_sub(from).and_then(|k| legs.as_ref()?.get(k).cloned());
                let (color, tip) = match (run_at, &leg) {
                    (Some(at), _) if j < at => (GREEN, "done".to_owned()),
                    (_, Some(Some(l))) => (
                        match l {
                            Leg::Blocked(_) => RED,
                            Leg::Close(_) | Leg::Unchecked => AMBER,
                            Leg::There | Leg::Clear => GREEN,
                        },
                        l.text(),
                    ),
                    (_, Some(None)) => (MUTED, "checked once the robot's pose is read".to_owned()),
                    _ => (MUTED, "checking the joint limits…".to_owned()),
                };
                let (r, resp) = ui.allocate_exact_size(vec2(10.0, 14.0), Sense::hover());
                ui.painter().circle_filled(r.center(), 4.0, color);
                resp.on_hover_text(&tip);
                let text = format!("{}. {name}", j + 1);
                if run_at == Some(j) {
                    ui.label(RichText::new(text).strong().color(YELLOW)).on_hover_text(tip);
                } else {
                    ui.label(text).on_hover_text(tip);
                }
            });
        }
        if let Some(j) = remove {
            self.cfg.routes[ri].stops.remove(j);
        }
        if let Some(j) = up {
            self.cfg.routes[ri].stops.swap(j - 1, j);
        }
        let blocked = legs.as_ref().and_then(|l| l.iter().flatten().find(|l| l.blocks()).cloned());
        if let Some(l) = &blocked {
            ui.colored_label(RED, format!("A stop is {}.", l.text()));
        }
        match &self.run {
            Some(run) if !run.pick && run.name == route.name => {
                let n = route.stops.len();
                ui.colored_label(
                    YELLOW,
                    format!(
                        "Stop {} of {n}, “{}”, is the target. Start the move above.",
                        run.at + 1,
                        route.stops.get(run.at).map_or("", String::as_str)
                    ),
                );
                ui.horizontal(|ui| {
                    if ui.add_enabled(!running, egui::Button::new("Skip this stop")).clicked() {
                        self.run_step(core, 1);
                    }
                    if ui.button("End the route").clicked() {
                        self.run = None;
                    }
                });
            }
            Some(run) => {
                ui.label(RichText::new(format!("{} is going on.", run.what())).color(MUTED).size(12.0));
            }
            None => {
                let ok = !running && stops.as_ref().is_some_and(|s| !s.is_empty()) && blocked.is_none();
                let start = ui.add_enabled(ok, primary("Start route")).on_hover_text(
                    "Fills in the first stop as the target. Each move is started by you and checked as usual; when it \
                     reaches its target, the next stop is filled in.",
                );
                if start.clicked()
                    && let Ok(ws) = route.resolve(&self.cfg.waypoints)
                {
                    let steps = ws
                        .iter()
                        .map(|w| Step { label: format!("“{}”", w.name), pose: w.pose, follows: false })
                        .collect();
                    self.preview = None;
                    self.start_run(core, route.name.clone(), false, steps);
                }
                if let Some(stops) = stops.as_ref().filter(|s| !s.is_empty()) {
                    self.preview_ui(ui, core, &route.name, stops);
                }
            }
        }
    }

    /// Play the route on the twin before running it: press by press, timed, with what to look out for on the way.
    fn preview_ui(&mut self, ui: &mut Ui, core: &Core, route: &str, stops: &[Pose]) {
        let showing = self.preview.as_ref().is_some_and(|p| p.route == route);
        let button = ui.add(egui::Button::selectable(showing, "Preview")).on_hover_text(
            "Play the route on the twin first, as it would be pressed from where the robot is now, with about how \
             long it takes, and anything on the way to look out for",
        );
        if button.clicked() {
            self.replay = None;
            self.preview = if showing {
                None
            } else {
                Some(RoutePreview {
                    route: route.to_owned(),
                    of: (vec![], core.obs.pose, 0, Settings::default()),
                    done: None,
                    job: None,
                    t: 0.0,
                    playing: true,
                    speed: 4.0,
                })
            };
        }
        let Some(pv) = self.preview.as_mut().filter(|p| p.route == route) else { return };
        let of = (stops.to_vec(), pv.of.1, core.guide.panel.level, core.settings.clone());
        if let Some(done) = pv.job.as_ref().and_then(|r| r.try_recv().ok()) {
            pv.job = None;
            pv.done = Some(done);
        }
        if pv.of != of && pv.job.is_none() {
            pv.of = of.clone();
            let refused: Vec<(String, String, Pose)> =
                core.refusals.iter().filter_map(|l| crate::refusals::parse(l)).collect();
            let (tx, rx) = channel();
            let ctx = ui.ctx().clone();
            std::thread::spawn(move || {
                _ = tx.send(routes::preview(of.1, &of.0, of.2, &of.3, &refused));
                ctx.request_repaint();
            });
            pv.job = Some(rx);
        }
        let Some(done) = &pv.done else {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(RichText::new("Working the route out press by press…").color(MUTED).size(12.0));
            });
            return;
        };
        let clock_text = |t: f64| format!("{}:{:02}", (t / 60.0) as u64, (t % 60.0) as u64);
        ui.horizontal_wrapped(|ui| {
            let play = if pv.playing { "Pause" } else { "Play" };
            if ui.button(play).clicked() {
                if !pv.playing && pv.t >= done.total {
                    pv.t = 0.0;
                }
                pv.playing = !pv.playing;
            }
            let slider = egui::Slider::new(&mut pv.t, 0.0..=done.total.max(0.1)).show_value(false);
            if ui.add(slider).on_hover_text("Drag to any moment of the route").dragged() {
                pv.playing = false;
            }
            ui.label(format!("{} of about {}", clock_text(pv.t), clock_text(done.total)));
            egui::ComboBox::from_id_salt("preview-speed").width(56.0).selected_text(format!("{}×", pv.speed)).show_ui(
                ui,
                |ui| {
                    for v in [1.0, 4.0, 16.0, 64.0] {
                        ui.selectable_value(&mut pv.speed, v, format!("{v}×"));
                    }
                },
            );
        });
        if let Some(m) = done.at(pv.t) {
            ui.label(RichText::new(format!("Going to stop {} of {}", m.stop + 1, stops.len())).color(MUTED).size(12.0));
        }
        if done.warnings.is_empty() {
            ui.label(RichText::new("Nothing on the way to look out for.").color(GREEN).size(12.0));
        }
        for (t, text) in &done.warnings {
            ui.horizontal_wrapped(|ui| {
                if ui.small_button(clock_text(*t)).on_hover_text("Go to this moment").clicked() {
                    (pv.t, pv.playing) = (*t, false);
                }
                ui.colored_label(AMBER, format!("⚠ {text}"));
            });
        }
        ui.label(
            RichText::new(
                "About: the time is the robot's own, at its controller's speeds, without the stream's delay or votes.",
            )
            .color(MUTED)
            .size(12.0),
        );
    }

    /// The robot's moves, newest first, each to play again on the twin.
    fn moves_list(&mut self, ui: &mut Ui, core: &Core) {
        let title = format!("What the robot did ({})", self.moves.records.len());
        egui::CollapsingHeader::new(title).id_salt("moves").show(ui, |ui| {
            let file = core
                .refusal_file
                .as_ref()
                .and_then(|p| p.parent())
                .map_or("Not kept after the app closes: the settings' folder is not usable.".to_owned(), |d| {
                    format!("Each move is also kept in {}", d.join(crate::moves::FILE).display())
                });
            ui.label(RichText::new(file).color(MUTED).size(12.0));
            if self.moves.records.is_empty() {
                ui.label(RichText::new("No moves seen since the app started.").color(MUTED));
            }
            let mut play = None;
            for r in self.moves.records.iter().rev().take(50) {
                ui.horizontal_wrapped(|ui| {
                    let playing = self.replay.is_some_and(|(k, _, _)| k == r.when);
                    let text = if playing { "Stop" } else { "Replay" };
                    let can = !r.path.is_empty();
                    if ui
                        .add_enabled(can, egui::Button::new(text).small())
                        .on_hover_text("Play this move again on the twin, in blue")
                        .clicked()
                    {
                        play = Some(if playing { None } else { Some(r.when) });
                    }
                    let moved: Vec<String> = (0..6)
                        .filter_map(|k| {
                            let d = if k < 3 { r.to[k] - r.from[k] } else { wrap180(r.to[k] - r.from[k]) };
                            let shows = if k < 3 { d.abs() >= 0.05 } else { d.abs() >= 0.5 };
                            shows.then(|| format!("{} {}", AXES[k], fmt_axis(k, d)))
                        })
                        .collect();
                    ui.label(format!("{} · {:.0} s · by {}", date(r.when), r.secs, r.by));
                    ui.label(RichText::new(moved.join(", ")).color(MUTED)).on_hover_text(r.line());
                });
            }
            if let Some(p) = play {
                self.preview = None;
                self.replay = p.map(|when| (when, 0.0, true));
            }
        });
    }

    /// Keep each move the robot makes: who asked for it is whoever started the move going on, or nobody here.
    fn watch_moves(&mut self, core: &mut Core, now: f64) {
        let obs = &core.obs;
        let moving = obs.fresh(now) && (obs.busy == Some(true) || now - obs.t_change < 1.0);
        let job = core.guide.active();
        let by = || {
            if !job {
                "somebody else on the stream, or by hand".to_owned()
            } else if let Some(run) = &self.run {
                format!("{} ({})", run.what(), core.job_by)
            } else {
                core.job_by.to_owned()
            }
        };
        let wall = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
        let q = core.live.as_ref().map(|l| l.q);
        let done = self.moves.look(now, wall, moving, job, obs.pose, q, by);
        if let Some(r) = done
            && let Some(dir) = core.refusal_file.as_ref().and_then(|p| p.parent())
            && let Err(e) = crate::moves::append(&dir.join(crate::moves::FILE), &r)
        {
            core.log(Level::Warn, format!("The move could not be written down: {e}"));
        }
    }

    /// Move the preview on by `dt` seconds of the window's time; true while it plays.
    fn advance_preview(&mut self, dt: f64) -> bool {
        if let Some((when, t, playing)) = &mut self.replay
            && *playing
        {
            let secs = self.moves.records.iter().find(|r| r.when == *when).map_or(0.0, |r| r.secs);
            *t = (*t + dt).min(secs);
            *playing = *t < secs;
            return true;
        }
        let Some(pv) = self.preview.as_mut().filter(|p| p.playing) else { return false };
        let Some(total) = pv.done.as_ref().map(|d| d.total) else { return true };
        pv.t = (pv.t + dt * pv.speed).min(total);
        if pv.t >= total {
            pv.playing = false;
        }
        true
    }

    /// The joints the preview, or a move played again, shows now, if one is shown.
    fn preview_joints(&self) -> Option<Joints> {
        if let Some((when, t, _)) = self.replay {
            return self.moves.records.iter().find(|r| r.when == when)?.joints_at(t);
        }
        let pv = self.preview.as_ref().filter(|_| self.run.is_none())?;
        let route_shown = self.route_sel.and_then(|i| self.cfg.routes.get(i)).is_some_and(|r| r.name == pv.route);
        pv.done.as_ref().filter(|_| route_shown)?.at(pv.t)?.q
    }

    /// The joint-limit check of each leg, worked out in the background like [`Self::checked_plan`].
    fn checked_legs(&mut self, ui: &Ui, core: &Core, stops: &[Pose]) -> Option<Vec<Option<Leg>>> {
        let wanted = (core.obs.pose, stops.to_vec(), core.guide.panel.level, core.settings.clone());
        if let Some(done) = self.route_job.as_ref().and_then(|r| r.try_recv().ok()) {
            self.route_job = None;
            self.route_legs = Some(done);
        }
        if let Some((_, legs)) = self.route_legs.as_ref().filter(|(of, _)| *of == wanted) {
            return Some(legs.clone());
        }
        if self.route_job.is_none() {
            let (tx, rx) = channel();
            let (ctx, wanted) = (ui.ctx().clone(), wanted.clone());
            std::thread::spawn(move || {
                let legs = routes::check_legs(wanted.0, &wanted.1, wanted.2, &wanted.3);
                _ = tx.send((wanted, legs));
                ctx.request_repaint();
            });
            self.route_job = Some(rx);
        }
        // An older answer is better than none while the robot moves.
        self.route_legs.as_ref().filter(|(of, _)| of.1 == wanted.1).map(|(_, l)| l.clone())
    }

    fn start_run(&mut self, core: &mut Core, name: String, pick: bool, steps: Vec<Step>) {
        let mut run = Run::new(name, pick, steps);
        let next = run.step(0, false);
        self.run = Some(run);
        self.follow_run(core, next);
    }

    /// Go `by` steps further on the running route or pick-up, without starting a move.
    fn run_step(&mut self, core: &mut Core, by: usize) {
        if let Some(next) = self.run.as_mut().map(|r| r.step(by, false)) {
            self.follow_run(core, next);
        }
    }

    fn follow_run(&mut self, core: &mut Core, next: Next) {
        match next {
            Next::Target(pose, note) => {
                self.relative = false;
                self.set_fields(&pose.map(Some));
                core.log(Level::Info, note);
            }
            Next::Start(pose, mode) => {
                self.relative = false;
                self.set_fields(&pose.map(Some));
                match mode {
                    Mode::Assist => core.start_job(pose.map(Some), Mode::Assist),
                    Mode::Auto => core.go(pose.map(Some), clock()),
                }
            }
            Next::Done(note) => {
                core.log(Level::Good, note);
                self.run = None;
            }
        }
    }

    /// After a move of the running route or pick-up reached its target, the next step.
    fn run_tick(&mut self, core: &mut Core) {
        let active = core.guide.active().then(|| core.guide.mode());
        let short = self.run.as_ref().is_some_and(|r| r.stopped_short(active, &core.guide.banner.0));
        self.tour_rebase =
            (self.tour_rebase || short && self.touring() && self.tour_base_z.is_some()) && active.is_none();
        self.rebase_tour(core);
        if let Some(next) = self.run.as_mut().and_then(|r| r.tick(active, &core.guide.banner.0)) {
            if self.touring() && self.tour_click {
                // At a stop of the click tour: the click first, on the picture, which is on the Setup tab.
                (self.tour_wait, self.tour_clicked, self.tour_skip) = (Some((next, Instant::now())), false, false);
                self.tab = Tab::Setup;
                let detail = "Target reached. Click the tip of the longest spike in the picture, or skip this stop.";
                core.guide.banner = ("Click the spike's tip".into(), detail.into());
            } else if self.touring() {
                // At a stop of the picture tour: the picture first.
                (self.tour_wait, self.tour_kept) = (Some((next, Instant::now())), false);
                let detail = "Target reached. Waiting for the arm to stand still to take a picture.";
                core.guide.banner = ("Taking a picture".into(), detail.into());
            } else {
                self.follow_run(core, next);
            }
        }
    }

    /// After a move of the picture tour stopped short, its stops from there on are counted again from the arm's height
    /// as read now, so that started again, the tour goes on from where the arm is rather than where it began.
    fn rebase_tour(&mut self, core: &mut Core) {
        if !self.tour_rebase || !self.touring() {
            return;
        }
        let Some(z) = core.obs.pose.filter(|_| core.obs.fresh(clock())).map(|p| p[2]) else { return };
        let (Some(base), Some(run)) = (self.tour_base_z, self.run.as_mut()) else { return };
        self.tour_rebase = false;
        let at = run.at;
        for step in run.steps.iter_mut().skip(at) {
            step.pose[2] += z - base;
        }
        self.tour_base_z = Some(z);
        if let Some(step) = run.steps.get(at) {
            let (pose, n) = (step.pose, run.steps.len());
            self.relative = false;
            self.set_fields(&pose.map(Some));
            core.log(
                Level::Info,
                format!(
                    "Picture tour: the move stopped short; the stops' heights are counted again from the arm's Z now,                      {z:+.1} in ({:+.1} in). Start the move to stop {} of {n} again to go on.",
                    z - base,
                    at + 1
                ),
            );
        }
    }

    /// Export and import waypoints, routes and objects.
    fn setup_files(&mut self, ui: &mut Ui) {
        let got = self.setup_file.as_ref().and_then(|r| r.try_recv().ok());
        if got.is_some() {
            self.setup_file = None;
        }
        let opened = match got {
            Some(Ok(files::Done::Opened(s))) => Some(Ok(*s)),
            Some(Ok(files::Done::Saved(path))) => {
                self.setup_note = (format!("Exported to {}", path.display()), true);
                None
            }
            Some(Ok(files::Done::Cancelled)) | None => None,
            Some(Err(e)) => Some(Err(e)),
        };
        let dropped = ui.input(|i| i.raw.dropped_files.first().map(|f| f.path().to_path_buf()));
        for got in opened.into_iter().chain(dropped.map(|p| routes::read(&p))) {
            match got {
                Ok(theirs) if !theirs.routes.is_empty() => {
                    let name = self.free_route_name(&theirs.routes[0].name);
                    self.import = Some(Import { setup: theirs, route: 0, name });
                    self.setup_note = Default::default();
                }
                Ok(theirs) => {
                    let mut mine = self.take_setup();
                    let [w, r, o, i] = mine.merge(theirs);
                    self.put_setup(mine);
                    if w + r + o + i == 0 {
                        self.setup_note = ("Nothing new in that file: everything in it is here already.".into(), true);
                    } else {
                        self.setup_note =
                            (format!("Imported {}.", counted(&[(w, "waypoint"), (o, "object"), (i, "item")])), true);
                    }
                }
                Err(e) => self.setup_note = (format!("That did not work: {e:#}."), false),
            }
        }
        ui.horizontal_wrapped(|ui| {
            let idle = self.setup_file.is_none();
            let mine = Setup {
                waypoints: self.cfg.waypoints.clone(),
                routes: self.cfg.routes.clone(),
                objects: self.cfg.objects.clone(),
                items: self.cfg.items.clone(),
            };
            let ctx = ui.ctx().clone();
            let mut start = |job: Box<dyn FnOnce() -> anyhow::Result<files::Done<Setup>> + Send>| {
                let (tx, rx) = channel();
                let ctx = ctx.clone();
                std::thread::spawn(move || {
                    _ = tx.send(job());
                    ctx.request_repaint();
                });
                self.setup_file = Some(rx);
            };
            let export = ui.add_enabled(idle && !mine.is_empty(), egui::Button::new("Export…"));
            if export.on_hover_text("Save the waypoints, routes, mapped objects and items as a file").clicked() {
                let dir = self.dir.clone().unwrap_or_else(config::dir).join("exports");
                start(Box::new(move || routes::export(&mine, &dir)));
            }
            let import = ui.add_enabled(idle, egui::Button::new("Import…"));
            if import.on_hover_text("Add waypoints, routes and objects from a file. Nothing is replaced").clicked() {
                start(Box::new(routes::import));
            }
            let (text, good) = &self.setup_note;
            ui.label(RichText::new(text).color(if *good { MUTED } else { AMBER }).size(12.0));
        });
        self.import_route(ui);
    }

    /// Where the route of a file that is being imported goes: into the chosen route, or into a new one.
    fn import_route(&mut self, ui: &mut Ui) {
        let Some(imp) = self.import.as_mut() else { return };
        let into = self.route_sel.filter(|&i| i < self.cfg.routes.len());
        let busy = |i: usize| self.run.as_ref().is_some_and(|r| !r.pick && r.name == self.cfg.routes[i].name);
        let (mut done, mut cancel) = (None, false);
        egui::Frame::group(ui.style()).show(ui, |ui| {
            let theirs = &imp.setup.routes;
            ui.horizontal_wrapped(|ui| {
                ui.label("Import the route");
                if theirs.len() > 1 {
                    let before = imp.route;
                    egui::ComboBox::from_id_salt("import route").selected_text(&theirs[imp.route].name).show_ui(
                        ui,
                        |ui| {
                            for (i, r) in theirs.iter().enumerate() {
                                ui.selectable_value(&mut imp.route, i, &r.name);
                            }
                        },
                    );
                    if imp.route != before {
                        imp.name = free_route_name(&self.cfg.routes, &theirs[imp.route].name);
                    }
                } else {
                    ui.strong(&theirs[0].name);
                }
                let stops = &theirs[imp.route].stops;
                ui.label(
                    RichText::new(format!("{} stops: {}", stops.len(), stops.join(" → "))).color(MUTED).size(12.0),
                );
            });
            ui.horizontal_wrapped(|ui| {
                let target = into.map(|i| (i, self.cfg.routes[i].name.clone()));
                let label = target
                    .as_ref()
                    .map_or("Add its stops to the chosen route".to_owned(), |(_, n)| format!("Add its stops to “{n}”"));
                let ok = target.as_ref().is_some_and(|&(i, _)| !busy(i));
                let b = ui.add_enabled(ok, egui::Button::new(label));
                let b = b.on_disabled_hover_text(if target.is_some() {
                    "Not while that route is being followed"
                } else {
                    "Choose a route next to Route above"
                });
                if b.on_hover_text("The stops go after the ones it has").clicked() {
                    done = Some(into);
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.add(egui::TextEdit::singleline(&mut imp.name).hint_text("Name").desired_width(140.0));
                let name = imp.name.trim();
                let free = !name.is_empty() && !self.cfg.routes.iter().any(|r| r.name == name);
                let b = ui.add_enabled(free, egui::Button::new("Make a new route"));
                if b.on_disabled_hover_text("Needs a name that no route has").clicked() {
                    done = Some(None);
                }
                if ui.button("Cancel").clicked() {
                    cancel = true;
                }
            });
            ui.label(
                RichText::new("Waypoints and objects in the file that are not here yet are added too.")
                    .color(MUTED)
                    .size(12.0),
            );
        });
        if cancel {
            self.setup_note = ("Nothing was imported.".into(), true);
            self.import = None;
        } else if let Some(into) = done
            && let Some(imp) = self.import.take()
        {
            self.finish_import(imp, into);
        }
    }

    fn finish_import(&mut self, imp: Import, into: Option<usize>) {
        let mut mine = self.take_setup();
        let ([w, o, i], mut routes) = mine.merge_points(imp.setup);
        self.put_setup(mine);
        let stops = routes.swap_remove(imp.route).stops;
        let k = counted(&[(stops.len(), "stop")]);
        let did = match into {
            Some(i) => {
                self.cfg.routes[i].stops.extend(stops);
                format!("Added {k} to “{}”", self.cfg.routes[i].name)
            }
            None => {
                let name = imp.name.trim().to_owned();
                let did = format!("Made the route “{name}” with {k}");
                self.cfg.routes.push(Route { name, stops });
                self.route_sel = Some(self.cfg.routes.len() - 1);
                did
            }
        };
        let also = if w + o + i > 0 {
            format!(", and added {}", counted(&[(w, "waypoint"), (o, "object"), (i, "item")]))
        } else {
            String::new()
        };
        self.setup_note = (format!("{did}{also}."), true);
    }

    fn free_route_name(&self, wanted: &str) -> String {
        free_route_name(&self.cfg.routes, wanted)
    }

    fn take_setup(&mut self) -> Setup {
        Setup {
            waypoints: std::mem::take(&mut self.cfg.waypoints),
            routes: std::mem::take(&mut self.cfg.routes),
            objects: std::mem::take(&mut self.cfg.objects),
            items: std::mem::take(&mut self.cfg.items),
        }
    }

    fn put_setup(&mut self, s: Setup) {
        (self.cfg.waypoints, self.cfg.routes, self.cfg.objects, self.cfg.items) =
            (s.waypoints, s.routes, s.objects, s.items);
    }

    /// Send the question once the picture for it is there. Without one after a while, it goes without.
    fn ask_ai(&mut self, ctx: &egui::Context, core: &mut Core, pose: Option<Pose>) {
        let Some(since) = self.ai_waits else { return };
        let source = core.capture.as_ref().filter(|_| self.cfg.settings.ai_look && core.sim.is_none());
        let picture = source.and_then(|c| c.whole_frame(since));
        if source.is_some() && picture.is_none() {
            if since.elapsed() < AI_PICTURE_WAIT {
                return;
            }
            core.log(Level::Warn, "AI: no picture from the camera, so it answers without one.");
        }
        self.ai_waits = None;
        self.ai_note.clear();
        let (tx, rx) = channel();
        let (prompt, s, ctx) = (self.ai_prompt.clone(), self.cfg.settings.clone(), ctx.clone());
        let scene = ai::Scene {
            pose,
            objects: self.cfg.objects.clone(),
            items: self.cfg.items.clone(),
            picture,
            level: core.guide.panel.level,
            joints: core.guide.joints,
        };
        std::thread::spawn(move || {
            let _ = tx.send(ai::suggest(&prompt, &scene, &s));
            ctx.request_repaint();
        });
        self.ai_reply = Some(rx);
    }

    fn map_tab(&mut self, ui: &mut Ui, core: &mut Core) {
        card(ui, "Mapping approach", |ui| {
            ui.label("How objects are mapped from camera views into 3D space:");
            ui.horizontal(|ui| {
                ui.radio_value(&mut self.mapping_mode, MappingMode::Plane, "Single camera + Z=0 plane");
                ui.radio_value(&mut self.mapping_mode, MappingMode::Triangulation, "Multi-camera triangulation");
                ui.radio_value(&mut self.mapping_mode, MappingMode::Survey, "Plate survey fusion");
            });

            match self.mapping_mode {
                MappingMode::Plane => {
                    ui.colored_label(MUTED, "One camera puts things on the ground plane; its height is assumed. Two cameras or a tip touch gives it truly.");
                }
                MappingMode::Triangulation => {
                    let calibrated = self.cfg.cameras.iter().filter(|c| c.fit.is_some()).count();
                    if calibrated >= 2 {
                        ui.colored_label(
                            MUTED,
                            "Both cameras must see the same object; rays crossed for a place and height both certain.",
                        );
                    } else {
                        ui.colored_label(RED, format!("Need at least 2 calibrated cameras (have {calibrated})"));
                    }
                }
                MappingMode::Survey => {
                    let surveyed = self.cfg.cameras.iter().filter(|c| c.survey.is_some()).count();
                    if surveyed >= 1 {
                        ui.colored_label(
                            MUTED,
                            "Places things on the steel plate's surveyed plane; points off the plate are dropped.",
                        );
                    } else {
                        ui.colored_label(RED, "No plate survey yet; run camera calibration first.");
                    }
                }
            }
        });

        card(ui, "Automatic detection", |ui| {
            ui.label("Compare the live picture with the stored reference of the empty yard.");

            let Some(i) = self.shown_camera(&self.view_thumb).filter(|&i| i < self.cfg.cameras.len()) else {
                ui.colored_label(MUTED, "Select a camera view first.");
                return;
            };
            let cam = &self.cfg.cameras[i];
            if cam.fit.is_none() {
                ui.colored_label(RED, "This camera is not calibrated yet.");
                return;
            }

            let frame_opt = core.capture.as_ref().and_then(Capture::frame);
            let Some(frame) = frame_opt else {
                ui.colored_label(MUTED, "No camera frame available.");
                return;
            };
            let region = Region { left: 0, top: 0, width: frame.w as u32, height: frame.h as u32 };
            let Some(img) = frame.crop(&region) else {
                ui.colored_label(RED, "Failed to process frame data.");
                return;
            };
            let gray_img = to_gray(&img);

            let number = cam.number.unwrap_or(i as u32 + 1);
            let has_ref = self.cfg.reference.get(number, gray_img.w, gray_img.h).is_some();
            if !has_ref {
                ui.colored_label(MUTED, format!("No reference for camera {number} yet. Capture the empty yard first."));
            }

            // Keep recent pictures so a background can be learned from them.
            let entry = self.learn_frames.entry(i).or_default();
            if entry.is_empty() || (entry[0].w == gray_img.w && entry[0].h == gray_img.h) {
                entry.push(gray_img.clone());
                if entry.len() > 90 {
                    entry.remove(0);
                }
            }
            let enough = self.learn_frames.get(&i).is_some_and(|v| v.len() >= 5);

            let mut capture_ref = false;
            let mut detect_now = false;
            let mut learn_bg = false;
            ui.horizontal(|ui| {
                if ui.button("Capture empty yard").clicked() {
                    capture_ref = true;
                }
                if ui.add_enabled(has_ref, primary("Detect objects")).clicked() {
                    detect_now = true;
                }
                if ui.add_enabled_ui(enough, |ui| ui.button("Learn background")).inner.clicked() {
                    learn_bg = true;
                }
            });
            ui.colored_label(MUTED, "Learning needs no empty plate: it takes the median of the recent pictures, so anything always present becomes the background.");

            if capture_ref {
                let others: Vec<&camera::Camera> =
                    self.cfg.cameras.iter().enumerate().filter(|&(j, _)| j != i).map(|(_, c)| c).collect();
                let visible = match self.cfg.reference.get(number, gray_img.w, gray_img.h) {
                    Some(reference) => {
                        let found = crate::detect::detect(&gray_img, &reference, cam, &others, self.mapping_mode);
                        if found.is_empty() { None } else { Some(found.len()) }
                    }
                    None => None,
                };
                self.cfg.reference.set(number, &gray_img);
                self.map_error = match visible {
                    Some(n) => format!(
                        "Reference stored for camera {number}, but {n} object(s) were visible in the view — they are now part of the reference."
                    ),
                    None => format!("Reference stored for camera {number}."),
                };
            }

            if learn_bg {
                let pics: Vec<&crate::imgproc::Gray> =
                    self.learn_frames.get(&i).map(|v| v.iter().collect()).unwrap_or_default();
                self.cfg.reference.learn(number, &pics);
                self.map_error = format!("Background learned for camera {number} from {} pictures.", pics.len());
            }

            if detect_now {
                let Some(reference) = self.cfg.reference.get(number, gray_img.w, gray_img.h) else {
                    self.map_error = "No reference of the same size stored for this camera.".into();
                    return;
                };
                let others: Vec<&camera::Camera> =
                    self.cfg.cameras.iter().enumerate().filter(|&(j, _)| j != i).map(|(_, c)| c).collect();
                let mut found = crate::detect::detect(&gray_img, &reference, cam, &others, self.mapping_mode);
                crate::detect::track(&self.map_found, &mut found);
                if found.is_empty() {
                    self.map_error = "No new objects in this view".into();
                } else {
                    self.map_error.clear();
                }
                self.map_found = found;
            }

            if !self.map_found.is_empty() {
                ui.separator();
                ui.label(format!("Found {} object(s):", self.map_found.len()));
                for f in &self.map_found {
                    let where_str = if f.exact { "exact" } else { "assumed height" };
                    ui.label(format!(
                        "  #{}: ({:.1}, {:.1}, {:.1}) in, confidence {:.0}%, {}",
                        f.id,
                        f.at[0],
                        f.at[1],
                        f.at[2],
                        f.confidence * 100.0,
                        where_str
                    ));
                }
            }

            ui.colored_label(MUTED, "Regions keep their ids between pictures so the count stays steady.");
        });

        card(ui, "Mapped objects", |ui| {
            if self.cfg.objects.is_empty() {
                ui.colored_label(MUTED, "Touch an object with the tool tip to add it to the 3D view.");
            }
            let mut delete = None;
            for (i, o) in self.cfg.objects.iter().enumerate() {
                ui.horizontal(|ui| {
                    if icon_button(ui, "×", "Delete").clicked() {
                        delete = Some(i);
                    }
                    if ui.selectable_label(self.selected == Some(i), o.summary()).clicked() {
                        self.selected = if self.selected == Some(i) { None } else { Some(i) };
                    }
                });
            }
            if let Some(i) = delete {
                self.cfg.objects.remove(i);
                self.selected = None;
            }
        });
        card(ui, "Add an object", |ui| {
            let Some(d) = &mut self.draft else {
                ui.horizontal(|ui| {
                    for (label, plate, size) in [("New plate", true, 0.5), ("New pipe", false, 4.0)] {
                        if ui.button(label).clicked() {
                            self.draft = Some(Draft { plate, text: String::new(), size, inner: 0.0 });
                            self.map_error.clear();
                        }
                    }
                });
                return;
            };
            let need = if d.plate { 3 } else { 2 };
            ui.label(if d.plate {
                "Three points on the top face: a corner, the next corner, then the far side."
            } else {
                "Two points along the top of the pipe."
            });
            ui.add(
                egui::TextEdit::multiline(&mut d.text)
                    .desired_rows(3)
                    .desired_width(f32::INFINITY)
                    .hint_text("X Y Z in inches, one point per line"),
            );
            if ui.add_enabled(core.obs.pose.is_some(), egui::Button::new("Add tool tip position")).clicked() {
                let p = core.obs.pose.unwrap();
                if !d.text.is_empty() && !d.text.ends_with('\n') {
                    d.text.push('\n');
                }
                d.text += &format!("X {:+.1}  Y {:+.1}  Z {:+.1}\n", p[0], p[1], p[2]);
            }
            ui.horizontal(|ui| {
                ui.label(if d.plate { "Thickness" } else { "Outside ⌀" });
                ui.add(egui::DragValue::new(&mut d.size).range(0.01..=60.0).speed(0.05).suffix(" in"));
                if !d.plate {
                    ui.label("Inside ⌀");
                    ui.add(
                        egui::DragValue::new(&mut d.inner)
                            .range(0.0..=(d.size - 0.01).max(0.0))
                            .speed(0.05)
                            .suffix(" in"),
                    );
                }
            });
            let (mut add, mut cancel) = (false, false);
            ui.horizontal(|ui| {
                add = ui.add(primary("Add")).clicked();
                cancel = ui.button("Cancel").clicked();
            });
            if add {
                let n = 1 + self.cfg.objects.iter().filter(|o| matches!(o, Object::Plate { .. }) == d.plate).count();
                let object = parse_points(&d.text).and_then(|pts| {
                    if pts.len() != need {
                        return Err(format!("This needs {need} points, not {}.", pts.len()));
                    }
                    let o = if d.plate {
                        Object::Plate { name: format!("Plate {n}"), pts, thickness: d.size }
                    } else {
                        Object::Pipe { name: format!("Pipe {n}"), pts, outer: d.size, inner: d.inner }
                    };
                    o.size().is_some().then_some(o).ok_or("The points are too close together or in one line.".into())
                });
                match object {
                    Ok(o) => {
                        self.cfg.objects.push(o);
                        self.selected = Some(self.cfg.objects.len() - 1);
                        cancel = true;
                    }
                    Err(e) => self.map_error = e,
                }
            }
            if cancel {
                self.draft = None;
                self.map_error.clear();
            }
            if !self.map_error.is_empty() {
                ui.colored_label(RED, &self.map_error);
            }
        });
        self.items_card(ui, core);
    }

    /// Items taught with the spike, and picking them up.
    fn items_card(&mut self, ui: &mut Ui, core: &mut Core) {
        let running = core.guide.active();
        if let Some((name, pick)) = self.pick_job.as_ref().and_then(|r| r.try_recv().ok()) {
            self.pick_job = None;
            match pick {
                Some(p) => {
                    if p.nearest.margin < core.settings.limit_warn {
                        core.log(Level::Warn, format!("Picking up “{name}” brings {}.", p.nearest.text()));
                    }
                    self.start_run(core, name, true, p.steps);
                    self.tab = Tab::Move;
                }
                None => core.log(
                    Level::Bad,
                    format!(
                        "“{name}” cannot be picked up: the arm reaches it from neither side, at no turn of the spike."
                    ),
                ),
            }
        }
        card(ui, "Items for the spike", |ui| {
            if self.cfg.items.is_empty() {
                ui.label(
                    RichText::new(
                        "Teach an item by touching the centre of its hole on each side with the spike's tip, or by \
                         pushing the spike into it. Picking it up comes in along the hole.",
                    )
                    .color(MUTED)
                    .size(12.0),
                );
            }
            let (mut delete, mut pick) = (None, None);
            let free = !running && self.run.is_none() && self.pick_job.is_none();
            for (i, it) in self.cfg.items.iter().enumerate() {
                ui.horizontal(|ui| {
                    if icon_button(ui, "×", "Delete").clicked() {
                        delete = Some(i);
                    }
                    if ui.add_enabled(free, egui::Button::new("Pick up")).clicked() {
                        pick = Some(i);
                    }
                    let xyz =
                        |p: &[f64]| (0..3).map(|a| format!("{} {}", AXES[a], fmt_axis(a, p[a]))).collect::<Vec<_>>();
                    let tip = match &it.taught {
                        Taught::Spike { pose } => {
                            let at: Vec<String> =
                                (0..6).map(|a| format!("{} {}", AXES[a], fmt_axis(a, pose[a]))).collect();
                            format!("Spike in: {}\n{:.1} in deep", at.join("  "), it.depth)
                        }
                        Taught::Hole { ends: [a, b] } => format!(
                            "Hole from {}\nto {}\nThe spike goes {:.1} in deep",
                            xyz(a).join("  "),
                            xyz(b).join("  "),
                            it.depth
                        ),
                    };
                    if ui.selectable_label(self.item_sel == Some(i), &it.name).on_hover_text(tip).clicked() {
                        self.item_sel = if self.item_sel == Some(i) { None } else { Some(i) };
                    }
                });
            }
            if self.pick_job.is_some() {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label("Working out the best way in…");
                });
            }
            if let Some(i) = delete {
                self.cfg.items.remove(i);
                self.item_sel = None;
            }
            if let Some(i) = pick {
                self.pick_up(core, ui.ctx(), i);
            }

            ui.separator();
            let pose = core.obs.pose;
            ui.horizontal(|ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.item_name).hint_text("Name, e.g. log 1").desired_width(120.0),
                );
                ui.label("spike goes");
                ui.add(egui::DragValue::new(&mut self.item_depth).range(0.0..=14.0).speed(0.05).suffix(" in"))
                    .on_hover_text("How far the spike goes into the item to carry it");
                ui.label("in");
            });
            let name = self.item_name.trim().to_owned();
            let named = !name.is_empty() && !self.cfg.items.iter().any(|i| i.name == name);
            let mut new = None;
            ui.horizontal_wrapped(|ui| {
                ui.label("Hole:");
                for (e, label) in [(0, "Touch one end"), (1, "Touch the other end")] {
                    let text = if self.hole_ends[e].is_some() { format!("{label} ✓") } else { label.to_owned() };
                    let b = ui.add_enabled(pose.is_some(), egui::Button::new(text));
                    if b.on_hover_text("Put the spike's tip at the centre of the hole on this side, then press")
                        .clicked()
                    {
                        let p = pose.unwrap();
                        self.hole_ends[e] = Some([p[0], p[1], p[2]]);
                    }
                }
                let ends = self.hole_ends;
                let apart = matches!(ends, [Some(a), Some(b)] if (V3::from(a) - V3::from(b)).norm() > 0.5);
                if ui.add_enabled(named && apart, egui::Button::new("Save")).clicked()
                    && let [Some(a), Some(b)] = ends
                {
                    new = Some(Taught::Hole { ends: [a, b] });
                }
            });
            ui.horizontal(|ui| {
                ui.label("Or with the spike in it:");
                if ui.add_enabled(named && pose.is_some(), egui::Button::new("Save")).clicked() {
                    new = Some(Taught::Spike { pose: pose.unwrap() });
                }
            });
            if let Some(taught) = new {
                self.cfg.items.push(Item { name, taught, depth: self.item_depth });
                self.item_name.clear();
                self.hole_ends = [None; 2];
                self.item_sel = Some(self.cfg.items.len() - 1);
            }
            if !named && (self.hole_ends.iter().any(Option::is_some)) {
                ui.label(RichText::new("Type a new name to save it.").color(MUTED).size(12.0));
            }
            ui.collapsing("How items are picked up", |ui| {
                let p = &mut self.cfg.pick;
                ui.horizontal(|ui| {
                    ui.label("Start the push");
                    ui.add(egui::DragValue::new(&mut p.clearance).range(0.5..=24.0).speed(0.05).suffix(" in"));
                    ui.label("short of the item");
                });
                ui.horizontal(|ui| {
                    ui.label("Come from and lift");
                    ui.add(egui::DragValue::new(&mut p.lift).range(1.0..=36.0).speed(0.05).suffix(" in"));
                    ui.label("above");
                });
                ui.label(
                    RichText::new(
                        "Pick up tries both ends of a hole and turns of the spike about itself, and takes the way in \
                         that keeps the joints furthest from their limits. It goes above the item, in line with the \
                         hole, pushes the spike in along it, and lifts. You start each of these moves; a tilted push \
                         goes in small steps that follow by themselves. Nothing checks for collisions with other \
                         things yet.",
                    )
                    .color(MUTED)
                    .size(12.0),
                );
            });
        });
    }

    /// Work out the guided pick-up of item `i` in the background; it starts when the way in is found.
    fn pick_up(&mut self, core: &Core, ctx: &egui::Context, i: usize) {
        let it = self.cfg.items[i].clone();
        let (s, from, keep) = (self.cfg.pick, core.live.as_ref().map(|l| l.q), core.settings.limit_warn);
        let (tx, rx) = channel();
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let pick = items::plan(&it, &s, from.as_ref(), keep);
            _ = tx.send((it.name, pick));
            ctx.request_repaint();
        });
        self.item_sel = Some(i);
        self.pick_job = Some(rx);
    }

    /// What a running pick-up is waiting for, with ways out. A route shows this under the waypoints.
    fn run_status(&mut self, ui: &mut Ui, core: &mut Core) {
        let Some(run) = self.run.as_ref().filter(|r| r.pick || r.name == TOUR) else { return };
        let running = core.guide.active();
        let step = run.steps.get(run.at);
        let text = match step {
            Some(st) if running => format!("{}: step {} of {}, {}.", run.what(), run.at + 1, run.steps.len(), st.label),
            Some(st) => format!(
                "{}: step {} of {}, {}, is the target. Start it with Guide me or Press for me.",
                run.what(),
                run.at + 1,
                run.steps.len(),
                st.label
            ),
            None => return,
        };
        let title = match (run.pick, self.tour_click) {
            (true, _) => "Picking up",
            (false, true) => "Click tour",
            (false, false) => "Picture tour",
        };
        card(ui, title, |ui| {
            ui.colored_label(YELLOW, text);
            ui.horizontal(|ui| {
                if ui.add_enabled(!running, egui::Button::new("Skip this step")).clicked() {
                    self.run_step(core, 1);
                }
                if ui.button("End").on_hover_text("Stops following it. A move already going on goes on").clicked() {
                    self.run = None;
                }
            });
        });
    }

    fn setup_tab(&mut self, ui: &mut Ui, core: &mut Core) {
        card(ui, "1. Share the stream", |ui| {
            let state = core.capture.as_ref().map_or(CaptureState::Off, Capture::state);
            self.discord_source(ui, core);
            let note = core.plugin.as_ref().map(|p| p.video_note.as_str()).unwrap_or("the plugin is not connected");
            match &state {
                CaptureState::Hidden if self.cfg.use_discord => ui.colored_label(
                    AMBER,
                    if note.is_empty() { "Waiting for the picture…".into() } else { format!("No picture: {note}.") },
                ),
                CaptureState::Off => ui.colored_label(
                    MUTED,
                    "No picture yet. Choose the stream in Discord above, or share the window or screen that shows it.",
                ),
                CaptureState::Asking => ui.colored_label(YELLOW, "Waiting for you to choose in the desktop's dialog…"),
                CaptureState::Running => ui.colored_label(GREEN, "Receiving the picture."),
                CaptureState::Hidden => ui
                    .colored_label(AMBER, "The shared window has no picture. Is it minimised or on another workspace?"),
                CaptureState::Failed(e) => ui.colored_label(RED, e),
            };
            let live = matches!(state, CaptureState::Running | CaptureState::Hidden);
            ui.horizontal(|ui| {
                let busy = state == CaptureState::Asking || core.sim.is_some();
                let label = if live && !self.cfg.use_discord { "Share something else" } else { "Share a window…" };
                let button = ui.add_enabled(!busy, egui::Button::new(label));
                if screens::session() {
                    // X11, Windows and macOS have no dialog of their own for this.
                    if button.clicked() {
                        self.x11_targets = screens::targets().unwrap_or_else(|e| {
                            core.log(Level::Bad, format!("{e:#}"));
                            vec![]
                        });
                    }
                    egui::Popup::menu(&button).show(|ui| {
                        egui::ScrollArea::vertical().max_height(400.0).show(ui, |ui| {
                            for t in &self.x11_targets.clone() {
                                let name = egui::Button::selectable(false, t.label()).truncate();
                                if ui.add_sized([360.0, 22.0], name).clicked() {
                                    self.cfg.x11_target = Some(t.clone());
                                    self.share(core, Some(Source::Screen(t.clone())));
                                }
                            }
                        });
                    });
                } else if button.clicked() {
                    self.cfg.capture_token = None;
                    self.share(core, Some(Source::Portal(None)));
                }
                if live && ui.button("Stop").clicked() {
                    if !self.cfg.use_discord {
                        self.cfg.capture_token = None;
                        self.cfg.x11_target = None;
                    }
                    self.share(core, None);
                }
            });
        });

        let frame = core.capture.as_ref().and_then(Capture::frame);
        if let Some(frame) = &frame {
            card(ui, "2. Mark the number table", |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.pick, Pick::Table, "Number table");
                    ui.selectable_value(&mut self.pick, Pick::Banner, "Status banner (optional)");
                });
                ui.label(
                    RichText::new("Drag a box on the picture to the left. For the table, follow its outer border.")
                        .color(MUTED),
                );
                ui.label(if core.obs.raw.is_empty() {
                    "Nothing read yet".into()
                } else {
                    format!("Reads: {}", core.obs.raw)
                });
            });
            card(ui, "3. Teach digits (only if numbers are misread)", |ui| {
                ui.label(RichText::new("Type exactly what the stream shows, then press Learn.").color(MUTED));
                for row in 0..2 {
                    ui.horizontal(|ui| {
                        for i in row * 3..row * 3 + 3 {
                            let hint = format!("{}  {}", AXES[i], if row == 0 { "+65.3" } else { "+170" });
                            ui.add_sized([118.0, 22.0], egui::TextEdit::singleline(&mut self.teach[i]).hint_text(hint));
                        }
                    });
                }
                if ui.button("Learn").clicked()
                    && let Some(img) = core.table.and_then(|t| frame.crop(&t))
                {
                    let cells = split_cells(&to_gray(&img));
                    let mut bank = self.bank.lock().unwrap();
                    self.teach_result = (0..6)
                        .filter(|&i| !self.teach[i].trim().is_empty())
                        .map(|i| match bank.teach(&cells[i], &self.teach[i]) {
                            Ok(n) => format!("{}: learned {n} digits", AXES[i]),
                            Err(e) => format!("{}: {e}", AXES[i]),
                        })
                        .collect::<Vec<_>>()
                        .join("\n");
                }
                if !self.teach_result.is_empty() {
                    ui.label(&self.teach_result);
                }
            });
            self.cameras_card(ui, core, frame);
        }

        let mut open_plugin_setup = false;
        card(ui, "Discord plugin", |ui| {
            match &core.plugin {
                None if core.bridge.is_none() => ui.colored_label(MUTED, "Not listening (see Log)."),
                None => ui.colored_label(
                    MUTED,
                    format!("Waiting for the R08Twin plugin on port {}.", core.settings.bridge_port),
                ),
                Some(_) => ui.colored_label(GREEN, "Connected."),
            };
            if let Some(p) = &core.plugin {
                for (ok, yes, no) in [
                    (
                        p.main,
                        "Jog panel found",
                        if p.opens {
                            "Jog panel not on screen; it is opened for a press"
                        } else {
                            "Jog panel not on screen"
                        },
                    ),
                    (p.safe, "Safe-position panel found", "Safe-position panel not on screen"),
                    (
                        p.role == "yes",
                        "Stream Controller role found",
                        "No Stream Controller role: moving the robot is blocked",
                    ),
                    (p.can_press, "Pressing allowed", "Pressing not allowed in the plugin settings"),
                ] {
                    ui.colored_label(if ok { GREEN } else { AMBER }, if ok { yes } else { no });
                }
                if !p.note.is_empty() {
                    ui.label(RichText::new(format!("The plugin says: {}.", p.note)).color(MUTED).size(12.0));
                }
                ui.label(match core.obs.step {
                    Some((l, _)) => format!("Step size on the panel: {}", fmt_step(l)),
                    None => "No step size found in the panel text".into(),
                });
                ui.collapsing("Panel text", |ui| ui.label(if p.text.is_empty() { "(empty)" } else { &p.text }));
            }
            if ui.button("Plugin setup guide…").clicked() {
                open_plugin_setup = true;
            }
        });
        if open_plugin_setup {
            self.cfg.setup_wizard_done = false;
            self.setup_wizard = Some(SetupWizard { plugin_video: self.cfg.use_discord, ..Default::default() });
            self.settings_open = false;
        }

        card(ui, "Time between presses", |ui| {
            ui.label(
                RichText::new(
                    "The bot leaves out a press that comes too soon after the last one. Press for me, pressing ahead \
                     and the controller keep at least this long between presses.",
                )
                .color(MUTED)
                .size(12.0),
            );
            let s = &mut self.cfg.settings;
            ui.horizontal(|ui| {
                ui.label("Least time between presses");
                ui.add(egui::DragValue::new(&mut s.press_gap).range(0.3..=5.0).speed(0.01).suffix(" s"));
                if core.gap_test.is_some() {
                    if ui.button("Stop measuring").clicked() {
                        core.stop_gap_test();
                    }
                } else if ui.add_enabled(!core.guide.active(), egui::Button::new("Measure")).clicked() {
                    core.start_gap_test(clock());
                }
            });
            ui.label(
                RichText::new(
                    "Measure moves the robot: X+ and then Y+ a set time later, and back with X− and Y−, with less \
                     time between them each try, until the bot leaves the second press out. It sets the panel's \
                     step size to 1 in first (0.25 in if it is that or smaller) and back at the end. Leave room for \
                     one step in +X and +Y.",
                )
                .color(MUTED)
                .size(12.0),
            );
            if let Some(t) = &core.gap_test {
                ui.colored_label(YELLOW, format!("Measuring: {}", t.banner));
            }
        });

        card(ui, "Reading the stream", |ui| {
            let s = &mut self.cfg.settings;
            ui.horizontal(|ui| {
                ui.label("Scans per second");
                ui.add(egui::DragValue::new(&mut s.ocr_fps).range(1.0..=60.0).speed(0.05));
            });
            ui.horizontal(|ui| {
                ui.label("Camera image FPS");
                ui.add(egui::DragValue::new(&mut s.camera_fps).range(1.0..=30.0).speed(0.05)).on_hover_text(
                    "Refreshes the camera preview and requests full pictures at this rate, up to 30 FPS. \
                         Defaults to the scans-per-second rate.",
                );
            });
            ui.checkbox(&mut s.step_plus_larger, "Step+ makes the step bigger");
            ui.checkbox(&mut s.self_learn, "Keep learning digits from clear readings");
            ui.label(
                RichText::new("How moves are carried out is under the cog at the top right.").color(MUTED).size(12.0),
            );
        });
    }

    fn start_ollama_check(&mut self, ctx: egui::Context) {
        let (url, model) = (self.cfg.settings.ai_url.clone(), self.cfg.settings.ai_model.clone());
        let (tx, rx) = channel();
        self.ollama_check = Some(OllamaCheck { url: url.clone(), model: model.clone(), result: None });
        self.ollama_check_job = Some(rx);
        std::thread::spawn(move || {
            let result = ai::check_local_ollama(&url, &model).map_err(|error| format!("{error:#}"));
            if tx.send(result).is_ok() {
                ctx.request_repaint();
            }
        });
    }

    fn collect_ollama_check(&mut self) {
        let result = match self.ollama_check_job.as_ref().map(|rx| rx.try_recv()) {
            Some(Ok(result)) => Some(result),
            Some(Err(std::sync::mpsc::TryRecvError::Disconnected)) => {
                Some(Err("The Ollama check stopped unexpectedly.".into()))
            }
            _ => None,
        };
        if let Some(result) = result {
            self.ollama_check_job = None;
            if let Some(check) = self.ollama_check.as_mut() {
                check.result = Some(result);
            }
        }
    }

    fn setup_wizard_ui(&mut self, ui: &mut Ui) {
        let mut stage_client = None;
        let mut finish = false;
        let mut check_ollama = false;
        let check_ctx = ui.ctx().clone();
        {
            let (wizard, cfg, ollama_check) = (&mut self.setup_wizard, &mut self.cfg, &self.ollama_check);
            let Some(wizard) = wizard.as_mut() else { return };
            egui::CentralPanel::default().show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.vertical_centered(|ui| {
                        ui.set_max_width(720.0);
                        ui.add_space(18.0);
                        ui.heading("Welcome to R08 Twin");
                        ui.label(
                            RichText::new(format!("First-run setup · step {} of 3", wizard.page + 1)).color(MUTED),
                        );
                        ui.add_space(12.0);

                        egui::Frame::group(ui.style()).show(ui, |ui| match wizard.page {
                            0 => {
                                ui.heading("Choose your Discord client");
                                ui.label("The plugin connects Discord to R08 Twin on this computer.");
                                ui.add_space(8.0);
                                let mut changed = false;
                                changed |= ui
                                    .radio_value(&mut wizard.client, Some(plugin_setup::Client::Equicord), "Equicord")
                                    .changed();
                                ui.label(
                                    RichText::new(
                                        "Custom plugins require an Equicord source checkout and a local pnpm build. \
                                     This wizard prepares the plugin files and guides you through the steps.",
                                    )
                                    .color(MUTED)
                                    .size(12.0),
                                );
                                ui.add_space(8.0);
                                changed |= ui
                                    .radio_value(
                                        &mut wizard.client,
                                        Some(plugin_setup::Client::Sunbird),
                                        "Sunbird (Discord Phoenix)",
                                    )
                                    .changed();
                                ui.label(
                                    RichText::new(
                                        "Sunbird imports one plugin file and asks you to approve its permissions. It \
                                     cannot provide the stream picture, so share the Discord window or screen.",
                                    )
                                    .color(MUTED)
                                    .size(12.0),
                                );
                                if changed {
                                    wizard.staged = None;
                                    wizard.note = None;
                                    wizard.path_copied = false;
                                }
                            }
                            1 => {
                                ui.heading("Prepare the plugin");
                                match wizard.client {
                                    Some(plugin_setup::Client::Equicord) => {
                                        ui.label(
                                            "After preparing the files, copy the r08Twin folder into your Equicord \
                                         checkout at src/userplugins/r08Twin. From that checkout run pnpm build; if \
                                         Discord does not use it yet, run pnpm inject. Restart Discord, enable \
                                         R08Twin under Equicord → Plugins, and open the robot's control channel.",
                                        );
                                    }
                                    Some(plugin_setup::Client::Sunbird) => {
                                        ui.label(
                                            "Install the prepared file from Discord Phoenix → Settings → Sunbird. \
                                         Approve the gateway, discord and http permissions, then open the robot's \
                                         control channel.",
                                        );
                                    }
                                    None => {
                                        ui.label("Go back and choose Equicord or Sunbird.");
                                    }
                                }
                                ui.add_space(8.0);
                                if wizard.staged.is_none()
                                    && wizard.client.is_some()
                                    && ui.button("Prepare plugin files").clicked()
                                {
                                    stage_client = wizard.client;
                                }
                                if let Some(path) = wizard.staged.clone() {
                                    ui.label(RichText::new(path.display().to_string()).monospace().size(12.0));
                                    if ui.button("Copy path").clicked() {
                                        ui.ctx().copy_text(path.display().to_string());
                                        wizard.path_copied = true;
                                    }
                                    if wizard.path_copied {
                                        ui.label(RichText::new("Path copied.").color(GREEN).size(12.0));
                                    }
                                }
                                if let Some((note, good)) = &wizard.note {
                                    ui.colored_label(if *good { GREEN } else { RED }, note);
                                }
                                ui.label(
                                    RichText::new("You can continue now and install the plugin later.")
                                        .color(MUTED)
                                        .size(12.0),
                                );
                            }
                            _ => {
                                ui.heading("Optional choices");
                                ui.label("You can change these later in Setup or Settings.");
                                let ai_option = ui.checkbox(
                                    &mut cfg.settings.camera_ai_calibration,
                                    "Use local AI to find the spike tip during camera calibration",
                                )
                                .on_hover_text(
                                    "Off by default: normal calibration uses yellow arm images. Local AI is tried only \
                                 when this is enabled.",
                                );
                                if ai_option.changed() && cfg.settings.camera_ai_calibration {
                                    check_ollama = true;
                                }
                                if cfg.settings.camera_ai_calibration {
                                    check_ollama |= !ollama_check_matches(ollama_check.as_ref(), &cfg.settings);
                                    ollama_check_ui(ui, ollama_check.as_ref(), &cfg.settings);
                                }
                                ui.checkbox(
                                    &mut cfg.settings.vote_on_go,
                                    "Offer to vote for me if I lack the Stream Controller role",
                                )
                                .on_hover_text(
                                    "The app asks for a second press before it sends a vote. Off by default.",
                                );
                                ui.checkbox(&mut cfg.settings.color_bar, "Colour the window bar by status");
                                ui.checkbox(&mut cfg.settings.alarm_sound, "Play a sound when the app turns red");
                                ui.separator();
                                if wizard.client == Some(plugin_setup::Client::Equicord) {
                                    ui.label("How do you want to read the stream picture?");
                                    ui.radio_value(
                                        &mut wizard.plugin_video,
                                        true,
                                        "Use the Discord plugin video (choose a stream later in Setup)",
                                    );
                                    ui.radio_value(
                                        &mut wizard.plugin_video,
                                        false,
                                        "Share a Discord window or screen instead",
                                    );
                                } else {
                                    ui.label(
                                    RichText::new(
                                        "Sunbird does not expose video to plugins. Share a Discord window or screen \
                                         from Setup.",
                                    )
                                    .color(MUTED)
                                    .size(12.0),
                                );
                                }
                            }
                        });

                        ui.add_space(10.0);
                        ui.horizontal(|ui| {
                            if wizard.page > 0 && ui.button("Back").clicked() {
                                wizard.page -= 1;
                            }
                            if ui.button("Skip setup").clicked() {
                                finish = true;
                            }
                            if wizard.page < 2 {
                                let can_continue = wizard.page != 0 || wizard.client.is_some();
                                if ui.add_enabled(can_continue, egui::Button::new("Next")).clicked() {
                                    wizard.page += 1;
                                }
                            } else if ui.button("Finish").clicked() {
                                finish = true;
                            }
                        });
                    });
                });
            });
        }

        if check_ollama {
            self.start_ollama_check(check_ctx);
        }
        if let Some(client) = stage_client {
            let staged = self.dir.as_deref().map(|dir| plugin_setup::stage(client, dir));
            if let Some(wizard) = self.setup_wizard.as_mut() {
                match staged {
                    Some(Ok(path)) => {
                        wizard.staged = Some(path);
                        wizard.note = Some(("Plugin files prepared.".into(), true));
                    }
                    Some(Err(e)) => wizard.note = Some((format!("Could not prepare plugin files: {e:#}"), false)),
                    None => {
                        wizard.note = Some(("The settings folder is not writable.".into(), false));
                    }
                }
            }
        }
        if finish {
            if let Some(wizard) = self.setup_wizard.take() {
                if let Some(plugin_setup::Client::Equicord) = wizard.client {
                    self.cfg.use_discord = wizard.plugin_video;
                } else if wizard.client == Some(plugin_setup::Client::Sunbird) {
                    self.cfg.use_discord = false;
                }
            }
            self.cfg.setup_wizard_done = true;
            self.settings_open = false;
            self.tab = Tab::Setup;
        }
    }

    /// The window bar, drawn by the app: ABORT, settings, minimise, maximise and close, whatever page is open.
    /// The robot's own state, as its panel shows it: a word in capitals, its colour, and more on hover. Without the
    /// banner marked, moving is told from the numbers changing.
    fn robot_state(&self, core: &Core) -> (&'static str, Color32, &'static str) {
        let now = clock();
        let obs = &core.obs;
        if let Some(other) = obs.other_state(now) {
            let (word, color) = match other {
                OtherState::Locked => ("LOCKED", BLUE),
                OtherState::PowerOff => ("POWER OFF", RED),
                OtherState::Unknown => ("OTHER STATE", RED),
            };
            return (word, color, other.detail());
        }
        if core.sim.is_none() && !obs.fresh(now) {
            return if obs.pose.is_some() {
                ("READ-OUT LOST", RED, "The numbers shown are old")
            } else if core.capture.as_ref().is_none_or(|c| c.state() == CaptureState::Off) {
                ("NOT READ", MUTED, "Share the stream on the Setup tab")
            } else {
                ("NOT READ", MUTED, "Mark the table on the Setup tab")
            };
        }
        match obs.busy {
            Some(false) => ("IDLE", GREEN, "The panel shows IDLE"),
            Some(true) => ("MOVING", YELLOW, "The panel shows MOVING"),
            None if now - obs.t_change < 1.5 => ("MOVING", YELLOW, "Its numbers are changing"),
            None => ("IDLE", GREEN, "Its numbers are steady (mark the banner on the Setup tab to read it)"),
        }
    }

    /// Everything the robot and the app are doing, most pressing first: each a colour, a few words, and more.
    fn states(&self, core: &Core) -> Vec<(Color32, String, String)> {
        let (title, detail) = &core.guide.banner;
        let (word, robot_color, robot_detail) = self.robot_state(core);
        let sim = if core.sim.is_some() { "Simulated robot " } else { "Robot " };
        let robot = |words: &str| (robot_color, format!("{sim}{words}"), robot_detail.to_owned());
        let run = self.run.as_ref().map(|r| match r.name.as_str() {
            TOUR if self.tour_click => format!("Click tour, stop {} of {}", r.at + 1, r.steps.len()),
            TOUR => format!("Picture tour, stop {} of {}", r.at + 1, r.steps.len()),
            _ => format!("{}: stop {} of {}", r.what(), r.at + 1, r.steps.len()),
        });
        let mut out = Vec::new();
        if title == "Needs attention" {
            out.push((RED, "Needs attention".into(), detail.clone()));
        }
        if let Some(other) = core.obs.other_state(clock()) {
            out.push(robot(other.words()));
        }
        if core.guide.active() {
            let what = run.clone().unwrap_or_else(|| "Move".into());
            if core.guide.paused() {
                out.push((AMBER, format!("Paused · {what}"), "Press Resume or Space to go on".into()));
            } else {
                let (i, n) = core.guide.progress();
                let how = match core.guide.mode() {
                    Mode::Auto => "pressing for you",
                    Mode::Assist => "guiding you",
                };
                out.push((YELLOW, format!("{what} · {how} · press {} of {n}", (i + 1).min(n)), detail.clone()));
            }
        }
        if matches!(title.as_str(), "Voting…" | "Press Go again") {
            out.push((AMBER, title.clone(), detail.clone()));
        }
        if self.tour_wait.is_some() && self.tour_click {
            out.push((YELLOW, "Click tour · click the spike's tip".into(), detail.clone()));
        } else if self.tour_wait.is_some() {
            out.push((YELLOW, "Picture tour · taking a picture".into(), detail.clone()));
        }
        if let Some(t) = &core.gap_test {
            out.push((YELLOW, "Measuring the time between presses".into(), t.banner.clone()));
        }
        if let Some(name) = &self.auto_cal {
            let what = if self.auto_job {
                let done = f32::from_bits(self.auto_progress.load(std::sync::atomic::Ordering::Relaxed));
                format!("working it out from the pictures, {:.0}%", done * 100.0)
            } else {
                "moving the arm and taking pictures".to_owned()
            };
            out.push((YELLOW, format!("Calibrating camera “{name}”"), what));
        } else if self.arm_job.is_some() {
            out.push((YELLOW, "Making the camera better".into(), "From the arm's pictures, in the background".into()));
        }
        match word {
            "MOVING" if !core.guide.active() => out.push(robot("moving")),
            "IDLE" => {
                if let Some(text) = run.filter(|_| !core.guide.active() && self.tour_wait.is_none()) {
                    out.push((GREEN, format!("{text} · start the move"), String::new()));
                }
                out.push(robot("idle"));
            }
            "READ-OUT LOST" => out.push(robot("read-out lost")),
            "NOT READ" => out.push((robot_color, "Robot not read yet".into(), robot_detail.into())),
            _ => {}
        }
        out
    }

    /// The most pressing state for the bar, with all of them on hover.
    fn status(&self, core: &Core) -> (Color32, String, String) {
        let all = self.states(core);
        let Some((color, text, _)) = all.first().cloned() else {
            return (MUTED, "Robot not read yet".into(), String::new());
        };
        let hover = all
            .iter()
            .map(|(_, t, d)| if d.is_empty() { t.clone() } else { format!("{t}: {d}") })
            .collect::<Vec<_>>()
            .join("\n");
        (color, text, hover)
    }

    /// How far along whatever takes a while is, 0 to 1, and what it is: for the window bar.
    fn progress(&self, core: &Core) -> Option<(f32, String)> {
        if self.auto_job {
            let done = f32::from_bits(self.auto_progress.load(std::sync::atomic::Ordering::Relaxed));
            return Some((done, "Working out the camera".into()));
        }
        // Within a move: the presses made out of all it should take.
        let (i, n) = core.guide.progress();
        let pressed = if core.guide.active() && n > 0 { i.min(n) as f32 / n as f32 } else { 0.0 };
        if let Some(run) = &self.run {
            let n = run.steps.len().max(1);
            let done = ((run.at as f32 + pressed) / n as f32).min(1.0);
            let what = match run.name.as_str() {
                TOUR if self.auto_cal.is_some() => "Calibrating: pose",
                TOUR if self.tour_click => "Click tour: stop",
                TOUR => "Picture tour: pose",
                _ if run.pick => "Pick-up: step",
                _ => "Route: stop",
            };
            return Some((done, format!("{what} {} of {n}", (run.at + 1).min(n))));
        }
        if let Some(t) = &core.gap_test {
            return Some((t.progress(), "Measuring press times".into()));
        }
        if core.guide.active() && n > 1 {
            return Some((pressed, format!("Press {} of {n}", (i + 1).min(n))));
        }
        None
    }

    fn window_bar(&mut self, ui: &mut Ui, core: &mut Core) {
        let progress = self.progress(core);
        let role_missing = core.role_missing();
        let (status_color, status_text, detail) = self.status(core);
        let (color, text) = if role_missing {
            (YELLOW, format!("No Stream Controller role · {status_text}"))
        } else {
            (status_color, status_text)
        };
        // Red is not left to its colour: why, in words, in the bar itself.
        let why = self.states(core).into_iter().next().filter(|s| s.0 == RED && !s.2.is_empty()).map(|s| s.2);
        let text = match why {
            Some(why) => format!("{text} · {}", why.lines().next().unwrap_or_default()),
            None => text,
        };
        let title = format!("R08 Twin · {text}");
        if title != self.title {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.title = title;
        }
        // The whole bar in the state's colour, dark enough that its text stays readable; or plain, as set.
        let share = if role_missing {
            0.52
        } else if self.cfg.settings.color_bar {
            0.38
        } else {
            0.0
        };
        let mix = |a: u8, b: u8| (a as f32 + (b as f32 - a as f32) * share) as u8;
        let fill = Color32::from_rgb(mix(PANEL.r(), color.r()), mix(PANEL.g(), color.g()), mix(PANEL.b(), color.b()));
        let frame = egui::Frame::new().fill(fill).inner_margin(egui::Margin::symmetric(10, 3));
        egui::Panel::top("window-bar").frame(frame).show(ui, |ui| {
            let bar = ui.max_rect().expand(3.0);
            let buttons = ui.horizontal(|ui| {
                ui.add(egui::Label::new(RichText::new("R08 Twin").strong()).selectable(false));
                ui.add_space(6.0);
                let (dot, _) = ui.allocate_exact_size(vec2(14.0, 14.0), Sense::hover());
                state_mark(ui.painter(), dot.center(), color);
                // Room is left for the buttons on the right; a long state is cut short, and whole on hover.
                if let Some((done, what)) = &progress {
                    ui.add_space(6.0);
                    let bar = egui::ProgressBar::new(*done)
                        .text(format!("{what} · {:.0}%", done * 100.0))
                        .desired_width(230.0)
                        .desired_height(16.0);
                    ui.add(bar);
                    ui.ctx().request_repaint_after(Duration::from_millis(250));
                }
                ui.scope(|ui| {
                    ui.set_max_width((ui.available_width() - if role_missing { 450.0 } else { 360.0 }).max(80.0));
                    let hover = if detail.is_empty() { text.clone() } else { detail.clone() };
                    let words = if role_missing || self.cfg.settings.color_bar { Color32::WHITE } else { color };
                    ui.add(egui::Label::new(RichText::new(&text).color(words)).selectable(false).truncate())
                        .on_hover_text(hover);
                });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if chrome::window_buttons(ui, true) {
                        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                    }
                    ui.add_space(8.0);
                    if self.setup_wizard.is_none() && chrome::cog(ui, "Settings") {
                        self.settings_open = !self.settings_open;
                    }
                    let help =
                        ui.add(egui::Button::new(RichText::new("?").strong()).frame(false).min_size(vec2(26.0, 26.0)));
                    chrome::named(&help, "Keys and mouse");
                    if help.on_hover_text("Keys and mouse (F1)").clicked() {
                        self.help_open = !self.help_open;
                    }
                    let abort = egui::Button::new(RichText::new("ABORT").strong().color(Color32::WHITE))
                        .fill(Color32::from_rgb(0xb3, 0x2b, 0x24))
                        .min_size(vec2(96.0, 24.0));
                    if ui.add(abort).on_hover_text("Stops the job and presses Abort on the panel").clicked() {
                        core.abort();
                    }
                    if role_missing {
                        let blocker = core.role_vote_blocker();
                        let vote = egui::Button::new(RichText::new("Vote for me").strong())
                            .fill(Color32::from_rgb(0x9c, 0x78, 0x18));
                        let vote = ui.add_enabled(blocker.is_none(), vote).on_hover_text(blocker.unwrap_or(
                            "Sends /vote for your account on the robot's server; it does not start a move.",
                        ));
                        if vote.clicked() {
                            core.vote_for_role(clock());
                        }
                    }
                    self.update_notice(ui, core);
                    ui.min_rect()
                })
                .inner
            });
            chrome::drag_area(ui, bar, buttons.inner);
        });
    }

    /// A word in the window bar when a new version is there, or has been installed.
    fn update_notice(&mut self, ui: &mut Ui, core: &Core) {
        let button = |text: String| egui::Button::new(RichText::new(text).color(YELLOW)).frame(false);
        match &self.updater.stage {
            Stage::Available(r) | Stage::Ready(r, _) => {
                let tip = "A new version is out. Open the settings to update";
                if ui.add(button(format!("Version {} is out", r.label()))).on_hover_text(tip).clicked() {
                    self.settings_open = true;
                }
            }
            Stage::Downloading(r, _) | Stage::Installing(r) => {
                ui.label(RichText::new(format!("Updating to {}…", r.label())).color(MUTED));
            }
            Stage::Installed(r) => {
                let idle = !core.guide.active();
                let restart = ui.add_enabled(idle, button(format!("Restart for {}", r.label())));
                if restart.on_hover_text("Closes the app and opens the new version").clicked() {
                    self.restart(ui.ctx());
                }
            }
            _ => {}
        }
    }

    fn restart(&mut self, ctx: &egui::Context) {
        update::restart_after_exit(self.updater.install.program());
        ctx.send_viewport_cmd_to(egui::ViewportId::ROOT, egui::ViewportCommand::Close);
    }

    /// Copy what helps to find a problem, and say so.
    fn copy_diagnostics(&mut self, ui: &mut Ui, core: &Core) -> egui::Response {
        let copied = clock() - self.copied_at < 3.0;
        let b = ui.button(if copied { "Copied" } else { "Copy diagnostics" }).on_hover_text(
            "Copies the version, system, plugin, vote and reading state and the latest log lines, to paste into a \
             message when something does not work. It includes your Discord user name.",
        );
        if b.clicked() {
            ui.ctx().copy_text(diagnostics::report(core, &self.updater.install.describe()));
            self.copied_at = clock();
        }
        b
    }

    /// Save everything in one file, and bring it back from one.
    fn backup_card(&mut self, ui: &mut Ui, core: &Core) {
        let got = self.backup_file.as_ref().and_then(|r| r.try_recv().ok());
        if got.is_some() {
            self.backup_file = None;
        }
        match got {
            Some(Ok(files::Done::Saved(path))) => self.backup_note = (format!("Backed up to {}", path.display()), true),
            Some(Ok(files::Done::Opened(b))) => self.backup_open = Some(*b),
            Some(Ok(files::Done::Cancelled)) | None => {}
            Some(Err(e)) => self.backup_note = (format!("That did not work: {e:#}."), false),
        }
        card(ui, "Backup", |ui| {
            ui.label(
                RichText::new(
                    "One file with all settings, waypoints, routes, mapped objects, controller bindings and learned digits.",
                )
                .color(MUTED)
                .size(12.0),
            );
            let Some(dir) = self.dir.clone() else {
                ui.colored_label(AMBER, "The settings cannot be saved now (see Log), so there is nothing to back up.");
                return;
            };
            if let Some(b) = &self.backup_open {
                ui.label(format!("This backup was made on {} by R08 Twin {}.", date(b.made), b.app));
                ui.label(
                    "Restoring replaces everything listed above and restarts the app. What is there now is kept as a \
                     backup in the settings folder first.",
                );
                let (mut restore, mut cancel) = (false, false);
                ui.horizontal(|ui| {
                    restore = ui
                        .add_enabled(!core.guide.active(), primary("Restore and restart"))
                        .on_disabled_hover_text("Finish or cancel the move first")
                        .clicked();
                    cancel = ui.button("Cancel").clicked();
                });
                if restore {
                    let b = self.backup_open.take().unwrap();
                    match backup::restore(&b, &self.cfg, &dir) {
                        Ok(_) => {
                            // Nothing in memory may be written over what was restored.
                            self.dir = None;
                            self.restart(ui.ctx());
                        }
                        Err(e) => self.backup_note = (format!("Nothing was restored: {e:#}."), false),
                    }
                }
                if cancel {
                    self.backup_open = None;
                }
                return;
            }
            ui.horizontal_wrapped(|ui| {
                let idle = self.backup_file.is_none();
                let ctx = ui.ctx().clone();
                let mut start = |job: Box<dyn FnOnce() -> anyhow::Result<files::Done<Backup>> + Send>| {
                    let (tx, rx) = channel();
                    let ctx = ctx.clone();
                    std::thread::spawn(move || {
                        _ = tx.send(job());
                        ctx.request_repaint();
                    });
                    self.backup_file = Some(rx);
                };
                if ui.add_enabled(idle, egui::Button::new("Back up…")).clicked() {
                    // The learned digits on disk must be the latest.
                    let saved = self.bank.lock().unwrap().save();
                    match saved.and_then(|()| backup::make(&self.cfg, &dir)) {
                        Ok(data) => {
                            let fallback = dir.join("backups");
                            start(Box::new(move || backup::export(data, &fallback)));
                        }
                        Err(e) => self.backup_note = (format!("That did not work: {e:#}."), false),
                    }
                }
                if ui.add_enabled(idle, egui::Button::new("Restore…")).clicked() {
                    start(Box::new(backup::import));
                }
                let (text, good) = &self.backup_note;
                ui.label(RichText::new(text).color(if *good { MUTED } else { AMBER }).size(12.0));
            });
        });
    }

    /// Version, updates and diagnostics, in the settings.
    fn updates_card(&mut self, ui: &mut Ui, core: &Core) {
        card(ui, "Updates", |ui| {
            let install = &self.updater.install;
            ui.label(format!("R08 Twin {}", update::VERSION));
            ui.label(RichText::new(install.describe()).color(MUTED).size(12.0));
            let cannot = install.cannot();
            let quiet = install.quiet();
            let (repaint, busy) = (
                {
                    let ctx = ui.ctx().clone();
                    move || ctx.request_repaint()
                },
                self.updater.busy(),
            );
            let mut restart = false;
            match self.updater.stage.clone() {
                Stage::Idle => {
                    ui.colored_label(MUTED, "Not checked yet.");
                }
                Stage::Checking => {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label("Looking for a new version…");
                    });
                }
                Stage::UpToDate => {
                    ui.colored_label(GREEN, "This is the latest version.");
                }
                Stage::Available(r) => {
                    ui.colored_label(YELLOW, format!("Version {} is out.", r.label()));
                    match &cannot {
                        Some(why) => {
                            ui.label(RichText::new(why).color(MUTED).size(12.0));
                        }
                        None => {
                            let label = if quiet { "Update" } else { "Update (asks for your password)" };
                            if ui.add_enabled(!busy, primary(label)).clicked() {
                                self.updater.update_now(repaint.clone());
                            }
                        }
                    }
                    ui.hyperlink_to("What is new", &r.page);
                }
                Stage::Downloading(r, done) => {
                    let total = r.file_for(install).map_or(0, |a| a.size).max(1);
                    let got = done.load(std::sync::atomic::Ordering::Relaxed);
                    ui.label(format!("Downloading {}…", r.label()));
                    ui.add(egui::ProgressBar::new(got as f32 / total as f32).desired_height(6.0).fill(YELLOW));
                    ui.ctx().request_repaint_after(Duration::from_millis(200));
                }
                Stage::Ready(r, _) => {
                    ui.colored_label(YELLOW, format!("Version {} is downloaded.", r.label()));
                    if ui.add_enabled(!busy, primary("Install (asks for your password)")).clicked() {
                        self.updater.update_now(repaint.clone());
                    }
                }
                Stage::Installing(r) => {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(format!("Installing {}…", r.label()));
                    });
                }
                Stage::Installed(r) => {
                    ui.colored_label(
                        GREEN,
                        format!("Version {} is installed. It runs from the next start.", r.label()),
                    );
                    let idle = !core.guide.active();
                    restart = ui
                        .add_enabled(idle, primary("Restart now"))
                        .on_disabled_hover_text("Finish or cancel the move first")
                        .clicked();
                }
                Stage::Failed(e) => {
                    ui.colored_label(AMBER, format!("The update did not work: {e}"));
                }
            }
            ui.horizontal(|ui| {
                let waiting = matches!(self.updater.stage, Stage::Installed(_) | Stage::Ready(..));
                if ui.add_enabled(!busy && !waiting, egui::Button::new("Check now")).clicked() {
                    self.updater.check(repaint.clone());
                }
                ui.hyperlink_to("All releases", update::RELEASES);
            });
            let s = &mut self.cfg.settings;
            ui.checkbox(&mut s.check_updates, "Look for new versions")
                .on_hover_text("Asks GitHub for the latest release at start and every 6 hours");
            ui.add_enabled_ui(s.check_updates && cannot.is_none(), |ui| {
                let tip = if quiet {
                    "Downloads and installs a new version by itself. It runs from the next start; nothing restarts \
                     while you work."
                } else {
                    "Downloads a new version by itself. Installing a package needs your password, so that waits for you."
                };
                ui.checkbox(&mut s.auto_update, "Update automatically").on_hover_text(tip);
            });
            ui.separator();
            ui.horizontal(|ui| {
                self.copy_diagnostics(ui, core);
                ui.label(RichText::new("for a message about a problem").color(MUTED).size(12.0));
            });
            if restart {
                self.restart(ui.ctx());
            }
        });
    }

    /// The settings in a window of their own, with the same kind of bar.
    fn settings_window(&mut self, ui: &mut Ui, core: &mut Core) {
        let id = egui::ViewportId::from_hash_of("settings");
        let builder = egui::ViewportBuilder::default()
            .with_title("R08 Twin settings")
            .with_app_id(desktop::APP_ID)
            .with_icon(desktop::icon())
            .with_inner_size([470.0, 640.0])
            .with_min_inner_size([380.0, 300.0])
            .with_decorations(false);
        ui.ctx().show_viewport_immediate(id, builder, |ui, _| {
            chrome::resize_edges(ui.ctx());
            let mut close = ui.input(|i| i.viewport().close_requested());
            let frame = egui::Frame::new().fill(PANEL).inner_margin(egui::Margin::symmetric(10, 3));
            egui::Panel::top("settings-bar").frame(frame).show(ui, |ui| {
                let bar = ui.max_rect().expand(3.0);
                let buttons = ui.horizontal(|ui| {
                    ui.add(egui::Label::new(RichText::new("Settings").strong()).selectable(false));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        close |= chrome::window_buttons(ui, false);
                        ui.min_rect()
                    })
                    .inner
                });
                chrome::drag_area(ui, bar, buttons.inner);
            });
            egui::CentralPanel::default().frame(egui::Frame::new().fill(BG).inner_margin(10)).show(ui, |ui| {
                egui::ScrollArea::vertical().auto_shrink(false).show(ui, |ui| self.settings_tab(ui, core));
            });
            if close {
                self.settings_open = false;
            }
        });
    }

    fn settings_tab(&mut self, ui: &mut Ui, core: &mut Core) {
        card(ui, "Moves", |ui| {
            let s = &mut self.cfg.settings;
            egui::Grid::new("move-settings").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                let mut num = |label: &str, v: &mut f64, range: std::ops::RangeInclusive<f64>, unit: &str| {
                    ui.label(label);
                    ui.add(egui::DragValue::new(v).range(range).speed(0.05).suffix(unit));
                    ui.end_row();
                };
                num("Position tolerance", &mut s.pos_tol, 0.05..=2.0, " in");
                num("Angle tolerance", &mut s.ang_tol, 0.5..=10.0, "°");
                num("Settle time", &mut s.settle, 0.2..=5.0, " s");
            });
            ui.horizontal(|ui| {
                let s = &mut self.cfg.settings;
                ui.label("Error timeout").on_hover_text(
                    "How long the robot may take to start moving after a press, as seen on the stream, before that counts \
                     as an error",
                );
                ui.selectable_value(&mut s.measure_delay, true, "Automatic")
                    .on_hover_text("From the measured delay of the stream");
                ui.selectable_value(&mut s.measure_delay, false, "Manual");
                if s.measure_delay {
                    let wait = core.latency.wait();
                    let text = match core.latency.measured() {
                        Some((d, _)) => format!("{wait:.1} s (stream delay {d:.1} s)"),
                        None => format!("{wait:.0} s until a move is measured"),
                    };
                    ui.label(RichText::new(text).color(MUTED).size(12.0));
                } else {
                    ui.add(egui::DragValue::new(&mut s.motion_wait).range(1.0..=60.0).speed(0.1).suffix(" s"));
                    if let Some((d, _)) = core.latency.measured().filter(|(d, _)| *d >= s.motion_wait) {
                        ui.colored_label(AMBER, format!("The stream is {d:.1} s late"));
                    }
                }
            });

            ui.checkbox(&mut self.cfg.settings.ignore_step_error, "Ignore step size errors").on_hover_text(
                "When the panel does not show a new step size within 3.5 s, carry on as if it had changed. \
                 The next move shows if it did not, and the job plans again.",
            );
        });

        card(ui, "Press for me", |ui| {
            let s = &mut self.cfg.settings;
            ui.checkbox(&mut s.press_ahead, "Press ahead, without waiting to see each press").on_hover_text(
                "The robot moves several axes at once. The first plan of a job is then pressed as fast as the bot takes \
                 presses, each one only once the robot should be done with the last press on the same axis. The \
                 pose is checked at the end, and anything left is put right one press at a time. Not near a joint \
                 limit, as the path between the presses is not checked.",
            );
            ui.label(
                RichText::new(
                    "How long a press takes comes from the robot controller's limits: J1 3.6°/s, J2 2.8°/s, J3 3°/s, \
                     J4 and J5 13.75°/s, J6 15.5°/s, with their accelerations, and 0.3 m/s and 15°/s for the tool.",
                )
                .color(MUTED)
                .size(12.0),
            );
        });

        card(ui, "Joint limits", |ui| {
            let s = &mut self.cfg.settings;
            ui.checkbox(&mut s.limit_stop, "Keep planned moves away from the joint limits").on_hover_text(
                "The joint angles come from the model, so they are estimates. J4 and J6 have no limits.",
            );
            ui.horizontal(|ui| {
                ui.label("Warn at");
                ui.add(egui::DragValue::new(&mut s.limit_warn).range(1.0..=45.0).speed(0.1).suffix("°"));
                if s.limit_stop {
                    ui.label("stop at");
                    ui.add(egui::DragValue::new(&mut s.limit_margin).range(1.0..=30.0).speed(0.1).suffix("°"));
                }
                ui.label("from a limit");
            });
        });

        card(ui, "AI tools", |ui| {
            let s = &mut self.cfg.settings;
            ui.checkbox(&mut s.mcp_moves, "Let AI tools move the robot").on_hover_text(
                "AI clients connected through the app's MCP server may then start moves, which the app plans, checks \
                 against the joint limits and presses like Press for me. They can always read the robot's state, \
                 plan, stop and abort.",
            );
            ui.label(
                RichText::new(
                    "Connect an AI client such as Claude Code or Claude Desktop with this command as a local (stdio) \
                     MCP server. It reaches this window while it is open. Moves by AI tools always keep to the joint \
                     limits, never vote, and do not start while others have the controller role unless asked to.",
                )
                .color(MUTED)
                .size(12.0),
            );
            let exe = desktop::program().map_or("r08-twin".into(), |p| p.display().to_string());
            let command = format!("claude mcp add r08-twin -- \"{exe}\" --mcp");
            ui.horizontal_wrapped(|ui| {
                ui.code(&command);
                if ui.small_button("Copy").clicked() {
                    ui.ctx().copy_text(command.clone());
                }
            });
        });

        card(ui, "Discord plugin", |ui| {
            let port = self.cfg.settings.bridge_port;
            if self.port_text.is_empty() {
                self.port_text = port.to_string();
            }
            ui.horizontal(|ui| {
                ui.label("Port").on_hover_text(
                    "Give each Discord account's R08Twin plugin its own port in the plugin settings, e.g. 42808 for \
                     your main account and 42809 for your alt. Then switch accounts here, without turning the plugin \
                     off and on.",
                );
                let edit = ui.add(egui::TextEdit::singleline(&mut self.port_text).desired_width(70.0));
                let entered = edit.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                let typed = self.port_text.trim().parse::<u16>().ok().filter(|p| *p >= 1024);
                let changed = typed.is_some_and(|p| p != port);
                if (ui.add_enabled(changed, egui::Button::new("Use")).clicked() || entered && changed)
                    && let Some(p) = typed
                {
                    self.cfg.settings.bridge_port = p;
                    self.port_text = p.to_string();
                } else if typed.is_none() && !edit.has_focus() {
                    self.port_text = port.to_string();
                }
                if typed.is_none() && edit.has_focus() {
                    ui.label(RichText::new("1024 to 65535").color(MUTED).size(12.0));
                }
            });
            let who = match &core.plugin {
                _ if core.sim.is_some() => "Simulation: the plugin is not used.".to_owned(),
                Some(s) if !s.account.is_empty() => format!("Connected: {}", s.account),
                Some(_) => "Connected.".to_owned(),
                None => format!("Waiting for a plugin on port {port}."),
            };
            ui.label(RichText::new(who).color(MUTED).size(12.0));
        });

        card(ui, "Before a move starts", |ui| {
            ui.checkbox(
                &mut self.cfg.settings.vote_on_go,
                "Vote for myself when I lack the Stream Controller role",
            )
            .on_hover_text(
                "When your account does not have the Stream Controller role, “Press for me” and the controller's Go \
                 ask for a second press, then send /vote for your Discord account in the stream's voice channel. The \
                 move starts once you have the role; without it after 60 s, it does not start. With the role, no vote \
                 is ever sent.",
            );
            ui.checkbox(
                &mut self.cfg.settings.warn_controllers,
                "Ask first when another Stream Controller is in the voice chat",
            )
            .on_hover_text("“Press for me” and the controller's Go then need a second press within 10 s.");
        });

        card(ui, "Window", |ui| {
            ui.horizontal(|ui| {
                ui.label("Size of text and controls");
                let mut pct = (self.cfg.settings.ui_scale * 100.0).round();
                let slider = egui::Slider::new(&mut pct, 50.0..=250.0).step_by(10.0).suffix(" %");
                if ui.add(slider).changed() {
                    self.cfg.settings.ui_scale = ui_scale(pct / 100.0);
                    ui.ctx().set_zoom_factor(self.cfg.settings.ui_scale);
                }
            });
            ui.label(
                RichText::new("Ctrl + and Ctrl − change it too, and Ctrl 0 sets it back.").color(MUTED).size(12.0),
            );
            ui.checkbox(&mut self.cfg.settings.alarm_sound, "Play a sound when the app turns red").on_hover_text(
                "With the notification that says why, so that it is heard while you watch the stream. Where the \
                 desktop plays notification sounds.",
            );
            ui.checkbox(&mut self.cfg.settings.color_bar, "Colour the window bar by what is going on").on_hover_text(
                "The robot's own colour: green when its panel shows IDLE, yellow while MOVING, red for any other \
                 state or when the read-out is lost. Amber when the app waits for you, red when a move needs \
                 attention. Off, only the dot and the words in the bar show it.",
            );
        });

        card(ui, "3D view", |ui| {
            let s = &mut self.cfg.settings;
            egui::Grid::new("view-settings").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                ui.label("Drawn arm speed");
                ui.add(egui::DragValue::new(&mut s.viz_deg_s).range(5.0..=180.0).speed(0.05).suffix("°/s"));
                ui.end_row();
                ui.label("Drawn arm smoothing");
                ui.add(egui::DragValue::new(&mut s.pose_smoothing).range(0.05..=1.0).speed(0.05));
                ui.end_row();
            });
        });

        let mut check_ollama = false;
        let check_ctx = ui.ctx().clone();
        card(ui, "Local AI", |ui| {
            let s = &mut self.cfg.settings;
            ui.horizontal(|ui| {
                ui.label("Model");
                ui.add(egui::TextEdit::singleline(&mut s.ai_model).desired_width(180.0));
            });
            ui.horizontal(|ui| {
                ui.label("Address");
                ui.add(egui::TextEdit::singleline(&mut s.ai_url).desired_width(240.0));
            });
            if ui.button("Check Ollama and models").clicked() {
                check_ollama = true;
            }
            if s.camera_ai_calibration || self.ollama_check.is_some() {
                ollama_check_ui(ui, self.ollama_check.as_ref(), s);
            }
        });
        if check_ollama {
            self.start_ollama_check(check_ctx);
        }

        self.backup_card(ui, core);
        self.updates_card(ui, core);
    }

    fn share(&mut self, core: &mut Core, source: Option<Source>) {
        self.cfg.use_discord = false;
        core.use_share(source.map(Capture::start), self.cfg.table, self.cfg.banner);
    }

    /// Choose a stream that Discord knows about.
    fn discord_source(&mut self, ui: &mut Ui, core: &mut Core) {
        let streams = core.plugin.as_ref().map(|p| p.streams.clone()).unwrap_or_default();
        if streams.is_empty() {
            ui.label(
                RichText::new("No streams seen in Discord. This needs the R08Twin plugin.").color(MUTED).size(12.0),
            );
        }
        for s in &streams {
            let on = self.cfg.use_discord && self.cfg.discord.as_ref().is_some_and(|d| d.key == s.key);
            let text = format!("{} in {}{}", s.name, s.channel, if s.watching { "" } else { " (not open in Discord)" });
            let choose = ui.add_enabled(core.sim.is_none(), egui::Button::selectable(on, text).truncate());
            if choose.on_hover_text("Read this stream through Discord, without sharing the screen").clicked() && !on {
                let known = self.cfg.discord.take().filter(|d| d.key == s.key);
                let chosen = known.unwrap_or_else(|| DiscordStream { key: s.key.clone(), ..Default::default() });
                let chosen = DiscordStream { name: s.name.clone(), ..chosen };
                core.use_discord(&chosen);
                self.cfg.discord = Some(chosen);
                self.cfg.use_discord = true;
            }
        }
    }

    fn stream_tab(&mut self, ui: &mut Ui, core: &mut Core) {
        let Some(plugin) = &core.plugin else {
            ui.label(RichText::new("This needs the R08Twin plugin in Discord; see Setup.").color(MUTED));
            return;
        };
        for s in &plugin.streams {
            card(ui, &format!("{} in {}", s.name, s.channel), |ui| {
                if !s.topic.is_empty() {
                    ui.label(&s.topic);
                }
                let mut facts = vec![if s.watching { "open in Discord" } else { "not open in Discord" }.to_owned()];
                if s.watching {
                    facts.push(format!("{} watching", s.viewers));
                    if !matches!(s.state.as_str(), "" | "ACTIVE") {
                        facts.push(s.state.to_lowercase());
                    }
                }
                let read = self.cfg.discord.as_ref().filter(|d| self.cfg.use_discord && d.key == s.key);
                if read.is_some() {
                    facts.push(match core.capture.as_ref().and_then(Capture::frame) {
                        Some(f) => format!("read at {}×{}", f.w, f.h),
                        None => "no picture".into(),
                    });
                }
                ui.label(RichText::new(facts.join(", ")).color(MUTED));
            });
        }
        if plugin.streams.is_empty() {
            card(ui, "No stream", |ui| {
                ui.label(RichText::new("Nobody is streaming on the robot's server right now.").color(MUTED));
            });
        }
        if !plugin.text.is_empty() {
            card(ui, "Control panel", |ui| {
                ui.label(plain(&plugin.text));
            });
        }
        card(ui, "Chat", |ui| {
            // Write back: the channels whose messages came, newest first.
            let mut channels: Vec<(String, String)> = Vec::new();
            for m in core.chat.newest_first() {
                if !m.channel_id.is_empty() && !channels.iter().any(|(id, _)| *id == m.channel_id) {
                    channels.push((m.channel_id.clone(), m.channel.clone()));
                }
            }
            if self.say_channel.as_ref().is_none_or(|c| !channels.iter().any(|(id, _)| id == c)) {
                self.say_channel = channels.first().map(|(id, _)| id.clone());
            }
            if let Some(id) = self.say_channel.clone() {
                let name = channels.iter().find(|(c, _)| *c == id).map_or(String::new(), |(_, n)| n.clone());
                let sending = core.say_pending.is_some();
                ui.horizontal(|ui| {
                    egui::ComboBox::from_id_salt("say channel").width(110.0).selected_text(format!("#{name}")).show_ui(
                        ui,
                        |ui| {
                            for (c, n) in &channels {
                                ui.selectable_value(&mut self.say_channel, Some(c.clone()), format!("#{n}"));
                            }
                        },
                    );
                    let field = ui.add_enabled(
                        !sending,
                        egui::TextEdit::singleline(&mut self.say_text)
                            .hint_text(format!("Message #{name}"))
                            .char_limit(2000)
                            .desired_width(ui.available_width() - 60.0),
                    );
                    let enter = field.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    let send = ui.add_enabled(!sending && !self.say_text.trim().is_empty(), egui::Button::new("Send"));
                    if (enter || send.clicked()) && !self.say_text.trim().is_empty() {
                        core.say(&id, &name, &self.say_text, clock());
                        if core.say_pending.is_some() {
                            self.say_text.clear();
                        }
                        field.request_focus();
                    }
                });
                if sending {
                    ui.label(RichText::new("Sending…").color(MUTED).size(12.0));
                }
            } else if self.cfg.use_discord {
                ui.label(
                    RichText::new("Writing back works once a message has come from a channel.").color(MUTED).size(12.0),
                );
            }
            ui.horizontal(|ui| {
                for (f, name) in [
                    (ChatFilter::All, "All"),
                    (ChatFilter::BotsAndStreamers, "Bots and streamers"),
                    (ChatFilter::Positions, "With positions"),
                ] {
                    ui.selectable_value(&mut self.chat_filter, f, name);
                }
            });
            let filter = self.chat_filter;
            let mut shown = core.chat.newest_first().filter(|m| match filter {
                ChatFilter::All => true,
                ChatFilter::BotsAndStreamers => m.bot || m.streamer,
                ChatFilter::Positions => !m.poses.is_empty(),
            });
            let mut target = None;
            let mut any = false;
            for m in shown.by_ref().take(100) {
                any = true;
                ui.separator();
                ui.horizontal_wrapped(|ui| {
                    let color = if m.streamer {
                        YELLOW
                    } else if m.bot {
                        GREEN
                    } else {
                        TEXT
                    };
                    ui.label(RichText::new(&m.author).strong().color(color));
                    ui.label(RichText::new(format!("{}, {}", m.channel, ago(m.time))).color(MUTED).size(12.0));
                });
                ui.label(plain(&m.text));
                for p in &m.poses {
                    let parts = (0..6).filter_map(|i| p[i].map(|v| format!("{} {}", AXES[i], fmt_axis(i, v))));
                    let button = ui.button(format!("Use as target: {}", parts.collect::<Vec<_>>().join("  ")));
                    if button.on_hover_text("Only fills in the target on the Move tab").clicked() {
                        target = Some(*p);
                    }
                }
            }
            if !any {
                ui.label(RichText::new("Nothing yet.").color(MUTED));
            }
            if let Some(t) = target {
                self.set_fields(&t);
                self.tab = Tab::Move;
            }
        });
    }

    /// The stream's picture as a texture, refreshed at the configured camera frame rate, and the view it shows.
    fn picture_texture(&mut self, ctx: &egui::Context, frame: &Frame) -> egui::TextureId {
        let now = clock();
        let interval = 1.0 / self.cfg.settings.camera_fps.clamp(1.0, 30.0);
        if self.texture.is_none() || now - self.texture_t >= interval {
            self.texture_t = now;
            let rgba: Vec<u8> = frame.bgra.chunks_exact(4).flat_map(|p| [p[2], p[1], p[0], 255]).collect();
            let img = egui::ColorImage::from_rgba_unmultiplied([frame.w, frame.h], &rgba);
            self.view_thumb = camera::thumb(frame);
            match &mut self.texture {
                Some(t) => t.set(img, egui::TextureOptions::LINEAR),
                None => self.texture = Some(ctx.load_texture("capture", img, egui::TextureOptions::LINEAR)),
            }
        }
        self.texture.as_ref().expect("made above").id()
    }

    fn region_picker(&mut self, ui: &mut Ui, core: &mut Core, frame: &Arc<Frame>) {
        let texture = self.picture_texture(ui.ctx(), frame);
        // As large as fits, centred.
        let area = ui.available_rect_before_wrap().shrink(8.0);
        let fit = (area.width() / frame.w as f32).min(area.height() / frame.h as f32);
        let rect = Align2::CENTER_CENTER.align_size_within_rect(vec2(frame.w as f32, frame.h as f32) * fit, area);
        let resp = ui.allocate_rect(rect, Sense::click_and_drag()).on_hover_cursor(egui::CursorIcon::Crosshair);
        resp.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, true, "The shared picture: click to mark"));
        self.zoom_view(ui, &resp, rect);
        // Where the whole picture is on the screen: larger than the space for it when zoomed in.
        let view = self.zoomed(rect);
        let scale = view.width() / frame.w as f32;
        let p = ui.painter_at(rect);
        let shown = egui::Rect::from_min_max(
            pos2((rect.min.x - view.min.x) / view.width(), (rect.min.y - view.min.y) / view.height()),
            pos2((rect.max.x - view.min.x) / view.width(), (rect.max.y - view.min.y) / view.height()),
        );
        p.image(texture, rect, shown, Color32::WHITE);
        for (r, c) in [(core.banner, AMBER), (core.table, YELLOW)] {
            if let Some(r) = r {
                let min = view.min + vec2(r.left as f32, r.top as f32) * scale;
                let b = egui::Rect::from_min_size(min, vec2(r.width as f32, r.height as f32) * scale);
                p.rect_stroke(b, 0.0, Stroke::new(2.0, c), egui::StrokeKind::Outside);
            }
        }
        self.twin_on_picture(&p, view);
        if self.cfg.settings.overlay_base || self.base_draw.is_some() {
            self.base_on_picture(&p, view);
        }
        let hint = if self.view_zoom > 1.01 {
            format!("{:.1}×: scroll to zoom, right-drag to move, middle-click for all of it", self.view_zoom)
        } else {
            "Scroll on the picture to zoom in".to_owned()
        };
        let corner = rect.left_bottom() + vec2(6.0, -6.0);
        let galley = p.layout_no_wrap(hint, egui::FontId::proportional(12.0), TEXT);
        let back = egui::Rect::from_min_size(corner - vec2(0.0, galley.size().y), galley.size()).expand(3.0);
        p.rect_filled(back, 3.0, Color32::from_black_alpha(160));
        p.galley(back.min + vec2(3.0, 3.0), galley, TEXT);
        if self.base_draw.is_some() {
            self.draw_base(ui, &resp, &p, view);
            return;
        }
        if let Some(capture) = self.plate_corner_capture.filter(|c| self.cam_sel == Some(c.cam)) {
            if resp.clicked()
                && let Some(pos) = resp.interact_pointer_pos()
            {
                let at = [((pos.x - view.min.x) / view.width()) as f64, ((pos.y - view.min.y) / view.height()) as f64];
                self.capture_plate_corner_point(core, frame, at, capture);
            }
            return;
        }
        if self.tip_check_click {
            if resp.clicked_by(egui::PointerButton::Primary)
                && let Some(pos) = resp.interact_pointer_pos()
            {
                let at = [((pos.x - view.min.x) / view.width()) as f64, ((pos.y - view.min.y) / view.height()) as f64];
                self.add_tip_check(core, frame, at);
            }
            return;
        }
        if self.cam_clicking && self.cam_sel.is_some_and(|i| i < self.cfg.cameras.len()) {
            if resp.clicked()
                && let Some(pos) = resp.interact_pointer_pos()
            {
                let at = [((pos.x - view.min.x) / view.width()) as f64, ((pos.y - view.min.y) / view.height()) as f64];
                self.add_camera_point(core, frame, at, self.cam_mark);
            }
            return;
        }
        if resp.drag_started_by(egui::PointerButton::Primary) {
            self.drag_from = ui.input(|i| i.pointer.press_origin());
        }
        if let (Some(a), Some(b)) = (self.drag_from, resp.interact_pointer_pos()) {
            let b = rect.clamp(b);
            let sel = egui::Rect::from_two_pos(a, b);
            p.rect_stroke(sel, 0.0, Stroke::new(1.5, Color32::WHITE), egui::StrokeKind::Inside);
            if resp.drag_stopped() {
                self.drag_from = None;
                let (min, size) = ((sel.min - view.min) / scale, sel.size() / scale);
                if size.x >= 20.0 && size.y >= 8.0 {
                    let r = Region {
                        left: min.x.round() as i32,
                        top: min.y.round() as i32,
                        width: size.x.round() as u32,
                        height: size.y.round() as u32,
                    };
                    if let Some(s) = self.cfg.discord.as_mut().filter(|_| self.cfg.use_discord) {
                        s.size = Some([frame.w as u32, frame.h as u32]);
                        match self.pick {
                            Pick::Table => s.table = Some(r),
                            Pick::Banner => s.banner = Some(r),
                        }
                        core.use_discord(s);
                    } else {
                        match self.pick {
                            Pick::Table => (core.table, self.cfg.table) = (Some(r), Some(r)),
                            Pick::Banner => (core.banner, self.cfg.banner) = (Some(r), Some(r)),
                        }
                    }
                }
            }
        }
    }

    /// Scrolling on the picture zooms in or out about the pointer, a right drag moves it, a middle click shows it all.
    fn zoom_view(&mut self, ui: &Ui, resp: &egui::Response, rect: egui::Rect) {
        if resp.clicked_by(egui::PointerButton::Middle) {
            (self.view_zoom, self.view_mid) = (1.0, vec2(0.5, 0.5));
        }
        if resp.dragged_by(egui::PointerButton::Secondary) {
            let size = rect.size() * self.view_zoom;
            self.view_mid -= vec2(resp.drag_delta().x / size.x, resp.drag_delta().y / size.y);
        }
        if let Some(q) = resp.hover_pos() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta.y, i.zoom_delta()));
            let by = (scroll / 400.0).exp() * pinch;
            if (by - 1.0).abs() > 1e-4 {
                // The part of the picture under the pointer stays under it.
                let view = self.zoomed(rect);
                let under = vec2((q.x - view.min.x) / view.width(), (q.y - view.min.y) / view.height());
                self.view_zoom = (self.view_zoom * by).clamp(1.0, MOST_ZOOM);
                let size = rect.size() * self.view_zoom;
                let min = q - vec2(under.x * size.x, under.y * size.y);
                self.view_mid = vec2((rect.center().x - min.x) / size.x, (rect.center().y - min.y) / size.y);
            }
        }
        let half = 0.5 / self.view_zoom;
        self.view_mid = vec2(self.view_mid.x.clamp(half, 1.0 - half), self.view_mid.y.clamp(half, 1.0 - half));
    }

    /// Where the whole picture is on the screen as zoomed, given the space `rect` that shows it.
    fn zoomed(&self, rect: egui::Rect) -> egui::Rect {
        let size = rect.size() * self.view_zoom;
        let min = rect.center() - vec2(self.view_mid.x * size.x, self.view_mid.y * size.y);
        egui::Rect::from_min_size(min, size)
    }

    /// The traced base or corners as drawn (green), and the corresponding mesh projections (pink).
    fn base_on_picture(&self, p: &egui::Painter, view: egui::Rect) {
        let drawing = self.base_draw.as_ref().map(|d| d.cam);
        let Some(i) = self.shown_camera(&self.view_thumb).or(drawing).filter(|&i| i < self.cfg.cameras.len()) else {
            return;
        };
        let cam = &self.cfg.cameras[i];
        let screen = |a: [f64; 2]| view.min + vec2(a[0] as f32 * view.width(), a[1] as f32 * view.height());
        let ring = |c: &[[f64; 2]], stroke: Stroke| {
            for k in 0..c.len() {
                p.extend(egui::Shape::dashed_line(&[screen(c[k]), screen(c[(k + 1) % c.len()])], stroke, 6.0, 4.0));
            }
        };
        // Mesh matches show the traced outline's fit error without drawing unrelated edges in its component.
        let (model_color, marked_color) = marks_colors(self.cfg.settings.safe_colors);
        let fit = cam.fit.as_ref().filter(|f| camera::believable(f));
        if let Some(outline) = cam.base.as_deref().filter(|base| base.len() > 4) {
            if let Some(matches) = fit.and_then(|f| camera::base_outline_matches(f, cam.aspect, outline)) {
                let stroke = Stroke::new(1.0, model_color);
                for [marked, mesh] in matches {
                    let marked = screen(marked);
                    let mesh = screen(mesh);
                    p.line_segment([marked, mesh], stroke);
                    p.circle_filled(mesh, 2.0, model_color);
                }
            }
        } else if let Some(seen) = fit.and_then(|f| camera::base_seen(f, cam.aspect)) {
            ring(&seen, Stroke::new(1.5, model_color));
        }
        if drawing.is_none()
            && let Some(base) = &cam.base
        {
            let stroke = Stroke::new(2.0, marked_color);
            for w in base.windows(2) {
                p.line_segment([screen(w[0]), screen(w[1])], stroke);
            }
            if base.len() >= 4 {
                p.line_segment([screen(*base.last().expect("at least four points")), screen(base[0])], stroke);
            }
            if base.len() > 4 {
                p.circle_filled(screen(base[0]), 3.0, marked_color);
            } else {
                for c in base {
                    p.circle_stroke(screen(*c), 4.0, stroke);
                }
            }
        }
        if let Some(plate) = &cam.plate {
            let color = Color32::from_rgb(0x00, 0xd0, 0xff);
            ring(plate, Stroke::new(2.0, color));
            for (i, point) in plate.iter().enumerate() {
                p.circle_filled(screen(*point), 3.0, color);
                p.text(
                    screen(*point) + vec2(6.0, -6.0),
                    Align2::LEFT_BOTTOM,
                    (i + 1).to_string(),
                    egui::FontId::proportional(11.0),
                    color,
                );
            }
        }
    }

    /// Click or drag base corners, or trace the footprint outline. Done takes the marked points.
    fn draw_base(&mut self, ui: &Ui, resp: &egui::Response, p: &egui::Painter, view: egui::Rect) {
        let Some(d) = self.base_draw.as_mut() else { return };
        let screen = |a: [f64; 2]| view.min + vec2(a[0] as f32 * view.width(), a[1] as f32 * view.height());
        let picture =
            |s: egui::Pos2| [((s.x - view.min.x) / view.width()) as f64, ((s.y - view.min.y) / view.height()) as f64];
        let near = |corners: &[[f64; 2]], s: egui::Pos2| {
            (0..corners.len())
                .filter(|&k| screen(corners[k]).distance(s) <= PICK_PX)
                .min_by(|&a, &b| screen(corners[a]).distance(s).total_cmp(&screen(corners[b]).distance(s)))
        };
        if resp.drag_started_by(egui::PointerButton::Primary)
            && let Some(o) = ui.input(|i| i.pointer.press_origin())
        {
            d.held = near(&d.corners, o);
            d.tracing = d.outline && d.held.is_none();
            if d.tracing && d.corners.len() < MAX_BASE_OUTLINE_POINTS {
                d.corners.push(picture(o));
            }
        }
        if d.tracing
            && resp.dragged_by(egui::PointerButton::Primary)
            && let Some(at) = resp.interact_pointer_pos()
            && d.corners.len() < MAX_BASE_OUTLINE_POINTS
            && d.corners.last().is_none_or(|last| screen(*last).distance(at) >= TRACE_SPACING_PX)
        {
            d.corners.push(picture(at));
        }
        if let (Some(k), Some(at)) = (d.held, resp.interact_pointer_pos()) {
            d.corners[k] = picture(at);
        }
        if resp.drag_stopped() {
            if d.tracing
                && let Some(at) = resp.interact_pointer_pos()
                && d.corners.len() < MAX_BASE_OUTLINE_POINTS
            {
                d.corners.push(picture(at));
            }
            d.tracing = false;
            d.held = None;
        }
        if resp.clicked_by(egui::PointerButton::Primary)
            && let Some(at) = resp.interact_pointer_pos()
            && near(&d.corners, at).is_none()
            && (d.outline && d.corners.len() < MAX_BASE_OUTLINE_POINTS || !d.outline && d.corners.len() < 4)
        {
            d.corners.push(picture(at));
        }
        if d.outline {
            for w in d.corners.windows(2) {
                p.line_segment([screen(w[0]), screen(w[1])], Stroke::new(1.5, YELLOW));
            }
            if d.corners.len() >= 3 {
                p.line_segment(
                    [screen(*d.corners.last().expect("at least three points")), screen(d.corners[0])],
                    Stroke::new(1.5, YELLOW),
                );
            }
            if let Some(first) = d.corners.first() {
                p.circle_filled(screen(*first), 3.0, YELLOW);
            }
        } else if d.plate {
            for w in d.corners.windows(2) {
                p.line_segment([screen(w[0]), screen(w[1])], Stroke::new(1.5, Color32::from_rgb(0x00, 0xd0, 0xff)));
            }
            if d.corners.len() == 4 {
                p.line_segment(
                    [screen(d.corners[3]), screen(d.corners[0])],
                    Stroke::new(1.5, Color32::from_rgb(0x00, 0xd0, 0xff)),
                );
            }
            for (k, c) in d.corners.iter().enumerate() {
                let s = screen(*c);
                p.circle_stroke(s, 5.0, Stroke::new(2.0, Color32::from_rgb(0x00, 0xd0, 0xff)));
                p.text(
                    s + vec2(7.0, -7.0),
                    Align2::LEFT_BOTTOM,
                    (k + 1).to_string(),
                    egui::FontId::proportional(12.0),
                    Color32::from_rgb(0x00, 0xd0, 0xff),
                );
            }
        } else {
            if let Some(c) = ordered_corners(&d.corners) {
                for w in c.windows(2) {
                    p.line_segment([screen(w[0]), screen(w[1])], Stroke::new(1.5, YELLOW));
                }
                if c.len() == 4 {
                    p.line_segment([screen(c[3]), screen(c[0])], Stroke::new(1.5, YELLOW));
                }
            }
            for (k, c) in d.corners.iter().enumerate() {
                let s = screen(*c);
                p.circle_stroke(s, 5.0, Stroke::new(2.0, YELLOW));
                p.line_segment([s - vec2(3.0, 0.0), s + vec2(3.0, 0.0)], Stroke::new(1.0, Color32::WHITE));
                p.line_segment([s - vec2(0.0, 3.0), s + vec2(0.0, 3.0)], Stroke::new(1.0, Color32::WHITE));
                p.text(
                    s + vec2(7.0, -7.0),
                    Align2::LEFT_BOTTOM,
                    (k + 1).to_string(),
                    egui::FontId::proportional(12.0),
                    YELLOW,
                );
            }
        }
        if let Some(h) = resp.hover_pos()
            && let Some(k) = near(&d.corners, h)
        {
            p.circle_stroke(screen(d.corners[k]), PICK_PX, Stroke::new(1.0, Color32::WHITE));
        }
    }

    /// Set camera `i`'s base, or forget it, and work the camera out again with it.
    fn set_base(&mut self, core: &mut Core, i: usize, base: Option<Vec<[f64; 2]>>) {
        let Some(cam) = self.cfg.cameras.get_mut(i) else { return };
        let what = if base.is_some() { "has its base marked" } else { "has its base forgotten" };
        cam.base_thumb = if base.is_some() { self.view_thumb.clone() } else { Vec::new() };
        cam.base = base;
        self.finish_reference_change(core, i, what);
    }

    fn set_plate(&mut self, core: &mut Core, i: usize, plate: Option<[[f64; 2]; 4]>) {
        self.plate_corner_capture = None;
        let Some(cam) = self.cfg.cameras.get_mut(i) else { return };
        let what = if plate.is_some() { "has its plate marked" } else { "has its plate forgotten" };
        cam.plate_thumb = if plate.is_some() { self.view_thumb.clone() } else { Vec::new() };
        cam.plate = plate;
        self.finish_reference_change(core, i, what);
    }

    fn finish_reference_change(&mut self, core: &mut Core, i: usize, what: &str) {
        let Some((name, from_pictures, has_points)) =
            self.cfg.cameras.get(i).map(|cam| {
                (cam.name.clone(), cam.fit.as_ref().is_some_and(|f| f.arm.is_some()), !cam.points.is_empty())
            })
        else {
            return;
        };
        if from_pictures {
            self.rework(core, i, what);
        } else if has_points {
            let (base_elsewhere, plate_elsewhere) = {
                let cam = &self.cfg.cameras[i];
                (base_marked_elsewhere(cam, &self.view_thumb), plate_marked_elsewhere(cam, &self.view_thumb))
            };
            tell_marks_elsewhere(core, &name, base_elsewhere, plate_elsewhere);
            self.cfg.cameras[i].refit();
            core.log(Level::Info, format!("Camera “{name}” {what}: fitted again to its clicks."));
        } else {
            core.log(Level::Info, format!("Camera “{name}” {what}. Calibrate it, or click points, to work it out."));
        }
    }

    /// Mark the base, for the camera on the stream: the controls, and while marking, what to do.
    fn base_ui(&mut self, ui: &mut Ui, core: &mut Core, i: usize) {
        let placing = self.base_draw.as_ref().filter(|d| d.cam == i).map(|d| (d.corners.len(), d.outline, d.plate));
        let has = self.cfg.cameras.get(i).is_some_and(|c| c.base.is_some());
        let has_plate = self.cfg.cameras.get(i).is_some_and(|c| c.plate.is_some());
        let (
            mut start,
            mut start_outline,
            mut start_plate,
            mut undo,
            mut done,
            mut cancel,
            mut forget,
            mut forget_plate,
            mut start_plate_points,
            mut cancel_plate_points,
        ) = (false, false, false, false, false, false, false, false, false, false);
        ui.horizontal_wrapped(|ui| match placing {
            Some((n, outline, plate)) => {
                let label = if plate { "plate corners" } else if outline { "outline points" } else { "corners" };
                ui.colored_label(YELLOW, format!("Base: {n} {label} marked."));
                undo = ui.add_enabled(n > 0, egui::Button::new("Undo")).clicked();
                let can_done = self
                    .base_draw
                    .as_ref()
                    .is_some_and(|d| {
                        if d.plate {
                            ordered_plate(&d.corners).is_some()
                        } else if d.outline {
                            ordered_outline(&d.corners).is_some()
                        } else {
                            ordered_corners(&d.corners).is_some()
                        }
                    });
                done = ui.add_enabled(can_done, egui::Button::new("Done")).clicked();
                cancel = ui.button("Cancel").clicked();
            }
            None => {
                start = ui
                    .button(if has { "Mark base again" } else { "Mark base" })
                    .on_hover_text(
                        "Click the corners of the robot's base that show in the picture; it never moves, so it pins the \
                         camera whatever the arm does.",
                    )
                    .clicked();
                start_outline = ui
                    .button(if has { "Trace outline again" } else { "Trace outline" })
                    .on_hover_text("Trace a visible base-body edge or face boundary that appears in the 3D model.")
                    .clicked();
                start_plate = ui
                    .button(if has_plate { "Trace plate again" } else { "Trace plate" })
                    .on_hover_text("Mark the four corners of the fixed rectangular plate, in order around its edge.")
                    .clicked();
                if has {
                    ui.label(RichText::new("base marked").color(MUTED).size(12.0));
                    forget = icon_button(ui, "×", "Forget the base").clicked();
                }
                if has_plate {
                    ui.label(RichText::new("plate marked").color(MUTED).size(12.0));
                    forget_plate = icon_button(ui, "×", "Forget the plate").clicked();
                    if let Some(capture) = self.plate_corner_capture.filter(|c| c.cam == i) {
                        let next = if capture.first.is_some() { "second" } else { "first" };
                        ui.colored_label(
                            YELLOW,
                            format!(
                                "Move the tip to the {next} front corner; zoom in if needed and click the corner itself."
                            ),
                        );
                        cancel_plate_points = ui.button("Cancel").clicked();
                    } else {
                        let ready = core.obs.fresh(clock())
                            && !core.guide.active()
                            && self.auto_cal.is_none()
                            && self.arm_job.is_none();
                        start_plate_points = ui
                            .add_enabled(ready, egui::Button::new("Capture plate corner points"))
                            .on_hover_text(
                                "A separate two-point capture. Put the spike tip on each of the plate's front corners, \
                                 zoom in if needed, then click the physical corner itself in the camera picture.",
                            )
                            .clicked();
                    }
                }
            }
        });
        if let Some((_, outline, plate)) = placing {
            let hint = if plate {
                "Click the four visible plate corners in order around its perimeter. The plate's straight edges should \
                 be parallel to the robot's base axes; its dimensions are not needed."
            } else if outline {
                "Drag around a visible edge or face boundary on the base itself, following a sharp seam in its body \
                 (not a shadow). You can also click points in order. Zoom in or right-drag to move the picture."
            } else {
                "Click any two or more corners of the base that you can see, where it meets the plate. Leave out \
                 hidden corners rather than guess. In any order; drag a corner to move it. Scroll to zoom, right-drag \
                 to move the picture."
            };
            ui.label(RichText::new(hint).color(MUTED).size(12.0));
        }
        if start {
            self.plate_corner_capture = None;
            self.base_draw =
                Some(BaseDraw { cam: i, corners: vec![], held: None, outline: false, plate: false, tracing: false });
            self.cam_clicking = false;
        }
        if start_outline {
            self.plate_corner_capture = None;
            self.base_draw =
                Some(BaseDraw { cam: i, corners: vec![], held: None, outline: true, plate: false, tracing: false });
            self.cam_clicking = false;
        }
        if start_plate {
            self.plate_corner_capture = None;
            self.base_draw =
                Some(BaseDraw { cam: i, corners: vec![], held: None, outline: false, plate: true, tracing: false });
            self.cam_clicking = false;
        }
        if start_plate_points {
            self.cam_sel = Some(i);
            self.cam_clicking = false;
            self.tip_check_click = false;
            self.plate_corner_capture = Some(PlateCornerCapture { cam: i, first: None });
            core.log(
                Level::Info,
                "Plate corner capture: move the spike tip to the first front corner; zoom in if needed and click the corner itself.",
            );
        }
        if cancel_plate_points {
            self.plate_corner_capture = None;
            core.log(Level::Info, "Plate corner point capture cancelled.");
        }
        if let Some(d) = self.base_draw.as_mut().filter(|_| undo) {
            d.corners.pop();
        }
        if done && let Some(d) = self.base_draw.take() {
            if d.plate {
                if let Some(plate) = ordered_plate(&d.corners) {
                    self.set_plate(core, i, Some(plate));
                } else {
                    self.base_draw = Some(d);
                }
            } else {
                let marks = if d.outline { ordered_outline(&d.corners) } else { ordered_corners(&d.corners) };
                if let Some(marks) = marks {
                    self.set_base(core, i, Some(marks));
                } else {
                    self.base_draw = Some(d);
                }
            }
        }
        if cancel {
            self.base_draw = None;
        }
        if forget {
            self.set_base(core, i, None);
        }
        if forget_plate {
            self.set_plate(core, i, None);
        }
    }

    /// While the arm stands still in a camera's view, keep its picture; every few, make the camera better by where the
    /// yellow arm is in them, away from the window.
    fn collect_arm(&mut self, core: &mut Core) {
        self.collect_survey(core);
        self.collect_earlier(core);
        if let Some((name, points, used, rx)) = &self.arm_job
            && let Ok(result) = rx.try_recv()
        {
            let CameraJobResult { tried, detail, points: fitted_points } = result;
            let pct = |v: (f64, f64)| format!("{:.0}% on yellow, {:.1} cells off", v.0 * 100.0, v.1);
            let (was, now) = (pct(tried.before), pct(tried.after));
            let cam = self.cfg.cameras.iter_mut().find(|c| &c.name == name);
            let auto = std::mem::take(&mut self.auto_job);
            // Calibrating: how much of the arm lands near yellow, the same way whichever camera came out best.
            let pics = self.arm_pics.get(name).map(|p| p.0.as_slice()).unwrap_or_default();
            let near = |fit: &camera::Fit, aspect: f64| {
                format!("{:.0}% of the arm near yellow", camera::near_yellow_share(fit, pics, aspect) * 100.0)
            };
            let text = match (cam, tried.fit) {
                (Some(cam), Some(fit)) if auto && &cam.points == points => {
                    if let Some(points) = fitted_points {
                        cam.points = points;
                    }
                    let near = near(&fit, cam.aspect);
                    let text = format!(
                        "Worked out from {used} pictures of the arm: {near}. {} It is {}.",
                        detail,
                        fit.describe()
                    );
                    cam.fit = Some(camera::Fit { arm: Some(camera::near_yellow_share(&fit, pics, cam.aspect)), ..fit });
                    // Where the plate should have done it and did not, the answer is only a rough one.
                    let rough = cam.surveyed().is_some() && !cam.by_plate();
                    core.log(if rough { Level::Warn } else { Level::Good }, format!("Camera “{name}”: {text}"));
                    crate::notify::send(
                        if rough { "Camera calibrated roughly" } else { "Camera calibrated" },
                        &format!("Camera “{name}”: {near}."),
                        false,
                    );
                    text
                }
                (Some(_), Some(_)) if auto => {
                    "Its clicks changed meanwhile, so the answer was left; the next pictures try again.".to_owned()
                }
                (Some(_), None) if auto => {
                    let text = format!(
                        "Not worked out: with {used} pictures, the best camera put only {:.0}% of the arm near \
                         yellow, and 50% is needed. {} Make sure the arm is in view and well lit, or try from another \
                         place; clicking points by hand works too.",
                        tried.after.0 * 100.0,
                        detail
                    );
                    core.log(Level::Warn, format!("Camera “{name}”: {text}"));
                    text
                }
                (Some(cam), _) if &cam.points != points => {
                    "Its clicks changed meanwhile, so the answer was left; the next pictures try again.".to_owned()
                }
                (Some(cam), Some(fit)) => {
                    cam.fit = Some(fit);
                    format!("Made better by {used} pictures: {was} → {now}.")
                }
                (Some(_), None) if tried.after.1 < tried.before.1 => format!(
                    "Not changed: with {used} pictures the arm came nearer ({was} → {now}), but the candidate did \
                     not pass the camera plausibility checks or improve the combined fit enough. The current camera \
                     was kept."
                ),
                (Some(_), None) => format!("Not changed: {used} pictures made it no better ({was} → {now})."),
                (None, _) => String::new(),
            };
            if !text.is_empty() {
                if !auto {
                    core.log(Level::Info, format!("Camera “{name}”: {text}"));
                }
                self.arm_tried.insert(name.clone(), text);
            }
            if auto {
                self.auto_cal = None;
                // After a calibration that saved its pictures, survey the plate automatically if enough sets exist.
                let ci = self.cfg.cameras.iter().position(|c| &c.name == name);
                if let Some(ci) = ci
                    && self.survey_job.is_none()
                    && self.arm_job.is_none()
                {
                    let cam = &self.cfg.cameras[ci];
                    let sets = saved_pictures_of(&cam.name)
                        .into_iter()
                        .filter(|dir| dir.join("pictures.json").is_file())
                        .count();
                    // From as far away as camera 2, pictures alone can put it a metre off with nothing showing it.
                    let near = cam.surveyed().is_some_and(|s| s.side == camera::plate::Side::Front);
                    if near && sets >= camera::plate::LEAST_VIEWS {
                        self.start_survey(core, ci);
                    }
                }
            }
            self.arm_job = None;
        }
        const STILL: Duration = Duration::from_secs(2);
        const APART_RAD: f64 = 0.14;
        const MOST: usize = 40;
        let take = std::mem::take(&mut self.arm_take);
        let touring = self.tour_wait.is_some() && !self.tour_click;
        let warn = |core: &mut Core, why: &str| {
            if take {
                core.log(Level::Warn, format!("No arm picture taken: {why}"));
            }
        };
        let q = core.live.as_ref().map(|l| l.q);
        let pose = core.obs.pose;
        let Some((q, pose)) = q.zip(pose).filter(|_| core.obs.fresh(clock()) && !core.guide.active()) else {
            self.still = None;
            warn(core, "wait until the robot stands still and its numbers are read.");
            return;
        };
        let same = |a: &Joints, b: &Joints, d: f64| a.iter().zip(b).all(|(x, y)| (x - y).abs() < d);
        let (since, looked) = match self.still {
            Some((s, t, looked)) if same(&s, &q, 0.002) => (t, looked),
            _ => {
                self.still = Some((q, Instant::now(), false));
                warn(core, "the arm has only just stopped; try again in a moment.");
                return;
            }
        };
        if !take && (looked || since.elapsed() < STILL) {
            return;
        }
        // The picture must be from after the arm stopped.
        let Some(frame) = core.capture.as_ref().and_then(|c| c.whole_frame(since + Duration::from_millis(500))) else {
            // Asked for, to see how well the camera lines up while the arm stands still.
            self.want_look = core.capture.is_some();
            warn(core, "no whole picture since the arm stopped yet; try again in a moment.");
            return;
        };
        self.want_look = false;
        // Calibrating automatically, the tour's pictures are that camera's, which is worked out from them: its view is
        // the one they show.
        let auto =
            self.auto_cal.as_ref().filter(|_| touring).and_then(|n| self.cfg.cameras.iter().position(|c| &c.name == n));
        let Some(ci) = auto.or_else(|| self.shown_camera(&camera::thumb(&frame))) else {
            warn(core, "the camera on the stream is not one that is set up.");
            return;
        };
        if let Some(i) = auto {
            let cam = &mut self.cfg.cameras[i];
            (cam.thumb, cam.aspect) = (camera::thumb(&frame), camera::scene_aspect(frame.w, frame.h));
        } else if self.cfg.cameras[ci].fit.as_ref().is_none_or(|f| !camera::believable(f)) {
            let name = self.cfg.cameras[ci].name.clone();
            warn(core, &format!("work out camera “{name}” from clicks first."));
            return;
        }
        // Once per pose: until the arm moves, it is not looked at again by itself.
        self.still = Some((q, since, true));
        let excluded = [core.table, core.banner].into_iter().flatten().collect::<Vec<_>>();
        let pic = camera::ArmPicture::new_with_tip_excluding(&frame, q, [pose[0], pose[1], pose[2]], &excluded);
        if auto.is_none()
            && let Some(pic) = &pic
        {
            self.check_alignment(core, ci, pic);
        }
        let name = self.cfg.cameras[ci].name.clone();
        let (pics, new) = self.arm_pics.entry(name.clone()).or_default();
        if !take && !touring && (pics.len() >= MOST || pics.iter().any(|p| same(&p.q, &q, APART_RAD))) {
            return;
        }
        let Some(pic) = pic else {
            warn(core, "too little of the robot's yellow is seen in the picture.");
            return;
        };
        // Pressed again at the same pose, the newer picture takes the older one's place; the oldest goes when full.
        pics.retain(|p| !same(&p.q, &q, 0.002));
        if pics.len() >= MOST {
            pics.remove(0);
        }
        pics.push(pic);
        while pics.iter().filter(|p| p.source_frame().is_some()).count() > camera::BOLT_PICTURE_LIMIT {
            let Some(oldest) = pics.iter_mut().find(|p| p.source_frame().is_some()) else { break };
            oldest.forget_source();
        }
        *new += 1;
        let count = pics.len();
        self.tour_kept |= touring;
        if touring {
            // The camera the tour's pictures are of, made better at its end: not whichever is picked.
            self.tour_cam = name.clone();
        }
        if touring && let Some(run) = &self.run {
            // The run has moved on to the next step already, so the stop just reached is its number.
            let (at, n) = (run.at, run.steps.len());
            let then = if at >= n { "That was the last stop." } else { "Going on to the next stop." };
            let detail = format!("Picture {count} for camera “{name}”, at stop {at} of {n}. {then}");
            core.guide.banner = ("Picture taken".into(), detail.clone());
            core.log(Level::Good, format!("Picture tour: picture taken. {detail}"));
        } else if take {
            let more = 3usize.saturating_sub(count);
            let text = if more > 0 {
                format!("Arm picture {count} kept for camera “{name}”: {more} more, at other poses, before it is used.")
            } else {
                format!("Arm picture {count} kept for camera “{name}”: making the camera better by the arm.")
            };
            core.log(Level::Info, text);
        }
        if (*new >= 3 || take && count >= 3) && self.arm_job.is_none() && auto.is_none() {
            *new = 0;
            self.start_arm_job(core, ci);
        }
    }

    /// How well camera `ci` lines up the twin with the arm in this picture of it standing still. Low at three poses in
    /// a row, it has likely moved or zoomed: that is said, once until it lines up again.
    fn check_alignment(&mut self, core: &mut Core, ci: usize, pic: &camera::ArmPicture) {
        const IN_A_ROW: u32 = 3;
        let cam = &self.cfg.cameras[ci];
        let Some(fit) = cam.fit.as_ref().filter(|f| camera::believable(f)) else { return };
        let share = camera::near_yellow_share(fit, std::slice::from_ref(pic), cam.aspect);
        let low = share < 0.45 || fit.arm.is_some_and(|then| share < then * 0.7);
        let streak = self.alignment.get(&cam.name).map_or(0, |a| a.2);
        let streak = if low { streak + 1 } else { 0 };
        if streak == IN_A_ROW {
            let then = fit.arm.map_or(String::new(), |t| format!(", against {:.0}% when it was calibrated", t * 100.0));
            let text = format!(
                "Camera “{}” lines up badly: {:.0}% of the arm near yellow at the last {IN_A_ROW} poses{then}. Has it \
                 moved or zoomed? Calibrate it again.",
                cam.name,
                share * 100.0
            );
            core.log(Level::Warn, text.clone());
            crate::notify::send("A camera may have moved", &text, false);
        }
        self.alignment.insert(cam.name.clone(), (share, Instant::now(), streak));
    }

    /// How well the cameras line up now, each by itself and the two together, with the spike's tip.
    fn camera_checks(&mut self, ui: &mut Ui, core: &mut Core) {
        ui.label(RichText::new("How well they line up").strong());
        let mut any = false;
        for i in 0..self.cfg.cameras.len() {
            if let Some((text, low)) = self.alignment_text(i) {
                any = true;
                let color = if low { AMBER } else { TEXT };
                ui.label(RichText::new(format!("{}: {text}", self.cfg.cameras[i].name)).color(color));
            }
        }
        if !any {
            ui.label(
                RichText::new(
                    "Each time the arm stands still in view of a camera that is worked out, how much of it the twin \
                     covers is looked at here. A camera that lines up badly at three poses in a row is said in the log.",
                )
                .color(MUTED)
                .size(12.0),
            );
        }
        ui.add_space(4.0);
        ui.label(RichText::new("Check with two cameras").strong());
        match camera::tip_check(&self.cfg.cameras, &self.tip_checks) {
            Some(c) => {
                let [x, y, z] = c.bias_mm;
                ui.label(format!(
                    "At {} places seen by two cameras, they put the spike's tip {:.0} mm from where the panel says \
                     (most {:.0} mm). On average {x:+.0} mm in X, {y:+.0} in Y, {z:+.0} in Z. Their lines of sight pass \
                     {:.0} mm apart.",
                    c.places, c.off_mm, c.worst_mm, c.gap_mm
                ));
                ui.label(
                    RichText::new(
                        "Much the same offset everywhere points at the model or the panel's numbers; offsets that vary, \
                         or lines of sight far apart, at a camera that is off.",
                    )
                    .color(MUTED)
                    .size(12.0),
                );
            }
            None => {
                ui.label(
                    RichText::new(
                        "Click the spike's tip in two cameras' pictures with the arm at the same place: the two lines \
                         of sight cross where the cameras put it, which is checked against the panel's numbers. The \
                         tip clicks the cameras were worked out from count too.",
                    )
                    .color(MUTED)
                    .size(12.0),
                );
            }
        }
        ui.horizontal_wrapped(|ui| {
            let still = core.obs.fresh(clock()) && !core.guide.active() && self.run.is_none();
            let text = if self.tip_check_click { "Click the tip in the picture…" } else { "Click the tip to check" };
            if ui
                .add_enabled(still || self.tip_check_click, egui::Button::selectable(self.tip_check_click, text))
                .on_hover_text(
                    "The next click on the picture above is where the spike's tip is, for this check only: the \
                     cameras stay as they are. Then show the other camera on the stream and click it there too.",
                )
                .clicked()
            {
                self.tip_check_click = !self.tip_check_click;
            }
            if !self.tip_checks.is_empty()
                && ui.button(format!("Forget {} check clicks", self.tip_checks.len())).clicked()
            {
                self.tip_checks.clear();
            }
        });
    }

    /// Look for the tool plate's bolts in the picture, and keep them as points of the camera.
    fn bolts_ui(&mut self, ui: &mut Ui, core: &mut Core, frame: &Frame) {
        ui.label(
            RichText::new(
                "The plate's bolts sit in the flange's holes, 30° apart on a 125 mm circle as FANUC draws it, and its \
                 rim is round about the middle. Found in the picture, each bolt, and the middle, is a point of the arm \
                 like a click at the tip. Face the plate to the camera, close enough that the bolts show, and look at \
                 a few poses.",
            )
            .color(MUTED)
            .size(12.0),
        );
        let shown = self.shown_camera(&camera::thumb(frame));
        let still = core.obs.fresh(clock()) && !core.guide.active() && self.run.is_none();
        let q = core.live.as_ref().map(|l| l.q);
        let why_not = match (shown, q) {
            (None, _) => Some("the camera on the stream is not one that is set up"),
            (Some(ci), _) if !self.cfg.cameras[ci].fit.as_ref().is_some_and(camera::believable) => {
                Some("that camera is not worked out yet")
            }
            _ if !still => Some("wait until the robot stands still and its numbers are read"),
            (_, None) => Some("the arm's joints are not worked out from the numbers yet"),
            _ if self.arm_job.is_some() => Some("a camera is being worked out"),
            _ => None,
        };
        ui.horizontal_wrapped(|ui| {
            let find = ui
                .add_enabled(why_not.is_none(), egui::Button::new("Find the plate"))
                .on_hover_text("Its bolts and rim, in the picture now, round where the camera puts them")
                .on_disabled_hover_text(why_not.unwrap_or_default());
            if find.clicked()
                && let (Some(ci), Some(q)) = (shown, q)
            {
                self.find_bolts(core, frame, ci, q);
            }
            if let Some(ci) = shown {
                let cam = &mut self.cfg.cameras[ci];
                let plate = |p: &camera::Point| matches!(p.mark, camera::Mark::Bolt | camera::Mark::Plate);
                let n = cam.points.iter().filter(|p| plate(p)).count();
                if n > 0 && ui.button(format!("Forget {n} plate points")).clicked() {
                    cam.points.retain(|p| !plate(p));
                    if camera::missing(&cam.points).is_none() && cam.fit.as_ref().is_none_or(|f| f.arm.is_none()) {
                        cam.refit();
                    }
                    self.bolts = None;
                }
            }
        });
        if let Some((name, _, f, rim)) = &self.bolts {
            let color = if f.believable() || rim.found.is_some() { TEXT } else { AMBER };
            ui.label(RichText::new(format!("{name}: {} {}", f.describe(), rim.describe())).color(color));
        }
    }

    /// Look for the plate's bolts and rim in `frame`, which camera `ci` shows with the arm at `q`.
    fn find_bolts(&mut self, core: &mut Core, frame: &Frame, ci: usize, q: Joints) {
        let cam = &self.cfg.cameras[ci];
        let Some(fit) = cam.fit.clone() else { return };
        let found = crate::flange::find(frame, &fit, &q);
        let rim = crate::flange::find_rim(frame, &fit, &q);
        let name = cam.name.clone();
        let mut new: Vec<camera::Point> = if found.believable() { found.points(frame.w, frame.h) } else { vec![] };
        new.extend(rim.point(frame.w, frame.h));
        let said = format!("{} {}", found.describe(), rim.describe());
        if new.is_empty() {
            let more = if found.bolts.len() < crate::flange::LEAST_BOLTS {
                " Turn the plate to face the camera, or bring it nearer."
            } else {
                ""
            };
            core.log(Level::Warn, format!("Camera “{name}”: {said}{more}"));
            self.bolts = Some((name, [frame.w, frame.h], found, rim));
            return;
        }
        let cam = &mut self.cfg.cameras[ci];
        // Found again at the same pose, the newer points count.
        cam.points.retain(|p| !(matches!(p.mark, camera::Mark::Bolt | camera::Mark::Plate) && p.q == Some(q)));
        cam.points.extend(new);
        let n = cam.points.iter().filter(|p| matches!(p.mark, camera::Mark::Bolt | camera::Mark::Plate)).count();
        let then = if cam.fit.as_ref().is_some_and(|f| f.arm.is_some()) && self.arm_pics.contains_key(&cam.name) {
            self.start_arm_job(core, ci);
            "Working the camera out again with them and its pictures of the arm."
        } else if camera::missing(&cam.points).is_none() && cam.fit.as_ref().is_none_or(|f| f.arm.is_none()) {
            cam.refit();
            "The camera is worked out again with them."
        } else {
            "They are used the next time the camera is worked out."
        };
        core.log(Level::Good, format!("Camera “{name}”: {said} {n} plate points in all. {then}"));
        self.bolts = Some((name, [frame.w, frame.h], found, rim));
    }

    /// A click on the spike's tip to check the cameras with, at the panel's numbers now.
    fn add_tip_check(&mut self, core: &mut Core, frame: &Frame, at: [f64; 2]) {
        self.tip_check_click = false;
        let Some(ci) = self.shown_camera(&camera::thumb(frame)) else {
            core.log(Level::Warn, "No check click: the camera on the stream is not one that is set up.");
            return;
        };
        let Some(p) = core.obs.pose.filter(|_| core.obs.fresh(clock()) && !core.guide.active()) else {
            core.log(Level::Warn, "No check click: wait until the robot stands still and its numbers are read.");
            return;
        };
        let tip = [p[0], p[1], p[2]];
        // Clicked again in the same camera at the same place, the newer click counts.
        self.tip_checks.retain(|s| !(s.0 == ci && s.2 == tip));
        self.tip_checks.push((ci, at, tip));
        let others =
            self.tip_checks.iter().filter(|s| s.0 != ci && (0..3).all(|k| (s.2[k] - tip[k]).abs() < 0.05)).count();
        let name = &self.cfg.cameras[ci].name;
        let then = if others > 0 {
            "Seen by another camera there too: the check is above.".to_owned()
        } else {
            "Now show another camera on the stream, with the arm still here, and click the tip there.".to_owned()
        };
        core.log(Level::Info, format!("Check click on camera “{name}”. {then}"));
    }

    /// How camera `i` lines up now, in words, if it has been looked at.
    fn alignment_text(&self, i: usize) -> Option<(String, bool)> {
        let cam = self.cfg.cameras.get(i)?;
        let (share, at, streak) = self.alignment.get(&cam.name)?;
        let ago = at.elapsed().as_secs();
        let when = if ago < 60 { "just now".to_owned() } else { format!("{} min ago", ago / 60) };
        let then = cam
            .fit
            .as_ref()
            .and_then(|f| f.arm)
            .map_or(String::new(), |t| format!(" ({:.0}% when calibrated)", t * 100.0));
        Some((format!("Lines up: {:.0}% of the arm near yellow{then}, {when}", share * 100.0), *streak > 0))
    }

    fn tour_name(&self) -> &'static str {
        if self.tour_click { "Click tour" } else { "Picture tour" }
    }

    /// The camera on the stream: by the panel's camera number, or by `view` while that cannot tell.
    fn shown_camera(&self, view: &[u8]) -> Option<usize> {
        camera::shown(&self.cfg.cameras, self.panel_cam, view)
    }

    /// The picture tour is the run going on.
    fn touring(&self) -> bool {
        self.run.as_ref().is_some_and(|r| r.name == TOUR)
    }

    /// The picture tour's stops: a route's waypoints, or poses swung to 42° each side of the base, in and out and
    /// never lower than the arm now, each reached from the one before clear of the joint limits.
    fn tour_steps(&self, core: &Core) -> Result<Vec<Step>, String> {
        if self.tour_click && self.tour_from.is_none() {
            return self.click_steps(core);
        }
        if let Some(name) = &self.tour_from {
            let route = self.cfg.routes.iter().find(|r| &r.name == name).ok_or("that route is gone")?;
            let ws = route.resolve(&self.cfg.waypoints).map_err(|w| format!("its waypoint “{w}” is gone"))?;
            return Ok(ws
                .iter()
                .enumerate()
                .map(|(i, w)| Step { label: format!("“{}”", w.name), pose: w.pose, follows: i > 0 })
                .collect());
        }
        let p = core.obs.pose.filter(|_| core.obs.fresh(clock())).ok_or("the arm's numbers are not read")?;
        let steps: Vec<Step> = routes::sweep_stops(p, core.guide.panel.level, &core.settings)
            .into_iter()
            .enumerate()
            .map(|(i, pose)| Step { label: format!("pose {}", i + 1), pose, follows: i > 0 })
            .collect();
        if steps.len() < 3 {
            Err("too few poses around the arm can be reached; move it somewhere roomier".into())
        } else {
            Ok(steps)
        }
    }

    /// The click tour's stops around the arm now: up to 18 in apart, never lower, so that the
    /// clicks are spread near and far from the camera, which is what tells its distance from its zoom. Each is
    /// reached from the one before, nearest first, and the joint limits are checked on every leg. Once the camera is
    /// worked out, only stops where it sees the tip are kept.
    fn click_steps(&self, core: &Core) -> Result<Vec<Step>, String> {
        let p = core.obs.pose.filter(|_| core.obs.fresh(clock())).ok_or("the arm's numbers are not read")?;
        let cam = self.cam_sel.and_then(|i| self.cfg.cameras.get(i));
        let seen = |to: &Pose| match cam.and_then(|c| c.fit.as_ref().filter(|f| camera::believable(f)).map(|f| (c, f)))
        {
            Some((c, f)) => f
                .project(k::world_to_base([to[0], to[1], to[2]]), c.aspect)
                .is_some_and(|[u, v]| (0.05..=0.95).contains(&u) && (0.05..=0.95).contains(&v)),
            None => true,
        };
        let stops = routes::spread_stops(p, seen, core.guide.panel.level, &core.settings);
        if stops.len() < 4 {
            return Err("too few spread-out poses can be reached from here; move the arm somewhere roomier".into());
        }
        Ok(stops
            .into_iter()
            .enumerate()
            .map(|(i, pose)| Step { label: format!("pose {}", i + 1), pose, follows: i > 0 })
            .collect())
    }

    /// Start or stop the picture tour as pressed, and go on from a stop once its picture is taken.
    fn tour_tick(&mut self, core: &mut Core) {
        if self.camera_reset_wait {
            if self.tour_press.take() == Some(false) {
                core.cancel_camera_reset_sequence();
                self.camera_reset_wait = false;
                self.auto_cal = None;
                core.log(Level::Info, "Camera reset for calibration stopped.");
                return;
            }
            match core.take_camera_reset_result() {
                None => return,
                Some(Err(why)) => {
                    self.camera_reset_wait = false;
                    self.auto_cal = None;
                    self.tour_press = None;
                    let message = format!("Camera calibration stopped: the reset sequence failed: {why}.");
                    core.log(Level::Bad, message.clone());
                    crate::notify::send("Camera reset failed", &message, false);
                    return;
                }
                Some(Ok(())) => {
                    self.camera_reset_wait = false;
                    self.prepare_auto_cal(core);
                }
            }
        }
        match self.tour_press.take() {
            Some(true) if self.tour_click && self.cam_sel.is_none_or(|i| i >= self.cfg.cameras.len()) => {
                core.log(Level::Warn, "Click tour not started: pick the camera to click for first.");
            }
            Some(true) if self.run.is_none() => match self.tour_steps(core) {
                Ok(steps) => {
                    let n = steps.len();
                    let first = steps[0].pose;
                    self.tour_cam =
                        self.cam_sel.and_then(|i| self.cfg.cameras.get(i)).map_or(String::new(), |c| c.name.clone());
                    self.tour_wait = None;
                    self.cam_clicking |= self.tour_click;
                    // The swept stops' heights are counted from the arm's Z now; a route's are its own.
                    let own = self.tour_from.is_none() && !self.tour_click;
                    self.tour_base_z = core.obs.pose.map(|p| p[2]).filter(|_| own);
                    self.tour_rebase = false;
                    self.start_run(core, TOUR.into(), false, steps);
                    if let Some(name) = self.auto_cal.clone() {
                        core.log(
                            Level::Info,
                            format!(
                                "Calibrating camera “{name}”: swinging the arm to {n} poses round the base, with a \
                                 picture at each."
                            ),
                        );
                        self.tour_cam = name;
                        core.go(first.map(Some), clock());
                        return;
                    }
                    // Where its first move is started.
                    self.tab = Tab::Move;
                    let each = if self.tour_click { "a click on the spike's tip" } else { "a picture" };
                    core.log(
                        Level::Info,
                        format!(
                            "{}: {n} stops. Start the first move; the rest follow, with {each} at each.",
                            self.tour_name()
                        ),
                    );
                }
                Err(why) => {
                    core.log(Level::Warn, format!("{} not started: {why}.", self.tour_name()));
                    self.auto_cal = None;
                }
            },
            Some(false) if self.touring() => {
                self.run = None;
                self.tour_wait = None;
                if core.guide.active() {
                    core.stop_job();
                }
                core.log(Level::Info, format!("{} stopped.", self.tour_name()));
            }
            _ => {}
        }
        if !self.touring() {
            self.tour_wait = None;
            // The tour ended without its pictures being used: stopped, or not started.
            if self.auto_cal.is_some() && !self.auto_job {
                core.log(Level::Warn, "Calibrating the camera stopped.");
                self.auto_cal = None;
            }
            return;
        }
        const GIVE_UP: Duration = Duration::from_secs(12);
        let Some((_, since)) = &self.tour_wait else { return };
        if self.tour_click {
            // No giving up: the click waits for the user, who may skip the stop.
            if !self.tour_clicked && !self.tour_skip {
                return;
            }
            if self.tour_skip {
                core.log(Level::Info, "Click tour: stop skipped.");
            }
            self.tour_skip = false;
        } else if !self.tour_kept && since.elapsed() < GIVE_UP {
            return;
        } else if !self.tour_kept {
            core.log(Level::Warn, "Picture tour: no picture at this stop; going on.");
        }
        let (next, _) = self.tour_wait.take().expect("checked above");
        let done = matches!(next, Next::Done(_));
        self.follow_run(core, next);
        if done && let Some(name) = self.auto_cal.clone() {
            return self.start_auto_job(core, &name, true);
        }
        if done
            && self.arm_job.is_none()
            && let Some(ci) = self.cfg.cameras.iter().position(|c| c.name == self.tour_cam).or_else(|| {
                self.arm_pics.keys().next().and_then(|n| self.cfg.cameras.iter().position(|c| &c.name == n))
            })
            && self.arm_pics.get(&self.cfg.cameras[ci].name).is_some_and(|p| p.0.len() >= 3 && p.1 > 0)
        {
            self.arm_pics.get_mut(&self.cfg.cameras[ci].name).expect("checked").1 = 0;
            self.start_arm_job(core, ci);
        }
    }

    /// After a camera's lens was set or forgotten: work it out again from its pictures of the arm, those of this run of
    /// the app or the newest saved ones of its view, or, with none, ask for it to be calibrated again.
    fn relens(&mut self, core: &mut Core) {
        let Some(i) = self.lens_set.take().filter(|&i| i < self.cfg.cameras.len()) else { return };
        let cam = &self.cfg.cameras[i];
        let name = cam.name.clone();
        let lens = cam.fov.map_or("its lens worked out".to_owned(), |f| format!("{:.2}× zoom", camera::zoom_of_fov(f)));
        // Only a camera worked out from pictures needs them; clicks are fitted again as they are.
        let from_pictures = cam.points.is_empty() || cam.fit.as_ref().is_some_and(|f| f.arm.is_some());
        if !from_pictures {
            core.log(Level::Info, format!("Camera “{name}”: fitted again to its clicks at {lens}."));
            return;
        }
        self.rework(core, i, &format!("is now at {lens}"));
    }

    /// Work camera `i` out again from pictures of the arm taken before, without moving it: those of this run of the
    /// app, or else the newest saved ones of its view; with none, ask for it to be calibrated again. `what` says why,
    /// after the camera's name.
    fn rework(&mut self, core: &mut Core, i: usize, what: &str) {
        let name = self.cfg.cameras[i].name.clone();
        let again = "press Calibrate camera with it on the stream to take new ones";
        if self.auto_cal.is_some() || self.arm_job.is_some() || self.earlier_job.is_some() {
            core.log(
                Level::Warn,
                format!("Camera “{name}” {what}. Something is being worked out already: once it is done, {again}."),
            );
            return;
        }
        let cam = &self.cfg.cameras[i];
        let view = if self.view_thumb.is_empty() { cam.thumb.clone() } else { self.view_thumb.clone() };
        let others: Vec<Vec<u8>> =
            self.cfg.cameras.iter().enumerate().filter(|&(j, _)| j != i).map(|(_, c)| c.thumb.clone()).collect();
        let here = self.arm_pics.get(&name).map(|p| p.0.clone()).unwrap_or_default();
        let (tx, found) = channel();
        let (of, seen, aspect) = (name.clone(), view.clone(), cam.aspect);
        // Opening the saved pictures takes a while: away from the window.
        std::thread::spawn(move || {
            let _ = tx.send(earlier_pictures(here, &saved_pictures_of(&of), aspect, &seen, &others));
        });
        self.arm_tried.remove(&name);
        self.earlier_job = Some(EarlierJob { name, what: what.to_owned(), view, found });
    }

    /// Once the earlier pictures were looked for: work the camera out from them, or say that there are none.
    fn collect_earlier(&mut self, core: &mut Core) {
        use std::sync::mpsc::TryRecvError;
        if self.auto_cal.is_some() || self.arm_job.is_some() {
            return;
        }
        let Some(job) = &self.earlier_job else { return };
        let found = match job.found.try_recv() {
            Ok(found) => found,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => None,
        };
        let Some(EarlierJob { name, what, view, .. }) = self.earlier_job.take() else { return };
        let Some(cam) = self.cfg.cameras.iter_mut().find(|c| c.name == name) else { return };
        let Some((pics, from)) = found else {
            // Pictures of this view would show that it is still the same, wherever the arm is now; without them only
            // the camera's own small picture tells.
            check_view(core, cam, &view);
            let text = "It has no earlier pictures of this view, so press Calibrate camera with it on the stream to \
                        take new ones.";
            core.log(Level::Warn, format!("Camera “{name}” {what}. {text}"));
            crate::notify::send("Calibrate the camera again", &format!("Camera “{name}”: {text}"), false);
            self.arm_tried.insert(name, text.to_owned());
            return;
        };
        let from = from.map_or("this time's pictures".to_owned(), |d| format!("the pictures saved in {}", d.display()));
        core.log(Level::Info, format!("Camera “{name}” {what}: working it out again from {from}."));
        self.arm_pics.insert(name.clone(), (pics, 0));
        self.auto_cal = Some(name.clone());
        self.start_auto_job(core, &name, false);
    }

    /// Start calibrating the camera automatically after resetting its view, making it if it is not set up yet. `frame`
    /// is the picture now.
    fn start_auto_cal(&mut self, core: &mut Core, frame: &Frame) {
        self.plate_corner_capture = None;
        let ci = match self.shown_camera(&camera::thumb(frame)) {
            Some(i) => i,
            None => {
                let n = self.panel_cam.unwrap_or(self.cfg.cameras.len() as u32 + 1);
                let mut name = format!("Camera {n}");
                while self.cfg.cameras.iter().any(|c| c.name == name) {
                    name.push('\'');
                }
                let mut cam = camera::Camera::new(name, frame);
                cam.fov = self.new_cam_zoom.map(camera::fov_of_zoom);
                self.cfg.cameras.push(cam);
                let i = self.cfg.cameras.len() - 1;
                link_number(&mut self.cfg.cameras, i, self.panel_cam);
                i
            }
        };
        let name = self.cfg.cameras[ci].name.clone();
        if let Err(why) = core.start_camera_reset_sequence(clock()) {
            let message = format!("Camera “{name}” not calibrated: {why}.");
            core.log(Level::Warn, message.clone());
            crate::notify::send("Camera calibration not started", &message, false);
            return;
        }
        self.cam_sel = Some(ci);
        self.auto_cal = Some(name.clone());
        self.camera_reset_wait = true;
        (self.tour_from, self.tour_click, self.tour_press) = (None, false, None);
        core.log(Level::Info, format!("Calibrating camera “{name}”: resetting its view before moving the arm."));
    }

    fn prepare_auto_cal(&mut self, core: &mut Core) {
        let Some(name) = self.auto_cal.clone() else { return };
        let Some(ci) = self.cfg.cameras.iter().position(|cam| cam.name == name) else {
            self.auto_cal = None;
            return;
        };
        let current_view = core
            .capture
            .as_ref()
            .and_then(Capture::frame)
            .map(|frame| camera::thumb(&frame))
            .filter(|thumb| !thumb.is_empty())
            .unwrap_or_else(|| self.view_thumb.clone());
        let cam = &mut self.cfg.cameras[ci];
        check_view(core, cam, &current_view);
        if let Some(fov) = self.panel_cam.and_then(camera::reset_zoom_for_camera).map(camera::fov_of_zoom) {
            cam.fov = Some(fov);
        }
        self.arm_pics.remove(&name);
        self.tour_press = Some(true);
        let lens = match cam.fov {
            Some(fov) => format!("at {:.2}× zoom", camera::zoom_of_fov(fov)),
            None => "with its zoom worked out too (set it next to Calibrate camera, if you know it, for a surer \
                     distance)"
                .to_owned(),
        };
        core.log(
            Level::Info,
            format!("Calibrating camera “{name}” {lens} in the reset view: the arm moves in a moment."),
        );
    }

    /// Work camera `name` out from the tour's pictures, away from the window; and, if it was worked out before, make
    /// that better by them too: the one that puts the arm nearer the yellow is kept.
    fn start_auto_job(&mut self, core: &mut Core, name: &str, save: bool) {
        let Some(ci) = self.cfg.cameras.iter().position(|c| c.name == name) else { return self.auto_cal = None };
        let pics = self.arm_pics.get(name).map(|p| p.0.clone()).unwrap_or_default();
        if pics.len() < camera::AUTO_PICTURES {
            core.log(
                Level::Warn,
                format!(
                    "Camera “{name}” not calibrated: {} pictures with the arm in view, and {} are needed. Move the arm \
                     where the camera sees it well, and try again.",
                    pics.len(),
                    camera::AUTO_PICTURES
                ),
            );
            self.auto_cal = None;
            return;
        }
        let cam = &self.cfg.cameras[ci];
        let (tx, rx) = channel();
        let Marks { points, base, plate } = marks_of_view(core, cam, &pics);
        let (aspect, fov, ai_settings) = (cam.aspect, cam.fov, self.cfg.settings.clone());
        let had = cam.fit.clone().filter(|fit| !cam.stale() && camera::believable(fit) && fit.matches_fov(fov));
        let surveyed = cam.surveyed();
        let job_points = points.clone();
        let used = pics.len();
        core.log(Level::Info, format!("Camera “{name}”: working it out from {used} pictures of the arm…"));
        let progress = self.auto_progress.clone();
        let tell = move |f: f32| progress.store(f.to_bits(), std::sync::atomic::Ordering::Relaxed);
        tell(0.0);
        // The pictures are kept, to see what the camera was worked out from, and to work it out again elsewhere.
        let saved = save.then(|| saved_pictures_dir(name));
        if let Some(saved) = &saved {
            core.log(Level::Info, format!("Camera “{name}”: its pictures are saved in {}", saved.display()));
            if let Some(cam) = self.cfg.cameras.iter_mut().find(|c| c.name == name) {
                cam.pictures = Some(saved.clone());
            }
        }
        std::thread::spawn(move || {
            if let Some(saved) = saved {
                if let Err(e) = camera::save_pictures(&pics, aspect, fov, &saved) {
                    eprintln!("Could not save the camera's pictures in {}: {e}", saved.display());
                }
                forget_old_pictures(saved.parent());
            }
            // With a camera from before to make better too, that is the last tenth of the work.
            let share = if had.is_some() { 0.9 } else { 1.0 };
            let frames: Vec<_> = pics.iter().map(camera::ArmPicture::frame).collect();
            let mut found = camera::solve_from_pictures_and_base_and_plate(
                &pics,
                aspect,
                fov,
                base.as_deref(),
                plate.as_ref(),
                &|f| tell((0.15 + f * 0.75) * share),
            );
            // By the plate the robot stands on, where that was surveyed: nothing else is as sure. The camera from the arm
            // only says where to start.
            let mut had = had;
            let mut by_plate = String::new();
            if let Some(surveyed) = surveyed {
                let guesses: Vec<&camera::Fit> = found.fit.iter().chain(had.iter()).collect();
                match camera::plate::aim(&surveyed, &pics, aspect, &guesses, None) {
                    Ok(aim) if aim.good() => {
                        let near = camera::near_yellow_share(&aim.fit, &pics, aspect);
                        let after = (near, camera::arm_off_score(&aim.fit, &pics, aspect));
                        let detail = format!("Aimed by the plate. {}", aim.describe());
                        let fit = Some(camera::Fit { arm: Some(near), ..aim.fit });
                        let tried = camera::ArmTry { fit, before: found.before, after };
                        tell(1.0);
                        let _ = tx.send(CameraJobResult { tried, detail, points: None });
                        return;
                    }
                    Ok(aim) => by_plate = format!("NOT aimed by the plate, so less sure. {} ", aim.describe()),
                    Err(e) => by_plate = format!("NOT aimed by the plate, so less sure. {e} "),
                }
                // The plate may not be to be seen as it was, but the camera's place still holds: turned there by the arm
                // alone, unless the arm's own camera fits its outline better.
                let by_arm = camera::plate::aim_by_arm(&surveyed, &pics, aspect, &guesses).filter(|a| {
                    let own = found.fit.as_ref().map(|f| camera::plate::outline_off(f, &pics, aspect));
                    a.good() && own.is_none_or(|own| a.arm_px <= own)
                });
                if let Some(aim) = by_arm {
                    let near = camera::near_yellow_share(&aim.fit, &pics, aspect);
                    let after = (near, camera::arm_off_score(&aim.fit, &pics, aspect));
                    let detail = format!(
                        "{by_plate}Aimed by the arm from the camera's known place instead ({}).",
                        aim.describe()
                    );
                    let fit = Some(camera::Fit { arm: Some(near), ..aim.fit });
                    let tried = camera::ArmTry { fit, before: found.before, after };
                    tell(1.0);
                    let _ = tx.send(CameraJobResult { tried, detail, points: None });
                    return;
                }
                // Whatever aimed the camera before, the plate does not bear it out now.
                had = had.map(|f| camera::Fit { plate: None, ..f });
            }
            let detail = if ai_settings.camera_ai_calibration {
                match ai::detect_spike_tips(&frames, &ai_settings, &|f| tell(f * 0.15 * share)) {
                    Ok(tips) => {
                        let mut landmarks = Vec::new();
                        for (pic, at) in pics.iter().zip(tips).filter_map(|(pic, at)| Some((pic, at?))) {
                            landmarks.push(camera::Point { tip: pic.tip, at, mark: camera::Mark::Tip, q: None });
                        }
                        let count = landmarks.len();
                        let mut all_points = points.clone();
                        all_points.extend(landmarks);
                        let ai_fit = camera::solve_with_base_and_plate(
                            &all_points,
                            aspect,
                            fov,
                            base.as_deref(),
                            plate.as_ref(),
                        )
                        .filter(|fit| {
                            camera::believable(fit)
                                && fit.rms * frames.first().map_or(0, |f| f.h) as f64 / 1000.0 <= 20.0
                        });
                        match ai_fit {
                            Some(fit) => {
                                let near = camera::near_yellow_share(&fit, &pics, aspect);
                                let off = camera::arm_off_score(&fit, &pics, aspect);
                                // The marks count first, as the fit counts them, when there are any.
                                let marked = |f: &camera::Fit| {
                                    camera::arm_and_base_and_plate_off(
                                        f,
                                        &points,
                                        &pics,
                                        aspect,
                                        fov,
                                        base.as_deref(),
                                        plate.as_ref(),
                                    )
                                };
                                let better = match &found.fit {
                                    None => true,
                                    Some(_) if base.is_none() && plate.is_none() && points.is_empty() => {
                                        off < found.after.1
                                    }
                                    Some(image) => marked(&fit) < marked(image),
                                };
                                if near >= 0.5 && better {
                                    found = camera::ArmTry {
                                        fit: Some(camera::Fit { arm: Some(near), ..fit }),
                                        before: found.before,
                                        after: (near, off),
                                    };
                                    format!("Local vision found {count} spike-tip landmarks; fitted from those points.")
                                } else {
                                    format!(
                                        "Local vision found {count} spike-tip landmarks, but the arm-image fit was better; kept that fit."
                                    )
                                }
                            }
                            None => format!(
                                "Local vision found {count} spike-tip landmarks, but they did not pass the fit checks; used the arm-image fit."
                            ),
                        }
                    }
                    Err(e) => format!("Local vision was not used ({e:#}); used the arm-image fit."),
                }
            } else {
                "Local vision is off; used the normal arm-image fit.".to_owned()
            };
            let detail = format!("{by_plate}{detail}");
            let mut bolt_points = Vec::new();
            let mut bolt_pictures = 0;
            let seeds: Vec<_> = found.fit.iter().chain(had.iter()).cloned().collect();
            for pic in &pics {
                let Some(frame) = pic.source_frame() else { continue };
                for seed in &seeds {
                    let finding = crate::flange::find_excluding(frame, seed, &pic.q, pic.source_excluded());
                    if finding.believable() {
                        bolt_pictures += 1;
                        bolt_points.extend(finding.points(frame.w, frame.h));
                        break;
                    }
                }
            }
            let mut fit_points = points.clone();
            let mut fitted_points = None;
            if !bolt_points.is_empty() {
                let mut with_bolts = points.clone();
                with_bolts.retain(|p| {
                    !(p.mark == camera::Mark::Bolt
                        && p.q.is_some_and(|q| bolt_points.iter().any(|bolt| bolt.q == Some(q))))
                });
                with_bolts.extend(bolt_points.iter().cloned());
                let candidate =
                    camera::solve_with_base_and_plate(&with_bolts, aspect, fov, base.as_deref(), plate.as_ref())
                        .filter(|fit| {
                            camera::believable(fit)
                                && fit.rms * frames.first().map_or(0, |frame| frame.h) as f64 / 1000.0 <= 20.0
                        });
                let score = |fit: &camera::Fit| {
                    camera::arm_and_base_and_plate_off(
                        fit,
                        &with_bolts,
                        &pics,
                        aspect,
                        fov,
                        base.as_deref(),
                        plate.as_ref(),
                    )
                };
                let current = found.fit.as_ref().map_or(f64::INFINITY, score);
                if let Some(fit) = candidate {
                    let near = camera::near_yellow_share(&fit, &pics, aspect);
                    if near >= 0.5 && score(&fit) < current {
                        let off = camera::arm_off_score(&fit, &pics, aspect);
                        found = camera::ArmTry {
                            fit: Some(camera::Fit { arm: Some(near), ..fit }),
                            before: found.before,
                            after: (near, off),
                        };
                        fit_points = with_bolts;
                        fitted_points = Some(fit_points.clone());
                    }
                }
            }
            let has_bolts = fitted_points.is_some();
            let mut detail = if has_bolts {
                format!(
                    "{detail} The flange-bolt finder added {} landmarks from {bolt_pictures} calibration pictures.",
                    bolt_points.len()
                )
            } else if !bolt_points.is_empty() {
                format!(
                    "{detail} The flange-bolt finder saw {} landmarks, but they did not improve the fit.",
                    bolt_points.len()
                )
            } else {
                detail
            };
            if !points.is_empty()
                && let Some(seed) = found.fit.clone()
            {
                let anchored = camera::refine_with_arm_and_base_and_plate(
                    &fit_points,
                    &pics,
                    aspect,
                    fov,
                    base.as_deref(),
                    plate.as_ref(),
                    &seed,
                );
                let score = |fit: &camera::Fit| {
                    camera::arm_and_base_and_plate_off(
                        fit,
                        &fit_points,
                        &pics,
                        aspect,
                        fov,
                        base.as_deref(),
                        plate.as_ref(),
                    )
                };
                let before = score(&seed);
                match anchored.fit {
                    Some(fit) if score(&fit) < before => {
                        let near = camera::near_yellow_share(&fit, &pics, aspect);
                        let off = camera::arm_off_score(&fit, &pics, aspect);
                        found = camera::ArmTry {
                            fit: Some(camera::Fit { arm: Some(near), ..fit }),
                            before: found.before,
                            after: (near, off),
                        };
                        detail = format!(
                            "{detail} Used the {} clicked camera landmarks to refine the arm-image fit.",
                            points.len()
                        );
                    }
                    _ => {
                        detail = format!(
                            "{detail} The {} clicked camera landmarks did not improve the arm-image fit.",
                            points.len()
                        );
                    }
                }
            }
            let Some(had) = had else {
                let _ = tx.send(CameraJobResult { tried: found, detail, points: fitted_points });
                return;
            };
            // The camera from before, as it is or made better, against the one found afresh.
            let better = camera::refine_with_arm_and_base_and_plate(
                &fit_points,
                &pics,
                aspect,
                fov,
                base.as_deref(),
                plate.as_ref(),
                &had,
            );
            tell(1.0);
            let had = camera::ArmTry {
                fit: Some(camera::Fit { arm: Some(better.before.0), ..had }),
                before: better.before,
                after: better.before,
            };
            // With the base marked, its corners count too, as the fit counts them; else the arm alone.
            let off = |t: &camera::ArmTry| match &t.fit {
                None => f64::INFINITY,
                Some(fit) if has_bolts || base.is_some() || plate.is_some() => camera::arm_and_base_and_plate_off(
                    fit,
                    &fit_points,
                    &pics,
                    aspect,
                    fov,
                    base.as_deref(),
                    plate.as_ref(),
                ),
                Some(_) => t.after.1,
            };
            let (picked, pick) = [found, better, had]
                .into_iter()
                .enumerate()
                .map(|(i, t)| (off(&t), i, t))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, i, t)| (i, t))
                .expect("three candidates");
            let references = if base.is_some() && plate.is_some() {
                "the arm images, marked base and plate"
            } else if base.is_some() {
                "the arm images and marked base"
            } else if plate.is_some() {
                "the arm images and marked plate"
            } else {
                "the arm images"
            };
            let on = if has_bolts { format!("the flange bolts and {references}") } else { references.to_owned() };
            let detail = if picked == 0 {
                detail
            } else {
                format!("{detail} Kept the existing camera estimate because it scored better on {on}.")
            };
            let _ = tx.send(CameraJobResult { tried: pick, detail, points: fitted_points });
        });
        self.arm_job = Some((name.to_owned(), job_points, used, rx));
        self.auto_job = true;
    }

    /// Survey the plate and the camera's place again from the newest calibrations saved for camera `i`.
    fn start_survey(&mut self, core: &mut Core, i: usize) {
        let cam = &self.cfg.cameras[i];
        let (name, fov) = (cam.name.clone(), cam.fov);
        let Some(start) = cam.surveyed() else { return };
        let progress = Arc::new(std::sync::atomic::AtomicU32::new(0));
        let (tx, rx) = channel();
        let (of, at) = (name.clone(), progress.clone());
        std::thread::spawn(move || {
            let sets: Vec<_> = saved_pictures_of(&of)
                .into_iter()
                .filter_map(|dir| camera::load_pictures(&dir).ok())
                .filter(|(pics, _, lens)| pics.len() >= camera::AUTO_PICTURES && start.suits(lens.or(fov)))
                .map(|(pics, aspect, _)| (pics, aspect))
                .collect();
            let tell = |f: f32| at.store(f.to_bits(), std::sync::atomic::Ordering::Relaxed);
            let _ = tx.send(camera::plate::survey_again(&start, &sets, &tell));
        });
        core.log(Level::Info, format!("Camera “{name}”: surveying the plate from its saved calibrations…"));
        self.survey_job = Some((name, progress, rx));
    }

    fn collect_survey(&mut self, core: &mut Core) {
        use std::sync::mpsc::TryRecvError;
        let Some((name, _, rx)) = &self.survey_job else { return };
        let answer = match rx.try_recv() {
            Ok(a) => a,
            Err(TryRecvError::Empty) => return,
            Err(TryRecvError::Disconnected) => Err("It ended early; see the terminal.".to_owned()),
        };
        let name = name.clone();
        self.survey_job = None;
        match answer {
            Ok((survey, n)) => {
                let text = format!(
                    "Camera “{name}”: the plate was surveyed from {n} calibrations, {:.2} m wide. Calibrations are \
                     aimed by it from now on; press From earlier pictures to use it at once.",
                    survey.y_right - survey.y_left
                );
                if let Some(cam) = self.cfg.cameras.iter_mut().find(|c| c.name == name) {
                    cam.survey = Some(survey);
                }
                core.log(Level::Good, text);
            }
            Err(e) => core.log(
                Level::Warn,
                format!("Camera “{name}”: the plate was not surveyed, and what was known of it is kept. {e}"),
            ),
        }
    }

    /// For a camera whose plate is known: how it was aimed, and whether to forget the survey.
    fn plate_ui(&mut self, ui: &mut Ui, i: usize) {
        let cam = &self.cfg.cameras[i];
        if cam.surveyed().is_none() {
            return;
        }
        let (color, text) = match &cam.fit {
            Some(f) if cam.by_plate() => {
                (GREEN, format!("Aimed by the plate, {:.2} px off.", f.plate.unwrap_or_default()))
            }
            Some(_) => (AMBER, "Not aimed by the plate: press Calibrate camera.".to_owned()),
            None => (MUTED, "Will be aimed by the plate.".to_owned()),
        };
        let own = cam.survey.is_some();
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(color, text);
            if let Some((name, at, _)) = &self.survey_job {
                let at = f32::from_bits(at.load(std::sync::atomic::Ordering::Relaxed));
                ui.spinner();
                ui.label(RichText::new(format!("Surveying for “{name}”, {:.0}%", at * 100.0)).color(MUTED).size(12.0));
                return;
            }
            if own && icon_button(ui, "×", "Forget this survey, and use the app's own").clicked() {
                self.cfg.cameras[i].survey = None;
            }
        });
    }

    /// Make camera `ci` better by its pictures of the arm, away from the window.
    fn start_arm_job(&mut self, core: &mut Core, ci: usize) {
        let cam = &self.cfg.cameras[ci];
        let (Some(fit), Some((pics, _))) = (cam.fit.clone(), self.arm_pics.get(&cam.name)) else { return };
        if cam.by_plate() {
            let text = "Kept as it is: it was aimed by the plate, which is surer than the arm's pictures.";
            self.arm_tried.insert(cam.name.clone(), text.to_owned());
            return;
        }
        if cam.at_known_place() {
            let text = "Kept as it is: it was aimed from where the camera is known to be, which the arm's pictures alone \
                        could only move it from. Calibrate it again if it was turned.";
            self.arm_tried.insert(cam.name.clone(), text.to_owned());
            return;
        }
        let Marks { points, base, plate } = marks_of_view(core, cam, pics);
        let (tx, rx) = channel();
        let (pics, aspect, fov) = (pics.clone(), cam.aspect, cam.fov);
        let used = pics.len();
        std::thread::spawn(move || {
            let tried = camera::refine_with_arm_and_base_and_plate(
                &points,
                &pics,
                aspect,
                fov,
                base.as_deref(),
                plate.as_ref(),
                &fit,
            );
            let _ = tx.send(CameraJobResult { tried, detail: String::new(), points: None });
        });
        self.arm_job = Some((cam.name.clone(), cam.points.clone(), used, rx));
    }

    /// The spike's tip as read now, clicked at `at` in the picture, for the camera being worked out. Clicking again at
    /// the same pose moves that point.
    fn add_camera_point(
        &mut self,
        core: &mut Core,
        frame: &Frame,
        at: [f64; 2],
        mark: camera::Mark,
    ) -> Option<[f64; 3]> {
        let i = self.cam_sel.filter(|&i| i < self.cfg.cameras.len())?;
        // A click on another camera's picture is not a point of this one.
        if let Some(shown) = self.shown_camera(&camera::thumb(frame)).filter(|&s| s != i) {
            let (this, that) = (&self.cfg.cameras[i].name, &self.cfg.cameras[shown].name);
            core.log(
                Level::Warn,
                format!("No point added to camera “{this}”: the stream shows camera “{that}”. Pick that one to click for it."),
            );
            return None;
        }
        let Some(p) = core.obs.pose.filter(|_| core.obs.fresh(clock()) && !core.guide.active()) else {
            core.log(Level::Warn, "No point added: wait until the robot stands still and its numbers are read.");
            return None;
        };
        let tip = [p[0], p[1], p[2]];
        let q = core.live.as_ref().map(|l| l.q);
        if matches!(mark, camera::Mark::Shoulder | camera::Mark::Elbow | camera::Mark::Wrist) && q.is_none() {
            core.log(Level::Warn, "No point added: the arm's joints are not worked out from the numbers yet.");
            return None;
        }
        let click_tour = self.tour_click && self.touring() && self.tour_wait.is_some();
        let cam = &mut self.cfg.cameras[i];
        match cam.points.iter_mut().find(|p| p.tip == tip && p.mark == mark) {
            Some(p) => (p.at, p.q) = (at, q),
            None => cam.points.push(camera::Point { tip, at, mark, q }),
        }
        cam.thumb = camera::thumb(frame);
        cam.aspect = camera::scene_aspect(frame.w, frame.h);
        cam.refit();
        if click_tour && cam.name == self.tour_cam {
            self.tour_clicked = true;
            let n = cam.points.len();
            let then = cam.fit.as_ref().map_or(String::new(), |f| format!(" The clicks are off by {:.0} px.", f.rms));
            core.log(Level::Good, format!("Click tour: point {n} for camera “{}”.{then} Going on.", cam.name));
        }
        Some(tip)
    }

    fn capture_plate_corner_point(
        &mut self,
        core: &mut Core,
        frame: &Frame,
        at: [f64; 2],
        capture: PlateCornerCapture,
    ) {
        let Some(pose) = core.obs.pose.filter(|_| core.obs.fresh(clock()) && !core.guide.active()) else {
            core.log(
                Level::Warn,
                "No plate corner point added: wait until the robot stands still and its numbers are read.",
            );
            return;
        };
        let Some(plate) = self.cfg.cameras.get(capture.cam).and_then(|cam| cam.plate) else {
            self.plate_corner_capture = None;
            core.log(Level::Warn, "No plate corner point added: trace the plate again before capturing its corners.");
            return;
        };
        let corner = closest_plate_corner(at, &plate, frame.w as f64 / frame.h as f64);
        if capture.first.is_some_and(|(_, first_corner)| first_corner == corner) {
            core.log(Level::Warn, "Choose the other traced plate corner for the second point.");
            return;
        }
        let tip = [pose[0], pose[1], pose[2]];
        if capture.first.is_some_and(|(first_tip, _)| {
            (0..3).map(|axis| (tip[axis] - first_tip[axis]).powi(2)).sum::<f64>().sqrt() < 1.0
        }) {
            core.log(
                Level::Warn,
                "Plate corner points must be distinct: move the tip at least 1 in before the second click.",
            );
            return;
        }
        let Some(tip) = self.add_camera_point(core, frame, at, camera::Mark::Tip) else { return };
        if capture.first.is_none() {
            self.plate_corner_capture = Some(PlateCornerCapture { first: Some((tip, corner)), ..capture });
            core.log(
                Level::Good,
                format!(
                    "Plate corner point 1 of 2 saved at the click, matched to traced corner {}. Move the spike tip to the other front corner and click it.",
                    corner + 1
                ),
            );
        } else {
            self.plate_corner_capture = None;
            if let Some((_, first_corner)) = capture.first {
                core.log(
                    Level::Good,
                    format!(
                    "Two plate corner clicks matched to traced corners {} and {}. Choose From earlier pictures to refit the camera with their precise image positions.",
                        first_corner + 1,
                        corner + 1
                    ),
                );
            }
        }
    }

    /// The twin drawn on the picture, by the camera that shows it; while a camera is worked out, its points too.
    fn twin_on_picture(&mut self, p: &egui::Painter, rect: egui::Rect) {
        let n = self.cfg.cameras.len();
        let working = self.cam_sel.filter(|&i| self.cam_clicking && i < n);
        // By the camera on the stream: the one being worked out only when it is that one, or the stream's is not known.
        let shown = self.shown_camera(&self.view_thumb);
        let Some(ci) = shown.or(working) else { return };
        // Its clicks and where it puts them, only on its own picture.
        let working = working.filter(|&w| w == ci);
        if self.cam_dots.is_empty() {
            self.cam_dots = model::robot_parts()
                .iter()
                .enumerate()
                .flat_map(|(i, part)| {
                    part.iter()
                        .step_by(37)
                        .map(move |v| (i, V3::new(v.pos[0] as f64, v.pos[1] as f64, v.pos[2] as f64)))
                })
                .collect();
        }
        let cam = &self.cfg.cameras[ci];
        let screen = |uv: [f64; 2]| rect.min + vec2(uv[0] as f32 * rect.width(), uv[1] as f32 * rect.height());
        if let Some(fit) = cam.fit.as_ref().filter(|f| self.cfg.twin_on_picture && camera::believable(f)) {
            let at = |v: V3| fit.project(v, cam.aspect).map(screen);
            let fk = k::forward(&self.q_vis);
            let frames = model::part_frames(&fk);
            let s = &self.cfg.settings;
            // As opaque as the twin over the camera's picture is set, but never quite gone while shown.
            let fade = (s.overlay_alpha / crate::render::SEE_THROUGH).clamp(0.15, 2.0);
            let dot = Color32::from_rgba_unmultiplied(0xff, 0xd8, 0x30, (120.0 * fade).min(255.0) as u8);
            let bones = Color32::from_rgb(0x40, 0xd0, 0xff).gamma_multiply(fade.min(1.0));
            for (part, v) in self.cam_dots.iter().filter(|_| s.overlay_robot) {
                if let Some(s) = at((frames[*part] * v.push(1.0)).xyz()).filter(|s| rect.contains(*s)) {
                    p.circle_filled(s, 1.2, dot);
                }
            }
            let flange = frames[6].fixed_view::<3, 1>(0, 3).into_owned();
            let chain: Vec<V3> = fk.joint_pos.iter().copied().chain([flange, fk.tip]).collect();
            for w in chain.windows(2).filter(|_| s.overlay_robot) {
                if let (Some(a), Some(b)) = (at(w[0]), at(w[1])) {
                    p.line_segment([a, b], Stroke::new(2.5, bones));
                }
            }
            if let Some(tip) = at(fk.tip) {
                for (k, c) in model::AXIS_COLORS.iter().enumerate().filter(|_| s.show_axes) {
                    let mut end = fk.tip;
                    end[k] += model::AXIS_LENGTH;
                    if let Some(e) = at(end) {
                        let color = Color32::from_rgb(c[0], c[1], c[2]);
                        p.line_segment([tip, e], Stroke::new(2.0, color));
                        let away = if (e - tip).length() > 1.0 { (e - tip).normalized() * 8.0 } else { vec2(8.0, 0.0) };
                        p.text(e + away, Align2::CENTER_CENTER, ["X", "Y", "Z"][k], FontId::proportional(12.0), color);
                    }
                }
                p.circle_stroke(tip, 6.0, Stroke::new(2.0, Color32::WHITE));
            }
            for it in self.cfg.items.iter().filter(|_| s.overlay_objects) {
                let (a, b) = it.line();
                if let (Some(a), Some(b)) =
                    (at(k::world_to_base([a.x, a.y, a.z])), at(k::world_to_base([b.x, b.y, b.z])))
                {
                    p.line_segment([a, b], Stroke::new(3.0, Color32::from_rgb(0xf0, 0x9a, 0x38)));
                }
            }
        }
        if let (Some(_), Some(fit), Some(live)) = (working, cam.fit.as_ref(), Some(self.q_vis)) {
            // The axis of the joint to click next, as the camera sees it now: the joint's cover is on it.
            if self.cam_mark != camera::Mark::Tip {
                let probe = camera::Point { tip: [0.0; 3], at: [0.0; 2], mark: self.cam_mark, q: Some(live) };
                if let Some((a, Some(b))) = probe.expected(fit, cam.aspect) {
                    p.line_segment([screen(a), screen(b)], Stroke::new(1.5, Color32::from_rgb(0x40, 0xd0, 0xff)));
                }
            }
        }
        if working.is_some() || cam.fit.is_none() {
            let font = FontId::proportional(12.0);
            for (j, pt) in cam.points.iter().enumerate() {
                let s = screen(pt.at);
                match cam.fit.as_ref().and_then(|f| pt.expected(f, cam.aspect)) {
                    // Where the camera puts this tip: the line is how far the click is from it.
                    Some((q, None)) => {
                        p.line_segment([s, screen(q)], Stroke::new(1.5, RED));
                        p.circle_filled(screen(q), 2.5, RED);
                    }
                    // Where it puts the joint's axis: the click should be on it.
                    Some((a, Some(b))) => {
                        p.line_segment([screen(a), screen(b)], Stroke::new(1.5, RED));
                    }
                    None => {}
                }
                p.circle_stroke(s, 5.0, Stroke::new(1.5, Color32::WHITE));
                p.text(s + vec2(7.0, -7.0), Align2::LEFT_BOTTOM, format!("{}", j + 1), font.clone(), Color32::WHITE);
            }
        }
        // The last look for the plate's bolts and rim, on its camera's picture while the arm is where it was.
        if let Some((name, [w, h], f, rim)) = &self.bolts
            && *name == cam.name
            && f.q.iter().zip(&self.q_vis).all(|(a, b)| (a - b).abs() < 0.002)
        {
            let (model, marked) = marks_colors(self.cfg.settings.safe_colors);
            let (w, h) = (*w as f64, *h as f64);
            let scale = rect.height() / h as f32;
            for b in &f.bolts {
                let e = screen([b.expected[0] / w, b.expected[1] / h]);
                let r = b.radius as f32 * scale;
                let ring: Vec<egui::Pos2> = (0..=24)
                    .map(|i| {
                        e + vec2(
                            (i as f32 / 24.0 * std::f32::consts::TAU).cos(),
                            (i as f32 / 24.0 * std::f32::consts::TAU).sin(),
                        ) * r
                    })
                    .collect();
                p.extend(egui::Shape::dashed_line(&ring, Stroke::new(1.5, model), 3.0, 3.0));
                if let Some(at) = b.found {
                    let c = screen([at[0] / w, at[1] / h]);
                    let arm = (r * 0.8).max(4.0);
                    p.line_segment([c - vec2(arm, 0.0), c + vec2(arm, 0.0)], Stroke::new(1.5, marked));
                    p.line_segment([c - vec2(0.0, arm), c + vec2(0.0, arm)], Stroke::new(1.5, marked));
                }
            }
            let at = |q: &[f64; 2]| screen([q[0] / w, q[1] / h]);
            if !rim.outline.is_empty() {
                let mut ring: Vec<egui::Pos2> = rim.outline.iter().map(at).collect();
                ring.push(ring[0]);
                p.extend(egui::Shape::dashed_line(&ring, Stroke::new(1.5, model), 6.0, 4.0));
            }
            for e in &rim.edge {
                p.circle_filled(at(e), 1.5, marked);
            }
            if let Some(m) = rim.found {
                let c = at(&m);
                p.line_segment([c - vec2(6.0, 6.0), c + vec2(6.0, 6.0)], Stroke::new(1.5, marked));
                p.line_segment([c - vec2(6.0, -6.0), c + vec2(6.0, -6.0)], Stroke::new(1.5, marked));
            }
        }
    }

    /// The camera's lens: typed in, or worked out from the clicks.
    fn lens_ui(&mut self, ui: &mut Ui, i: usize) {
        let mut set = false;
        let before = &mut self.lens_before;
        ui.horizontal_wrapped(|ui| {
            let cam = &mut self.cfg.cameras[i];
            ui.label("Lens:");
            match cam.fov {
                Some(fov) => {
                    // Set as the camera's zoom, which is what the stream's cameras show; kept as how high it sees.
                    let mut zoom = (camera::zoom_of_fov(fov) * 100.0).round() / 100.0;
                    let edit = ui.add(egui::DragValue::new(&mut zoom).range(1.0..=20.0).speed(0.05).suffix("× zoom"));
                    if edit.drag_started() || edit.gained_focus() {
                        *before = Some((i, cam.fov));
                    }
                    if edit.changed() {
                        cam.fov = Some(camera::fov_of_zoom(zoom));
                    }
                    if edit.drag_stopped() || edit.lost_focus() {
                        cam.refit();
                        set = before.take().is_none_or(|(j, was)| j != i || was != cam.fov);
                    }
                    ui.label(RichText::new(format!("{fov:.1}° high")).color(MUTED));
                    if icon_button(ui, "×", "Forget it: work the lens out").clicked() {
                        cam.fov = None;
                        cam.refit();
                        set = true;
                    }
                }
                None => {
                    ui.label(RichText::new("worked out").color(MUTED));
                    let hint = "Set the camera's zoom, if you know it (1× is zoomed out); the fit then keeps to it";
                    if ui.small_button("Set the zoom").on_hover_text(hint).clicked() {
                        cam.fov = Some(camera::fov_of_zoom(1.0));
                        cam.refit();
                        set = true;
                    }
                }
            }
        });
        if set {
            self.lens_set = Some(i);
        }
    }

    /// Move the arm from pose to pose and take a picture at each.
    fn tour_ui(&mut self, ui: &mut Ui, core: &Core) {
        if self.touring() {
            let (at, n) = self.run.as_ref().map_or((0, 0), |r| (r.at + 1, r.steps.len()));
            ui.horizontal_wrapped(|ui| {
                let text = if self.tour_wait.is_some() && self.tour_click {
                    format!("Click tour: click the spike's tip in the picture, stop {} of {n}.", at - 1)
                } else if self.tour_wait.is_some() {
                    format!("Picture tour: taking the picture at stop {at} of {n}…")
                } else if at == 1 && !core.guide.active() {
                    format!(
                        "{}: start the first move on the Move tab; the rest follow by themselves.",
                        self.tour_name()
                    )
                } else {
                    format!("{}: moving to stop {at} of {n}.", self.tour_name())
                };
                ui.colored_label(YELLOW, text);
                if self.tour_click && self.tour_wait.is_some() && ui.button("Skip this stop").clicked() {
                    self.tour_skip = true;
                }
                if ui.button("Stop the tour").clicked() {
                    self.tour_press = Some(false);
                }
            });
            return;
        }
        ui.horizontal_wrapped(|ui| {
            let name = |f: &Option<String>| f.clone().unwrap_or_else(|| "Around the arm now".into());
            egui::ComboBox::from_id_salt("tour_from").selected_text(name(&self.tour_from)).show_ui(ui, |ui| {
                ui.selectable_value(&mut self.tour_from, None, name(&None));
                for r in &self.cfg.routes {
                    ui.selectable_value(&mut self.tour_from, Some(r.name.clone()), format!("Route “{}”", r.name));
                }
            });
            let free = self.run.is_none() && !core.guide.active();
            if ui
                .add_enabled(free, egui::Button::new("Move and take pictures"))
                .on_hover_text(
                    "Moves the arm from pose to pose and takes an arm picture at each, then makes the camera better. \
                     Around the arm now: up to 14 poses swung to 42° each side of the base and in and out of where it \
                     is, never lower, clear of the joint limits; nothing else in the cell is checked, so use a route of your own where \
                     things are close. You start the first move; the rest follow by themselves.",
                )
                .clicked()
            {
                (self.tour_press, self.tour_click) = (Some(true), false);
            }
            if ui
                .add_enabled(free, egui::Button::new("Move and click"))
                .on_hover_text(
                    "Moves the arm from pose to pose for the camera picked above, and at each waits for you to click \
                     the spike's tip in the picture (or skip the stop). Around the arm now: up to 13 poses up to \
                     18 in sideways and 18 in up, never lower, spread near and far from the camera so the clicks tell \
                     its distance from its zoom; once the camera is worked out, only poses where it sees the tip. \
                     Each leg is checked against the joint limits, nothing else in the cell, so use a route of your \
                     own where things are close.",
                )
                .clicked()
            {
                (self.tour_press, self.tour_click) = (Some(true), true);
            }
        });
    }

    /// Work out the stream's cameras from the spike's tip clicked in the picture.
    fn cameras_card(&mut self, ui: &mut Ui, core: &mut Core, frame: &Frame) {
        let ai_enabled = self.cfg.settings.camera_ai_calibration;
        let mut check_ollama = ai_enabled && !ollama_check_matches(self.ollama_check.as_ref(), &self.cfg.settings);
        let check_ctx = ui.ctx().clone();
        card(ui, "4. Cameras", |ui| {
            let px = frame.h as f64 / 1000.0;
            let shown = self.shown_camera(&self.view_thumb);
            let linked = self.cfg.cameras.iter().any(|c| c.number.is_some());
            let (color, read) = match self.panel_cam {
                Some(n) if linked => (MUTED, format!("The panel shows camera {n}: that is the camera on the stream.")),
                Some(n) => (
                    AMBER,
                    format!(
                        "The panel shows camera {n}. Link each camera below to its number; until then, cameras are \
                         known by their view, which changes with the light and the weather."
                    ),
                ),
                None => (
                    AMBER,
                    "The panel's camera number cannot be read, so cameras are known by their view, which changes \
                     with the light and the weather."
                        .to_owned(),
                ),
            };
            ui.label(RichText::new(read).color(color).size(12.0));
            ui.label(
                RichText::new(
                    "Automatic calibration resets the PTZ and moves the robot through up to 14 poses. Keep the PTZ \
                     still and make sure the path is clear; only joint limits are checked.",
                )
                .color(MUTED)
                .size(12.0),
            );
            ui.horizontal_wrapped(|ui| match &self.auto_cal {
                Some(name) => {
                    ui.spinner();
                    let (at, n) = self.run.as_ref().map_or((0, 0), |r| (r.at + 1, r.steps.len()));
                    let text = if self.auto_job {
                        format!("Working out camera “{name}” from the pictures…")
                    } else if self.camera_reset_wait {
                        format!("Calibrating “{name}”: resetting the camera before moving the arm…")
                    } else if self.tour_wait.is_some() {
                        format!("Calibrating “{name}”: taking the picture at pose {at} of {n}…")
                    } else {
                        format!("Calibrating “{name}”: moving to pose {at} of {n}…")
                    };
                    ui.colored_label(YELLOW, text);
                    if !self.auto_job && ui.button("Stop").clicked() {
                        self.tour_press = Some(false);
                    }
                }
                None => {
                    let why = if frame.w == 0 {
                        Some("No picture from the stream yet.")
                    } else if !core.obs.fresh(clock()) {
                        Some("Waiting for the robot's numbers to be read.")
                    } else if self.earlier_job.is_some() {
                        Some("Looking through the earlier pictures…")
                    } else if core.guide.active() || self.run.is_some() || self.arm_job.is_some() {
                        Some("Waiting for the move going on to end.")
                    } else {
                        core.move_blocker()
                    };
                    let button = egui::Button::new(RichText::new("Calibrate camera").strong());
                    if ui
                        .add_enabled(why.is_none(), button)
                        .on_hover_text(
                            "Resets the camera (reset, left, up, reset), waits for it to settle, moves the arm, then works \
                             the camera out.",
                        )
                        .clicked()
                    {
                        self.start_auto_cal(core, frame);
                    }
                    let earlier_label = if shown.is_some_and(|i| {
                        self.cfg.cameras[i].fit.is_some() && self.cfg.cameras[i].stale()
                    }) {
                        "Refit from earlier pictures"
                    } else {
                        "From earlier pictures"
                    };
                    // It does not move the arm: no role, plugin or numbers needed.
                    let earlier_ok = shown.is_some()
                        && frame.w > 0
                        && !core.guide.active()
                        && self.run.is_none()
                        && self.arm_job.is_none()
                        && self.earlier_job.is_none();
                    let earlier = ui
                        .add_enabled(earlier_ok, egui::Button::new(earlier_label))
                        .on_hover_text(
                            "Works the camera on the stream out again from pictures of the arm taken before: this \
                             time's, or the newest saved of its view. The arm does not move.",
                        );
                    if let (true, Some(i)) = (earlier.clicked(), shown) {
                        self.rework(core, i, "is worked out without moving the arm");
                    }
                    if let Some(why) = why {
                        ui.label(RichText::new(why).color(MUTED).size(12.0));
                    }
                }
            });
            // What came of the last try, where it was asked for and not only in the Log.
            if self.auto_cal.is_none()
                && let Some(i) = shown
                && let Some(t) = self.arm_tried.get(&self.cfg.cameras[i].name)
            {
                ui.label(RichText::new(format!("Last try: {t}")).color(MUTED).size(12.0));
            }
            // The lens of the camera on the stream, which calibrating keeps to: its zoom tells its distance.
            if self.auto_cal.is_none() {
                match shown {
                    Some(i) => {
                        self.lens_ui(ui, i);
                        self.base_ui(ui, core, i);
                    }
                    None => {
                        ui.horizontal_wrapped(|ui| {
                            ui.label("Zoom of the camera on the stream:");
                            let mut known = self.new_cam_zoom.is_some();
                            if ui.checkbox(&mut known, "known").changed() {
                                self.new_cam_zoom = known.then_some(1.0);
                            }
                            if let Some(z) = &mut self.new_cam_zoom {
                                ui.add(egui::DragValue::new(z).range(1.0..=20.0).speed(0.05).suffix("× zoom"));
                            }
                        });
                    }
                }
            }
            let mut delete = None;
            let mut link = None;
            for (i, c) in self.cfg.cameras.iter().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    if icon_button(ui, "×", "Delete").clicked() {
                        delete = Some(i);
                    }
                    if ui.selectable_label(self.cam_sel == Some(i), &c.name).clicked() {
                        let selected = if self.cam_sel == Some(i) { None } else { Some(i) };
                        if selected != self.cam_sel {
                            self.plate_corner_capture = None;
                        }
                        self.cam_sel = selected;
                    }
                    let text = match &c.fit {
                        Some(_) if c.stale() => {
                            "old fit: refit from current-view pictures or Calibrate camera".to_owned()
                        }
                        Some(f) if c.points.is_empty() && camera::believable(f) => match f.arm {
                            _ if f.plate.is_some() => "aimed by the plate".to_owned(),
                            Some(on) => format!("from pictures of the arm, {:.0}% of it near yellow", on * 100.0),
                            None => "from pictures of the arm".to_owned(),
                        },
                        None if c.points.is_empty() => "not worked out yet".to_owned(),
                        Some(f) if !camera::believable(f) => {
                            format!("{} points: no real camera fits them yet", c.points.len())
                        }
                        Some(f) => format!("{} points, {:.0} px off on average", c.points.len(), f.rms * px),
                        None => match camera::missing(&c.points) {
                            Some(more) => format!("{} points: {more} needed", c.points.len()),
                            None => format!("{} points that fit no camera: one may be clicked wrong", c.points.len()),
                        },
                    };
                    ui.label(RichText::new(text).color(MUTED).size(12.0));
                    let number =
                        |n: Option<u32>| n.map_or("no panel number".to_owned(), |n| format!("panel camera {n}"));
                    egui::ComboBox::from_id_salt(("cam number", i)).selected_text(number(c.number)).show_ui(ui, |ui| {
                        for n in [None, Some(1), Some(2), Some(3), Some(4)] {
                            if ui.selectable_label(c.number == n, number(n)).clicked() {
                                link = Some((i, n));
                            }
                        }
                    });
                    if shown == Some(i) {
                        ui.colored_label(GREEN, "showing now");
                    }
                });
            }
            if let Some((i, n)) = link {
                link_number(&mut self.cfg.cameras, i, n);
            }
            if let Some(i) = delete {
                self.cfg.cameras.remove(i);
                self.cam_sel = None;
                self.cam_clicking = false;
                self.plate_corner_capture = None;
            }
            ui.horizontal_wrapped(|ui| {
                ui.add(egui::TextEdit::singleline(&mut self.cam_name).hint_text("e.g. Front").desired_width(140.0));
                let name = self.cam_name.trim().to_owned();
                let free = !name.is_empty() && !self.cfg.cameras.iter().any(|c| c.name == name);
                if ui.add_enabled(free, egui::Button::new("New camera")).clicked() {
                    self.cfg.cameras.push(camera::Camera::new(name, frame));
                    self.cam_name.clear();
                    let i = self.cfg.cameras.len() - 1;
                    // It is the camera on the stream now.
                    link_number(&mut self.cfg.cameras, i, self.panel_cam);
                    self.cam_sel = Some(i);
                    self.cam_clicking = true;
                }
            });
            if let Some(i) = self.cam_sel.filter(|&i| i < self.cfg.cameras.len()) {
                ui.separator();
                let mut remove = None;
                let clicked = !self.cfg.cameras[i].points.is_empty();
                egui::CollapsingHeader::new("By hand: click points on the picture")
                    .id_salt(("cam clicks", i))
                    .default_open(clicked)
                    .show(ui, |ui| {
                        let name = self.cfg.cameras[i].name.clone();
                        let plate_hint = if self.cfg.cameras[i].plate.is_some() {
                            " Use the separate Capture plate corner points button above for measured points on the \
                             steel plate; they are separate from these ordinary camera clicks."
                        } else {
                            ""
                        };
                        ui.checkbox(&mut self.cam_clicking, format!("Clicks on the picture add points to “{name}”"));
                        ui.label(
                            RichText::new(format!(
                                "For when the arm is hard to see in the picture. Jog the spike somewhere and wait \
                                 until it stands still, then click the tip of the longest spike in the picture. Spread \
                                 the points out: near and far, left and right, high and low. {} at the tip and a few \
                                 more are enough, more make it better; clicking again at the same pose moves that \
                                 point. Clicks on the round cover in the middle of a joint help too: each counts for \
                                 half a tip.{plate_hint}",
                                camera::MIN_TIPS,
                            ))
                            .color(MUTED)
                            .size(12.0),
                        );
                        ui.horizontal_wrapped(|ui| {
                            ui.label("The next click is on the");
                            for m in camera::Mark::ALL {
                                ui.selectable_value(&mut self.cam_mark, m, m.name());
                            }
                        });
                        if !core.obs.fresh(clock()) || core.guide.active() {
                            ui.colored_label(AMBER, "Waiting for the robot to stand still with its numbers read.");
                        }
                        let c = &self.cfg.cameras[i];
                        if !c.points.is_empty() && shown != Some(i) {
                            ui.colored_label(
                                AMBER,
                                "This camera is not the one on the stream. Switch Camera on the panel until it is.",
                            );
                        }
                        for (j, pt) in c.points.iter().enumerate() {
                            ui.horizontal_wrapped(|ui| {
                                if icon_button(ui, "×", "Remove this point").clicked() {
                                    remove = Some(j);
                                }
                                let xyz: Vec<String> =
                                    (0..3).map(|a| format!("{} {}", AXES[a], fmt_axis(a, pt.tip[a]))).collect();
                                let what = match pt.mark {
                                    camera::Mark::Tip => String::new(),
                                    m => format!("{}, ", m.name()),
                                };
                                ui.label(format!("{}. {what}{}", j + 1, xyz.join("  ")));
                                if let Some(m) = c.fit.as_ref().and_then(|f| f.misses.get(j)) {
                                    let off = m * px;
                                    let color = if off > 12.0 { AMBER } else { MUTED };
                                    ui.label(RichText::new(format!("{off:.0} px off")).color(color).size(12.0));
                                }
                            });
                        }
                    });
                let c = &self.cfg.cameras[i];
                match &c.fit {
                    Some(f) if camera::believable(f) => {
                        ui.label(RichText::new(format!("The camera is {}.", f.describe())).color(MUTED).size(12.0));
                        let pics = self.arm_pics.get(&c.name).map_or(0, |p| p.0.len());
                        let text = match f.arm {
                            Some(on) => format!(
                                "By {pics} pictures of the arm standing still: {:.0}% of the arm lands on yellow.",
                                on * 100.0
                            ),
                            None if pics >= 3 => format!(
                                "{pics} pictures of the arm standing still so far; the camera is still the one from \
                                 the clicks."
                            ),
                            None => format!(
                                "{pics} pictures of the arm standing still so far. From 3, they make the camera \
                                 better by where the yellow arm is in them."
                            ),
                        };
                        ui.label(RichText::new(text).color(MUTED).size(12.0));
                        // For the camera on the stream that is said above.
                        if let Some(t) = self.arm_tried.get(&c.name).filter(|_| shown != Some(i)) {
                            ui.label(RichText::new(format!("Last try: {t}")).color(MUTED).size(12.0));
                        }
                        ui.horizontal_wrapped(|ui| {
                            let busy = self.arm_job.is_some();
                            if ui
                                .add_enabled(!busy, egui::Button::new("Take arm picture"))
                                .on_hover_text(
                                    "Keep the picture now, with the arm standing still, for the camera to be made \
                                     better by where the yellow arm is. From 3, at different poses, it is used.",
                                )
                                .clicked()
                            {
                                self.arm_take = true;
                            }
                            if busy {
                                ui.spinner();
                                ui.label(RichText::new("Making the camera better…").color(MUTED).size(12.0));
                            }
                        });
                        self.tour_ui(ui, core);
                    }
                    Some(f) => {
                        ui.colored_label(
                            AMBER,
                            format!(
                                "The best fit is a camera {}, which cannot be right. Add more points, at other \
                                 heights and nearer and farther from the camera, or remove one that is far off.",
                                f.describe()
                            ),
                        );
                    }
                    None => {}
                }
                // The lens of the camera on the stream is above.
                if shown != Some(i) {
                    self.lens_ui(ui, i);
                }
                self.plate_ui(ui, i);
                if let Some(j) = remove {
                    let cam = &mut self.cfg.cameras[i];
                    cam.points.remove(j);
                    cam.refit();
                    if let Some(p) = self.arm_pics.get_mut(&cam.name) {
                        p.1 = p.0.len();
                    }
                }
            }
            egui::CollapsingHeader::new("Local AI (optional)")
                .id_salt("camera ai")
                .default_open(ai_enabled)
                .show(ui, |ui| {
                let ai_option = ui.add_enabled(
                    self.auto_cal.is_none() && self.arm_job.is_none(),
                    egui::Checkbox::new(
                        &mut self.cfg.settings.camera_ai_calibration,
                        "Use local AI to find the spike tip during calibration",
                    ),
                )
                .on_hover_text(
                    "Off by default: uses the normal yellow-arm image fit. When on, local vision landmarks are tried and \
                     accepted only if they pass the camera fit checks; otherwise it falls back to the normal fit. This \
                     setting is locked while a calibration is running.",
                );
                if ai_option.changed() && self.cfg.settings.camera_ai_calibration {
                    check_ollama = true;
                }
                if self.cfg.settings.camera_ai_calibration {
                    check_ollama |= !ollama_check_matches(self.ollama_check.as_ref(), &self.cfg.settings);
                    ollama_check_ui(ui, self.ollama_check.as_ref(), &self.cfg.settings);
                }
                });
            let has_checks = !self.alignment.is_empty() || !self.tip_checks.is_empty();
            egui::CollapsingHeader::new("Camera alignment checks")
                .id_salt("camera alignment checks")
                .default_open(has_checks)
                .show(ui, |ui| self.camera_checks(ui, core));
            let has_plate_points =
                self.bolts.is_some()
                    || self.cfg.cameras.iter().any(|cam| {
                        cam.points.iter().any(|p| matches!(p.mark, camera::Mark::Bolt | camera::Mark::Plate))
                    });
            egui::CollapsingHeader::new("Tool plate bolt finder")
                .id_salt("tool plate bolt finder")
                .default_open(has_plate_points)
                .show(ui, |ui| self.bolts_ui(ui, core, frame));
            ui.separator();
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.cfg.twin_on_picture, "Draw the twin on the picture")
                    .on_hover_text("By the camera whose view the picture shows, once it is worked out");
                ui.menu_button("Overlay", |ui| self.overlay_menu(ui))
                    .response
                    .on_hover_text("What is drawn over the camera's picture, and how");
            });
        });
        if check_ollama {
            self.start_ollama_check(check_ctx);
        }
    }

    fn log_tab(&mut self, ui: &mut Ui, core: &Core) {
        self.copy_diagnostics(ui, core);
        self.moves_list(ui, core);
        beyond_list(ui, core);
        let title = format!("Where the robot refused ({})", core.refusals.len());
        egui::CollapsingHeader::new(title).id_salt("refusals").show(ui, |ui| {
            let file =
                core.refusal_file.as_ref().map_or("not kept: the settings' folder is not usable".to_owned(), |p| {
                    format!("Every one is kept in {}", p.display())
                });
            ui.label(RichText::new(file).color(MUTED).size(12.0));
            if core.refusals.is_empty() {
                ui.label(RichText::new("None yet.").color(MUTED));
            } else if ui.button("Copy them all").clicked() {
                ui.ctx().copy_text(core.refusals.join("\n"));
            }
            for line in core.refusals.iter().rev() {
                ui.label(RichText::new(line).monospace().size(11.5));
            }
        });
        ui.separator();
        for l in core.log.iter().rev() {
            let color = match l.level {
                Level::Info => TEXT,
                Level::Good => GREEN,
                Level::Warn => AMBER,
                Level::Bad => RED,
            };
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(format!("{:>3}:{:02}", l.t as u64 / 60, l.t as u64 % 60)).monospace().color(MUTED),
                );
                ui.label(RichText::new(&l.text).color(color));
            });
        }
    }

    fn main_page(
        &mut self,
        ui: &mut Ui,
        core: &mut Core,
        pose: Option<Pose>,
        target: &Result<Target, String>,
        now: f64,
    ) {
        egui::Panel::right("side")
            .default_size(430.0)
            .resizable(true)
            .frame(egui::Frame::new().fill(PANEL).inner_margin(12))
            .show(ui, |ui| {
                let fresh = core.obs.fresh(now);
                ui.horizontal(|ui| {
                    let (dot, text) = match (core.sim.is_some(), fresh, pose.is_some()) {
                        (true, ..) => (YELLOW, "Simulated robot"),
                        (_, true, _) => (GREEN, "Reading the stream"),
                        (_, _, true) => (RED, "Read-out lost; the numbers below are old"),
                        _ => (MUTED, "No read-out yet"),
                    };
                    let (r, _) = ui.allocate_exact_size(vec2(10.0, 14.0), Sense::hover());
                    ui.painter().circle_filled(r.center(), 4.5, dot);
                    ui.label(text);
                    if let Some(other) = core.obs.other_state(now) {
                        match other {
                            OtherState::Locked => ui.colored_label(BLUE, "Locked"),
                            OtherState::PowerOff => ui.colored_label(RED, "Power off"),
                            OtherState::Unknown => ui.colored_label(RED, "Other state"),
                        };
                    } else if fresh {
                        match core.obs.busy {
                            Some(true) => ui.colored_label(AMBER, "Moving"),
                            Some(false) => ui.colored_label(GREEN, "Idle"),
                            None => ui.label(""),
                        };
                    }
                    if self.cfg.pad.enabled && core.pad.state.is_some() {
                        let does = if self.cfg.pad.mode == PadMode::Press { "jogs" } else { "target" };
                        ui.colored_label(MUTED, format!("Controller: {does}, {}", core.pad.out.layer.name()));
                    }
                });
                egui::Grid::new("pose").num_columns(3).min_col_width(126.0).spacing([8.0, 4.0]).show(ui, |ui| {
                    for i in 0..6 {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(AXES[i]).color(MUTED));
                            let text = pose.map_or("–".into(), |p| {
                                format!("{}{}", fmt_axis(i, p[i]), if i < 3 { "" } else { "°" })
                            });
                            let doubtful = fresh && core.obs.doubtful[i];
                            let color = match (fresh, doubtful) {
                                (false, _) => MUTED,
                                (_, true) => AMBER,
                                _ => TEXT,
                            };
                            let shown = ui.label(RichText::new(text).size(20.0).monospace().color(color));
                            if doubtful {
                                let reads = core.obs.raw.split(" | ").nth(i).unwrap_or("").to_owned();
                                shown.on_hover_text(format!(
                                    "Not sure of this number: the stream reads “{reads}” and it has not settled. If \
                                     it stays like this, teach the digits in Setup."
                                ));
                            }
                        });
                        if i == 2 {
                            ui.end_row();
                        }
                    }
                });
                if core.obs.held > 0 && now - core.obs.held_at < 3.0 {
                    ui.colored_label(AMBER, "Ignored a reading that jumped further than the robot can move.")
                        .on_hover_text(format!(
                            "{} readings held back so far. A jump that is read three times in a row is believed.",
                            core.obs.held
                        ));
                }
                if let Some(n) = core.near_limit.filter(|_| pose.is_some()) {
                    let color = if n.margin < core.settings.limit_margin { RED } else { AMBER };
                    ui.colored_label(color, format!("Joint limit: {}", n.text()));
                }
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    for (t, name) in [
                        (Tab::Move, "Move"),
                        (Tab::Map, "Map"),
                        (Tab::Stream, "Stream"),
                        (Tab::Setup, "Setup"),
                        (Tab::Log, "Log"),
                        (Tab::Controller, "Controller"),
                    ] {
                        ui.selectable_value(&mut self.tab, t, RichText::new(name).size(15.0));
                    }
                });
                ui.separator();
                egui::ScrollArea::vertical().id_salt(self.tab as u8).auto_shrink(false).show(ui, |ui| match self.tab {
                    Tab::Move => self.move_tab(ui, core, target),
                    Tab::Map => self.map_tab(ui, core),
                    Tab::Stream => self.stream_tab(ui, core),
                    Tab::Setup => self.setup_tab(ui, core),
                    Tab::Log => self.log_tab(ui, core),
                    Tab::Controller => {}
                });
            });
        egui::CentralPanel::default().frame(egui::Frame::new().fill(BG)).show(ui, |ui| {
            let frame = core.capture.as_ref().and_then(Capture::frame).filter(|_| self.tab == Tab::Setup);
            match frame {
                Some(f) => self.region_picker(ui, core, &f),
                None => {
                    let picture = core.capture.as_ref().and_then(Capture::frame);
                    self.viewport(ui, core, pose, picture)
                }
            }
        });
    }

    fn save_if_changed(&mut self, now: f64) {
        let Some(dir) = self.dir.clone().filter(|_| now >= self.save_at) else { return };
        self.save_at = now + 2.0;
        let mut errors = Vec::new();
        if self.cfg != self.saved {
            match self.cfg.save(&dir) {
                Ok(()) => self.saved = self.cfg.clone(),
                Err(e) => errors.push(format!("Could not save the settings: {e:#}")),
            }
        }
        if let Err(e) = self.bank.lock().unwrap().save() {
            errors.push(format!("Could not save the learned digits: {e:#}"));
        }
        if !errors.is_empty() {
            self.save_at = now + 30.0;
            errors.into_iter().for_each(|e| self.core.lock().unwrap().log(Level::Bad, e));
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        self.collect_ollama_check();
        let now = clock();
        let dt = (now - self.last_t).clamp(0.0, 0.1);
        self.last_t = now;
        let shared = self.core.clone();
        let mut core = shared.lock().unwrap();
        self.panel_cam = core.panel_camera;
        if let Ok(mut w) = self.mcp_waypoints.try_lock()
            && *w != self.cfg.waypoints
        {
            w.clone_from(&self.cfg.waypoints);
        }

        if SHOW_ASKED.swap(false, std::sync::atomic::Ordering::Relaxed) {
            let ctx = ui.ctx();
            ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
            ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
            ctx.send_viewport_cmd(egui::ViewportCommand::RequestUserAttention(egui::UserAttentionType::Informational));
            core.log(Level::Info, "R08 Twin was opened again: this is the copy that is open.");
        }

        if let Some(t) = core.capture.as_ref().and_then(Capture::take_token) {
            self.cfg.capture_token = Some(t);
        }
        let pose = core.obs.pose;
        if let Some(p) = pose.filter(|_| core.obs.seq != self.trail_seq) {
            self.trail_seq = core.obs.seq;
            self.trail.push(k::world_to_base([p[0], p[1], p[2]]));
            let extra = self.trail.len().saturating_sub(260);
            self.trail.drain(..extra);
        }
        let mut moving = self.animate(core.live.as_ref(), dt);
        moving |= self.cloth.update(self.q_vis[1], dt);
        if self.sheet.1 != self.cloth.version {
            self.sheet = (Arc::new(self.cloth.vertices()), self.cloth.version);
        }
        if self.follow {
            let off = k::forward(&self.q_vis).tip - self.camera.target;
            self.camera.target += off * (1.0 - (-dt * 3.0).exp());
            moving |= off.norm() > 0.005;
        }
        moving |= self.apply_pad(&core, dt);
        moving |= self.advance_preview(dt);
        self.watch_moves(&mut core, now);
        // A hidden window is not drawn. What was asked for meanwhile must not happen once it is shown again.
        let recent = |asked: Option<f64>| asked.is_some_and(|t| clock() - t < PAD_ASK_KEEP);
        if recent(core.pad.clear.take()) && !core.guide.active() {
            self.fields = Default::default();
            self.pad_target = [None; 6];
        }
        self.run_tick(&mut core);
        let target = self.target(pose);
        self.update_ghost(pose, &target);
        self.update_paths(&ui.ctx().clone(), &core, pose);
        // While a move runs, its path is its plan, from where the robot was when it was made.
        self.move_path = core
            .guide
            .planned()
            .map(|(from, presses)| crate::planner::tip_path(&from, presses, core.guide.panel.level).0);
        match core.pad.go.take() {
            Some(t) if recent(Some(t)) => {
                if let Ok(t) = &target {
                    self.hold_target(t);
                }
                core.pad_go(&target, clock());
            }
            Some(_) => core.log(Level::Warn, "Controller: move not started, because this window was hidden."),
            None => {}
        }

        // Before anything is drawn, so that a focused button does not take the key as a click as well.
        if core.guide.active() && !ui.ctx().egui_wants_keyboard_input() {
            let (none, ctx) = (egui::Modifiers::NONE, ui.ctx());
            if !ctx.any_popup_open() && ui.input_mut(|i| i.consume_key(none, egui::Key::Escape)) {
                core.abort();
            } else if ui.input_mut(|i| i.consume_key(none, egui::Key::Space)) {
                core.toggle_pause();
            }
        }

        // Ctrl + and Ctrl − change the size by themselves; keep what they set for the next start.
        let zoom = ui.ctx().zoom_factor();
        if (zoom - self.cfg.settings.ui_scale).abs() > 1e-3 {
            self.cfg.settings.ui_scale = zoom;
        }
        chrome::resize_edges(ui.ctx());
        self.window_bar(ui, &mut core);
        if self.settings_open && self.setup_wizard.is_none() {
            self.settings_window(ui, &mut core);
        }
        if self.setup_wizard.is_some() {
            self.setup_wizard_ui(ui);
        } else if self.tab == Tab::Controller {
            self.controller_page(ui, &mut core);
        } else {
            self.main_page(ui, &mut core, pose, &target, now);
        }

        self.keys_help(ui.ctx());
        self.focus_ring(ui.ctx());
        self.undo_keys(ui.ctx(), &mut core, now);
        self.collect_arm(&mut core);
        self.relens(&mut core);
        self.tour_tick(&mut core);
        core.whole_picture = self.touring()
            || self.tab == Tab::Setup
            || self.cfg.camera_view
            || self.ai_waits.is_some() && self.cfg.settings.ai_look
            || self.want_look;
        if let Some(gap) = core.measured_gap.take() {
            self.cfg.settings.press_gap = gap;
        }
        core.window_focused = ui.ctx().input(|i| i.viewport().focused.unwrap_or(true));
        core.settings = self.cfg.settings.clone();
        core.listen(self.cfg.settings.bridge_port, now);
        core.set_pad_config(&self.cfg.pad);
        self.cfg.level = core.guide.panel.level;
        drop(core);
        self.save_if_changed(now);
        let (s, ctx) = (&self.cfg.settings, ui.ctx().clone());
        self.updater.tick(now, s.check_updates, s.auto_update, move || ctx.request_repaint());
        let preview_visible = self.tab == Tab::Setup || self.cfg.camera_view;
        let repaint_after = if moving {
            Duration::ZERO
        } else if preview_visible {
            Duration::from_secs_f64(1.0 / self.cfg.settings.camera_fps.clamp(1.0, 30.0))
        } else {
            Duration::from_millis(150)
        };
        ui.ctx().request_repaint_after(repaint_after);
    }

    fn on_exit(&mut self, _: Option<&eframe::glow::Context>) {
        let mut core = self.core.lock().unwrap();
        core.cancel_camera_reset_sequence();
        core.stop_job();
        core.close_losses(clock());
        drop(core);
        self.save_at = 0.0;
        self.save_if_changed(clock());
        ai::shut_down();
    }
}

fn primary(text: &str) -> egui::Button<'_> {
    egui::Button::new(RichText::new(text).strong().color(Color32::from_rgb(0x17, 0x19, 0x1d))).fill(YELLOW)
}

/// Without the signs that Discord shows as bold, underlined and code.
fn plain(text: &str) -> String {
    text.replace("**", "").replace("__", "").replace('`', "")
}

/// A Unix time as a date and time in UTC.
fn date(unix: u64) -> String {
    // Days to a civil date, after Howard Hinnant's algorithm.
    let (days, secs) = ((unix / 86_400) as i64, unix % 86_400);
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!("{y}-{m:02}-{d:02} {:02}:{:02} UTC", secs / 3600, secs / 60 % 60)
}

/// How long ago a Unix time in milliseconds was.
fn ago(ms: u64) -> String {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_millis() as u64);
    match now.saturating_sub(ms) / 60_000 {
        0 => "just now".into(),
        m @ 1..60 => format!("{m} min ago"),
        m @ 60..1440 => format!("{} h ago", m / 60),
        m => format!("{} days ago", m / 1440),
    }
}

fn card(ui: &mut Ui, title: &str, body: impl FnOnce(&mut Ui)) {
    egui::Frame::new()
        .fill(CARD)
        .stroke(Stroke::new(1.0, LINE))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(10)
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.label(RichText::new(title).strong());
            ui.add_space(2.0);
            body(ui);
        });
    ui.add_space(8.0);
}

/// How alike the view now is to the one the base was marked in, when it looks different.
fn base_marked_elsewhere(cam: &camera::Camera, view: &[u8]) -> Option<f64> {
    marked_elsewhere(cam.base.is_some(), &cam.base_thumb, view)
}

/// Likewise for the plate's corners.
fn plate_marked_elsewhere(cam: &camera::Camera, view: &[u8]) -> Option<f64> {
    marked_elsewhere(cam.plate.is_some(), &cam.plate_thumb, view)
}

fn marked_elsewhere(marked: bool, thumb: &[u8], view: &[u8]) -> Option<f64> {
    if !marked {
        return None;
    }
    if camera::same_view(thumb, view) {
        None
    } else {
        Some(if thumb.is_empty() || view.is_empty() { -1.0 } else { camera::alike(thumb, view) })
    }
}

/// Say that marks are ignored until they are captured in the current view.
fn tell_marks_elsewhere(core: &mut Core, name: &str, base: Option<f64>, plate: Option<f64>) {
    for (what, alike) in [("base", base), ("plate", plate)] {
        if let Some(alike) = alike {
            let view = if alike < 0.0 {
                "the saved view is unavailable".to_owned()
            } else {
                format!("{:.0}% alike", alike * 100.0)
            };
            core.log(
                Level::Warn,
                format!(
                    "Camera “{name}”: the {what} was marked in a different view ({view}) and is not used for this fit. \
                 Mark it again in the current view to use it."
                ),
            );
        }
    }
}

/// If the camera shows another view than before, forget what was worked out and clicked in the old one, and say so; and
/// say which marks of the base and plate belong to another view.
fn check_view(core: &mut Core, cam: &mut camera::Camera, view: &[u8]) {
    let (base, plate) = (base_marked_elsewhere(cam, view), plate_marked_elsewhere(cam, view));
    if invalidate_fit_if_view_changed(cam, view) {
        core.log(
            Level::Warn,
            format!(
                "Camera “{}”: its view changed, so its old fit and the points in the old view were dropped.",
                cam.name
            ),
        );
    }
    tell_marks_elsewhere(core, &cam.name, base, plate);
}

/// What was clicked and marked by hand for a camera.
struct Marks {
    points: Vec<camera::Point>,
    base: Option<Vec<[f64; 2]>>,
    plate: Option<[[f64; 2]; 4]>,
}

/// The camera's clicks and marks that were made in the view these pictures show. The others are left out, and the Log
/// says which.
fn marks_of_view(core: &mut Core, cam: &camera::Camera, pics: &[camera::ArmPicture]) -> Marks {
    let same = |thumb: &[u8]| !thumb.is_empty() && camera::view_likeness(pics, thumb) >= camera::SAME_VIEW;
    let marks = Marks {
        points: if same(&cam.thumb) { cam.points.clone() } else { Vec::new() },
        base: cam.base.clone().filter(|_| same(&cam.base_thumb)),
        plate: cam.plate.filter(|_| same(&cam.plate_thumb)),
    };
    let left_out = [
        ("clicked points", marks.points.len() < cam.points.len()),
        ("base marks", marks.base.is_none() && cam.base.is_some()),
        ("plate marks", marks.plate.is_none() && cam.plate.is_some()),
    ];
    let left_out: Vec<&str> = left_out.into_iter().filter(|l| l.1).map(|l| l.0).collect();
    if !left_out.is_empty() {
        core.log(
            Level::Warn,
            format!(
                "Camera “{}”: not using its {}, made in a different view than these pictures show; mark them again in \
                 this view to use them.",
                cam.name,
                left_out.join(", ")
            ),
        );
    }
    marks
}

/// Link camera `i` to the panel's camera number `n`, which belongs to one camera: any other gives it up.
fn link_number(cameras: &mut [camera::Camera], i: usize, n: Option<u32>) {
    for c in cameras.iter_mut().filter(|c| n.is_some() && c.number == n) {
        c.number = None;
    }
    cameras[i].number = n;
}

fn invalidate_fit_if_view_changed(cam: &mut camera::Camera, view: &[u8]) -> bool {
    let changed = !cam.thumb.is_empty() && !view.is_empty() && camera::alike(&cam.thumb, view) < camera::SAME_VIEW;
    if changed {
        cam.fit = None;
        cam.points.clear();
        cam.fov = None;
        cam.thumb = view.to_vec();
    }
    changed
}

/// The colours of what the camera works out and of what was marked by hand, on a picture: pink and green, or orange
/// and blue (Okabe and Ito's) that colour-blind eyes tell apart.
fn marks_colors(safe: bool) -> (Color32, Color32) {
    if safe {
        (Color32::from_rgb(0xe6, 0x9f, 0x00), Color32::from_rgb(0x56, 0xb4, 0xe9))
    } else {
        (Color32::from_rgb(0xff, 0x60, 0xd0), GREEN)
    }
}

/// The state's mark in the window bar: a shape for each colour, so that it does not rest on telling colours apart.
/// Green a tick, yellow a dot, amber a pause, red a warning triangle, blue a padlock, grey an empty ring.
fn state_mark(p: &egui::Painter, c: egui::Pos2, color: Color32) {
    let dark = Stroke::new(1.6, Color32::from_black_alpha(200));
    let r = 6.0;
    if color == GREEN {
        p.circle_filled(c, r, color);
        p.line_segment([c + vec2(-3.0, 0.0), c + vec2(-0.8, 2.4)], dark);
        p.line_segment([c + vec2(-0.8, 2.4), c + vec2(3.2, -2.6)], dark);
    } else if color == RED {
        let pts = vec![c + vec2(0.0, -r - 0.5), c + vec2(r + 0.5, r - 0.5), c + vec2(-r - 0.5, r - 0.5)];
        p.add(egui::Shape::convex_polygon(pts, color, Stroke::NONE));
        p.line_segment([c + vec2(0.0, -2.6), c + vec2(0.0, 1.6)], dark);
        p.circle_filled(c + vec2(0.0, 3.4), 0.9, dark.color);
    } else if color == AMBER {
        p.rect_filled(egui::Rect::from_center_size(c, vec2(2.0 * r - 1.0, 2.0 * r - 1.0)), 2.0, color);
        p.line_segment([c + vec2(-1.8, -2.8), c + vec2(-1.8, 2.8)], dark);
        p.line_segment([c + vec2(1.8, -2.8), c + vec2(1.8, 2.8)], dark);
    } else if color == BLUE {
        p.circle_stroke(c + vec2(0.0, -2.2), 3.2, Stroke::new(1.6, color));
        p.rect_filled(egui::Rect::from_center_size(c + vec2(0.0, 2.2), vec2(10.0, 7.6)), 1.5, color);
        p.line_segment([c + vec2(0.0, 1.0), c + vec2(0.0, 3.6)], dark);
    } else if color == MUTED {
        p.circle_stroke(c, r - 1.0, Stroke::new(1.6, color));
    } else {
        p.circle_filled(c, r - 1.0, color);
        p.circle_stroke(c, r - 1.0, Stroke::new(1.0, Color32::from_black_alpha(90)));
    }
}

/// A small button showing a symbol, named for screen readers and on hover by what it does.
fn icon_button(ui: &mut Ui, symbol: &str, name: &str) -> egui::Response {
    icon_button_enabled(ui, true, symbol, name)
}

fn icon_button_enabled(ui: &mut Ui, enabled: bool, symbol: &str, name: &str) -> egui::Response {
    let resp = ui.add_enabled(enabled, egui::Button::new(symbol).small());
    chrome::named(&resp, name);
    resp.on_hover_text(name)
}

/// A size for text and controls that keeps the window usable.
fn ui_scale(f: f32) -> f32 {
    if f.is_finite() { f.clamp(0.5, 2.5) } else { 1.0 }
}

fn style(ctx: &egui::Context) {
    ctx.set_theme(egui::Theme::Dark);
    let mut v = egui::Visuals::dark();
    v.panel_fill = PANEL;
    v.override_text_color = Some(TEXT);
    v.extreme_bg_color = BG;
    v.selection.bg_fill = Color32::from_rgb(0x5c, 0x4a, 0x12);
    v.selection.stroke = Stroke::new(1.0, YELLOW);
    ctx.set_visuals(v);
}

/// Open the window and run until it is closed.
/// Held while this copy runs, so that a second copy can tell.
static RUNNING: std::sync::OnceLock<std::fs::File> = std::sync::OnceLock::new();
/// Set when the user opens a second copy anyway.
const SECOND_COPY: &str = "R08_TWIN_SECOND_COPY";

pub fn run(opts: Options) -> anyhow::Result<()> {
    // Only one copy can talk to the Discord plugin, and two would save over each other's settings. Copies from before
    // the lock do not hold it, so look for them too.
    let running = hold_running(&opts.config_dir);
    let already_open = matches!(running, Err(true)) || other_copy_running();
    let holds_lock = running.is_ok();
    if let Ok(file) = running {
        let _ = RUNNING.set(file);
    }
    if already_open && std::env::var_os(SECOND_COPY).is_none() {
        // The open copy comes forward by itself; older ones, and copies with other settings, do not listen.
        if !holds_lock && ask_open_copy_to_show(&opts.config_dir) {
            return Ok(());
        }
        if already_open_window()? {
            // Open anyway: a new process, as a window cannot be opened twice in one.
            let exe = std::env::current_exe()?;
            std::process::Command::new(exe).args(std::env::args_os().skip(1)).env(SECOND_COPY, "1").spawn()?;
        }
        return Ok(());
    }
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("R08 Twin")
            .with_app_id(desktop::APP_ID)
            .with_icon(desktop::icon())
            .with_inner_size([1360.0, 860.0])
            .with_min_inner_size([900.0, 560.0])
            // The app draws its own window bar, with ABORT always in reach.
            .with_decorations(false),
        renderer: eframe::Renderer::Glow,
        depth_buffer: 24,
        multisampling: 4,
        ..Default::default()
    };
    eframe::run_native(
        "r08-twin",
        native,
        Box::new(move |cc| {
            if holds_lock {
                let _ = listen_for_show(&opts.config_dir, cc.egui_ctx.clone());
            }
            Ok(Box::new(App::new(cc, opts)?))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))
}

/// Only a small window saying that the app is already open. True if the user wants a second copy anyway.
fn already_open_window() -> anyhow::Result<bool> {
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("R08 Twin is already open")
            .with_app_id(desktop::APP_ID)
            .with_icon(desktop::icon())
            .with_inner_size([600.0, 215.0])
            .with_resizable(false)
            .with_always_on_top(),
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    let anyway = Arc::new(std::sync::atomic::AtomicBool::new(false));
    let chosen = anyway.clone();
    eframe::run_native(
        "r08-twin-already-open",
        native,
        Box::new(move |cc| {
            style(&cc.egui_ctx);
            Ok(Box::new(AlreadyOpen { anyway: chosen }))
        }),
    )
    .map_err(|e| anyhow::anyhow!("{e}"))?;
    Ok(anyway.load(std::sync::atomic::Ordering::Relaxed))
}

struct AlreadyOpen {
    anyway: Arc<std::sync::atomic::AtomicBool>,
}

impl eframe::App for AlreadyOpen {
    fn ui(&mut self, ui: &mut Ui, _: &mut eframe::Frame) {
        egui::CentralPanel::default().show(ui, |ui| {
            ui.add_space(6.0);
            ui.label(RichText::new("R08 Twin is already open").size(26.0).strong().color(AMBER));
            ui.add_space(10.0);
            ui.label(
                RichText::new(
                    "Another copy of the app is running. Only one copy can reach the Discord plugin, and both would \
                     save over each other's settings. Use the copy that is open, or close it first.",
                )
                .size(16.0),
            );
            ui.add_space(18.0);
            ui.horizontal(|ui| {
                let close = egui::Button::new(RichText::new("Close").size(17.0)).min_size(egui::vec2(140.0, 36.0));
                if ui.add(close).clicked() {
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                }
                let anyway =
                    egui::Button::new(RichText::new("Open anyway").size(15.0)).min_size(egui::vec2(140.0, 36.0));
                if ui.add(anyway).on_hover_text("Opens a second copy, which cannot reach the Discord plugin").clicked()
                {
                    self.anyway.store(true, std::sync::atomic::Ordering::Relaxed);
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
        });
    }
}

pub fn default_options() -> Options {
    Options { config_dir: config::dir(), ..Default::default() }
}

/// A new folder for the pictures a camera is calibrated from: in the cache, by the time and the camera's name.
/// Points round a ring about `axis` through `c`, `r` across, closed.
fn ring_points(c: &V3, axis: &V3, r: f64) -> Vec<V3> {
    let (u, v) = ring_frame(axis);
    (0..=48).map(|k| k as f64 / 48.0 * std::f64::consts::TAU).map(|t| c + (u * t.cos() + v * t.sin()) * r).collect()
}

/// Two directions square to `axis` and to each other, the second `axis` × the first, so that the angle from the first
/// to the second turns the way the joint does.
fn ring_frame(axis: &V3) -> (V3, V3) {
    let other = if axis.z.abs() < 0.9 { V3::z() } else { V3::x() };
    let u = axis.cross(&other).normalize();
    (u, axis.cross(&u))
}

/// Where round a ring about `axis` through `c` the pixel (`x`, `y`) is, radians; `None` when it is seen edge on.
fn ring_round(view: &model::View, x: f64, y: f64, c: &V3, axis: &V3) -> Option<f64> {
    let (_, d) = view.ray(x, y);
    if d.dot(axis).abs() < 0.15 {
        return None;
    }
    let p = view.on_plane(x, y, c, axis)? - c;
    let (u, v) = ring_frame(axis);
    Some(p.dot(&v).atan2(p.dot(&u)))
}

/// How far the point `p` is from the segment `a`–`b`, pixels.
fn point_to_segment(p: [f64; 2], a: [f32; 2], b: [f32; 2]) -> f64 {
    let (a, b) = ([a[0] as f64, a[1] as f64], [b[0] as f64, b[1] as f64]);
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
}

fn saved_pictures_dir(name: &str) -> std::path::PathBuf {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    update::cache_dir().join("calibration").join(format!("{secs}-{}", folder_name(name)))
}

/// A camera's name as it is in its pictures' folders.
fn folder_name(name: &str) -> String {
    name.chars().map(|c| if c.is_alphanumeric() { c } else { '-' }).collect()
}

/// The folders of pictures saved for camera `name`, newest first.
fn saved_pictures_of(name: &str) -> Vec<std::path::PathBuf> {
    let end = format!("-{}", folder_name(name));
    let Ok(entries) = std::fs::read_dir(update::cache_dir().join("calibration")) else { return vec![] };
    let mut all: Vec<std::path::PathBuf> = entries
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            p.file_name()
                .and_then(|n| n.to_str())
                .and_then(|n| n.strip_suffix(&end))
                .is_some_and(|secs| !secs.is_empty() && secs.bytes().all(|b| b.is_ascii_digit()))
        })
        .collect();
    all.sort();
    all.reverse();
    all
}

/// Enough pictures of the arm in view `view`: `here`, this run's, or else the newest saved in `saved`, that look more like
/// it than like any of the `others`' views.
fn earlier_pictures(
    here: Vec<camera::ArmPicture>,
    saved: &[std::path::PathBuf],
    aspect: f64,
    view: &[u8],
    others: &[Vec<u8>],
) -> Option<EarlierPictures> {
    let own = |pics: &[camera::ArmPicture]| {
        let like = camera::best_view_likeness(pics, view);
        pics.len() >= camera::AUTO_PICTURES
            && like >= camera::SAME_VIEW
            && others.iter().all(|o| camera::best_view_likeness(pics, o) < like)
    };
    if own(&here) {
        return Some((here, None));
    }
    saved.iter().find_map(|dir| {
        let (pics, shape, _) = camera::load_pictures(dir).ok()?;
        ((shape - aspect).abs() < 0.01 && own(&pics)).then(|| (pics, Some(dir.clone())))
    })
}

/// Keep only the newest few calibrations' pictures.
fn forget_old_pictures(dir: Option<&std::path::Path>) {
    const KEEP: usize = 5;
    let Some(Ok(entries)) = dir.map(std::fs::read_dir) else { return };
    let mut all: Vec<std::path::PathBuf> = entries.flatten().map(|e| e.path()).filter(|p| p.is_dir()).collect();
    // Named by the time, so newest last.
    all.sort();
    for old in all.iter().rev().skip(KEEP) {
        let _ = std::fs::remove_dir_all(old);
    }
}

/// Where the robot was seen past the model's limits, newest first.
fn beyond_list(ui: &mut Ui, core: &Core) {
    let b = &core.beyond;
    let title = format!("Seen past the model's limits ({})", b.lines.len() + b.now.is_some() as usize);
    egui::CollapsingHeader::new(title).id_salt("beyond").show(ui, |ui| {
        let file = core
            .refusal_file
            .as_ref()
            .and_then(|p| p.parent())
            .map_or("Not kept after the app closes: the settings' folder is not usable.".to_owned(), |d| {
                format!("Each time is also kept in {}", d.join(crate::beyond::FILE).display())
            });
        ui.label(
            RichText::new(format!(
                "A joint past the limits this model has for the controller, or the tip outside the box it is taken \
                 to keep it in. The twin follows the robot there. Each time, the furthest place is kept, to put the \
                 limits right. {file}"
            ))
            .color(MUTED)
            .size(12.0),
        );
        if let Some(e) = &b.now {
            ui.colored_label(AMBER, format!("Past them now. Furthest so far: {}", e.what));
        }
        if b.lines.is_empty() && b.now.is_none() {
            ui.label(RichText::new("Not seen past them.").color(MUTED));
        }
        for line in b.lines.iter().rev() {
            ui.label(RichText::new(line).size(12.0));
        }
    });
}

#[cfg(test)]
mod tests {
    use super::V3;

    #[test]
    fn a_plate_corner_click_uses_nearest_corner_in_image_pixels() {
        let plate = [[0.3, 0.11], [0.5, 0.35], [0.9, 0.9], [0.1, 0.9]];
        assert_eq!(super::closest_plate_corner([0.5, 0.1], &plate, 2.0), 1);
    }

    #[test]
    fn a_changed_camera_view_drops_its_old_fit_and_clicks() {
        let thumb: Vec<u8> = (0..32 * 18).map(|i| (i % 251) as u8).collect();
        let other: Vec<u8> = (0..32 * 18).map(|i| ((i * 73) % 251) as u8).collect();
        let mut cam = crate::camera::Camera {
            thumb,
            fov: Some(20.0),
            fit: Some(crate::camera::Fit {
                turn: [0.0; 3],
                at: [1.0; 3],
                focal: 100.0,
                bend: 0.0,
                misses: vec![],
                rms: 0.0,
                version: 5,
                arm: Some(0.6),
                plate: None,
            }),
            points: vec![
                crate::camera::Point { tip: [1.0; 3], at: [0.5; 2], mark: crate::camera::Mark::Tip, q: None },
                crate::camera::Point { tip: [1.0; 3], at: [0.4; 2], mark: crate::camera::Mark::Plate, q: None },
            ],
            ..Default::default()
        };

        assert!(super::invalidate_fit_if_view_changed(&mut cam, &other));
        assert!(cam.fit.is_none());
        assert!(cam.points.is_empty(), "image coordinates from the old view cannot be reused");
        assert!(cam.fov.is_none());
        assert_eq!(cam.thumb, other);

        assert!(!super::invalidate_fit_if_view_changed(&mut cam, &other));
    }

    #[test]
    fn earlier_pictures_are_found_wherever_the_arm_stands_in_them() {
        use crate::{camera, reader::Frame};
        // A view (`seed`) with a large yellow arm across it, `at` so far from the left.
        let (w, h) = (640, 360);
        let frame = |seed: usize, at: usize| {
            let bgra = (0..w * h).flat_map(|i| {
                let (x, y) = (i % w, i / w);
                if (at..at + 130).contains(&x) && y < 300 {
                    return [24, 186, 222, 255];
                }
                let v = (((x / 80 + 1) * (y / 60 + 3) * seed) % 11 * 12) as u8;
                [v, v, v, 255]
            });
            Frame { w, h, bgra: bgra.collect() }
        };
        let pictures = |seed: usize| -> Vec<camera::ArmPicture> {
            (0..6)
                .map(|i| camera::ArmPicture::new(&frame(seed, i * 90), [0.1 * i as f64; 6]).expect("an arm"))
                .collect()
        };
        let (view, other) = (camera::thumb(&frame(7, 455)), camera::thumb(&frame(5, 200)));
        let here = pictures(7);
        assert!(camera::view_likeness(&here, &view) < camera::SAME_VIEW, "the arm makes them differ on average");
        let find = |pics: Vec<camera::ArmPicture>| {
            super::earlier_pictures(pics, &[], 4.0 / 3.0, &view, std::slice::from_ref(&other))
        };
        assert!(find(here.clone()).is_some_and(|(p, dir)| p.len() == 6 && dir.is_none()));
        assert!(find(here[1..].to_vec()).is_none(), "too few");
        assert!(find(pictures(5)).is_none(), "another view");
    }

    #[test]
    fn a_panel_number_belongs_to_one_camera() {
        let camera = |number| crate::camera::Camera { number, ..Default::default() };
        let mut cams = vec![camera(Some(1)), camera(None), camera(None)];
        super::link_number(&mut cams, 1, Some(1));
        assert_eq!(cams.iter().map(|c| c.number).collect::<Vec<_>>(), [None, Some(1), None]);
        super::link_number(&mut cams, 1, None);
        assert!(cams.iter().all(|c| c.number.is_none()));
    }

    #[test]
    fn only_clicks_and_marks_of_the_pictures_view_are_used() {
        // A yellow arm on a background that tells one view from another.
        let frame = |seed: usize| crate::reader::Frame {
            w: 640,
            h: 360,
            bgra: (0..640 * 360)
                .flat_map(|i| {
                    let (x, y) = (i % 640, i / 640);
                    let g = ((x / 40 * seed + y / 40 * 3) * 37 % 100) as u8;
                    if (300..340).contains(&x) && (60..300).contains(&y) { [20, 190, 230, 255] } else { [g, g, g, 255] }
                })
                .collect(),
        };
        let pics = vec![crate::camera::ArmPicture::new(&frame(7), [0.0; 6]).expect("an arm")];
        let (here, elsewhere) = (crate::camera::thumb(&frame(7)), crate::camera::thumb(&frame(5)));
        let cam = crate::camera::Camera {
            thumb: here.clone(),
            points: vec![crate::camera::Point { tip: [1.0; 3], at: [0.5; 2], mark: crate::camera::Mark::Tip, q: None }],
            base: Some(vec![[0.1, 0.1]; 5]),
            base_thumb: elsewhere,
            plate: Some([[0.1, 0.1], [0.8, 0.1], [0.8, 0.8], [0.1, 0.8]]),
            plate_thumb: here,
            ..Default::default()
        };
        let mut core = crate::core::Core::new(Default::default(), 3);
        let marks = super::marks_of_view(&mut core, &cam, &pics);
        assert!(marks.points.len() == 1 && marks.base.is_none() && marks.plate.is_some());
        let said = &core.log.back().expect("it says what was left out").text;
        assert!(said.contains("base marks") && !said.contains("plate marks") && !said.contains("clicked"), "{said}");
    }

    #[test]
    fn base_and_plate_marks_are_kept_but_flagged_when_the_camera_view_changes() {
        let thumb: Vec<u8> = (0..32 * 18).map(|i| (i % 251) as u8).collect();
        let other: Vec<u8> = (0..32 * 18).map(|i| ((i * 73) % 251) as u8).collect();
        let corners = [[0.1, 0.1], [0.8, 0.1], [0.8, 0.8], [0.1, 0.8]];
        let mut cam = crate::camera::Camera {
            thumb: other.clone(),
            base: Some(vec![[0.1, 0.1]; 5]),
            base_thumb: thumb.clone(),
            plate: Some(corners),
            plate_thumb: thumb.clone(),
            ..Default::default()
        };

        assert!(
            super::base_marked_elsewhere(&cam, &other).is_some_and(|a| (0.0..crate::camera::SAME_VIEW).contains(&a))
        );
        assert!(super::plate_marked_elsewhere(&cam, &other).is_some());
        assert!(super::base_marked_elsewhere(&cam, &thumb).is_none());
        assert!(super::invalidate_fit_if_view_changed(&mut cam, &thumb));
        assert_eq!(cam.base, Some(vec![[0.1, 0.1]; 5]));
        assert_eq!(cam.base_thumb, thumb);
        assert_eq!(cam.plate, Some(corners));

        cam.base_thumb.clear();
        assert!(super::base_marked_elsewhere(&cam, &other).is_some_and(|a| a < 0.0), "unknown view is not trusted");
    }

    #[test]
    fn older_camera_settings_without_a_base_view_still_load() {
        let camera = crate::camera::Camera {
            base: Some(vec![[0.1, 0.1]; 5]),
            plate: Some([[0.1, 0.1], [0.9, 0.1], [0.9, 0.9], [0.1, 0.9]]),
            ..Default::default()
        };
        let mut saved = serde_json::to_value(camera).unwrap();
        saved.as_object_mut().unwrap().remove("base_thumb");
        saved.as_object_mut().unwrap().remove("plate");
        saved.as_object_mut().unwrap().remove("plate_thumb");

        let camera: crate::camera::Camera = serde_json::from_value(saved).unwrap();
        assert!(camera.base.is_some());
        assert!(camera.base_thumb.is_empty());
        assert!(camera.plate.is_none());
        assert!(camera.plate_thumb.is_empty());
    }

    #[test]
    fn corners_placed_in_any_order_go_along_the_base() {
        let (a, b, c, d) = ([0.1, 0.1], [0.5, 0.12], [0.55, 0.4], [0.08, 0.35]);
        let corners = super::ordered_corners(&[c, a, d, b]).expect("four");
        // Each corner is next to its neighbours round the base, never across it.
        let k = corners.iter().position(|p| *p == a).expect("there");
        let (next, prev) = (corners[(k + 1) % 4], corners[(k + 3) % 4]);
        assert!((next == b && prev == d) || (next == d && prev == b), "{corners:?}");
        assert_eq!(corners[(k + 2) % 4], c);
        // Two are ordered left to right; three are ordered around the perimeter.
        assert_eq!(super::ordered_corners(&[c, d, b]).expect("three"), vec![b, c, d]);
        assert_eq!(super::ordered_corners(&[b, a]).expect("two"), vec![a, b]);
        assert!(super::ordered_corners(&[a]).is_none());
        assert!(super::ordered_corners(&[a, a, c]).is_none());
    }

    #[test]
    fn a_traced_outline_keeps_its_order_and_must_enclose_area() {
        let outline = [[0.1, 0.1], [0.5, 0.1], [0.6, 0.3], [0.4, 0.5], [0.1, 0.4], [0.1, 0.1]];
        let ordered = super::ordered_outline(&outline).expect("closed outline");
        assert_eq!(ordered, outline[..5]);
        assert!(super::ordered_outline(&[[0.1, 0.1]; 5]).is_none());
        assert!(super::ordered_outline(&outline[..4]).is_none());
    }

    #[test]
    fn a_plate_mark_must_be_a_convex_four_corner_outline() {
        let rectangle = [[0.1, 0.1], [0.8, 0.1], [0.8, 0.7], [0.1, 0.7]];
        assert_eq!(super::ordered_plate(&rectangle), Some(rectangle));
        assert!(super::ordered_plate(&[rectangle[0], rectangle[2], rectangle[1], rectangle[3]]).is_none());
        assert!(super::ordered_plate(&[rectangle[0], rectangle[1], rectangle[2]]).is_none());
        assert!(super::ordered_plate(&[[f64::NAN, 0.1], rectangle[1], rectangle[2], rectangle[3]]).is_none());
    }

    #[test]
    fn a_ring_turns_the_way_its_joint_does() {
        let view = crate::model::Camera::default().view(800.0, 500.0);
        let q = [0.2, 0.3, -0.2, 0.4, 0.5, 0.1];
        let fk = crate::kinematics::forward(&q);
        // A point turned about joint 2's axis by more of the joint is further round its ring.
        let (c, axis) = (fk.joint_pos[1], fk.joint_axis[1]);
        let tip_at = |q: &[f64; 6]| crate::kinematics::forward(q).tip;
        let round = |p: V3| {
            let [x, y] = view.project(&(c + (p - c) - axis * axis.dot(&(p - c)))).unwrap();
            super::ring_round(&view, x as f64, y as f64, &c, &axis)
        };
        let (a, b) = (round(tip_at(&q)), round(tip_at(&[0.2, 0.35, -0.2, 0.4, 0.5, 0.1])));
        let (a, b) = (a.expect("seen, not edge on"), b.expect("seen, not edge on"));
        assert!((b - a - 0.05).abs() < 1e-3, "{a} → {b}");
        assert!((super::point_to_segment([5.0, 5.0], [0.0, 0.0], [10.0, 0.0]) - 5.0).abs() < 1e-9);
    }

    #[test]
    fn a_second_copy_asks_the_first_to_come_forward() {
        let dir = std::env::temp_dir().join(format!("r08-twin-show-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        assert!(!super::ask_open_copy_to_show(&dir), "nobody listens yet");
        // A socket left behind by a copy that crashed is replaced.
        std::fs::write(super::show_socket(&dir), "").unwrap();
        super::listen_for_show(&dir, eframe::egui::Context::default()).unwrap();
        assert!(super::ask_open_copy_to_show(&dir), "the open copy answers");
        assert!(super::SHOW_ASKED.swap(false, std::sync::atomic::Ordering::Relaxed), "and is told to come forward");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_second_copy_knows_the_first_is_open() {
        let dir = std::env::temp_dir().join(format!("r08-twin-lock-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let first = super::hold_running(&dir).expect("the first copy holds it");
        assert!(matches!(super::hold_running(&dir), Err(true)), "the second copy is told");
        drop(first);
        assert!(super::hold_running(&dir).is_ok(), "free again once the first has gone");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn counts_in_words() {
        assert_eq!(super::counted(&[(2, "waypoint"), (0, "route"), (1, "object")]), "2 waypoints and 1 object");
        assert_eq!(super::counted(&[(1, "stop")]), "1 stop");
        assert_eq!(super::counted(&[(0, "stop")]), "nothing new");
        let routes = [super::Route { name: "test".into(), stops: vec![] }];
        assert_eq!(super::free_route_name(&routes, "test"), "test (2)");
    }

    #[test]
    fn dates() {
        assert_eq!(super::date(0), "1970-01-01 00:00 UTC");
        assert_eq!(super::date(1_796_559_600), "2026-12-06 12:20 UTC");
        assert_eq!(super::date(951_782_400), "2000-02-29 00:00 UTC");
    }
}
