//! Constants and small helpers shared by every module.
//!
//! * [`Pose`] is `[X, Y, Z (inches), Xa, Ya, Za (degrees)]`, exactly what the FANUC panel prints.
//! * The robot-base frame is in metres, +Z up, origin on the J1 axis at the ground.
use serde::{Deserialize, Serialize};
use std::sync::OnceLock;
use std::time::Instant;

pub type Pose = [f64; 6];
/// A partial pose: `None` means "leave this axis alone".
pub type Target = [Option<f64>; 6];

pub const INCH: f64 = 0.0254;
pub const AXES: [&str; 6] = ["X", "Y", "Z", "Xa", "Ya", "Za"];
pub const UNITS: [&str; 6] = ["in", "in", "in", "°", "°", "°"];

/// Panel step sizes, coarse to fine: (inches, degrees).
pub const STEP_LEVELS: [(f64, f64); 6] =
    [(36.0, 90.0), (12.0, 45.0), (5.0, 22.5), (1.0, 2.0), (0.25, 0.5), (0.05, 0.1)];

/// Seconds since the program first asked for the time.
pub fn clock() -> f64 {
    static START: OnceLock<Instant> = OnceLock::new();
    START.get_or_init(Instant::now).elapsed().as_secs_f64()
}

pub fn wrap180(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

/// Signed change from `from` to `to` on one axis, taking the short way round for angles.
pub fn axis_delta(axis: usize, from: f64, to: f64) -> f64 {
    if axis < 3 { to - from } else { wrap180(to - from) }
}

pub fn fmt_axis(axis: usize, v: f64) -> String {
    if axis < 3 { format!("{v:+.1}") } else { format!("{v:+.0}") }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct Settings {
    /// Pose must stay unchanged this long (s) before it is checked.
    pub settle: f64,
    /// Measure the stream's delay and wait accordingly, instead of `motion_wait`.
    pub measure_delay: bool,
    /// Error timeout set by hand: how long the robot may take to start moving after a press (s).
    pub motion_wait: f64,
    /// Plans do not bring a joint closer to its limit than `limit_margin` (degrees).
    pub limit_stop: bool,
    pub limit_margin: f64,
    /// Warn when a joint gets this close to its limit (degrees).
    pub limit_warn: f64,
    pub pos_tol: f64,
    pub ang_tol: f64,
    /// Without the Stream Controller role, "Press for me" and Go first vote for you, after a second press.
    pub vote_on_go: bool,
    /// The same second press when somebody else with the Stream Controller role is in the stream's voice channel.
    pub warn_controllers: bool,
    /// A step press that does not show on the panel text in time is taken as done. The next move shows if it was not.
    pub ignore_step_error: bool,
    /// Does the panel's Step+ make the step bigger?
    pub step_plus_larger: bool,
    pub ocr_fps: f64,
    /// Maximum speed of the drawn arm (deg/s).
    pub viz_deg_s: f64,
    pub pose_smoothing: f64,
    /// Add confident new glyph samples to the digit bank.
    pub self_learn: bool,
    pub show_axes: bool,
    pub show_trail: bool,
    /// The whole window bar in the colour of what the robot and the app are doing.
    pub color_bar: bool,
    /// Show the AI the camera picture.
    pub ai_look: bool,
    pub ai_model: String,
    pub ai_url: String,
    /// Port of the local socket the Equicord plugin connects to.
    pub bridge_port: u16,
    /// Look for a new release at start and every few hours.
    pub check_updates: bool,
    /// Download and install new releases without asking. A package still waits for the password.
    pub auto_update: bool,
    /// AI tools connected through `r08-twin --mcp` may move the robot.
    pub mcp_moves: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            settle: 0.8,
            measure_delay: true,
            motion_wait: 4.0,
            limit_stop: true,
            limit_margin: 5.0,
            limit_warn: 15.0,
            pos_tol: 0.15,
            ang_tol: 1.0,
            ignore_step_error: false,
            vote_on_go: false,
            warn_controllers: true,
            step_plus_larger: true,
            ocr_fps: 15.0,
            viz_deg_s: 25.0,
            pose_smoothing: 0.28,
            self_learn: true,
            show_axes: true,
            show_trail: true,
            color_bar: true,
            ai_look: true,
            ai_model: "qwen2.5:7b-instruct".into(),
            ai_url: "http://127.0.0.1:11434/api/chat".into(),
            bridge_port: 42808,
            check_updates: true,
            auto_update: false,
            mcp_moves: false,
        }
    }
}
