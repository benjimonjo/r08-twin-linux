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

/// Xa, Ya and Za only tell the tool's direction together: a turn on the panel changes the read-out of the others too.
/// So a target that gives some of them keeps the others at what they are at `pose`, rather than at whatever they come to
/// on the way. The read-out keeps Ya within ±90°, so a target beyond that is written the read-out's way, which is the
/// same direction: Xa and Za half a turn round.
pub fn whole_orientation(mut t: Target, pose: Option<&Pose>) -> Target {
    if let Some(p) = pose.filter(|_| t[3..].iter().any(Option::is_some)) {
        for i in 3..6 {
            t[i] = t[i].or(Some(p[i]));
        }
    }
    if let [Some(xa), Some(ya), Some(za)] = t[3..] {
        let ya = wrap180(ya);
        if ya.abs() > 90.0 {
            t[3] = Some(wrap180(xa + 180.0));
            t[4] = Some(180.0f64.copysign(ya) - ya);
            t[5] = Some(wrap180(za + 180.0));
        }
    }
    t
}

/// `p` with its angles written the way nearest to `near`'s. The read-out keeps Ya within ±90°, so a turn that takes Ya
/// past 90° shows as Ya coming back with Xa and Za half a turn round: the same direction, written the other way.
pub fn near_orientation(near: &Pose, mut p: Pose) -> Pose {
    let ya = wrap180(p[4]);
    let other = [wrap180(p[3] + 180.0), 180.0f64.copysign(ya) - ya, wrap180(p[5] + 180.0)];
    let off = |a: &[f64]| (0..3).map(|i| axis_delta(3 + i, near[3 + i], a[i]).abs()).sum::<f64>();
    if off(&other) < off(&p[3..]) {
        p[3..].copy_from_slice(&other);
    }
    p
}

fn rotation(p: &Pose) -> nalgebra::Rotation3<f64> {
    nalgebra::Rotation3::from_euler_angles(p[3].to_radians(), p[4].to_radians(), p[5].to_radians())
}

fn world_axis(axis: usize) -> nalgebra::Vector3<f64> {
    nalgebra::Vector3::ith(axis - 3, 1.0)
}

/// `pose` after a press of `axis` by `by` (inches or degrees). The panel turns the tool about the WORLD's X, Y and Z, not
/// about its own: Za+ only adds to Za, but Xa+ and Ya+ change all three angles unless Ya and Za are 0. With Za near
/// ±180°, Xa+ makes the read-out's Xa go down. The angles come out as the read-out writes them, Ya within ±90°.
pub fn jogged(pose: &Pose, axis: usize, by: f64) -> Pose {
    let mut p = *pose;
    if axis < 3 {
        p[axis] += by;
    } else {
        let turn =
            nalgebra::Rotation3::from_axis_angle(&nalgebra::Unit::new_unchecked(world_axis(axis)), by.to_radians());
        let (xa, ya, za) = (turn * rotation(pose)).euler_angles();
        p[3..].copy_from_slice(&[xa.to_degrees(), ya.to_degrees(), za.to_degrees()]);
    }
    p
}

/// How far the robot went from `from` to `to` along one press axis: inches, or degrees turned about the WORLD axis.
pub fn jog_moved(axis: usize, from: &Pose, to: &Pose) -> f64 {
    if axis < 3 {
        return to[axis] - from[axis];
    }
    (rotation(to) * rotation(from).inverse()).scaled_axis().dot(&world_axis(axis)).to_degrees()
}

/// What is left to go to `target` along each press axis: inches, then the turns about the WORLD's X, Y and Z, in that
/// order, that take the tool's direction to the target's. Angles the target leaves out stay as they are at `pose`.
pub fn to_go(pose: &Pose, target: &Target) -> [Option<f64>; 6] {
    let mut out: [Option<f64>; 6] = std::array::from_fn(|a| target[a].map(|t| axis_delta(a, pose[a], t)));
    if target[3..].iter().any(Option::is_some) {
        let mut want = *pose;
        for a in 3..6 {
            want[a] = target[a].unwrap_or(pose[a]);
        }
        let (x, y, z) = (rotation(&want) * rotation(pose).inverse()).euler_angles();
        out[3] = Some(x.to_degrees());
        out[4] = Some(y.to_degrees());
        out[5] = Some(z.to_degrees());
    }
    out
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
    /// Camera preview refresh and whole-picture stream request rate, capped by the source at 30 FPS.
    pub camera_fps: f64,
    pub ocr_fps: f64,
    /// Maximum speed of the drawn arm (deg/s).
    pub viz_deg_s: f64,
    pub pose_smoothing: f64,
    /// Add confident new glyph samples to the digit bank.
    pub self_learn: bool,
    pub show_axes: bool,
    /// Draw where the robot can reach in the 3D view.
    pub show_reach: bool,
    pub show_trail: bool,
    /// The whole window bar in the colour of what the robot and the app are doing.
    pub color_bar: bool,
    /// Show the AI the camera picture.
    pub ai_look: bool,
    /// Use local AI to find spike tips in camera calibration pictures instead of the normal yellow-arm fit.
    pub camera_ai_calibration: bool,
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
    /// "Press for me" sends the presses of its first plan one after another, each when the robot should be done with
    /// the one before on that axis, without waiting to see it on the stream. Corrections after that go one at a time.
    pub press_ahead: bool,
    /// The least time between two presses that the bot takes both of (s). Measured with [`crate::gap`].
    pub press_gap: f64,
    /// How big text and controls are drawn, 1 being as the desktop sets it. Ctrl + and Ctrl − change it too.
    pub ui_scale: f32,
    /// How opaque the twin is drawn over a camera's picture, 0 to 0.95.
    pub overlay_alpha: f32,
    /// Over a camera's picture: the robot itself, the objects and items, and the base's outline.
    pub overlay_robot: bool,
    pub overlay_objects: bool,
    pub overlay_base: bool,
    /// Colours told apart with the common kinds of colour blindness (Okabe and Ito's), where colours mean something.
    pub safe_colors: bool,
    /// The notification when the app turns red plays a warning sound.
    pub alarm_sound: bool,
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
            camera_fps: 15.0,
            ocr_fps: 15.0,
            viz_deg_s: 25.0,
            pose_smoothing: 0.28,
            self_learn: true,
            show_axes: true,
            show_reach: false,
            show_trail: true,
            color_bar: true,
            ai_look: true,
            camera_ai_calibration: false,
            ai_model: "qwen2.5:7b-instruct".into(),
            ai_url: "http://127.0.0.1:11434/api/chat".into(),
            bridge_port: 42808,
            check_updates: true,
            auto_update: false,
            mcp_moves: false,
            press_ahead: true,
            press_gap: 1.1,
            ui_scale: 1.0,
            overlay_alpha: crate::render::SEE_THROUGH,
            overlay_robot: true,
            overlay_objects: true,
            overlay_base: true,
            safe_colors: false,
            alarm_sound: true,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Rotation3;

    #[test]
    fn camera_calibration_uses_the_normal_fit_by_default() {
        assert!(!Settings::default().camera_ai_calibration);
        assert_eq!(Settings::default().camera_fps, Settings::default().ocr_fps);
        let old_settings: Settings = serde_json::from_str("{}").unwrap();
        assert!(!old_settings.camera_ai_calibration);

        let enabled = Settings { camera_ai_calibration: true, ..Settings::default() };
        let saved = serde_json::to_string(&enabled).unwrap();
        let loaded: Settings = serde_json::from_str(&saved).unwrap();
        assert!(loaded.camera_ai_calibration);
    }

    fn rot(xa: f64, ya: f64, za: f64) -> Rotation3<f64> {
        Rotation3::from_euler_angles(xa.to_radians(), ya.to_radians(), za.to_radians())
    }

    #[test]
    fn a_target_keeps_the_angles_it_does_not_give_and_is_written_as_the_read_out_writes_it() {
        let pose = [69.1, 4.8, 42.9, 135.0, -23.0, 122.0];
        let t = whole_orientation([None, None, None, Some(31.0), Some(-96.0), None], Some(&pose));
        assert_eq!(t[..3], [None; 3]);
        let [xa, ya, za] = [t[3].unwrap(), t[4].unwrap(), t[5].unwrap()];
        assert!((ya - -84.0).abs() < 1e-9 && (xa - -149.0).abs() < 1e-9 && (za - -58.0).abs() < 1e-9, "{t:?}");
        assert!(rot(xa, ya, za).angle_to(&rot(31.0, -96.0, 122.0)) < 1e-9);
        // Positions alone stay as they are.
        let only_x = [Some(1.0), None, None, None, None, None];
        assert_eq!(whole_orientation(only_x, Some(&pose)), only_x);
    }

    #[test]
    fn turns_go_about_the_world_axes() {
        // From the robot on 2026-12-09: Za+ 2° changed only Za, as a turn about the world's Z does.
        let p = [68.6, -2.1, 32.0, 169.0, -41.0, -17.0];
        let after = jogged(&p, 5, 2.0);
        assert!((after[3] - 169.0).abs() < 1e-9 && (after[4] + 41.0).abs() < 1e-9 && (after[5] + 15.0).abs() < 1e-9);
        // With Za near 180°, Xa+ makes the read-out's Xa go down, which was taken as the opposite way.
        let p = [48.0, -12.0, 21.4, 127.0, 11.0, -163.0];
        let after = jogged(&p, 3, 2.0);
        assert!(after[3] < 126.0, "{after:?}");
        assert!((jog_moved(3, &p, &after) - 2.0).abs() < 1e-9);
        assert!(jog_moved(4, &p, &after).abs() < 1e-9 && jog_moved(5, &p, &after).abs() < 1e-9);
        // The turns to a target, pressed Xa, then Ya, then Za, get there.
        let target = [None, None, None, Some(-172.0), Some(7.0), Some(-160.0)];
        let go = to_go(&p, &target);
        let mut at = p;
        for a in 3..6 {
            at = jogged(&at, a, go[a].unwrap());
        }
        assert!(rotation(&at).angle_to(&rot(-172.0, 7.0, -160.0)) < 1e-9, "{go:?}");
        // The read-out's Xa must go up by 61°, but that takes Xa−: what the planner pressed the wrong way round.
        assert!(go[3].unwrap() < -50.0, "{go:?}");
        // At Ya and Za 0 a turn is just the read-out's change.
        let level = [0.0, 0.0, 0.0, 180.0, 0.0, 0.0];
        let go = to_go(&level, &[None, None, None, None, Some(20.0), Some(-35.0)]);
        assert!(
            go[3].unwrap().abs() < 1e-9 && (go[4].unwrap() - 20.0).abs() < 1e-9 && (go[5].unwrap() + 35.0).abs() < 1e-9
        );
    }

    #[test]
    fn ya_past_90_reads_as_the_turn_it_is() {
        // Ya+ by 5° from 88°: the read-out shows Ya 87° with Xa and Za half a turn round.
        let before = [0.0, 0.0, 0.0, 10.0, 88.0, -20.0];
        let shown = [0.0, 0.0, 0.0, -170.0, 87.0, 160.0];
        assert!(rot(-170.0, 87.0, 160.0).angle_to(&rot(10.0, 93.0, -20.0)) < 1e-6);
        let p = near_orientation(&before, shown);
        assert!((axis_delta(4, before[4], p[4]) - 5.0).abs() < 1e-9, "{p:?}");
        assert!(axis_delta(3, before[3], p[3]).abs() < 1e-9 && axis_delta(5, before[5], p[5]).abs() < 1e-9, "{p:?}");
        // An ordinary move is left as it is.
        let moved = [0.0, 0.0, 0.0, 12.0, 80.0, -20.0];
        assert_eq!(near_orientation(&before, moved), moved);
    }
}
