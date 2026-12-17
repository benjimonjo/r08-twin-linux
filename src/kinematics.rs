//! FANUC R-2000iA/200F forward and inverse kinematics (metres, radians).
//!
//! The DH chain comes from `robot_files/robot.json`, the same file the Python app uses.
use crate::common::{INCH, Pose, wrap180};
use nalgebra::{Matrix3, Matrix4, Matrix6, Rotation3, Vector3, Vector6};
use serde::Deserialize;
use std::sync::LazyLock;

pub type Joints = [f64; 6];
type V3 = Vector3<f64>;

/// Tool spikes in the tool's own frame: (length from the flange face, offset along the row), inches. The tip spike is
/// the longest, the robot controller's tool: 0.38 m (14.96") out and 0.025 m to the side.
pub const SPIKES_IN: [(f64, f64); 3] = [(10.8, 0.025 / INCH), (7.2, 0.0), (0.38 / INCH, -0.025 / INCH)];
/// The panel's X/Y/Z is the tip of this spike: the longest one.
pub const TCP_SPIKE: usize = 2;

/// Joints that may be unwound by whole turns (J4 and J6).
const UNWRAP_JOINTS: [usize; 2] = [3, 5];
const IK_MAX_ITERATIONS: usize = 120;
const IK_DAMPING: f64 = 0.025;
const IK_ORIENTATION_WEIGHT_M: f64 = 0.35;
const IK_MAX_STEP_DEG: f64 = 10.0;
const GOOD_POSITION_ERROR_M: f64 = 0.008;
const GOOD_ORIENTATION_ERROR_DEG: f64 = 3.0;

#[derive(Deserialize)]
struct DhRow {
    alpha_rad: f64,
    a_mm: f64,
    theta_offset_rad: f64,
    d_mm: f64,
}
#[derive(Deserialize)]
struct Limits {
    min_deg: [f64; 6],
    max_deg: [f64; 6],
}

/// The tool's frame is the flange's turned this much about Z. Its row of spikes, along the tool's Y, lies along the
/// flange's Y on the robot (the controller's file gives the tip's offset along its own X, which is not this model's).
pub const TOOL_TURN_DEG: f64 = 0.0;
#[derive(Deserialize)]
struct RobotFile {
    dh: [DhRow; 6],
    limits: Limits,
}

static ROBOT: LazyLock<RobotFile> =
    LazyLock::new(|| serde_json::from_str(include_str!("../robot_files/robot.json")).expect("robot.json is valid"));

/// Origin of the panel's WORLD frame in the base frame: on the J1 axis at J2 height.
pub fn world_origin() -> V3 {
    V3::new(0.0, 0.0, ROBOT.dh[0].d_mm * 0.001)
}

pub struct Fk {
    /// Frame after each joint; `frames[0]` is the base, `frames[6]` the flange.
    pub frames: [Matrix4<f64>; 7],
    pub joint_pos: [V3; 6],
    pub joint_axis: [V3; 6],
    /// Tool tip position.
    pub tip: V3,
}

impl Fk {
    pub fn flange_rotation(&self) -> Matrix3<f64> {
        self.frames[6].fixed_view::<3, 3>(0, 0).into()
    }
}

fn column3(m: &Matrix4<f64>, c: usize) -> V3 {
    V3::new(m[(0, c)], m[(1, c)], m[(2, c)])
}

pub fn forward(q: &Joints) -> Fk {
    let mut frames = [Matrix4::identity(); 7];
    let mut joint_pos = [V3::zeros(); 6];
    let mut joint_axis = [V3::zeros(); 6];
    for i in 0..6 {
        let row = &ROBOT.dh[i];
        let (a, d) = (row.a_mm * 0.001, row.d_mm * 0.001);
        let (sa, ca) = row.alpha_rad.sin_cos();
        let (st, ct) = (row.theta_offset_rad + q[i]).sin_cos();
        #[rustfmt::skip]
        let t = Matrix4::new(
            ct,      -st,     0.0, a,
            st * ca, ct * ca, -sa, -d * sa,
            st * sa, ct * sa, ca,  d * ca,
            0.0,     0.0,     0.0, 1.0,
        );
        frames[i + 1] = frames[i] * t;
        joint_axis[i] = column3(&frames[i + 1], 2);
        joint_pos[i] = column3(&frames[i + 1], 3) - joint_axis[i] * d;
    }
    let (length, offset) = SPIKES_IN[TCP_SPIKE];
    let flange = &frames[6];
    // The row runs along the tool's Y, which is the flange's Y turned by TOOL_TURN_DEG about Z.
    let (s, c) = TOOL_TURN_DEG.to_radians().sin_cos();
    let along = column3(flange, 1) * c - column3(flange, 0) * s;
    let tip = column3(flange, 3) + along * (offset * INCH) + column3(flange, 2) * (length * INCH);
    Fk { frames, joint_pos, joint_axis, tip }
}

/// Where the tool tip should be, in the base frame.
#[derive(Clone, Copy, Debug)]
pub struct ToolTarget {
    pub position: V3,
    pub rotation: Matrix3<f64>,
}

/// Panel coordinates (inches) to the base frame (metres).
pub fn world_to_base(p: [f64; 3]) -> V3 {
    V3::from(p) * INCH + world_origin()
}

pub fn pose_to_target(pose: &Pose) -> ToolTarget {
    ToolTarget {
        position: world_to_base([pose[0], pose[1], pose[2]]),
        // FANUC W/P/R: roll about X, then pitch about Y, then yaw about Z.
        rotation: *Rotation3::from_euler_angles(pose[3].to_radians(), pose[4].to_radians(), pose[5].to_radians())
            .matrix(),
    }
}

/// The panel's pose of the tool tip with the arm at joints `q`: what X, Y, Z (inches) and Xa, Ya, Za (degrees) would
/// show there. The inverse of [`pose_to_target`] with [`forward`].
pub fn pose_of(q: &Joints) -> Pose {
    let fk = forward(q);
    let at = (fk.tip - world_origin()) / INCH;
    let (roll, pitch, yaw) = Rotation3::from_matrix_unchecked(fk.flange_rotation()).euler_angles();
    [at.x, at.y, at.z, roll.to_degrees(), pitch.to_degrees(), yaw.to_degrees()]
}

fn rotation_error(cur: &Matrix3<f64>, target: &Matrix3<f64>) -> V3 {
    let r = target * cur.transpose();
    let angle = ((r.trace() - 1.0) / 2.0).clamp(-1.0, 1.0).acos();
    if angle < 1e-9 {
        return V3::zeros();
    }
    if (std::f64::consts::PI - angle).abs() < 1e-5 {
        // Half turn: R + I = 2·axis·axisᵀ, so any non-zero column is the axis.
        let s = r + Matrix3::identity();
        let best = (0..3).max_by(|&a, &b| s.column(a).norm().total_cmp(&s.column(b).norm())).unwrap();
        return s.column(best).normalize() * angle;
    }
    V3::new(r[(2, 1)] - r[(1, 2)], r[(0, 2)] - r[(2, 0)], r[(1, 0)] - r[(0, 1)]) * (angle / (2.0 * angle.sin()))
}

/// How far past the controller's limits (degrees) a joint may be found when the robot is seen there: the limits are
/// read from its settings, and it has been seen past them.
pub const SEEN_BEYOND_DEG: f64 = 45.0;

/// Held to the limits widened by `wider` degrees each way. J4 and J6 turn without end, so only the others are held.
fn clamp_joints_by(mut q: Joints, wider: f64) -> Joints {
    for i in (0..6).filter(|i| !UNWRAP_JOINTS.contains(i)) {
        q[i] =
            q[i].clamp((ROBOT.limits.min_deg[i] - wider).to_radians(), (ROBOT.limits.max_deg[i] + wider).to_radians());
    }
    q
}

/// Lowest and highest angle per joint, from the robot controller's settings, in this model's joint angles.
pub fn joint_limits_deg() -> ([f64; 6], [f64; 6]) {
    (ROBOT.limits.min_deg, ROBOT.limits.max_deg)
}

/// Shift J4/J6 by whole turns so they are as close as possible to `reference`.
pub fn unwrap_to(mut q: Joints, reference: Option<&Joints>) -> Joints {
    for i in UNWRAP_JOINTS {
        let r = reference.map_or(0.0, |r| r[i]);
        q[i] = r + wrap180((q[i] - r).to_degrees()).to_radians();
    }
    q
}

#[derive(Clone, Copy, Debug)]
pub struct IkSolution {
    pub q: Joints,
    pub pos_err_m: f64,
    pub rot_err_rad: f64,
}

impl IkSolution {
    /// Close enough to show the pose as reachable.
    pub fn reachable(&self) -> bool {
        self.pos_err_m < 0.015 && self.rot_err_rad.to_degrees() < 6.0
    }
}

fn solve_once(target: &ToolTarget, seed: &Joints) -> IkSolution {
    solve_once_by(target, seed, 0.0)
}

fn solve_once_by(target: &ToolTarget, seed: &Joints, wider: f64) -> IkSolution {
    let mut q = clamp_joints_by(*seed, wider);
    let max_step = IK_MAX_STEP_DEG.to_radians();
    let errors = |fk: &Fk| (target.position - fk.tip, rotation_error(&fk.flange_rotation(), &target.rotation));
    for _ in 0..IK_MAX_ITERATIONS {
        let fk = forward(&q);
        let (pe, re) = errors(&fk);
        if pe.norm() < 0.0002 && re.norm() < 0.2f64.to_radians() {
            break;
        }
        let mut j = Matrix6::zeros();
        for i in 0..6 {
            let axis = fk.joint_axis[i];
            j.fixed_view_mut::<3, 1>(0, i).copy_from(&axis.cross(&(fk.tip - fk.joint_pos[i])));
            j.fixed_view_mut::<3, 1>(3, i).copy_from(&(axis * IK_ORIENTATION_WEIGHT_M));
        }
        let mut err = Vector6::zeros();
        err.fixed_rows_mut::<3>(0).copy_from(&pe);
        err.fixed_rows_mut::<3>(3).copy_from(&(re * IK_ORIENTATION_WEIGHT_M));
        let damped = j * j.transpose() + Matrix6::identity() * IK_DAMPING.powi(2);
        let Some(y) = damped.lu().solve(&err) else { break };
        let mut dq = j.transpose() * y;
        let biggest = dq.amax();
        if biggest > max_step {
            dq *= max_step / biggest;
        }
        for i in 0..6 {
            q[i] += dq[i];
        }
        q = clamp_joints_by(q, wider);
    }
    let (pe, re) = errors(&forward(&q));
    IkSolution { q, pos_err_m: pe.norm(), rot_err_rad: re.norm() }
}

fn joint_distance_deg(a: &Joints, b: &Joints) -> f64 {
    (0..6)
        .map(|i| {
            let d = (a[i] - b[i]).to_degrees();
            if UNWRAP_JOINTS.contains(&i) { wrap180(d).abs() } else { d.abs() }
        })
        .sum()
}

/// The solution next to `seed`, which may not reach the target.
pub fn solve_from(target: &ToolTarget, seed: &Joints) -> IkSolution {
    solve_once(target, seed)
}

/// Starting guesses for J2..J6 (degrees); J1 is aimed at the target.
const SEEDS: [[f64; 5]; 8] = [
    [20.0, 20.0, -170.0, 90.0, 0.0],
    [50.0, 40.0, -170.0, 80.0, 0.0],
    [50.0, 40.0, 10.0, -80.0, -180.0],
    [0.0, 0.0, 0.0, 0.0, 0.0],
    [-30.0, 60.0, 0.0, 30.0, 0.0],
    [80.0, -30.0, 0.0, -30.0, 0.0],
    [120.0, 30.0, 180.0, 60.0, 180.0],
    [20.0, -40.0, -180.0, -60.0, 0.0],
];

/// Damped least squares. Tries `previous` first so the arm stays continuous, then searches from several seeds.
pub fn solve_ik(target: &ToolTarget, previous: Option<&Joints>) -> IkSolution {
    solve_ik_by(target, previous, 0.0)
}

/// The joints of a pose the robot was seen at: within the limits if they reach it, else past them by up to
/// [`SEEN_BEYOND_DEG`], so the twin is drawn where the robot is. Not for planning moves.
pub fn solve_seen(target: &ToolTarget, previous: Option<&Joints>) -> IkSolution {
    let within = solve_ik(target, previous);
    if within.reachable() {
        return within;
    }
    let beyond = solve_ik_by(target, previous, SEEN_BEYOND_DEG);
    if beyond.reachable() { beyond } else { within }
}

fn solve_ik_by(target: &ToolTarget, previous: Option<&Joints>, wider: f64) -> IkSolution {
    let solve = |seed: &Joints| {
        let mut s = solve_once_by(target, seed, wider);
        s.q = unwrap_to(s.q, previous);
        s
    };
    let score = |s: &IkSolution| {
        s.pos_err_m * 1000.0
            + s.rot_err_rad.to_degrees() * 2.0
            + previous.map_or(0.0, |p| joint_distance_deg(&s.q, p) * 0.01)
    };
    let mut best = None;
    if let Some(prev) = previous {
        let s = solve(prev);
        if s.pos_err_m <= GOOD_POSITION_ERROR_M && s.rot_err_rad.to_degrees() <= GOOD_ORIENTATION_ERROR_DEG {
            return s;
        }
        best = Some(s);
    }
    let j1 = target.position.y.atan2(target.position.x);
    for g in SEEDS {
        let mut seed = [j1; 6];
        for i in 0..5 {
            seed[i + 1] = g[i].to_radians();
        }
        let s = solve(&seed);
        if best.as_ref().is_none_or(|b| score(&s) < score(b)) {
            best = Some(s);
        }
    }
    best.expect("at least one seed was tried")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_pose_of_some_joints_is_where_they_put_the_tip() {
        let q: Joints = [0.3, 0.2, -0.1, 0.5, 0.9, -0.4].map(f64::to_radians).map(|v| v * 40.0);
        let pose = pose_of(&q);
        let t = pose_to_target(&pose);
        let fk = forward(&q);
        assert!((t.position - fk.tip).norm() < 1e-9);
        assert!(rotation_error(&fk.flange_rotation(), &t.rotation).norm() < 1e-9);
        // And the model, asked for that pose from near those joints, comes back to them.
        let back = solve_ik(&t, Some(&q));
        assert!(back.reachable());
        assert!((0..6).all(|i| (back.q[i] - q[i]).abs() < 1e-3), "{:?} vs {q:?}", back.q);
    }

    #[test]
    fn a_pose_seen_past_a_limit_is_drawn_there() {
        // J1 8° past its limit, as the robot has been seen.
        let (min, _) = joint_limits_deg();
        let q: Joints = [min[0] - 8.0, 10.0, -5.0, 20.0, -50.0, 10.0].map(f64::to_radians);
        let t = pose_to_target(&pose_of(&q));
        let within = solve_ik(&t, None);
        assert!(!within.reachable(), "within the limits it cannot be reached: {:?}", within.q.map(f64::to_degrees));
        assert!(within.q[0].to_degrees() >= min[0] - 1e-9, "planning keeps to the limits");
        let seen = solve_seen(&t, Some(&within.q));
        assert!(seen.reachable());
        assert!((seen.q[0] - q[0]).abs() < 1e-3, "J1 at {:.2}°", seen.q[0].to_degrees());
        // Within the limits, it is the same as solving for a plan.
        let inside: Joints = [10.0, 10.0, -5.0, 20.0, -50.0, 10.0].map(f64::to_radians);
        let t = pose_to_target(&pose_of(&inside));
        assert_eq!(solve_seen(&t, Some(&inside)).q, solve_ik(&t, Some(&inside)).q);
    }
}
