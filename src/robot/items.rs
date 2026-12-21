//! Items the robot picks up with its spike, and the moves that do it: above the item, in line with its hole, the spike
//! pushed in along its own line, and the lift.
//!
//! An item is taught in one of two ways:
//! * **Spike in it:** the pose with the spike in the item, which holds the point and the direction.
//! * **Both ends of its hole:** the spike's tip touched to the centre of the hole on each side. Touching needs no
//!   particular angle, so this suits items lying at odd angles, and a through-hole can be entered from either end.
//!
//! The spike may turn about itself without changing the push, so a pick-up tries the ways in (both ends of a hole) and
//! turns of the spike, and takes the one that the arm reaches with its joints furthest from their limits, without
//! a big jump of the joints during the push. The read-out is the tip of the spike, which points along the tool's
//! Z axis. Coordinates are panel inches.
use crate::common::Pose;
use crate::kinematics::{self as k, Joints, pose_to_target};
use crate::limits;
use crate::sequence::Step;
use nalgebra::{Matrix3, Rotation3, Vector3};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

type V3 = Vector3<f64>;

/// Along a spike that is tilted, the push goes in steps this long (in), so that it stays close to the line.
const PUSH_STEP: f64 = 0.4;
/// A spike within this angle of a panel axis is pushed in with one move along that axis.
const ALIGNED_DEG: f64 = 2.0;
/// Turns of the spike about itself that are tried.
const ROLL_STEP_DEG: usize = 15;
/// How exactly the model must reach each pose of a pick-up.
const REACH_M: f64 = 0.004;
const REACH_DEG: f64 = 1.5;
/// During the push the joints may not jump by more than this (°): that would be the wrist turning over.
const PUSH_JUMP_DEG: f64 = 20.0;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Taught {
    /// The pose with the spike in the item.
    Spike { pose: Pose },
    /// The centre of the hole on each side.
    Hole { ends: [[f64; 3]; 2] },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Item {
    pub name: String,
    pub taught: Taught,
    /// How far the spike goes in (in).
    pub depth: f64,
}

/// How a pick-up goes, in inches.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PickSettings {
    /// Room between the spike's tip and the item before it goes in.
    pub clearance: f64,
    /// How far the item is lifted, and how far above the start of the push the spike first goes.
    pub lift: f64,
}

impl Default for PickSettings {
    fn default() -> Self {
        Self { clearance: 3.0, lift: 6.0 }
    }
}

/// The direction the spike points in, as a unit vector in panel coordinates.
pub fn spike_axis(pose: &Pose) -> V3 {
    pose_to_target(pose).rotation.column(2).into_owned()
}

fn moved(pose: &Pose, by: V3) -> Pose {
    let mut p = *pose;
    (0..3).for_each(|i| p[i] += by[i]);
    p
}

fn point(p: &Pose) -> V3 {
    V3::new(p[0], p[1], p[2])
}

/// The panel pose with the tip at `tip` and the tool turned as `rot`.
fn pose_at(tip: V3, rot: &Matrix3<f64>) -> Pose {
    let (w, p, r) = Rotation3::from_matrix(rot).euler_angles();
    // As the panel shows it: 180°, not −180°.
    let deg = |a: f64| if (a.to_degrees() + 180.0).abs() < 1e-6 { 180.0 } else { a.to_degrees() };
    [tip.x, tip.y, tip.z, deg(w), deg(p), deg(r)]
}

/// A tool turn whose Z axis is `axis`.
fn frame_along(axis: V3) -> Matrix3<f64> {
    let side = if axis.z.abs() < 0.9 { V3::z() } else { V3::x() };
    let x = side.cross(&axis).normalize();
    Matrix3::from_columns(&[x, axis.cross(&x), axis])
}

/// One way into an item: where the spike enters, the direction it goes in, and the tool's turn if one was taught.
#[derive(Clone, Debug)]
pub struct WayIn {
    pub entry: V3,
    pub axis: V3,
    taught: Option<Matrix3<f64>>,
}

impl Item {
    pub fn ways_in(&self) -> Vec<WayIn> {
        match &self.taught {
            Taught::Spike { pose } => {
                let rot = pose_to_target(pose).rotation;
                let axis = rot.column(2).into_owned();
                vec![WayIn { entry: point(pose) - axis * self.depth, axis, taught: Some(rot) }]
            }
            Taught::Hole { ends: [a, b] } => {
                let (a, b) = (V3::from(*a), V3::from(*b));
                let Some(d) = (b - a).try_normalize(1e-6) else { return vec![] };
                vec![WayIn { entry: a, axis: d, taught: None }, WayIn { entry: b, axis: -d, taught: None }]
            }
        }
    }

    /// For the 3D view: the line of the hole, or of the spike in the item.
    pub fn line(&self) -> (V3, V3) {
        match &self.taught {
            Taught::Spike { pose } => (point(pose) - spike_axis(pose) * self.depth, point(pose)),
            Taught::Hole { ends: [a, b] } => (V3::from(*a), V3::from(*b)),
        }
    }

    /// For the AI: where and how the item lies, so that a request can name it. Positions are the centre of the hole on
    /// each side ([X, Y, Z]), or where the spike is in it when taught with the spike. The direction goes from the first
    /// end towards the second; `depth` is how far the spike goes in to carry the item.
    pub fn describe(&self) -> Value {
        let round = |v: f64| (v * 10.0).round() / 10.0;
        let at = |p: V3| json!([round(p.x), round(p.y), round(p.z)]);
        match &self.taught {
            Taught::Spike { pose } => {
                let axis = spike_axis(pose);
                json!({
                    "name": self.name, "type": "item", "depth": self.depth,
                    "spike_in": at(point(pose)), "direction": [round(axis.x), round(axis.y), round(axis.z)],
                })
            }
            Taught::Hole { ends: [a, b] } => {
                let (a, b) = (V3::from(*a), V3::from(*b));
                // A hole with both ends at the same point has no direction; report zero rather than NaN.
                let axis = if a == b { V3::zeros() } else { (b - a).normalize() };
                json!({
                    "name": self.name, "type": "item", "depth": self.depth,
                    "hole_ends": [at(a), at(b)], "direction": [round(axis.x), round(axis.y), round(axis.z)],
                })
            }
        }
    }
}

/// The moves for the spike's tip to end at `tip`, `depth` inside the item: above the start, the start, the push in,
/// and the lift.
pub fn steps_for(tip: &Pose, depth: f64, s: &PickSettings) -> Vec<Step> {
    let axis = spike_axis(tip);
    let along = depth + s.clearance;
    let start = moved(tip, -axis * along);
    let step = |label: &str, pose: Pose, follows: bool| Step { label: label.into(), pose, follows };
    let mut steps = vec![
        step("above the item", moved(&start, V3::z() * s.lift), false),
        step("in line with the hole", start, false),
    ];
    let aligned = axis.iter().any(|c| c.abs() >= ALIGNED_DEG.to_radians().cos());
    let n = if aligned { 1 } else { (along / PUSH_STEP).ceil().max(1.0) as usize };
    for i in 1..=n {
        let pose = moved(&start, axis * (along * i as f64 / n as f64));
        let label = if n == 1 { "spike in".to_owned() } else { format!("spike in, {i} of {n}") };
        steps.push(Step { label, pose, follows: i > 1 });
    }
    steps.push(step("lifted", moved(tip, V3::z() * s.lift), false));
    steps
}

/// A pick-up that the arm can do.
#[derive(Clone, Debug)]
pub struct Pick {
    pub steps: Vec<Step>,
    /// The joint that comes closest to a limit, and how close.
    pub nearest: limits::Near,
    /// Which end of a hole: 0 or 1.
    pub way: usize,
}

/// The joints for each step, starting from `from`, or `None` if the arm does not reach one of them or turns its wrist
/// over during the push.
fn follow(steps: &[Step], from: Option<&Joints>) -> Option<Vec<Joints>> {
    let mut prev = from.copied();
    let mut out = Vec::with_capacity(steps.len());
    for (i, st) in steps.iter().enumerate() {
        let ik = k::solve_ik(&pose_to_target(&st.pose), prev.as_ref());
        if ik.pos_err_m > REACH_M || ik.rot_err_rad.to_degrees() > REACH_DEG {
            return None;
        }
        // From the start of the push to the lift, everything moves only a little.
        if i >= 2
            && let Some(p) = prev
            && (0..6).any(|j| (ik.q[j] - p[j]).to_degrees().abs() > PUSH_JUMP_DEG)
        {
            return None;
        }
        prev = Some(ik.q);
        out.push(ik.q);
    }
    Some(out)
}

/// The best way to pick up `item`: every way in and turn of the spike, from joints `from` if known. A taught turn is
/// kept if its joints stay `keep` (°) or more from their limits. `None` if the arm cannot do any of them.
pub fn plan(item: &Item, s: &PickSettings, from: Option<&Joints>, keep: f64) -> Option<Pick> {
    let mut best: Option<Pick> = None;
    for (way, w) in item.ways_in().into_iter().enumerate() {
        let tip = w.entry + w.axis * item.depth;
        let base = w.taught.unwrap_or_else(|| frame_along(w.axis));
        for roll in (0..360).step_by(ROLL_STEP_DEG) {
            let rot = base * Rotation3::from_axis_angle(&V3::z_axis(), (roll as f64).to_radians()).matrix();
            let steps = steps_for(&pose_at(tip, &rot), item.depth, s);
            let Some(joints) = follow(&steps, from) else { continue };
            let nearest = joints
                .iter()
                .map(limits::nearest)
                .min_by(|a, b| a.margin.total_cmp(&b.margin))
                .expect("there are steps");
            let pick = Pick { steps, nearest, way };
            if roll == 0 && w.taught.is_some() && nearest.margin >= keep {
                return Some(pick);
            }
            if best.as_ref().is_none_or(|b| nearest.margin > b.nearest.margin) {
                best = Some(pick);
            }
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::forward;

    fn close(a: &Pose, b: &Pose) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)
    }

    fn on_line(p: &Pose, through: V3, dir: V3) -> bool {
        let off = point(p) - through;
        (off - dir * off.dot(&dir)).norm() < 1e-6
    }

    #[test]
    fn an_item_describes_itself_for_the_ai() {
        let hole = Item {
            name: "Log".into(),
            depth: 3.0,
            taught: Taught::Hole { ends: [[10.0, 4.0, -6.0], [18.25, 4.0, -6.0]] },
        };
        let d = hole.describe();
        assert_eq!(d["type"], "item");
        assert_eq!(d["hole_ends"][0], json!([10.0, 4.0, -6.0]));
        assert_eq!(d["direction"], json!([1.0, 0.0, 0.0]));
        let spike = Item {
            name: "Board".into(),
            depth: 2.5,
            taught: Taught::Spike { pose: [30.0, -8.0, -4.0, 180.0, 0.0, 0.0] },
        };
        let d = spike.describe();
        assert_eq!(d["spike_in"], json!([30.0, -8.0, -4.0]));
        // The tool points straight down, so the direction is −Z.
        assert_eq!(d["direction"], json!([0.0, 0.0, -1.0]));
    }

    #[test]
    fn a_hole_with_both_ends_at_one_point_describes_zero_direction() {
        let item = Item {
            name: "Dot".into(),
            depth: 1.0,
            taught: Taught::Hole { ends: [[5.0, 2.0, -3.0], [5.0, 2.0, -3.0]] },
        };
        let d = item.describe();
        assert_eq!(d["direction"], json!([0.0, 0.0, 0.0]));
    }

    #[test]
    fn the_spike_points_along_the_tool_axis_of_the_model() {
        for pose in [[60.0, 0.0, -18.0, 180.0, -3.0, 0.0], [70.0, 10.0, -5.0, -150.0, 20.0, 40.0]] {
            let ik = k::solve_ik(&pose_to_target(&pose), None);
            assert!(ik.reachable(), "{pose:?}");
            let flange_z = forward(&ik.q).flange_rotation().column(2).into_owned();
            assert!((flange_z - spike_axis(&pose)).norm() < 1e-3, "{pose:?}");
        }
        assert!((spike_axis(&[0.0, 0.0, 0.0, 180.0, 0.0, 0.0]) - V3::new(0.0, 0.0, -1.0)).norm() < 1e-9);
        // A pose made from a turn gives that turn back.
        let axis = V3::new(0.3, -0.5, -0.8).normalize();
        let pose = pose_at(V3::new(1.0, 2.0, 3.0), &frame_along(axis));
        assert!((spike_axis(&pose) - axis).norm() < 1e-9);
    }

    #[test]
    fn a_hole_from_above_is_one_push_down() {
        let tip = [60.0, 5.0, -20.0, 180.0, 0.0, 0.0];
        let steps = steps_for(&tip, 2.0, &PickSettings { clearance: 3.0, lift: 6.0 });
        let poses: Vec<Pose> = steps.iter().map(|s| s.pose).collect();
        assert_eq!(steps.len(), 4);
        assert!(close(&poses[0], &[60.0, 5.0, -9.0, 180.0, 0.0, 0.0]), "above: 5 in over the hole, then 6 more");
        assert!(close(&poses[1], &[60.0, 5.0, -15.0, 180.0, 0.0, 0.0]));
        assert!(close(&poses[2], &tip), "pushed all the way in");
        assert!(close(&poses[3], &[60.0, 5.0, -14.0, 180.0, 0.0, 0.0]), "lifted 6 in with the item");
        assert!(steps.iter().all(|s| !s.follows));
    }

    #[test]
    fn a_tilted_hole_is_pushed_in_small_steps_along_the_spike() {
        let tip = [60.0, 5.0, -20.0, 180.0, 30.0, 0.0];
        let steps = steps_for(&tip, 2.0, &PickSettings::default());
        let push: Vec<&Step> = steps.iter().filter(|s| s.label.starts_with("spike in")).collect();
        assert_eq!(push.len(), (5.0f64 / PUSH_STEP).ceil() as usize);
        assert!(!push[0].follows && push[1..].iter().all(|s| s.follows), "only the first push waits for you");
        assert!(close(&push.last().unwrap().pose, &tip));
        for st in &push {
            assert!(on_line(&st.pose, point(&tip), spike_axis(&tip)));
            assert_eq!(st.pose[3..], tip[3..], "the spike keeps its angle");
        }
    }

    #[test]
    fn a_log_on_its_side_is_entered_from_an_end_the_arm_reaches() {
        // A log lying on its side at an odd angle, its hole sloping down a little towards the robot.
        let (a, b) = ([66.0, -4.0, -22.0], [62.0, 3.0, -20.0]);
        let item = Item { name: "log".into(), taught: Taught::Hole { ends: [a, b] }, depth: 2.0 };
        let pick = plan(&item, &PickSettings::default(), None, 15.0).expect("one end can be reached");
        let (a, b) = (V3::from(a), V3::from(b));
        let dir = (b - a).normalize();
        let push = pick.steps.iter().filter(|s| s.label.starts_with("spike in"));
        for st in push {
            assert!(on_line(&st.pose, a, dir), "{st:?}");
            let axis = spike_axis(&st.pose);
            assert!((axis.dot(&dir).abs() - 1.0).abs() < 1e-6, "the spike lies along the hole");
        }
        let tip = pick.steps[pick.steps.len() - 2].pose;
        let entry = if pick.way == 0 { a } else { b };
        assert!(((point(&tip) - entry).norm() - 2.0).abs() < 1e-6, "2 in in from the end it came in by");
        assert!(pick.nearest.margin > 0.0, "{}", pick.nearest.text());
    }

    #[test]
    fn an_upright_log_is_entered_from_the_top() {
        // The hole is vertical; its bottom end is on the floor, where the spike would have to point up.
        let item = Item {
            name: "log".into(),
            taught: Taught::Hole { ends: [[64.0, 0.0, -30.0], [64.0, 0.0, -22.0]] },
            depth: 3.0,
        };
        let pick = plan(&item, &PickSettings::default(), None, 15.0).expect("from the top");
        assert_eq!(pick.way, 1);
        let tip = pick.steps[pick.steps.len() - 2].pose;
        assert!((spike_axis(&tip) - V3::new(0.0, 0.0, -1.0)).norm() < 1e-6, "pointing down");
        assert!((tip[2] - (-25.0)).abs() < 1e-6);
    }

    #[test]
    fn a_taught_spike_keeps_its_turn_when_that_is_comfortable() {
        let pose = [60.0, 0.0, -19.0, 180.0, -3.0, 0.0];
        let item = Item { name: "log".into(), taught: Taught::Spike { pose }, depth: 1.0 };
        let pick = plan(&item, &PickSettings::default(), None, 5.0).unwrap();
        let tip = pick.steps[pick.steps.len() - 2].pose;
        assert!(close(&tip, &pose), "{tip:?}");
        // An impossible place has no pick-up at all.
        let far = Item { taught: Taught::Spike { pose: [400.0, 0.0, 0.0, 180.0, 0.0, 0.0] }, ..item };
        assert!(plan(&far, &PickSettings::default(), None, 5.0).is_none());
    }
}
