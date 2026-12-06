//! Items the robot picks up with its spike: taught by putting the spike into one, then picked up again by a guided
//! sequence that goes above it, pushes the spike in along its own axis, and lifts.
//!
//! The read-out is the tip of the spike and the spike points along the tool's Z axis, so a taught pose holds both the
//! point and the direction. Coordinates are panel inches.
use crate::common::Pose;
use crate::kinematics::pose_to_target;
use nalgebra::Vector3;
use serde::{Deserialize, Serialize};

/// Along a spike that is tilted, the push in goes in steps this long (in), so that it stays close to the line.
const PUSH_STEP: f64 = 0.4;
/// A spike within this angle of a panel axis is pushed in with one move along that axis.
const ALIGNED_DEG: f64 = 2.0;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Item {
    pub name: String,
    /// The pose with the spike in the item.
    pub pose: Pose,
    /// How far the spike went in (in).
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
pub fn spike_axis(pose: &Pose) -> Vector3<f64> {
    pose_to_target(pose).rotation.column(2).into_owned()
}

fn moved(pose: &Pose, by: Vector3<f64>) -> Pose {
    let mut p = *pose;
    (0..3).for_each(|i| p[i] += by[i]);
    p
}

impl Item {
    /// Where the spike enters the item.
    pub fn entry(&self) -> Pose {
        moved(&self.pose, -spike_axis(&self.pose) * self.depth)
    }

    /// Where the push starts: in line with the hole, `clearance` short of the entry.
    pub fn start(&self, s: &PickSettings) -> Pose {
        moved(&self.pose, -spike_axis(&self.pose) * (self.depth + s.clearance))
    }
}

/// One move of a pick-up.
#[derive(Clone, Debug, PartialEq)]
pub struct Step {
    pub label: String,
    pub pose: Pose,
    /// Starts by itself when the one before has reached its target.
    pub follows: bool,
}

/// The moves that pick up `item`: above the start, down to the start, the push in, and the lift.
pub fn pick_steps(item: &Item, s: &PickSettings) -> Vec<Step> {
    let start = item.start(s);
    let step = |label: &str, pose: Pose, follows: bool| Step { label: label.into(), pose, follows };
    let mut steps = vec![
        step("above the item", moved(&start, Vector3::z() * s.lift), false),
        step("in line with the hole", start, false),
    ];
    let axis = spike_axis(&item.pose);
    let along = item.depth + s.clearance;
    let aligned = axis.iter().any(|c| c.abs() >= ALIGNED_DEG.to_radians().cos());
    let n = if aligned { 1 } else { (along / PUSH_STEP).ceil().max(1.0) as usize };
    for i in 1..=n {
        let pose = moved(&start, axis * (along * i as f64 / n as f64));
        let label = if n == 1 { "spike in".to_owned() } else { format!("spike in, {i} of {n}") };
        steps.push(Step { label, pose, follows: i > 1 });
    }
    steps.push(step("lifted", moved(&item.pose, Vector3::z() * s.lift), false));
    steps
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::{forward, solve_ik};

    fn close(a: &Pose, b: &Pose) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)
    }

    #[test]
    fn the_spike_points_along_the_tool_axis_of_the_model() {
        for pose in [[60.0, 0.0, -18.0, 180.0, -3.0, 0.0], [70.0, 10.0, -5.0, -150.0, 20.0, 40.0]] {
            let ik = solve_ik(&pose_to_target(&pose), None);
            assert!(ik.reachable(), "{pose:?}");
            let fk = forward(&ik.q);
            let flange_z = fk.flange_rotation().column(2).into_owned();
            assert!((flange_z - spike_axis(&pose)).norm() < 1e-3, "{pose:?}");
        }
        // W = 180°: the tool's Z axis points straight down.
        assert!((spike_axis(&[0.0, 0.0, 0.0, 180.0, 0.0, 0.0]) - Vector3::new(0.0, 0.0, -1.0)).norm() < 1e-9);
    }

    #[test]
    fn a_hole_from_above_is_one_push_down() {
        let item = Item { name: "log".into(), pose: [60.0, 5.0, -20.0, 180.0, 0.0, 0.0], depth: 2.0 };
        let s = PickSettings { clearance: 3.0, lift: 6.0 };
        let steps = pick_steps(&item, &s);
        let poses: Vec<Pose> = steps.iter().map(|s| s.pose).collect();
        assert!(close(&item.entry(), &[60.0, 5.0, -18.0, 180.0, 0.0, 0.0]));
        assert_eq!(steps.len(), 4);
        assert!(close(&poses[0], &[60.0, 5.0, -9.0, 180.0, 0.0, 0.0]), "above: 5 in over the hole, then 6 more");
        assert!(close(&poses[1], &[60.0, 5.0, -15.0, 180.0, 0.0, 0.0]));
        assert!(close(&poses[2], &item.pose), "pushed all the way in");
        assert!(close(&poses[3], &[60.0, 5.0, -14.0, 180.0, 0.0, 0.0]), "lifted 6 in with the item");
        assert!(steps.iter().all(|s| !s.follows));
    }

    #[test]
    fn a_tilted_hole_is_pushed_in_small_steps_along_the_spike() {
        let item = Item { name: "log".into(), pose: [60.0, 5.0, -20.0, 180.0, 30.0, 0.0], depth: 2.0 };
        let s = PickSettings::default();
        let steps = pick_steps(&item, &s);
        let push: Vec<&Step> = steps.iter().filter(|s| s.label.starts_with("spike in")).collect();
        assert_eq!(push.len(), (5.0f64 / PUSH_STEP).ceil() as usize);
        assert!(!push[0].follows && push[1..].iter().all(|s| s.follows), "only the first push waits for you");
        assert!(close(&push.last().unwrap().pose, &item.pose));
        // Every step lies on the spike's line through the item.
        let axis = spike_axis(&item.pose);
        for st in &push {
            let off = Vector3::new(st.pose[0] - item.pose[0], st.pose[1] - item.pose[1], st.pose[2] - item.pose[2]);
            assert!((off - axis * off.dot(&axis)).norm() < 1e-9);
            assert_eq!(st.pose[3..], item.pose[3..], "the spike keeps its angle");
        }
    }
}
