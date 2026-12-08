//! How long the robot takes to carry out a press: the joints it turns, at the joint speeds in the settings and the
//! controller's accelerations, and the tool at the controller's speeds for the panel's axes. Corrected by how long moves
//! are seen to take on the stream.
//!
//! The banner shows MOVING for as long as the robot moves. The stream is late, but by the same amount at both ends, so
//! the time from the first to the last MOVING is how long the move took.
use crate::common::{Pose, Settings};
use crate::kinematics::Joints;
use crate::limits;
use crate::planner::{Press, step_value};
use std::collections::VecDeque;

/// The controller's top joint speeds (deg/s), from its settings ("90/25" is 90° in 25 s).
pub const JOINT_SPEEDS: [f64; 6] = [90.0 / 25.0, 85.0 / 30.0, 90.0 / 30.0, 110.0 / 8.0, 110.0 / 8.0, 155.0 / 10.0];
/// And accelerations (deg/s²).
const JOINT_ACCELS: [f64; 6] = [75.0, 75.0, 75.0, 100.0, 100.0, 100.0];
/// The tool's top speed and acceleration along X, Y and Z (inches/s, inches/s²): 0.3 m/s and 0.5 m/s².
const LINEAR: (f64, f64) = (0.3 / crate::common::INCH, 0.5 / crate::common::INCH);
/// And turning about Xa, Ya and Za (deg/s, deg/s²).
const ANGULAR: (f64, f64) = (15.0, 50.0);
const SAMPLES: usize = 8;
/// Until this many moves were seen, estimates are made this much longer, as being early costs more than being late.
const ENOUGH: usize = 2;
const UNSURE: f64 = 1.5;
/// Seen moves that took less than this long are too short to learn from (s).
const SHORTEST: f64 = 0.3;

/// What one press does to the joints, in degrees.
pub type JointMove = [f64; 6];

/// The joint moves of the presses of `plan`, from `pose` with the joints at `q`. `None` for a press that does not move
/// the robot, or that the model cannot follow.
pub fn joint_moves(pose: &Pose, q: Option<&Joints>, plan: &[Press]) -> Vec<Option<JointMove>> {
    let (mut pose, mut q) = (*pose, q.copied());
    plan.iter()
        .map(|press| {
            let Press::Jog { axis, positive, level } = *press else { return None };
            pose[axis] += step_value(level, axis) * if positive { 1.0 } else { -1.0 };
            let from = q?;
            let to = limits::follow(&pose, &from);
            q = to;
            let to = to?;
            Some(std::array::from_fn(|i| (to[i] - from[i]).to_degrees().abs()))
        })
        .collect()
}

/// Time to go `d` from standing to standing, at most at speed `v`, speeding up and slowing down at `a`.
fn travel(d: f64, v: f64, a: f64) -> f64 {
    let d = d.abs();
    if d * a >= v * v { d / v + v / a } else { 2.0 * (d / a).sqrt() }
}

#[derive(Default)]
pub struct MoveTimes {
    /// Seen time over estimated time of recent moves.
    ratios: VecDeque<f64>,
}

impl MoveTimes {
    /// The correction learnt so far, and how many moves it is from.
    pub fn learnt(&self) -> (f64, usize) {
        let mut r: Vec<f64> = self.ratios.iter().copied().collect();
        r.sort_by(f64::total_cmp);
        (r.get(r.len() / 2).copied().unwrap_or(1.0), r.len())
    }

    /// Time of a press by the controller's speeds alone (s), before any correction: the slowest of the tool along the
    /// panel's axis and each joint, each speeding up and slowing down.
    fn turning(press: &Press, moved: Option<&JointMove>, s: &Settings) -> f64 {
        let Press::Jog { axis, level, .. } = *press else { return 0.0 };
        let (v, a) = if axis < 3 { LINEAR } else { ANGULAR };
        let tool = travel(step_value(level, axis), v, a);
        let joints = moved.map_or(0.0, |m| {
            (0..6).map(|i| travel(m[i], s.joint_speeds[i].max(0.1), JOINT_ACCELS[i])).fold(0.0, f64::max)
        });
        tool.max(joints)
    }

    /// How long the robot takes for this press, from the moment it takes it (s). 0 for a step press.
    pub fn estimate(&self, press: &Press, moved: Option<&JointMove>, s: &Settings) -> f64 {
        if !matches!(press, Press::Jog { .. }) {
            return 0.0;
        }
        let (ratio, n) = self.learnt();
        let unsure = if n < ENOUGH { UNSURE } else { 1.0 };
        Self::turning(press, moved, s) * ratio * unsure
    }

    /// The robot was seen moving for `seen` seconds for this press alone.
    pub fn seen(&mut self, press: &Press, moved: Option<&JointMove>, s: &Settings, seen: f64) {
        let turning = Self::turning(press, moved, s);
        if seen < SHORTEST || turning <= 0.05 {
            return;
        }
        let ratio = (seen / turning).clamp(0.05, 20.0);
        self.ratios.push_back(ratio);
        if self.ratios.len() > SAMPLES {
            self.ratios.pop_front();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics as k;

    const HOME: Pose = [60.0, 0.0, -18.3, 180.0, -3.0, 0.0];

    #[test]
    fn a_bigger_press_takes_longer_and_seen_moves_correct_the_estimate() {
        let s = Settings::default();
        let q = k::solve_ik(&k::pose_to_target(&HOME), None).q;
        let plan = [Press::Jog { axis: 0, positive: true, level: 0 }, Press::Jog { axis: 0, positive: true, level: 3 }];
        let moves = joint_moves(&HOME, Some(&q), &plan);
        assert!(moves.iter().all(Option::is_some));
        let mut t = MoveTimes::default();
        let (big, small) = (t.estimate(&plan[0], moves[0].as_ref(), &s), t.estimate(&plan[1], moves[1].as_ref(), &s));
        assert!(big > small && small > 0.0, "{big} {small}");
        // 12 in at the controller's 0.3 m/s takes at least a second; the joints make it longer.
        assert!(big > 1.5 * 1.0, "{big}");
        // The robot turns half as fast as the settings say.
        let turning = MoveTimes::turning(&plan[0], moves[0].as_ref(), &s);
        for _ in 0..3 {
            t.seen(&plan[0], moves[0].as_ref(), &s, 2.0 * turning);
        }
        let after = t.estimate(&plan[0], moves[0].as_ref(), &s);
        assert!((after - 2.0 * turning).abs() < 1e-9, "{after}");
        assert_eq!(t.estimate(&Press::Step { plus: true, level: 1 }, None, &s), 0.0);
    }

    #[test]
    fn travel_speeds_up_and_slows_down() {
        // 45° at 15°/s and 50°/s²: 3 s at full speed and 0.3 s more for speeding up and slowing down.
        assert!((travel(45.0, 15.0, 50.0) - 3.3).abs() < 1e-9);
        // 2° never reaches full speed.
        assert!((travel(2.0, 15.0, 50.0) - 2.0 * (2.0f64 / 50.0).sqrt()).abs() < 1e-9);
    }
}
