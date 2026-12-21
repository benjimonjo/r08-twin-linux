//! How long the robot takes to carry out a press, from the robot controller's limits (`r08 limits.txt`): the joints the
//! press turns, each at its top speed and acceleration, and the tool at the top speed for the panel's axes. The slowest
//! of these is the time.
use crate::common::Pose;
use crate::kinematics::Joints;
use crate::limits;
use crate::planner::{Press, step_value};

/// The controller's top joint speeds (deg/s), from its limits ("90/25" is 90° in 25 s).
const JOINT_SPEEDS: [f64; 6] = [90.0 / 25.0, 85.0 / 30.0, 90.0 / 30.0, 110.0 / 8.0, 110.0 / 8.0, 155.0 / 10.0];
/// And accelerations (deg/s²).
const JOINT_ACCELS: [f64; 6] = [75.0, 75.0, 75.0, 100.0, 100.0, 100.0];
/// The tool's top speed and acceleration along X, Y and Z (inches/s, inches/s²): 0.3 m/s and 0.5 m/s².
const LINEAR: (f64, f64) = (0.3 / crate::common::INCH, 0.5 / crate::common::INCH);
/// And turning about Xa, Ya and Za (deg/s, deg/s²).
const ANGULAR: (f64, f64) = (15.0, 50.0);

/// What one press does to the joints, in degrees.
pub type JointMove = [f64; 6];

/// The joint moves of the presses of `plan`, from `pose` with the joints at `q`. `None` for a press that does not move
/// the robot, or that the model cannot follow.
pub fn joint_moves(pose: &Pose, q: Option<&Joints>, plan: &[Press]) -> Vec<Option<JointMove>> {
    let (mut pose, mut q) = (*pose, q.copied());
    plan.iter()
        .map(|press| {
            let Press::Jog { axis, positive, level } = *press else { return None };
            pose = crate::common::jogged(&pose, axis, step_value(level, axis) * if positive { 1.0 } else { -1.0 });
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

/// How long the robot takes for this press (s), with `moved` what it does to the joints, if the model can tell. 0 for a
/// step press.
pub fn estimate(press: &Press, moved: Option<&JointMove>) -> f64 {
    let Press::Jog { axis, level, .. } = *press else { return 0.0 };
    let (v, a) = if axis < 3 { LINEAR } else { ANGULAR };
    let tool = travel(step_value(level, axis), v, a);
    let joints =
        moved.map_or(0.0, |m| (0..6).map(|i| travel(m[i], JOINT_SPEEDS[i], JOINT_ACCELS[i])).fold(0.0, f64::max));
    tool.max(joints)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics as k;

    const HOME: Pose = [60.0, 0.0, -18.3, 180.0, -3.0, 0.0];

    #[test]
    fn a_press_takes_as_long_as_its_slowest_joint_at_the_controllers_speeds() {
        let q = k::solve_ik(&k::pose_to_target(&HOME), None).q;
        let plan = [Press::Jog { axis: 0, positive: true, level: 0 }, Press::Jog { axis: 0, positive: true, level: 3 }];
        let moves = joint_moves(&HOME, Some(&q), &plan);
        let m = moves[0].unwrap();
        let (big, small) = (estimate(&plan[0], moves[0].as_ref()), estimate(&plan[1], moves[1].as_ref()));
        assert!(big > small && small > 0.0, "{big} {small}");
        let slowest = (0..6).map(|i| travel(m[i], JOINT_SPEEDS[i], JOINT_ACCELS[i])).fold(0.0, f64::max);
        assert!((big - slowest.max(travel(step_value(0, 0), LINEAR.0, LINEAR.1))).abs() < 1e-9);
        // Without the joints, only the tool's limit is known.
        assert!((estimate(&plan[0], None) - travel(step_value(0, 0), LINEAR.0, LINEAR.1)).abs() < 1e-9);
        assert_eq!(estimate(&Press::Step { plus: true, level: 1 }, None), 0.0);
    }

    #[test]
    fn the_speeds_are_the_controllers() {
        assert_eq!(JOINT_SPEEDS, [3.6, 85.0 / 30.0, 3.0, 13.75, 13.75, 15.5]);
    }

    #[test]
    fn travel_speeds_up_and_slows_down() {
        // 45° at 15°/s and 50°/s²: 3 s at full speed and 0.3 s more for speeding up and slowing down.
        assert!((travel(45.0, 15.0, 50.0) - 3.3).abs() < 1e-9);
        // 2° never reaches full speed.
        assert!((travel(2.0, 15.0, 50.0) - 2.0 * (2.0f64 / 50.0).sqrt()).abs() < 1e-9);
    }
}
