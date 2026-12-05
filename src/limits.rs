//! Joint limits: how close a pose is to them, and plans that stay away from them.
//!
//! The joint angles are worked out from the read-out with the model, so they are estimates. J4 and J6 turn without end,
//! so they have no limits here: no warning and no reason to stop.
use crate::common::{Pose, Settings, Target, wrap180};
use crate::kinematics::{self as k, Joints};
use crate::planner::{Press, Variant, plan_variant, step_value};

/// Joints that have limits. J4 and J6 turn without end.
const LIMITED: [usize; 4] = [0, 1, 2, 4];
/// The path of a press is checked at least this often (inches, degrees).
const STRIDE: (f64, f64) = (2.0, 4.0);
/// A joint this much closer to its limit than at the start counts as closer (degrees).
const CLOSER: f64 = 0.2;
/// If the model gets stuck with a joint this close to its limit, that limit is the reason.
const STUCK: f64 = 8.0;

/// Joint angles in degrees as FANUC counts them, which is how its limits are given.
///
/// There J3 is the angle of the forearm against the horizontal, upwards positive, so it also changes with J2.
pub fn angles(q: &Joints) -> [f64; 6] {
    let mut a = q.map(f64::to_degrees);
    a[2] = -(a[1] + a[2]);
    a
}

/// One joint and how far it is from the nearer one of its limits, in degrees. Beyond the limit, `margin` is negative.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Near {
    pub joint: usize,
    pub angle: f64,
    pub limit: f64,
    pub margin: f64,
}

impl Near {
    pub fn text(&self) -> String {
        let place = if self.margin >= 0.0 {
            format!("{:.0}° from its limit", self.margin)
        } else {
            format!("{:.0}° beyond its limit", -self.margin)
        };
        format!("J{} {place} ({:.0}° of {:.0}°)", self.joint + 1, self.angle, self.limit)
    }
}

pub fn all(q: &Joints) -> [Near; 6] {
    let (a, (min, max)) = (angles(q), k::joint_limits_deg());
    std::array::from_fn(|joint| {
        let (angle, low, high) = (a[joint], a[joint] - min[joint], max[joint] - a[joint]);
        let (limit, margin) = if low < high { (min[joint], low) } else { (max[joint], high) };
        Near { joint, angle, limit, margin }
    })
}

/// The joint that is closest to a limit.
pub fn nearest(q: &Joints) -> Near {
    let all = all(q);
    LIMITED.map(|i| all[i]).into_iter().min_by(|a, b| a.margin.total_cmp(&b.margin)).expect("there are joints")
}

/// What happens to the joints along a plan.
#[derive(Clone, Debug, PartialEq)]
pub struct Check {
    /// The closest that any joint gets to a limit.
    pub nearest: Near,
    /// Why the plan must not be carried out as it is.
    pub stop: Option<String>,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    pub presses: Vec<Press>,
    /// `None` if there is nothing to check, or the model cannot reach the pose the robot is in.
    pub check: Option<Check>,
}

impl Plan {
    /// Why this plan may not be started.
    pub fn blocked(&self, s: &Settings) -> Option<&str> {
        self.check.as_ref().filter(|_| s.limit_stop)?.stop.as_deref()
    }

    /// The joint that gets close to a limit, if one does.
    pub fn warning(&self, s: &Settings) -> Option<Near> {
        Some(self.check.as_ref()?.nearest).filter(|n| n.margin < s.limit_warn)
    }
}

/// The joint angles at `pose` when coming from `q`, without jumping to another way of reaching it.
fn follow(pose: &Pose, q: &Joints) -> Option<Joints> {
    let mut seed = *q;
    for i in [3, 5] {
        seed[i] = wrap180(seed[i].to_degrees()).to_radians();
    }
    let s = k::solve_from(&k::pose_to_target(pose), &seed);
    s.reachable().then(|| k::unwrap_to(s.q, Some(q)))
}

/// Go through the presses one by one. Moves away from a limit are always fine, so that the robot can get out of there.
fn check(pose: &Pose, start: &Joints, plan: &[Press], s: &Settings) -> Check {
    let first = all(start);
    let mut out = Check { nearest: nearest(start), stop: None };
    let (mut pose, mut q) = (*pose, *start);
    for press in plan {
        let Press::Jog { axis, positive, level } = *press else { continue };
        let size = step_value(level, axis);
        let parts = (size / if axis < 3 { STRIDE.0 } else { STRIDE.1 }).ceil().max(1.0);
        let from = pose[axis];
        for part in 1..=parts as usize {
            pose[axis] = from + size * if positive { 1.0 } else { -1.0 } * part as f64 / parts;
            let Some(next) = follow(&pose, &q) else {
                let n = nearest(&q);
                out.stop = Some(if n.margin < STUCK.max(s.limit_margin) {
                    format!("{} would take J{} to its limit of {:.0}°.", press.label(), n.joint + 1, n.limit)
                } else {
                    format!("{} would go further than the arm reaches.", press.label())
                });
                return out;
            };
            q = next;
            let now = all(&q);
            for n in LIMITED.map(|i| now[i]) {
                if n.margin < out.nearest.margin {
                    out.nearest = n;
                }
            }
            let over = |i: &usize| now[*i].margin < s.limit_margin && now[*i].margin < first[*i].margin - CLOSER;
            if let Some(i) = LIMITED.into_iter().find(over) {
                out.stop = Some(format!("{} would bring {}.", press.label(), now[i].text()));
                return out;
            }
        }
    }
    out
}

/// Plan the presses to `target`. If the shortest way gets too close to a joint limit, look for another order of the
/// presses that does not. `near` are the joint angles the robot had a moment ago.
pub fn plan(pose: &Pose, target: &Target, level: usize, s: &Settings, near: Option<&Joints>) -> Plan {
    plan_limited(pose, target, level, s, near, [0; 6])
}

/// The same, with each axis using steps no larger than `coarsest` (a step level; higher is smaller).
pub fn plan_limited(
    pose: &Pose,
    target: &Target,
    level: usize,
    s: &Settings,
    near: Option<&Joints>,
    coarsest: [usize; 6],
) -> Plan {
    let presses = plan_variant(pose, target, level, s, Variant::USUAL.limited(coarsest));
    if presses.is_empty() {
        return Plan::default();
    }
    let now = k::solve_ik(&k::pose_to_target(pose), near);
    if !now.reachable() {
        return Plan { presses, check: None };
    }
    let first = check(pose, &now.q, &presses, s);
    if first.stop.is_some() && s.limit_stop {
        for v in Variant::others() {
            let other = plan_variant(pose, target, level, s, v.limited(coarsest));
            let c = check(pose, &now.q, &other, s);
            if c.stop.is_none() {
                return Plan { presses: other, check: Some(c) };
            }
        }
    }
    Plan { presses, check: Some(first) }
}

#[cfg(test)]
mod tests {
    use super::*;

    const HOME: Pose = [60.0, 0.0, -18.3, 180.0, -3.0, 0.0];

    fn deg(a: [f64; 6]) -> Joints {
        a.map(f64::to_radians)
    }
    fn to(list: &[(usize, f64)]) -> Target {
        let mut t = [None; 6];
        list.iter().for_each(|(i, v)| t[*i] = Some(*v));
        t
    }

    #[test]
    fn j3_is_the_angle_of_the_forearm() {
        // Leaning the upper arm and bending the elbow back by the same amount keeps the forearm level.
        let q = deg([0.0, 30.0, -30.0, 0.0, 0.0, 0.0]);
        assert!(angles(&q)[2].abs() < 1e-9);
        let height = |q: &Joints| k::forward(q).joint_pos[4].z - k::forward(q).joint_pos[2].z;
        let up = deg([0.0, 30.0, -50.0, 0.0, 0.0, 0.0]);
        assert!(height(&up) > height(&q) && (angles(&up)[2] - 20.0).abs() < 1e-9, "up is positive");
        // Far down: the model's own J3 is nowhere near 230°, but FANUC's is 12° from -132°.
        let n = nearest(&deg([0.0, 60.0, 60.0, 0.0, 30.0, 0.0]));
        assert_eq!((n.joint, n.limit), (2, -132.0));
        assert!((n.margin - 12.0).abs() < 1e-9);
        assert!(nearest(&deg([181.0, 0.0, 0.0, 0.0, 0.0, 0.0])).text().contains("1° beyond"));
    }

    #[test]
    fn j4_and_j6_turn_without_end() {
        for turns in [-3.0, 2.0, 5.0] {
            let q = deg([0.0, 10.0, -10.0, 360.0 * turns + 30.0, 20.0, 360.0 * turns - 40.0]);
            let n = nearest(&q);
            assert!(![3, 5].contains(&n.joint) && n.margin > 0.0, "{turns}: {}", n.text());
            // The solver keeps them where they are instead of holding them to a range.
            let fk = k::forward(&q);
            let s = k::solve_from(&k::ToolTarget { position: fk.tip, rotation: fk.flange_rotation() }, &q);
            assert!(s.reachable(), "{turns}");
            for i in [3, 5] {
                assert!((s.q[i] - q[i]).abs() < 1e-3, "{turns} J{}: {} vs {}", i + 1, s.q[i], q[i]);
            }
        }
        // Many whole turns of Za are still planned and checked.
        let p = plan(&HOME, &to(&[(5, 170.0)]), 0, &Settings::default(), Some(&deg([0.0, 0.0, 0.0, 0.0, 0.0, 1440.0])));
        assert!(p.blocked(&Settings::default()).is_none());
    }

    #[test]
    fn ordinary_moves_are_not_in_the_way() {
        let s = Settings::default();
        for t in [
            to(&[(0, 48.3), (1, 7.2), (2, -10.0), (4, 20.0), (5, -35.0)]),
            to(&[(0, 68.0), (2, 24.0), (4, 0.0)]),
            to(&[(1, 30.0), (5, 45.0)]),
        ] {
            let p = plan(&HOME, &t, 2, &s, None);
            assert_eq!(p.check.as_ref().unwrap().stop, None, "{t:?}");
            assert_eq!(p.presses, crate::planner::plan_presses(&HOME, &t, 2, &s), "the shortest plan");
        }
    }

    #[test]
    fn plans_beyond_the_reach_or_a_limit_are_blocked() {
        let mut s = Settings::default();
        for t in [to(&[(0, 140.0)]), to(&[(2, 120.0)]), to(&[(0, 5.0)])] {
            let p = plan(&HOME, &t, 2, &s, None);
            assert!(p.blocked(&s).is_some(), "{t:?}: {:?}", p.check);
        }
        s.limit_stop = false;
        let p = plan(&HOME, &to(&[(0, 140.0)]), 2, &s, None);
        assert!(p.blocked(&s).is_none() && p.check.unwrap().stop.is_some(), "can be turned off, but still says so");
    }

    #[test]
    fn a_plan_never_passes_the_margin() {
        // Along X, find the furthest target that is allowed, then look at the joints on the way there.
        let s = Settings::default();
        let mut allowed = 0;
        for x in (5..130).step_by(5) {
            let p = plan(&HOME, &to(&[(0, x as f64)]), 2, &s, None);
            if p.blocked(&s).is_none() && !p.presses.is_empty() {
                allowed += 1;
                let q = k::solve_ik(&k::pose_to_target(&[x as f64, 0.0, -18.3, 180.0, -3.0, 0.0]), None);
                assert!(q.reachable() && p.check.unwrap().nearest.margin >= s.limit_margin, "x = {x}");
            }
        }
        assert!((5..24).contains(&allowed), "{allowed} of 25 allowed");
    }

    #[test]
    fn the_way_back_from_a_limit_is_open() {
        let s = Settings::default();
        // J5 at 123° of 125°: turning it further is blocked, turning it back is not.
        let q = deg([0.0, 10.0, 10.0, 0.0, 123.0, 0.0]);
        let fk = k::forward(&q);
        let (w, p, r) = nalgebra::Rotation3::from_matrix_unchecked(fk.flange_rotation()).euler_angles();
        let tip = (fk.tip - k::world_origin()) / crate::common::INCH;
        let pose = [tip.x, tip.y, tip.z, w.to_degrees(), p.to_degrees(), r.to_degrees()];
        let blocked = |step: f64| {
            let p = plan(&pose, &to(&[(4, pose[4] + step)]), 3, &s, Some(&q));
            (p.warning(&s).map(|n| n.joint), p.blocked(&s).map(str::to_owned))
        };
        let (a, b) = (blocked(4.0), blocked(-4.0));
        assert_eq!((a.0, b.0), (Some(4), Some(4)));
        assert!(a.1.is_some() != b.1.is_some(), "{a:?} {b:?}");
    }

    #[test]
    fn checking_is_quick() {
        let s = Settings::default();
        let t = std::time::Instant::now();
        let p = plan(&HOME, &to(&[(0, 20.0), (1, -60.0), (2, 60.0), (3, 90.0), (4, 60.0), (5, 120.0)]), 2, &s, None);
        eprintln!("{:?} for {} presses, {:?}", t.elapsed(), p.presses.len(), p.check);
        assert!(t.elapsed().as_millis() < 500);
    }
}
