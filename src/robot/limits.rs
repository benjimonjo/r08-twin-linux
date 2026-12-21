//! Joint limits: how close a pose is to them, and plans that stay away from them.
//!
//! The joint angles are worked out from the read-out with the model, so they are estimates. J4 and J6 turn without end,
//! so they have no limits here: no warning and no reason to stop.
use crate::common::{INCH, Pose, Settings, Target, wrap180};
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

/// Joint angles in degrees, as the limits are given: J3 against the upper arm.
pub fn angles(q: &Joints) -> [f64; 6] {
    q.map(f64::to_degrees)
}

/// The box the robot's controller keeps the tool tip in, in the panel's inches: lowest and highest X, Y and Z.
pub const REACH_BOX: [(f64, f64); 3] = [(0.8 / INCH, 2.6 / INCH), (-1.5 / INCH, 1.5 / INCH), (-0.8 / INCH, 2.5 / INCH)];

/// How far (inches) the tool tip at `pose` is outside [`REACH_BOX`]; 0 inside.
pub fn outside_box(pose: &Pose) -> f64 {
    (0..3).map(|i| (REACH_BOX[i].0 - pose[i]).max(pose[i] - REACH_BOX[i].1).max(0.0)).fold(0.0, f64::max)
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
pub fn follow(pose: &Pose, q: &Joints) -> Option<Joints> {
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
        let from = pose;
        for part in 1..=parts as usize {
            let before = outside_box(&pose);
            pose = crate::common::jogged(&from, axis, size * if positive { 1.0 } else { -1.0 } * part as f64 / parts);
            // The controller does not go outside its box; moving back towards it is fine.
            if axis < 3 && outside_box(&pose) > before.max(0.0) + 1e-6 {
                out.stop = Some(format!("{} would take the tool outside the robot's box.", press.label()));
                return out;
            }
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

/// Somewhere near `pose` to do the turns of `target` that the robot refused here: the X, Y and Z (inches) where the arm,
/// by the model, has the most room to its joint limits both before and after the turns, inside the controller's box,
/// and that the planned moves there and on to the target are allowed, at least 5 in from the places in `avoid`, where it
/// was refused before. None if there is no such place close by.
pub fn turn_place(
    pose: &Pose,
    target: &Target,
    s: &Settings,
    near: Option<&Joints>,
    avoid: &[[f64; 3]],
) -> Option<[f64; 3]> {
    let turned: [f64; 3] = std::array::from_fn(|i| target[i + 3].unwrap_or(pose[i + 3]));
    let room = |xyz: [f64; 3], angles: [f64; 3], seed: Option<&Joints>| -> Option<(f64, Joints)> {
        let p = [xyz[0], xyz[1], xyz[2], angles[0], angles[1], angles[2]];
        let ik = k::solve_ik(&k::pose_to_target(&p), seed);
        ik.reachable().then(|| (nearest(&ik.q).margin, ik.q))
    };
    let here = [pose[0], pose[1], pose[2]];
    let mut places: Vec<(f64, [f64; 3])> = Vec::new();
    for dz in [0.0, 6.0, 12.0, 18.0] {
        for dx in [-12.0, -6.0, 0.0, 6.0, 12.0] {
            for dy in [-12.0, -6.0, 0.0, 6.0, 12.0] {
                let xyz = [here[0] + dx, here[1] + dy, here[2] + dz];
                let far = |a: &[f64; 3]| (0..3).map(|i| (a[i] - xyz[i]).powi(2)).sum::<f64>() >= 25.0;
                if !far(&here) || !avoid.iter().all(far) {
                    continue;
                }
                let probe = [xyz[0], xyz[1], xyz[2], 0.0, 0.0, 0.0];
                if outside_box(&probe) > 0.0 {
                    continue;
                }
                let Some((before, q)) = room(xyz, [pose[3], pose[4], pose[5]], near) else { continue };
                let Some((after, _)) = room(xyz, turned, Some(&q)) else { continue };
                let worst = before.min(after);
                if worst >= s.limit_warn {
                    // More room counts most, then being away from where it was refused, so that each try is somewhere
                    // new; a shorter way round breaks ties.
                    let away = avoid.iter().map(|a| (0..3).map(|i| (a[i] - xyz[i]).powi(2)).sum::<f64>().sqrt());
                    let away = away.fold(18.0, f64::min);
                    places.push((worst.min(45.0) + 0.8 * away - 0.3 * (dx * dx + dy * dy + dz * dz).sqrt(), xyz));
                }
            }
        }
    }
    places.sort_by(|a, b| b.0.total_cmp(&a.0));
    places.into_iter().take(6).map(|(_, xyz)| xyz).find(|xyz| {
        let mut via = *target;
        (via[0], via[1], via[2]) = (Some(xyz[0]), Some(xyz[1]), Some(xyz[2]));
        let there = plan(pose, &via, 0, s, near);
        let mut at = *pose;
        at[..3].copy_from_slice(xyz);
        at[3..].copy_from_slice(&turned);
        there.blocked(s).is_none() && plan(&at, target, 0, s, None).blocked(s).is_none()
    })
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
    fn the_limits_are_the_controllers() {
        // J3 counts against the upper arm, as the controller's settings do: bending the elbow alone changes it.
        let q = deg([0.0, 30.0, -30.0, 0.0, 0.0, 0.0]);
        assert!((angles(&q)[2] + 30.0).abs() < 1e-9);
        let n = nearest(&deg([0.0, 10.0, 75.0, 0.0, 30.0, 0.0]));
        assert_eq!((n.joint, n.limit), (2, 85.0));
        assert!((n.margin - 10.0).abs() < 1e-9);
        // J1 turns only 50° either way.
        assert!(nearest(&deg([51.0, 0.0, 0.0, 0.0, 0.0, 0.0])).text().contains("1° beyond"));
    }

    #[test]
    fn the_tool_stays_in_the_controllers_box() {
        assert_eq!(outside_box(&HOME), 0.0);
        assert!((outside_box(&[20.0, 0.0, 0.0, 180.0, 0.0, 0.0]) - (0.8 / INCH - 20.0)).abs() < 1e-9);
        let s = Settings::default();
        // From inside, a move out of the box is stopped; from outside, a move back in is not.
        let out = plan(&[60.0, 0.0, -29.0, 180.0, -3.0, 0.0], &to(&[(2, -34.0)]), 2, &s, None);
        assert!(out.check.and_then(|c| c.stop).is_some_and(|w| w.contains("box")));
        let back = plan(&[60.0, 0.0, -33.0, 180.0, -3.0, 0.0], &to(&[(2, -29.0)]), 2, &s, None);
        assert!(back.check.and_then(|c| c.stop).is_none_or(|w| !w.contains("box")));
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
        // J5 at 118° of 120°: turning it further is blocked, turning it back is not.
        let q = deg([0.0, 10.0, 10.0, 0.0, 118.0, 0.0]);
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
