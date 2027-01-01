//! Routes through saved waypoints, and files that carry waypoints, routes and objects to other people or computers.
//!
//! A route only names its waypoints, so that moving a waypoint moves the route with it. Running one goes stop by stop:
//! each stop is filled in as the target and the user starts every move, which is checked as any other.
use crate::common::{Pose, Settings};
use crate::config::Waypoint;
use crate::files;
use crate::items::Item;
use crate::limits;
use crate::objects::Object;
use anyhow::{Result, bail, ensure};
use serde::{Deserialize, Serialize};
use std::path::Path;

const FORMAT: &str = "r08-twin-setup";
const MAX_FILE: u64 = 4 * 1024 * 1024;

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Route {
    pub name: String,
    /// Names of waypoints, in order.
    pub stops: Vec<String>,
}

impl Route {
    /// The waypoints of the stops, or the name of the first one that no longer exists.
    pub fn resolve<'a>(&self, waypoints: &'a [Waypoint]) -> Result<Vec<&'a Waypoint>, String> {
        self.stops.iter().map(|s| waypoints.iter().find(|w| w.name == *s).ok_or_else(|| s.clone())).collect()
    }
}

/// What the joint-limit check says about one leg of a route.
#[derive(Clone, Debug, PartialEq)]
pub enum Leg {
    /// The robot is already there.
    There,
    Clear,
    /// Comes this close to a limit (a joint and degrees), but may go.
    Close(String),
    /// Would come too close to a limit; with the limits off in the settings it only warns.
    Blocked(String),
    /// The model cannot reach where the leg starts, so the joints could not be checked.
    Unchecked,
}

impl Leg {
    pub fn blocks(&self) -> bool {
        matches!(self, Leg::Blocked(_))
    }

    pub fn text(&self) -> String {
        match self {
            Leg::There => "already there".into(),
            Leg::Clear => "clear of the joint limits".into(),
            Leg::Close(n) => format!("brings {n}"),
            Leg::Blocked(why) => format!("too close to a joint limit: {why}"),
            Leg::Unchecked => "the model cannot follow this leg, so its joints were not checked".into(),
        }
    }
}

/// Check every leg, the first one from `start` if the pose is known. Legs are planned at the panel step `level`; the
/// real move is planned and checked again when it starts.
pub fn check_legs(start: Option<Pose>, stops: &[Pose], level: usize, s: &Settings) -> Vec<Option<Leg>> {
    let froms = std::iter::once(start).chain(stops.iter().map(|p| Some(*p)));
    froms
        .zip(stops)
        .map(|(from, to)| {
            let plan = limits::plan(&from?, &to.map(Some), level, s, None);
            Some(if plan.presses.is_empty() {
                Leg::There
            } else {
                match &plan.check {
                    None => Leg::Unchecked,
                    Some(c) if c.stop.is_some() && s.limit_stop => Leg::Blocked(c.stop.clone().unwrap()),
                    Some(c) if c.stop.is_some() => Leg::Close(c.nearest.text()),
                    Some(_) => match plan.warning(s) {
                        Some(n) => Leg::Close(n.text()),
                        None => Leg::Clear,
                    },
                }
            })
        })
        .collect()
}

// ------------------------------------------------------------------ preview

/// One moment of a route played on the twin: from `t` seconds into it, the robot stands at `pose`, joints `q` if the
/// model can follow, on the way to stop `stop` (counted from 0).
#[derive(Clone, Debug, PartialEq)]
pub struct Moment {
    pub t: f64,
    pub pose: Pose,
    pub q: Option<crate::kinematics::Joints>,
    pub stop: usize,
}

/// A route played press by press, how long it should take, and what to look out for on the way.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Preview {
    pub moments: Vec<Moment>,
    pub total: f64,
    /// Each with the time it is at.
    pub warnings: Vec<(f64, String)>,
}

impl Preview {
    /// Where the robot is at `t` seconds in: the last moment begun by then.
    pub fn at(&self, t: f64) -> Option<&Moment> {
        let i = self.moments.partition_point(|m| m.t <= t);
        self.moments.get(i.saturating_sub(1))
    }
}

/// How near (inches, degrees) a place where the robot refused a press counts as near.
const REFUSED_NEAR: (f64, f64) = (2.0, 10.0);

/// Play the route from `start` (or its first stop) through `stops`, press by press as the planner would press them,
/// timed by the robot's speeds with at least the bot's time between two presses. On the way: legs too close to a joint
/// limit, poses the model cannot follow, and places near where the robot refused a press before (`refused`: when,
/// which button, where).
pub fn preview(
    start: Option<Pose>,
    stops: &[Pose],
    level: usize,
    s: &Settings,
    refused: &[(String, String, Pose)],
) -> Preview {
    let Some(first) = start.or_else(|| stops.first().copied()) else { return Preview::default() };
    let mut out = Preview::default();
    let mut pose = first;
    let mut q =
        crate::limits::follow(&pose, &crate::kinematics::solve_ik(&crate::kinematics::pose_to_target(&pose), None).q);
    let (mut t, mut level) = (0.0, level);
    out.moments.push(Moment { t, pose, q, stop: 0 });
    let mut warned_refusal: Vec<usize> = Vec::new();
    let mut lost = false;
    for (stop, to) in stops.iter().enumerate() {
        let plan = limits::plan(&pose, &to.map(Some), level, s, q.as_ref());
        if let Some(c) = &plan.check
            && let Some(why) = &c.stop
        {
            out.warnings.push((t, format!("Leg to stop {}: too close to a joint limit: {why}", stop + 1)));
        }
        let moves = crate::timing::joint_moves(&pose, q.as_ref(), &plan.presses);
        for (press, moved) in plan.presses.iter().zip(&moves) {
            match *press {
                crate::planner::Press::Step { level: l, .. } => level = l,
                crate::planner::Press::Jog { axis, positive, level: l } => {
                    level = l;
                    let by = crate::planner::step_value(l, axis) * if positive { 1.0 } else { -1.0 };
                    pose = crate::common::jogged(&pose, axis, by);
                    q = q.and_then(|q| crate::limits::follow(&pose, &q));
                    if q.is_none() && !lost {
                        lost = true;
                        out.warnings
                            .push((t, format!("On the way to stop {}: the model cannot follow the arm", stop + 1)));
                    }
                }
            }
            t += crate::timing::estimate(press, moved.as_ref()).max(s.press_gap);
            out.moments.push(Moment { t, pose, q, stop });
            for (k, (when, button, at)) in refused.iter().enumerate() {
                let near = (0..3).all(|i| (pose[i] - at[i]).abs() <= REFUSED_NEAR.0)
                    && (3..6).all(|i| crate::common::wrap180(pose[i] - at[i]).abs() <= REFUSED_NEAR.1);
                if near && !warned_refusal.contains(&k) {
                    warned_refusal.push(k);
                    out.warnings.push((t, format!("Near where the robot refused {button} on {when} UTC")));
                }
            }
        }
    }
    out.total = t;
    out
}

// ------------------------------------------------------------------ files

/// Waypoints, routes and objects, as they go into a file.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Setup {
    #[serde(default)]
    pub waypoints: Vec<Waypoint>,
    #[serde(default)]
    pub routes: Vec<Route>,
    #[serde(default)]
    pub objects: Vec<Object>,
    #[serde(default)]
    pub items: Vec<Item>,
}

#[derive(Serialize, Deserialize)]
struct File {
    format: String,
    version: u32,
    #[serde(flatten)]
    setup: Setup,
}

impl Setup {
    pub fn to_json(&self) -> String {
        let f = File { format: FORMAT.into(), version: 1, setup: self.clone() };
        serde_json::to_string_pretty(&f).expect("a setup can always be written")
    }

    pub fn from_json(text: &str) -> Result<Self> {
        let f: File = serde_json::from_str(text).map_err(|e| anyhow::anyhow!("this is not a waypoints file: {e}"))?;
        ensure!(f.format == FORMAT, "this is not a waypoints file");
        ensure!(f.version == 1, "this file is from a newer version of R08 Twin");
        let s = f.setup;
        for w in &s.waypoints {
            ensure!(!w.name.trim().is_empty(), "a waypoint has no name");
            ensure!(w.pose.iter().all(|v| v.is_finite()), "waypoint “{}” is not a pose", w.name);
        }
        for o in &s.objects {
            if !o.points().iter().flatten().all(|v| v.is_finite()) || o.size().is_none() {
                bail!("object “{}” is not a shape", o.name());
            }
        }
        for i in &s.items {
            ensure!(!i.name.trim().is_empty(), "an item has no name");
            let coords = match &i.taught {
                crate::items::Taught::Spike { pose } => pose.to_vec(),
                crate::items::Taught::Hole { ends: [a, b] } => {
                    ensure!(a != b, "item “{}” has both hole ends at the same point", i.name);
                    a.iter().chain(b.iter()).copied().collect::<Vec<f64>>()
                }
            };
            ensure!(coords.iter().all(|v| v.is_finite()), "item “{}” is not taught", i.name);
            ensure!(i.depth.is_finite() && i.depth > 0.0, "item “{}” has no depth", i.name);
        }
        for r in &s.routes {
            ensure!(!r.name.trim().is_empty(), "a route has no name");
            if let Err(missing) = r.resolve(&s.waypoints) {
                bail!("route “{}” goes to “{missing}”, which is not in the file", r.name);
            }
        }
        Ok(s)
    }

    pub fn is_empty(&self) -> bool {
        self.waypoints.is_empty() && self.routes.is_empty() && self.objects.is_empty() && self.items.is_empty()
    }

    /// Add what `other` has and this lacks. Nothing is replaced: something with a name that is taken by something
    /// else gets a number, and routes follow their waypoints' new names. Returns how many of each were added.
    pub fn merge(&mut self, other: Setup) -> [usize; 4] {
        let ([w, o, i], routes) = self.merge_points(other);
        let mut r = 0;
        for route in routes {
            if self.routes.iter().any(|x| x.stops == route.stops && same_name(&x.name, &route.name)) {
                continue;
            }
            let name = free_name(&route.name, |n| self.routes.iter().any(|x| x.name == n));
            self.routes.push(Route { name, ..route });
            r += 1;
        }
        [w, r, o, i]
    }

    /// Add the waypoints and objects of `other` that this lacks, as [`Setup::merge`] does, and give back its routes
    /// with their stops named as the waypoints are called here. Returns how many waypoints and objects were added.
    pub fn merge_points(&mut self, mut other: Setup) -> ([usize; 3], Vec<Route>) {
        let mut added = [0; 3];
        let mut called = std::collections::HashMap::new();
        for w in other.waypoints {
            // Already here, perhaps under the number it got when the same file was imported before.
            let known = self.waypoints.iter().find(|x| x.pose == w.pose && same_name(&x.name, &w.name));
            let name = match known {
                Some(x) => x.name.clone(),
                None => free_name(&w.name, |n| self.waypoints.iter().any(|x| x.name == n)),
            };
            called.insert(w.name.clone(), name.clone());
            if known.is_none() {
                self.waypoints.push(Waypoint { name, ..w });
                added[0] += 1;
            }
        }
        // All at once, as a new name can be the old name of another of their waypoints.
        for s in other.routes.iter_mut().flat_map(|r| &mut r.stops) {
            if let Some(name) = called.get(s) {
                s.clone_from(name);
            }
        }
        for mut o in other.objects {
            let mut renamed = o.clone();
            let known = self.objects.iter().any(|x| {
                *renamed.name_mut() = x.name().to_owned();
                *x == renamed && same_name(x.name(), o.name())
            });
            if known {
                continue;
            }
            *o.name_mut() = free_name(o.name(), |n| self.objects.iter().any(|x| x.name() == n));
            self.objects.push(o);
            added[1] += 1;
        }
        for mut i in other.items {
            // Already here, perhaps under the number it got when the same file was imported before.
            let known =
                self.items.iter().any(|x| x.taught == i.taught && x.depth == i.depth && same_name(&x.name, &i.name));
            if known {
                continue;
            }
            i.name = free_name(&i.name, |n| self.items.iter().any(|x| x.name == n));
            self.items.push(i);
            added[2] += 1;
        }
        (added, other.routes)
    }
}

const KIND: files::Kind = files::Kind { what: "Waypoints, objects and items", fallback_name: "r08-setup", ext: "json" };

/// Ask where to save `setup`. Without a file dialog it goes into `fallback`. Blocks until the user has answered.
pub fn export(setup: &Setup, fallback: &Path) -> Result<files::Done<Setup>> {
    files::save(&KIND, "R08 setup", setup.to_json().as_bytes(), fallback)
}

/// Ask for a file and read it. Blocks until the user has answered.
pub fn import() -> Result<files::Done<Setup>> {
    match files::open(&KIND)? {
        Some(path) => read(&path).map(|s| files::Done::Opened(s.into())),
        None => Ok(files::Done::Cancelled),
    }
}

pub fn read(path: &Path) -> Result<Setup> {
    Setup::from_json(&files::read_small(path, MAX_FILE, "a waypoints file")?)
}

/// `have` is `wanted`, or `wanted` with a number that [`free_name`] gave it.
fn same_name(have: &str, wanted: &str) -> bool {
    let wanted = wanted.trim();
    have == wanted
        || have
            .strip_prefix(wanted)
            .and_then(|r| r.strip_prefix(" ("))
            .and_then(|r| r.strip_suffix(')'))
            .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

/// `wanted`, or with the first number after it that is not taken.
pub fn free_name(wanted: &str, taken: impl Fn(&str) -> bool) -> String {
    let wanted = wanted.trim();
    (1..).map(|n| if n == 1 { wanted.to_owned() } else { format!("{wanted} ({n})") }).find(|n| !taken(n)).unwrap()
}

/// Stops spread around `p`, up to 18 in sideways and 18 in up, never lower, as far as `keep` allows: wide apart, so
/// that a camera's clicks there are near and far from it. Each is reached from the one before, nearest first, and every
/// leg is clear of the joint limits.
pub fn spread_stops(p: Pose, keep: impl Fn(&Pose) -> bool, level: usize, s: &Settings) -> Vec<Pose> {
    // Inches across, along and up.
    const SPREAD: [[f64; 3]; 13] = [
        [18.0, 18.0, 0.0],
        [18.0, -18.0, 0.0],
        [-18.0, -18.0, 0.0],
        [-18.0, 18.0, 0.0],
        [18.0, 0.0, 9.0],
        [0.0, -18.0, 9.0],
        [-18.0, 0.0, 9.0],
        [0.0, 18.0, 9.0],
        [18.0, 18.0, 18.0],
        [18.0, -18.0, 18.0],
        [-18.0, -18.0, 18.0],
        [-18.0, 18.0, 18.0],
        [0.0, 0.0, 9.0],
    ];
    let mut left: Vec<Pose> =
        SPREAD.iter().map(|d| [p[0] + d[0], p[1] + d[1], p[2] + d[2], p[3], p[4], p[5]]).filter(|q| keep(q)).collect();
    let (mut from, mut stops) = (p, Vec::new());
    loop {
        left.sort_by(|a, b| {
            let d = |q: &Pose| (0..3).map(|i| (q[i] - from[i]).powi(2)).sum::<f64>();
            d(a).total_cmp(&d(b))
        });
        let next = left.iter().position(|to| {
            let leg = check_legs(Some(from), &[*to], level, s);
            matches!(leg.first(), Some(Some(Leg::Clear | Leg::Close(_))))
        });
        let Some(i) = next else { break };
        from = left.remove(i);
        stops.push(from);
    }
    stops
}

/// Stops swung round the base to 42° each side, as far as J1's limits allow with room to spare, in and out of where `p` is and never lower, with the
/// tool held as it is but for a little pitch: so that a camera's pictures of the arm cover the whole of where it goes.
/// They sweep from the end nearer `p`, each reached from the one before clear of the joint limits; any that cannot be
/// are left out.
pub fn sweep_stops(p: Pose, level: usize, s: &Settings) -> Vec<Pose> {
    // Degrees round the base, inches out from where `p` is, inches up, degrees of pitch.
    const SWEEP: [[f64; 4]; 14] = [
        [-42.0, 0.0, 0.0, 0.0],
        [-42.0, -12.0, 10.0, 0.0],
        [-28.0, 10.0, 4.0, 0.0],
        [-28.0, -8.0, 16.0, 0.0],
        [-14.0, 0.0, 8.0, 25.0],
        [-14.0, -12.0, 0.0, 0.0],
        [0.0, 10.0, 0.0, 0.0],
        [0.0, 0.0, 14.0, -25.0],
        [14.0, -10.0, 6.0, 0.0],
        [14.0, 8.0, 0.0, 0.0],
        [28.0, 0.0, 12.0, 0.0],
        [28.0, -12.0, 0.0, 0.0],
        [42.0, 6.0, 6.0, 0.0],
        [42.0, -6.0, 18.0, 0.0],
    ];
    let out = p[0].hypot(p[1]);
    let mut sweep: Vec<Pose> = SWEEP
        .iter()
        .map(|d| {
            let (r, round) = (out + d[1], d[0].to_radians());
            [r * round.cos(), r * round.sin(), p[2] + d[2], p[3], p[4] + d[3], p[5]]
        })
        .collect();
    if p[1].atan2(p[0]) > 0.0 {
        sweep.reverse();
    }
    let mut from = p;
    sweep
        .into_iter()
        .filter(|to| {
            let leg = check_legs(Some(from), &[*to], level, s);
            let ok = matches!(leg.first(), Some(Some(Leg::Clear | Leg::Close(_) | Leg::There)));
            if ok {
                from = *to;
            }
            ok
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::items::Taught;

    #[test]
    fn a_route_plays_press_by_press_to_its_last_stop() {
        let s = Settings::default();
        let home = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];
        let stops = [[66.0, 0.0, -18.0, 180.0, -3.0, 0.0], [66.0, 4.0, -12.0, 180.0, -3.0, 0.0]];
        let p = preview(Some(home), &stops, 1, &s, &[]);
        assert!(p.total > 0.0 && p.moments.windows(2).all(|w| w[0].t <= w[1].t), "{p:?}");
        let last = p.moments.last().unwrap();
        assert!((0..3).all(|i| (last.pose[i] - stops[1][i]).abs() < 0.2), "ends at {:?}", last.pose);
        assert_eq!(last.stop, 1);
        assert!(p.moments.iter().all(|m| m.q.is_some()), "the model follows it all");
        assert_eq!(p.at(-1.0).map(|m| m.pose), Some(home));
        assert_eq!(p.at(p.total + 1.0), Some(last));
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        // Where the robot once refused a press, on the way.
        let refused = [("2026-12-08 21:38:12".to_owned(), "Y+".to_owned(), [66.0, 2.0, -15.0, 180.0, -3.0, 0.0])];
        let p = preview(Some(home), &stops, 1, &s, &refused);
        assert_eq!(p.warnings.len(), 1, "{:?}", p.warnings);
        assert!(p.warnings[0].1.contains("refused Y+ on 2026-12-08 21:38:12"), "{:?}", p.warnings);
    }

    #[test]
    fn the_sweep_goes_well_round_the_base_never_lower() {
        let s = Settings::default();
        for p in [
            [55.0, -10.0, 0.0, 180.0, 0.0, 0.0],
            [60.0, 0.0, 16.0, 180.0, 0.0, 0.0],
            [45.2, -45.8, -14.6, 180.0, 12.0, 0.0],
        ] {
            let stops = sweep_stops(p, 1, &s);
            let round: Vec<f64> = stops.iter().map(|q| q[1].atan2(q[0]).to_degrees()).collect();
            eprintln!("{} stops from {p:?}, round {round:.0?}", stops.len());
            assert!(stops.len() >= 12, "only {} of 14 stops", stops.len());
            let (lo, hi) =
                (round.iter().copied().fold(f64::MAX, f64::min), round.iter().copied().fold(f64::MIN, f64::max));
            assert!(lo <= -40.0 && hi >= 40.0, "round {lo:.0}° to {hi:.0}°");
            assert!(stops.iter().all(|q| q[2] >= p[2] && q[3] == p[3] && q[5] == p[5]), "never lower");
            let mut from = p;
            for q in &stops {
                let leg = check_legs(Some(from), &[*q], 1, &s);
                assert!(matches!(leg[0], Some(Leg::Clear | Leg::Close(_) | Leg::There)), "{leg:?}");
                from = *q;
            }
        }
    }

    #[test]
    fn spread_stops_go_wide_never_lower_and_every_leg_is_clear() {
        let s = Settings::default();
        let p = [60.0, 0.0, 10.0, 180.0, 0.0, 0.0];
        let stops = spread_stops(p, |_| true, 1, &s);
        assert!(stops.len() >= 8, "only {} of 13 stops from a roomy pose", stops.len());
        assert!(stops.iter().all(|q| q[2] >= p[2] && q[3..] == p[3..]), "never lower, and the angle kept");
        let span = |i: usize| {
            stops.iter().map(|q| q[i]).fold(f64::MIN, f64::max) - stops.iter().map(|q| q[i]).fold(f64::MAX, f64::min)
        };
        assert!(span(0) >= 30.0 && span(1) >= 30.0 && span(2) >= 9.0, "spread out");
        let legs = check_legs(Some(p), &stops, 1, &s);
        assert!(legs.iter().all(|l| matches!(l, Some(Leg::Clear | Leg::Close(_)))), "{legs:?}");
        // What the camera cannot see is left out.
        let seen = spread_stops(p, |q| q[0] > p[0], 1, &s);
        assert!(!seen.is_empty() && seen.iter().all(|q| q[0] > p[0]));
    }

    fn wp(name: &str, x: f64) -> Waypoint {
        Waypoint { name: name.into(), pose: [x, 0.0, -18.0, 180.0, -3.0, 0.0] }
    }

    fn plate(name: &str) -> Object {
        Object::Plate {
            name: name.into(),
            pts: vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [5.0, 8.0, 0.0]],
            thickness: 0.5,
        }
    }

    fn item(name: &str) -> Item {
        Item { name: name.into(), taught: Taught::Hole { ends: [[60.0, 0.0, -18.0], [62.0, 0.0, -18.0]] }, depth: 1.0 }
    }

    #[test]
    fn a_route_names_its_waypoints() {
        let ws = [wp("a", 60.0), wp("b", 70.0)];
        let r = Route { name: "r".into(), stops: vec!["b".into(), "a".into(), "b".into()] };
        let found: Vec<f64> = r.resolve(&ws).unwrap().iter().map(|w| w.pose[0]).collect();
        assert_eq!(found, [70.0, 60.0, 70.0]);
        assert_eq!(Route { stops: vec!["c".into()], ..r }.resolve(&ws), Err("c".into()));
    }

    #[test]
    fn legs_are_checked_from_the_robot_and_then_stop_to_stop() {
        let s = Settings::default();
        let (a, b) = (wp("a", 60.0).pose, wp("b", 66.0).pose);
        let legs = check_legs(Some(a), &[a, b, a], 2, &s);
        assert_eq!(legs[0], Some(Leg::There));
        assert!(legs[1..].iter().all(|l| matches!(l, Some(Leg::Clear | Leg::Close(_)))), "{legs:?}");
        assert_eq!(check_legs(None, &[a, b], 2, &s)[0], None, "where the robot is now is not known");
        // Straight down through the floor of the robot's reach.
        let deep = [60.0, 0.0, -400.0, 180.0, -3.0, 0.0];
        let legs = check_legs(Some(a), &[deep], 2, &s);
        assert!(matches!(&legs[0], Some(Leg::Blocked(_) | Leg::Unchecked)), "{legs:?}");
    }

    #[test]
    fn a_file_brings_only_what_is_new_and_replaces_nothing() {
        let theirs = Setup {
            waypoints: vec![wp("a", 60.0), wp("b", 99.0)],
            routes: vec![Route { name: "tour".into(), stops: vec!["a".into(), "b".into()] }],
            objects: vec![plate("Plate 1")],
            items: vec![item("Bolt 1")],
        };
        let text = theirs.to_json();
        assert_eq!(Setup::from_json(&text).unwrap(), theirs);

        let mut mine = Setup {
            waypoints: vec![wp("a", 60.0), wp("b", 70.0)],
            routes: vec![],
            objects: vec![],
            items: vec![item("Bolt 1")],
        };
        assert_eq!(mine.merge(theirs.clone()), [1, 1, 1, 0], "my Bolt 1 is their Bolt 1");
        assert_eq!(mine.waypoints[2], wp("b (2)", 99.0), "their b is not my b");
        assert_eq!(mine.routes[0].stops, ["a", "b (2)"], "the route still goes to their b");
        assert_eq!(mine.merge(theirs), [0, 0, 0, 0], "the same file again adds nothing");
        let mut other = plate("Plate 1");
        if let Object::Plate { thickness, .. } = &mut other {
            *thickness = 2.0;
        }
        mine.merge(Setup { objects: vec![other], ..Default::default() });
        assert_eq!(mine.objects[1].name(), "Plate 1 (2)");
        // A route can also be taken on its own, to go into a route of mine or under a new name.
        let mut mine = Setup { waypoints: vec![wp("b", 70.0)], ..Default::default() };
        let (added, routes) = mine.merge_points(Setup::from_json(&text).unwrap());
        assert_eq!(
            (added, routes[0].stops.clone()),
            ([2, 1, 1], vec!["a".to_owned(), "b (2)".to_owned()]),
            "their Bolt 1 is new here"
        );
        assert!(mine.routes.is_empty(), "the route is left to the caller");
        // Their "b" becomes "b (2)", which is also the name of another of theirs, which becomes "b (3)".
        let two = Setup {
            waypoints: vec![wp("b", 1.0), wp("b (2)", 2.0)],
            routes: vec![Route { name: "r".into(), stops: vec!["b".into(), "b (2)".into()] }],
            objects: vec![],
            items: vec![],
        };
        let mut mine = Setup { waypoints: vec![wp("b", 70.0)], ..Default::default() };
        let (_, routes) = mine.merge_points(two);
        let poses: Vec<f64> = routes[0].resolve(&mine.waypoints).unwrap().iter().map(|w| w.pose[0]).collect();
        assert_eq!(poses, [1.0, 2.0]);
        assert!(same_name("b (12)", "b") && !same_name("b (x)", "b") && !same_name("bb", "b"));
    }

    #[test]
    fn bad_files_are_refused() {
        let good = Setup {
            waypoints: vec![wp("a", 60.0)],
            routes: vec![Route { name: "r".into(), stops: vec!["a".into()] }],
            objects: vec![plate("p")],
            items: vec![item("Bolt 1")],
        }
        .to_json();
        assert!(Setup::from_json(&good).is_ok());
        for (from, to) in [
            (FORMAT, "r08-twin-bindings"),
            ("\"version\": 1", "\"version\": 2"),
            ("\"name\": \"a\"", "\"name\": \" \""),
            ("\"stops\": [\n        \"a\"", "\"stops\": [\n        \"z\""),
            ("60.0", "1e999"),
        ] {
            assert!(good.contains(from), "{from}");
            assert!(Setup::from_json(&good.replace(from, to)).is_err(), "{from}");
        }
        assert!(Setup::from_json("[]").is_err());
        // An item with no name, a hole that is not taught, both ends of a hole at the same point, or no depth.
        let base = Setup { items: vec![item("Bolt 1")], ..Default::default() }.to_json();
        for (from, to) in [
            ("\"name\": \"Bolt 1\"", "\"name\": \" \""),
            ("\"ends\"", "\"bogus\""),
            ("60.0", "62.0"),
            ("\"depth\": 1.0", "\"depth\": 0.0"),
        ] {
            assert!(base.contains(from), "{from}");
            assert!(Setup::from_json(&base.replace(from, to)).is_err(), "{from}");
        }
    }

    #[test]
    fn an_item_that_shares_a_name_comes_in_renamed() {
        let mut mine = Setup { items: vec![item("Bolt 1")], ..Default::default() };
        let deeper = Item { depth: 2.0, ..item("Bolt 1") };
        let theirs = Setup { items: vec![deeper.clone()], ..Default::default() };
        assert_eq!(mine.merge(theirs.clone()), [0, 0, 0, 1], "their Bolt 1 is not my Bolt 1");
        assert_eq!(mine.items[0], item("Bolt 1"), "mine is kept as it was");
        assert_eq!(mine.items[1], Item { name: "Bolt 1 (2)".into(), ..deeper });
        assert_eq!(mine.merge(theirs), [0, 0, 0, 0], "the same file again knows it as Bolt 1 (2)");
        // A third Bolt 1, different again, takes the next free name.
        let third = Item { depth: 3.0, ..item("Bolt 1") };
        mine.merge(Setup { items: vec![third], ..Default::default() });
        assert_eq!(mine.items[2].name, "Bolt 1 (3)");
    }
}
