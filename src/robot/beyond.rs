//! Where the robot was seen past the model's limits: a joint past the controller's limits as this model has them, or
//! the tool tip outside the box the controller is taken to keep it in. Each time it goes past, the furthest place is
//! kept, one line each in a file of its own, so the limits can be put right.
use crate::common::{AXES, Pose, UNITS};
use crate::kinematics::Joints;
use crate::limits;
use std::io::Write;
use std::path::Path;

/// The file's name, in the settings' folder.
pub const FILE: &str = "beyond.txt";
/// Past a limit by less than this (degrees, or inches outside the box) is the numbers flickering at it.
const LEAST: f64 = 0.5;
/// Times past the limits kept in the app.
const KEEP: usize = 100;

/// How far past the limits the robot is at a pose, in words, and how far, in degrees or inches; none within them.
pub fn past(pose: &Pose, q: &Joints) -> Option<(String, f64)> {
    let joint = limits::nearest(q);
    let joint = (-joint.margin >= LEAST).then(|| (joint.text(), -joint.margin));
    let outside = (0..3)
        .map(|i| {
            let (lo, hi) = limits::REACH_BOX[i];
            let by = (lo - pose[i]).max(pose[i] - hi);
            let side = if pose[i] < lo { lo } else { hi };
            (i, by, side)
        })
        .filter(|&(_, by, _)| by >= LEAST)
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .map(|(i, by, side)| {
            (format!("{} {by:.1} in outside the box ({:+.1} of {side:+.1} in)", AXES[i], pose[i]), by)
        });
    match (joint, outside) {
        (Some(j), Some(b)) => Some((format!("{}; {}", j.0, b.0), j.1.max(b.1))),
        (j, b) => j.or(b),
    }
}

/// One time past the limits: when it began and ended, and the furthest place.
#[derive(Clone, Debug, PartialEq)]
pub struct Excursion {
    /// Seconds since 1970.
    pub since: u64,
    pub until: u64,
    pub what: String,
    pub by: f64,
    pub pose: Pose,
    pub q: Joints,
}

impl Excursion {
    pub fn line(&self) -> String {
        let pose = (0..6)
            .map(|i| format!("{} {:+.1}{}", AXES[i], self.pose[i], UNITS[i].trim()))
            .collect::<Vec<_>>()
            .join(", ");
        let joints =
            self.q.iter().enumerate().map(|(i, a)| format!("J{} {:+.1}°", i + 1, a.to_degrees())).collect::<Vec<_>>();
        format!(
            "{} UTC  ·  {:.0} s  ·  furthest: {}  ·  at {pose}  ·  {}",
            crate::refusals::utc(self.since),
            self.until.saturating_sub(self.since),
            self.what,
            joints.join(", ")
        )
    }
}

/// Watches the poses read for times past the limits.
#[derive(Default)]
pub struct Watch {
    pub now: Option<Excursion>,
    /// The newest ones over, as lines.
    pub lines: Vec<String>,
}

pub enum Seen {
    /// Within the limits, as before.
    Within,
    /// Just gone past them.
    Began(String),
    Going,
    /// Back within them: the time past them, to keep.
    Ended(Excursion),
}

impl Watch {
    /// A pose read at `wall` seconds since 1970, with the joints the twin is drawn at.
    pub fn look(&mut self, wall: u64, pose: &Pose, q: &Joints) -> Seen {
        match (past(pose, q), &mut self.now) {
            (None, None) => Seen::Within,
            (None, Some(_)) => {
                let mut e = self.now.take().expect("matched");
                e.until = wall;
                self.lines.push(e.line());
                if self.lines.len() > KEEP {
                    self.lines.remove(0);
                }
                Seen::Ended(e)
            }
            (Some((what, by)), None) => {
                self.now = Some(Excursion { since: wall, until: wall, what: what.clone(), by, pose: *pose, q: *q });
                Seen::Began(what)
            }
            (Some((what, by)), Some(e)) => {
                e.until = wall;
                if by > e.by {
                    (e.what, e.by, e.pose, e.q) = (what, by, *pose, *q);
                }
                Seen::Going
            }
        }
    }
}

pub fn append(path: &Path, e: &Excursion) -> std::io::Result<()> {
    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(path)?;
    writeln!(f, "{}", e.line())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_time_past_the_limits_keeps_its_furthest_place() {
        let (min, _) = crate::kinematics::joint_limits_deg();
        let at = |j1: f64| [min[0] + j1, -10.0, 15.0, 20.0, -50.0, 10.0].map(f64::to_radians);
        let pose = |q: &Joints| crate::kinematics::pose_of(q);
        let mut w = Watch::default();
        let q = at(5.0);
        assert!(past(&pose(&q), &q).is_none(), "{:?}", pose(&q));
        assert!(matches!(w.look(0, &pose(&q), &q), Seen::Within));
        let q = at(-0.2);
        assert!(matches!(w.look(1, &pose(&q), &q), Seen::Within), "a flicker at the limit is not past it");
        let q = at(-3.0);
        assert!(matches!(w.look(2, &pose(&q), &q), Seen::Began(ref t) if t.contains("J1 3° beyond")));
        let q = at(-8.0);
        assert!(matches!(w.look(5, &pose(&q), &q), Seen::Going));
        let q = at(-4.0);
        assert!(matches!(w.look(7, &pose(&q), &q), Seen::Going));
        let q = at(2.0);
        let Seen::Ended(e) = w.look(9, &pose(&q), &q) else { panic!("it came back") };
        assert!(e.what.contains("J1 8° beyond"), "{}", e.what);
        assert_eq!((e.since, e.until), (2, 9));
        assert!((e.q[0].to_degrees() - (min[0] - 8.0)).abs() < 1e-9);
        assert_eq!(w.lines.len(), 1);
        assert!(w.lines[0].contains(&format!("J1 {:+.1}°", min[0] - 8.0)), "{}", w.lines[0]);
    }

    #[test]
    fn the_tip_outside_the_box_is_past_the_limits() {
        let q = [0.0, 0.0, 0.0, 0.0, -0.5, 0.0];
        let mut pose = [60.0, 0.0, 20.0, 180.0, 0.0, 0.0];
        assert!(past(&pose, &q).is_none());
        pose[1] = limits::REACH_BOX[1].1 + 3.0;
        let (what, by) = past(&pose, &q).expect("outside the box");
        assert!(what.starts_with("Y 3.0 in outside the box"), "{what}");
        assert!((by - 3.0).abs() < 1e-9);
    }
}
