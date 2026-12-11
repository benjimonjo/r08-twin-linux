//! What the robot did: each move it made, seen on the stream, with when, how long, from where to where, and who asked
//! for it. The joints on the way are kept too, to play a move again on the twin. Kept in a file of its own, one line
//! each, and the newest in the app.
use crate::common::{AXES, Pose, UNITS};
use crate::kinematics::Joints;
use std::collections::VecDeque;
use std::io::Write;
use std::path::Path;

/// The file's name, in the settings' folder.
pub const FILE: &str = "moves.txt";
/// Moves kept in the app.
const KEEP: usize = 200;
/// Seconds without moving, and with no move of this app's going on, before a move counts as over: presses of one move
/// come a second or so apart.
pub const OVER_AFTER: f64 = 3.0;
/// Seconds between the joints kept on the way.
const SAMPLE: f64 = 0.2;
/// A move shorter than this (inches, degrees) was the numbers flickering.
const LEAST: (f64, f64) = (0.05, 0.5);

#[derive(Clone, Debug, PartialEq)]
pub struct Record {
    /// Seconds since 1970 when it began.
    pub when: u64,
    pub secs: f64,
    pub from: Pose,
    pub to: Pose,
    /// Who asked for it: "you", "the controller", "an AI tool", a route, or somebody else on the stream.
    pub by: String,
    /// The joints on the way, seconds from the start.
    pub path: Vec<(f64, Joints)>,
}

impl Record {
    pub fn line(&self) -> String {
        let pose = |p: &Pose| {
            (0..6)
                .map(|i| {
                    let digits = if i < 3 { 1 } else { 0 };
                    let gap = if i < 3 { " " } else { "" };
                    format!("{} {:+.digits$}{gap}{}", AXES[i], p[i], UNITS[i].trim())
                })
                .collect::<Vec<_>>()
                .join(", ")
        };
        format!(
            "{} UTC  by {}  ·  {:.0} s  ·  from {}  ·  to {}",
            crate::refusals::utc(self.when),
            self.by,
            self.secs,
            pose(&self.from),
            pose(&self.to)
        )
    }

    /// The joints `t` seconds into the move, as last kept by then.
    pub fn joints_at(&self, t: f64) -> Option<Joints> {
        let i = self.path.partition_point(|(at, _)| *at <= t);
        self.path.get(i.saturating_sub(1)).map(|(_, q)| *q)
    }
}

struct Open {
    t0: f64,
    when: u64,
    from: Pose,
    by: String,
    path: Vec<(f64, Joints)>,
    last_seen_moving: f64,
}

/// Watches the robot's numbers for moves.
#[derive(Default)]
pub struct Watch {
    open: Option<Open>,
    still_at: Option<Pose>,
    pub records: VecDeque<Record>,
}

impl Watch {
    /// Look at the robot at `now` (seconds, the app's clock; `wall` seconds since 1970): whether its numbers show it
    /// moving, whether a move of this app's runs, where it is and its joints. `by` says who asked for a move that
    /// starts now. A move that is over is returned, once.
    pub fn look(
        &mut self,
        now: f64,
        wall: u64,
        moving: bool,
        job: bool,
        pose: Option<Pose>,
        q: Option<Joints>,
        by: impl FnOnce() -> String,
    ) -> Option<Record> {
        let pose = pose?;
        match &mut self.open {
            None if moving => {
                let from = self.still_at.unwrap_or(pose);
                let path = q.map(|q| vec![(0.0, q)]).unwrap_or_default();
                self.open = Some(Open { t0: now, when: wall, from, by: by(), path, last_seen_moving: now });
                None
            }
            None => {
                self.still_at = Some(pose);
                None
            }
            Some(open) => {
                if moving || job {
                    open.last_seen_moving = now;
                }
                if let Some(q) = q
                    && open.path.last().is_none_or(|(t, _)| now - open.t0 - t >= SAMPLE)
                {
                    open.path.push((now - open.t0, q));
                }
                if now - open.last_seen_moving < OVER_AFTER {
                    return None;
                }
                let open = self.open.take()?;
                self.still_at = Some(pose);
                let far = (0..3).any(|i| (pose[i] - open.from[i]).abs() >= LEAST.0)
                    || (3..6).any(|i| crate::common::wrap180(pose[i] - open.from[i]).abs() >= LEAST.1);
                if !far {
                    return None;
                }
                let record = Record {
                    when: open.when,
                    secs: open.last_seen_moving - open.t0,
                    from: open.from,
                    to: pose,
                    by: open.by,
                    path: open.path,
                };
                self.records.push_back(record.clone());
                if self.records.len() > KEEP {
                    self.records.pop_front();
                }
                Some(record)
            }
        }
    }
}

/// Add a move to the end of the file.
pub fn append(path: &Path, r: &Record) -> std::io::Result<()> {
    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(path)?;
    writeln!(f, "{}", r.line())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_move_is_kept_once_it_is_over_with_who_asked() {
        let mut w = Watch::default();
        let (a, b) = ([60.0, 0.0, -18.0, 180.0, 0.0, 0.0], [66.0, 0.0, -18.0, 180.0, 0.0, 0.0]);
        let q = |x: f64| [x, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert_eq!(w.look(0.0, 100, false, false, Some(a), Some(q(0.0)), || "nobody".into()), None);
        assert_eq!(w.look(1.0, 101, true, true, Some(a), Some(q(0.0)), || "the controller".into()), None);
        // Between two presses of the move it stands still a moment: the same move.
        assert_eq!(
            w.look(2.0, 102, false, true, Some([63.0, 0.0, -18.0, 180.0, 0.0, 0.0]), Some(q(0.5)), || "x".into()),
            None
        );
        assert_eq!(w.look(3.0, 103, true, true, Some(b), Some(q(1.0)), || "x".into()), None);
        assert_eq!(w.look(4.0, 104, false, false, Some(b), Some(q(1.0)), || "x".into()), None);
        let r = w.look(6.5, 106, false, false, Some(b), Some(q(1.0)), || "x".into()).expect("over");
        assert_eq!((r.when, r.from, r.to, r.by.as_str()), (101, a, b, "the controller"));
        assert!((r.secs - 2.0).abs() < 1e-9, "{}", r.secs);
        assert_eq!(r.joints_at(1.2), Some(q(0.5)));
        assert_eq!(r.joints_at(9.0), Some(q(1.0)));
        assert!(r.line().contains("by the controller  ·  2 s  ·  from X +60.0 in"), "{}", r.line());
        assert_eq!(w.records.len(), 1);
    }

    #[test]
    fn numbers_that_flicker_back_are_no_move() {
        let mut w = Watch::default();
        let a = [60.0, 0.0, -18.0, 180.0, 0.0, 0.0];
        w.look(0.0, 0, false, false, Some(a), None, String::new);
        w.look(1.0, 1, true, false, Some([60.01, 0.0, -18.0, 180.0, 0.0, 0.0]), None, String::new);
        assert_eq!(w.look(9.0, 9, false, false, Some(a), None, String::new), None);
        assert!(w.records.is_empty());
    }
}
