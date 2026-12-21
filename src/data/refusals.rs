//! Where the robot refused to move: kept in a file of its own, one line each, with the whole position written out, to
//! learn where its real limits are. Appended to; a press that went through late after all is rewritten in place. The
//! newest lines are shown in the app.
use crate::common::{AXES, Pose, UNITS, jog_moved};
use crate::planner::{fmt_step, read_res, step_value};
use std::io::Write;
use std::path::Path;

/// The file's name, in the settings' folder.
pub const FILE: &str = "refusals.txt";

/// One press the robot refused.
#[derive(Clone, Debug, PartialEq)]
pub struct Refusal {
    /// Seconds since 1970.
    pub when: u64,
    pub button: String,
    /// Where the robot stood, as the panel read.
    pub pose: Pose,
    /// The panel's step size, as a level.
    pub level: usize,
    /// The model's joint angles there, in degrees, when known.
    pub joints: Option<[f64; 6]>,
    /// The robot was seen to take the press and stop again; otherwise the press only had no effect.
    pub seen: bool,
}

impl Refusal {
    /// The line in the file: when, what, the step size, the whole position, the model's joints, and how it showed.
    pub fn line(&self) -> String {
        let how = if self.seen { "showed MOVING, then stopped without moving" } else { "had no effect" };
        self.line_ending(how)
    }

    /// The line for a press whose move did come, `after` seconds after it was taken as refused.
    pub fn late_line(&self, after: f64) -> String {
        self.line_ending(&format!("went through late: the move showed {after:.1} s after it was taken as refused"))
    }

    fn line_ending(&self, how: &str) -> String {
        let joints = self.joints.map_or("not known".to_owned(), |j| {
            (0..6).map(|i| format!("J{} {:+.1}°", i + 1, j[i])).collect::<Vec<_>>().join(", ")
        });
        format!(
            "{} UTC  {} refused at step {}  ·  {}  ·  model's joints: {}  ·  {}",
            utc(self.when),
            self.button,
            fmt_step(self.level),
            place(&self.pose),
            joints,
            how
        )
    }
}

/// Add a refusal to the end of the file.
pub fn append(path: &Path, r: &Refusal) -> std::io::Result<()> {
    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(path)?;
    writeln!(f, "{}", r.line())
}

/// Rewrite `r`'s line, the newest one that matches, as having gone through late. False if it is not in the file.
pub fn mark_late(path: &Path, r: &Refusal, after: f64) -> std::io::Result<bool> {
    let text = std::fs::read_to_string(path)?;
    let old = r.line();
    let Some(at) = text.rfind(&format!("{old}\n")).or_else(|| text.ends_with(&old).then(|| text.len() - old.len()))
    else {
        return Ok(false);
    };
    let new = format!("{}{}{}", &text[..at], r.late_line(after), &text[at + old.len()..]);
    let tmp = path.with_extension("txt.new");
    std::fs::write(&tmp, new)?;
    std::fs::rename(&tmp, path)?;
    Ok(true)
}

/// After this long, a press taken as refused no longer counts as late if the robot moves.
pub const LATE_MAX: f64 = 30.0;

/// Watches a press taken as refused, in case its move shows on the stream after all: a lagging stream can show a move
/// later than the app waits for it.
#[derive(Clone, Debug)]
pub struct LateWatch {
    pub refusal: Refusal,
    /// The read-out's sequence number when it was taken as refused.
    seq: u64,
    since: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Late {
    /// Nothing yet.
    Wait,
    /// The move came this many seconds after the press was taken as refused.
    Moved(f64),
    /// Too long ago to tell.
    Over,
}

impl LateWatch {
    /// Only a press that had no effect is watched: one seen to show MOVING and stop again cannot move later.
    pub fn new(refusal: &Refusal, seq: u64, now: f64) -> Option<Self> {
        (!refusal.seen && axis_of(&refusal.button).is_some()).then(|| Self {
            refusal: refusal.clone(),
            seq,
            since: now,
        })
    }

    /// `seq` and `pose`: the read-out now. Watching ends, without a verdict, at the next press that moves the robot.
    pub fn check(&self, now: f64, seq: u64, pose: &Pose) -> Late {
        if now - self.since > LATE_MAX {
            return Late::Over;
        }
        let Some((axis, sign)) = axis_of(&self.refusal.button).filter(|_| seq != self.seq) else { return Late::Wait };
        let expect = step_value(self.refusal.level, axis) * sign;
        let moved = jog_moved(axis, &self.refusal.pose, pose);
        // As the guide judges a move; a longer move may be read on its way, which is enough to show it went through.
        if (moved - expect).abs() <= (expect.abs() * 0.3).max(read_res(axis) * 1.6) {
            Late::Moved(now - self.since)
        } else {
            Late::Wait
        }
    }
}

/// The axis and direction of a jog button such as "Za+".
fn axis_of(button: &str) -> Option<(usize, f64)> {
    let (name, sign) = button.split_at(button.len().checked_sub(1)?);
    let sign = match sign {
        "+" => 1.0,
        "-" => -1.0,
        _ => return None,
    };
    Some((AXES.iter().position(|a| *a == name)?, sign))
}

/// What a line of the file says: when (as written), the button, and where the robot stood. None for a line that is not
/// a refusal, or one whose move went through late after all.
pub fn parse(line: &str) -> Option<(String, String, Pose)> {
    if line.contains("went through late") {
        return None;
    }
    let mut parts = line.split("  ·  ");
    let head = parts.next()?;
    let at = parts.next()?;
    let (when, rest) = head.split_once(" UTC  ")?;
    let button = rest.split(" refused").next()?.trim().to_owned();
    let mut pose = [0.0; 6];
    let mut found = [false; 6];
    for item in at.split(", ") {
        let (name, value) = item.trim().split_once(' ')?;
        let i = AXES.iter().position(|a| *a == name)?;
        let number: String = value.chars().take_while(|c| c.is_ascii_digit() || matches!(c, '+' | '-' | '.')).collect();
        pose[i] = number.parse().ok()?;
        found[i] = true;
    }
    found.iter().all(|f| *f).then(|| (when.to_owned(), button, pose))
}

/// The newest `n` lines of the file, oldest first.
pub fn recent(path: &Path, n: usize) -> Vec<String> {
    let text = std::fs::read_to_string(path).unwrap_or_default();
    let lines: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).collect();
    lines[lines.len().saturating_sub(n)..].iter().map(|l| l.to_string()).collect()
}

/// A whole position in words, as the panel has it.
pub fn place(pose: &Pose) -> String {
    let at: Vec<String> = (0..6)
        .map(|i| {
            let (v, unit) = (pose[i], UNITS[i].trim());
            let gap = if i < 3 { " " } else { "" };
            let digits = if i < 3 { 1 } else { 0 };
            format!("{} {v:+.digits$}{gap}{unit}", AXES[i])
        })
        .collect();
    at.join(", ")
}

/// Seconds since 1970 as a date and time, UTC.
pub fn utc(secs: u64) -> String {
    let (days, rest) = ((secs / 86_400) as i64, secs % 86_400);
    // Days to a date in the proleptic Gregorian calendar (H. Hinnant's civil_from_days).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + (month <= 2) as i64;
    format!("{year:04}-{month:02}-{day:02} {:02}:{:02}:{:02}", rest / 3600, rest % 3600 / 60, rest % 60)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_line_is_read_back() {
        let r = no_effect();
        let (when, button, pose) = parse(&r.line()).expect("a refusal");
        assert_eq!((when.as_str(), button.as_str()), (utc(r.when).as_str(), r.button.as_str()));
        for i in 0..6 {
            assert!((pose[i] - r.pose[i]).abs() < 0.51, "{pose:?} against {:?}", r.pose);
        }
        assert_eq!(parse(&r.late_line(2.0)), None);
        assert_eq!(parse("not a refusal"), None);
    }

    #[test]
    fn dates_are_written_in_utc() {
        assert_eq!(utc(0), "1970-01-01 00:00:00");
        assert_eq!(utc(951_782_400), "2000-02-29 00:00:00");
        assert_eq!(utc(1_796_757_130), "2026-12-08 19:12:10");
    }

    #[test]
    fn a_refusal_spells_out_the_whole_position() {
        let r = Refusal {
            when: 1_796_757_130,
            button: "Za-".into(),
            pose: [48.8, 7.8, -10.0, -180.0, 20.0, -31.0],
            level: 2,
            joints: Some([10.0, 20.5, -30.0, 0.0, -45.0, 90.0]),
            seen: true,
        };
        let line = r.line();
        assert!(line.starts_with("2026-12-08 19:12:10 UTC  Za- refused at step"), "{line}");
        assert!(line.contains("X +48.8 in, Y +7.8 in, Z -10.0 in, Xa -180°, Ya +20°, Za -31°"), "{line}");
        assert!(line.contains("J1 +10.0°, J2 +20.5°, J3 -30.0°, J4 +0.0°, J5 -45.0°, J6 +90.0°"), "{line}");
        assert!(line.ends_with("showed MOVING, then stopped without moving"), "{line}");
        let dir = std::env::temp_dir().join(format!("r08-refusals-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join(FILE);
        for _ in 0..3 {
            append(&path, &r).unwrap();
        }
        append(&path, &Refusal { seen: false, joints: None, ..r }).unwrap();
        let last = recent(&path, 2);
        std::fs::remove_dir_all(&dir).unwrap();
        assert_eq!(last.len(), 2);
        assert!(last[1].contains("model's joints: not known") && last[1].ends_with("had no effect"), "{last:?}");
    }

    fn no_effect() -> Refusal {
        // Za+ at step 1 in / 2°, as on 2026-12-09 at 10:45:22.
        Refusal {
            when: 1_796_813_122,
            button: "Za+".into(),
            pose: [68.6, -2.1, 32.0, 169.0, -41.0, -17.0],
            level: 3,
            joints: None,
            seen: false,
        }
    }

    #[test]
    fn a_late_move_is_told_apart() {
        let r = no_effect();
        assert_eq!(step_value(r.level, 5), 2.0, "the test assumes level 3 turns by 2°");
        let w = LateWatch::new(&r, 7, 100.0).unwrap();
        let mut pose = r.pose;
        assert_eq!(w.check(101.0, 7, &pose), Late::Wait, "no new numbers");
        pose[1] += 1.0;
        assert_eq!(w.check(101.0, 8, &pose), Late::Wait, "another axis");
        pose = r.pose;
        pose[5] -= 2.0;
        assert_eq!(w.check(101.0, 8, &pose), Late::Wait, "the other way");
        pose[5] += 4.0;
        assert_eq!(w.check(102.5, 9, &pose), Late::Moved(2.5));
        assert_eq!(w.check(131.0, 9, &pose), Late::Over);
        assert!(LateWatch::new(&Refusal { seen: true, ..r.clone() }, 7, 100.0).is_none(), "seen to stop: a refusal");
    }

    #[test]
    fn a_turn_through_half_a_turn_counts() {
        // Xa written as +179° before and -179° after is 2° on.
        let r = Refusal { button: "Xa+".into(), pose: [60.0, 0.0, 30.0, 179.0, 0.0, 0.0], ..no_effect() };
        let w = LateWatch::new(&r, 0, 0.0).unwrap();
        assert_eq!(w.check(1.0, 1, &[60.0, 0.0, 30.0, -179.0, 0.0, 0.0]), Late::Moved(1.0));
    }

    #[test]
    fn the_line_is_rewritten_in_place() {
        let (a, b) = (no_effect(), Refusal { button: "Y+".into(), when: 1_796_813_200, ..no_effect() });
        let dir = std::env::temp_dir().join(format!("r08-late-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join(FILE);
        append(&path, &a).unwrap();
        append(&path, &b).unwrap();
        let marked = mark_late(&path, &a, 2.34).unwrap();
        let again = mark_late(&path, &a, 2.34).unwrap();
        let lines = recent(&path, 10);
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(marked && !again);
        assert_eq!(lines.len(), 2);
        assert!(lines[0].starts_with("2026-12-09 10:45:22 UTC  Za+ refused"), "{lines:?}");
        assert!(
            lines[0].ends_with("went through late: the move showed 2.3 s after it was taken as refused"),
            "{lines:?}"
        );
        assert_eq!(lines[1], b.line());
    }
}
