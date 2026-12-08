//! Where the robot refused to move: kept in a file of its own, one line each, with the whole position written out, to
//! learn where its real limits are. Only appended to; the newest lines are shown in the app.
use crate::common::{AXES, Pose, UNITS};
use crate::planner::fmt_step;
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
        let at: Vec<String> = (0..6)
            .map(|i| {
                let (v, unit) = (self.pose[i], UNITS[i].trim());
                let gap = if i < 3 { " " } else { "" };
                let digits = if i < 3 { 1 } else { 0 };
                format!("{} {v:+.digits$}{gap}{unit}", AXES[i])
            })
            .collect();
        let joints = self.joints.map_or("not known".to_owned(), |j| {
            (0..6).map(|i| format!("J{} {:+.1}°", i + 1, j[i])).collect::<Vec<_>>().join(", ")
        });
        let how = if self.seen { "showed MOVING, then stopped without moving" } else { "had no effect" };
        format!(
            "{} UTC  {} refused at step {}  ·  {}  ·  model's joints: {}  ·  {}",
            utc(self.when),
            self.button,
            fmt_step(self.level),
            at.join(", "),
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

/// The newest `n` lines of the file, oldest first.
pub fn recent(path: &Path, n: usize) -> Vec<String> {
    let text = std::fs::read_to_string(path).unwrap_or_default();
    let lines: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).collect();
    lines[lines.len().saturating_sub(n)..].iter().map(|l| l.to_string()).collect()
}

/// Seconds since 1970 as a date and time, UTC.
fn utc(secs: u64) -> String {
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
}
