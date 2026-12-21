//! When the robot's numbers could not be read: each loss in a file, so that it can be told afterwards when it happened,
//! why, and for how long. A line is written as soon as the numbers are lost, so that it is there even if the app is
//! closed or stops before they come back, and another when they do.
use crate::common::Pose;
use crate::reader::Observation;
use crate::refusals::{place, utc};
use std::io::Write;
use std::path::PathBuf;

/// The file's name, in the settings' folder.
pub const FILE: &str = "readout-losses.txt";

#[derive(Default)]
pub struct Watch {
    /// Where the losses are kept, if anywhere.
    pub file: Option<PathBuf>,
    /// While the numbers are lost: when they were last read (the app's clock).
    since: Option<f64>,
}

impl Watch {
    /// The line for what changed, if anything did. `now` is the app's clock, `wall` seconds since 1970, and
    /// `whole_picture` says whether the whole picture is fetched, which is more work than the numbers alone.
    pub fn look(&mut self, obs: &Observation, now: f64, wall: u64, whole_picture: bool) -> Option<String> {
        // Nothing is lost before it was first read.
        let pose = obs.pose?;
        match (obs.fresh(now), self.since) {
            (false, None) => {
                self.since = Some(obs.t_read);
                let why =
                    obs.other_state(now).map_or_else(|| obs.why_lost(now), |o| format!("the robot is {}", o.words()));
                let when = wall.saturating_sub((now - obs.t_read).max(0.0).round() as u64);
                let picture = if whole_picture { "on" } else { "off" };
                Some(format!(
                    "{} UTC  lost  ·  {why}  ·  whole picture {picture}  ·  last read {}",
                    utc(when),
                    place(&pose)
                ))
            }
            (true, Some(since)) => {
                self.since = None;
                Some(back(wall, obs.t_read - since, &pose))
            }
            _ => None,
        }
    }

    /// The line for the app closing while the numbers are lost.
    pub fn close(&mut self, now: f64, wall: u64) -> Option<String> {
        let since = self.since.take()?;
        Some(format!("{} UTC  app closed  ·  still lost after {:.0} s", utc(wall), now - since))
    }

    /// Add a line to the file.
    pub fn keep(&self, line: &str) -> std::io::Result<()> {
        let Some(path) = &self.file else { return Ok(()) };
        writeln!(std::fs::OpenOptions::new().create(true).append(true).open(path)?, "{line}")
    }
}

fn back(wall: u64, lasted: f64, pose: &Pose) -> String {
    format!("{} UTC  back  ·  after {lasted:.0} s  ·  now {}", utc(wall), place(pose))
}

#[cfg(test)]
mod tests {
    use super::*;

    const WALL: u64 = 1_796_757_130;

    fn read_at(t: f64) -> Observation {
        let mut obs = Observation { t_frame: t, ..Default::default() };
        obs.set_pose([41.5, 4.6, 12.5, 171.0, 2.0, 165.0], t);
        obs
    }

    #[test]
    fn a_loss_is_written_once_and_again_when_it_ends() {
        let (mut w, mut obs) = (Watch::default(), read_at(100.0));
        assert_eq!(w.look(&obs, 102.0, WALL, false), None);
        // No new picture since: lost from when the numbers were last read.
        let line = w.look(&obs, 104.0, WALL, true).expect("lost");
        assert!(line.starts_with("2026-12-08 19:12:06 UTC  lost  ·  no new picture of the stream for 4 s"), "{line}");
        assert!(line.contains("whole picture on") && line.contains("X +41.5 in"), "{line}");
        assert_eq!(w.look(&obs, 110.0, WALL + 6, true), None);
        obs = read_at(112.0);
        let line = w.look(&obs, 112.1, WALL + 8, true).expect("back");
        assert!(line.contains("back  ·  after 12 s"), "{line}");
        assert_eq!(w.look(&obs, 112.2, WALL + 8, true), None);
    }

    #[test]
    fn the_numbers_that_failed_are_named() {
        let mut obs = read_at(100.0);
        (obs.t_frame, obs.unread[1]) = (104.0, true);
        let line = Watch::default().look(&obs, 104.0, WALL, false).expect("lost");
        assert!(line.contains("Y cannot be read in the picture"), "{line}");
    }

    #[test]
    fn nothing_is_lost_before_the_first_reading_and_closing_is_told() {
        let mut w = Watch::default();
        assert_eq!(w.look(&Observation::default(), 50.0, WALL, false), None);
        assert_eq!(w.close(50.0, WALL), None);
        w.look(&read_at(100.0), 104.0, WALL, false).expect("lost");
        assert!(w.close(130.0, WALL).expect("closed").contains("app closed  ·  still lost after 30 s"));
        assert_eq!(w.close(131.0, WALL), None);
    }

    #[test]
    fn lines_are_added_to_the_file() {
        let path = std::env::temp_dir().join(format!("r08-losses-{}.txt", std::process::id()));
        let w = Watch { file: Some(path.clone()), since: None };
        w.keep("one").and_then(|()| w.keep("two")).expect("written");
        let text = std::fs::read_to_string(&path).expect("read");
        let _ = std::fs::remove_file(&path);
        assert_eq!(text, "one\ntwo\n");
    }
}
