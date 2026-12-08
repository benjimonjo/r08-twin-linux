//! Measures how soon after a press the bot takes the next one, from what the robot does.
//!
//! Each try presses X+, then Y+ a set time later. Once the stream shows where the robot ended up, X moved if the bot took
//! the first press, and Y if it took the second as well. Then X− and Y− take the robot back, [`BACK_GAP`] apart. The
//! time between the two presses gets shorter with each try, until the bot leaves the second press out. The shortest
//! time it took is the answer.
//!
//! No I/O here, as in [`crate::guide`]: [`GapTest::tick`] gets observations and the plugin's answers, and returns presses.
use crate::common::{Pose, Settings};
use crate::guide::{Action, Event, Level};
use crate::planner::{fmt_step, step_value};
use crate::reader::Observation;

/// The times between the presses that are tried, longest first (s).
pub const GAPS: [f64; 9] = [3.0, 2.0, 1.5, 1.2, 1.0, 0.8, 0.6, 0.45, 0.3];
/// Time between the presses that take the robot back (s): as long as the longest try.
const BACK_GAP: f64 = 3.0;
/// Step sizes (levels) the test may run with: 1 in and 0.25 in. Large enough to read, small enough to be harmless.
const LEVELS: [usize; 2] = [3, 4];
/// Wait at least this long after the last press for the stream to show it, on top of the stream's delay (s).
const EXTRA_WAIT: f64 = 1.5;
/// The robot stood still this long (s).
const REST: f64 = 0.6;

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    /// Waiting for the robot to stand still before a try.
    Rest,
    /// X+ went at `t_first`; Y+ goes `gap` later.
    Second,
    /// Waiting to see what the two presses did.
    Watch,
    /// X− went; Y− goes at `t_back`.
    BackY,
    /// Waiting to see the robot back.
    Back,
}

pub struct GapTest {
    state: State,
    level: usize,
    /// Index into [`GAPS`] of the try that runs.
    at: usize,
    start: Pose,
    t_first: f64,
    t_last: f64,
    t_back: f64,
    /// The shortest time that the bot took both presses.
    pub took: Option<f64>,
    /// How long to wait for a press to show on the stream (s). Set this before each tick.
    pub motion_wait: f64,
    /// Short text for the UI.
    pub banner: String,
    /// The test is over: the time to keep between presses, or why there is none.
    pub done: Option<Result<f64, String>>,
    out: Vec<Action>,
}

impl GapTest {
    /// Start, with the panel at step size `level`.
    pub fn start(level: usize) -> Result<Self, String> {
        if !LEVELS.contains(&level) {
            return Err(format!(
                "Set the panel's step size to {} or {} first. It is {}.",
                fmt_step(LEVELS[0]),
                fmt_step(LEVELS[1]),
                fmt_step(level)
            ));
        }
        Ok(Self {
            state: State::Rest,
            level,
            at: 0,
            start: [0.0; 6],
            t_first: 0.0,
            t_last: f64::NEG_INFINITY,
            t_back: 0.0,
            took: None,
            motion_wait: crate::latency::UNMEASURED,
            banner: "Waiting for the robot to stand still".into(),
            done: None,
            out: Vec::new(),
        })
    }

    fn gap(&self) -> f64 {
        GAPS[self.at]
    }

    fn step(&self) -> f64 {
        step_value(self.level, 0)
    }

    pub fn tick(&mut self, now: f64, obs: &Observation, events: &[Event], s: &Settings) -> Vec<Action> {
        for e in events {
            match e {
                Event::PressResult { button, error: Some(e) } => self.press_failed(button, e),
                Event::UserClick(b) if crate::panel::moves_robot(b) || b.starts_with("Step") => {
                    self.cancel(&format!("you pressed {b} yourself"));
                }
                _ => {}
            }
        }
        if self.done.is_some() {
            return std::mem::take(&mut self.out);
        }
        let settled = obs.fresh(now)
            && obs.busy != Some(true)
            && now - obs.t_change >= s.settle.max(REST)
            && now - obs.last_moving >= REST
            && now - self.t_last >= self.motion_wait + EXTRA_WAIT;
        match self.state {
            State::Rest if settled => {
                self.start = obs.pose.unwrap_or_default();
                self.press("X+", now);
                self.t_first = now;
                self.state = State::Second;
                self.banner = format!("Pressing X+ and Y+ {:.2} s apart", self.gap());
            }
            State::Second if now >= self.t_first + self.gap() => {
                self.press("Y+", now);
                self.state = State::Watch;
                self.banner = format!("Waiting to see if the robot did both presses, {:.2} s apart", self.gap());
            }
            State::Watch if settled => self.seen(now, obs.pose.unwrap_or_default()),
            State::BackY if now >= self.t_back => {
                self.press("Y-", now);
                self.state = State::Back;
            }
            State::Back if settled => self.back(obs.pose.unwrap_or_default()),
            _ => {}
        }
        std::mem::take(&mut self.out)
    }

    /// Stop now, for example because of an Abort. The robot stays where it is.
    pub fn cancel(&mut self, why: &str) {
        if self.done.is_none() {
            self.finish(Err(why.into()));
        }
    }

    fn press(&mut self, button: &str, now: f64) {
        self.t_last = now;
        self.out.push(Action::Press(button.into()));
    }

    fn moved(&self, from: f64, to: f64) -> bool {
        (to - from - self.step()).abs() <= (0.3 * self.step()).max(0.15)
    }

    /// What the two presses did.
    fn seen(&mut self, now: f64, pose: Pose) {
        let (x, y) = (self.moved(self.start[0], pose[0]), self.moved(self.start[1], pose[1]));
        let gap = self.gap();
        if !x {
            let text = format!(
                "X+ did not move the robot {} in (it moved {:+.2} in). Check the robot; it may be at the edge of its \
                 box. Y moved {:+.2} in.",
                self.step(),
                pose[0] - self.start[0],
                pose[1] - self.start[1]
            );
            return self.finish(Err(text));
        }
        let what = if y { "took both" } else { "left the second out" };
        self.log(Level::Info, format!("Presses {gap:.2} s apart: the bot {what}."));
        self.press("X-", now);
        if y {
            self.took = Some(gap);
            (self.state, self.t_back) = (State::BackY, now + BACK_GAP);
        } else {
            self.state = State::Back;
        }
        self.banner = "Taking the robot back".into();
    }

    /// The robot should be where the try started.
    fn back(&mut self, pose: Pose) {
        let off = (pose[0] - self.start[0]).abs().max((pose[1] - self.start[1]).abs());
        if off > (0.3 * self.step()).max(0.15) {
            let text = format!("The robot did not come back to where the test started: it is {off:.2} in away.");
            return self.finish(Err(text));
        }
        let refused = self.took != Some(self.gap());
        if refused || self.at + 1 == GAPS.len() {
            let result = match self.took {
                Some(t) => Ok(t),
                None => Err(format!("Even {:.1} s apart, the bot did not take the second press.", GAPS[0])),
            };
            return self.finish(result);
        }
        self.at += 1;
        self.state = State::Rest;
        self.banner = "Waiting for the robot to stand still".into();
    }

    fn press_failed(&mut self, button: &str, e: &str) {
        if self.done.is_some() {
            return;
        }
        let soon = e.contains("too soon");
        if soon && let Some(t) = self.took {
            self.log(
                Level::Warn,
                format!("The Discord plugin does not press faster than this. Update it to try less than {t:.2} s."),
            );
            return self.finish(Ok(t));
        }
        // The robot may be one press away from where it started; say so.
        self.finish(Err(format!("Could not press {button}: {e}. Check where the robot is.")));
    }

    fn finish(&mut self, result: Result<f64, String>) {
        match &result {
            Ok(t) => {
                let shorter = GAPS.get(self.at).filter(|g| Some(**g) != self.took);
                let note = shorter.map_or(String::new(), |g| format!(", not {g:.2} s"));
                self.log(Level::Good, format!("The bot takes a press {t:.2} s after the last{note}."));
                self.banner = format!("Done: {t:.2} s");
            }
            Err(e) => {
                self.log(Level::Bad, format!("Measuring the time between presses stopped: {e}"));
                self.banner = "Stopped".into();
            }
        }
        self.done = Some(result);
    }

    fn log(&mut self, level: Level, text: String) {
        self.out.push(Action::Log(level, text));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Sim;

    /// Run a test against a simulated robot whose bot leaves out presses less than `cooldown` apart.
    fn run(cooldown: f64) -> (Result<f64, String>, Vec<String>, Sim) {
        let start = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];
        let mut sim = Sim::new(start, 3);
        sim.cooldown = cooldown;
        let (mut obs, s, mut now) = (Observation::default(), Settings::default(), 10.0);
        sim.tick(now, &mut obs);
        let mut t = GapTest::start(3).unwrap();
        t.motion_wait = 1.0;
        let mut log = vec![];
        for _ in 0..40_000 {
            now += 0.05;
            sim.tick(now, &mut obs);
            for a in t.tick(now, &obs, &[], &s) {
                match a {
                    Action::Press(b) => sim.press(&b),
                    Action::Log(_, text) => log.push(text),
                    _ => {}
                }
            }
            if let Some(done) = t.done.clone() {
                assert!(sim.error_to(&start) < 0.11, "back where it started");
                return (done, log, sim);
            }
        }
        panic!("never ended: {log:?}");
    }

    #[test]
    fn finds_the_shortest_time_the_bot_takes() {
        let (result, log, _) = run(0.7);
        assert_eq!(result, Ok(0.8), "{log:?}");
        assert!(log.last().unwrap().contains("0.80 s after the last, not 0.60 s"), "{log:?}");
    }

    #[test]
    fn says_when_every_time_tried_worked() {
        let (result, ..) = run(0.0);
        assert_eq!(result, Ok(*GAPS.last().unwrap()));
    }

    #[test]
    fn a_bot_slower_than_every_try_gives_no_time() {
        let (result, ..) = run(5.0);
        assert!(result.is_err());
    }

    #[test]
    fn only_with_a_small_step_size() {
        assert!(GapTest::start(1).is_err());
        assert!(GapTest::start(4).is_ok());
    }
}
