//! Measures how soon after a press the bot takes the next one, from what the robot does.
//!
//! Each try presses X+, then Y+ a set time later. Once the stream shows where the robot ended up, X moved if the bot took
//! the first press, and Y if it took the second as well. Then X− and Y− take the robot back, [`BACK_GAP`] apart. The
//! time between the two presses gets shorter with each try, until the bot leaves the second press out. The shortest
//! time it took is the answer.
//!
//! The tries run at a step size of 1 in, or 0.25 in if the panel is at that or smaller: large enough to read, small enough
//! to be harmless. The test sets the panel to that first, and back to where it was at the end.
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
/// Step sizes (levels) the test runs with: 1 in, or 0.25 in from there on down.
const LEVELS: [usize; 2] = [3, 4];
/// Without the panel's text, a step press is taken as done this long after it (s).
const STEP_ASSUME: f64 = 1.5;
/// The panel's text shows a step press within this long (s).
const STEP_TIMEOUT: f64 = 5.0;
/// Wait at least this long after the last press for the stream to show it, on top of the stream's delay (s).
const EXTRA_WAIT: f64 = 1.5;
/// The robot stood still this long (s).
const REST: f64 = 0.6;

#[derive(Clone, Copy, Debug, PartialEq)]
enum State {
    /// Setting the panel's step size to `want`, before the tries or after them.
    Steps,
    /// Waiting for the robot to stand still before a try.
    Rest,
    /// X+ went at `t_first`; Y+ goes `gap` later.
    Second,
    /// Waiting to see what the two presses did.
    Watch,
    /// The Discord plugin turned Y+ away as too soon; X− goes at `t_back` to undo X+.
    Undo,
    /// X− went; Y− goes at `t_back`.
    BackY,
    /// Waiting to see the robot back.
    Back,
}

pub struct GapTest {
    state: State,
    /// The panel's step size (level), as far as the test knows.
    pub level: usize,
    /// The step size it is set to: the one to test with, then the one it was.
    want: usize,
    original: usize,
    /// Does Step+ make the step bigger?
    plus_larger: bool,
    /// The step size that the last step press should give, until the panel shows it.
    step_sent: Option<usize>,
    /// What the test came to, once the step size is back.
    after: Option<Result<f64, String>>,
    /// The Discord plugin, not the bot, stopped the last try.
    plugin_limit: bool,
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
    /// How far along the test is, 0 to 1: the times tried out of all it may try. It may end sooner.
    pub fn progress(&self) -> f32 {
        if self.done.is_some() { 1.0 } else { self.at as f32 / GAPS.len() as f32 }
    }

    /// Start, with the panel at step size `level`. `plus_larger`: Step+ makes the step bigger.
    pub fn start(level: usize, plus_larger: bool) -> Self {
        let want = if level >= LEVELS[1] { LEVELS[1] } else { LEVELS[0] };
        Self {
            state: State::Steps,
            level,
            want,
            original: level,
            plus_larger,
            step_sent: None,
            after: None,
            plugin_limit: false,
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
        }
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
            State::Steps => self.steps(now, obs, s),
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
            State::Undo if now >= self.t_back => {
                self.press("X-", now);
                self.state = State::Back;
                self.banner = "Taking the robot back".into();
            }
            State::BackY if now >= self.t_back => {
                self.press("Y-", now);
                self.state = State::Back;
            }
            State::Back if settled => self.back(obs.pose.unwrap_or_default()),
            _ => {}
        }
        std::mem::take(&mut self.out)
    }

    /// Press Step+ or Step− towards `want`, one at a time, each once the panel shows the last.
    fn steps(&mut self, now: f64, obs: &Observation, s: &Settings) {
        if let Some(expect) = self.step_sent {
            let waited = now - self.t_last;
            match obs.step {
                Some((l, t)) if t >= self.t_last && l == expect => self.level = l,
                None if waited >= STEP_ASSUME => self.level = expect,
                _ if waited > STEP_TIMEOUT => {
                    let text = format!("The panel did not show step size {} in time.", fmt_step(expect));
                    return self.finish(Err(text));
                }
                _ => return,
            }
            self.step_sent = None;
        }
        if self.level == self.want {
            match self.after.take() {
                Some(result) => self.finish(result),
                None => {
                    self.state = State::Rest;
                    self.banner = "Waiting for the robot to stand still".into();
                }
            }
            return;
        }
        if now - self.t_last < s.press_gap {
            return;
        }
        let finer = self.want > self.level;
        let button = if finer != self.plus_larger { "Step+" } else { "Step-" };
        let next = if finer { self.level + 1 } else { self.level - 1 };
        self.press(button, now);
        self.step_sent = Some(next);
        self.banner = format!("Setting the step size to {}", fmt_step(self.want));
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
            if self.level == self.original {
                return self.finish(result);
            }
            (self.after, self.want, self.state) = (Some(result), self.original, State::Steps);
            self.banner = "Putting the step size back".into();
            return;
        }
        self.at += 1;
        self.state = State::Rest;
        self.banner = "Waiting for the robot to stand still".into();
    }

    fn press_failed(&mut self, button: &str, e: &str) {
        if self.done.is_some() {
            return;
        }
        if e.contains("too soon") && button == "Y+" && self.state == State::Watch {
            // Only X+ went: undo it, put the step size back, and keep the shortest time that went through.
            self.log(
                Level::Warn,
                format!(
                    "The Discord plugin did not press Y+ {:.2} s after X+. Update the plugin to try shorter times.",
                    self.gap()
                ),
            );
            self.plugin_limit = true;
            (self.state, self.t_back) = (State::Undo, self.t_first + BACK_GAP);
            return;
        }
        // The robot may be one press away from where it started; say so.
        self.finish(Err(format!("Could not press {button}: {e}. Check where the robot is.")));
    }

    fn finish(&mut self, result: Result<f64, String>) {
        match &result {
            Ok(t) => {
                let shorter = GAPS.get(self.at).filter(|g| Some(**g) != self.took);
                let note = match shorter {
                    Some(_) if self.plugin_limit => {
                        ", or sooner: the Discord plugin did not let a shorter time through".to_owned()
                    }
                    Some(g) => format!(", not {g:.2} s"),
                    None => String::new(),
                };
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

    /// Run a test against a simulated robot whose bot leaves out presses less than `cooldown` apart, with the panel at
    /// step size `level`.
    fn run_at(cooldown: f64, level: usize) -> (Result<f64, String>, Vec<String>, Sim) {
        run_with(cooldown, level, 0.0)
    }

    /// The same, with a Discord plugin that turns away presses less than `floor` after the last it pressed.
    fn run_with(cooldown: f64, level: usize, floor: f64) -> (Result<f64, String>, Vec<String>, Sim) {
        let start = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];
        let mut sim = Sim::new(start, level);
        sim.cooldown = cooldown;
        let (mut obs, s, mut now) = (Observation::default(), Settings::default(), 10.0);
        sim.tick(now, &mut obs);
        let mut t = GapTest::start(level, s.step_plus_larger);
        t.motion_wait = 1.0;
        let (mut log, mut events, mut pressed) = (vec![], vec![], f64::NEG_INFINITY);
        for _ in 0..40_000 {
            now += 0.05;
            sim.tick(now, &mut obs);
            // The test's own presses come back as the plugin's answers, as in the core.
            for a in t.tick(now, &obs, &std::mem::take(&mut events), &s) {
                match a {
                    Action::Press(b) if now - pressed < floor => {
                        let error = Some("too soon after the last press".to_owned());
                        events.push(Event::PressResult { button: b, error });
                    }
                    Action::Press(b) => {
                        (pressed, _) = (now, sim.press(&b));
                        events.push(Event::PressResult { button: b, error: None });
                    }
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

    fn run(cooldown: f64) -> (Result<f64, String>, Vec<String>, Sim) {
        run_at(cooldown, 3)
    }

    #[test]
    fn sets_the_step_size_to_1_in_and_back() {
        let (result, log, sim) = run_at(0.7, 0);
        assert_eq!(result, Ok(0.8), "{log:?}");
        assert_eq!(sim.level, 0, "the step size is back where it was");
        let (result, _, sim) = run_at(0.7, 5);
        assert_eq!((result, sim.level), (Ok(0.8), 5), "0.25 in from a smaller step");
    }

    #[test]
    fn a_try_the_plugin_turns_away_is_undone_and_ends_the_test() {
        // The plugin's old floor of a second turned away the try at 1 s on the real robot: it came a little early.
        let (result, log, sim) = run_with(0.0, 0, 1.1);
        assert_eq!(result, Ok(1.2), "{log:?}");
        assert_eq!(sim.level, 0, "the step size is back");
        assert!(log.last().unwrap().contains("the Discord plugin did not let a shorter time through"), "{log:?}");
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
}
