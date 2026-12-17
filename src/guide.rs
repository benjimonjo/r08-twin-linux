//! Carries out a press plan and checks every step against the read-out.
//!
//! In [`Mode::Assist`] the plugin highlights the next panel button and the *user* clicks it. In [`Mode::Auto`] the
//! plugin clicks it. Either way the next press only comes after the robot did what the last one should have done;
//! unexpected moves lead to a new plan. Auto mode is stricter: anything it cannot explain stops the job.
//!
//! With [`Settings::press_ahead`], auto mode sends the presses of its first plan without waiting to see each one: the
//! robot moves several axes at once, so a press goes as soon as the bot takes one and the robot should be done with the
//! last press on the same axis, by [`crate::timing`]. The final check then plans the rest, one press at a time.
//!
//! No I/O here: [`Guide::tick`] gets observations and panel events and returns [`Action`]s.
use crate::common::{AXES, Pose, Settings, Target, UNITS, fmt_axis, jog_moved, to_go, whole_orientation};
use crate::kinematics::Joints;
use crate::latency::{UNMEASURED, visible};
use crate::limits;
use crate::planner::{Press, describe_plan, fmt_step, read_res, shows, step_value};
use crate::reader::Observation;
use crate::timing::{JointMove, estimate, joint_moves};

const MAX_RETRIES: u32 = 2;
const MAX_ROUNDS: u32 = 8;
const MAX_PRESSES: u32 = 90;
/// Pause after a press whose effect is too small to read.
const TINY_PRESS_WAIT: f64 = 0.7;
const STEP_ASSUME_DELAY: f64 = 0.5;
const STEP_VERIFY_TIMEOUT: f64 = 3.5;
/// After a step press was taken as done without the panel text showing it, a late text may still come this long.
const STEP_LATE_MAX: f64 = 15.0;
const SETTLE_MAX: f64 = 30.0;
const FINAL_MIN_WAIT: f64 = 0.6;
const PRESS_REPLY_TIMEOUT: f64 = 5.0;
/// Auto mode waits this long for a lost read-out to come back. It presses nothing meanwhile.
const LOST_MAX: f64 = 30.0;
/// Turns the robot may refuse in one job before it stops.
const MAX_REFUSALS: u32 = 6;
/// Places tried for a refused turn before giving up.
const MAX_PLACES: usize = 3;
/// A refused turn with at most this much left (degrees, or twice the angle tolerance) is left as it is.
const NEAR_ENOUGH_DEG: f64 = 2.0;
/// A refused move shows MOVING for about a second and then IDLE again, with the same numbers. This long after that IDLE,
/// a move that went through would show in the numbers.
const REFUSED_IDLE: f64 = 1.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Assist,
    Auto,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Info,
    Good,
    Warn,
    Bad,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    /// Point the user at this panel button.
    Highlight(String),
    /// Click this panel button. Answered by [`Event::PressResult`].
    Press(String),
    ClearHighlight,
    Log(Level, String),
    /// The robot refused this press here, or it had no effect: to be kept.
    Refused(crate::refusals::Refusal),
}

#[derive(Clone, Debug, PartialEq)]
pub enum Event {
    /// The user clicked a panel button.
    UserClick(String),
    PressResult {
        button: String,
        error: Option<String>,
    },
}

#[derive(Clone, Debug, PartialEq)]
enum State {
    Idle,
    /// Waiting for the user's click, or for the moment auto mode may press.
    Aim,
    /// Auto mode asked for a press and waits for the plugin's answer.
    Sent,
    /// Checking what the press did.
    After,
    /// Letting the stream show earlier small steps, so that they are not taken for the next press.
    CatchUp,
    /// The user pressed something else; wait for the robot to settle, then re-plan.
    Wrong,
    /// The job stopped after a move had no effect or read as the opposite way, but it goes on watching the numbers:
    /// if the robot makes the move and comes to rest on the target, the error clears itself.
    Recover,
    Final,
}

/// What the panel is believed to be set to. Outlives a job.
#[derive(Clone, Copy, Debug)]
pub struct PanelState {
    pub level: usize,
}

pub struct Guide {
    state: State,
    mode: Mode,
    pub panel: PanelState,
    /// How long to wait for a sign of movement after a press (s). Set this before each tick.
    pub motion_wait: f64,
    /// The bot leaves out presses that come sooner than this after the last (s). Set this before each tick.
    pub press_gap: f64,
    /// Joint angles at about the current pose, if known. Set this before each tick.
    pub joints: Option<Joints>,
    /// The same for the press that is being checked.
    wait: f64,
    /// By then the stream shows the small steps whose end could not be seen.
    unseen_until: f64,
    /// Was the other button that the user pressed one that moves the robot?
    wrong_moves: bool,
    /// Why the job plans again once the robot stands still.
    wrong_why: &'static str,
    /// The error stopped in [`State::Recover`]: cleared when the robot makes the move and rests on the target.
    recover_why: String,
    /// An axis left out for now because the robot refused to turn it.
    postponed: Option<usize>,
    /// Axes that were left out once already in this job.
    was_postponed: [bool; 6],
    /// Axes whose refused turn was simply tried again once, in case the press got lost.
    tried_again: [bool; 6],
    refusals: u32,
    /// Moves that read as going the opposite way in this job: the first is looked at again, the next one stops it.
    opposites: u32,
    /// Where to go first, in order, to do a refused turn elsewhere: there, then the turn there. Then on to the target.
    detour: std::collections::VecDeque<Target>,
    /// Where turns were refused in this job, so that a place to turn is looked for elsewhere.
    refused_at: Vec<[f64; 3]>,
    /// Short text for the UI: (title, detail).
    pub banner: (String, String),
    target: Target,
    plan: Vec<Press>,
    index: usize,
    rounds: u32,
    presses: u32,
    retries: u32,
    t_start: f64,
    t_press: f64,
    /// Since when the numbers cannot be read.
    lost: Option<f64>,
    /// How long that was since `t_press`, as nothing could be seen then.
    blind: f64,
    last_press: f64,
    /// No new press until resumed. The press already sent is still checked.
    paused: bool,
    /// Plan again from where the robot is when resuming.
    resumed: bool,
    before: Pose,
    seq_before: u64,
    /// The pose and reading last looked at, for `before` when a press is asked for.
    latest: (Pose, u64),
    /// Where the robot was when the plan was made.
    plan_from: Pose,
    /// The step size the panel text showed just before the press.
    step_seen: Option<usize>,
    /// The step size a late text for an earlier step press would show. That is not this press's doing.
    step_late: Option<usize>,
    /// Since when a step press is believed done that the panel text did not show yet. Until it does, the text is
    /// from before that press.
    step_unconfirmed: Option<f64>,
    /// The presses of this plan go without waiting to see each one.
    ahead: bool,
    /// What each press of the plan does to the joints.
    moves: Vec<Option<JointMove>>,
    /// When the robot should be done with the last press sent on each axis, and with all of them.
    axis_done: [f64; 6],
    all_done: f64,
    out: Vec<Action>,
}

impl Guide {
    pub fn new(level: usize) -> Self {
        Self {
            state: State::Idle,
            mode: Mode::Assist,
            panel: PanelState { level },
            motion_wait: UNMEASURED,
            press_gap: 1.1,
            joints: None,
            wait: UNMEASURED,
            unseen_until: f64::NEG_INFINITY,
            wrong_moves: false,
            wrong_why: "",
            recover_why: String::new(),
            postponed: None,
            was_postponed: [false; 6],
            tried_again: [false; 6],
            refusals: 0,
            opposites: 0,
            detour: Default::default(),
            refused_at: Vec::new(),
            banner: ("Idle".into(), String::new()),
            target: [None; 6],
            plan: Vec::new(),
            index: 0,
            rounds: 0,
            presses: 0,
            retries: 0,
            t_start: 0.0,
            t_press: 0.0,
            lost: None,
            blind: 0.0,
            last_press: f64::NEG_INFINITY,
            paused: false,
            resumed: false,
            before: [0.0; 6],
            seq_before: 0,
            latest: ([0.0; 6], 0),
            plan_from: [0.0; 6],
            step_seen: None,
            step_late: None,
            step_unconfirmed: None,
            ahead: false,
            moves: Vec::new(),
            axis_done: [f64::NEG_INFINITY; 6],
            all_done: f64::NEG_INFINITY,
            out: Vec::new(),
        }
    }

    /// Use this timeout, also for the press that is being checked.
    pub fn set_manual_wait(&mut self, wait: f64) {
        (self.motion_wait, self.wait) = (wait, wait);
    }

    pub fn active(&self) -> bool {
        self.state != State::Idle
    }
    pub fn mode(&self) -> Mode {
        self.mode
    }
    pub fn paused(&self) -> bool {
        self.active() && self.paused
    }

    /// Are the presses going without waiting to see each one?
    pub fn pressing_ahead(&self) -> bool {
        self.active() && self.ahead
    }

    /// Paused, and the last press is done: nothing is happening.
    pub fn holding(&self) -> bool {
        self.paused() && self.state == State::Aim
    }

    /// Stopped in [`State::Recover`]: waiting for the robot to make the move or for the user to resume or cancel.
    pub fn in_recover(&self) -> bool {
        self.state == State::Recover
    }

    /// Press nothing more until [`Guide::resume`]. The robot finishes the move it was given.
    pub fn pause(&mut self) -> Vec<Action> {
        if self.active() && !self.paused {
            self.paused = true;
            self.out.push(Action::ClearHighlight);
            if self.state == State::Aim {
                self.aim();
            }
            self.log(Level::Warn, "Paused. Nothing more is pressed until you resume.");
        }
        std::mem::take(&mut self.out)
    }

    /// Go on from where the robot is now. After an error the counts start again.
    pub fn resume(&mut self, now: f64) -> Vec<Action> {
        if self.paused() {
            (self.rounds, self.presses, self.retries) = (0, 0, 0);
            self.lost = self.lost.map(|_| now);
            // The watch of a stopped move ends here. Only from a standstill: otherwise the press being checked
            // leads on as usual.
            if self.state == State::Recover {
                self.state = State::Aim;
                std::mem::take(&mut self.recover_why);
            }
            (self.paused, self.resumed) = (false, self.state == State::Aim);
            if self.resumed {
                self.banner = ("Resuming…".into(), "waiting for the robot to stand still".into());
            }
            self.log(Level::Info, "Resumed.");
        }
        std::mem::take(&mut self.out)
    }

    /// (presses done, presses planned) of the current plan.
    /// While a job runs: where the robot was when its plan was made, and the plan.
    pub fn planned(&self) -> Option<(Pose, &[Press])> {
        self.active().then_some((self.plan_from, self.plan.as_slice()))
    }

    pub fn progress(&self) -> (usize, usize) {
        (self.index.min(self.plan.len()), self.plan.len())
    }
    /// The button the user should press now.
    pub fn expected(&self) -> Option<String> {
        (self.state == State::Aim && self.mode == Mode::Assist && !self.paused).then(|| self.plan[self.index].button())
    }

    /// How long the robot should take for press `i` of the plan (s).
    fn estimate(&self, i: usize) -> f64 {
        estimate(&self.plan[i], self.moves.get(i).copied().flatten().as_ref())
    }

    /// How long the robot should be moving for the whole plan (s): one press after another, or, pressing ahead, as
    /// the presses would be sent.
    fn moving_time(&self) -> f64 {
        if !self.ahead {
            return (0..self.plan.len()).map(|i| self.estimate(i)).sum();
        }
        let (mut t, mut sent, mut axis_done, mut all_done) = (0.0, f64::NEG_INFINITY, [0.0f64; 6], 0.0f64);
        for i in 0..self.plan.len() {
            t = self.ready_at(i, sent, &axis_done, all_done).max(t);
            sent = t;
            let done = t + self.estimate(i);
            if let Press::Jog { axis, .. } = self.plan[i] {
                axis_done[axis] = done;
            }
            all_done = all_done.max(done);
        }
        all_done
    }

    /// When press `i` may go, pressing ahead: the bot takes it, and the robot is done with the last press on its axis.
    /// A step press waits for all of them, as the robot may read the step size when it starts a move.
    fn ready_at(&self, i: usize, last: f64, axis_done: &[f64; 6], all_done: f64) -> f64 {
        let free = match self.plan[i] {
            Press::Jog { axis, .. } => axis_done[axis],
            Press::Step { .. } => all_done,
        };
        (last + self.press_gap).max(free)
    }

    pub fn start(&mut self, target: Target, mode: Mode, obs: &Observation, s: &Settings, now: f64) -> Vec<Action> {
        let target = whole_orientation(target, obs.pose.as_ref());
        if self.active() {
            self.log(Level::Warn, "A job is already running. Stop it first.");
        } else if let Some(pose) = obs.pose.filter(|_| obs.fresh(now)) {
            if let Some((level, _)) = obs.step {
                self.panel.level = level;
            }
            let plan = limits::plan(&pose, &target, self.panel.level, s, self.joints.as_ref());
            if let Some(why) = plan.blocked(s) {
                self.banner = ("Not started".into(), why.into());
                self.log(Level::Warn, format!("Not started, to stay within the joint limits: {why}"));
                return std::mem::take(&mut self.out);
            }
            self.warn_of_limits(&plan, s);
            // Moving several axes at once leaves the path between the presses unchecked, so not near a limit.
            let jogs = plan.presses.iter().filter(|p| matches!(p, Press::Jog { .. })).count();
            self.ahead = mode == Mode::Auto && s.press_ahead && jogs > 1 && plan.warning(s).is_none();
            self.moves = joint_moves(&pose, self.joints.as_ref(), &plan.presses);
            (self.plan, self.plan_from) = (plan.presses, pose);
            (self.target, self.mode, self.t_start) = (target, mode, now);
            (self.axis_done, self.all_done) = ([f64::NEG_INFINITY; 6], f64::NEG_INFINITY);
            (self.index, self.rounds, self.presses, self.retries) = (0, 0, 0, 0);
            (self.lost, self.blind, self.paused, self.resumed) = (None, 0.0, false, false);
            (self.postponed, self.was_postponed, self.refusals, self.opposites) = (None, [false; 6], 0, 0);
            self.tried_again = [false; 6];
            self.recover_why = String::new();
            self.detour.clear();
            self.refused_at.clear();
            // The first click can come before the next look at the numbers.
            (self.before, self.seq_before) = (pose, obs.seq);
            self.latest = (pose, obs.seq);
            let how = if self.ahead { ", sent without waiting for each," } else { "" };
            let text = format!(
                "Started: {} presses{how} about {:.0} s of moving   {}",
                self.plan.len(),
                self.moving_time(),
                describe_plan(&self.plan)
            );
            self.log(Level::Info, text);
            self.next(now);
        } else {
            self.log(Level::Warn, "The number table is not readable right now, so nothing was started.");
        }
        std::mem::take(&mut self.out)
    }

    pub fn cancel(&mut self, why: &str) -> Vec<Action> {
        if self.active() {
            self.end("Stopped", why, Level::Warn);
        }
        std::mem::take(&mut self.out)
    }

    pub fn tick(&mut self, now: f64, obs: &Observation, events: &[Event], s: &Settings) -> Vec<Action> {
        if let Some(t) = self.step_unconfirmed {
            let shown = obs.step.is_some_and(|(l, _)| l == self.panel.level);
            if shown || now - t > STEP_LATE_MAX {
                self.step_unconfirmed = None;
            }
        }
        for e in events {
            self.event(e, now, s);
        }
        if self.active() {
            if let Some(pose) = obs.pose.filter(|_| obs.fresh(now)) {
                if let Some(since) = self.lost.take() {
                    self.blind += now - since.max(self.t_press);
                    self.log(Level::Info, format!("The numbers are readable again, after {:.1} s.", now - since));
                }
                self.poll(now, obs, &pose, s);
            } else {
                if self.lost.is_none() {
                    let why = obs.why_lost(now);
                    self.log(Level::Warn, format!("Lost the number read-out ({why}); waiting for it to come back."));
                }
                let since = *self.lost.get_or_insert(obs.t_read);
                if self.mode == Mode::Auto && !self.paused && now - since > LOST_MAX {
                    self.fail("Lost the number read-out for too long. Check the robot before going on.");
                } else {
                    self.banner.1 = "Waiting for the number table to be readable again".into();
                }
            }
        }
        std::mem::take(&mut self.out)
    }

    // ---------------------------------------------------------------- events

    fn event(&mut self, e: &Event, now: f64, s: &Settings) {
        match e {
            Event::UserClick(b) if b.ends_with("Abort") => {
                if self.active() {
                    self.end("Stopped", "Abort was pressed on the panel", Level::Warn);
                }
            }
            Event::UserClick(b) => {
                let level = self.step_after(b, s);
                if level.is_some() {
                    self.step_unconfirmed = Some(now);
                }
                if !self.active() {
                    self.panel.level = level.unwrap_or(self.panel.level);
                } else if !crate::panel::moves_robot(b) && level.is_none() {
                    // Camera buttons do not matter.
                } else if self.mode == Mode::Auto && !self.paused {
                    self.panel.level = level.unwrap_or(self.panel.level);
                    self.end(
                        "Stopped",
                        &format!("You pressed {b} yourself, so automatic pressing stopped"),
                        Level::Warn,
                    );
                } else if self.state == State::Aim && !self.paused && *b == self.plan[self.index].button() {
                    self.pressed(now);
                } else if self.paused || matches!(self.state, State::Aim | State::CatchUp | State::Wrong) {
                    self.log(Level::Warn, format!("You pressed {b}; re-planning from where the robot ends up."));
                    self.panel.level = level.unwrap_or(self.panel.level);
                    // A second one does not cancel waiting for the first.
                    let moves = level.is_none();
                    if moves || self.state != State::Wrong {
                        (self.wrong_moves, self.wait, self.t_press) = (moves, self.motion_wait, now);
                        self.blind = 0.0;
                    }
                    self.state = State::Wrong;
                    self.wrong_why = "different button pressed";
                    self.out.push(Action::ClearHighlight);
                    self.banner = ("Checking…".into(), format!("you pressed {b}"));
                } else if let Some(level) = level {
                    // An extra step-size click while a move is being checked.
                    self.panel.level = level;
                }
            }
            Event::PressResult { button, error } => {
                if self.state != State::Sent || *button != self.plan[self.index].button() {
                    return;
                }
                match error {
                    None => self.pressed(now),
                    Some(e) => self.fail(&format!("Could not press {button}: {e}")),
                }
            }
        }
    }

    /// Step level after pressing `button`, or `None` if it is not a step button.
    fn step_after(&self, button: &str, s: &Settings) -> Option<usize> {
        let plus = match button {
            "Step+" => true,
            "Step-" => false,
            _ => return None,
        };
        Some(if plus == s.step_plus_larger {
            self.panel.level.saturating_sub(1)
        } else {
            (self.panel.level + 1).min(crate::common::STEP_LEVELS.len() - 1)
        })
    }

    fn pressed(&mut self, now: f64) {
        self.presses += 1;
        if self.presses > MAX_PRESSES {
            return self.fail("Stopped after too many presses; something is not responding as expected.");
        }
        if self.ahead {
            return self.pressed_ahead(now);
        }
        (self.state, self.t_press, self.last_press) = (State::After, now, now);
        self.blind = 0.0;
        self.wait = self.motion_wait;
        self.out.push(Action::ClearHighlight);
        self.banner = ("Checking…".into(), format!("waiting for the robot after {}", self.plan[self.index].button()));
    }

    /// A press of a plan that goes without waiting went through: on to the next, or wait for all of them to finish.
    fn pressed_ahead(&mut self, now: f64) {
        self.last_press = now;
        let done = now + self.estimate(self.index);
        match self.plan[self.index] {
            Press::Jog { axis, .. } => self.axis_done[axis] = done,
            Press::Step { level, .. } => {
                self.panel.level = level;
                self.step_unconfirmed = Some(now);
            }
        }
        self.all_done = self.all_done.max(done);
        // Until then the stream does not show where these presses leave the robot.
        self.unseen_until = self.all_done + self.motion_wait;
        self.index += 1;
        if self.index < self.plan.len() {
            return self.aim();
        }
        (self.state, self.t_press, self.blind) = (State::Final, now, 0.0);
        self.out.push(Action::ClearHighlight);
        let left = (self.all_done - now).max(0.0);
        self.banner = ("Checking the pose".into(), format!("the robot should be done in about {left:.0} s"));
    }

    // ---------------------------------------------------------------- states

    fn poll(&mut self, now: f64, obs: &Observation, pose: &Pose, s: &Settings) {
        self.latest = (*pose, obs.seq);
        match self.state {
            State::Idle => {}
            State::Aim if self.paused => {}
            State::Aim if self.resumed => {
                // The user may have moved the robot in the meantime.
                if now >= self.unseen_until && self.settled(now, obs, s) {
                    self.resumed = false;
                    self.replan(now, pose, s, "resumed", false);
                }
            }
            State::Aim if self.ahead => {
                let ready = self.ready_at(self.index, self.last_press, &self.axis_done, self.all_done);
                if self.mode == Mode::Auto && now >= ready {
                    (self.state, self.t_press) = (State::Sent, now);
                    self.out.push(Action::Press(self.plan[self.index].button()));
                }
            }
            State::Aim => {
                // The panel shows a different step size than the plan was made for: someone else changed it, or a
                // press was missed.
                if let Some(level) = self.settled_step(obs).filter(|l| *l != self.panel.level) {
                    self.log(Level::Warn, format!("The panel shows step size {}.", fmt_step(level)));
                    self.panel.level = level;
                    return self.replan(now, pose, s, "the panel's step size changed", true);
                }
                // Remember the pose from just before the press: by the time we hear about a click the robot may
                // already have moved.
                (self.before, self.seq_before) = (*pose, obs.seq);
                self.step_seen = obs.step.map(|(l, _)| l);
                self.step_late = self.step_unconfirmed.map(|_| self.panel.level);
                if self.mode == Mode::Auto && now - self.last_press >= self.press_gap {
                    (self.state, self.t_press) = (State::Sent, now);
                    self.out.push(Action::Press(self.plan[self.index].button()));
                }
            }
            State::Sent => {
                if now - self.t_press > PRESS_REPLY_TIMEOUT {
                    self.fail("Discord did not answer the press request, so it may or may not have gone through.");
                }
            }
            State::After => self.poll_after(now, obs, pose, s),
            State::CatchUp => {
                if now >= self.unseen_until && self.settled(now, obs, s) {
                    self.aim();
                }
            }
            State::Wrong => {
                // Until the stream shows the move, the numbers are from before it.
                let dt = now - self.t_press - self.blind;
                let seen = !self.wrong_moves || obs.last_moving > self.t_press || obs.t_change > self.t_press;
                if dt >= 1.2 && (seen || dt >= self.wait) && self.settled(now, obs, s) {
                    self.replan(now, pose, s, self.wrong_why, false);
                }
            }
            State::Recover => self.poll_recover(now, obs, pose, s),
            State::Final => self.poll_final(now, obs, pose, s),
        }
    }

    fn settled(&self, now: f64, obs: &Observation, s: &Settings) -> bool {
        now - obs.t_change >= s.settle && (!obs.has_banner || (obs.busy != Some(true) && now - obs.last_moving >= 0.35))
    }

    fn poll_after(&mut self, now: f64, obs: &Observation, pose: &Pose, s: &Settings) {
        let dt = now - self.t_press - self.blind;
        let (axis, positive, level) = match self.plan[self.index] {
            Press::Step { level, .. } => return self.poll_step(now, obs, pose, s, level, dt),
            Press::Jog { axis, positive, level } => (axis, positive, level),
        };
        let expect = step_value(level, axis) * if positive { 1.0 } else { -1.0 };
        let res = read_res(axis);
        if !shows(level, axis) {
            // Too small for the read-out to show; the final check covers it.
            let saw_moving = obs.last_moving >= self.t_press;
            let done = if !obs.has_banner {
                dt >= TINY_PRESS_WAIT
            } else if saw_moving {
                dt >= 0.6 && (self.settled(now, obs, s) || dt >= SETTLE_MAX)
            } else {
                dt >= self.wait
            };
            if done {
                if !obs.has_banner {
                    self.unseen_until = self.t_press + self.wait;
                }
                self.advance(now);
            }
            return;
        }
        if obs.seq == self.seq_before {
            let flicked = obs.has_banner
                && obs.last_moving >= self.t_press
                && obs.busy == Some(false)
                && now - obs.last_moving >= REFUSED_IDLE
                // The numbers were read since, so they would show a move.
                && obs.t_read >= obs.last_moving + REFUSED_IDLE;
            if flicked || dt > self.wait && obs.busy != Some(true) {
                self.refused(now, pose, s, flicked);
            }
            return;
        }
        // Not before the robot can have finished: numbers that stand still for a moment mid-move are not its end.
        if (!self.settled(now, obs, s) || dt < self.estimate(self.index)) && dt <= SETTLE_MAX {
            return;
        }
        let name = self.plan[self.index].button();
        let moved = jog_moved(axis, &self.before, pose);
        if (moved - expect).abs() <= (expect.abs() * 0.3).max(res * 1.6) {
            self.log(Level::Good, format!("{name}  {moved:+.1}{}", UNITS[axis]));
            return self.advance(now);
        }
        if moved.abs() <= res * 1.2 {
            return self.refused(now, pose, s, false);
        }
        self.log(Level::Warn, format!("{name} moved {moved:+.1}{}, expected {expect:+.1}", UNITS[axis]));
        if moved * expect < 0.0 && self.mode == Mode::Auto {
            self.opposites += 1;
            if self.opposites > 1 {
                return self.recover(now, "The robot moved the opposite way.");
            }
            // Most likely the numbers were read before an earlier move was over: look again once the robot stands
            // still, and plan from there. A robot that does go the other way shows it again on the next press.
            self.log(Level::Warn, "That reads as the opposite way; checking again once the robot stands still.");
            (self.state, self.wrong_moves, self.wrong_why) = (State::Wrong, true, "a move read as the opposite way");
            (self.wait, self.t_press, self.blind) = (self.motion_wait, now, 0.0);
            self.out.push(Action::ClearHighlight);
            self.banner = ("Checking…".into(), format!("{name} read as the opposite way"));
            return;
        }
        // Does the move fit another step size? Then the panel was not where we thought.
        let off = |l: usize| (moved.abs() - step_value(l, axis)).abs();
        let fits = (0..crate::common::STEP_LEVELS.len())
            .filter(|&l| moved * expect > 0.0 && off(l) <= (0.3 * step_value(l, axis)).max(res * 1.6))
            .min_by(|&a, &b| off(a).total_cmp(&off(b)));
        if let Some(l) = fits.filter(|&l| l != level) {
            self.panel.level = l;
            self.log(Level::Info, format!("Panel step size is {} (from the measured move).", fmt_step(l)));
        }
        self.replan(now, pose, s, "unexpected move size", true);
    }

    fn poll_step(&mut self, now: f64, obs: &Observation, pose: &Pose, s: &Settings, want: usize, dt: f64) {
        match obs.step {
            Some((level, t)) if t >= self.t_press && ![self.step_seen, self.step_late].contains(&Some(level)) => {
                self.panel.level = level;
                if level == want {
                    self.log(Level::Good, format!("Step size is now {}", fmt_step(want)));
                    self.advance(now);
                } else {
                    self.replan(now, pose, s, "the step size is not what the plan expected", true);
                }
            }
            // The text was there before the press: wait for it, rather than guess.
            Some(_) | None if dt > STEP_VERIFY_TIMEOUT && (obs.step.is_some() || self.step_seen.is_some()) => {
                if s.ignore_step_error {
                    let name = self.plan[self.index].button();
                    self.log(Level::Warn, format!("{name} did not show on the panel; going on as if it did."));
                    self.panel.level = want;
                    self.step_unconfirmed = Some(now);
                    self.advance(now);
                } else {
                    self.no_effect(now);
                }
            }
            Some(_) => {}
            None if self.step_seen.is_some() => {}
            // The panel text is not available: trust the press, the next move will show if it was wrong.
            None if dt >= STEP_ASSUME_DELAY => {
                self.panel.level = want;
                self.advance(now);
            }
            None => {}
        }
    }

    /// The step size the panel text shows, once it can no longer be from before a step press.
    fn settled_step(&self, obs: &Observation) -> Option<usize> {
        obs.step.filter(|_| self.step_unconfirmed.is_none()).map(|(l, _)| l)
    }

    /// A jog had no effect. A turn the robot refuses is left for later, then tried in smaller steps.
    /// `seen`: the banner showed the robot take the press and stop again, so no late move can follow.
    fn refused(&mut self, now: f64, pose: &Pose, s: &Settings, seen: bool) {
        let Press::Jog { axis, level, .. } = self.plan[self.index] else { return self.no_effect(now) };
        let when = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
        self.out.push(Action::Refused(crate::refusals::Refusal {
            when,
            button: self.plan[self.index].button(),
            pose: *pose,
            level,
            joints: self.joints.map(|q| limits::angles(&q)),
            seen,
        }));
        // A user may simply have missed the button; let them try once more. Not if the robot was seen to refuse it.
        if axis < 3 || self.mode == Mode::Assist && self.retries == 0 && !seen {
            return self.no_effect(now);
        }
        let name = self.plan[self.index].button();
        self.refusals += 1;
        if self.refusals > MAX_REFUSALS {
            return self.fail(&format!("The robot keeps refusing turns, {name} last. Check it before going on."));
        }
        let tol = |a: usize| if a < 3 { s.pos_tol } else { s.ang_tol };
        let go = to_go(pose, &self.target);
        let others = (0..6).any(|a| a != axis && go[a].is_some_and(|d| d.abs() > tol(a)));
        // What the model says about the arm here, to learn from where the robot refuses.
        let joints = self.joints.map_or("not known".into(), |q| {
            let a = limits::angles(&q);
            format!("J1 {:.0}° J2 {:.0}° J3 {:.0}° J4 {:.0}° J5 {:.0}° J6 {:.0}°", a[0], a[1], a[2], a[3], a[4], a[5])
        });
        let at: Vec<String> = (0..6).map(|a| format!("{} {}", AXES[a], fmt_axis(a, pose[a]))).collect();
        self.log(Level::Info, format!("Refused {name} at {}; the model's joints: {joints}", at.join(" ")));
        // What is left of this turn. Going somewhere else to turn is a long way for the last degree or two.
        let left = go[axis].unwrap_or(0.0);
        let near_enough = NEAR_ENOUGH_DEG.max(2.0 * s.ang_tol);
        let how = if !self.tried_again[axis] && !seen {
            // The press may only have got lost. After the wait below, it is safe to press again.
            self.tried_again[axis] = true;
            format!("{name} had no effect. Trying it once more.")
        } else if left.abs() <= near_enough {
            self.target[axis] = None;
            format!(
                "{name} was refused with {:.1}° to go. Leaving {} {:+.1}° off the target rather than moving away to \
                 turn.",
                left.abs(),
                AXES[axis],
                -left
            )
        } else if others && !self.was_postponed[axis] {
            // The other axes have to move anyway, so this costs nothing.
            (self.postponed, self.was_postponed[axis]) = (Some(axis), true);
            format!("{name} was refused. Moving the other axes first, then trying {} again.", AXES[axis])
        } else if self.refused_at.len() < MAX_PLACES {
            // It depends on where the arm is, so smaller steps do not help: go where the arm has the most room for the
            // turns, turn there, then go on to the target.
            let mut turns = self.target;
            for a in 3..6 {
                turns[a] = turns[a].or(Some(pose[a]));
            }
            for a in 0..3 {
                self.target[a] = self.target[a].or(Some(pose[a]));
            }
            self.refused_at.push([pose[0], pose[1], pose[2]]);
            let Some(xyz) = limits::turn_place(pose, &turns, s, self.joints.as_ref(), &self.refused_at) else {
                return self.fail(&format!(
                    "The robot refuses {name} here, and there is no place close by with room to turn. Move the arm \
                     somewhere else and try again."
                ));
            };
            let mut via = turns;
            (via[0], via[1], via[2]) = (Some(xyz[0]), Some(xyz[1]), Some(xyz[2]));
            // Turning there is the plan now; going back to the other axes first would undo it.
            // There first with the angles as they are, as the planner would turn first; then the turns there.
            let mut there = [None; 6];
            there[..3].copy_from_slice(&via[..3]);
            self.detour = [there, via].into();
            (self.postponed, self.was_postponed[axis]) = (None, true);
            let moves: Vec<String> = (0..3)
                .filter(|&a| (xyz[a] - pose[a]).abs() > 0.05)
                .map(|a| format!("{} {:+.0} in", AXES[a], xyz[a] - pose[a]))
                .collect();
            format!(
                "{name} was refused. Turning where the arm has more room ({}), then going on to the target.",
                moves.join(", ")
            )
        } else {
            return self.fail(&format!(
                "The robot refuses {name} here, also in {MAX_PLACES} places where the model says it has room. Its \
                 limits may differ from the model's: see the log for where it refused."
            ));
        };
        self.log(Level::Warn, how);
        // Plan again once the robot stands still; a move that was only late shows up meanwhile.
        (self.state, self.wrong_moves, self.wrong_why) = (State::Wrong, !seen, "refused turn");
        (self.wait, self.t_press, self.blind, self.retries) = (self.motion_wait, now, 0.0, 0);
        self.out.push(Action::ClearHighlight);
        self.banner = ("Finding another way…".into(), format!("{name} was refused"));
    }

    fn no_effect(&mut self, now: f64) {
        let name = self.plan[self.index].button();
        self.retries += 1;
        if self.mode == Mode::Auto {
            // A late press on top of a repeated one would move twice as far, so the robot is left to settle: if it
            // comes to rest on the target anyway, the error clears itself.
            return self.recover(now, &format!("{name} had no visible effect."));
        }
        if self.retries > MAX_RETRIES {
            return self.recover(now, &format!("{name} had no effect after {} tries.", MAX_RETRIES + 1));
        }
        self.log(Level::Warn, format!("No effect from {name}. Press it again."));
        self.aim();
    }

    /// A move went wrong, but only late presses and read-outs would show it: the job stops as any error does, and
    /// goes on watching the numbers. If the robot makes the move and comes to rest on the target, the error clears
    /// itself and the job ends in success.
    fn recover(&mut self, now: f64, why: &str) {
        self.recover_why = why.into();
        self.fail(why);
        self.state = State::Recover;
        self.t_press = now;
        self.banner.1 = format!("{why} The error clears itself if the robot makes the move.");
        self.log(Level::Warn, format!("{why} If the press was only late, the robot may still go on to the target."));
    }

    fn poll_recover(&mut self, now: f64, obs: &Observation, pose: &Pose, s: &Settings) {
        // No timeout: the stopped job stands until the robot makes the move, or the user resumes or cancels it.
        if !self.settled(now, obs, s) {
            return;
        }
        let off = |a: usize, e: f64| {
            if a < 3 { e.abs() > s.pos_tol } else { e.abs() > s.ang_tol }
        };
        let go = to_go(pose, &self.target);
        let some_off = (0..6).filter_map(|a| go[a].map(|e| (a, e))).any(|(a, e)| off(a, e));
        if some_off {
            return;
        }
        let why = std::mem::take(&mut self.recover_why);
        self.log(Level::Good, format!("{why} cleared itself: the robot came to rest on the target."));
        let at: Vec<String> = (0..6)
            .filter(|&a| self.target[a].is_some())
            .map(|a| format!("{} {}", AXES[a], fmt_axis(a, pose[a])))
            .collect();
        self.end("Target reached", &at.join("  "), Level::Good);
    }

    fn poll_final(&mut self, now: f64, obs: &Observation, pose: &Pose, s: &Settings) {
        let dt = now - self.t_press;
        if now < self.unseen_until {
            return;
        }
        if dt < FINAL_MIN_WAIT || (!self.settled(now, obs, s) && dt < SETTLE_MAX) {
            return;
        }
        if let Some(a) = self.postponed.take() {
            self.log(Level::Info, format!("Trying {} again.", AXES[a]));
            return self.replan(now, pose, s, "the refused turn", false);
        }
        let goal = self.detour.front().copied().unwrap_or(self.target);
        // The turns as the tool is really turned from the target, about the WORLD axes as the planner and the panel's
        // keys turn: with the tool tilted, two of the shown angles can each be a degree off while it is within a
        // fraction of one of its target.
        // Turns off as the planner counts them, in the whole degrees the panel shows: only those it would press for.
        let go = to_go(pose, &goal);
        let off = |a: usize, e: f64| {
            if a < 3 {
                e.abs() > s.pos_tol
            } else {
                e.abs() > s.ang_tol + 1e-6 && e.round_ties_even().abs() > s.ang_tol.floor()
            }
        };
        let worst = (0..6)
            .filter_map(|a| Some((a, go[a]?)))
            .filter(|&(a, e)| off(a, e))
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()));
        match worst {
            Some((a, e)) => {
                let why = format!("{} is {e:+.1}{} off", AXES[a], UNITS[a]);
                self.replan(now, pose, s, &why, true);
            }
            None if self.detour.pop_front().is_some() => {
                if self.detour.is_empty() {
                    self.log(Level::Info, "Turned there; going on to the target.");
                    self.replan(now, pose, s, "back from the detour", false);
                } else {
                    self.replan(now, pose, s, "turning there", false);
                }
            }
            None => {
                let at: Vec<String> = (0..6)
                    .filter(|&a| self.target[a].is_some())
                    .map(|a| format!("{} {}", AXES[a], fmt_axis(a, pose[a])))
                    .collect();
                let text = format!("{} presses, {:.0}s: {}", self.presses, now - self.t_start, at.join("  "));
                self.end("Target reached", &text, Level::Good);
            }
        }
    }

    // ---------------------------------------------------------------- transitions

    fn warn_of_limits(&mut self, plan: &limits::Plan, s: &Settings) {
        if let Some(n) = plan.warning(s) {
            self.log(Level::Warn, format!("This move brings {}.", n.text()));
        }
    }

    fn replan(&mut self, now: f64, pose: &Pose, s: &Settings, why: &str, counts: bool) {
        self.rounds += counts as u32;
        if self.rounds > MAX_ROUNDS {
            return self.fail("Could not reach the target within tolerance. It may be out of reach.");
        }
        let mut target = self.detour.front().copied().unwrap_or(self.target);
        if let Some(a) = self.postponed {
            target[a] = None;
        }
        let plan = limits::plan(pose, &target, self.panel.level, s, self.joints.as_ref());
        if let Some(why) = plan.blocked(s) {
            return self.fail(&format!("Stopped to stay within the joint limits: {why}"));
        }
        // Off by more than the tolerance, yet nothing to press that brings it nearer: as near as the presses go.
        if counts && plan.presses.is_empty() && self.detour.is_empty() && self.postponed.is_none() {
            let at: Vec<String> = (0..6)
                .filter(|&a| self.target[a].is_some())
                .map(|a| format!("{} {}", AXES[a], fmt_axis(a, pose[a])))
                .collect();
            let text = format!("as near as the presses go ({why}): {}", at.join("  "));
            self.log(Level::Info, format!("No press brings it nearer: {why}."));
            return self.end("Target reached", &text, Level::Good);
        }
        self.warn_of_limits(&plan, s);
        // Corrections go one press at a time, so that each is checked.
        self.ahead = false;
        self.moves = joint_moves(pose, self.joints.as_ref(), &plan.presses);
        (self.plan, self.plan_from) = (plan.presses, *pose);
        (self.index, self.retries) = (0, 0);
        let text = format!("Re-planned ({why}): {} presses   {}", self.plan.len(), describe_plan(&self.plan));
        self.log(Level::Warn, text);
        self.next(now);
    }

    fn advance(&mut self, now: f64) {
        self.index += 1;
        self.retries = 0;
        self.next(now);
    }

    fn next(&mut self, now: f64) {
        if let Some(p) = self.plan.get(self.index) {
            let checked = matches!(p, Press::Jog { level, .. } if visible(&p.button(), *level, false));
            if checked && now < self.unseen_until {
                self.state = State::CatchUp;
                self.out.push(Action::ClearHighlight);
                self.banner = ("Checking…".into(), "waiting for the stream to catch up".into());
            } else {
                self.aim();
            }
        } else {
            (self.state, self.t_press, self.blind) = (State::Final, now, 0.0);
            self.out.push(Action::ClearHighlight);
            self.banner = ("Checking the pose".into(), "comparing the read-out with the target".into());
        }
    }

    fn aim(&mut self) {
        let p = self.plan[self.index];
        self.state = State::Aim;
        // A press can come before the next look at the numbers: it starts from here.
        (self.before, self.seq_before) = self.latest;
        if self.paused {
            let next = format!("next: {}  ·  {} of {}", p.label(), self.index + 1, self.plan.len());
            self.banner = ("Paused".into(), next);
            return;
        }
        let verb = if self.mode == Mode::Auto { "Pressing" } else { "Press" };
        let ahead = if self.ahead { "  ·  without waiting" } else { "" };
        self.banner = (
            format!("{verb} {}", p.button().replace('-', "−")),
            format!("{} of {}  ·  {}{ahead}", self.index + 1, self.plan.len(), p.label()),
        );
        self.out.push(Action::Highlight(p.button()));
    }

    /// Stop pressing, but keep the job, so that the user can resume, cancel or abort.
    fn fail(&mut self, why: &str) {
        (self.state, self.paused, self.resumed) = (State::Aim, true, false);
        // While paused the plan is not looked at; resuming makes a new one.
        self.banner = ("Needs attention".into(), why.into());
        self.out.push(Action::ClearHighlight);
        self.log(Level::Bad, format!("Needs attention: {why}  (Resume, Cancel or ABORT)"));
    }

    fn end(&mut self, title: &str, detail: &str, level: Level) {
        self.state = State::Idle;
        self.banner = (title.into(), detail.into());
        self.out.push(Action::ClearHighlight);
        self.log(level, format!("{title}: {detail}"));
    }

    fn log(&mut self, level: Level, text: impl Into<String>) {
        self.out.push(Action::Log(level, text.into()));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const POSE: Pose = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];
    const AT_TARGET: Pose = [62.0, 0.0, -18.0, 180.0, -3.0, 0.0];

    fn settings() -> Settings {
        let mut s = Settings::default();
        s.press_ahead = false;
        s
    }

    fn observe(pose: Pose, now: f64) -> Observation {
        let mut obs = Observation::default();
        obs.set_pose(pose, now);
        obs.step = Some((3, 0.0));
        obs
    }

    /// An auto job to move X from 60 to 62 at panel level 3 (two X+ of an inch each).
    fn running(s: &Settings, obs: &Observation) -> Guide {
        let mut g = Guide::new(3);
        g.set_manual_wait(0.5);
        g.start([Some(62.0), None, None, None, None, None], Mode::Auto, obs, s, 0.0);
        g
    }

    /// One tick on the fake clock. A press the guide asked for is answered, so the plan carries on.
    fn run(g: &mut Guide, now: f64, obs: &mut Observation, s: &Settings) {
        obs.t_read = now;
        let events = if g.state == State::Sent {
            vec![Event::PressResult { button: g.plan[g.index].button(), error: None }]
        } else {
            Vec::new()
        };
        g.tick(now, obs, &events, s);
    }

    #[test]
    fn a_stopped_job_clears_itself_when_the_robot_makes_the_move_late() {
        let s = settings();
        let mut obs = observe(POSE, 0.0);
        let mut g = running(&s, &obs);
        assert_eq!(g.plan, vec![Press::Jog { axis: 0, positive: true, level: 3 }; 2]);

        run(&mut g, 0.1, &mut obs, &s); // Aim presses X+ for the first time
        assert_eq!(g.state, State::Sent);
        run(&mut g, 0.2, &mut obs, &s); // the press goes through; the robot does not move
        assert_eq!(g.state, State::After);
        run(&mut g, 0.8, &mut obs, &s); // no effect: the job stops, but keeps watching the numbers
        assert_eq!(g.state, State::Recover);
        assert!(g.paused());
        assert_eq!(g.banner.0, "Needs attention");

        obs.set_pose(AT_TARGET, 1.0); // the late move arrives
        run(&mut g, 1.0, &mut obs, &s); // the robot has not come to rest yet
        assert_eq!(g.state, State::Recover);
        run(&mut g, 1.85, &mut obs, &s); // at rest on the target: the error clears itself
        assert_eq!(g.state, State::Idle);
        assert_eq!(g.banner.0, "Target reached");
    }

    #[test]
    fn a_stop_stands_until_the_user_says_otherwise() {
        let s = settings();
        let mut obs = observe(POSE, 0.0);
        let mut g = running(&s, &obs);

        run(&mut g, 0.1, &mut obs, &s);
        run(&mut g, 0.2, &mut obs, &s);
        run(&mut g, 0.8, &mut obs, &s);
        assert_eq!(g.state, State::Recover);
        assert!(g.paused());
        assert_eq!(g.banner.0, "Needs attention");
        assert!(g.banner.1.contains("X+ had no visible effect"));

        run(&mut g, 5.0, &mut obs, &s); // no timeout: the robot never made the move, the stop stands
        assert!(g.paused());
        assert_eq!(g.banner.0, "Needs attention");

        g.resume(6.0); // the user carries on: the watch ends, the job re-plans from where it is
        assert!(!g.paused());
        assert_eq!(g.state, State::Aim);
    }
}
