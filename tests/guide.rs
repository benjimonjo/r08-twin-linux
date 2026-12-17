//! Runs whole jobs against the simulated robot.
use r08_twin::common::{Settings, Target};
use r08_twin::guide::{Action, Event, Guide, Mode};
use r08_twin::latency::{Latency, visible};
use r08_twin::reader::Observation;
use r08_twin::sim::Sim;
use std::collections::VecDeque;

const START: [f64; 6] = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];

type Refuse = dyn Fn(&str, usize, &[f64; 6]) -> bool;

struct Rig {
    sim: Sim,
    guide: Guide,
    obs: Observation,
    s: Settings,
    now: f64,
    events: Vec<Event>,
    pressed: Vec<String>,
    /// When each of `pressed` was pressed.
    press_times: Vec<f64>,
    log: String,
    /// The stream shows everything this much later.
    delay: f64,
    banner: bool,
    live: Observation,
    stream: VecDeque<(f64, Observation)>,
    latency: Latency,
    /// The panel's step text shows up this much later.
    step_lag: f64,
    steps: VecDeque<(f64, Option<usize>)>,
    /// The panel does nothing the first time this button is pressed.
    drop: Option<&'static str>,
    /// The robot refuses a press when this says so: (button, panel step level, pose on the stream).
    refuse: Option<Box<Refuse>>,
    /// The robot goes the other way on this axis.
    reverse: Option<&'static str>,
}

impl Rig {
    fn new() -> Self {
        let mut rig = Self {
            sim: Sim::new(START, 2),
            guide: Guide::new(2),
            obs: Observation::default(),
            s: Settings::default(),
            now: 10.0,
            events: vec![],
            pressed: vec![],
            press_times: vec![],
            log: String::new(),
            delay: 0.0,
            banner: true,
            live: Observation::default(),
            stream: VecDeque::new(),
            latency: Latency::default(),
            step_lag: 0.0,
            steps: VecDeque::new(),
            drop: None,
            refuse: None,
            reverse: None,
        };
        // Most tests are about checking each press; pressing ahead has tests of its own.
        rig.s.press_ahead = false;
        rig.sim.tick(rig.now, &mut rig.obs);
        rig
    }
    fn start(&mut self, target: Target, mode: Mode) {
        let a = self.guide.start(target, mode, &self.obs, &self.s, self.now);
        self.handle(a);
    }
    fn press(&mut self, b: &str) {
        let pose = self.obs.pose.unwrap_or_default();
        if self.drop == Some(b) {
            self.drop = None;
        } else if self.refuse.as_ref().is_some_and(|f| f(b, self.sim.level, &pose)) {
            self.sim.refuse();
        } else if let Some(axis) = self.reverse.filter(|a| b.len() == a.len() + 1 && b.starts_with(a)) {
            self.sim.press(&format!("{axis}{}", if b.ends_with('+') { '-' } else { '+' }));
        } else {
            self.sim.press(b);
        }
        self.pressed.push(b.into());
        self.press_times.push(self.now);
    }
    fn handle(&mut self, actions: Vec<Action>) {
        for a in actions {
            match a {
                Action::Press(b) => {
                    self.press(&b);
                    self.events.push(Event::PressResult { button: b, error: None });
                }
                Action::Log(_, t) => self.log += &format!("{:.1} {t}\n", self.now),
                Action::Refused(r) => self.log += &format!("{:.1} KEPT {}\n", self.now, r.line()),
                _ => {}
            }
        }
    }
    fn step(&mut self) {
        self.now += 0.05;
        let ev = std::mem::take(&mut self.events);
        self.look();
        for e in &ev {
            if let Event::UserClick(b) | Event::PressResult { button: b, error: None } = e
                && visible(b, self.guide.panel.level, self.obs.has_banner)
            {
                // As the core does.
                if self.guide.pressing_ahead() {
                    self.latency.pressed_unseen(self.now, self.latency.wait());
                } else {
                    self.latency.pressed(self.now, &self.obs, self.latency.wait());
                }
            }
        }
        self.latency.tick(self.now, &self.obs);
        self.guide.motion_wait = self.latency.wait();
        let a = self.guide.tick(self.now, &self.obs, &ev, &self.s);
        self.handle(a);
    }
    fn look(&mut self) {
        self.look_at_robot();
        if self.step_lag > 0.0 {
            self.steps.push_back((self.now, self.obs.step.map(|s| s.0)));
            while self.steps.len() > 1 && self.steps[1].0 <= self.now - self.step_lag {
                self.steps.pop_front();
            }
            self.obs.step = self.steps[0].1.map(|l| (l, self.now));
        }
    }
    fn look_at_robot(&mut self) {
        if self.delay == 0.0 {
            return self.sim.tick(self.now, &mut self.obs);
        }
        self.sim.tick(self.now, &mut self.live);
        self.stream.push_back((self.now, self.live.clone()));
        while self.stream.front().is_some_and(|(t, _)| *t <= self.now - self.delay) {
            let (_, old) = self.stream.pop_front().unwrap();
            self.obs.set_pose(old.pose.unwrap(), self.now);
            (self.obs.has_banner, self.obs.busy) = (self.banner, old.busy.filter(|_| self.banner));
            if self.obs.busy == Some(true) {
                self.obs.last_moving = self.now;
            }
        }
        // The panel's text does not come from the stream.
        self.obs.step = self.live.step;
    }
    fn lagging(delay: f64, banner: bool) -> Self {
        let mut rig = Self { delay, banner, ..Self::new() };
        (0..200).for_each(|_| rig.step());
        rig
    }
    /// Run until the job ends; in assist mode a willing user presses whatever is asked.
    fn run(&mut self) {
        for i in 0..40_000 {
            // Ended, or stopped after an error and waiting for the user.
            if !self.guide.active() || self.guide.holding() || self.guide.in_recover() {
                return;
            }
            if let (0, Some(b)) = (i % 20, self.guide.expected()) {
                self.press(&b);
                self.events.push(Event::UserClick(b));
            }
            self.step();
        }
        panic!("job never ended\n{}", self.log);
    }
}

fn target() -> Target {
    [Some(48.3), Some(7.2), Some(-10.0), None, Some(20.0), Some(-35.0)]
}
const GOAL: [f64; 6] = [48.3, 7.2, -10.0, 180.0, 20.0, -35.0];

#[test]
fn both_modes_reach_the_target() {
    for mode in [Mode::Assist, Mode::Auto] {
        for shows_step in [true, false] {
            let mut r = Rig::new();
            r.sim.shows_step = shows_step;
            r.obs.step = None;
            r.start(target(), mode);
            r.run();
            assert_eq!(r.guide.banner.0, "Target reached", "{mode:?}\n{}", r.log);
            assert!(r.sim.error_to(&GOAL) <= 1.0, "{}", r.log);
        }
    }
}

#[test]
fn recovers_when_the_panel_step_size_was_wrong() {
    let mut r = Rig::new();
    r.sim.shows_step = false;
    r.obs.step = None;
    r.sim.level = 3; // the guide believes 2
    r.start(target(), Mode::Assist);
    r.run();
    assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
    assert!(r.log.contains("from the measured move"));
}

#[test]
fn replans_after_the_user_presses_something_else() {
    let mut r = Rig::new();
    r.start([Some(70.0), None, None, None, None, None], Mode::Assist);
    r.press("Y+");
    r.events.push(Event::UserClick("Y+".into()));
    r.run();
    assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
    assert!(r.log.contains("You pressed Y+"));
}

#[test]
fn auto_never_repeats_a_press_that_had_no_effect() {
    let mut r = Rig::new();
    r.sim.ignore = 1;
    r.start([Some(70.0), None, None, None, None, None], Mode::Auto);
    r.run();
    assert_eq!(r.guide.banner.0, "Needs attention");
    assert_eq!(r.pressed.len(), 1);
}

#[test]
fn auto_stops_when_the_read_out_is_lost() {
    let mut r = Rig::new();
    r.start(target(), Mode::Auto);
    (0..40).for_each(|_| r.step());
    r.sim.visible = false;
    r.run();
    let n = r.pressed.len();
    assert!(r.guide.banner.1.contains("read-out"), "{}", r.log);
    (0..200).for_each(|_| r.step());
    assert_eq!(r.pressed.len(), n);
}

#[test]
fn auto_stops_when_the_user_or_panel_intervenes() {
    for button in ["Abort", "Safe Abort", "X+", "Step-"] {
        let mut r = Rig::new();
        r.start(target(), Mode::Auto);
        (0..10).for_each(|_| r.step());
        r.events.push(Event::UserClick(button.into()));
        r.step();
        assert!(!r.guide.active(), "{button}");
    }
    let mut r = Rig::new();
    r.start(target(), Mode::Auto);
    r.events.push(Event::UserClick("Cam Up".into()));
    r.step();
    assert!(r.guide.active(), "camera buttons are harmless");
}

#[test]
fn auto_respects_the_bot_cooldown_and_failed_presses() {
    let mut r = Rig::new();
    r.start(target(), Mode::Auto);
    r.step();
    r.events = vec![Event::PressResult { button: r.pressed[0].clone(), error: Some("panel not open".into()) }];
    r.step();
    assert!(r.guide.banner.1.contains("panel not open"));
}

#[test]
fn refuses_to_start_without_a_fresh_reading() {
    let mut r = Rig::new();
    r.now += 10.0;
    r.start(target(), Mode::Auto);
    assert!(!r.guide.active());
}

#[test]
fn jobs_work_on_a_stream_that_lags() {
    for mode in [Mode::Assist, Mode::Auto] {
        for (delay, banner) in [(1.5, true), (1.5, false), (6.0, true), (6.0, false)] {
            let mut r = Rig::lagging(delay, banner);
            r.start(target(), mode);
            r.run();
            let case = format!("{mode:?} {delay} {banner}\n{}", r.log);
            assert_eq!(r.guide.banner.0, "Target reached", "{case}");
            assert!(r.sim.error_to(&GOAL) <= 1.0, "{case}");
            assert!(!r.log.contains("No effect") && !r.log.contains("Re-planned"), "{case}");
            let (measured, _) = r.latency.measured().unwrap();
            assert!((measured - delay).abs() < 0.2, "measured {measured}: {case}");
        }
    }
}

#[test]
fn replans_only_once_a_late_stream_shows_the_wrong_press() {
    let mut r = Rig::lagging(4.0, true);
    r.start([Some(70.0), None, None, None, None, None], Mode::Assist);
    r.press("X-");
    r.events.push(Event::UserClick("X-".into()));
    // The user waits for the new instructions.
    while r.guide.expected().is_none() || r.events.len() == 1 {
        r.step();
    }
    let moved = r.obs.pose.unwrap()[0];
    assert!((moved - START[0]).abs() > 0.5, "planned from the old position\n{}", r.log);
    r.run();
    assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
}

#[test]
fn never_goes_beyond_a_joint_limit() {
    for mode in [Mode::Assist, Mode::Auto] {
        let mut r = Rig::new();
        r.start([Some(130.0), None, None, None, None, None], mode);
        assert!(!r.guide.active() && r.pressed.is_empty());
        assert_eq!(r.guide.banner.0, "Not started");
        assert!(r.log.contains("joint limits"), "{}", r.log);
        r.s.limit_stop = false;
        r.start([Some(130.0), None, None, None, None, None], mode);
        assert!(r.guide.active(), "can be turned off");
    }
}

#[test]
fn a_manual_timeout_counts_at_once() {
    let mut r = Rig::new();
    r.sim.ignore = 1;
    r.start([Some(70.0), None, None, None, None, None], Mode::Auto);
    let waits = |r: &mut Rig, wait: f64, steps: usize| {
        for _ in 0..steps {
            r.now += 0.05;
            r.look();
            let ev = std::mem::take(&mut r.events);
            r.guide.set_manual_wait(wait);
            let a = r.guide.tick(r.now, &r.obs, &ev, &r.s);
            r.handle(a);
        }
        r.guide.active() && !r.guide.holding() && !r.guide.in_recover()
    };
    assert!(waits(&mut r, 30.0, 500), "25 s of 30");
    assert!(!waits(&mut r, 3.0, 2), "turned down while waiting");
    assert!(r.guide.banner.1.contains("no visible effect"), "{}", r.log);
}

#[test]
fn small_turns_do_not_get_stuck() {
    for mode in [Mode::Assist, Mode::Auto] {
        for (delay, banner) in [(0.0, true), (1.5, true), (6.0, false)] {
            for turn in [2.0, 3.0, 5.0, 11.0, 35.0] {
                let mut r = if delay == 0.0 { Rig::new() } else { Rig::lagging(delay, banner) };
                r.start([None, None, None, None, None, Some(turn)], mode);
                r.run();
                let case = format!("{mode:?} {delay} {banner} {turn}\n{}", r.log);
                assert_eq!(r.guide.banner.0, "Target reached", "{case}");
                assert!(!r.log.contains("Re-planned"), "{case}");
                assert!(r.pressed.len() <= 8, "{case}");
                assert!(!r.log.contains("@0.5") && !r.log.contains("@0.1"), "{case}");
            }
        }
    }
}

#[test]
fn auto_notices_when_a_small_turn_had_no_effect_and_tries_once_more() {
    let mut r = Rig::new();
    r.sim.ignore = 1;
    r.sim.level = 3;
    r.guide.panel.level = 3;
    r.look();
    r.start([None, None, None, None, None, Some(4.0)], Mode::Auto);
    r.run();
    assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
    assert!(r.log.contains("Za+ had no effect. Trying it once more."), "{}", r.log);
    assert!(!r.log.contains("Lifting"), "a lost press is no reason for a detour\n{}", r.log);
    assert_eq!(r.pressed.len(), 3, "the lost one and two that worked");
}

#[test]
fn a_short_loss_of_the_numbers_only_pauses_the_job() {
    for mode in [Mode::Assist, Mode::Auto] {
        // Lost at different moments of the job, for longer than the robot needs for a step.
        for from in [1, 10, 25, 60, 100, 160] {
            let mut r = Rig::new();
            r.start([None, None, None, None, None, Some(96.0)], mode);
            for i in 0..420 {
                r.sim.visible = !(from..from + 240).contains(&i);
                let (n, lost) = (r.pressed.len(), !r.obs.fresh(r.now + 0.05) && !r.sim.visible);
                if let (0, false, Some(b)) = (i % 20, lost, r.guide.expected()) {
                    r.press(&b);
                    r.events.push(Event::UserClick(b));
                }
                r.step();
                assert!(!lost || r.pressed.len() == n, "pressed blindly\n{}", r.log);
            }
            r.run();
            let case = format!("{mode:?} {from}\n{}", r.log);
            assert_eq!(r.guide.banner.0, "Target reached", "{case}");
            assert!(r.log.contains("readable again") && !r.log.contains("No effect"), "{case}");
        }
    }
}

#[test]
fn pause_presses_nothing_and_resume_goes_on_from_where_the_robot_is() {
    for jog in [false, true] {
        let mut r = Rig::lagging(0.8, true);
        r.start(target(), Mode::Auto);
        while r.pressed.len() < 3 {
            r.step();
        }
        let a = r.guide.pause();
        r.handle(a);
        assert!(r.guide.paused(), "{}", r.log);
        let sent = r.pressed.len();
        // The press already on its way is checked; then nothing happens, however long the pause.
        (0..2400).for_each(|_| r.step());
        assert!(r.guide.holding() && r.guide.active(), "{}", r.log);
        assert_eq!(r.pressed.len(), sent, "{}", r.log);
        assert_eq!(r.guide.banner.0, "Paused");
        if jog {
            // Moving the robot by hand while paused does not end the job.
            r.press("X+");
            r.events.push(Event::UserClick("X+".into()));
            (0..400).for_each(|_| r.step());
            assert!(r.guide.holding(), "{}", r.log);
            assert_eq!(r.pressed.len(), sent + 1);
        }
        let a = r.guide.resume(r.now);
        r.handle(a);
        r.run();
        assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
        assert!(r.sim.error_to(&GOAL) <= 1.0, "{}", r.log);
    }
}

#[test]
fn a_lost_read_out_does_not_end_a_paused_job() {
    let mut r = Rig::new();
    r.start(target(), Mode::Auto);
    while r.pressed.len() < 2 {
        r.step();
    }
    let a = r.guide.pause();
    r.handle(a);
    (0..400).for_each(|_| r.step());
    r.obs.t_read -= 100.0;
    let stale = r.obs.clone();
    for _ in 0..1000 {
        r.now += 0.05;
        let a = r.guide.tick(r.now, &stale, &[], &r.s);
        r.handle(a);
    }
    assert!(r.guide.paused(), "{}", r.log);
}

#[test]
fn after_an_error_nothing_is_pressed_until_resumed() {
    for mode in [Mode::Assist, Mode::Auto] {
        let mut r = Rig::new();
        r.sim.ignore = if mode == Mode::Auto { 1 } else { 3 };
        r.start([Some(70.0), None, None, None, None, None], mode);
        r.run();
        assert_eq!(r.guide.banner.0, "Needs attention", "{mode:?}\n{}", r.log);
        assert!(r.guide.active() && (r.guide.holding() || r.guide.in_recover()) && r.guide.expected().is_none());
        let n = r.pressed.len();
        (0..2000).for_each(|_| r.step());
        assert_eq!(r.pressed.len(), n, "{}", r.log);
        let a = r.guide.resume(r.now);
        r.handle(a);
        r.run();
        assert_eq!(r.guide.banner.0, "Target reached", "{mode:?}\n{}", r.log);
    }
    // Cancel after an error ends the job.
    let mut r = Rig::new();
    r.sim.ignore = 1;
    r.start([Some(70.0), None, None, None, None, None], Mode::Auto);
    r.run();
    let a = r.guide.cancel("Stopped by you");
    r.handle(a);
    assert!(!r.guide.active());
}

/// Needs a change of step size: from 5 in to 1 in, then down to 0.05 in.
fn fine_target() -> Target {
    [Some(START[0] + 3.4), None, Some(START[2] - 1.35), None, None, None]
}

#[test]
fn a_slow_step_text_is_waited_for_or_ignored() {
    for mode in [Mode::Assist, Mode::Auto] {
        for (lag, ignore) in [(1.0, false), (2.5, false), (6.0, true), (6.0, false)] {
            let mut r = Rig::new();
            (r.step_lag, r.s.ignore_step_error) = (lag, ignore);
            (0..200).for_each(|_| r.step());
            r.start(fine_target(), mode);
            r.run();
            let case = format!("{mode:?} {lag} {ignore}\n{}", r.log);
            let complained = r.log.contains("No effect") || r.log.contains("no visible effect");
            if lag > 3.5 && !ignore {
                assert!(complained, "{case}");
                continue;
            }
            assert_eq!(r.guide.banner.0, "Target reached", "{case}");
            assert!(!complained && !r.log.contains("expected"), "{case}");
            assert_eq!(r.log.contains("going on as if it did"), lag > 3.5, "{case}");
        }
    }
}

#[test]
fn an_ignored_step_error_is_put_right_by_the_next_move() {
    for mode in [Mode::Assist, Mode::Auto] {
        let mut r = Rig::new();
        r.s.ignore_step_error = true;
        r.start(fine_target(), mode);
        r.drop = Some("Step-");
        r.run();
        let case = format!("{mode:?}\n{}", r.log);
        assert_eq!(r.guide.banner.0, "Target reached", "{case}");
        assert!(r.log.contains("going on as if it did"), "{case}");
    }
}

#[test]
fn follows_a_step_size_changed_by_someone_else() {
    for mode in [Mode::Assist, Mode::Auto] {
        for at in [5, 60, 150] {
            let mut r = Rig::new();
            r.start(fine_target(), mode);
            for i in 0..at {
                if !r.guide.active() {
                    break;
                }
                if let (0, Some(b)) = (i % 20, r.guide.expected()) {
                    r.press(&b);
                    r.events.push(Event::UserClick(b));
                }
                r.step();
            }
            // Another controller in Discord, whose clicks this app does not see.
            r.sim.level = 0;
            // Seen before the next press; a click in the same instant cannot be helped.
            r.step();
            r.run();
            let case = format!("{mode:?} {at}\n{}", r.log);
            assert_eq!(r.guide.banner.0, "Target reached", "{case}");
            assert!(r.sim.error_to(&[START[0] + 3.4, 0.0, START[2] - 1.35, 180.0, -3.0, 0.0]) <= 0.2, "{case}");
            assert!(r.log.contains("The panel shows step size 36"), "{case}");
            assert!(!r.log.contains("expected"), "jogged at the wrong step size\n{case}");
        }
    }
}

#[test]
fn a_missing_step_text_is_not_taken_for_success() {
    let mut r = Rig::new();
    r.start(fine_target(), Mode::Auto);
    // The step press is not carried out, and the panel text is gone for a moment.
    r.sim.ignore = 1;
    while r.pressed.is_empty() {
        r.step();
    }
    r.sim.shows_step = false;
    (0..30).for_each(|_| r.step());
    r.sim.shows_step = true;
    r.run();
    assert!(r.log.contains("no visible effect") || r.guide.banner.0 == "Target reached", "{}", r.log);
    assert!(!r.log.contains("expected"), "jogged at a step size it only assumed\n{}", r.log);
}

#[test]
fn turns_go_about_the_world_axes_even_with_za_near_180() {
    // From the robot on 2026-12-10: here Xa+ makes the read-out's Xa go down, and the guide took it as the opposite way.
    let start = [48.0, -12.0, 21.4, 127.0, 11.0, -163.0];
    let goal = [48.0, -12.0, 21.4, -172.0, 7.0, -160.0];
    for mode in [Mode::Assist, Mode::Auto] {
        let mut r = Rig::new();
        r.sim = Sim::new(start, 2);
        r.sim.tick(r.now, &mut r.obs);
        r.start([None, None, None, Some(goal[3]), Some(goal[4]), Some(goal[5])], mode);
        r.run();
        let case = format!("{mode:?}\n{}", r.log);
        assert_eq!(r.guide.banner.0, "Target reached", "{case}");
        assert!(!r.log.contains("opposite way") && !r.log.contains("expected"), "{case}");
        assert!(r.sim.error_to(&goal) <= 1.0, "{case}");
    }
}

#[test]
fn a_refused_turn_waits_until_the_other_axes_have_moved() {
    for mode in [Mode::Auto, Mode::Assist] {
        let mut r = Rig::new();
        // Za+ only works once Y has moved.
        r.refuse = Some(Box::new(|b, _, p| b == "Za+" && p[1] < 10.0));
        r.start([None, Some(12.0), None, None, None, Some(45.0)], mode);
        r.run();
        let case = format!("{mode:?}\n{}", r.log);
        assert_eq!(r.guide.banner.0, "Target reached", "{case}");
        assert!(r.log.contains("Za+ was refused. Moving the other axes first"), "{case}");
        assert!(r.log.contains("Trying Za again"), "{case}");
        assert!(r.sim.error_to(&[60.0, 12.0, -18.0, 180.0, -3.0, 45.0]) <= 1.0, "{case}");
    }
}

#[test]
fn a_turn_refused_here_is_made_where_the_arm_has_room() {
    for mode in [Mode::Auto, Mode::Assist] {
        let mut r = Rig::new();
        // Refused where the arm is, in any step size; fine a few inches away.
        r.refuse = Some(Box::new(|b, _, p| b == "Za+" && (p[0] - 60.0).hypot(p[1]).hypot(p[2] + 18.0) < 3.0));
        r.start([None, None, None, None, None, Some(30.0)], mode);
        r.run();
        let case = format!("{mode:?}\n{}", r.log);
        assert_eq!(r.guide.banner.0, "Target reached", "{case}");
        assert!(r.log.contains("Turning where the arm has more room"), "{case}");
        assert!(!r.log.contains("smaller steps"), "smaller steps do not help where the place is the reason\n{case}");
        assert!(r.log.contains("Refused Za+ at X +60.0"), "where it was refused is logged\n{case}");
        assert!(r.sim.error_to(&[60.0, 0.0, -18.0, 180.0, -3.0, 30.0]) <= 1.0, "back where it was\n{case}");
    }
}

#[test]
fn the_last_degree_of_a_refused_turn_is_left_rather_than_moving_away() {
    for mode in [Mode::Auto, Mode::Assist] {
        let mut r = Rig::new();
        // Only the very end of the turn is refused.
        r.refuse = Some(Box::new(|b, _, p| b == "Za+" && p[5] > 28.5));
        r.start([None, None, None, None, None, Some(30.0)], mode);
        r.run();
        let case = format!("{mode:?}\n{}", r.log);
        assert_eq!(r.guide.banner.0, "Target reached", "{case}");
        assert!(!r.log.contains("Turning where the arm has more room"), "it does not move away\n{case}");
        assert!(r.log.contains("Leaving Za"), "and says what it left\n{case}");
        assert!(r.sim.error_to(&[60.0, 0.0, -18.0, 180.0, -3.0, 30.0]) <= 2.0, "close to the target\n{case}");
    }
}

#[test]
fn a_turn_refused_down_low_is_made_elsewhere() {
    for mode in [Mode::Auto, Mode::Assist] {
        let mut r = Rig::new();
        // Only refused while the tool is low; the first place tried may be low too.
        r.refuse = Some(Box::new(|b, _, p| b == "Za+" && p[2] < -10.0));
        r.start([None, None, None, None, None, Some(30.0)], mode);
        r.run();
        let case = format!("{mode:?}\n{}", r.log);
        assert_eq!(r.guide.banner.0, "Target reached", "{case}");
        assert!(r.sim.error_to(&[60.0, 0.0, -18.0, 180.0, -3.0, 30.0]) <= 1.0, "back at the same height\n{case}");
    }
}

#[test]
fn a_turn_that_is_always_refused_stops_the_job() {
    let mut r = Rig::new();
    r.refuse = Some(Box::new(|b, _, _| b == "Za+"));
    r.start([None, Some(8.0), None, None, None, Some(30.0)], Mode::Auto);
    r.run();
    assert_eq!(r.guide.banner.0, "Needs attention", "{}", r.log);
    assert!(r.guide.banner.1.contains("refuses Za+") || r.guide.banner.1.contains("keeps refusing"), "{}", r.log);
    assert!(r.log.contains("Turning where the arm has more room"), "tried elsewhere before giving up\n{}", r.log);
    assert!(r.log.contains("Y+"), "the other axes still moved\n{}", r.log);
}

#[test]
fn a_refusal_is_seen_at_once_from_the_banner() {
    for mode in [Mode::Auto, Mode::Assist] {
        for (delay, banner) in [(0.0, true), (2.0, true), (2.0, false)] {
            let mut r = if delay == 0.0 { Rig::new() } else { Rig::lagging(delay, banner) };
            r.refuse = Some(Box::new(|b, _, p| b == "Za+" && p[1] < 10.0));
            r.start([None, Some(12.0), None, None, None, Some(45.0)], mode);
            r.run();
            let case = format!("{mode:?} {delay} {banner}\n{}", r.log);
            assert_eq!(r.guide.banner.0, "Target reached", "{case}");
            // From the press of Za+ to the moment it counts as refused.
            let time = |text: &str| -> f64 {
                let line = r.log.lines().find(|l| l.contains(text)).unwrap_or_else(|| panic!("{text}: {case}"));
                line.split(' ').next().unwrap().parse().unwrap()
            };
            let took = time("was refused") - time("Started");
            // Kept with the whole position, and how it showed.
            let kept = r.log.lines().find(|l| l.contains("KEPT")).unwrap_or_else(|| panic!("kept: {case}"));
            assert!(kept.contains("Za+ refused at step") && kept.contains("Xa ") && kept.contains("Za "), "{kept}");
            let how = if banner { "showed MOVING" } else { "had no effect" };
            assert!(r.log.lines().filter(|l| l.contains("KEPT")).any(|l| l.contains(how)), "{how}: {case}");
            // Without the banner it can only wait for the error timeout (10 s here), twice: once more, then refused.
            if banner {
                assert!(took < 12.0, "{took:.1} s: {case}");
            } else {
                assert!(took > 20.0, "{took:.1} s: {case}");
            }
        }
    }
}

/// The time from the start of the job to its end, and the rig.
fn timed(delay: f64, ahead: bool, prepare: impl Fn(&mut Rig)) -> (f64, Rig) {
    let mut r = Rig::lagging(delay, true);
    r.s.press_ahead = ahead;
    prepare(&mut r);
    let t0 = r.now;
    r.start(target(), Mode::Auto);
    r.run();
    (r.now - t0, r)
}

#[test]
fn pressing_ahead_reaches_the_target_sooner_on_a_late_stream() {
    let (careful, c) = timed(4.0, false, |_| {});
    let (ahead, r) = timed(4.0, true, |_| {});
    for r in [&c, &r] {
        assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
        assert!(r.sim.error_to(&GOAL) <= 1.0, "{}", r.log);
    }
    assert!(r.log.contains("sent without waiting"), "{}", r.log);
    assert!(!r.log.contains("Re-planned"), "{}", r.log);
    assert!(ahead < careful * 0.6, "ahead {ahead:.0} s, careful {careful:.0} s\n{}", r.log);
}

#[test]
fn pressing_ahead_waits_for_the_last_press_on_the_same_axis_and_for_the_bot() {
    let (_, r) = timed(4.0, true, |_| {});
    let jogs: Vec<(usize, f64)> = r
        .pressed
        .iter()
        .zip(&r.press_times)
        .filter(|(b, _)| !b.starts_with("Step"))
        .map(|(b, t)| (["X", "Y", "Z", "Xa", "Ya", "Za"].iter().position(|a| *a == &b[..b.len() - 1]).unwrap(), *t))
        .collect();
    for w in r.press_times.windows(2) {
        assert!(w[1] - w[0] >= 1.1 - 1e-9, "{:?}", r.press_times);
    }
    // Different axes go at the bot's pace; the same axis only once the robot should be done with the last press, which
    // for a long one is well after the bot would take it.
    let gaps: Vec<f64> = jogs.windows(2).filter(|w| w[0].0 == w[1].0).map(|w| w[1].1 - w[0].1).collect();
    assert!(gaps.iter().any(|g| *g > 2.0), "{gaps:?}\n{}", r.log);
    assert!(jogs.windows(2).any(|w| w[0].0 != w[1].0 && w[1].1 - w[0].1 < 1.2), "{jogs:?}");
}

#[test]
fn a_press_lost_while_pressing_ahead_is_put_right_one_press_at_a_time() {
    let (_, r) = timed(2.0, true, |r| r.drop = Some("X-"));
    assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
    assert!(r.sim.error_to(&GOAL) <= 1.0, "{}", r.log);
    let replanned = r.log.find("Re-planned").expect("the lost press is noticed");
    assert!(!r.log[replanned..].contains("without waiting"), "{}", r.log);
}

#[test]
fn assist_and_moves_near_a_limit_wait_for_each_press() {
    let mut r = Rig::new();
    r.s.press_ahead = true;
    r.start(target(), Mode::Assist);
    r.run();
    assert_eq!(r.guide.banner.0, "Target reached", "{}", r.log);
    assert!(!r.log.contains("without waiting"), "{}", r.log);
}

#[test]
fn a_robot_that_goes_the_other_way_is_looked_at_again_then_stopped() {
    let mut r = Rig::new();
    r.reverse = Some("X");
    r.start(target(), Mode::Auto);
    r.run();
    assert!(r.guide.holding() || r.guide.in_recover(), "{}", r.log);
    assert!(r.log.contains("checking again") && r.log.contains("Needs attention: The robot moved the opposite way"));
    // Once to look again, once more to be sure.
    assert_eq!(r.pressed.iter().filter(|b| b.starts_with("X")).count(), 2, "{}", r.log);
}

#[test]
fn a_turn_tolerance_finer_than_the_panel_shows_still_ends() {
    // The panel shows turns in whole degrees: a tolerance of 0.5° cannot always be seen to be met.
    for mode in [Mode::Assist, Mode::Auto] {
        for turn in [0.6, 1.0, 1.4, 2.6, 7.0, -3.4] {
            let mut r = Rig::new();
            r.s.ang_tol = 0.5;
            r.s.pos_tol = 0.25;
            r.start([None, None, None, None, None, Some(turn)], mode);
            r.run();
            let case = format!("{mode:?} {turn}\n{}", r.log);
            assert_eq!(r.guide.banner.0, "Target reached", "{case}");
            assert!(r.log.matches("Re-planned").count() <= 3, "{case}");
        }
    }
}

#[test]
fn a_tilted_tool_that_ends_a_degree_off_as_shown_ends_the_job() {
    // As on the picture tour: the tool tilted 59°, Za one degree off as the panel shows it, at 0.25 in / 0.5°.
    let start = [54.0, -28.6, 21.6, -147.0, -59.0, -36.0];
    for mode in [Mode::Assist, Mode::Auto] {
        for (xa, za) in [(-146.0, -37.0), (-147.0, -37.0), (-146.0, -36.0), (-145.0, -38.0)] {
            let mut r = Rig::new();
            r.sim = r08_twin::sim::Sim::new(start, 4);
            r.sim.tick(r.now, &mut r.obs);
            r.s.ang_tol = 0.5;
            r.s.pos_tol = 0.25;
            r.start([Some(54.0), Some(-28.7), Some(21.6), Some(xa), Some(-59.0), Some(za)], mode);
            r.run();
            let case = format!("{mode:?} {xa} {za}\n{}", r.log);
            assert_eq!(r.guide.banner.0, "Target reached", "{case}");
        }
    }
}
