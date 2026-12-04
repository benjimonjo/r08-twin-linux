//! Runs whole jobs against the simulated robot.
use r08_twin::common::{Settings, Target};
use r08_twin::guide::{Action, Event, Guide, Mode};
use r08_twin::latency::{Latency, visible};
use r08_twin::reader::Observation;
use r08_twin::sim::Sim;
use std::collections::VecDeque;

const START: [f64; 6] = [60.0, 0.0, -18.0, 180.0, -3.0, 0.0];

struct Rig {
    sim: Sim,
    guide: Guide,
    obs: Observation,
    s: Settings,
    now: f64,
    events: Vec<Event>,
    pressed: Vec<String>,
    log: String,
    /// The stream shows everything this much later.
    delay: f64,
    banner: bool,
    live: Observation,
    stream: VecDeque<(f64, Observation)>,
    latency: Latency,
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
            log: String::new(),
            delay: 0.0,
            banner: true,
            live: Observation::default(),
            stream: VecDeque::new(),
            latency: Latency::default(),
        };
        rig.sim.tick(rig.now, &mut rig.obs);
        rig
    }
    fn start(&mut self, target: Target, mode: Mode) {
        let a = self.guide.start(target, mode, &self.obs, &self.s, self.now);
        self.handle(a);
    }
    fn press(&mut self, b: &str) {
        self.sim.press(b);
        self.pressed.push(b.into());
    }
    fn handle(&mut self, actions: Vec<Action>) {
        for a in actions {
            match a {
                Action::Press(b) => {
                    self.press(&b);
                    self.events.push(Event::PressResult { button: b, error: None });
                }
                Action::Log(_, t) => self.log += &format!("{:.1} {t}\n", self.now),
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
                self.latency.pressed(self.now, &self.obs, self.latency.wait());
            }
        }
        self.latency.tick(self.now, &self.obs);
        self.guide.motion_wait = self.latency.wait();
        let a = self.guide.tick(self.now, &self.obs, &ev, &self.s);
        self.handle(a);
    }
    fn look(&mut self) {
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
            if !self.guide.active() {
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
        r.guide.active()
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
fn auto_notices_when_a_small_turn_had_no_effect() {
    let mut r = Rig::new();
    r.sim.ignore = 1;
    r.sim.level = 3;
    r.guide.panel.level = 3;
    r.look();
    r.start([None, None, None, None, None, Some(4.0)], Mode::Auto);
    r.run();
    assert_eq!(r.guide.banner.0, "Needs attention", "{}", r.log);
    assert_eq!(r.pressed.len(), 1);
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
