//! Runs whole jobs against the simulated robot.
use r08_twin::common::{Settings, Target};
use r08_twin::guide::{Action, Event, Guide, Mode};
use r08_twin::reader::Observation;
use r08_twin::sim::Sim;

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
        self.sim.tick(self.now, &mut self.obs);
        let ev = std::mem::take(&mut self.events);
        let a = self.guide.tick(self.now, &self.obs, &ev, &self.s);
        self.handle(a);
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
