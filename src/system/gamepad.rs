//! Game controller: what each input does, and turning held inputs into jog presses.
//!
//! [`PadLogic`] has no I/O, so its rules can be tested: one press at a time, nothing is queued up while a stick is held,
//! and after anything surprising (a new layer, a refused press, a reconnect) the jog inputs must be let go first.
use crate::common::AXES;
use crate::core::SharedCore;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

/// A Step press waits this long for its turn, then it is dropped.
const STEP_KEEP: f64 = 1.5;
/// Pull at which a trigger counts as a pressed button.
const TRIGGER_CLICK: f64 = 0.9;
const VIEW_DEADZONE: f64 = 0.15;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Input {
    South,
    East,
    West,
    North,
    L1,
    R1,
    /// Trigger used as an analogue input.
    L2Pull,
    R2Pull,
    /// Trigger pulled all the way, used as a button.
    L2,
    R2,
    Select,
    Start,
    Guide,
    L3,
    R3,
    Up,
    Down,
    Left,
    Right,
    Touchpad,
    /// Mute (DualSense), Share (Xbox Series) or Capture (Switch).
    Misc,
}

impl Input {
    pub const ALL: [Self; 21] = {
        use Input::*;
        [
            South, East, West, North, L1, R1, L2Pull, R2Pull, L2, R2, Select, Start, Guide, L3, R3, Up, Down, Left,
            Right, Touchpad, Misc,
        ]
    };
}

/// What a button does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Does {
    Nothing,
    /// Axis number, and whether it goes up.
    Jog(usize, bool),
    StepUp,
    StepDown,
    Abort,
    /// Pause a running move, or go on with it.
    Pause,
    /// Empty the target fields.
    Clear,
    /// Let the app press its way to the target.
    Go,
    HoldAngle,
    HoldView,
    ZoomIn,
    ZoomOut,
}

impl Does {
    pub fn all() -> Vec<Self> {
        let jogs = (0..6).flat_map(|a| [Self::Jog(a, true), Self::Jog(a, false)]);
        use Does::*;
        [Nothing]
            .into_iter()
            .chain(jogs)
            .chain([StepUp, StepDown, Abort, Pause, Clear, Go, HoldAngle, HoldView, ZoomIn, ZoomOut])
            .collect()
    }
    pub fn label(self) -> String {
        match self {
            Self::Nothing => "–".into(),
            Self::Jog(a, plus) => format!("{}{}", AXES[a.min(5)], if plus { "+" } else { "−" }),
            Self::StepUp => "Step+".into(),
            Self::StepDown => "Step−".into(),
            Self::Abort => "ABORT".into(),
            Self::Pause => "Pause / resume".into(),
            Self::Clear => "Clear".into(),
            Self::Go => "Go".into(),
            Self::HoldAngle => "Angle hold".into(),
            Self::HoldView => "View hold".into(),
            Self::ZoomIn => "Zoom in".into(),
            Self::ZoomOut => "Zoom out".into(),
        }
    }
}

/// What one direction pair of a stick does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Drives {
    Nothing,
    Axis(usize),
    OrbitX,
    OrbitY,
    PanX,
    PanY,
}

impl Drives {
    pub fn all(layer: Layer) -> Vec<Self> {
        use Drives::*;
        if layer == Layer::View {
            vec![Nothing, OrbitX, OrbitY, PanX, PanY]
        } else {
            [Nothing].into_iter().chain((0..6).map(Axis)).collect()
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Nothing => "–",
            Self::Axis(a) => AXES[a.min(5)],
            Self::OrbitX => "Orbit H",
            Self::OrbitY => "Orbit V",
            Self::PanX => "Pan H",
            Self::PanY => "Pan V",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Stick {
    pub to: Drives,
    pub invert: bool,
}

/// The sticks have three sets of functions; holding a modifier switches between them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Layer {
    #[default]
    Position,
    Angle,
    View,
}

impl Layer {
    pub const ALL: [Self; 3] = [Self::Position, Self::Angle, Self::View];
    pub fn name(self) -> &'static str {
        ["Position", "Angle", "View"][self as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PadMode {
    /// Press the jog panel's buttons.
    Press,
    /// Only move the target pose in the window.
    Target,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PadConfig {
    pub enabled: bool,
    pub mode: PadMode,
    /// Name of the controller to use; otherwise whichever is being used.
    pub device: Option<String>,
    pub buttons: BTreeMap<Input, Does>,
    /// Per [`Layer`]: left ↔, left ↕, right ↔, right ↕. Right and up are positive.
    pub sticks: [[Stick; 4]; 3],
    /// How far a stick must be pushed to jog.
    pub threshold: f64,
    /// Seconds between presses while an input is held.
    pub repeat: f64,
    /// Do not press again before the robot has stopped.
    pub wait_idle: bool,
}

impl Default for PadConfig {
    fn default() -> Self {
        use Drives::*;
        let s = |to, invert| Stick { to, invert };
        Self {
            enabled: false,
            mode: PadMode::Target,
            device: None,
            buttons: [
                (Input::L1, Does::HoldView),
                (Input::R1, Does::HoldAngle),
                (Input::L2Pull, Does::ZoomOut),
                (Input::R2Pull, Does::ZoomIn),
                (Input::Start, Does::Abort),
                (Input::Select, Does::Clear),
                (Input::R3, Does::Go),
                (Input::Up, Does::StepUp),
                (Input::Down, Does::StepDown),
                (Input::Left, Does::Jog(5, true)),
                (Input::Right, Does::Jog(5, false)),
                // The same directions as the left stick has for angles.
                (Input::West, Does::Jog(3, true)),
                (Input::East, Does::Jog(3, false)),
                (Input::South, Does::Jog(4, true)),
                (Input::North, Does::Jog(4, false)),
            ]
            .into(),
            sticks: [
                // The left stick moves the tool as seen from the front, facing the robot.
                [s(Axis(1), false), s(Axis(0), true), s(Axis(5), true), s(Axis(2), false)],
                [s(Axis(3), true), s(Axis(4), true), s(Nothing, false), s(Axis(5), false)],
                [s(OrbitX, true), s(OrbitY, false), s(PanX, false), s(PanY, false)],
            ],
            threshold: 0.5,
            repeat: 1.2,
            wait_idle: true,
        }
    }
}

impl PadConfig {
    /// Saved settings contain the default bindings of their time. Replace those, but nothing the user changed.
    pub fn upgrade(&mut self) {
        let new = Self::default();
        // The second set of defaults, then the first.
        let mut second = new.clone();
        for i in [Input::Left, Input::Right, Input::Select, Input::R3] {
            second.buttons.remove(&i);
        }
        (second.sticks[0][0].invert, second.sticks[0][1].invert, second.sticks[2][1].invert) = (true, false, true);
        let mut first = second.clone();
        for i in [Input::West, Input::East, Input::South, Input::North] {
            first.buttons.remove(&i);
        }
        first.sticks.iter_mut().flatten().for_each(|s| s.invert = false);
        first.sticks[0][2].to = Drives::Nothing;
        if [first, second].iter().any(|old| (&self.buttons, &self.sticks) == (&old.buttons, &old.sticks)) {
            (self.buttons, self.sticks) = (new.buttons, new.sticks);
        }
        // New functions go on their usual button if nothing was ever chosen for it.
        for (i, d) in [(Input::Select, Does::Clear), (Input::R3, Does::Go)] {
            if !self.buttons.values().any(|b| *b == d) {
                self.buttons.entry(i).or_insert(d);
            }
        }
    }

    pub fn button(&self, i: Input) -> Does {
        self.buttons.get(&i).copied().unwrap_or(Does::Nothing)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Family {
    DualSense,
    DualShock4,
    #[default]
    Xbox,
    SwitchPro,
}

impl Family {
    /// Inputs that are not on the controller's picture do nothing, so no binding is ever hidden.
    pub fn has(self, i: Input) -> bool {
        match i {
            Input::L2 | Input::R2 | Input::Touchpad => matches!(self, Self::DualSense | Self::DualShock4),
            Input::Misc => self != Self::DualShock4,
            _ => true,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PadState {
    pub name: String,
    pub family: Family,
    /// Left ↔, left ↕, right ↔, right ↕. Right and up are positive.
    pub sticks: [f64; 4],
    pub triggers: [f64; 2],
    pub down: BTreeSet<Input>,
}

impl PadState {
    /// 0..1
    fn value(&self, i: Input) -> f64 {
        match i {
            Input::L2Pull => self.triggers[0],
            Input::R2Pull => self.triggers[1],
            Input::L2 => (self.triggers[0] >= TRIGGER_CLICK) as u8 as f64,
            Input::R2 => (self.triggers[1] >= TRIGGER_CLICK) as u8 as f64,
            _ => self.down.contains(&i) as u8 as f64,
        }
    }
    fn at_rest(&self) -> bool {
        self.down.is_empty() && self.sticks.iter().chain(&self.triggers).all(|v| v.abs() < 0.5)
    }
    pub fn pressed(&self, i: Input) -> bool {
        self.value(i) >= 0.5
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct PadOutput {
    pub layer: Layer,
    /// Wanted jog per axis, -1..1.
    pub jog: [f64; 6],
    /// Orbit ↔, orbit ↕, pan ↔, pan ↕, zoom; each -1..1.
    pub view: [f64; 5],
    /// Panel button to press now.
    pub press: Option<String>,
    pub abort: bool,
    /// Pause or resume the running move.
    pub pause: bool,
    /// Empty the target fields now.
    pub clear: bool,
    /// Start moving to the target now.
    pub go: bool,
}

/// What the window needs to know about the controller.
#[derive(Default)]
pub struct Pad {
    pub state: Option<PadState>,
    pub names: Vec<String>,
    pub out: PadOutput,
    /// When these were asked for. The window does them, because it has the target.
    pub clear: Option<f64>,
    pub go: Option<f64>,
    pub error: Option<String>,
}

#[derive(Default)]
pub struct PadLogic {
    layer: Layer,
    /// The jog inputs were let go since the last surprise.
    armed: bool,
    before: Option<BTreeSet<Input>>,
    step: Option<(&'static str, f64)>,
}

fn deflection(v: f64, deadzone: f64) -> f64 {
    if v.abs() < deadzone { 0.0 } else { v.signum() * ((v.abs() - deadzone) / (1.0 - deadzone)).clamp(0.01, 1.0) }
}

impl PadLogic {
    /// Ignore the jog inputs until they have been let go.
    pub fn disarm(&mut self) {
        self.armed = false;
        self.step = None;
    }

    /// `ready`: a panel button may be pressed now.
    pub fn update(&mut self, s: &PadState, c: &PadConfig, ready: bool, now: f64) -> PadOutput {
        self.update_timed(s, c, ready, &[f64::NEG_INFINITY; 6], now)
    }

    /// The same, where `free` says when the robot should be done with the last press on each axis. A held axis is only
    /// pressed again from then on, and of the held axes that are free, the one free the longest goes first, so that
    /// they take turns as their moves end.
    pub fn update_timed(&mut self, s: &PadState, c: &PadConfig, ready: bool, free: &[f64; 6], now: f64) -> PadOutput {
        let bound = || c.buttons.iter().map(|(i, d)| (*i, *d)).filter(|(i, _)| s.family.has(*i));
        let down: BTreeSet<Input> = bound().map(|(i, _)| i).filter(|i| s.pressed(*i)).collect();
        let holds = |d: Does| down.iter().any(|i| c.button(*i) == d);
        // Whatever is already held when the controller appears does not count as pressed.
        let before = self.before.replace(down.clone()).unwrap_or_else(|| down.clone());
        let hit = |d: Does| down.difference(&before).any(|i| c.button(*i) == d);

        let layer = if holds(Does::HoldView) {
            Layer::View
        } else if holds(Does::HoldAngle) {
            Layer::Angle
        } else {
            Layer::Position
        };
        if layer != self.layer {
            // Otherwise letting go of "View hold" with the stick still pushed would move the robot.
            self.disarm();
            self.layer = layer;
        }

        let mut out = PadOutput { layer, abort: hit(Does::Abort), ..Default::default() };
        for (v, stick) in s.sticks.iter().zip(&c.sticks[layer as usize]) {
            let v = if stick.invert { -v } else { *v };
            let view = match stick.to {
                Drives::Nothing => continue,
                Drives::Axis(a) => {
                    if let Some(j) = out.jog.get_mut(a) {
                        *j += deflection(v, c.threshold.clamp(0.1, 0.95));
                    }
                    continue;
                }
                Drives::OrbitX => 0,
                Drives::OrbitY => 1,
                Drives::PanX => 2,
                Drives::PanY => 3,
            };
            out.view[view] += deflection(v, VIEW_DEADZONE);
        }
        for (i, d) in bound() {
            match d {
                Does::Jog(a, plus) if s.pressed(i) && a < 6 => out.jog[a] += if plus { 1.0 } else { -1.0 },
                Does::ZoomIn => out.view[4] += deflection(s.value(i), VIEW_DEADZONE),
                Does::ZoomOut => out.view[4] -= deflection(s.value(i), VIEW_DEADZONE),
                _ => {}
            }
        }
        out.jog.iter_mut().chain(&mut out.view).for_each(|v| *v = v.clamp(-1.0, 1.0));

        out.pause = hit(Does::Pause);
        out.clear = hit(Does::Clear);
        // Not while the target is still being moved: a stick is easily pressed by accident while it is pushed.
        out.go = hit(Does::Go) && !out.clear && out.jog == [0.0; 6];

        self.armed |= out.jog == [0.0; 6];
        if !self.armed {
            out.jog = [0.0; 6];
        }
        if out.abort {
            self.disarm();
            out.jog = [0.0; 6];
            (out.clear, out.go, out.pause) = (false, false, false);
            return out;
        }
        if c.mode == PadMode::Target {
            self.step = None;
            return out;
        }
        if hit(Does::StepUp) {
            self.step = Some(("Step+", now));
        } else if hit(Does::StepDown) {
            self.step = Some(("Step-", now));
        }
        self.step = self.step.filter(|(_, t)| now - t <= STEP_KEEP);
        if ready {
            // Step first: the user pressed it because the next jog should use the new size.
            out.press = self.step.take().map(|(b, _)| b.to_owned()).or_else(|| {
                let pushed = |a: &usize| out.jog[*a].abs();
                let a = (0..6)
                    .filter(|a| out.jog[*a] != 0.0 && free[*a] <= now)
                    .min_by(|a, b| free[*a].total_cmp(&free[*b]).then(pushed(b).total_cmp(&pushed(a))))?;
                Some(format!("{}{}", AXES[a], if out.jog[a] > 0.0 { "+" } else { "-" }))
            });
        }
        out
    }
}

const BUTTONS: [(sdl3::gamepad::Button, Input); 17] = {
    use sdl3::gamepad::Button as B;
    [
        (B::South, Input::South),
        (B::East, Input::East),
        (B::West, Input::West),
        (B::North, Input::North),
        (B::LeftShoulder, Input::L1),
        (B::RightShoulder, Input::R1),
        (B::Back, Input::Select),
        (B::Start, Input::Start),
        (B::Guide, Input::Guide),
        (B::LeftStick, Input::L3),
        (B::RightStick, Input::R3),
        (B::DPadUp, Input::Up),
        (B::DPadDown, Input::Down),
        (B::DPadLeft, Input::Left),
        (B::DPadRight, Input::Right),
        (B::Touchpad, Input::Touchpad),
        (B::Misc1, Input::Misc),
    ]
};

fn read(g: &sdl3::gamepad::Gamepad) -> PadState {
    use sdl3::gamepad::{Axis, GamepadType as T};
    let axis = |a| (g.axis(a) as f64 / 32767.0).clamp(-1.0, 1.0);
    PadState {
        name: g.name().unwrap_or_default(),
        family: match g.r#type() {
            T::PS5 => Family::DualSense,
            T::PS4 | T::PS3 => Family::DualShock4,
            T::NintendoSwitchPro
            | T::NintendoSwitchJoyconLeft
            | T::NintendoSwitchJoyconRight
            | T::NintendoSwitchJoyconPair => Family::SwitchPro,
            _ => Family::Xbox,
        },
        // SDL counts down as positive.
        sticks: [axis(Axis::LeftX), -axis(Axis::LeftY), axis(Axis::RightX), -axis(Axis::RightY)],
        triggers: [axis(Axis::TriggerLeft), axis(Axis::TriggerRight)],
        down: BUTTONS.iter().filter(|(b, _)| g.button(*b)).map(|(_, i)| *i).collect(),
    }
}

/// Start the controller thread. It ends with the process.
pub fn spawn(core: &SharedCore, repaint: impl Fn() + Send + 'static) {
    let core = core.clone();
    std::thread::spawn(move || {
        if let Err(e) = run(&core, repaint) {
            core.lock().unwrap().pad.error = Some(format!("Controllers are not available: {e}"));
        }
    });
}

fn run(core: &SharedCore, repaint: impl Fn()) -> Result<(), sdl3::Error> {
    // SDL is only used here, so this thread is its main thread.
    sdl3::hint::set("SDL_NO_SIGNAL_HANDLERS", "1");
    // Discord usually has the focus while jogging.
    sdl3::hint::set("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1");
    let sdl = sdl3::init()?;
    let pads = sdl.gamepad()?;
    pads.set_events_processing_state(false);
    let mut open: Vec<(sdl3::joystick::JoystickId, sdl3::gamepad::Gamepad)> = vec![];
    let mut current = None;
    let mut logic = PadLogic::default();
    let mut last: Option<PadState> = None;
    let mut look_at = 0.0;
    loop {
        pads.update();
        let now = crate::common::clock();
        if now >= look_at {
            look_at = now + 0.5;
            let found = pads.gamepads()?;
            open.retain(|(id, g)| g.connected() && found.contains(id));
            for id in found {
                if !open.iter().any(|(o, _)| *o == id)
                    && let Ok(g) = pads.open(id)
                {
                    open.push((id, g));
                }
            }
        }
        let mut states: Vec<_> = open.iter().filter(|(_, g)| g.connected()).map(|(id, g)| (*id, read(g))).collect();
        let wanted = {
            let mut c = core.lock().unwrap();
            c.pad.names = states.iter().map(|(_, s)| s.name.clone()).collect();
            c.pad_cfg.device.clone()
        };
        // A chosen controller that is unplugged is not replaced by another one.
        states.retain(|(_, s)| wanted.as_ref().is_none_or(|w| *w == s.name));
        let in_use = states.iter().find(|(id, _)| Some(*id) == current);
        // Change over only while the current one is at rest. Programs like SC Controller add a pad nobody touches.
        let pick = match in_use {
            Some((id, s)) if !s.at_rest() => Some(*id),
            _ => states.iter().find(|(_, s)| !s.at_rest()).or(in_use).or(states.last()).map(|(id, _)| *id),
        };
        if pick != current {
            current = pick;
            logic = PadLogic::default();
        }
        let state = states.into_iter().find(|(id, _)| Some(*id) == current).map(|(_, s)| s);
        let changed = state != last;
        let mut c = core.lock().unwrap();
        c.pad_tick(&mut logic, state.clone(), now);
        let busy = c.pad.out.jog != [0.0; 6] || c.pad.out.view != [0.0; 5];
        drop(c);
        last = state;
        if changed || busy {
            repaint();
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// SDL, also when it is built into the program, can look for controllers, with none attached.
    #[test]
    fn sdl_looks_for_controllers() {
        sdl3::hint::set("SDL_NO_SIGNAL_HANDLERS", "1");
        let sdl = sdl3::init().unwrap();
        let pads = sdl.gamepad().unwrap();
        pads.update();
        pads.gamepads().unwrap();
    }

    fn cfg() -> PadConfig {
        PadConfig { enabled: true, mode: PadMode::Press, ..Default::default() }
    }
    fn pad(sticks: [f64; 4], down: &[Input]) -> PadState {
        PadState { sticks, down: down.iter().copied().collect(), ..Default::default() }
    }
    const REST: [f64; 4] = [0.0; 4];
    const UP: [f64; 4] = [0.0, 1.0, 0.0, 0.0];

    #[test]
    fn a_held_stick_presses_only_when_ready_and_stops_with_the_stick() {
        let (c, mut l) = (cfg(), PadLogic::default());
        l.update(&pad(REST, &[]), &c, true, 0.0);
        assert_eq!(l.update(&pad(UP, &[]), &c, true, 0.1).press.as_deref(), Some("X-"));
        assert_eq!(l.update(&pad(UP, &[]), &c, false, 0.2).press, None);
        assert_eq!(l.update(&pad(UP, &[]), &c, true, 1.4).press.as_deref(), Some("X-"));
        assert_eq!(l.update(&pad(REST, &[]), &c, true, 1.5).press, None);
        // Below the threshold.
        assert_eq!(l.update(&pad([0.4, -0.4, 0.0, 0.0], &[]), &c, true, 1.6).press, None);
        // The strongest direction wins.
        assert_eq!(l.update(&pad([-0.7, 0.0, 0.0, -0.9], &[]), &c, true, 1.7).press.as_deref(), Some("Z-"));
    }

    #[test]
    fn leaving_a_layer_with_the_stick_pushed_does_not_jog() {
        let (c, mut l) = (cfg(), PadLogic::default());
        l.update(&pad(REST, &[]), &c, true, 0.0);
        let o = l.update(&pad(UP, &[Input::L1]), &c, true, 0.1);
        assert_eq!((o.layer, o.press.clone(), o.view[1] > 0.9), (Layer::View, None, true));
        assert_eq!(l.update(&pad(UP, &[]), &c, true, 0.2).press, None);
        l.update(&pad(REST, &[]), &c, true, 0.3);
        assert_eq!(l.update(&pad(UP, &[]), &c, true, 0.4).press.as_deref(), Some("X-"));
    }

    #[test]
    fn nothing_held_at_connect_or_after_a_refusal_counts() {
        let (mut c, mut l) = (cfg(), PadLogic::default());
        let o = l.update(&pad(UP, &[Input::Start, Input::Up]), &c, true, 0.0);
        assert_eq!((o.press, o.abort), (None, false));
        l.update(&pad(REST, &[]), &c, true, 0.1);
        assert!(l.update(&pad(UP, &[]), &c, true, 0.2).press.is_some());
        l.disarm();
        assert_eq!(l.update(&pad(UP, &[]), &c, true, 0.3).press, None);
        // The same for a button that jogs.
        c.buttons.insert(Input::South, Does::Jog(3, false));
        l.update(&pad(REST, &[]), &c, true, 0.4);
        assert_eq!(l.update(&pad(REST, &[Input::South]), &c, true, 0.5).press.as_deref(), Some("Xa-"));
        l.disarm();
        assert_eq!(l.update(&pad(REST, &[Input::South]), &c, true, 0.6).press, None);
    }

    #[test]
    fn abort_is_immediate_fires_once_and_stops_the_jog() {
        let (c, mut l) = (cfg(), PadLogic::default());
        l.update(&pad(REST, &[]), &c, true, 0.0);
        l.update(&pad(UP, &[]), &c, true, 0.1);
        let o = l.update(&pad(UP, &[Input::Start]), &c, false, 0.2);
        assert_eq!((o.abort, o.press, o.jog), (true, None, [0.0; 6]));
        let o = l.update(&pad(UP, &[Input::Start]), &c, true, 0.3);
        assert_eq!((o.abort, o.press), (false, None));
    }

    #[test]
    fn held_axes_take_turns_and_each_waits_for_its_last_move() {
        let (c, mut l) = (cfg(), PadLogic::default());
        l.update(&pad(REST, &[]), &c, true, 0.0);
        // Both left stick directions: two axes. The first takes 5 s a press, the second 2 s.
        let both = [1.0, 1.0, 0.0, 0.0];
        let o = l.update(&pad(both, &[]), &c, false, 0.0);
        let axes: Vec<usize> = (0..6).filter(|a| o.jog[*a] != 0.0).collect();
        assert_eq!(axes.len(), 2);
        let took = |a: usize| if a == axes[0] { 5.0 } else { 2.0 };
        let (mut free, mut last, mut sent) = ([f64::NEG_INFINITY; 6], f64::NEG_INFINITY, vec![]);
        for i in 0..=200 {
            let now = i as f64 * 0.05;
            let o = l.update_timed(&pad(both, &[]), &c, now - last >= 1.1, &free, now);
            if let Some(b) = o.press {
                let a = AXES.iter().position(|x| *x == &b[..b.len() - 1]).unwrap();
                assert!(now >= free[a] && now - last >= 1.1, "{b} at {now}");
                (free[a], last) = (now + took(a), now);
                sent.push((a, now));
            }
        }
        // The slow axis at 0, 5 and 10 s; the quick one in between: 1.1, 3.1, 6.1 (5 s was taken) and about 8.1 s.
        let count = |a| sent.iter().filter(|(x, _)| *x == a).count();
        assert_eq!((count(axes[0]), count(axes[1])), (3, 4), "{sent:?}");
        assert!(sent.windows(2).all(|w| w[1].1 - w[0].1 >= 1.1 - 1e-9), "{sent:?}");
    }

    #[test]
    fn step_waits_for_its_turn_but_not_for_long() {
        let (c, mut l) = (cfg(), PadLogic::default());
        l.update(&pad(REST, &[]), &c, true, 0.0);
        l.update(&pad(UP, &[Input::Up]), &c, false, 0.1);
        assert_eq!(l.update(&pad(UP, &[Input::Up]), &c, true, 0.9).press.as_deref(), Some("Step+"));
        assert_eq!(l.update(&pad(UP, &[Input::Up]), &c, true, 2.0).press.as_deref(), Some("X-"));
        l.update(&pad(REST, &[Input::Down]), &c, false, 3.0);
        assert_eq!(l.update(&pad(REST, &[]), &c, true, 5.0).press, None);
    }

    #[test]
    fn target_mode_never_presses_and_hidden_inputs_do_nothing() {
        let (mut c, mut l) = (cfg(), PadLogic::default());
        c.buttons.insert(Input::Touchpad, Does::Abort);
        l.update(&pad(REST, &[]), &c, true, 0.0);
        assert!(!l.update(&pad(REST, &[Input::Touchpad]), &c, true, 0.1).abort);
        c.mode = PadMode::Target;
        let o = l.update(&pad(UP, &[Input::Up]), &c, true, 0.2);
        assert_eq!((o.press, o.jog[0]), (None, -1.0));
    }

    #[test]
    fn clear_and_go_fire_once_and_go_not_while_jogging() {
        let (mut c, mut l) = (cfg(), PadLogic::default());
        for mode in [PadMode::Target, PadMode::Press] {
            c.mode = mode;
            let mut at = |sticks, down: &[Input]| {
                let o = l.update(&pad(sticks, down), &c, false, 0.0);
                (o.clear, o.go)
            };
            at(REST, &[]);
            assert_eq!(at(REST, &[Input::R3]), (false, true));
            assert_eq!(at(REST, &[Input::R3]), (false, false), "held");
            assert_eq!(at(REST, &[Input::Select]), (true, false));
            at(UP, &[]);
            assert_eq!(at(UP, &[Input::R3]), (false, false), "the stick is pushed");
            assert_eq!(at(REST, &[Input::R3]), (false, false), "it must be pressed again");
            at(REST, &[]);
            assert_eq!(at(REST, &[Input::R3, Input::Select]), (true, false));
            at(REST, &[]);
            assert_eq!(at(REST, &[Input::R3, Input::Start]), (false, false), "abort wins");
        }
    }

    #[test]
    fn default_directions() {
        let (c, mut l) = (cfg(), PadLogic::default());
        let mut jog = |stick: usize, down: &[Input]| {
            let mut sticks = REST;
            if stick < 4 {
                sticks[stick] = 1.0;
            }
            let held: Vec<_> = down.iter().copied().filter(|i| matches!(i, Input::L1 | Input::R1)).collect();
            l.update(&pad(REST, &held), &c, true, 0.0);
            l.update(&pad(sticks, down), &c, true, 0.0).press.unwrap_or_default()
        };
        assert_eq!([0, 1, 2, 3].map(|s| jog(s, &[])), ["Y+", "X-", "Za-", "Z+"]);
        assert_eq!([0, 1, 2, 3].map(|s| jog(s, &[Input::R1])), ["Xa-", "Ya-", "", "Za+"]);
        let shapes = [Input::West, Input::East, Input::South, Input::North];
        assert_eq!(shapes.map(|b| jog(9, &[b])), ["Xa+", "Xa-", "Ya+", "Ya-"]);
        assert_eq!([Input::Left, Input::Right].map(|b| jog(9, &[b])), ["Za+", "Za-"]);
    }

    #[test]
    fn old_default_bindings_are_replaced_but_not_changed_ones() {
        let old = r#"{"buttons": {"L1": "HoldView", "R1": "HoldAngle", "L2Pull": "ZoomOut", "R2Pull": "ZoomIn",
            "Start": "Abort", "Up": "StepUp", "Down": "StepDown"}, "repeat": 2.0, "sticks": [
            [{"to": {"Axis": 1}, "invert": false}, {"to": {"Axis": 0}, "invert": false},
             {"to": "Nothing", "invert": false}, {"to": {"Axis": 2}, "invert": false}],
            [{"to": {"Axis": 3}, "invert": false}, {"to": {"Axis": 4}, "invert": false},
             {"to": "Nothing", "invert": false}, {"to": {"Axis": 5}, "invert": false}],
            [{"to": "OrbitX", "invert": false}, {"to": "OrbitY", "invert": false},
             {"to": "PanX", "invert": false}, {"to": "PanY", "invert": false}]]}"#;
        let mut c: PadConfig = serde_json::from_str(old).unwrap();
        let mut mine = c.clone();
        c.upgrade();
        assert_eq!(c, PadConfig { repeat: 2.0, ..Default::default() });
        // The second set.
        [Input::Left, Input::Right, Input::Select, Input::R3].iter().for_each(|i| _ = c.buttons.remove(i));
        (c.sticks[0][0].invert, c.sticks[0][1].invert, c.sticks[2][1].invert) = (true, false, true);
        c.upgrade();
        assert_eq!(c, PadConfig { repeat: 2.0, ..Default::default() });
        mine.buttons.insert(Input::South, Does::ZoomIn);
        mine.buttons.insert(Input::R3, Does::Nothing);
        let mut expected = mine.clone();
        expected.buttons.insert(Input::Select, Does::Clear);
        mine.upgrade();
        assert_eq!(mine, expected, "only a button that was never set gets the new function");
        mine.buttons.insert(Input::Select, Does::Nothing);
        mine.buttons.insert(Input::Misc, Does::Clear);
        let before = mine.clone();
        mine.upgrade();
        assert_eq!(mine, before);
    }

    #[test]
    fn config_survives_json() {
        let c = cfg();
        assert_eq!(serde_json::from_str::<PadConfig>(&serde_json::to_string(&c).unwrap()).unwrap(), c);
    }
}
