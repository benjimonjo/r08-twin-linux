//! Measures how long the stream takes to show what a press did, and from that how long to wait for it.
//!
//! The delay runs from the press to the first sign of the robot moving (banner or numbers), so it covers the bot, the
//! stream and reading the picture. Only a press on a robot at rest, with no other press in between, gives a sample.
use crate::panel::moves_robot;
use crate::planner::{read_res, step_value};
use crate::reader::Observation;
use std::collections::VecDeque;

/// How long to wait while nothing has been measured (s).
pub const UNMEASURED: f64 = 10.0;
const SAMPLES: usize = 6;
/// With fewer samples than this, one lucky reading could be behind a short wait.
const ENOUGH: usize = 3;
const MIN_WAIT: f64 = 2.0;
const MIN_WAIT_EARLY: f64 = 5.0;
const MAX_WAIT: f64 = 20.0;
/// The robot is at rest when the numbers stood still this long.
const REST: f64 = 0.5;

struct Pending {
    t: f64,
    seq: u64,
    /// How long to wait for this press.
    wait: f64,
    /// Can the reaction only come from this press?
    clean: bool,
    missed: bool,
}

#[derive(Default)]
pub struct Latency {
    samples: VecDeque<f64>,
    pending: Option<Pending>,
    /// Until then a change can come from a step that was too small to expect one.
    unclear_until: f64,
    /// The wait was too short for the last presses, or they had no effect: wait this long at least.
    stretched: f64,
}

/// Would the stream show that this press worked? Very small steps do not change the numbers.
pub fn visible(button: &str, level: usize, has_banner: bool) -> bool {
    let axis =
        button.get(..button.len().saturating_sub(1)).and_then(|n| crate::common::AXES.iter().position(|a| *a == n));
    moves_robot(button) && (has_banner || axis.is_some_and(|a| step_value(level, a) >= 2.5 * read_res(a)))
}

impl Latency {
    /// Usual delay in seconds, and the number of measurements behind it.
    pub fn measured(&self) -> Option<(f64, usize)> {
        let mut s: Vec<f64> = self.samples.iter().copied().collect();
        s.sort_by(f64::total_cmp);
        Some((*s.get(s.len() / 2)?, s.len()))
    }

    /// How long to wait for a sign of movement before deciding that a press did nothing.
    pub fn wait(&self) -> f64 {
        // From the slowest recent one: giving up too early can lead to a second press on top of a late first one.
        let Some(slowest) = self.samples.iter().copied().reduce(f64::max) else { return UNMEASURED };
        let least = if self.samples.len() < ENOUGH { MIN_WAIT_EARLY } else { MIN_WAIT };
        (slowest * 1.5 + 1.0).max(least).max(self.stretched).min(MAX_WAIT)
    }

    /// A button was pressed that moves the robot, but `visible` says that the stream may not show it.
    pub fn pressed_unseen(&mut self, now: f64, wait: f64) {
        self.unclear_until = now + wait;
    }

    /// A button was pressed that should visibly move the robot. `wait` is how long the app waits for that.
    pub fn pressed(&mut self, now: f64, obs: &Observation, wait: f64) {
        let rest = obs.fresh(now) && obs.busy != Some(true) && now - obs.t_change.max(obs.last_moving) >= REST;
        let clean = rest && self.pending.is_none() && now >= self.unclear_until;
        self.pending = Some(Pending { t: now, seq: obs.seq, wait, clean, missed: false });
    }

    /// Forget the open press, for example because of an Abort.
    pub fn cancel(&mut self) {
        self.pending = None;
    }

    /// Is a press still on its way through the stream?
    pub fn waiting(&self, now: f64) -> bool {
        self.pending.as_ref().is_some_and(|p| now - p.t < p.wait)
    }

    /// Call often. Returns the delay when there is a new measurement.
    pub fn tick(&mut self, now: f64, obs: &Observation) -> Option<f64> {
        let p = self.pending.as_mut()?;
        let seen = if obs.last_moving > p.t {
            // The banner usually turns first, but one of the two may have been missed.
            Some(if obs.seq != p.seq && obs.t_change > p.t {
                obs.t_change.min(obs.last_moving)
            } else {
                obs.last_moving
            })
        } else {
            (obs.seq != p.seq).then_some(obs.t_change)
        };
        if let Some(t) = seen {
            let (delay, clean) = (t - p.t, p.clean);
            self.pending = None;
            if !clean || delay <= 0.0 {
                return None;
            }
            self.samples.push_back(delay);
            if self.samples.len() > SAMPLES {
                self.samples.pop_front();
            }
            self.stretched = 0.0;
            return Some(delay);
        }
        if now - p.t > p.wait && !p.missed {
            p.missed = true;
            self.stretched = p.wait * 1.5;
        }
        if now - p.t > p.wait.max(MAX_WAIT * 1.5) || !obs.fresh(now) {
            self.pending = None;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Press at `t`; the numbers change `delay` later.
    fn press(l: &mut Latency, obs: &mut Observation, t: f64, delay: f64) -> Option<f64> {
        let mut pose = obs.pose.unwrap_or_default();
        obs.set_pose(pose, t);
        l.pressed(t, obs, l.wait());
        let mut now = t;
        loop {
            now += 0.05;
            if now - t >= delay {
                pose[0] += 1.0;
            }
            obs.set_pose(pose, now);
            let found = l.tick(now, obs);
            if found.is_some() || l.pending.is_none() {
                return found;
            }
        }
    }

    #[test]
    fn the_wait_follows_the_measured_delay() {
        let (mut l, mut obs) = (Latency::default(), Observation::default());
        assert_eq!((l.measured(), l.wait()), (None, UNMEASURED));
        obs.set_pose([0.0; 6], 0.0);
        for (i, delay) in [2.0, 3.0, 2.2].into_iter().enumerate() {
            let found = press(&mut l, &mut obs, 10.0 + 20.0 * i as f64, delay).unwrap();
            assert!((found - delay).abs() < 0.06);
            assert!(l.wait() >= MIN_WAIT_EARLY);
        }
        let (usual, n) = l.measured().unwrap();
        assert!((usual - 2.2).abs() < 0.06 && n == 3);
        assert!((l.wait() - 5.5).abs() < 0.1, "from the slowest one");
        for i in 0..SAMPLES {
            press(&mut l, &mut obs, 100.0 + 20.0 * i as f64, 0.3);
        }
        assert_eq!(l.wait(), MIN_WAIT);
        // The stream suddenly lags far more: the wait grows, and the late reaction still counts.
        let found = press(&mut l, &mut obs, 300.0, 6.0).unwrap();
        assert!((found - 6.0).abs() < 0.06 && l.wait() > 6.0);
    }

    #[test]
    fn unclear_presses_are_not_measured() {
        let (mut l, mut obs) = (Latency::default(), Observation::default());
        obs.set_pose([0.0; 6], 0.0);
        // A second press while the first is still on its way.
        obs.set_pose([0.0; 6], 10.0);
        l.pressed(10.0, &obs, 5.0);
        l.pressed(11.2, &obs, 5.0);
        assert!(l.waiting(12.0));
        obs.set_pose([1.0; 6], 12.5);
        assert_eq!(l.tick(12.5, &obs), None);
        assert!(!l.waiting(12.5));
        // A press while the robot still moves.
        l.pressed(12.6, &obs, 5.0);
        obs.set_pose([2.0; 6], 12.8);
        assert_eq!(l.tick(12.8, &obs), None);
        assert_eq!(l.measured(), None);
    }

    #[test]
    fn a_press_without_effect_makes_the_next_wait_longer() {
        let (mut l, mut obs) = (Latency::default(), Observation::default());
        obs.set_pose([0.0; 6], 10.0);
        (0..4).for_each(|i| assert!(press(&mut l, &mut obs, 20.0 + 10.0 * i as f64, 1.0).is_some()));
        let wait = l.wait();
        obs.set_pose(obs.pose.unwrap(), 100.0);
        l.pressed(100.0, &obs, wait);
        obs.set_pose(obs.pose.unwrap(), 104.0);
        l.tick(104.0, &obs);
        assert!((l.wait() - wait * 1.5).abs() < 1e-9 && !l.waiting(104.0));
    }

    #[test]
    fn only_visible_moves_are_expected_to_show() {
        assert!(visible("X+", 0, false) && visible("Safe J23", 0, true));
        assert!(!visible("X+", 5, false) && visible("X+", 5, true), "a small step shows only in the banner");
        assert!(!visible("Step+", 0, true) && !visible("Cam Up", 0, true) && !visible("Abort", 0, true));
    }
}
