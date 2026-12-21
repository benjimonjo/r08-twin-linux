//! A pretend robot and panel, for trying the app without the stream (`--sim`) and for testing the guide.
use crate::common::{AXES, Pose, STEP_LEVELS, axis_delta, jogged, wrap180};
use crate::planner::step_value;
use crate::reader::Observation;

pub struct Sim {
    pose: Pose,
    goal: Pose,
    pub level: usize,
    t: f64,
    /// Show the step size, as the Discord panel does.
    pub shows_step: bool,
    /// Ignore this many presses (test hook for a panel that does not respond).
    pub ignore: u32,
    /// Report readings at all (test hook for a lost read-out).
    pub visible: bool,
    /// Shows MOVING until then without moving, as the real robot does for a move it refuses.
    flicker_until: f64,
    /// The bot leaves out presses that come sooner than this after the last one it took (s). Not Abort.
    pub cooldown: f64,
    taken: f64,
}

impl Sim {
    pub fn new(pose: Pose, level: usize) -> Self {
        Self {
            pose,
            goal: pose,
            level,
            t: 0.0,
            shows_step: true,
            ignore: 0,
            visible: true,
            flicker_until: 0.0,
            cooldown: 0.0,
            taken: f64::NEG_INFINITY,
        }
    }

    pub fn press(&mut self, button: &str) {
        if self.ignore > 0 {
            self.ignore -= 1;
            return;
        }
        if !button.ends_with("Abort") {
            if self.t - self.taken < self.cooldown {
                return;
            }
            self.taken = self.t;
        }
        match button {
            "Abort" | "Safe Abort" => self.goal = self.pose,
            "Step+" => self.level = self.level.saturating_sub(1),
            "Step-" => self.level = (self.level + 1).min(STEP_LEVELS.len() - 1),
            _ => {
                let (name, sign) = button.split_at(button.len() - 1);
                if let Some(axis) = AXES.iter().position(|a| *a == name) {
                    let by = step_value(self.level, axis) * if sign == "+" { 1.0 } else { -1.0 };
                    // About the WORLD's axes, as the robot turns; the angles are then written nearest to the pose's.
                    self.goal = crate::common::near_orientation(&self.pose, jogged(&self.goal, axis, by));
                }
            }
        }
    }

    /// Refuse a move, as the robot does: MOVING for about a second, then IDLE, and nothing moved.
    pub fn refuse(&mut self) {
        self.flicker_until = self.t + 1.0;
    }

    pub fn tick(&mut self, now: f64, obs: &mut Observation) {
        let dt = (now - self.t).clamp(0.0, 0.2);
        self.t = now;
        let mut moving = false;
        for i in 0..6 {
            let speed = if i < 3 { 8.0 } else { 30.0 };
            let left = self.goal[i] - self.pose[i];
            moving |= left.abs() > 1e-9;
            self.pose[i] += left.clamp(-speed * dt, speed * dt);
        }
        moving |= now < self.flicker_until;
        obs.has_banner = true;
        obs.busy = Some(moving);
        if moving {
            obs.last_moving = now;
        }
        obs.step = self.shows_step.then_some((self.level, now));
        if self.visible {
            // Same resolution as the real read-out.
            let read = std::array::from_fn(|i| {
                if i < 3 { (self.pose[i] * 10.0).round() / 10.0 } else { wrap180(self.pose[i]).round() }
            });
            obs.set_pose(read, now);
            obs.raw = "simulated robot".into();
        }
    }

    pub fn error_to(&self, target: &Pose) -> f64 {
        (0..6).map(|i| axis_delta(i, self.pose[i], target[i]).abs()).fold(0.0, f64::max)
    }
}
