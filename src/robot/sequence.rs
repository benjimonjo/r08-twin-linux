//! A route or a pick-up carried out one move at a time. No I/O: the window feeds it what the guide is doing and does
//! what it answers.
//!
//! Each step becomes the target in turn. The user starts its move; when the move reaches its target, the next step
//! becomes the target. A step marked [`Step::follows`] is started at once instead, the way the move before was carried
//! out. A move that ends any other way leaves the step as it is, to be tried again or skipped.
use crate::common::Pose;
use crate::guide::Mode;

/// One move of a route or a pick-up.
#[derive(Clone, Debug, PartialEq)]
pub struct Step {
    pub label: String,
    pub pose: Pose,
    /// Starts by itself when the one before has reached its target.
    pub follows: bool,
}

pub struct Run {
    /// The route's or the item's name.
    pub name: String,
    pub pick: bool,
    pub steps: Vec<Step>,
    /// The step that is the target now.
    pub at: usize,
    /// A move has started since this step became the target.
    job_seen: bool,
    /// How the last move was carried out.
    mode: Option<Mode>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Next {
    /// Fill this in as the target, and wait for the user to start it.
    Target(Pose, String),
    /// Fill this in and start its move this way.
    Start(Pose, Mode),
    /// All steps are done.
    Done(String),
}

impl Run {
    /// A run waiting for its first step; its [`Next`] comes from [`Run::step`] with 0.
    pub fn new(name: String, pick: bool, steps: Vec<Step>) -> Self {
        Self { name, pick, steps, at: 0, job_seen: false, mode: None }
    }

    pub fn what(&self) -> String {
        if self.pick { format!("Picking up “{}”", self.name) } else { format!("Route “{}”", self.name) }
    }

    /// Go `by` steps further. `reached` says that the move before reached its target.
    pub fn step(&mut self, by: usize, reached: bool) -> Next {
        self.at += by;
        self.job_seen = false;
        let Some(step) = self.steps.get(self.at) else {
            return Next::Done(if self.pick {
                format!("Picked up “{}”: it should be on the spike now.", self.name)
            } else {
                format!("Route “{}” finished.", self.name)
            });
        };
        match self.mode.filter(|_| reached && step.follows) {
            Some(mode) => Next::Start(step.pose, mode),
            None => Next::Target(
                step.pose,
                format!(
                    "{}: step {} of {}, {}, is the target.",
                    self.what(),
                    self.at + 1,
                    self.steps.len(),
                    step.label
                ),
            ),
        }
    }

    /// Whether a move of this run has just ended without reaching its target: stopped, refused, or gone wrong. Asked
    /// before [`Run::tick`], with the same.
    pub fn stopped_short(&self, active: Option<Mode>, banner: &str) -> bool {
        self.job_seen && active.is_none() && banner != "Target reached"
    }

    /// Once per frame: whether a move is going on, how, and the guide's banner title. Something to do comes back when
    /// a move of this run has just reached its target.
    pub fn tick(&mut self, active: Option<Mode>, banner: &str) -> Option<Next> {
        if let Some(mode) = active {
            self.job_seen = true;
            self.mode = Some(mode);
            None
        } else if std::mem::take(&mut self.job_seen) && banner == "Target reached" {
            Some(self.step(1, true))
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn steps(follows: &[bool]) -> Vec<Step> {
        let pose = |i: usize| [60.0 + i as f64, 0.0, -18.0, 180.0, -3.0, 0.0];
        follows.iter().enumerate().map(|(i, &f)| Step { label: format!("s{i}"), pose: pose(i), follows: f }).collect()
    }

    #[test]
    fn each_step_waits_for_the_user_unless_it_follows() {
        let mut r = Run::new("log".into(), true, steps(&[false, false, true, true, false]));
        assert!(matches!(r.step(0, false), Next::Target(p, _) if p[0] == 60.0));
        assert_eq!(r.tick(None, "Not started"), None, "nothing before a move started");
        assert_eq!(r.tick(Some(Mode::Assist), "Moving"), None);
        assert!(matches!(r.tick(None, "Target reached"), Some(Next::Target(p, _)) if p[0] == 61.0));
        // The user starts step 2 with Press for me; steps 3 and 4 follow by themselves the same way.
        r.tick(Some(Mode::Auto), "Moving");
        assert_eq!(r.tick(None, "Target reached"), Some(Next::Start(steps(&[false; 3])[2].pose, Mode::Auto)));
        r.tick(Some(Mode::Auto), "Moving");
        assert!(matches!(r.tick(None, "Target reached"), Some(Next::Start(p, Mode::Auto)) if p[0] == 63.0));
        r.tick(Some(Mode::Auto), "Moving");
        assert!(matches!(r.tick(None, "Target reached"), Some(Next::Target(p, _)) if p[0] == 64.0), "the lift waits");
        r.tick(Some(Mode::Auto), "Moving");
        assert!(matches!(r.tick(None, "Target reached"), Some(Next::Done(t)) if t.contains("on the spike")));
    }

    #[test]
    fn a_move_that_did_not_get_there_stays_at_its_step() {
        let mut r = Run::new("tour".into(), false, steps(&[false, false, true]));
        r.step(0, false);
        r.tick(Some(Mode::Auto), "Moving");
        assert!(matches!(r.tick(None, "Target reached"), Some(Next::Target(..))));
        r.tick(Some(Mode::Auto), "Moving");
        assert!(r.stopped_short(None, "Stopped") && !r.stopped_short(Some(Mode::Auto), "Moving"));
        assert_eq!(r.tick(None, "Stopped"), None, "a cancelled move does not go on");
        assert!(!r.stopped_short(None, "Stopped"), "told once");
        assert_eq!(r.at, 1);
        assert_eq!(r.tick(None, "Target reached"), None, "and the banner left over from before does not count");
        // Started again, it goes on, and the next step follows.
        r.tick(Some(Mode::Assist), "Moving");
        assert!(matches!(r.tick(None, "Target reached"), Some(Next::Start(_, Mode::Assist))));
        // Skipping never starts a move.
        assert!(matches!(r.step(1, false), Next::Done(t) if t.contains("finished")));
    }
}
