//! Undo and redo for something edited in many places, by looking at it: each frame it is compared with how it was, and
//! a change becomes one step once it has been left alone for [`QUIET`]. Typing a name is then one step, not one for
//! each letter, and so is dragging something about.

/// Seconds without a change before the changes so far are one step.
pub const QUIET: f64 = 0.8;
/// Steps kept to go back.
const KEEP: usize = 60;

pub struct History<T> {
    undo: Vec<T>,
    redo: Vec<T>,
    /// How it was at the last look.
    now: T,
    /// How it was before the changes not yet made a step, and when the last of them was.
    since: Option<(T, f64)>,
}

impl<T: Clone + PartialEq> History<T> {
    pub fn new(now: T) -> Self {
        Self { undo: Vec::new(), redo: Vec::new(), now, since: None }
    }

    /// Look at it as it is at time `t`.
    pub fn look(&mut self, it: &T, t: f64) {
        if *it != self.now {
            let before = std::mem::replace(&mut self.now, it.clone());
            match &mut self.since {
                Some((_, at)) => *at = t,
                None => self.since = Some((before, t)),
            }
        }
        if self.since.as_ref().is_some_and(|(_, at)| t - at >= QUIET) {
            self.settle();
        }
    }

    /// The changes so far become a step, at once.
    fn settle(&mut self) {
        if let Some((before, _)) = self.since.take()
            && before != self.now
        {
            self.undo.push(before);
            let extra = self.undo.len().saturating_sub(KEEP);
            self.undo.drain(..extra);
            self.redo.clear();
        }
    }

    /// How it was at the last look: to tell cheaply whether it needs looking at again.
    pub fn current(&self) -> &T {
        &self.now
    }

    /// Changes are waiting to become a step.
    pub fn pending(&self) -> bool {
        self.since.is_some()
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty() || self.since.as_ref().is_some_and(|(b, _)| *b != self.now)
    }

    pub fn can_redo(&self) -> bool {
        self.since.is_none() && !self.redo.is_empty()
    }

    /// How it was before the last step, to put in place; that step can then be redone.
    pub fn undo(&mut self) -> Option<T> {
        self.settle();
        let back = self.undo.pop()?;
        self.redo.push(std::mem::replace(&mut self.now, back.clone()));
        Some(back)
    }

    /// The step undone last, to put in place again.
    pub fn redo(&mut self) -> Option<T> {
        self.settle();
        let again = self.redo.pop()?;
        self.undo.push(std::mem::replace(&mut self.now, again.clone()));
        Some(again)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn typing_is_one_step_and_it_goes_back_and_forth() {
        let mut h = History::new(String::new());
        let mut t = 0.0;
        for word in ["c", "ca", "cat"] {
            t += 0.1;
            h.look(&word.to_owned(), t);
        }
        h.look(&"cat".to_owned(), t + QUIET);
        h.look(&"cats".to_owned(), t + 5.0);
        // Undone before it settled, the last change is a step of its own.
        assert_eq!(h.undo().as_deref(), Some("cat"));
        assert_eq!(h.undo().as_deref(), Some(""));
        assert_eq!(h.undo(), None);
        assert_eq!(h.redo().as_deref(), Some("cat"));
        h.look(&"cat".to_owned(), t + 6.0);
        assert!(h.can_redo());
        assert_eq!(h.redo().as_deref(), Some("cats"));
        assert!(!h.can_redo());
    }

    #[test]
    fn a_new_change_after_undoing_forgets_the_redo() {
        let mut h = History::new(1);
        h.look(&2, 0.0);
        h.look(&2, 1.0);
        assert_eq!(h.undo(), Some(1));
        h.look(&1, 2.0);
        h.look(&5, 3.0);
        h.look(&5, 4.0);
        assert!(!h.can_redo());
        assert_eq!(h.undo(), Some(1));
    }

    #[test]
    fn a_change_and_its_reverse_before_settling_is_no_step() {
        let mut h = History::new(1);
        h.look(&2, 0.0);
        h.look(&1, 0.2);
        h.look(&1, 2.0);
        assert!(!h.can_undo());
    }
}
