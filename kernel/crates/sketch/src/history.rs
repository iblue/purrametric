//! Undo and redo while a sketch is edited. The history lies in the sketch module so that it runs in the front end
//! too. It stores snapshots, every state as a whole sketch: sketches share their unchanged parts, so a snapshot costs
//! little more than what changed.
//!
//! Dragging enters nothing: the results of `drag` are for display only, and at the end of a drag the last sketch is
//! entered with [`SketchHistory::push`] as one step.

use crate::sketch::Sketch;

/// The states of a sketch being edited and which one is current.
///
/// Invariant: `states` is not empty and `current` < `states.len()`. Established by [`SketchHistory::new`] and kept
/// by every method.
///
/// # Cost
/// 32 bytes inline, one sketch per state (shared parts counted once).
#[derive(Clone, Debug)]
pub struct SketchHistory {
    states: Vec<Sketch>,
    current: usize,
}

impl SketchHistory {
    /// A history with `sketch` as its only state. Fills a gap: the history starts with the sketch that is opened.
    pub fn new(sketch: Sketch) -> SketchHistory {
        SketchHistory {
            states: vec![sketch],
            current: 0,
        }
    }

    /// The current sketch.
    pub fn current(&self) -> &Sketch {
        &self.states[self.current]
    }

    /// Discards every state after the current one, appends `sketch` and makes it current.
    pub fn push(&mut self, sketch: Sketch) {
        self.states.truncate(self.current + 1);
        self.states.push(sketch);
        self.current += 1;
    }

    /// Goes back one step and returns the sketch then current; empty if there is no previous state.
    pub fn undo(&mut self) -> Option<&Sketch> {
        if !self.has_previous() {
            return None;
        }
        self.current -= 1;
        Some(self.current())
    }

    /// Goes forward one step and returns the sketch then current; empty if there is no next state.
    pub fn redo(&mut self) -> Option<&Sketch> {
        if !self.has_next() {
            return None;
        }
        self.current += 1;
        Some(self.current())
    }

    /// True if there is a state to go back to. Fills a gap: the application enables its undo command by it.
    pub fn has_previous(&self) -> bool {
        self.current > 0
    }

    /// True if there is a state to go forward to.
    pub fn has_next(&self) -> bool {
        self.current + 1 < self.states.len()
    }

    /// Keeps only the current sketch, e.g. when the sketch is closed.
    pub fn compact(&mut self) {
        let current = self.states.swap_remove(self.current);
        self.states = vec![current];
        self.current = 0;
    }
}

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::*;
    use crate::test_support::empty;

    #[test]
    fn undo_and_redo_walk_the_states() {
        let start = empty();
        let (one, _) = start.add_point(Vec3::new(1.0, 0.0, 0.0)).expect("solves");
        let (two, _) = one.add_point(Vec3::new(2.0, 0.0, 0.0)).expect("solves");
        let mut h = SketchHistory::new(start);
        assert!(!h.has_previous() && !h.has_next());
        assert!(h.undo().is_none());
        h.push(one);
        h.push(two);
        // The origin and the points added.
        assert_eq!(h.current().points().count(), 3);
        assert_eq!(h.undo().map(|s| s.points().count()), Some(2));
        assert_eq!(h.undo().map(|s| s.points().count()), Some(1));
        assert!(h.undo().is_none());
        assert_eq!(h.redo().map(|s| s.points().count()), Some(2));
        assert!(h.has_next());
        let (other, _) = h.current().add_point(Vec3::new(5.0, 0.0, 0.0)).expect("solves");
        h.push(other);
        assert!(!h.has_next());
        assert!(h.redo().is_none());
        h.compact();
        assert!(!h.has_previous() && !h.has_next());
        assert_eq!(h.current().points().count(), 3);
    }
}
