//! Undo and redo while a value is edited: the history of an open sketch or of an open cage. It stores snapshots,
//! every state as a whole value; values built on the persistent containers of this crate share their unchanged parts,
//! so a snapshot costs little more than what changed.
//!
//! Dragging enters nothing: the results of a drag are for display only, and at the end of a drag the last value is
//! entered with [`History::push`] as one step.

/// How many states a history keeps before its current one by default, see [`History::new`]. A state shares everything
/// unchanged with its neighbours, so it costs what the edit changed; a hundred steps reach back further than a user
/// undoes in practice, as in common CAD systems, while a long session does not accumulate every state.
pub const HISTORY_DEPTH: usize = 100;

/// The states of a value being edited and which one is current.
///
/// Invariant: `states` is not empty and `current` < `states.len()` ≤ `depth` + 1 states; `revision` grows with every
/// change of the current state; `opened` tells whether `states` still begins with the state that was opened.
/// Established by [`History::new`] and [`History::with_depth`] and kept by every method.
///
/// # Cost
/// 40 bytes inline, one `T` per state (shared parts counted once).
#[derive(Clone, Debug)]
pub struct History<T> {
    states: Vec<T>,
    current: usize,
    revision: u32,
    depth: usize,
    opened: bool,
}

impl<T> History<T> {
    /// A history with `state` as its only state, keeping up to [`HISTORY_DEPTH`] states before the current one.
    ///
    /// # Parameters
    /// - `state`: the state that is opened.
    ///
    /// # Examples
    /// ```
    /// use pm_arena::History;
    ///
    /// let history = History::new("sketch");
    /// assert_eq!(*history.current(), "sketch");
    /// assert!(!history.has_previous() && !history.has_next());
    /// ```
    pub fn new(state: T) -> History<T> {
        History::with_depth(state, HISTORY_DEPTH)
    }

    /// A history with `state` as its only state, keeping up to `depth` states before the current one.
    ///
    /// # Parameters
    /// - `state`: the state that is opened.
    /// - `depth`: how many steps back [`History::undo`] can go at the most; the oldest state is dropped by a
    ///   [`History::push`] that would exceed it.
    pub fn with_depth(state: T, depth: usize) -> History<T> {
        History {
            states: vec![state],
            current: 0,
            revision: 0,
            depth,
            opened: true,
        }
    }

    /// The current state.
    pub fn current(&self) -> &T {
        &self.states[self.current]
    }

    /// Discards every state after the current one, appends `state` and makes it current; the oldest state goes if
    /// the history then has more than its depth of states before the current one.
    ///
    /// # Parameters
    /// - `state`: the state the edit produced.
    ///
    /// # Cost
    /// O(1), O(depth) where the oldest state is dropped.
    ///
    /// # Examples
    /// ```
    /// use pm_arena::History;
    ///
    /// let mut history = History::with_depth("opened", 2);
    /// history.push("moved");
    /// history.push("creased");
    /// history.push("extruded");
    /// // Only two steps back are kept: "opened" is gone.
    /// assert_eq!(history.undo(), Some(&"creased"));
    /// assert_eq!(history.undo(), Some(&"moved"));
    /// assert_eq!(history.undo(), None);
    /// ```
    pub fn push(&mut self, state: T) {
        self.states.truncate(self.current + 1);
        self.states.push(state);
        self.current += 1;
        if self.current > self.depth {
            self.states.remove(0);
            self.current -= 1;
            self.opened = false;
        }
        self.revision += 1;
    }

    /// Goes back one step and returns the state then current; empty if there is no previous state.
    ///
    /// # Examples
    /// ```
    /// use pm_arena::History;
    ///
    /// let mut history = History::new(1);
    /// history.push(2);
    /// assert_eq!(history.undo(), Some(&1));
    /// assert_eq!(history.redo(), Some(&2));
    /// assert_eq!(history.redo(), None);
    /// ```
    pub fn undo(&mut self) -> Option<&T> {
        if !self.has_previous() {
            return None;
        }
        self.current -= 1;
        self.revision += 1;
        Some(self.current())
    }

    /// Goes forward one step and returns the state then current; empty if there is no next state.
    pub fn redo(&mut self) -> Option<&T> {
        if !self.has_next() {
            return None;
        }
        self.current += 1;
        self.revision += 1;
        Some(self.current())
    }

    /// How often the current state changed: a number that differs for every state the history has made current, so
    /// that the application can tell whether what it asked about the current state is still valid.
    ///
    /// # Cost
    /// O(1).
    pub fn revision(&self) -> u32 {
        self.revision
    }

    /// True if the current state is the one that was opened: nothing was entered, or all of it was undone. Closing what
    /// is edited then changes nothing.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_arena::History;
    ///
    /// let mut history = History::new("opened");
    /// assert!(history.is_as_opened());
    /// history.push("moved");
    /// assert!(!history.is_as_opened());
    /// history.undo();
    /// assert!(history.is_as_opened());
    /// ```
    pub fn is_as_opened(&self) -> bool {
        self.opened && self.current == 0
    }

    /// True if there is a state to go back to; the application enables its undo command by it.
    pub fn has_previous(&self) -> bool {
        self.current > 0
    }

    /// True if there is a state to go forward to.
    pub fn has_next(&self) -> bool {
        self.current + 1 < self.states.len()
    }

    /// Keeps only the current state, e.g. when the edit is closed.
    pub fn compact(&mut self) {
        self.opened = self.is_as_opened();
        let current = self.states.swap_remove(self.current);
        self.states = vec![current];
        self.current = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_revision_differs_for_every_state_made_current() {
        let mut h = History::new(0);
        let opened = h.revision();
        h.push(1);
        let first = h.revision();
        assert_ne!(first, opened);
        assert!(h.undo().is_some());
        // Back at the first state, and then a different state at the same place in the history.
        assert_ne!(h.revision(), first);
        h.push(2);
        assert_ne!(h.revision(), first);
        // Nothing to go to changes nothing.
        let last = h.revision();
        assert!(h.redo().is_none());
        assert_eq!(h.revision(), last);
        assert!(h.undo().is_some());
        let at_start = h.revision();
        assert!(h.undo().is_none());
        assert_eq!(h.revision(), at_start);
    }

    #[test]
    fn only_the_opened_state_is_as_opened() {
        let mut h = History::with_depth(0, 2);
        assert!(h.is_as_opened());
        h.push(1);
        h.push(2);
        assert!(!h.is_as_opened());
        h.undo();
        h.undo();
        assert!(h.is_as_opened());
        // What was opened stays so when only it is kept, and another state does not become it.
        let mut opened = h.clone();
        opened.compact();
        assert!(opened.is_as_opened());
        h.redo();
        h.compact();
        assert!(!h.is_as_opened() && !h.has_previous());
        // The oldest state that is kept is not the opened one once that is gone.
        let mut h = History::with_depth(0, 2);
        for i in 1..=3 {
            h.push(i);
        }
        while h.undo().is_some() {}
        assert!(!h.is_as_opened());
    }

    #[test]
    fn undo_and_redo_walk_the_states() {
        let mut h = History::new(10);
        assert!(!h.has_previous() && !h.has_next());
        assert!(h.undo().is_none());
        h.push(11);
        h.push(12);
        assert_eq!(*h.current(), 12);
        assert_eq!(h.undo(), Some(&11));
        assert_eq!(h.undo(), Some(&10));
        assert!(h.undo().is_none());
        assert_eq!(h.redo(), Some(&11));
        assert!(h.has_next());
        // A push after an undo discards what could have been redone.
        h.push(21);
        assert!(!h.has_next());
        assert!(h.redo().is_none());
        assert_eq!(h.undo(), Some(&11));
        h.compact();
        assert!(!h.has_previous() && !h.has_next());
        assert_eq!(*h.current(), 11);
    }

    #[test]
    fn compact_keeps_the_current_state_in_the_middle() {
        let mut h = History::new(0);
        h.push(1);
        h.push(2);
        h.undo();
        h.compact();
        assert_eq!(*h.current(), 1);
        assert!(!h.has_previous() && !h.has_next());
    }

    #[test]
    fn the_oldest_state_goes_beyond_the_depth() {
        let depth = 3;
        let mut h = History::with_depth(0, depth);
        let pushed = depth + 2;
        for i in 1..=pushed {
            h.push(i);
        }
        assert_eq!(*h.current(), pushed);
        let mut undone = 0;
        while h.undo().is_some() {
            undone += 1;
        }
        assert_eq!(undone, depth);
        assert_eq!(*h.current(), pushed - depth, "the oldest state kept");
    }

    #[test]
    fn a_push_after_undoing_at_the_depth_keeps_the_depth() {
        let mut h = History::with_depth(0, 2);
        h.push(1);
        h.push(2);
        h.undo();
        h.push(3);
        assert_eq!(*h.current(), 3);
        assert_eq!(h.undo(), Some(&1));
        assert_eq!(h.undo(), Some(&0));
        assert!(h.undo().is_none());
    }

    #[test]
    fn the_default_depth_is_the_history_depth() {
        let mut h = History::new(0);
        for i in 1..=HISTORY_DEPTH + 5 {
            h.push(i);
        }
        let mut undone = 0;
        while h.undo().is_some() {
            undone += 1;
        }
        assert_eq!(undone, HISTORY_DEPTH);
    }

    #[test]
    fn a_depth_of_zero_keeps_no_previous_state() {
        let mut h = History::with_depth(0, 0);
        h.push(1);
        assert_eq!(*h.current(), 1);
        assert!(!h.has_previous());
    }
}
