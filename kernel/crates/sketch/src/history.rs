//! Undo and redo while a sketch is edited. The history lies in the sketch module so that it runs in the front end
//! too; it is the generic [`History`] of `pm-arena`, which the open cage uses as well.

use pm_arena::History;

use crate::sketch::Sketch;

/// The states of a sketch being edited and which one is current: every state is a whole sketch, and sketches share
/// their unchanged parts, so a snapshot costs little more than what changed. Dragging enters nothing: the results of
/// `drag` are for display only, and at the end of a drag the last sketch is entered with [`History::push`] as one
/// step.
pub type SketchHistory = History<Sketch>;

#[cfg(test)]
mod tests {
    use pm_numerics::Vec3;

    use super::*;
    use crate::test_support::empty;

    #[test]
    fn the_revision_differs_for_every_state_made_current() {
        let start = empty();
        let (one, _) = start.add_point(Vec3::new(1.0, 0.0, 0.0)).expect("solves");
        let (two, _) = start.add_point(Vec3::new(2.0, 0.0, 0.0)).expect("solves");
        let mut h = SketchHistory::new(start);
        let opened = h.revision();
        h.push(one);
        let first = h.revision();
        assert_ne!(first, opened);
        assert!(h.undo().is_some());
        // Back at the first state, and then a different state at the same place in the history.
        assert_ne!(h.revision(), first);
        h.push(two);
        assert_ne!(h.revision(), first);
        // Nothing to go to changes nothing.
        let last = h.revision();
        assert!(h.redo().is_none());
        assert_eq!(h.revision(), last);
    }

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
