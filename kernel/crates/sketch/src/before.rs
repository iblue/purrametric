//! The sketch before a change, as the solve after the change asks it: on which side everything lay, and where.
//!
//! Both are the same but for a Surface Sketch whose Faces changed. Its points are carried to the Faces as they are now,
//! each by its own place ([`Sketch::laid_on`]), and that keeps where a point lies but not always which of two points of
//! different Faces lies farther along: on Faces that became shorter, one that stood behind an Edge may come to stand
//! before it. So the sides are asked of the sketch as it was solved, in the flat of the Faces as they were, where all
//! of it lies as it was; and the places of the sketch as it is laid, in the flat in which the solve runs.

use crate::sketch::Sketch;

/// The sketch before the change a solve follows. For an edit, and wherever the frame alone changed, one sketch is both.
///
/// Invariant: `laid` is `solved` or that sketch laid on other Faces: the same objects with the same IDs. Established by
/// whoever starts the solve.
///
/// # Cost
/// Two references, `Copy`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Before<'a> {
    /// The sketch as it was solved: the side of a point, the sense of an angle or an arc, which way a curve leaves
    /// another one.
    pub(crate) solved: &'a Sketch,
    /// The sketch where it lies in the coordinates of the solve: where a point that is fixed stays, what a start moves
    /// from, whether something moved.
    pub(crate) laid: &'a Sketch,
}

impl<'a> From<&'a Sketch> for Before<'a> {
    fn from(sketch: &'a Sketch) -> Before<'a> {
        Before {
            solved: sketch,
            laid: sketch,
        }
    }
}
