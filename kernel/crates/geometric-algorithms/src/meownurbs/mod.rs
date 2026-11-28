//! meowNURBS: the fairest NURBS surface through a closed boundary of curves, meeting the surfaces beside its pieces
//! with the continuity asked for per piece (G0 to G3). The surface minimizes the variation of curvature with a share
//! of the thin plate; the continuity is met order by order, each order's derivatives across a piece laid from the
//! fill of the order before; where the continuity cannot hold up to a vertex it gives way there.
//!
//! This module is a port of an earlier implementation, to be brought to the rules of this kernel.

/// Why meowNURBS builds no fill.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MeowFailure {
    /// The boundary folds over every plane it could be filled over.
    NoDomain,
    /// The ring between two boundaries stands on the plane it could be filled over, and no band can be built.
    RingStands,
    /// The ring between two boundaries is narrower than the functions of the fill over its plane.
    RingNarrow,
    /// The system of the fill is singular.
    Singular,
    /// The fill cannot meet its boundary with the continuity asked for (it would fold, run far off its edges, run
    /// back between walls it is to be tangent to, or miss the tangency).
    ContinuityNotMet,
    /// The fill folds over itself (with position only asked for).
    Folds,
    /// The surface or the curves of the pieces on it could not be built.
    Surface,
    /// The fill is not a valid face.
    Invalid,
}
