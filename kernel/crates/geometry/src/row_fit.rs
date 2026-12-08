//! The scale and the turn the rows of a sweep take so that a marked point of the profile stays on a second rail.
//!
//! The rows of a sweep carry the profile along a path by a motion M(s) of the arc length s of the path: a rigid motion that
//! takes the point of the path at the start to the point P(s) ([`crate::ChainCarriage`]). A second rail adds to it, at
//! every row, a scale and a turn about P(s): with the rail point W(s) the point of the rail at the share s / L of its arc
//! length (L the length of the path), the offset m(s) = M(s)(mark) − P(s) of the carried marked point is turned by the
//! smallest rotation R(s) and scaled by σ(s) = |W(s) − P(s)| / |m(s)| so that it lands on the rail point:
//! X(s, q) = P(s) + σ(s) R(s) (M(s)(q) − P(s)) for a point q of the profile, X(s, mark) = W(s). |m(s)| is the distance of
//! the marked point from the start of the path, which the motion keeps. The decision on the side of the plane of the
//! profile to which these rows carry its points reads the motion through [`FitRun`]
//! ([`crate::SweepMotion::plane_crossing`]).

use pm_numerics::Vec3;

use crate::measured_chain::MeasuredChain;

/// A second rail and the marked point of the profile that stays on it: what scales and turns the rows of a sweep (see the
/// module).
///
/// Invariant: the marked point is not on the path at any row and the rail does not pass through the path (the profile
/// would be scaled to nothing or turned about no axis). Established by the caller; the decision folds where it does
/// not hold ([`crate::SweepMotion::plane_crossing`]).
///
/// # Cost
/// The measured rail and three numbers.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainPiece, Curve, CurveChain, Line, MeasuredChain, RowFit};
/// use pm_numerics::Vec3;
///
/// // A rail along z from (1, 0, 0) of length 4, and the marked point where it starts.
/// let line = Curve::Line(Line::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z));
/// let rail = CurveChain::new(vec![ChainPiece::new(line, 0.0, 4.0, false)], false);
/// let fit = RowFit::new(MeasuredChain::new(&rail).expect("a line"), Vec3::new(1.0, 0.0, 0.0));
/// assert_eq!(fit.mark(), Vec3::new(1.0, 0.0, 0.0));
/// ```
#[derive(Clone, Debug)]
pub struct RowFit {
    rail: MeasuredChain,
    mark: Vec3,
}

impl RowFit {
    /// The fit of the rows to `rail` by the point `mark`.
    ///
    /// # Parameters
    /// - `rail`: the rail in its direction of travel, from the point that corresponds to the start of the path.
    /// - `mark`: the marked point, a point of the space the profile lies in at the start of the path.
    pub fn new(rail: MeasuredChain, mark: Vec3) -> RowFit {
        RowFit { rail, mark }
    }

    /// The rail.
    pub fn rail(&self) -> &MeasuredChain {
        &self.rail
    }

    /// The marked point.
    pub fn mark(&self) -> Vec3 {
        self.mark
    }
}

/// A [`RowFit`] as a motion along a path meets it: the part of the path the motion runs along, in the space the motion's
/// spine lies in.
///
/// Invariant: `start` lies in [0, `path_length`]; `mark` is the marked point where the profile lies when the motion
/// starts. Established by the caller ([`crate::ChainCarriage::plane_crossing`]).
#[derive(Clone, Copy, Debug)]
pub struct FitRun<'a> {
    /// The fit.
    pub fit: &'a RowFit,
    /// The marked point as the motion starts from it: carried to where the profile lies at the start of the motion.
    pub mark: Vec3,
    /// The arc length of the whole path from its start to where the motion starts.
    pub start: f64,
    /// The arc length of the whole path, the L of the share s / L of the rail a row has run.
    pub path_length: f64,
}
