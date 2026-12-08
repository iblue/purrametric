//! The carriage of a chain of curves: the rigid motion that carries what lies at the start of the chain to every point
//! along it, in the frame the sweeps of the kernel use for a rigid profile.
//!
//! Each piece of the chain carries what lies at its start with its own frame ([`SweepMotion::minimizing`]): along a
//! straight piece a translation, along a piece in a plane the frame of the plane, along any other piece the frame that
//! does not turn about the tangent. The motion of a piece is the identity at its start, so that the pieces follow each
//! other without a jump at a joint, tangent or not: what a piece carries is what the pieces before it have carried.
//!
//! A piece in space whose tangent turns by more than a right angle has no frame by one reference direction
//! ([`SweepMotion::minimizing`] needs a tangent cone narrower than a right angle). Such a piece is cut into parts whose
//! tangent cones are narrower than [`CARRIAGE_CONE_HALF_ANGLE_MAX`] and carried part by part, each from the end of the one
//! before it. The frame that does not turn about the tangent is unique up to its start, so the parts together are the same
//! carriage as one motion over the whole piece would give.
//!
//! **Cost:** a chain of n pieces holds a motion per piece or part; an evaluation finds its part by a linear search and
//! evaluates one motion.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_4;

use pm_numerics::{ANGULAR_RESOLUTION, LINEAR_RESOLUTION, Placement, Range, Transform, Vec3, compare_exact};

use crate::curve::CurvePlane;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::eval::CurveEval;
use crate::sweep_surface::{CarriedCurve, PlaneCrossing, SweepMotion, Twist};

/// The widest half angle of the tangent cone of a part of a piece in space that is carried by one motion: a half of the
/// right angle [`SweepMotion::minimizing`] needs the cone to stay under, so that the reference direction taken across the
/// axis of the cone stays at least that far from every tangent and the frame by it is well conditioned. Depends on the
/// right angle only.
pub const CARRIAGE_CONE_HALF_ANGLE_MAX: f64 = FRAC_PI_4;

/// How many times a part of a piece is halved at most to bring its tangent cone under [`CARRIAGE_CONE_HALF_ANGLE_MAX`]:
/// 2²⁰ parts of a piece is far beyond a curve whose tangent turns by a few turns. The curves of the kernel are regular, so
/// their tangent is continuous and narrows under halving; a piece that needs more has no tangent somewhere, which no curve
/// of the kernel has.
const CARRIAGE_HALVINGS_MAX: usize = 20;

/// Why a chain has no carriage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CarriageError {
    /// The curve of the piece has no higher derivatives in closed form (a rational NURBS curve, a curve on a surface that
    /// is no helix), which the frame of a sweep needs ([`Curve::has_higher_derivatives`]).
    Unsupported {
        /// The piece, by its position in the chain.
        piece: usize,
    },
}

/// One motion over a part of a piece: from where the part begins in the direction of travel to where it ends.
///
/// Invariant: `lo` < `hi` are parameters of the curve of the piece; the part is run from `lo` to `hi`, or from `hi` to `lo`
/// if `reversed`; `motion` is the identity at its start; `entry` carries what lies at the start of the chain to where
/// the part begins.
#[derive(Clone, Debug)]
struct Stage {
    piece: usize,
    lo: f64,
    hi: f64,
    reversed: bool,
    motion: SweepMotion,
    entry: Transform,
}

/// The carriage of a chain: [`ChainCarriage::at`] is the rigid motion that carries what lies at the start of the chain to
/// the point at a parameter of one of its pieces.
///
/// Invariant: `stages` run in the direction of travel along the chain, each beginning where the one before ends, and each
/// piece has at least one stage. Established by [`ChainCarriage::new`].
///
/// # Cost
/// A motion (the curve and 48 bytes, caches of arc length and turn per span once evaluated) and a transform (96 bytes) per
/// stage.
///
/// # Examples
/// ```
/// use pm_geometry::{ChainCarriage, ChainPiece, Curve, CurveChain, Line};
/// use pm_numerics::Vec3;
///
/// // Along a straight piece of length 4 along x the carriage is the translation along it.
/// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
/// let chain = CurveChain::new(vec![ChainPiece::new(line, 0.0, 4.0, false)], false);
/// let carriage = ChainCarriage::new(&chain).expect("a line is carried");
/// let moved = carriage.at(0, 3.0).apply_point(Vec3::new(0.0, 1.0, 2.0));
/// assert!(moved.dist(Vec3::new(3.0, 1.0, 2.0)) < 1e-12);
/// ```
#[derive(Clone, Debug)]
pub struct ChainCarriage {
    stages: Vec<Stage>,
    end: Transform,
}

impl ChainCarriage {
    /// The carriage of `chain`: each piece carries what the pieces before it carried with its own frame, and at a joint
    /// nothing turns, so that the frame of a piece is that of its own curve and a corner leaves what is carried as it is.
    ///
    /// # Parameters
    /// - `chain`: the pieces in the direction of travel, closed or open; the carriage of a closed chain is that of the
    ///   open chain from its start once round.
    ///
    /// # Errors
    /// [`CarriageError::Unsupported`] for a piece without the higher derivatives of its curve in closed form.
    ///
    /// # Cost
    /// A motion per stage; a tangent cone per part tried.
    pub fn new(chain: &CurveChain) -> Result<ChainCarriage, CarriageError> {
        ChainCarriage::build(chain, false)
    }

    /// The carriage of `chain` that turns at its corners: at a joint where the tangent changes direction, what is carried
    /// is turned about the joint by the smallest rotation that takes the tangent before it to the tangent after it, so
    /// that what lies across the path (a ring) stays across it. At a joint where the pieces join tangentially the turn
    /// is none. For a closed chain the turn at the closing joint is part of [`ChainCarriage::end`].
    ///
    /// # Errors
    /// As [`ChainCarriage::new`].
    ///
    /// # Cost
    /// As [`ChainCarriage::new`].
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainCarriage, ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // Along x for 2, then along y for 3: a ring across the first leg (in the plane x = 0) is across the second
    /// // leg (in the plane y = 2) after the corner.
    /// let leg = |from: Vec3, direction: Vec3, length: f64| {
    ///     ChainPiece::new(Curve::Line(Line::new(from, direction)), 0.0, length, false)
    /// };
    /// let chain = CurveChain::new(
    ///     vec![leg(Vec3::ZERO, Vec3::X, 2.0), leg(Vec3::new(2.0, 0.0, 0.0), Vec3::Y, 3.0)],
    ///     false,
    /// );
    /// let carriage = ChainCarriage::turning_at_corners(&chain).expect("lines are carried");
    /// // The point (0, 1, 0) of the ring at the start lies 1 to the side of the path; after the corner the ring is
    /// // across the second leg and the point lies 1 to the side of it, at (1, 3, 0) three along the second leg.
    /// let carried = carriage.at(1, 3.0).apply_point(Vec3::new(0.0, 1.0, 0.0));
    /// assert!(carried.dist(Vec3::new(1.0, 3.0, 0.0)) < 1e-12);
    /// // The tangent before the corner is carried to the tangent after it.
    /// assert!(carriage.at(1, 1.0).apply_vector(Vec3::X).dist(Vec3::Y) < 1e-12);
    /// ```
    pub fn turning_at_corners(chain: &CurveChain) -> Result<ChainCarriage, CarriageError> {
        ChainCarriage::build(chain, true)
    }

    /// The carriage, with or without the turns at the joints.
    fn build(chain: &CurveChain, turning: bool) -> Result<ChainCarriage, CarriageError> {
        let mut stages = Vec::new();
        let mut entry = Transform::IDENTITY;
        let pieces = chain.pieces();
        let direction = |p: &ChainPiece, at: f64| p.tangent_at(at).normalized().expect("a piece of a chain is regular");
        for (piece, p) in pieces.iter().enumerate() {
            if !p.curve.has_higher_derivatives() {
                return Err(CarriageError::Unsupported { piece });
            }
            if turning && piece > 0 {
                let before = &pieces[piece - 1];
                let (from, to) = (
                    direction(before, before.end_parameter()),
                    direction(p, p.start_parameter()),
                );
                entry = entry.then(&Transform::from_turn_between(p.start(), from, to));
            }
            let mut ascending = parts(p);
            if p.reversed {
                ascending.reverse();
            }
            for (lo, hi) in ascending {
                let (from, to) = if p.reversed { (hi, lo) } else { (lo, hi) };
                let motion = SweepMotion::minimizing(p.curve.clone(), (lo, hi), from, Twist::Rate(0.0));
                let next = entry.then(&motion.transform(to));
                stages.push(Stage {
                    piece,
                    lo,
                    hi,
                    reversed: p.reversed,
                    motion,
                    entry,
                });
                entry = next;
            }
        }
        if turning && chain.is_closed() {
            let (last, first) = (&pieces[pieces.len() - 1], &pieces[0]);
            let (from, to) = (
                direction(last, last.end_parameter()),
                direction(first, first.start_parameter()),
            );
            entry = entry.then(&Transform::from_turn_between(first.start(), from, to));
        }
        Ok(ChainCarriage { stages, end: entry })
    }

    /// The motion that carries what lies at the start of the chain to the point of the piece `piece` at the parameter `t`
    /// of its curve.
    ///
    /// # Parameters
    /// - `piece`: the piece, by its position in the chain.
    /// - `t`: the parameter of its curve, within its range.
    ///
    /// # Preconditions
    /// `piece` is a piece of the chain; `t` lies in its range.
    ///
    /// # Cost
    /// One evaluation of the motion of the stage that holds `t`.
    pub fn at(&self, piece: usize, t: f64) -> Transform {
        let mut found: Option<&Stage> = None;
        for stage in self.stages.iter().filter(|s| s.piece == piece) {
            found = Some(stage);
            // A stage is passed when the parameter lies beyond the end of its run in the direction of travel.
            let passed = match Range::new(stage.lo, stage.hi).holds(t) {
                Placement::Beyond => !stage.reversed,
                Placement::Before => stage.reversed,
                Placement::Within => false,
            };
            if !passed {
                break;
            }
        }
        let stage = found.expect("a piece of the chain has a stage");
        stage.entry.then(&stage.motion.transform(t))
    }

    /// The side of the plane of a profile to which the carriage carries its points over the whole chain: the decision of
    /// [`SweepMotion::plane_crossing`] for every stage, the profile moved by the motion that carries it to where the stage
    /// begins and its normal turned with it.
    ///
    /// The result is [`PlaneCrossing::Folds`] if the decision is for any stage, or if one stage carries the profile
    /// forward and another backward (the surface would fold back on itself where they meet); else the side of the stages
    /// that cross the plane; [`PlaneCrossing::Along`] if every stage moves the profile along its plane.
    ///
    /// # Parameters
    /// - `profile`: the curves of the profile, where it lies at the start of the chain.
    /// - `normal`: the unit normal of the plane of the profile, there; its sign names the side that is forward.
    /// - `tol`: the tolerance of the profile, a length.
    ///
    /// # Preconditions
    /// As [`SweepMotion::plane_crossing`] for the profile at the start of the chain.
    ///
    /// # Cost
    /// One decision per stage; the carriage of a closed chain is the open chain once round.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{CarriedCurve, ChainCarriage, ChainPiece, Circle, Curve, CurveChain, Frame, Line, PlaneCrossing};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A quarter of the circle of radius 2 about the origin from (2, 0, 0), run along +y: a segment across the path
    /// // that stops short of the centre of curvature moves forward, one that passes the centre folds.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let chain = CurveChain::new(vec![ChainPiece::new(circle, 0.0, 1.5, false)], false);
    /// let carriage = ChainCarriage::new(&chain).expect("a circle is carried");
    /// let across = |from: f64, to: f64| {
    ///     let line = Curve::Line(Line::new(Vec3::new(from, 0.0, 0.0), Vec3::X));
    ///     [CarriedCurve { curve: line, t0: 0.0, t1: to - from, analytic: false }]
    /// };
    /// let side = |profile: &[CarriedCurve]| carriage.plane_crossing(profile, Vec3::Y, LINEAR_RESOLUTION);
    /// assert_eq!(side(&across(0.5, 1.5)), PlaneCrossing::Forward);
    /// assert_eq!(side(&across(-1.0, 1.0)), PlaneCrossing::Folds);
    /// ```
    pub fn plane_crossing(&self, profile: &[CarriedCurve], normal: Vec3, tol: f64) -> PlaneCrossing {
        let mut side = PlaneCrossing::Along;
        for stage in &self.stages {
            let placed: Vec<CarriedCurve> = profile
                .iter()
                .map(|c| CarriedCurve {
                    curve: c.curve.transformed(&stage.entry),
                    ..c.clone()
                })
                .collect();
            let (to, forward) = if stage.reversed {
                (stage.lo, -1.0)
            } else {
                (stage.hi, 1.0)
            };
            let crossing = stage
                .motion
                .plane_crossing(&placed, stage.entry.apply_vector(normal), (to, forward), tol);
            side = match (side, crossing) {
                (_, PlaneCrossing::Folds) | (PlaneCrossing::Forward, PlaneCrossing::Backward) => {
                    return PlaneCrossing::Folds;
                }
                (PlaneCrossing::Backward, PlaneCrossing::Forward) => return PlaneCrossing::Folds,
                (side, PlaneCrossing::Along) => side,
                (_, crossing) => crossing,
            };
        }
        side
    }

    /// The motion that carries what lies at the start of the chain to its end; for a carriage that turns at corners and a
    /// closed chain, including the turn at the closing joint, so that it takes the tangent at the start of the chain to
    /// itself.
    pub fn end(&self) -> Transform {
        self.end
    }
}

/// The parts of the range of a piece, ascending in the parameter of its curve, each narrow enough to be carried by one
/// motion.
///
/// # Preconditions
/// The curve is regular over the range, so that its tangent cone narrows under halving within
/// [`CARRIAGE_HALVINGS_MAX`] halvings.
fn parts(p: &ChainPiece) -> Vec<(f64, f64)> {
    if !matches!(p.curve.plane(LINEAR_RESOLUTION), CurvePlane::Spatial) {
        return vec![(p.t0, p.t1)];
    }
    let mut parts = Vec::new();
    let mut open = vec![(p.t0, p.t1, 0_usize)];
    while let Some((lo, hi, depth)) = open.pop() {
        let half = p.curve.tangent_cone(lo, hi).half_angle();
        let narrow = compare_exact(
            half,
            CARRIAGE_CONE_HALF_ANGLE_MAX - ANGULAR_RESOLUTION,
            "a half angle of a tangent cone against the width a part may have, grown by the angular resolution",
        ) == Ordering::Less;
        if narrow {
            parts.push((lo, hi));
        } else {
            assert!(
                depth < CARRIAGE_HALVINGS_MAX,
                "the tangent cone of a regular curve narrows under halving: [{lo}, {hi}] is still {half}"
            );
            let middle = lo + (hi - lo) / 2.0;
            open.push((middle, hi, depth + 1));
            open.push((lo, middle, depth + 1));
        }
    }
    parts
}

#[cfg(test)]
#[path = "chain_carriage_tests.rs"]
mod tests;
