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
//! **The twist that closes a closed chain.** The frame that does not turn about the tangent comes back from once round a
//! closed chain turned about the tangent at its start by the holonomy of the chain (0 for a chain in a plane).
//! [`ChainCarriage::closed_by_twist`] takes that turn away evenly over the arc length of the chain: every motion of a
//! piece or part is run with the twist of the constant rate −turn / length of the chain about its tangent
//! ([`SweepMotion`] with [`Twist::Rate`]), so that the carriage comes back to where it started and the same motions
//! serve the decision on the side of the plane of a profile to which they carry its points
//! ([`ChainCarriage::plane_crossing`]).
//!
//! **Cost:** a chain of n pieces holds a motion per piece or part; an evaluation finds its part by a linear search and
//! evaluates one motion.

use std::cmp::Ordering;
use std::f64::consts::FRAC_PI_4;

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Placement, Range, Transform, Vec3, classify, compare_exact,
};

use crate::curve::CurvePlane;
use crate::curve_chain::{ChainPiece, CurveChain};
use crate::eval::CurveEval;
use crate::row_fit::{FitRun, RowFit};
use crate::sweep_surface::{CarriedCurve, PlaneCrossing, SweepMotion, Twist};

/// The widest half angle of the tangent cone of a part of a piece in space that is carried by one motion: a half of the
/// right angle [`SweepMotion::minimizing`] needs the cone to stay under, so that the reference direction taken across the
/// axis of the cone stays at least that far from every tangent and the frame by it is well conditioned. Depends on the
/// right angle only.
pub const CARRIAGE_CONE_HALF_ANGLE_MAX: f64 = FRAC_PI_4;

/// How many times a part of a piece is halved at most to bring its tangent cone under [`CARRIAGE_CONE_HALF_ANGLE_MAX`]:
/// 2²⁰ parts of a piece is far beyond a curve whose tangent turns by a few turns. The curves of the kernel are regular, so
/// their tangent is continuous and narrows under halving; a piece that needs more turns round within a millionth of its
/// range, as a spline does that is a cusp but for the linear resolution ([`CarriageError::Turnaround`]).
const CARRIAGE_HALVINGS_MAX: usize = 20;

/// Why a chain has no carriage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CarriageError {
    /// The curve of the piece has no higher derivatives in closed form (a curve on a surface that is no helix), which
    /// the frame of a sweep needs ([`Curve::has_higher_derivatives`]).
    Unsupported {
        /// The piece, by its position in the chain.
        piece: usize,
    },
    /// The tangent of the piece turns round on so short a way that no part of it is narrow enough to carry a frame
    /// ([`CARRIAGE_CONE_HALF_ANGLE_MAX`]): a cusp but for the linear resolution, or a straight line there and back.
    /// Behind it the frame could stand either way.
    Turnaround {
        /// The piece, by its position in the chain.
        piece: usize,
    },
    /// The carriage of a closed chain does not come back to the start with the tangent it started with, within the
    /// linear resolution over the length of the chain: there is no turn about the tangent for a twist to take away
    /// ([`ChainCarriage::closed_by_twist`]).
    NotClosed,
    /// The twist of constant rate about the tangent that takes away the turn of the frame does not bring the carriage
    /// back to the start: a corner of the chain at which the carriage does not turn leaves what is carried off the
    /// tangent of the chain after it, so that the twist, about that tangent, no longer undoes the turn about the tangent
    /// at the start ([`ChainCarriage::closed_by_twist`]).
    TwistOpen,
}

/// One motion over a part of a piece: from where the part begins in the direction of travel to where it ends.
///
/// Invariant: `lo` < `hi` are parameters of the curve of the piece; the part is run from `lo` to `hi`, or from `hi` to `lo`
/// if `reversed`; `motion` is the identity at its start; `entry` carries what lies at the start of the chain to where
/// the part begins; `arc` is the arc length of the chain from its start to where the part begins.
#[derive(Clone, Debug)]
struct Stage {
    piece: usize,
    lo: f64,
    hi: f64,
    reversed: bool,
    motion: SweepMotion,
    entry: Transform,
    arc: f64,
}

impl Stage {
    /// Where the stage is run to, a parameter of the curve of its piece, and the direction of travel along that
    /// parameter: the end `hi` and 1, or the start `lo` and −1 if the stage is reversed.
    fn run_to(&self) -> (f64, f64) {
        if self.reversed { (self.lo, -1.0) } else { (self.hi, 1.0) }
    }
}

/// The carriage of a chain: [`ChainCarriage::at`] is the rigid motion that carries what lies at the start of the chain to
/// the point at a parameter of one of its pieces.
///
/// Invariant: `stages` run in the direction of travel along the chain, each beginning where the one before ends, and each
/// piece has at least one stage; the arcs of the stages are the lengths of the stages before them added up, `length` the
/// sum of all; every motion is run with the twist `rate`, and the entry of a stage is what the stages before it carry,
/// the twist included. Established by [`ChainCarriage::new`] with the rate 0, by [`ChainCarriage::closed_by_twist`]
/// with the rate that closes the chain.
///
/// # Cost
/// A motion (the curve and 48 bytes, caches of arc length and turn per span once evaluated), a transform (96 bytes) and a
/// number per stage, and a clone of the chain.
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
    chain: CurveChain,
    turning: bool,
    stages: Vec<Stage>,
    end: Transform,
    length: f64,
    rate: f64,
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
    /// [`CarriageError::Unsupported`] for a piece without the higher derivatives of its curve in closed form;
    /// [`CarriageError::Turnaround`] for one in space that is a cusp but for the linear resolution, and for one that
    /// runs back on itself along a straight line.
    ///
    /// # Cost
    /// A motion per stage; a tangent cone per part tried.
    pub fn new(chain: &CurveChain) -> Result<ChainCarriage, CarriageError> {
        ChainCarriage::build(chain, false, 0.0)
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
        ChainCarriage::build(chain, true, 0.0)
    }

    /// The carriage, with or without the turns at the joints, every motion run with the twist of the rate `rate` per
    /// length of the chain about its tangent.
    fn build(chain: &CurveChain, turning: bool, rate: f64) -> Result<ChainCarriage, CarriageError> {
        let mut stages = Vec::new();
        let mut entry = Transform::IDENTITY;
        let mut arc = 0.0;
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
                entry = entry.then(&Transform::from_turn_between(p.start(), from, to, None));
            }
            let mut ascending = parts(p).ok_or(CarriageError::Turnaround { piece })?;
            if p.reversed {
                ascending.reverse();
            }
            for (lo, hi) in ascending {
                let (from, to) = if p.reversed { (hi, lo) } else { (lo, hi) };
                let motion = SweepMotion::minimizing(p.curve.clone(), (lo, hi), from, Twist::Rate(rate))
                    .expect("one direction serves the tangents of a part");
                let next = entry.then(&motion.transform(to));
                // The motion starts at `from`, so its signed arc length at `to` is the length of the part.
                let run = motion.spine_length(to).abs();
                stages.push(Stage {
                    piece,
                    lo,
                    hi,
                    reversed: p.reversed,
                    motion,
                    entry,
                    arc,
                });
                arc += run;
                entry = next;
            }
        }
        if turning && chain.is_closed() {
            let (last, first) = (&pieces[pieces.len() - 1], &pieces[0]);
            let (from, to) = (
                direction(last, last.end_parameter()),
                direction(first, first.start_parameter()),
            );
            entry = entry.then(&Transform::from_turn_between(first.start(), from, to, None));
        }
        Ok(ChainCarriage {
            chain: chain.clone(),
            turning,
            stages,
            end: entry,
            length: arc,
            rate,
        })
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
        let stage = self.stage_at(piece, t);
        stage.entry.then(&stage.motion.transform(t))
    }

    /// The stage of the piece `piece` that holds the parameter `t`: the first whose run does not end before it, the last
    /// of the piece where `t` lies beyond all of them.
    ///
    /// # Preconditions
    /// `piece` is a piece of the chain.
    fn stage_at(&self, piece: usize, t: f64) -> &Stage {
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
        found.expect("a piece of the chain has a stage")
    }

    /// The unit normal of the plane in which the rows of the stage of the piece `piece` that holds the parameter `t` lie,
    /// scaled and turned to the rail of `fit`, if there is one: the carriage of the stage is untwisted and turns about
    /// that normal, and the rail and the carried marked point lie in the plane ([`SweepMotion::fit_plane`]). The smallest
    /// rotation that takes the carried marked point onto the rail point then turns about it
    /// ([`Transform::from_turn_between`]), through a half turn as through any other angle.
    ///
    /// # Parameters
    /// - `piece`: the piece, by its position in the chain.
    /// - `t`: the parameter of its curve, within its range.
    /// - `fit`: the scale and turn of the rows to a second rail.
    /// - `tol`: the tolerance of the profile, a length.
    ///
    /// # Preconditions
    /// `piece` is a piece of the chain; `t` lies in its range.
    ///
    /// # Cost
    /// That of [`SweepMotion::fit_plane`].
    pub fn fit_plane(&self, piece: usize, t: f64, fit: &RowFit, tol: f64) -> Option<Vec3> {
        let stage = self.stage_at(piece, t);
        let (to, _) = stage.run_to();
        stage.motion.fit_plane(&self.run(stage, fit), to, tol)
    }

    /// The fit `fit` as the motion of `stage` meets it ([`FitRun`]).
    fn run<'a>(&self, stage: &Stage, fit: &'a RowFit) -> FitRun<'a> {
        FitRun {
            fit,
            mark: stage.entry.apply_point(fit.mark()),
            start: stage.arc,
            path_length: self.length,
        }
    }

    /// The side of the plane of a profile to which the carriage carries its points over the whole chain: the decision of
    /// [`SweepMotion::plane_crossing`] for every stage, the profile moved by the motion that carries it to where the stage
    /// begins and its normal turned with it; the twist that closes the chain and the scale and turn of a second rail are
    /// part of the motion that is judged.
    ///
    /// The result is [`PlaneCrossing::Folds`] if the decision is for any stage, or if one stage carries the profile
    /// forward and another backward (the surface would fold back on itself where they meet); else the side of the stages
    /// that cross the plane; [`PlaneCrossing::Along`] if every stage moves the profile along its plane.
    ///
    /// # Parameters
    /// - `profile`: the curves of the profile, where it lies at the start of the chain.
    /// - `normal`: the unit normal of the plane of the profile, there; its sign names the side that is forward.
    /// - `fit`: the scale and turn of the rows to a second rail, if the profile is carried with them; the share of the
    ///   rail a row has run is the share of the chain it has run.
    /// - `tol`: the tolerance of the profile, a length.
    ///
    /// # Preconditions
    /// As [`SweepMotion::plane_crossing`] for the profile at the start of the chain.
    ///
    /// # Cost
    /// One decision per stage.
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
    /// let side = |profile: &[CarriedCurve]| carriage.plane_crossing(profile, Vec3::Y, None, LINEAR_RESOLUTION);
    /// assert_eq!(side(&across(0.5, 1.5)), PlaneCrossing::Forward);
    /// assert_eq!(side(&across(-1.0, 1.0)), PlaneCrossing::Folds);
    /// ```
    pub fn plane_crossing(
        &self,
        profile: &[CarriedCurve],
        normal: Vec3,
        fit: Option<&RowFit>,
        tol: f64,
    ) -> PlaneCrossing {
        let mut side = PlaneCrossing::Along;
        for stage in &self.stages {
            let placed: Vec<CarriedCurve> = profile
                .iter()
                .map(|c| CarriedCurve {
                    curve: c.curve.transformed(&stage.entry),
                    ..c.clone()
                })
                .collect();
            let (to, forward) = stage.run_to();
            let run = fit.map(|fit| self.run(stage, fit));
            let crossing = stage.motion.plane_crossing(
                &placed,
                stage.entry.apply_vector(normal),
                (to, forward),
                run.as_ref(),
                tol,
            );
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

    /// The arc length of the chain, the sum of the lengths of its stages.
    pub fn length(&self) -> f64 {
        self.length
    }

    /// The rate of the twist, in radians per length of the chain, about its tangent: 0 unless the carriage is closed by
    /// a twist ([`ChainCarriage::closed_by_twist`]).
    pub fn rate(&self) -> f64 {
        self.rate
    }

    /// The angle by which the carriage of the closed chain comes back turned about the tangent at the start of the
    /// chain: the angle from a vector across the tangent to the same vector carried once round, about the tangent, in the
    /// right-handed sense.
    ///
    /// # Errors
    /// [`CarriageError::NotClosed`] if the carriage does not come back to the start with the tangent it started with,
    /// within the linear resolution over the length of the chain.
    ///
    /// # Preconditions
    /// The chain is closed.
    fn closing_turn(&self) -> Result<f64, CarriageError> {
        let first = &self.chain.pieces()[0];
        let start = first.start();
        let tangent = first
            .tangent_at(first.start_parameter())
            .normalized()
            .expect("a piece of a chain is regular");
        if !self.end.apply_point(start).coincides(start, LINEAR_RESOLUTION)
            || !self
                .end
                .apply_direction(tangent)
                .is_same_direction_within(tangent, self.length, LINEAR_RESOLUTION)
        {
            return Err(CarriageError::NotClosed);
        }
        let across = tangent.any_perpendicular();
        let carried = self.end.apply_direction(across);
        Ok(across.angle_about(carried, tangent))
    }

    /// The carriage of the closed chain with the least twist about the tangent that brings it back to where it started:
    /// the turn by which the frame comes back (the angle from a vector across the tangent to the same vector carried once
    /// round, about the tangent) taken away evenly over the arc length, every stage run with a twist of the constant rate
    /// −turn / length ([`Twist::Rate`], right-handed about the direction of travel). A turn within the angular
    /// resolution is none (a chain in a plane, whose frames turn about its normal alone): the carriage is returned as it
    /// is.
    ///
    /// The twist of every stage is about the tangent of the chain there. It undoes the turn about the tangent at the start
    /// where the carriage carries that tangent along the tangent of the chain, as it does along a chain whose pieces join
    /// tangentially and where it turns at the corners ([`ChainCarriage::turning_at_corners`]); the carriage that came
    /// back is checked.
    ///
    /// # Errors
    /// [`CarriageError::NotClosed`] if the carriage does not come back with the tangent it started with; [`CarriageError::TwistOpen`] if the twisted
    /// carriage does not come back to the start with the frame it started with, within the angular resolution: a corner
    /// that the carriage does not turn at.
    ///
    /// # Preconditions
    /// The chain is closed and this carriage has no twist (it is the result of [`ChainCarriage::new`] or
    /// [`ChainCarriage::turning_at_corners`]).
    ///
    /// # Cost
    /// The carriage built once more, with its motions.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::TAU;
    ///
    /// use pm_geometry::{ChainCarriage, ChainPiece, Circle, Curve, CurveChain, Frame};
    /// use pm_numerics::Vec3;
    ///
    /// // A circle in a plane: its frames come back as they left, there is no twist.
    /// let circle = Curve::Circle(Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 2.0));
    /// let chain = CurveChain::new(vec![ChainPiece::new(circle, 0.0, TAU, false)], true);
    /// let carriage = ChainCarriage::new(&chain).expect("a circle is carried").closed_by_twist().expect("it closes");
    /// assert_eq!(carriage.rate(), 0.0);
    /// ```
    pub fn closed_by_twist(&self) -> Result<ChainCarriage, CarriageError> {
        assert!(self.chain.is_closed(), "only a closed chain has a turn to take away");
        assert!(
            compare_exact(
                self.rate,
                0.0,
                "a rate as constructed: exactly 0 is a carriage without twist"
            ) == Ordering::Equal,
            "the twist that closes a chain is added to a carriage without one, got the rate {}",
            self.rate
        );
        let turn = self.closing_turn()?;
        match classify(turn.abs(), ANGULAR_RESOLUTION) {
            Comparison::Within => return Ok(self.clone()),
            Comparison::Less | Comparison::Greater => {}
        }
        let twisted = ChainCarriage::build(&self.chain, self.turning, -turn / self.length)?;
        match twisted.closing_turn().map(|left| classify(left, ANGULAR_RESOLUTION)) {
            Ok(Comparison::Within) => Ok(twisted),
            Ok(Comparison::Less | Comparison::Greater) | Err(_) => Err(CarriageError::TwistOpen),
        }
    }
}

/// The parts of the range of a piece, ascending in the parameter of its curve, each narrow enough to be carried by one
/// motion: the whole range of a curve in a plane, whose frame turns about the normal of the plane however far. None
/// where the tangent cone of a part does not narrow within [`CARRIAGE_HALVINGS_MAX`] halvings, also of a curve that is
/// straight to the linear resolution: one that folds back on itself has no plane in which its tangent turns round.
///
/// # Cost
/// The plane of the curve, and a tangent cone per part tried.
fn parts(p: &ChainPiece) -> Option<Vec<(f64, f64)>> {
    let plane = p.curve.plane(LINEAR_RESOLUTION);
    if let CurvePlane::In(_) = plane {
        return Some(vec![(p.t0, p.t1)]);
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
        } else if depth == CARRIAGE_HALVINGS_MAX {
            return None;
        } else {
            let middle = lo + (hi - lo) / 2.0;
            open.push((middle, hi, depth + 1));
            open.push((lo, middle, depth + 1));
        }
    }
    match plane {
        // A straight curve that does not turn round is carried by one motion.
        CurvePlane::Straight | CurvePlane::In(_) => Some(vec![(p.t0, p.t1)]),
        CurvePlane::Spatial => Some(parts),
    }
}

#[cfg(test)]
#[path = "chain_carriage_tests.rs"]
mod tests;
