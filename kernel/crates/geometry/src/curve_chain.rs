//! Chains of curves: pieces of curves joined end to end, each run in a direction of travel, and the chain as one curve
//! with a parameter of its own. The path of a sweep and a guide of a loft are chains, e.g. a line, an arc and a line
//! drawn tangent to each other.
//!
//! **Linking** ([`link_chains`]): items that share an end follow each other, exactly, by the identity of the end (a
//! point of a sketch, a vertex of a body), without a tolerance. An end may join at most two items; every set of items
//! connected through their ends is one chain, open (two ends join one item only) or closed. An item without ends (a
//! circle, a ring edge) is a closed chain on its own. A chain starts at the free end of its first item in the order
//! given (at the start of that item if both of its ends are free), a closed chain at the start of its first item, so
//! that the same items in the same order give the same chain however they lie.
//!
//! **The parameter of the chain** runs through the pieces one after the other, from the parameter where the first
//! piece starts. Over the range of piece i, from sᵢ of the width wᵢ, the fraction σ = (s − sᵢ) / wᵢ maps to the fraction
//! τ(σ) = σ / (ρ + (1 − ρ) σ) of the range of its curve in the direction of travel, a rational linear map with the
//! ratio ρ. τ′(0) = 1 / ρ and τ′(1) = ρ: the ratio sets the speeds at the two ends against each other, the width their
//! product. At every joint the speed of the chain is 1 from both sides, so that a chain whose pieces join tangentially
//! is C1. A piece with a joint at one end only (the first and the last of an open chain) is mapped affinely (ρ = 1) with
//! the speed 1 at that joint; the only piece of a chain, without joints, keeps the parameter of its curve. Only a piece
//! between two joints whose curve runs at different speeds at its ends (an arc of an ellipse, a NURBS curve) has a
//! ratio other than 1. On lines and arcs of circles, whose speed is constant, the parameter is the arc length from the
//! first joint on.
//!
//! Whatever follows the chain by its parameter inherits its continuity: a guided loft runs its guide in proportion to
//! the parameter of the loft, so a guide without a corner gives a surface without a crease. The rational linear map
//! keeps the curve exact and has its derivatives and its inverse in closed form.
//!
//! A chain is no curve of the geometry ([`Curve`]) and no edge carries one: its pieces may meet at a corner, which
//! whoever needs it smooth decides ([`CurveChain::corner`]), and it bounds no face.
//!
//! **Cost:** a chain of n pieces holds its pieces (a curve each, cheap to clone) and three numbers per piece; an
//! evaluation finds its piece by bisection, O(log n), and evaluates one curve. Linking m items costs O(m log m).

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::PI;

use pm_numerics::{
    Box3, Comparison, Jet, Jet3, Range, SolveError, Transform, UpperBound, Vec3, clamp_exact, classify, compare_exact,
    compare_parameters, is_sliver, larger_exact, same_parameter, smaller_exact, sqrt,
};

use crate::analytic_box::ranges3;
use crate::approximation::composed_bounds;
use crate::curve::Curve;
use crate::derivatives::{CurveDerivatives, MAX_DERIVATIVE_ORDER, NEXT_DERIVATIVE_ORDER};
use crate::domain::{CurveDomain, DomainLimit};
use crate::eval::CurveEval;
use crate::periodic::{periods_up_to, representative_from};

/// The length of the derivatives of the map of a piece: the value and the derivatives up to
/// [`MAX_DERIVATIVE_ORDER`]. Follows from it.
const JET: usize = MAX_DERIVATIVE_ORDER + 1;

/// The largest kink of a chain of edges over which the chain reads as going on, in radians: 5 degrees between the
/// tangents at the joint ([`ChainPiece::turn_to`]); beyond it the chain has a corner there. One bound for the whole
/// kernel: a blend that reads the body as given goes on over such a kink, and the outline of a face has no corner at it.
/// A choice. What is laid along the chain does not jump at it: a cubic spline through points at equal distances along
/// the chain rounds a kink by an amount that grows in proportion to the angle, at this bound to at most 1.5 % of the
/// distance between the points.
pub const WIDE_KINK: f64 = PI / 36.0;

/// How two pieces of a chain meet at a joint ([`CurveChain::joint`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    /// The tangents agree: the chain runs on smoothly.
    Tangent,
    /// The tangents meet at an angle between 0 and π.
    Corner,
    /// The tangents are opposite: the chain runs back the way it came.
    Reversal,
}

/// A piece of a chain: a range of a curve, run in a direction.
///
/// Invariant: t0 < t1, both finite. Established by [`ChainPiece::new`]. The curve is evaluated over [t0, t1], as that
/// of an edge over its range is. Established by its caller.
///
/// # Cost
/// The curve (cheap to clone), two numbers and a flag.
#[derive(Clone, Debug, PartialEq)]
pub struct ChainPiece {
    /// The curve.
    pub curve: Curve,
    /// The start of the range of the curve.
    pub t0: f64,
    /// The end of the range of the curve.
    pub t1: f64,
    /// The chain runs through the curve from t1 to t0.
    pub reversed: bool,
}

impl ChainPiece {
    /// The piece of `curve` over [`t0`, `t1`], run against its parameter if `reversed`.
    ///
    /// # Preconditions
    /// t0 < t1, both finite; the curve is evaluated over [t0, t1].
    pub fn new(curve: Curve, t0: f64, t1: f64, reversed: bool) -> ChainPiece {
        assert!(
            t0.is_finite()
                && t1.is_finite()
                && compare_exact(t0, t1, "the range of a piece as given, checked as the precondition")
                    == Ordering::Less,
            "the range of a piece of a chain is finite and ascending, got [{t0}, {t1}]"
        );
        ChainPiece {
            curve,
            t0,
            t1,
            reversed,
        }
    }

    /// The parameter of the curve where the piece starts in its direction of travel.
    pub fn start_parameter(&self) -> f64 {
        if self.reversed { self.t1 } else { self.t0 }
    }

    /// The parameter of the curve where the piece ends in its direction of travel.
    pub fn end_parameter(&self) -> f64 {
        if self.reversed { self.t0 } else { self.t1 }
    }

    /// The two values in the direction of travel: `(a, b)` along the curve, `(b, a)` against it, e.g. the points at t0
    /// and t1 as the start and the end of the piece.
    pub fn ordered<T>(&self, a: T, b: T) -> (T, T) {
        if self.reversed { (b, a) } else { (a, b) }
    }

    /// The point where the piece starts.
    pub fn start(&self) -> Vec3 {
        self.curve.eval(self.start_parameter())
    }

    /// The point where the piece ends.
    pub fn end(&self) -> Vec3 {
        self.curve.eval(self.end_parameter())
    }

    /// The derivative of the curve at `t` in the direction of travel: negated where the piece runs against it.
    pub fn tangent_at(&self, t: f64) -> Vec3 {
        let d = self.curve.derivative(t);
        if self.reversed { -d } else { d }
    }

    /// The middle of the range of the curve.
    pub fn middle(&self) -> f64 {
        (self.t0 + self.t1) / 2.0
    }

    /// The piece cut at the parameter `t` of its curve: the part before `t` and the part after it, in the direction of
    /// travel.
    ///
    /// # Preconditions
    /// t0 < t < t1.
    pub fn split_at(&self, t: f64) -> (ChainPiece, ChainPiece) {
        let part = |t0, t1| ChainPiece::new(self.curve.clone(), t0, t1, self.reversed);
        let (low, high) = (part(self.t0, t), part(t, self.t1));
        self.ordered(low, high)
    }

    /// The two halves of the piece at the middle of its range, in the direction of travel.
    pub fn halves(&self) -> (ChainPiece, ChainPiece) {
        self.split_at(self.middle())
    }

    /// The closed piece run from its parameter `t` once around: the range of the same length that starts at `t` in the
    /// direction of travel, beyond the range of the curve where it wraps.
    ///
    /// # Preconditions
    /// The curve is periodic with the length of the range as its period, `t` lies in the range.
    pub fn around_from(&self, t: f64) -> ChainPiece {
        let period = self.t1 - self.t0;
        let (t0, t1) = if self.reversed {
            (t - period, t)
        } else {
            (t, t + period)
        };
        ChainPiece::new(self.curve.clone(), t0, t1, self.reversed)
    }

    /// The arc length of the piece ([`CurveEval::length`]).
    ///
    /// # Errors
    /// Those of [`CurveEval::length`].
    pub fn length(&self) -> Result<f64, SolveError> {
        self.curve.length(self.t0, self.t1)
    }

    /// How this piece and `next`, which begins where this one ends, meet there: with θ the angle between the tangent
    /// of this piece at its end and that of `next` at its start and L the length of the shorter of the two pieces,
    /// [`JointKind::Tangent`] where θ · L lies within `tol`, [`JointKind::Reversal`] where (π − θ) · L does, a
    /// [`JointKind::Corner`] otherwise: the rule for directions the kernel decides with everywhere, angle times lever.
    /// A piece whose length does not converge is as long as any.
    ///
    /// # Parameters
    /// - `next`: the piece that follows.
    /// - `tol`: the tolerance of the joint, e.g. the linear resolution for entities of a sketch, the tolerance of the
    ///   vertex for edges.
    ///
    /// # Preconditions
    /// `next` begins where this piece ends; both have a tangent there.
    ///
    /// # Cost
    /// Two derivatives and the lengths of both pieces.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Circle, Curve, Frame, JointKind, Line};
    /// use pm_numerics::{LINEAR_RESOLUTION, Vec3};
    ///
    /// // A line along x into a circle of radius 3 that leaves along x: tangent; into a line along y: a corner.
    /// let line = ChainPiece::new(Curve::Line(Line::new(Vec3::new(-2.0, 0.0, 0.0), Vec3::X)), 0.0, 2.0, false);
    /// let frame = Frame::new(Vec3::new(0.0, 3.0, 0.0), Vec3::Z, -Vec3::Y).expect("a frame");
    /// let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 3.0)), 0.0, 1.0, false);
    /// let up = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Y)), 0.0, 1.0, false);
    /// assert_eq!(line.joint_with(&arc, LINEAR_RESOLUTION), JointKind::Tangent);
    /// assert_eq!(line.joint_with(&up, LINEAR_RESOLUTION), JointKind::Corner);
    /// ```
    pub fn joint_with(&self, next: &ChainPiece, tol: f64) -> JointKind {
        let angle = self.turn_to(next);
        let length = |p: &ChainPiece| p.length().unwrap_or(f64::INFINITY);
        let shorter = smaller_exact(
            length(self),
            length(next),
            "lengths of two pieces, the shorter of which is the lever; a tie changes nothing",
        );
        // An angle lies in [0, π]; within the tolerance at either end the pieces run on, or back.
        let near = |angle: f64| match classify(angle * shorter, tol) {
            Comparison::Less | Comparison::Within => true,
            Comparison::Greater => false,
        };
        if near(angle) {
            JointKind::Tangent
        } else if near(PI - angle) {
            JointKind::Reversal
        } else {
            JointKind::Corner
        }
    }

    /// The angle in radians by which the direction of travel turns where `next` begins: 0 where the chain runs straight
    /// on, π where it runs back.
    ///
    /// # Preconditions
    /// `next` begins where this piece ends; both have a tangent there.
    ///
    /// # Cost
    /// Two derivatives.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line along x, then one along y: a right angle.
    /// let along = |from: Vec3, d: Vec3| ChainPiece::new(Curve::Line(Line::new(from, d)), 0.0, 1.0, false);
    /// let turn = along(Vec3::ZERO, Vec3::X).turn_to(&along(Vec3::X, Vec3::Y));
    /// assert!((turn - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    /// ```
    pub fn turn_to(&self, next: &ChainPiece) -> f64 {
        self.tangent_at(self.end_parameter())
            .angle(next.tangent_at(next.start_parameter()))
    }

    /// The same piece under the similarity `t`: the image of the curve ([`CurveEval::similar`]), the range times its
    /// parameter factor, the direction kept. Empty where the curve has no image.
    pub fn similar(&self, t: &Transform) -> Option<ChainPiece> {
        let k = self.curve.parameter_factor(t);
        Some(ChainPiece {
            curve: self.curve.similar(t)?,
            t0: self.t0 * k,
            t1: self.t1 * k,
            ..self.clone()
        })
    }
}

/// Where a piece lies in the parameter of its chain and how its curve runs over it (see the module).
///
/// Invariant: `width` > 0, `ratio` > 0; `identity` only for the one piece of a chain that runs along its curve, whose
/// `from` is then t0 and `width` the width of its range. Established by [`CurveChain::new`].
#[derive(Clone, Copy, Debug, PartialEq)]
struct PieceMap {
    /// The parameter of the chain where the piece begins.
    from: f64,
    /// The width of its range in the parameter of the chain.
    width: f64,
    /// The ratio ρ of the rational linear map; 1 for an affine one.
    ratio: f64,
    /// The parameter of the chain is that of the curve.
    identity: bool,
}

/// Pieces of curves joined end to end, and the chain as one curve with its own parameter (see the module).
///
/// Invariant: at least one piece; each piece begins where the one before it ends, and for a closed chain the first
/// where the last ends, within the tolerance of whoever made it; a closed chain of one piece is a whole periodic curve;
/// every piece is regular at its ends; `maps` has one entry per piece, each beginning where the one before ends.
/// Established by [`CurveChain::new`] (the maps) and its caller (the rest).
///
/// # Cost
/// The pieces and 32 bytes per piece.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveChain {
    pieces: Vec<ChainPiece>,
    closed: bool,
    maps: Vec<PieceMap>,
}

impl CurveChain {
    /// The chain of `pieces`, in their order, and closed if `closed`, with its parameter (see the module).
    ///
    /// # Parameters
    /// - `pieces`: the pieces in the direction of travel.
    /// - `closed`: the last piece ends where the first begins.
    ///
    /// # Preconditions
    /// The invariant of [`CurveChain`] for the pieces.
    ///
    /// # Cost
    /// The derivative of every piece at both ends.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame, Line};
    /// use pm_numerics::Vec3;
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// // A line of length 2 and a quarter of a circle of radius 3 tangent to it: the parameter is the arc length.
    /// let line = Curve::Line(Line::new(Vec3::new(-2.0, 0.0, 0.0), Vec3::X));
    /// let frame = Frame::new(Vec3::new(0.0, 3.0, 0.0), Vec3::Z, -Vec3::Y).expect("a frame");
    /// let arc = Curve::Circle(Circle::new(frame, 3.0));
    /// let chain = CurveChain::new(
    ///     vec![ChainPiece::new(line, 0.0, 2.0, false), ChainPiece::new(arc, 0.0, FRAC_PI_2, false)],
    ///     false,
    /// );
    /// let (start, end) = chain.range();
    /// assert!((end - start - (2.0 + 3.0 * FRAC_PI_2)).abs() < 1e-12);
    /// ```
    pub fn new(pieces: Vec<ChainPiece>, closed: bool) -> CurveChain {
        assert!(!pieces.is_empty(), "a chain has at least one piece");
        let n = pieces.len();
        let looped = closed && n > 1;
        let mut from = pieces[0].start_parameter();
        let mut maps = Vec::with_capacity(n);
        for (i, piece) in pieces.iter().enumerate() {
            let span = piece.t1 - piece.t0;
            let speed = |t: f64| {
                let s = piece.curve.derivative(t).length();
                assert!(
                    compare_exact(s, 0.0, "a length, whose sign is the precondition checked") == Ordering::Greater,
                    "a piece of a chain is regular at its ends"
                );
                s
            };
            let (before, after) = (looped || i > 0, looped || i + 1 < n);
            let (c0, c1) = (speed(piece.start_parameter()), speed(piece.end_parameter()));
            // A line and a circle run at one speed by their definition: their map is affine exactly, not by the ratio
            // of two speeds that rounding may set a little apart.
            let constant = matches!(piece.curve, Curve::Line(_) | Curve::Circle(_));
            let (width, ratio) = match (before, after) {
                (true, true) if constant => (span * c0, 1.0),
                (true, true) => (span * sqrt(c0 * c1), sqrt(c0 / c1)),
                (false, true) => (span * c1, 1.0),
                (true, false) => (span * c0, 1.0),
                (false, false) => (span, 1.0),
            };
            maps.push(PieceMap {
                from,
                width,
                ratio,
                identity: !before && !after && !piece.reversed,
            });
            from += width;
        }
        CurveChain { pieces, closed, maps }
    }

    /// The chain of the one piece of `curve` over [`t0`, `t1`] along its parameter, which is then the parameter of the
    /// chain.
    ///
    /// # Preconditions
    /// t0 < t1, both finite; the curve is regular at both.
    pub fn single(curve: Curve, t0: f64, t1: f64) -> CurveChain {
        CurveChain::new(vec![ChainPiece::new(curve, t0, t1, false)], false)
    }

    /// The pieces in the direction of travel.
    pub fn pieces(&self) -> &[ChainPiece] {
        &self.pieces
    }

    /// True if the last piece ends where the first begins.
    pub fn is_closed(&self) -> bool {
        self.closed
    }

    /// The curve of a chain of one piece whose parameter maps affinely to that of its curve: the chain along its curve,
    /// or a piece alone whose map has the ratio 1 (a line, an arc, any piece with a joint
    /// at one end only); empty for a chain of several pieces or a rational map. Its parameter is then
    /// [`CurveChain::piece_parameter`], affine in that of the chain.
    ///
    /// # Cost
    /// O(1).
    pub fn affine_curve(&self) -> Option<&Curve> {
        let m = &self.maps[0];
        let affine = m.identity
            || compare_exact(m.ratio, 1.0, "the ratio of a map, exactly 1 where it is affine") == Ordering::Equal;
        (self.pieces.len() == 1 && affine).then(|| &self.pieces[0].curve)
    }

    /// The range of the parameter of the chain, from the start of its first piece to the end of its last.
    pub fn range(&self) -> (f64, f64) {
        let last = self.maps[self.maps.len() - 1];
        (self.maps[0].from, last.from + last.width)
    }

    /// The parameters of the chain at its joints, where one piece ends and the next begins, ascending: the start of
    /// every piece but the first, and for a closed chain of several pieces also the start of the first, its joint with
    /// the last. At a joint the chain is C1 where its pieces join tangentially (see the module), but its curvature may
    /// jump, e.g. from a line into an arc.
    ///
    /// # Cost
    /// One allocation, a number per joint.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // Two lines of length 2 and 3 end to end: one joint, 2 along the chain.
    /// let piece = |from: Vec3, length: f64| {
    ///     ChainPiece::new(Curve::Line(Line::new(from, Vec3::X)), 0.0, length, false)
    /// };
    /// let chain = CurveChain::new(vec![piece(Vec3::ZERO, 2.0), piece(Vec3::new(2.0, 0.0, 0.0), 3.0)], false);
    /// assert_eq!(chain.joints(), vec![2.0]);
    /// ```
    pub fn joints(&self) -> Vec<f64> {
        let looped = self.closed && self.pieces.len() > 1;
        let first = if looped { 0 } else { 1 };
        self.maps[first..].iter().map(|m| m.from).collect()
    }

    /// The piece `piece` alone as a chain with the parameter of this one: over the range of the piece the same points
    /// at the same parameters, beyond it the curve of the piece and its map continued instead of the pieces beside it.
    /// For whatever must be C2 in the parameter of the chain where it follows one piece: at a joint the chain may be C1
    /// only, the piece alone is as smooth as its curve and its map. Open, also where the chain is closed.
    ///
    /// # Preconditions
    /// `piece` is below the number of pieces.
    ///
    /// # Cost
    /// A clone of the piece.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // A line along x of length 2, then one along y: the second alone goes on along y before its start.
    /// let first = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 2.0, false);
    /// let second = ChainPiece::new(Curve::Line(Line::new(Vec3::new(2.0, 0.0, 0.0), Vec3::Y)), 0.0, 3.0, false);
    /// let chain = CurveChain::new(vec![first, second], false);
    /// let alone = chain.piece_alone(1);
    /// assert!(alone.eval(3.0).dist(chain.eval(3.0)) < 1e-15);
    /// assert!(alone.eval(1.0).dist(Vec3::new(2.0, -1.0, 0.0)) < 1e-15);
    /// ```
    pub fn piece_alone(&self, piece: usize) -> CurveChain {
        assert!(
            piece < self.pieces.len(),
            "piece {piece} of a chain of {} pieces",
            self.pieces.len()
        );
        CurveChain {
            pieces: vec![self.pieces[piece].clone()],
            closed: false,
            maps: vec![self.maps[piece]],
        }
    }

    /// The range of the parameter over which the chain is defined, where the map of the piece it evaluates there has
    /// no pole. Unbounded for every chain of [`CurveChain::new`]: a closed one repeats, and the first and the last
    /// piece of an open one, which it continues beyond its ends, have affine maps. Bounded on a side where a piece
    /// alone ([`CurveChain::piece_alone`]) has a rational map: D = ρ + (1 − ρ) σ vanishes at σ = −ρ / (1 − ρ), before
    /// its start for ρ < 1 and beyond its end for ρ > 1, and the range ends there, open.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// let line = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 2.0, false);
    /// assert_eq!(CurveChain::new(vec![line], false).regular_range(), (f64::NEG_INFINITY, f64::INFINITY));
    /// ```
    pub fn regular_range(&self) -> (f64, f64) {
        if self.closed {
            return (f64::NEG_INFINITY, f64::INFINITY);
        }
        let pole = |m: &PieceMap| m.from + m.width * (-m.ratio / (1.0 - m.ratio));
        let side = |m: &PieceMap| {
            if m.identity {
                Ordering::Equal
            } else {
                compare_exact(m.ratio, 1.0, "the ratio of a map, exactly 1 where it is affine")
            }
        };
        let (first, last) = (&self.maps[0], &self.maps[self.maps.len() - 1]);
        let lo = match side(first) {
            Ordering::Less => pole(first),
            Ordering::Equal | Ordering::Greater => f64::NEG_INFINITY,
        };
        let hi = match side(last) {
            Ordering::Greater => pole(last),
            Ordering::Equal | Ordering::Less => f64::INFINITY,
        };
        (lo, hi)
    }

    /// The period of the parameter of a closed chain: the width of its range; empty for an open chain.
    pub fn period(&self) -> Option<f64> {
        self.closed.then(|| {
            let (start, end) = self.range();
            end - start
        })
    }

    /// The first joint where the pieces do not join tangentially ([`CurveChain::joint`] is no
    /// [`JointKind::Tangent`]). Joint j lies at the start of piece j, between it and the piece before; joint 0 only in
    /// a closed chain of several pieces, where the joints are visited from joint 1 on, as the pieces follow each other.
    ///
    /// # Parameters
    /// - `tol`: the tolerance of the chain, e.g. the linear resolution for a chain of entities of a sketch.
    ///
    /// # Returns
    /// The index of the joint; empty for a chain without a corner.
    ///
    /// # Cost
    /// Per joint two derivatives and the lengths of two pieces.
    pub fn corner(&self, tol: f64) -> Option<usize> {
        let n = self.pieces.len();
        let joints = if self.closed && n > 1 { n } else { n - 1 };
        (1..=joints)
            .map(|j| j % n)
            .find(|&j| self.joint(j, tol) != JointKind::Tangent)
    }

    /// How the pieces meet at joint `joint`, between the piece before it and piece `joint`
    /// ([`ChainPiece::joint_with`]).
    ///
    /// # Parameters
    /// - `joint`: the joint, 1 to pieces − 1 in an open chain, 0 to pieces − 1 in a closed chain of several pieces.
    /// - `tol`: the tolerance of the chain, e.g. the linear resolution for a chain of entities of a sketch.
    ///
    /// # Preconditions
    /// The joint lies between two pieces.
    ///
    /// # Cost
    /// Two derivatives and the lengths of two pieces.
    pub fn joint(&self, joint: usize, tol: f64) -> JointKind {
        let n = self.pieces.len();
        assert!(
            joint < n && (joint > 0 || (self.closed && n > 1)),
            "joint {joint} of a chain of {n} pieces lies between two of them"
        );
        self.pieces[(joint + n - 1) % n].joint_with(&self.pieces[joint], tol)
    }

    /// By how much the curvature changes at a joint, in 1/mm: the length Δ of the difference between the second
    /// derivatives of the pieces on both sides of it (the curvature vectors, at the speed 1 of the chain there). A line
    /// into an arc of radius r has 1 / r, two arcs of one circle have none. At a joint where the pieces do not join
    /// tangentially ([`CurveChain::corner`]) the value means nothing.
    ///
    /// # Preconditions
    /// A joint between two pieces: `joint` below the number of pieces, and 0 only in a closed chain of several.
    ///
    /// # Cost
    /// Two second derivatives.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    /// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame, Line};
    /// use pm_numerics::Vec3;
    ///
    /// let line = ChainPiece::new(Curve::Line(Line::new(Vec3::new(-5.0, 0.0, 0.0), Vec3::X)), 0.0, 5.0, false);
    /// let frame = Frame::new(Vec3::new(0.0, 4.0, 0.0), Vec3::Z, -Vec3::Y).expect("not parallel");
    /// let arc = ChainPiece::new(Curve::Circle(Circle::new(frame, 4.0)), 0.0, PI, false);
    /// let chain = CurveChain::new(vec![line, arc], false);
    /// assert!((chain.curvature_jump(1) - 0.25).abs() < 1e-12);
    /// ```
    pub fn curvature_jump(&self, joint: usize) -> f64 {
        let n = self.pieces.len();
        assert!(
            joint < n && (joint > 0 || (self.closed && n > 1)),
            "joint {joint} of a chain of {n} pieces lies between two of them"
        );
        let before = (joint + n - 1) % n;
        let end = self.maps[before].from + self.maps[before].width;
        let left = self.piece_derivatives(before, end, 2).at(2);
        let right = self.piece_derivatives(joint, self.maps[joint].from, 2).at(2);
        left.dist(right)
    }

    /// The parameters of the chain at the joints where its curvature jumps, ascending: it changes there by a Δ
    /// ([`CurveChain::curvature_jump`]) with Δ · ℓ² / 2 above `tol`, ℓ the length of the shorter piece, the distance by
    /// which a curve that kept the curvature of one side would leave the other over that piece. A line into an arc
    /// jumps, two arcs of one circle do not. A joint where the pieces do not join tangentially
    /// ([`CurveChain::corner`]) is no concern of this question.
    ///
    /// # Parameters
    /// - `tol`: the tolerance of the chain, e.g. the linear resolution for a chain of entities of a sketch.
    ///
    /// # Cost
    /// Per joint two second derivatives and the lengths of two pieces.
    pub fn curvature_jumps(&self, tol: f64) -> Vec<f64> {
        let n = self.pieces.len();
        let joints = if self.closed && n > 1 { n } else { n - 1 };
        let mut jumps: Vec<f64> = (1..=joints)
            .map(|j| j % n)
            .filter(|&j| {
                let length = |p: &ChainPiece| p.length().unwrap_or(f64::INFINITY);
                let shorter = smaller_exact(
                    length(&self.pieces[(j + n - 1) % n]),
                    length(&self.pieces[j]),
                    "lengths of two pieces, the shorter of which is the lever; a tie changes nothing",
                );
                // A length is not negative; within the tolerance the curvature goes on across the joint.
                match classify(self.curvature_jump(j) * shorter * shorter / 2.0, tol) {
                    Comparison::Less | Comparison::Within => false,
                    Comparison::Greater => true,
                }
            })
            .map(|j| self.maps[j].from)
            .collect();
        jumps.sort_by(|a, b| compare_exact(*a, *b, "parameters of joints, apart, sorted"));
        jumps
    }

    /// The arc length of the chain, the sum of those of its pieces.
    ///
    /// # Errors
    /// Those of [`CurveEval::length`] for a piece.
    ///
    /// # Cost
    /// The length of every piece.
    pub fn length(&self) -> Result<f64, SolveError> {
        self.pieces.iter().map(ChainPiece::length).sum()
    }

    /// The same chain run the other way: the pieces in the opposite order, each reversed.
    ///
    /// # Cost
    /// O(pieces), a clone of every curve.
    pub fn reversed(&self) -> CurveChain {
        let pieces = self
            .pieces
            .iter()
            .rev()
            .map(|p| ChainPiece {
                reversed: !p.reversed,
                ..p.clone()
            })
            .collect();
        CurveChain::new(pieces, self.closed)
    }

    /// The closed chain begun at the start of its piece `piece`: the pieces turned round so that it is the first.
    ///
    /// # Preconditions
    /// The chain is closed, `piece` is below the number of its pieces.
    ///
    /// # Cost
    /// O(pieces), a clone of every curve.
    pub fn starting_at(&self, piece: usize) -> CurveChain {
        assert!(
            self.closed && piece < self.pieces.len(),
            "a closed chain of {} pieces starts at one of them, got {piece}",
            self.pieces.len()
        );
        let mut pieces = self.pieces.clone();
        pieces.rotate_left(piece);
        CurveChain::new(pieces, true)
    }

    /// The closed chain cut open: the same way from the parameter `t` of the curve of the piece `piece` once around to
    /// the same point, or from the start of the chain for None. Returns the open chain and, per piece, the piece of this
    /// chain it comes from: a piece cut at `t` gives its part after `t` first and its part before `t` last, a `t` at an
    /// end of a piece (the same parameter) cuts between two pieces, and a lone closed piece stays one piece, whose
    /// range starts at `t` and may run beyond that of its curve.
    ///
    /// # Preconditions
    /// The chain is closed; `piece` is below the number of pieces; `t` lies in the range of the piece; a lone piece is
    /// a curve periodic in its parameter (a circle or an ellipse).
    ///
    /// # Cost
    /// O(pieces), a clone of every curve.
    pub fn opened(&self, at: Option<(usize, f64)>) -> (CurveChain, Vec<usize>) {
        assert!(self.closed, "only a closed chain is cut open");
        let n = self.pieces.len();
        let mut pieces = Vec::with_capacity(n + 1);
        let mut origin = Vec::with_capacity(n + 1);
        match at {
            None => {
                pieces.extend_from_slice(&self.pieces);
                origin.extend(0..n);
            }
            Some((k, t)) if n == 1 => {
                assert!(k == 0, "a chain of one piece is cut in piece 0, got {k}");
                pieces.push(self.pieces[0].around_from(t));
                origin.push(0);
            }
            Some((k, t)) => {
                assert!(k < n, "a chain of {n} pieces is cut in one of them, got {k}");
                let cut = &self.pieces[k];
                let first = if same_parameter(t, cut.start_parameter()) {
                    Some(k)
                } else if same_parameter(t, cut.end_parameter()) {
                    Some((k + 1) % n)
                } else {
                    None
                };
                if let Some(first) = first {
                    for i in 0..n {
                        pieces.push(self.pieces[(first + i) % n].clone());
                        origin.push((first + i) % n);
                    }
                } else {
                    let (before, after) = cut.split_at(t);
                    pieces.push(after);
                    origin.push(k);
                    for i in 1..n {
                        pieces.push(self.pieces[(k + i) % n].clone());
                        origin.push((k + i) % n);
                    }
                    pieces.push(before);
                    origin.push(k);
                }
            }
        }
        (CurveChain::new(pieces, false), origin)
    }

    /// The factor by which the image under the similarity `t` multiplies the parameter of the chain
    /// ([`CurveChain::similar`]): the only piece of a chain keeps the parameter of its curve, so its factor; every other
    /// chain runs at the speed 1 at its joints, so its parameter is a length and grows with the length factor of `t`.
    ///
    /// # Cost
    /// O(1).
    pub fn parameter_factor(&self, t: &Transform) -> f64 {
        match (self.pieces.as_slice(), self.maps.as_slice()) {
            ([piece], [map]) if map.identity => piece.curve.parameter_factor(t),
            _ => t.length_factor(),
        }
    }

    /// The same chain under the similarity `t`: the image of every piece ([`ChainPiece::similar`]), and the maps onto
    /// the parameter of the chain multiplied by its factor ([`CurveChain::parameter_factor`]): every speed grows with
    /// the length factor, so a width grows with it for the speed 1 at the joints to stay, and the ratio of the speeds
    /// at the ends of a piece stays. A rigid motion keeps the parameter. Empty where a curve has no image.
    pub fn similar(&self, t: &Transform) -> Option<CurveChain> {
        let k = self.parameter_factor(t);
        Some(CurveChain {
            pieces: self.pieces.iter().map(|p| p.similar(t)).collect::<Option<_>>()?,
            closed: self.closed,
            maps: self
                .maps
                .iter()
                .map(|m| PieceMap {
                    from: m.from * k,
                    width: m.width * k,
                    ..*m
                })
                .collect(),
        })
    }

    /// The part of the chain from the place `from` to the place `to`, going on in the direction of travel without wrapping
    /// round a closed chain: its pieces from the one `from` lies on to the one `to` lies on, the first cut at `from` and
    /// the last at `to`. A place is a piece of the chain and a parameter of its curve in the range of the piece.
    ///
    /// # Parameters
    /// - `from`: where the part begins.
    /// - `to`: where it ends.
    ///
    /// # Returns
    /// The part as an open chain; empty if `to` lies before `from` in the direction of travel, or the two places
    /// coincide (within the parameter resolution on one piece, or the end of a piece and the start of the next).
    ///
    /// # Preconditions
    /// Both pieces are pieces of the chain and both parameters lie in the ranges of their pieces.
    ///
    /// # Cost
    /// O(pieces), a clone of every curve of the part.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Line};
    /// use pm_numerics::Vec3;
    ///
    /// // Two lines of length 2 and 3 end to end: the part from 1 on the first to 1 on the second has length 1 + 1.
    /// let piece = |from: Vec3, direction: Vec3, length: f64| {
    ///     ChainPiece::new(Curve::Line(Line::new(from, direction)), 0.0, length, false)
    /// };
    /// let chain = CurveChain::new(
    ///     vec![piece(Vec3::ZERO, Vec3::X, 2.0), piece(Vec3::new(2.0, 0.0, 0.0), Vec3::Y, 3.0)],
    ///     false,
    /// );
    /// let part = chain.portion((0, 1.0), (1, 1.0)).expect("the second place is after the first");
    /// assert!((part.length().expect("a length") - 2.0).abs() < 1e-12);
    /// assert!(chain.portion((1, 1.0), (0, 1.0)).is_none());
    /// ```
    pub fn portion(&self, from: (usize, f64), to: (usize, f64)) -> Option<CurveChain> {
        let n = self.pieces.len();
        assert!(
            from.0 < n && to.0 < n,
            "a place lies on a piece of the chain of {n} pieces"
        );
        // How far along its piece, in the direction of travel, a parameter of the curve lies.
        let along = |piece: usize, t: f64| {
            let p = &self.pieces[piece];
            if p.reversed { p.t1 - t } else { t - p.t0 }
        };
        let (a, b) = (along(from.0, from.1), along(to.0, to.1));
        if from.0 > to.0 || (from.0 == to.0 && compare_parameters(a, b) != Comparison::Less) {
            return None;
        }
        let mut pieces = Vec::new();
        for (i, p) in self.pieces.iter().enumerate().take(to.0 + 1).skip(from.0) {
            let start = if i == from.0 { from.1 } else { p.start_parameter() };
            let end = if i == to.0 { to.1 } else { p.end_parameter() };
            let (lo, hi) = if p.reversed { (end, start) } else { (start, end) };
            if !is_sliver(lo, hi) {
                pieces.push(ChainPiece::new(p.curve.clone(), lo, hi, p.reversed));
            }
        }
        (!pieces.is_empty()).then(|| CurveChain::new(pieces, false))
    }

    /// The same chain under the rigid motion `t`, the parameter kept: [`CurveChain::similar`] with the factor 1, which
    /// every chain has.
    ///
    /// # Preconditions
    /// `t` is a rigid motion, a reflection allowed.
    pub fn transformed(&self, t: &Transform) -> CurveChain {
        crate::frame::assert_rigid(t);
        self.similar(t)
            .expect("a rigid motion keeps every parametrization, so every chain has its image")
    }

    /// The piece at the parameter `s` of the chain and the parameter of its curve there. An open chain goes on beyond
    /// its ends along its first and its last piece; a closed chain repeats with its period. At a joint the piece that
    /// begins there.
    ///
    /// # Cost
    /// O(log pieces).
    pub fn piece_parameter(&self, s: f64) -> (usize, f64) {
        let (i, s) = self.located(s);
        (i, self.curve_parameter(i, s))
    }

    /// The parameter of the chain where the curve of the piece `piece` is at its parameter `t`, the inverse of
    /// [`CurveChain::piece_parameter`]; for a closed chain the one in the range of the chain.
    ///
    /// # Preconditions
    /// `piece` is below the number of pieces; `t` lies in the range of the piece, or beyond it only at an open end of
    /// the chain.
    ///
    /// # Cost
    /// O(1).
    pub fn chain_parameter(&self, piece: usize, t: f64) -> f64 {
        let (p, m) = (&self.pieces[piece], self.maps[piece]);
        if m.identity {
            return t;
        }
        let tau = (t - p.start_parameter()) / (p.end_parameter() - p.start_parameter());
        let sigma = m.ratio * tau / (1.0 - (1.0 - m.ratio) * tau);
        m.from + m.width * sigma
    }

    /// The point of the chain at its parameter `s`.
    pub fn eval(&self, s: f64) -> Vec3 {
        let (i, t) = self.piece_parameter(s);
        self.pieces[i].curve.eval(t)
    }

    /// The point of the chain at its parameter `s` and its derivatives up to `order`, those of the curve of the piece
    /// there composed with its map by the rule of Faà di Bruno ([`pm_numerics::composed`]). At a joint those of the piece that begins
    /// there; the first derivative is the same from both sides where the pieces join tangentially.
    ///
    /// # Preconditions
    /// `order` ≤ [`MAX_DERIVATIVE_ORDER`].
    ///
    /// # Cost
    /// One evaluation of the derivatives of a curve, O(log pieces) to find it.
    pub fn derivatives(&self, s: f64, order: usize) -> CurveDerivatives {
        let (i, s) = self.located(s);
        self.piece_derivatives(i, s, order)
    }

    /// The chain and its derivatives through order N − 1, using the same piece at a joint as
    /// [`CurveChain::derivatives`]. Empty if the piece lacks the fourth derivative requested.
    ///
    /// # Preconditions
    /// `s` lies in the domain and 1 ≤ N ≤ [`crate::derivatives::NEXT_DERIVATIVE_ORDER`] + 1.
    pub(crate) fn jet<const N: usize>(&self, s: f64) -> Option<[Vec3; N]> {
        let (i, s) = self.located(s);
        let map = self.map_jet(i, s, N - 1);
        self.pieces[i].curve.composed_jet(map, N - 1)
    }

    /// The point of piece `i` at the parameter `s` of the chain and its derivatives up to `order`, its curve composed
    /// with its map, also beyond its range.
    fn piece_derivatives(&self, i: usize, s: f64, order: usize) -> CurveDerivatives {
        let inner = self.map_jet::<JET>(i, s, order);
        let along = self.pieces[i]
            .curve
            .composed_jet(inner, order)
            .expect("every curve has derivatives through the third order");
        let mut d = CurveDerivatives::new(order);
        for (k, &value) in along.iter().enumerate().take(order + 1) {
            d.set(k, value);
        }
        d
    }

    /// A box that surely contains the chain over [s0, s1]: the union of the boxes of the curves of its pieces over the
    /// parts of their ranges that the range covers.
    ///
    /// # Preconditions
    /// s0 ≤ s1, both finite.
    ///
    /// # Cost
    /// A box of a curve per piece the range covers.
    pub fn bounding_box(&self, s0: f64, s1: f64) -> Box3 {
        self.parts(s0, s1).into_iter().fold(Box3::empty(), |b, part| {
            let (t0, t1) = self.curve_range(part);
            b.union(&self.pieces[part.piece].curve.bounding_box(t0, t1))
        })
    }

    /// A box that surely contains the derivative of the chain over [s0, s1]: per piece the box of the derivative of its
    /// curve over the part of its range times the range of the slope of its map there, which is monotone (the
    /// denominator of the map is linear), so that the slopes at the two ends bound it.
    ///
    /// # Preconditions
    /// s0 ≤ s1, both finite.
    ///
    /// # Cost
    /// A derivative box of a curve per piece the range covers.
    pub fn derivative_box(&self, s0: f64, s1: f64) -> Box3 {
        self.parts(s0, s1).into_iter().fold(Box3::empty(), |b, part| {
            let (t0, t1) = self.curve_range(part);
            let d = self.pieces[part.piece].curve.derivative_box(t0, t1);
            let slope = |s: f64| self.map_jet::<JET>(part.piece, s, 1)[1];
            let rate = Range::spanning(slope(part.lo), slope(part.hi));
            let scaled = |lo: f64, hi: f64| Range::new(lo, hi).times(rate);
            let (x, y, z) = (
                scaled(d.min.x, d.max.x),
                scaled(d.min.y, d.max.y),
                scaled(d.min.z, d.max.z),
            );
            b.union(&Box3::new(
                Vec3::new(x.lo(), y.lo(), z.lo()),
                Vec3::new(x.hi(), y.hi(), z.hi()),
            ))
        })
    }

    /// Bounds of the derivatives of the chain by its parameter over [s0, s1], |C⁽ᵏ⁾| for k = 1 … 4 (entry k − 1), as
    /// [`CurveEval::derivative_bounds_to_fourth`] gives them for a curve: those of the curve of the piece over the part
    /// of its range composed with the bounds of its map by the rule of Faà di Bruno ([`composed_bounds`]), rounded up.
    /// The map is rational linear, t⁽ᵏ⁾ = cₖ / Dᵏ⁺¹ with D linear in s and without a zero in the range of the chain
    /// where the map is regular, so |t⁽ᵏ⁾| is largest at an end of the part. Empty where the range holds a joint with more than a
    /// sliver on both sides ([`is_sliver`]), at which the second derivative may jump (the curvature of a line into an
    /// arc), and where the curve has no bounds.
    ///
    /// The bounds of the higher derivatives of a guided loft, whose guides are chains
    /// ([`crate::GuidedLoftSurface`]).
    ///
    /// # Parameters
    /// - `s0`: the start of the range.
    /// - `s1`: its end.
    ///
    /// # Returns
    /// The four bounds, conservative; ∞ in the fourth where that of the curve is.
    ///
    /// # Preconditions
    /// s0 ≤ s1, both finite; the range lies where the maps are regular ([`CurveChain::regular_range`]).
    ///
    /// # Cost
    /// The parts of the range, the bounds of one curve and the derivatives of its map at two places.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Circle, Curve, CurveChain, Frame, Line};
    /// use pm_numerics::Vec3;
    /// use std::f64::consts::FRAC_PI_2;
    ///
    /// // A line of length 2 and a quarter of a circle of radius 3 tangent to it, by the arc length: the line has no
    /// // curvature, the arc 1/3; a range across the joint has no bounds.
    /// let line = Curve::Line(Line::new(Vec3::new(-2.0, 0.0, 0.0), Vec3::X));
    /// let frame = Frame::new(Vec3::new(0.0, 3.0, 0.0), Vec3::Z, -Vec3::Y).expect("a frame");
    /// let arc = Curve::Circle(Circle::new(frame, 3.0));
    /// let chain = CurveChain::new(
    ///     vec![ChainPiece::new(line, 0.0, 2.0, false), ChainPiece::new(arc, 0.0, FRAC_PI_2, false)],
    ///     false,
    /// );
    /// assert_eq!(chain.derivative_bounds_to_fourth(0.5, 1.5).expect("bounds")[1].value(), 0.0);
    /// let bend = chain.derivative_bounds_to_fourth(2.5, 3.5).expect("bounds")[1].value();
    /// assert!((bend - 1.0 / 3.0).abs() < 1e-12);
    /// assert!(chain.derivative_bounds_to_fourth(1.5, 2.5).is_none());
    /// ```
    pub fn derivative_bounds_to_fourth(&self, s0: f64, s1: f64) -> Option<[UpperBound; 4]> {
        let part = self.bounded_part(s0, s1)?;
        let (t0, t1) = self.curve_range(part);
        let curve = self.pieces[part.piece].curve.derivative_bounds_to_fourth(t0, t1)?;
        let inner = self.map_ranges(part).map(|d| UpperBound::new(d.largest_magnitude()));
        Some(composed_bounds(curve, inner))
    }

    /// Enclose the point and signed derivatives through order four on
    /// one smooth piece. Compose the Curve enclosures with the ranges
    /// of the fractional linear parameter map, including its orientation.
    /// Empty across a joint or without fourth order enclosures.
    ///
    /// # Preconditions
    /// The finite interval [s0, s1] is ordered and in the domain.
    ///
    /// # Cost
    /// One bounding box and derivative enclosure of the active Curve,
    /// plus the search for the piece and a fixed size composition.
    pub(crate) fn enclosed_jet(&self, s0: f64, s1: f64) -> Option<Jet3<Range, { NEXT_DERIVATIVE_ORDER + 1 }>> {
        let part = self.bounded_part(s0, s1)?;
        let (a, b) = self.curve_range(part);
        let curve = &self.pieces[part.piece].curve;
        let [first, second, third, fourth, _] = curve.derivative_enclosures(a, b)?;
        let position = ranges3(&curve.bounding_box(a, b));
        let outer = Jet3::of_ranges([position, first, second, third, fourth]);
        let [d1, d2, d3, d4] = self.map_ranges(part);
        Some(outer.composed(Jet::new([Range::new(a, b), d1, d2, d3, d4])))
    }

    /// True where the searches take the chain over [s0, s1] by Taylor pieces, as they take its curve there
    /// ([`Curve::has_taylor_pieces`]): the curve of the piece whose bounds [`CurveChain::derivative_bounds_to_fourth`]
    /// gives over the range. True where the range holds a joint with more than a sliver on both sides, over which the
    /// chain has no bounds anyway. For the surfaces built on chains, which build their Taylor patches from those bounds
    /// ([`crate::GuidedLoftSurface`]).
    ///
    /// # Preconditions
    /// s0 ≤ s1, both finite.
    ///
    /// # Cost
    /// O(pieces) where no piece is a curve on a surface (a curve with its own bounds takes Taylor pieces always,
    /// [`Curve::has_own_derivative_bounds`]); otherwise the parts of the range (one allocation) and the property of the
    /// curve of the part.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, Cylinder, Frame, Line, Line2, PCurve, Surface, SurfaceCurve};
    /// use pm_numerics::{Vec2, Vec3};
    /// use std::sync::Arc;
    ///
    /// // A line of length 2, then a helix on a cylinder: Taylor pieces along the line, none along the helix.
    /// let frame = Frame::new(Vec3::new(2.0, -2.0, 0.0), Vec3::Z, Vec3::Y).expect("a frame");
    /// let pcurve = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
    /// let helix = SurfaceCurve::new(Surface::Cylinder(Cylinder::new(frame, 2.0)), pcurve);
    /// let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    /// let chain = CurveChain::new(
    ///     vec![
    ///         ChainPiece::new(line, 0.0, 2.0, false),
    ///         ChainPiece::new(Curve::Surface(Arc::new(helix)), 0.0, 1.0, false),
    ///     ],
    ///     false,
    /// );
    /// assert!(chain.has_taylor_pieces(0.5, 1.5));
    /// assert!(!chain.has_taylor_pieces(2.2, 2.8));
    /// ```
    pub fn has_taylor_pieces(&self, s0: f64, s1: f64) -> bool {
        if self.pieces.iter().all(|p| p.curve.has_own_derivative_bounds()) {
            return true;
        }
        self.bounded_part(s0, s1).is_none_or(|part| {
            let (t0, t1) = self.curve_range(part);
            self.pieces[part.piece].curve.has_taylor_pieces(t0, t1)
        })
    }

    /// The part of [s0, s1] whose curve bounds the derivatives of the chain over the range: the one part wider than a
    /// sliver, or the first where none is; empty where two are. A sliver beyond a joint is no part of its own
    /// ([`is_sliver`]): an end of the range that a rounding puts past a joint (the end of a piece of a surface split at
    /// the joint, mapped back to the chain) lies at the joint.
    fn bounded_part(&self, s0: f64, s1: f64) -> Option<Part> {
        let parts = self.parts(s0, s1);
        let wide = |p: &&Part| !is_sliver(p.lo, p.hi);
        let mut inside = parts.iter().filter(wide);
        match (inside.next(), inside.next()) {
            (Some(part), None) => Some(*part),
            (Some(_), Some(_)) => None,
            (None, _) => Some(parts[0]),
        }
    }

    /// Signed derivatives of the map through fourth order. Every
    /// derivative is a constant divided by a power of the positive
    /// affine denominator, so its range is the hull of its end values.
    fn map_ranges(&self, part: Part) -> [Range; NEXT_DERIVATIVE_ORDER] {
        let (p, m) = (&self.pieces[part.piece], self.maps[part.piece]);
        let point = Range::point;
        if m.identity {
            return [1.0, 0.0, 0.0, 0.0].map(point);
        }
        let (start, end) = (p.start_parameter(), p.end_parameter());
        let rho = point(m.ratio);
        let rest = point(1.0).minus(rho);
        let h = point(1.0).over(point(m.width));
        let at = |s| -> [Range; NEXT_DERIVATIVE_ORDER] {
            let sigma = point(s).minus(point(m.from)).over(point(m.width));
            let d = rho.plus(rest.times(sigma));
            let mut value = point(end).minus(point(start)).times(rho).times(h).over(d.times(d));
            std::array::from_fn(|k| {
                let current = value;
                value = value.scaled(-((k + 2) as f64)).times(rest).times(h).over(d);
                current
            })
        };
        let [lo, hi] = [part.lo, part.hi].map(at);
        std::array::from_fn(|k| lo[k].union(hi[k]))
    }

    /// The boundaries of the spans of the chain in [s0, s1], ascending, with s0 and s1 (once for a range of no width):
    /// the joints and the boundaries of the spans of the curves of the pieces, mapped to the parameter of the chain.
    ///
    /// # Preconditions
    /// s0 ≤ s1, both finite.
    ///
    /// # Cost
    /// The spans of the curve of every piece the range covers; two allocations.
    pub fn spans(&self, s0: f64, s1: f64) -> Vec<f64> {
        let mut inner = Vec::new();
        for part in self.parts(s0, s1) {
            // The ends of the part exactly, the inner boundaries of the spans of its curve mapped.
            inner.push(part.offset + part.lo);
            inner.push(part.offset + part.hi);
            let (t0, t1) = self.curve_range(part);
            let spans = self.pieces[part.piece].curve.spans(t0, t1);
            if spans.len() > 2 {
                for &t in &spans[1..spans.len() - 1] {
                    inner.push(part.offset + self.chain_parameter(part.piece, t));
                }
            }
        }
        let inside = |x: &f64| {
            compare_exact(*x, s0, "a boundary of a span against the range asked") == Ordering::Greater
                && compare_exact(*x, s1, "a boundary of a span against the range asked") == Ordering::Less
        };
        inner.retain(inside);
        inner.sort_by(|a, b| compare_exact(*a, *b, "boundaries of spans, sorted"));
        inner.dedup_by(|a, b| compare_exact(*a, *b, "boundaries of spans, one of each") == Ordering::Equal);
        let mut spans = Vec::with_capacity(inner.len() + 2);
        spans.push(s0);
        spans.extend(inner);
        if compare_exact(s0, s1, "the ends of a range as given: of no width they are one") == Ordering::Less {
            spans.push(s1);
        }
        spans
    }

    /// The span of the chain that contains `s`, as [`CurveChain::spans`] divides it: the span of the curve of the piece
    /// there mapped to the parameter of the chain and cut at the joints; ±∞ where it reaches beyond an open end of the
    /// chain over a single span of the curve. On the boundary of two spans the one that begins there.
    ///
    /// # Cost
    /// The span of a curve, O(log pieces) to find it.
    pub fn span_at(&self, s: f64) -> (f64, f64) {
        let (i, local) = self.located(s);
        let offset = s - local;
        let (p, m) = (&self.pieces[i], self.maps[i]);
        let t = self.curve_parameter(i, local);
        let (a, b) = p.curve.span_at(t);
        let n = self.pieces.len();
        let looped = self.closed && n > 1;
        let (open_start, open_end) = (!looped && i == 0, !looped && i + 1 == n);
        // The bounds of the span in the direction of travel, each mapped where it lies in the piece, or at the end of
        // the piece where it lies beyond and the chain goes on there.
        let (before, after) = p.ordered(a, b);
        let lower = if open_start && !before.is_finite() {
            f64::NEG_INFINITY
        } else {
            self.bound_in(i, before, open_start)
        };
        let upper = if open_end && !after.is_finite() {
            f64::INFINITY
        } else {
            self.bound_in(i, after, open_end)
        };
        let lower = if open_start { lower } else { larger(lower, m.from) };
        let upper = if open_end {
            upper
        } else {
            smaller_exact(
                upper,
                m.from + m.width,
                "a bound of a span against the end of its piece; a tie is either",
            )
        };
        (offset + lower, offset + upper)
    }

    /// The piece at the parameter `s` and `s` moved by whole periods into the range of a closed chain.
    fn located(&self, s: f64) -> (usize, f64) {
        let s = match self.period() {
            Some(period) => representative_from(s, self.range().0, period),
            None => s,
        };
        let n = self.maps.len();
        // The pieces whose start lies at or below s, the last of them; the first piece for an s before the chain.
        let i = self.maps[1..]
            .partition_point(|m| {
                compare_exact(
                    m.from,
                    s,
                    "a parameter against the starts of the pieces, at a joint the next",
                ) != Ordering::Greater
            })
            .min(n - 1);
        (i, s)
    }

    /// The parameter of the curve of piece `i` at the parameter `s` of the chain, in the range of the chain.
    fn curve_parameter(&self, i: usize, s: f64) -> f64 {
        self.map_jet::<JET>(i, s, 0)[0]
    }

    /// The parameter of the curve of piece `i` and its derivatives up to `order` with respect to the parameter `s` of
    /// the chain, the places above the order 0: t = t_start + (t_end − t_start) τ(σ) with σ = (s − from) / width and
    /// τ^(k)(σ) = (−1)^(k+1) k! ρ (1 − ρ)^(k−1) / D^(k+1), D = ρ + (1 − ρ) σ. `order` < N.
    fn map_jet<const N: usize>(&self, i: usize, s: f64, order: usize) -> [f64; N] {
        let (p, m) = (&self.pieces[i], self.maps[i]);
        let mut jet = [0.0; N];
        if m.identity {
            jet[0] = s;
            if order > 0 {
                jet[1] = 1.0;
            }
            return jet;
        }
        let (start, end) = (p.start_parameter(), p.end_parameter());
        let sigma = (s - m.from) / m.width;
        let rho = m.ratio;
        let d = rho + (1.0 - rho) * sigma;
        jet[0] = start + (end - start) * (sigma / d);
        let h = 1.0 / m.width;
        // t^(k+1) / t^(k) = −(k + 1) (1 − ρ) h / D, from t′ = (t_end − t_start) ρ h / D².
        let mut value = (end - start) * rho * h / (d * d);
        for (k, place) in jet.iter_mut().enumerate().take(order + 1).skip(1) {
            *place = value;
            value *= -((k + 1) as f64) * (1.0 - rho) * h / d;
        }
        jet
    }

    /// The parameter of the chain of the bound `t` of a span of the curve of piece `i`: mapped where it lies in the
    /// range of the piece, or beyond it where `beyond` lets the chain go on; otherwise at the end of the piece it passes.
    fn bound_in(&self, i: usize, t: f64, beyond: bool) -> f64 {
        let p = &self.pieces[i];
        let t = if beyond {
            t
        } else {
            clamp_exact(t, p.t0, p.t1, "a bound of a span held to the range of its piece")
        };
        self.chain_parameter(i, t)
    }

    /// The parts of the pieces that the range [s0, s1] covers, in order: an open chain goes on beyond its ends along
    /// its first and its last piece, a closed chain repeats with its period.
    fn parts(&self, s0: f64, s1: f64) -> Vec<Part> {
        assert!(
            s0.is_finite()
                && s1.is_finite()
                && compare_exact(s0, s1, "a range as given, checked as the precondition") != Ordering::Greater,
            "a range of a chain is finite and ascending, got [{s0}, {s1}]"
        );
        let n = self.pieces.len();
        let (start, end) = self.range();
        let mut parts = Vec::new();
        let (first_offset, period) = match self.period() {
            Some(period) => (period * periods_up_to(start, s0, period), Some(period)),
            None => (0.0, None),
        };
        let mut offset = first_offset;
        loop {
            for (i, m) in self.maps.iter().enumerate() {
                let open = period.is_none();
                let lo = if open && i == 0 {
                    f64::NEG_INFINITY
                } else {
                    offset + m.from
                };
                let hi = if open && i + 1 == n {
                    f64::INFINITY
                } else {
                    offset + m.from + m.width
                };
                let (a, b) = (
                    larger(s0, lo),
                    smaller_exact(s1, hi, "the end of a range against that of a piece"),
                );
                if compare_exact(a, b, "the ends of the part of a piece in a range") != Ordering::Greater {
                    parts.push(Part {
                        piece: i,
                        lo: a - offset,
                        hi: b - offset,
                        offset,
                    });
                }
            }
            match period {
                Some(p)
                    if compare_exact(offset + end, s1, "the end of a period against the range") == Ordering::Less =>
                {
                    offset += p;
                }
                Some(_) | None => break,
            }
        }
        parts
    }

    /// The range of the curve of the part `part`, ascending.
    fn curve_range(&self, part: Part) -> (f64, f64) {
        let (a, b) = (
            self.curve_parameter(part.piece, part.lo),
            self.curve_parameter(part.piece, part.hi),
        );
        if self.pieces[part.piece].reversed {
            (b, a)
        } else {
            (a, b)
        }
    }

    /// The range of the parameter of the chain beyond which it is not evaluated: an open chain goes on beyond its ends
    /// along its first and its last piece, as far as their curves are evaluated ([`Curve::held_about`] the range of the
    /// piece) and up to a pole of their maps ([`CurveChain::regular_range`]), mapped to the parameter of the chain; a
    /// closed chain repeats itself. It holds the range of the chain.
    ///
    /// # Cost
    /// O(1) where the held ranges of the curves of the end pieces are.
    pub fn held_range(&self) -> Range {
        if self.closed {
            return Range::ALL;
        }
        let [first, last] = self.end_pieces();
        let held = |i: usize| self.pieces[i].curve.held_about(self.pieces[i].t0, self.pieces[i].t1);
        Range::new(
            self.reached(first, ChainEnd::Start, held(first)),
            self.reached(last, ChainEnd::End, held(last)),
        )
    }

    /// The range of the parameter over which the chain is defined and regular, over its whole parameter line, with why
    /// it ends on each side: an open chain goes on beyond its ends along its first and its last piece, as far as their
    /// curves are defined ([`Curve::domain_about`] the range of the piece), with their reasons, and up to a pole of
    /// their maps ([`CurveChain::regular_range`]), a [`DomainLimit::Singular`]; a closed chain repeats itself, without
    /// end. It holds the range of the chain, so the range is never empty.
    ///
    /// # Cost
    /// The domains of the curves of the end pieces over their whole parameter lines, which a curve on a surface keeps.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_geometry::{ChainPiece, Curve, CurveChain, DomainLimit, Line, NurbsCurve};
    /// use pm_numerics::{Range, Vec3};
    ///
    /// // A line along x, then data along x over [0, 5], of which the chain takes [0, 3].
    /// let data = |from: Vec3| -> [Vec3; 6] { std::array::from_fn(|k| from + Vec3::X * k as f64) };
    /// let data = NurbsCurve::from_c2_quintics(&[0.0, 5.0], &[data(Vec3::X * 2.0)], None)
    ///     .expect("regular")
    ///     .bounded([DomainLimit::EndOfData; 2]);
    /// let line = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 2.0, false);
    /// let chain = CurveChain::new(vec![line, ChainPiece::new(Curve::Nurbs(Arc::new(data)), 0.0, 3.0, false)], false);
    /// let domain = chain.domain();
    /// assert_eq!((domain.start, domain.end), (None, Some(DomainLimit::EndOfData)));
    /// let end = domain.range.expect("it holds the chain").hi();
    /// assert!(chain.eval(end).dist(Vec3::X * 7.0) < 1e-12);
    /// ```
    pub fn domain(&self) -> CurveDomain {
        if self.closed {
            return CurveDomain::unlimited(f64::NEG_INFINITY, f64::INFINITY);
        }
        let end = |i: usize, end: ChainEnd| {
            let piece = &self.pieces[i];
            let curve = piece.curve.domain_about(piece.t0, piece.t1);
            let range = curve.range.expect("the domain about a range holds it");
            let limit = if end.is_low(piece.reversed) {
                curve.start
            } else {
                curve.end
            };
            let at = self.reached(i, end, range);
            // Where the curve goes on for ever, the chain ends at a pole of its map or not at all.
            let limit = limit.or(at.is_finite().then_some(DomainLimit::Singular));
            (at, limit.filter(|_| at.is_finite()))
        };
        let [first, last] = self.end_pieces();
        let ((lo, start), (hi, end)) = (end(first, ChainEnd::Start), end(last, ChainEnd::End));
        CurveDomain {
            range: Some(Range::new(lo, hi)),
            start,
            end,
        }
    }

    /// The indices of the first and the last piece.
    fn end_pieces(&self) -> [usize; 2] {
        [0, self.pieces.len() - 1]
    }

    /// The parameter of the open chain at which its piece `i`, continued beyond the end `end` of the chain, comes to
    /// the end of `range`, a range of the parameter of its curve that holds that of the piece. Where the curve goes on
    /// for ever there, the pole of the map ([`CurveChain::regular_range`]) or ±∞; ±∞ also where the end lies at or
    /// beyond the parameter the map tends to: the map of a piece alone with a pole on one side approaches one
    /// parameter of the curve on the other and never reaches beyond it.
    ///
    /// # Preconditions
    /// The chain is open; `i` is its first piece for its start, its last for its end.
    fn reached(&self, i: usize, end: ChainEnd, range: Range) -> f64 {
        let (p, m) = (&self.pieces[i], self.maps[i]);
        let (lo, hi) = self.regular_range();
        let t = if end.is_low(p.reversed) { range.lo() } else { range.hi() };
        let (regular, open) = match end {
            ChainEnd::Start => (lo, f64::NEG_INFINITY),
            ChainEnd::End => (hi, f64::INFINITY),
        };
        if !t.is_finite() {
            return regular;
        }
        let tau = (t - p.start_parameter()) / (p.end_parameter() - p.start_parameter());
        let tends = !m.identity
            && compare_exact(
                (1.0 - m.ratio) * tau,
                1.0,
                "a place against the one the map tends to at infinity: a rounding before it the parameter is so far \
                 out that either is the end",
            ) != Ordering::Less;
        if tends { open } else { self.chain_parameter(i, t) }
    }
}

/// An end of an open chain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ChainEnd {
    /// Where its first piece begins.
    Start,
    /// Where its last piece ends.
    End,
}

impl ChainEnd {
    /// Whether the chain runs on beyond this end towards falling parameters of the curve of the piece there, which runs
    /// against its curve where `reversed`.
    fn is_low(self, reversed: bool) -> bool {
        match self {
            ChainEnd::Start => !reversed,
            ChainEnd::End => reversed,
        }
    }
}

/// The larger of two parameters; a tie is either.
fn larger(a: f64, b: f64) -> f64 {
    larger_exact(
        a,
        b,
        "two parameters of a chain, the larger of which bounds; a tie is either",
    )
}

/// The part of a piece in a range of a chain ([`CurveChain::parts`]).
#[derive(Clone, Copy, Debug)]
struct Part {
    /// The piece.
    piece: usize,
    /// The start of the part in the parameter of the chain, in the range of the chain.
    lo: f64,
    /// Its end.
    hi: f64,
    /// The whole number of periods of a closed chain by which the part lies beyond the range of the chain, as a
    /// parameter; 0 for an open chain.
    offset: f64,
}

/// How items that share their ends follow each other in one chain ([`link_chains`]).
///
/// Invariant: at least one item; every item of the input in at most one chain; consecutive items share an end, and
/// the last and the first of a closed chain. Established by [`link_chains`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChainLinks {
    /// The items in the direction of travel, each with whether it is run from its end to its start.
    pub items: Vec<(usize, bool)>,
    /// The last item ends where the first begins.
    pub closed: bool,
}

/// Items that meet at one end in more than two: no chain runs through them ([`link_chains`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChainBranch {
    /// The items at the end, ascending.
    pub items: Vec<usize>,
}

/// The chain that `first` continues into from both of its ends. `next(item, reversed)` gives the item that continues a
/// run through `item` (against its own direction if `reversed`) beyond the end the run arrives at, with the direction
/// it is run in; none where the chain ends there. A run that comes back to `first` closes the chain; one that comes to
/// another item of the chain ends there (the chain runs into itself).
///
/// # Returns
/// The items in the order of the chain, from the end reached running `first` backwards to the one reached running it
/// forwards; for a closed chain from `first` on, forwards.
///
/// # Cost
/// Per item one call of `next`, and O(chain) per item to see whether the chain runs into itself.
///
/// # Examples
/// ```
/// use pm_geometry::continued_chain;
///
/// // Items 0 to 5 in a row, each continued by the next, the row ending at both ends: from 2 the whole row.
/// let row = |item: usize, reversed: bool| match reversed {
///     false => (item < 5).then(|| (item + 1, false)),
///     true => (item > 0).then(|| (item - 1, true)),
/// };
/// assert_eq!(continued_chain(2, row), vec![0, 1, 2, 3, 4, 5]);
/// // The same items in a ring: closed, from 2 on.
/// let ring = |item: usize, reversed: bool| Some(((if reversed { item + 5 } else { item + 1 }) % 6, reversed));
/// assert_eq!(continued_chain(2, ring), vec![2, 3, 4, 5, 0, 1]);
/// ```
pub fn continued_chain<T: Copy + PartialEq>(first: T, next: impl Fn(T, bool) -> Option<(T, bool)>) -> Vec<T> {
    // The items met running from `first`, and whether the run came back to it.
    let walk = |reversed: bool, taken: &[T]| -> (Vec<T>, bool) {
        let mut met = Vec::new();
        let mut at = (first, reversed);
        while let Some((item, along)) = next(at.0, at.1) {
            if item == first {
                return (met, true);
            }
            if met.contains(&item) || taken.contains(&item) {
                break;
            }
            met.push(item);
            at = (item, along);
        }
        (met, false)
    };
    let (ahead, closed) = walk(false, &[]);
    if closed {
        return std::iter::once(first).chain(ahead).collect();
    }
    let (behind, _) = walk(true, &ahead);
    behind
        .into_iter()
        .rev()
        .chain(std::iter::once(first))
        .chain(ahead)
        .collect()
}

/// The chains that items form through the ends they share (see the module).
///
/// # Parameters
/// - `ends`: per item its start and its end, e.g. the points of an entity of a sketch or the vertices of an edge; empty
///   for an item without ends, a closed curve.
///
/// # Returns
/// The chains, ordered by their first item in the order given; every item lies in one of them.
///
/// # Errors
/// [`ChainBranch`] with the items at the first end (in the order of the ends) that more than two items share.
///
/// # Cost
/// O(m log m) for m items.
///
/// # Examples
/// ```
/// use pm_geometry::link_chains;
///
/// // Two items from 1 to 2 and from 3 to 2 form one chain from 1, the second item reversed; the third is closed.
/// let chains = link_chains(&[Some((1, 2)), Some((3, 2)), None]).expect("no branch");
/// assert_eq!(chains[0].items, vec![(0, false), (1, true)]);
/// assert!(chains[1].closed);
/// ```
pub fn link_chains<K: Ord + Copy>(ends: &[Option<(K, K)>]) -> Result<Vec<ChainLinks>, ChainBranch> {
    let mut at: BTreeMap<K, Vec<usize>> = BTreeMap::new();
    for (i, e) in ends.iter().enumerate() {
        if let Some((s, e)) = *e {
            at.entry(s).or_default().push(i);
            at.entry(e).or_default().push(i);
        }
    }
    if let Some(list) = at.values().find(|list| list.len() > 2) {
        let mut items = list.clone();
        items.sort_unstable();
        items.dedup();
        return Err(ChainBranch { items });
    }
    let mut visited = vec![false; ends.len()];
    let mut chains = Vec::new();
    for first in 0..ends.len() {
        if visited[first] {
            continue;
        }
        let Some(_) = ends[first] else {
            visited[first] = true;
            chains.push(ChainLinks {
                items: vec![(first, false)],
                closed: true,
            });
            continue;
        };
        // The items connected to the first, in the order given.
        let mut component = vec![first];
        let mut seen = vec![first];
        while let Some(i) = seen.pop() {
            let (s, e) = ends[i].expect("an item with neighbours has ends");
            for j in at[&s].iter().chain(&at[&e]).copied() {
                if !component.contains(&j) {
                    component.push(j);
                    seen.push(j);
                }
            }
        }
        component.sort_unstable();
        let ends_of = |i: usize| ends[i].expect("the items of a component have ends");
        let open_end = |i: usize| {
            let (s, e) = ends_of(i);
            [s, e].into_iter().find(|p| at[p].len() == 1)
        };
        let first_open = component.iter().find_map(|&i| open_end(i).map(|p| (i, p)));
        let closed = first_open.is_none();
        let (mut current, mut point) = first_open.unwrap_or((component[0], ends_of(component[0]).0));
        let mut items = Vec::with_capacity(component.len());
        loop {
            visited[current] = true;
            let (s, e) = ends_of(current);
            let reversed = point != s;
            items.push((current, reversed));
            point = if reversed { s } else { e };
            match at[&point].iter().find(|&&j| !visited[j]) {
                Some(&next) => current = next,
                None => break,
            }
        }
        chains.push(ChainLinks { items, closed });
    }
    Ok(chains)
}

#[cfg(test)]
mod tests;
