//! The offset of a chain of curves in a plane ([`GeometricAlgorithmsChain::offset_in`]): every piece moved sideways by
//! one distance, and the moved pieces joined again at the corners of the chain. The wall of a thin feature and Offset
//! Entities of a sketch are built on it; they differ only in the join on the outer side of a corner ([`Join`]).
//!
//! 1. **Moved pieces.** A line is moved along its normal and a circle about its centre to another radius, in closed
//!    form in space; every other curve in the parameter plane of the plane by [`Offsets`], as a fit of its points at
//!    the distance. The moved piece keeps the parameter of its piece, and its corners and its curve between them are
//!    taken from that one form. It must be regular over the whole range of its piece: on the side of its centre of
//!    curvature the distance stays below the radius of curvature everywhere ([`ChainOffsetError::NotRegular`]).
//! 2. **Corners.** At the corner K between a piece and the next, with the unit tangent a arriving and l leaving:
//!
//!    | Corner | Decided by | Joint |
//!    |---|---|---|
//!    | tangent: the moved end of the one and the moved start of the next coincide | the moved points, within the linear resolution | at that point |
//!    | turns left (l to the left of the line along a) or right | the side of l against the normal of a, angle times the distance as the lever | at the crossing of the moved neighbours nearest to K ([`Join::Mitre`]); with [`Join::Round`] on the outer side of the corner an arc about K from the one moved point to the other |
//!    | reverses: a and l parallel and opposite | the same side, within the resolution | [`ChainOffsetError::Reverses`] |
//!
//!    A closed chain of one piece has a corner where the piece ends where it starts; a curve that repeats with the
//!    range of its piece has none, and its moved piece repeats as well.
//!    On the inner side of a corner (the side it turns to) the crossing cuts both neighbours back; on the outer side
//!    it continues them until they meet, which closes the corner with a mitre. A mitre has no limit of its length.
//! 3. **The moved neighbours** of a corner are the moved pieces taken with their natural continuations, the
//!    continuations of [`Offsets`]: a line goes on straight, a circle as that circle, every other curve along the
//!    circle of its curvature at its end, a line where that circle stays within the linear resolution of its tangent
//!    over the extent of the chain and the distance (the second-order reach of its curvature). Moved by the distance,
//!    each continuation is a line or a concentric circle. A line piece and a circle piece are thereby their whole
//!    moved line or circle; the angle of a crossing on a circle is taken within half a turn of the corner. Every other
//!    piece is the fit of its moved piece over its range and at each end the moved continuation as far as it runs
//!    beyond the normal of the piece at that end: a ray, or half of the circle. The continuations at both ends count,
//!    so that a piece cut back past its far end is found as one whose crossings pass each other. At the corner of a
//!    chain of one piece both neighbours are that piece, and the crossings of its moved piece are those with itself.
//! 4. **Which crossing.** The crossing nearest to K, by its distance from K within the linear resolution; two
//!    crossings at the same distance are one where they coincide, and otherwise no corner
//!    ([`ChainOffsetError::NoCrossing`]), as where the neighbours do not cross at all. The rule prefers neither
//!    neighbour, so a chain run backwards gives the same offset to its other side.
//! 5. **Ends.** At an end of an open chain the moved end piece ends on the normal of the piece at its end point.
//! 6. **Length.** After both of its corners are joined, a moved piece runs from the joint at its start to the joint
//!    at its end in the direction of its piece; where the joints meet or pass each other the piece has no offset
//!    ([`ChainOffsetError::Vanishes`]).
//! 7. **Points of the joints.** Each joint is one point, which both pieces that meet there share
//!    ([`MovedPiece::start`], [`MovedPiece::end`]): at a crossing the crossing, at a tangent corner the point half way
//!    between the two moved points, at a round join the moved end of the piece it starts at and the moved start of
//!    the piece it ends at, at an end of an open chain the end of the moved piece.
//!
//! **Cost** for a chain of n pieces with c corners that are no tangents: per piece a moved curve between its joints
//! (closed forms for lines and circles, which evaluate no surface; a fit otherwise); per corner two moved points and
//! the crossings of the moved neighbours, closed forms for lines and circles (at most two candidates), an intersection
//! of curves per pair of parts otherwise; per other piece at such a corner one more fit over its range. The pieces are
//! allocated once.

use std::cmp::Ordering;
use std::f64::consts::{PI, TAU};

use pm_geometry::{
    ChainPiece, Circle, Curve, CurveChain, CurveEval, Frame, Line, PCurve, PCurveEval, Plane, Surface, SurfaceEval,
    representative_up_to,
};
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, compare_parameters, compare_with_tolerance,
    same_parameter, second_order_reach,
};

use crate::offset::{Foot, Offsets};
use crate::{CurvePoint, GeometricAlgorithmsCurve, GeometricAlgorithmsPCurve};

/// How the offset of a chain joins its moved pieces at a corner ([`GeometricAlgorithmsChain::offset_in`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Join {
    /// Every corner at the crossing of the moved neighbours nearest to it: cut back on the inner side of the corner,
    /// continued to a mitre on the outer side. The wall of a thin feature.
    Mitre,
    /// The inner side of a corner as [`Join::Mitre`]; the outer side by an arc about the corner from the moved end of
    /// the one neighbour to the moved start of the other, whose radius is the distance. Offset Entities.
    Round,
}

/// What a piece of the offset of a chain comes from ([`MovedPiece`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MovedFrom {
    /// The piece of the chain with this index, moved.
    Piece(usize),
    /// The arc of a round join at the corner with this index, the corner at the end of the piece of that index.
    Corner(usize),
}

/// A piece of the offset of a chain: the moved curve of a piece between its two joints, or the arc of a round join.
///
/// Invariant: the piece runs in the direction of the chain; it lies in the plane of the offset; `start` and `end` lie
/// at the ends of its curve within the linear resolution, and the `end` of a piece is the `start` of the next, the
/// same point. Established by [`GeometricAlgorithmsChain::offset_in`].
#[derive(Clone, Debug, PartialEq)]
pub struct MovedPiece {
    /// The curve in space over its range, in the direction of the chain.
    pub piece: ChainPiece,
    /// The piece or corner of the chain it comes from.
    pub from: MovedFrom,
    /// The point of the joint at its start in the direction of the chain (step 7 of the module).
    pub start: Vec3,
    /// The point of the joint at its end in the direction of the chain.
    pub end: Vec3,
}

/// Why a chain has no offset by a distance ([`GeometricAlgorithmsChain::offset_in`]). A corner is named by the index
/// of the piece it ends.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChainOffsetError {
    /// The moved piece is not regular: the distance reaches a centre of curvature of the piece on its side, or the
    /// points at the distance form no curve whose fit converges.
    NotRegular {
        /// The index of the piece.
        piece: usize,
    },
    /// The joints of the moved piece meet or pass each other: the piece is shorter than its cut-backs.
    Vanishes {
        /// The index of the piece.
        piece: usize,
    },
    /// The moved neighbours at the corner, continued, do not cross, or cross twice in different points at the same
    /// distance from the corner.
    NoCrossing {
        /// The index of the corner.
        corner: usize,
    },
    /// The chain runs back the way it came at the corner.
    Reverses {
        /// The index of the corner.
        corner: usize,
    },
}

/// A part of a moved neighbour of a corner (step 3 of the module): a curve in space over a range of its parameter, and
/// the affine map from that parameter s to the parameter t of the piece, t = `scale` · s + `shift`.
///
/// Invariant: the range is ascending; an end is infinite only on a line. Established by [`arm`].
#[derive(Clone)]
struct Part {
    curve: Curve,
    range: (f64, f64),
    scale: f64,
    shift: f64,
}

impl Part {
    /// The parameter of the piece at the parameter `s` of the part.
    fn base(&self, s: f64) -> f64 {
        self.scale * s + self.shift
    }

    /// True if the part is a line without an end.
    fn unbounded(&self) -> bool {
        !self.range.0.is_finite() || !self.range.1.is_finite()
    }

    /// The range of the part, a line cut to where its points project into `reach` (grown by the linear resolution);
    /// none where that leaves nothing of an unbounded part.
    fn range_within(&self, reach: &Box3) -> Option<(f64, f64)> {
        let Curve::Line(line) = &self.curve else {
            return Some(self.range);
        };
        if !self.unbounded() {
            return Some(self.range);
        }
        let grown = reach.expanded(LINEAR_RESOLUTION);
        let along = |p: Vec3| (p - line.origin()).dot(line.direction());
        let corners = grown.corners();
        let lo = corners.iter().map(|&p| along(p)).fold(f64::INFINITY, |a, b| {
            pm_numerics::smaller_exact(a, b, "projections of corners, of which the least bounds the line")
        });
        let hi = corners.iter().map(|&p| along(p)).fold(f64::NEG_INFINITY, |a, b| {
            pm_numerics::larger_exact(a, b, "projections of corners, of which the greatest bounds the line")
        });
        let from = pm_numerics::larger_exact(lo, self.range.0, "the ends of two ranges, the intersection taken");
        let to = pm_numerics::smaller_exact(hi, self.range.1, "the ends of two ranges, the intersection taken");
        (compare_exact(from, to, "the ends of a cut range: empty where they pass") == Ordering::Less)
            .then_some((from, to))
    }
}

/// A crossing of two moved neighbours: the point and the parameters of both pieces there.
#[derive(Clone, Copy, Debug)]
struct Crossing {
    position: Vec3,
    on_arriving: f64,
    on_leaving: f64,
}

/// A piece of a chain moved by the distance (step 1 of the module).
///
/// Invariant: a moved line or circle has the parameter of its piece, the moved point of the piece at t being the point
/// of the curve at t. Established by [`MovedCurve::of`].
struct MovedCurve<'a> {
    /// The index of the piece in the chain.
    index: usize,
    /// The distance to the left of the curve of the piece.
    side: f64,
    /// The moved curve.
    form: MovedForm<'a>,
}

/// The form of a moved piece ([`MovedCurve`]).
enum MovedForm<'a> {
    /// A line moved along its normal, with the direction of its piece.
    Line(Line),
    /// A circle moved about its centre to another radius, in the frame of its piece.
    Circle(Circle),
    /// Every other curve: the offsets of its curve in the parameter plane of the plane, the surface of that plane.
    Fitted(Offsets<'a>, &'a Surface),
}

impl<'a> MovedCurve<'a> {
    /// The piece `piece` with the index `index` moved by `side` to the left of its curve, in the plane `surface` with
    /// the normal `normal`, where `flat` is its curve in the parameter plane.
    ///
    /// # Errors
    /// [`ChainOffsetError::NotRegular`] for a circle whose radius the distance reaches on the side of its centre,
    /// within the linear resolution, and for another curve whose offsets cannot be formed.
    ///
    /// # Cost
    /// O(1) for a line or a circle; for another curve that of [`GeometricAlgorithmsPCurve::offsets_on`].
    fn of(
        piece: &ChainPiece,
        index: usize,
        flat: &'a PCurve,
        surface: &'a Surface,
        normal: Vec3,
        side: f64,
    ) -> Result<MovedCurve<'a>, ChainOffsetError> {
        let form = match &piece.curve {
            Curve::Line(line) => {
                let left = normal.cross(line.direction());
                MovedForm::Line(Line::new(line.origin() + left * side, line.direction()))
            }
            Curve::Circle(circle) => {
                // A circle runs counterclockwise about the z axis of its frame: to its left lies its centre where that
                // axis is the normal of the plane, and its outside where it is the opposite.
                let towards_normal = compare_exact(
                    circle.frame().z().dot(normal),
                    0.0,
                    "the cosine between the axis of a circle in a plane and the normal of the plane, ±1",
                ) == Ordering::Greater;
                let inward = if towards_normal { side } else { -side };
                match compare_with_tolerance(inward, circle.radius(), LINEAR_RESOLUTION) {
                    Comparison::Less => MovedForm::Circle(Circle::new(*circle.frame(), circle.radius() - inward)),
                    Comparison::Within | Comparison::Greater => {
                        return Err(ChainOffsetError::NotRegular { piece: index });
                    }
                }
            }
            _ => MovedForm::Fitted(
                flat.offsets_on(surface, piece.t0, piece.t1)
                    .map_err(|_| ChainOffsetError::NotRegular { piece: index })?,
                surface,
            ),
        };
        Ok(MovedCurve { index, side, form })
    }

    /// Why the moved piece has no point or no curve.
    fn not_regular(&self) -> ChainOffsetError {
        ChainOffsetError::NotRegular { piece: self.index }
    }

    /// The moved point at the parameter `t` of the piece, in space.
    ///
    /// # Errors
    /// [`ChainOffsetError::NotRegular`] where the offsets of a curve that is no line and no circle have no point there.
    ///
    /// # Cost
    /// O(1) for a line or a circle; for another curve that of [`Offsets::point`].
    fn point(&self, t: f64) -> Result<Vec3, ChainOffsetError> {
        match &self.form {
            MovedForm::Line(line) => Ok(line.eval(t)),
            MovedForm::Circle(circle) => Ok(circle.eval(t)),
            MovedForm::Fitted(offsets, surface) => offsets
                .point(t, self.side)
                .map(|q| surface.eval(q.uv.x, q.uv.y))
                .map_err(|_| self.not_regular()),
        }
    }

    /// The moved piece over [`lo`, `hi`] of the parameter of its piece as a piece of a chain in space, run against its
    /// curve where `reversed`; for `closed` the whole of a closed piece, whose range that is.
    ///
    /// # Errors
    /// [`ChainOffsetError::NotRegular`] where the fit of a curve that is no line and no circle fails.
    ///
    /// # Cost
    /// O(1) for a line or a circle; for another curve that of [`Offsets::curve`].
    fn piece(&self, lo: f64, hi: f64, reversed: bool, closed: bool) -> Result<ChainPiece, ChainOffsetError> {
        match &self.form {
            MovedForm::Line(line) => Ok(ChainPiece::new(Curve::Line(*line), lo, hi, reversed)),
            MovedForm::Circle(circle) => Ok(ChainPiece::new(Curve::Circle(*circle), lo, hi, reversed)),
            MovedForm::Fitted(offsets, surface) => {
                let foot = |t: f64| Foot { t, distance: self.side };
                let (moved, _) = offsets
                    .curve(foot(lo), foot(hi), closed)
                    .map_err(|_| self.not_regular())?;
                Ok(in_space(&moved, surface, lo, hi, reversed))
            }
        }
    }
}

/// See [`crate::GeometricAlgorithmsChain::offset_in`].
pub(crate) fn offset_in(
    chain: &CurveChain,
    plane: &Plane,
    distance: f64,
    join: Join,
) -> Result<Vec<MovedPiece>, ChainOffsetError> {
    assert!(
        distance.is_finite()
            && compare_exact(distance, 0.0, "a distance as given, checked against its precondition") != Ordering::Equal,
        "a chain is offset by a finite distance other than 0, got {distance}"
    );
    let surface = Surface::Plane(*plane);
    let normal = plane.frame().z();
    let pieces = chain.pieces();
    let n = pieces.len();
    let flat: Vec<PCurve> = pieces
        .iter()
        .map(|p| {
            p.curve
                .in_plane(plane, p.t0, p.t1)
                .expect("a chain offset in a plane lies in it")
                .0
        })
        .collect();
    // The distance to the left of the curve of a piece: a piece run against its curve has the left of the chain on the
    // right of its curve.
    let side = |i: usize| if pieces[i].reversed { -distance } else { distance };
    let moved = flat
        .iter()
        .zip(pieces)
        .enumerate()
        .map(|(i, (c, p))| MovedCurve::of(p, i, c, &surface, normal, side(i)))
        .collect::<Result<Vec<MovedCurve<'_>>, ChainOffsetError>>()?;
    let lever = distance.abs();
    let extent = pieces
        .iter()
        .fold(Box3::empty(), |b, p| b.union(&p.curve.bounding_box(p.t0, p.t1)))
        .diagonal()
        + lever;
    let repeats = |p: &ChainPiece| {
        p.curve
            .period()
            .is_some_and(|period| same_parameter(period, p.t1 - p.t0))
    };
    if chain.is_closed() && n == 1 && repeats(&pieces[0]) {
        let p = &pieces[0];
        let piece = moved[0].piece(p.t0, p.t1, p.reversed, true)?;
        let joint = piece.start();
        return Ok(vec![MovedPiece {
            piece,
            from: MovedFrom::Piece(0),
            start: joint,
            end: joint,
        }]);
    }
    // Per piece the parameters of its joints, at its start and at its end in the direction of the chain.
    let mut feet: Vec<(f64, f64)> = pieces
        .iter()
        .map(|p| (p.start_parameter(), p.end_parameter()))
        .collect();
    // Per piece the points of its joints at its start and at its end (step 7 of the module); none at the ends of an
    // open chain, which are the ends of its moved piece.
    let mut joints: Vec<(Option<Vec3>, Option<Vec3>)> = vec![(None, None); n];
    // The arcs of round joins, ascending by their corner.
    let mut rounds: Vec<MovedPiece> = Vec::new();
    // Per piece that is neither a line nor a circle the parts of its moved neighbour, built at its first corner.
    let mut general: Vec<Option<Vec<Part>>> = (0..n).map(|_| None).collect();
    let to_left =
        compare_exact(distance, 0.0, "the sign of a distance other than 0 names its side") == Ordering::Greater;
    let corners = if chain.is_closed() { n } else { n - 1 };
    for k in 0..corners {
        let (i, j) = (k, (k + 1) % n);
        let (end, start) = (
            moved[i].point(pieces[i].end_parameter())?,
            moved[j].point(pieces[j].start_parameter())?,
        );
        if end.coincides(start, LINEAR_RESOLUTION) {
            let joint = end + (start - end) * 0.5;
            joints[i].1 = Some(joint);
            joints[j].0 = Some(joint);
            continue;
        }
        let arriving = tangent(&flat[i], &pieces[i], pieces[i].end_parameter());
        let leaving = tangent(&flat[j], &pieces[j], pieces[j].start_parameter());
        // The turn of the chain at the corner, with the distance as the lever: within it the moved ends part (they do
        // not coincide) although the tangents are parallel, so the chain runs back at the corner.
        let turns_left = match leaving.side_within(arriving.perpendicular(), lever, LINEAR_RESOLUTION) {
            Comparison::Greater => true,
            Comparison::Less => false,
            Comparison::Within => return Err(ChainOffsetError::Reverses { corner: k }),
        };
        let outer = turns_left != to_left;
        if outer && join == Join::Round {
            let corner = pieces[i].end();
            let axis = if turns_left { normal } else { -normal };
            let frame = Frame::new(corner, axis, end - corner).expect("a moved end lies off its corner");
            let opening = representative_up_to(frame.local(start).azimuth(), TAU, TAU);
            rounds.push(MovedPiece {
                piece: ChainPiece::new(Curve::Circle(Circle::new(frame, lever)), 0.0, opening, false),
                from: MovedFrom::Corner(k),
                start: end,
                end: start,
            });
            joints[i].1 = Some(end);
            joints[j].0 = Some(start);
            continue;
        }
        for p in [i, j] {
            if general[p].is_none()
                && let MovedForm::Fitted(offsets, _) = &moved[p].form
            {
                let parts = general_arm(&pieces[p], offsets, &surface, normal, side(p), extent);
                general[p] = Some(parts.ok_or(ChainOffsetError::NotRegular { piece: p })?);
            }
        }
        let arriving_arm = arm(&moved[i], pieces[i].end_parameter(), general[i].as_deref());
        let leaving_arm = arm(&moved[j], pieces[j].start_parameter(), general[j].as_deref());
        // A piece that is both neighbours of its corner, by the rate at which it runs along the chain there.
        let itself = (i == j).then(|| {
            let speed = pieces[j].curve.derivative(pieces[j].start_parameter()).length();
            if pieces[j].reversed { -speed } else { speed }
        });
        let at = nearest(pieces[i].end(), &arriving_arm, &leaving_arm, itself, normal, lever)
            .ok_or(ChainOffsetError::NoCrossing { corner: k })?;
        feet[i].1 = at.on_arriving;
        feet[j].0 = at.on_leaving;
        joints[i].1 = Some(at.position);
        joints[j].0 = Some(at.position);
    }
    let mut out = Vec::with_capacity(n + rounds.len());
    let mut rounds = rounds.into_iter().peekable();
    for (i, p) in pieces.iter().enumerate() {
        let (start, end) = feet[i];
        // In the direction of the curve: from the lower parameter to the higher.
        let (lo, hi) = if p.reversed { (end, start) } else { (start, end) };
        match compare_parameters(lo, hi) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return Err(ChainOffsetError::Vanishes { piece: i }),
        }
        let piece = moved[i].piece(lo, hi, p.reversed, false)?;
        let (start, end) = joints[i];
        out.push(MovedPiece {
            start: start.unwrap_or_else(|| piece.start()),
            end: end.unwrap_or_else(|| piece.end()),
            piece,
            from: MovedFrom::Piece(i),
        });
        if let Some(round) = rounds.next_if(|r| r.from == MovedFrom::Corner(i)) {
            out.push(round);
        }
    }
    Ok(out)
}

/// The unit tangent of `piece` at its parameter `t` in the direction of the chain, in the parameter plane, where
/// `flat` is its curve.
///
/// # Preconditions
/// The piece is regular at `t`, as every piece of a chain is at its ends.
fn tangent(flat: &PCurve, piece: &ChainPiece, t: f64) -> pm_numerics::Vec2 {
    let along = flat
        .derivative(t)
        .normalized()
        .expect("a piece of a chain is regular at its ends");
    if piece.reversed { -along } else { along }
}

/// The moved piece `moved` over [`lo`, `hi`] of the parameter of its piece as a piece of a chain in space on
/// `surface`, run against its curve where `reversed`.
fn in_space(moved: &PCurve, surface: &Surface, lo: f64, hi: f64, reversed: bool) -> ChainPiece {
    let (curve, scale, shift) = moved
        .analytic_on(surface)
        .expect("a curve of the parameter plane of a plane is a curve in space");
    let (a, b) = (scale * lo + shift, scale * hi + shift);
    // A negative factor runs the curve in space against the parameter of the piece.
    match compare_exact(
        scale,
        0.0,
        "a factor of a parameter, not zero: its sign is the direction",
    ) {
        Ordering::Less => ChainPiece::new(curve, b, a, !reversed),
        Ordering::Equal | Ordering::Greater => ChainPiece::new(curve, a, b, reversed),
    }
}

/// The moved neighbour of a corner made of the moved piece `moved` (step 3 of the module), as parts in space, `at` the
/// parameter of the piece at the corner: its whole moved line, or its whole moved circle over the angles within half a
/// turn of `at`; for any other curve `general`, the parts [`general_arm`] built.
///
/// # Preconditions
/// `general` holds the parts of a piece that is neither a line nor a circle.
///
/// # Cost
/// O(1), a clone of the parts.
fn arm(moved: &MovedCurve<'_>, at: f64, general: Option<&[Part]>) -> Vec<Part> {
    let whole = |curve: Curve, range: (f64, f64)| {
        vec![Part {
            curve,
            range,
            scale: 1.0,
            shift: 0.0,
        }]
    };
    match &moved.form {
        MovedForm::Line(line) => whole(Curve::Line(*line), (f64::NEG_INFINITY, f64::INFINITY)),
        MovedForm::Circle(circle) => whole(Curve::Circle(*circle), (at - PI, at + PI)),
        MovedForm::Fitted(..) => general
            .expect("the parts of a piece that is no line and no circle are built before")
            .to_vec(),
    }
}

/// The moved neighbour of a corner made of a `piece` that is neither a line nor a circle, moved by `side` to the left
/// of its curve in `normal`'s plane: the fit of the moved piece over its range ([`Offsets::curve`]) and the moved
/// continuations beyond both of its ends ([`continuation`]). `extent` is the diagonal of the box of the chain grown by
/// the distance. None where the moved piece is not regular over its range or its fit does not converge.
///
/// # Cost
/// The fit of the moved piece, and the second derivatives at both ends.
fn general_arm(
    piece: &ChainPiece,
    offsets: &Offsets<'_>,
    surface: &Surface,
    normal: Vec3,
    side: f64,
    extent: f64,
) -> Option<Vec<Part>> {
    let (from, to) = (
        Foot {
            t: piece.t0,
            distance: side,
        },
        Foot {
            t: piece.t1,
            distance: side,
        },
    );
    let (fit, _) = offsets.curve(from, to, false).ok()?;
    let (curve, scale, shift) = fit
        .analytic_on(surface)
        .expect("a curve of the parameter plane of a plane is a curve in space");
    let (a, b) = (scale * piece.t0 + shift, scale * piece.t1 + shift);
    let range = match compare_exact(a, b, "the ends of a range mapped by a factor other than zero") {
        Ordering::Less => (a, b),
        Ordering::Equal | Ordering::Greater => (b, a),
    };
    let mut parts = vec![Part {
        curve,
        range,
        scale: 1.0 / scale,
        shift: -shift / scale,
    }];
    for (t, beyond) in [(piece.t0, -1.0), (piece.t1, 1.0)] {
        parts.extend(continuation(&piece.curve, t, beyond, normal, side, extent));
    }
    Some(parts)
}

/// The moved continuation of `curve` beyond its parameter `t` in the sense `beyond` (+1 beyond its end, −1 before its
/// start), moved by `side` to the left of the curve in `normal`'s plane: the ray of its tangent where the circle of its
/// curvature there stays within the linear resolution of the tangent over `extent`, else the half of that circle
/// moved concentrically that lies beyond the normal at `t`; none where the moved circle has no radius above the linear
/// resolution.
fn continuation(curve: &Curve, t: f64, beyond: f64, normal: Vec3, side: f64, extent: f64) -> Option<Part> {
    let d = curve.derivatives(t, 2);
    let (first, second) = (d.at(1), d.at(2));
    let speed = first.length();
    let along = first * (1.0 / speed);
    let left = normal.cross(along);
    // Signed by the side it turns to: positive to the left of the curve.
    let curvature = first.cross(second).dot(normal) / (speed * speed * speed);
    let moved = curve.eval(t) + left * side;
    let straight = match compare_with_tolerance(
        second_order_reach(curvature, LINEAR_RESOLUTION),
        extent,
        LINEAR_RESOLUTION,
    ) {
        Comparison::Less => false,
        Comparison::Within | Comparison::Greater => true,
    };
    if straight {
        // The ray from the moved point, its parameter the length along it: t + beyond · s / speed.
        return Some(Part {
            curve: Curve::Line(Line::new(moved, along * beyond)),
            range: (0.0, f64::INFINITY),
            scale: beyond / speed,
            shift: t,
        });
    }
    let radius = 1.0 / curvature.abs();
    // Its reach lies below the extent: the curvature lies far from zero, and its sign is the side it turns to.
    let towards = match compare_exact(
        curvature,
        0.0,
        "a curvature whose second-order reach lies below the extent",
    ) {
        Ordering::Greater => 1.0,
        Ordering::Less | Ordering::Equal => -1.0,
    };
    let centre = curve.eval(t) + left * (towards * radius);
    let moved_radius = radius - towards * side;
    match classify(moved_radius, LINEAR_RESOLUTION) {
        Comparison::Greater => {}
        Comparison::Within | Comparison::Less => return None,
    }
    // The continuation turns about its centre as the curve does where it runs on, the other way where it runs back.
    let axis = normal * (towards * beyond);
    let frame = Frame::new(centre, axis, moved - centre).expect("a moved point lies off the centre of its circle");
    Some(Part {
        curve: Curve::Circle(Circle::new(frame, moved_radius)),
        range: (0.0, PI),
        // The angle φ about the centre is the length φ · radius of the curve, φ · radius / speed of its parameter.
        scale: beyond * radius / speed,
        shift: t,
    })
}

/// The crossing of the moved neighbours `arriving` and `leaving` nearest to the corner `corner` (step 4 of the module),
/// in `normal`'s plane: the crossings of every pair of their parts, the nearest by its distance from the corner within
/// the linear resolution; none where they do not cross, or where two crossings in different points lie at the same
/// distance. `lever` is the distance of the offset, the lever of the directions of two lines.
///
/// `itself` is present where both neighbours are the one piece of a chain that ends where it starts: the length along
/// the chain per unit of its parameter at the corner, negative if it runs against its curve. A part then crosses itself
/// ([`own_crossings`]), and of the crossings those count between whose passes the chain runs on by more than the linear
/// resolution, leaving the corner before it arrives there again: not the joints of its parts, which it passes once.
fn nearest(
    corner: Vec3,
    arriving: &[Part],
    leaving: &[Part],
    itself: Option<f64>,
    normal: Vec3,
    lever: f64,
) -> Option<Crossing> {
    let mut best: Option<Crossing> = None;
    let mut tied = false;
    for (i, a) in arriving.iter().enumerate() {
        for (j, b) in leaving.iter().enumerate() {
            let found = match itself {
                Some(_) if i == j => own_crossings(a, normal),
                Some(_) | None => crossings(a, b, normal, lever),
            };
            let runs_between = |c: &Crossing| {
                itself.is_none_or(|rate| {
                    classify((c.on_arriving - c.on_leaving) * rate, LINEAR_RESOLUTION) == Comparison::Greater
                })
            };
            for found in found.into_iter().filter(runs_between) {
                let Some(current) = best else {
                    best = Some(found);
                    continue;
                };
                match compare_with_tolerance(
                    found.position.dist(corner),
                    current.position.dist(corner),
                    LINEAR_RESOLUTION,
                ) {
                    Comparison::Less => {
                        best = Some(found);
                        tied = false;
                    }
                    Comparison::Greater => {}
                    Comparison::Within => {
                        if !found.position.coincides(current.position, LINEAR_RESOLUTION) {
                            tied = true;
                        }
                    }
                }
            }
        }
    }
    if tied { None } else { best }
}

/// The points where the part `part` crosses itself, in `normal`'s plane, each once for either of its two passes as the
/// arriving one. None on a line without ends and on a circle.
///
/// # Cost
/// That of [`GeometricAlgorithmsCurve::self_crossings`].
fn own_crossings(part: &Part, normal: Vec3) -> Vec<Crossing> {
    if part.unbounded() {
        return Vec::new();
    }
    let Ok(found) = part
        .curve
        .self_crossings(part.range, false, LINEAR_RESOLUTION, Some(normal))
    else {
        return Vec::new();
    };
    let passes = |p: &CurvePoint| {
        [(p.t, p.s), (p.s, p.t)].map(|(arriving, leaving)| Crossing {
            position: p.position,
            on_arriving: part.base(arriving),
            on_leaving: part.base(leaving),
        })
    };
    found.points.iter().flat_map(passes).collect()
}

/// The crossings of the parts `a` (of the arriving neighbour) and `b` (of the leaving one): two lines without ends in
/// closed form; otherwise the intersection of the curves in `normal`'s plane, an unbounded line cut to the box of the
/// other part. Sections where they lie on each other are no crossings.
fn crossings(a: &Part, b: &Part, normal: Vec3, lever: f64) -> Vec<Crossing> {
    if let (Curve::Line(x), Curve::Line(y), true, true) = (&a.curve, &b.curve, a.unbounded(), b.unbounded()) {
        let (u, w) = (x.direction(), y.direction());
        if u.is_parallel_within(w, lever, LINEAR_RESOLUTION) {
            return Vec::new();
        }
        let crossed = u.cross(w);
        let r = y.origin() - x.origin();
        let squared = crossed.dot(crossed);
        let (s, t) = (r.cross(w).dot(crossed) / squared, r.cross(u).dot(crossed) / squared);
        let inside = |part: &Part, s: f64| {
            compare_exact(s, part.range.0, "a parameter of a crossing against the end of a ray") != Ordering::Less
                && compare_exact(s, part.range.1, "a parameter of a crossing against the end of a ray")
                    != Ordering::Greater
        };
        if !inside(a, s) || !inside(b, t) {
            return Vec::new();
        }
        return vec![Crossing {
            position: x.eval(s),
            on_arriving: a.base(s),
            on_leaving: b.base(t),
        }];
    }
    let reach_of = |part: &Part| part.curve.bounding_box(part.range.0, part.range.1);
    let (range_a, range_b) = match (a.unbounded(), b.unbounded()) {
        (true, _) => (a.range_within(&reach_of(b)), Some(b.range)),
        (_, true) => (Some(a.range), b.range_within(&reach_of(a))),
        (false, false) => (Some(a.range), Some(b.range)),
    };
    let (Some(range_a), Some(range_b)) = (range_a, range_b) else {
        return Vec::new();
    };
    let Ok(found) = a
        .curve
        .intersect_curve_in_plane(&b.curve, range_a, range_b, LINEAR_RESOLUTION, normal)
    else {
        return Vec::new();
    };
    found
        .points
        .iter()
        .map(|p| Crossing {
            position: p.position,
            on_arriving: a.base(p.t),
            on_leaving: b.base(p.s),
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2};
    use std::sync::Arc;

    use pm_geometry::{KnotVector, NurbsCurve};

    use super::*;
    use crate::GeometricAlgorithmsChain;

    /// Within this of a closed form: the fits of the moved pieces reach the accuracy of a fit, far below it.
    const CLOSE: f64 = 1e-6;

    /// The plane z = 0 with its normal up.
    fn ground() -> Plane {
        Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"))
    }

    /// The point (x, y) of the plane z = 0.
    fn at(x: f64, y: f64) -> Vec3 {
        Vec3::new(x, y, 0.0)
    }

    /// The line from `from` to `to`, parametrized by the length.
    fn line(from: Vec3, to: Vec3) -> ChainPiece {
        let direction = (to - from).normalized().expect("apart");
        ChainPiece::new(Curve::Line(Line::new(from, direction)), 0.0, from.dist(to), false)
    }

    /// The line from `from` to `to` as a NURBS curve of degree 1 over [0, 1].
    fn nurbs_line(from: Vec3, to: Vec3) -> ChainPiece {
        let knots = KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots");
        let curve = NurbsCurve::new(Arc::new(knots), vec![from, to], vec![1.0, 1.0]).expect("regular");
        ChainPiece::new(Curve::Nurbs(Arc::new(curve)), 0.0, 1.0, false)
    }

    /// The arc about `centre` with `radius` from the angle `a0` to `a1`, counterclockwise about z where `a0` < `a1`,
    /// clockwise otherwise.
    fn arc(centre: Vec3, radius: f64, a0: f64, a1: f64) -> ChainPiece {
        let circle = Curve::Circle(Circle::new(
            Frame::new(centre, Vec3::Z, Vec3::X).expect("not parallel"),
            radius,
        ));
        if a0 < a1 {
            ChainPiece::new(circle, a0, a1, false)
        } else {
            ChainPiece::new(circle, a1, a0, true)
        }
    }

    /// The offset of the pieces, closed where `closed`.
    fn offset(
        pieces: Vec<ChainPiece>,
        closed: bool,
        distance: f64,
        join: Join,
    ) -> Result<Vec<MovedPiece>, ChainOffsetError> {
        CurveChain::new(pieces, closed).offset_in(&ground(), distance, join)
    }

    /// The chain of `pieces` run backwards: every piece reversed, in the opposite order.
    fn backwards(pieces: &[ChainPiece]) -> Vec<ChainPiece> {
        pieces
            .iter()
            .rev()
            .map(|p| ChainPiece::new(p.curve.clone(), p.t0, p.t1, !p.reversed))
            .collect()
    }

    /// Asserts that the moved pieces join: each ends where the next starts, the last where the first starts if
    /// `closed`.
    fn assert_joined(moved: &[MovedPiece], closed: bool) {
        let n = moved.len();
        let joints = if closed { n } else { n - 1 };
        for k in 0..joints {
            let (end, start) = (moved[k].piece.end(), moved[(k + 1) % n].piece.start());
            assert!(
                end.dist(start) < CLOSE,
                "the pieces {k} and {} part: {end:?} and {start:?}",
                (k + 1) % n
            );
        }
    }

    #[test]
    fn a_line_moves_to_both_sides() {
        for (distance, y) in [(2.0, 2.0), (-2.0, -2.0)] {
            let moved = offset(vec![line(at(0.0, 0.0), at(10.0, 0.0))], false, distance, Join::Mitre).expect("offset");
            assert_eq!(moved.len(), 1);
            assert_eq!(moved[0].from, MovedFrom::Piece(0));
            assert!(moved[0].piece.start().dist(at(0.0, y)) < CLOSE && moved[0].piece.end().dist(at(10.0, y)) < CLOSE);
        }
    }

    #[test]
    fn the_corners_of_a_polyline_lie_on_their_bisectors() {
        // The second leg leaves the corner at φ from the first: the inner angle θ = π − φ, the corner of the offset on
        // its bisector at d / sin(θ/2), inside for the side the chain turns to, outside for the other.
        let d = 1.5;
        for phi in [0.3, FRAC_PI_2, 2.4] {
            let (c, s) = (pm_numerics::cos(phi), pm_numerics::sin(phi));
            let pieces = vec![
                line(at(-10.0, 0.0), at(0.0, 0.0)),
                line(at(0.0, 0.0), at(10.0 * c, 10.0 * s)),
            ];
            let bisector = (at(-1.0, 0.0) + at(c, s)).normalized().expect("not opposite");
            let reach = d / pm_numerics::sin((PI - phi) / 2.0);
            for (distance, expected) in [(d, bisector * reach), (-d, bisector * -reach)] {
                let moved = offset(pieces.clone(), false, distance, Join::Mitre).expect("an offset");
                assert_joined(&moved, false);
                assert!(moved[0].piece.end().dist(expected) < CLOSE, "φ = {phi}, by {distance}");
            }
        }
    }

    #[test]
    fn an_arc_and_a_circle_change_their_radius() {
        let centre = at(1.0, 2.0);
        let ring = vec![arc(centre, 5.0, 0.0, TAU)];
        for (distance, radius) in [(1.0, 4.0), (-1.0, 6.0)] {
            let moved = offset(ring.clone(), true, distance, Join::Mitre).expect("an offset");
            assert_eq!(moved.len(), 1);
            let Curve::Circle(c) = &moved[0].piece.curve else {
                panic!("a circle moves to a circle")
            };
            assert!((c.radius() - radius).abs() < CLOSE && c.frame().origin().dist(centre) < CLOSE);
        }
        // Clockwise the left of the arc is its outside; its ends stay on the normals of its ends.
        let moved = offset(vec![arc(centre, 5.0, FRAC_PI_2, 0.0)], false, 1.0, Join::Mitre).expect("an offset");
        assert!(moved[0].piece.start().dist(centre + at(0.0, 6.0)) < CLOSE);
        assert!(moved[0].piece.end().dist(centre + at(6.0, 0.0)) < CLOSE);
    }

    #[test]
    fn a_line_and_an_arc_join_at_their_nearest_crossing() {
        // The arc about (−3, 4) of radius 5 leaves the corner at the origin turning left. Moved by 1 to the left the
        // line y = 1 crosses the circle of radius 4 at x = −3 ± √7, the nearer at −3 + √7; moved to the right the line
        // y = −1 crosses the circle of radius 6 at x = −3 ± √11.
        let centre = at(-3.0, 4.0);
        let start = pm_numerics::atan2(-4.0, 3.0);
        let pieces = vec![line(at(-10.0, 0.0), at(0.0, 0.0)), arc(centre, 5.0, start, start + 1.0)];
        for (distance, expected) in [
            (1.0, at(-3.0 + pm_numerics::sqrt(7.0), 1.0)),
            (-1.0, at(-3.0 + pm_numerics::sqrt(11.0), -1.0)),
        ] {
            let moved = offset(pieces.clone(), false, distance, Join::Mitre).expect("an offset");
            assert_joined(&moved, false);
            assert!(
                moved[0].piece.end().dist(expected) < CLOSE,
                "by {distance}: {:?}",
                moved[0].piece.end()
            );
            // Run backwards, the other side of the chain is the same offset.
            let back = offset(backwards(&pieces), false, -distance, Join::Mitre).expect("an offset");
            assert!(back[0].piece.end().dist(expected) < CLOSE, "backwards by {distance}");
        }
    }

    #[test]
    fn two_arcs_join_at_their_nearest_crossing() {
        // The arc about (−5, 0) reaches the origin going up, the arc about (3, 4) leaves it turning right. Moved by 1
        // to the right, both circles have the radius 6; their crossings lie on the perpendicular of the line between
        // the centres through its middle (−1, 2), at 4 from it, the nearer to the corner at (−1 + 16/√80, 2 − 32/√80).
        let leave = pm_numerics::atan2(-4.0, -3.0);
        let pieces = vec![
            arc(at(-5.0, 0.0), 5.0, -0.5, 0.0),
            arc(at(3.0, 4.0), 5.0, leave, leave + 0.5),
        ];
        let root = pm_numerics::sqrt(80.0);
        let moved = offset(pieces, false, -1.0, Join::Mitre).expect("an offset");
        assert_joined(&moved, false);
        assert!(moved[0].piece.end().dist(at(-1.0 + 16.0 / root, 2.0 - 32.0 / root)) < CLOSE);
    }

    #[test]
    fn a_tangent_corner_joins_without_a_crossing() {
        let pieces = vec![
            line(at(-10.0, 0.0), at(0.0, 0.0)),
            arc(at(0.0, 5.0), 5.0, -FRAC_PI_2, 0.0),
        ];
        for join in [Join::Mitre, Join::Round] {
            let moved = offset(pieces.clone(), false, 1.0, join).expect("an offset");
            assert_eq!(moved.len(), 2);
            assert!(moved[0].piece.end().dist(at(0.0, 1.0)) < CLOSE);
            assert!(moved[1].piece.start().dist(at(0.0, 1.0)) < CLOSE);
        }
    }

    #[test]
    fn neighbours_share_the_point_of_their_joint() {
        // A slot run counterclockwise: two tangent corners at the ends of the arc, two corners of a quarter turn.
        // Inward (to the left) the corners are crossings; outward they are mitres or round joins.
        let pieces = vec![
            line(at(0.0, 0.0), at(10.0, 0.0)),
            arc(at(10.0, 5.0), 5.0, -FRAC_PI_2, FRAC_PI_2),
            line(at(10.0, 10.0), at(0.0, 10.0)),
            line(at(0.0, 10.0), at(0.0, 0.0)),
        ];
        for (closed, distance, join) in [
            (true, 1.0, Join::Mitre),
            (true, -1.0, Join::Mitre),
            (true, -1.0, Join::Round),
            (false, 1.0, Join::Round),
        ] {
            let moved = offset(pieces.clone(), closed, distance, join).expect("an offset");
            let n = moved.len();
            let joints = if closed { n } else { n - 1 };
            for k in 0..joints {
                assert_eq!(
                    moved[k].end,
                    moved[(k + 1) % n].start,
                    "joint {k} by {distance}, {join:?}"
                );
            }
            for m in &moved {
                assert!(m.start.dist(m.piece.start()) < CLOSE && m.end.dist(m.piece.end()) < CLOSE);
            }
            if !closed {
                assert_eq!(moved[0].start, moved[0].piece.start());
                assert_eq!(moved[n - 1].end, moved[n - 1].piece.end());
            }
        }
    }

    #[test]
    fn mitre_and_round_differ_only_on_the_outer_side() {
        // A square of 10 run counterclockwise: to its left lies its inside.
        let corners = [at(0.0, 0.0), at(10.0, 0.0), at(10.0, 10.0), at(0.0, 10.0)];
        let square: Vec<ChainPiece> = (0..4).map(|k| line(corners[k], corners[(k + 1) % 4])).collect();
        let inner = offset(square.clone(), true, 2.0, Join::Mitre).expect("an offset");
        assert_eq!(
            inner,
            offset(square.clone(), true, 2.0, Join::Round).expect("an offset")
        );
        assert_joined(&inner, true);
        assert!(inner[0].piece.start().dist(at(2.0, 2.0)) < CLOSE);
        let mitre = offset(square.clone(), true, -2.0, Join::Mitre).expect("an offset");
        assert_eq!(mitre.len(), 4);
        assert_joined(&mitre, true);
        assert!(mitre[0].piece.start().dist(at(-2.0, -2.0)) < CLOSE);
        let round = offset(square, true, -2.0, Join::Round).expect("an offset");
        assert_eq!(round.len(), 8);
        assert_joined(&round, true);
        for (k, piece) in round.iter().enumerate() {
            if k % 2 == 0 {
                assert_eq!(piece.from, MovedFrom::Piece(k / 2));
                assert!(
                    piece.piece.start().dist(mitre[k / 2].piece.start()) > 1.0,
                    "the join is no mitre"
                );
                continue;
            }
            assert_eq!(piece.from, MovedFrom::Corner(k / 2));
            let Curve::Circle(c) = &piece.piece.curve else {
                panic!("a round join is an arc")
            };
            assert!(c.frame().origin().dist(corners[(k / 2 + 1) % 4]) < CLOSE && (c.radius() - 2.0).abs() < CLOSE);
            assert!((piece.piece.t1 - piece.piece.t0 - FRAC_PI_2).abs() < CLOSE);
        }
    }

    #[test]
    fn a_general_curve_joins_as_its_closed_form() {
        // Lines as NURBS curves of degree 1 take the general way, a fit and continuations: the same corners as the
        // lines, on the inner and on the outer side.
        let (a, k, b) = (at(-10.0, 0.0), at(0.0, 0.0), at(6.0, 8.0));
        for distance in [1.0, -1.0] {
            let exact = offset(vec![line(a, k), line(k, b)], false, distance, Join::Mitre).expect("an offset");
            let general =
                offset(vec![nurbs_line(a, k), nurbs_line(k, b)], false, distance, Join::Mitre).expect("an offset");
            assert_joined(&general, false);
            for (e, g) in exact.iter().zip(&general) {
                assert!(e.piece.start().dist(g.piece.start()) < CLOSE && e.piece.end().dist(g.piece.end()) < CLOSE);
            }
        }
        // A quarter circle as a rational NURBS curve: the offset of its fit against the circle of the radius moved.
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![at(5.0, 0.0), at(5.0, 5.0), at(0.0, 5.0)];
        let quarter = NurbsCurve::new(Arc::new(knots), points, vec![1.0, FRAC_1_SQRT_2, 1.0]).expect("regular");
        let piece = ChainPiece::new(Curve::Nurbs(Arc::new(quarter)), 0.0, 1.0, false);
        let moved = offset(vec![piece], false, 1.0, Join::Mitre).expect("an offset");
        for s in pm_numerics::part_bounds(moved[0].piece.t0, moved[0].piece.t1, 16) {
            assert!((moved[0].piece.curve.eval(s).length() - 4.0).abs() < CLOSE, "at {s}");
        }
    }

    #[test]
    fn a_general_curve_continues_along_its_circle_of_curvature() {
        // The quarter circle of radius 5 as a rational NURBS curve, then a line turning right by 45°: on both sides
        // the same corner as with the circle, on the left (the outer side of the corner) on the continuation of the
        // moved circle beyond the end of the arc.
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = vec![at(5.0, 0.0), at(5.0, 5.0), at(0.0, 5.0)];
        let quarter = NurbsCurve::new(Arc::new(knots), points, vec![1.0, FRAC_1_SQRT_2, 1.0]).expect("regular");
        let general = ChainPiece::new(Curve::Nurbs(Arc::new(quarter)), 0.0, 1.0, false);
        let leg = line(at(0.0, 5.0), at(-5.0, 10.0));
        for distance in [1.0, -1.0] {
            let exact = offset(
                vec![arc(Vec3::ZERO, 5.0, 0.0, FRAC_PI_2), leg.clone()],
                false,
                distance,
                Join::Mitre,
            )
            .expect("an offset");
            let fitted = offset(vec![general.clone(), leg.clone()], false, distance, Join::Mitre).expect("an offset");
            assert_joined(&fitted, false);
            assert!(
                exact[0].piece.end().dist(fitted[0].piece.end()) < CLOSE,
                "by {distance}"
            );
        }
    }

    #[test]
    fn a_piece_past_its_centre_of_curvature_is_not_regular() {
        // The arc of radius 2 counterclockwise has its centre to its left: at the distance 2 and beyond.
        for distance in [2.0, 2.0 + LINEAR_RESOLUTION / 2.0, 3.0] {
            let pieces = vec![arc(Vec3::ZERO, 2.0, 0.0, 1.0)];
            assert_eq!(
                offset(pieces, false, distance, Join::Mitre),
                Err(ChainOffsetError::NotRegular { piece: 0 }),
                "by {distance}"
            );
        }
    }

    #[test]
    fn a_short_middle_piece_cut_back_from_both_sides_vanishes() {
        // A U with a bottom of 1, moved by 2 into it: the bottom is cut back from x = 2 at its start to x = −1.
        let pieces = vec![
            line(at(0.0, 10.0), at(0.0, 0.0)),
            line(at(0.0, 0.0), at(1.0, 0.0)),
            line(at(1.0, 0.0), at(1.0, 10.0)),
        ];
        assert_eq!(
            offset(pieces.clone(), false, 2.0, Join::Mitre),
            Err(ChainOffsetError::Vanishes { piece: 1 })
        );
        // Outwards the bottom grows to 5.
        let moved = offset(pieces, false, -2.0, Join::Mitre).expect("an offset");
        assert!(moved[1].piece.start().dist(at(-2.0, -2.0)) < CLOSE);
        assert!(moved[1].piece.end().dist(at(3.0, -2.0)) < CLOSE);
    }

    #[test]
    fn neighbours_whose_continuations_miss_have_no_crossing() {
        // The arc about (−√99, 1) of radius 10 leaves the origin turning left: moved by 6 to the left, its circle of
        // radius 4 reaches up to y = 5, below the line y = 6.
        let centre = at(-pm_numerics::sqrt(99.0), 1.0);
        let start = pm_numerics::atan2(-1.0, pm_numerics::sqrt(99.0));
        let pieces = vec![
            line(at(-10.0, 0.0), at(0.0, 0.0)),
            arc(centre, 10.0, start, start + 0.5),
        ];
        assert_eq!(
            offset(pieces, false, 6.0, Join::Mitre),
            Err(ChainOffsetError::NoCrossing { corner: 0 })
        );
    }

    #[test]
    fn two_crossings_at_one_distance_are_no_corner() {
        // The line y = 1 crosses the circle of radius 2 about the corner at (±√3, 1), both at 2 from it.
        let line_part = Part {
            curve: Curve::Line(Line::new(at(0.0, 1.0), Vec3::X)),
            range: (f64::NEG_INFINITY, f64::INFINITY),
            scale: 1.0,
            shift: 0.0,
        };
        let circle_part = Part {
            curve: Curve::Circle(Circle::new(
                Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
                2.0,
            )),
            range: (-PI, PI),
            scale: 1.0,
            shift: 0.0,
        };
        let (lines, circles) = (vec![line_part], vec![circle_part]);
        assert!(nearest(Vec3::ZERO, &lines, &circles, None, Vec3::Z, 1.0).is_none());
        // Off the middle, the nearer one is the joint.
        let found = nearest(at(1.0, 0.0), &lines, &circles, None, Vec3::Z, 1.0).expect("a crossing");
        assert!(found.position.dist(at(pm_numerics::sqrt(3.0), 1.0)) < CLOSE);
    }

    #[test]
    fn a_curve_that_ends_where_it_starts_is_joined_at_its_corner() {
        // A drop about the x axis with its corner at the origin, opening to the right, counterclockwise, and the same
        // piece on the curve run backwards.
        let points = vec![at(0.0, 0.0), at(6.0, -4.0), at(6.0, 4.0), at(0.0, 0.0)];
        let drop = Curve::Nurbs(std::sync::Arc::new(
            pm_geometry::NurbsCurve::bezier(points).expect("a cubic"),
        ));
        let backwards = ChainPiece::new(drop.reversed(), -1.0, 0.0, true);
        for piece in [ChainPiece::new(drop, 0.0, 1.0, false), backwards] {
            let of = |distance: f64, join: Join| offset(vec![piece.clone()], true, distance, join).expect("an offset");
            // On the outer side, to the right: an arc about the corner, or a mitre on the axis.
            let round = of(-0.5, Join::Round);
            assert_eq!(round.len(), 2);
            assert_eq!(round[1].from, MovedFrom::Corner(0));
            assert_joined(&round, true);
            let mitre = of(-0.5, Join::Mitre);
            assert_eq!(mitre.len(), 1);
            assert!(mitre[0].start.coincides(mitre[0].end, CLOSE));
            assert!(mitre[0].start.x < -0.5 && mitre[0].start.y.abs() < CLOSE);
            // On the inner side: the moved curve is cut back to where it crosses itself, on the axis by its symmetry.
            for join in [Join::Round, Join::Mitre] {
                let inner = of(0.5, join);
                assert_eq!(inner.len(), 1);
                assert_joined(&inner, true);
                let joint = inner[0].start;
                assert!(joint.x > 0.5 && joint.y.abs() < CLOSE, "{joint:?}");
                assert!(inner[0].piece.start().dist(joint) < CLOSE && inner[0].piece.end().dist(joint) < CLOSE);
            }
        }
    }

    #[test]
    fn a_hairpin_reverses() {
        let pieces = vec![line(at(0.0, 0.0), at(10.0, 0.0)), line(at(10.0, 0.0), at(0.0, 0.0))];
        assert_eq!(
            offset(pieces, false, 1.0, Join::Mitre),
            Err(ChainOffsetError::Reverses { corner: 0 })
        );
    }
}
