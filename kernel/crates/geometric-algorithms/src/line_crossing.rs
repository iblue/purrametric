//! The crossings of a straight segment with a curve in the parameter plane, found piece by piece in Bernstein form.
//!
//! A line against a curve of a plane is a scalar problem: with m the unit normal of the line and o a point on it,
//! g(s) = m · (C(s) − o) is the signed distance of the curve from the line, and the curve meets the line where g
//! vanishes. On a piece of the curve in Bernstein form g is a polynomial whose coefficients are those of the piece
//! seen from the line, so the piece lies between the least and the greatest of them (the hull of the coefficients), and
//! it is monotone where all their differences have one sign. A piece that is monotone and runs from beyond the probe
//! distance ([`CONTACT_PROBE_FACTOR`] tolerances) on one side of the line to beyond it on the other crosses the line
//! exactly once, and crosses it: the two curves part to opposite sides, which is what the probe of the general way
//! ([`crate::curve_curve`]) measures by following both curves away from a common point. The crossing is then the root
//! of g on the piece.
//!
//! The crossing may lie over the joint of two pieces (a knot of the curve, or the middle of a piece that was cut in
//! two): then the piece before runs monotonically from beyond the clear distance on one side of the line into the band
//! of the clear distance about it, and the piece after runs on from there to beyond the clear distance on the other
//! side, in the same direction; the curve is continuous at the joint, so g is monotone over both and the crossing is
//! the root of g on the piece that holds the sign change.
//!
//! The decision is certified, not sampled: a piece the hull proves farther from the segment than the tolerance holds
//! no meeting; a piece that is neither far nor part of a clean crossing is halved, and one that stays so down to
//! [`CROSSING_HALVINGS`] halvings, or that stays within the clear distance of the line (it has nothing to cross it by),
//! makes the whole answer empty: a touch, a section along the line, a meeting at an end of the curve or of the
//! segment is left to the general way, which decides it. The answer is therefore the same as the general way gives,
//! within the accuracy of the root, wherever it is given.
//!
//! A curve that runs along the segment has no crossings to find. Where it does so from end to end is certified by the
//! same coefficients ([`lies_along`]). Whether it comes near the segment at all, and not where, is often told by the
//! ends of its pieces, which are points of it ([`passes_within`]).
//!
//! A line of constant u or v asks less: where a coordinate of the curve takes a value ([`coordinate_meeting`]). A piece
//! on which the coordinate is monotone takes it once or not at all, also at an end of the piece, where a curve fitted
//! along a surface has its knots on the knot lines of the surface.

use std::cmp::Ordering;

use pm_geometry::{Line2, PCurve, SEGMENT_CAPACITY, Segment};
use pm_numerics::{
    Comparison, Vec2, Vec3, classify, compare_exact, compare_with_tolerance, equal_exact, is_finite_range,
    larger_exact, same_parameter, smaller_exact,
};

use crate::{CONTACT_PROBE_FACTOR, Contact, CurveIntersection, CurvePoint, PROJECTION_TARGET};

/// The most halvings of a piece of the curve that is neither far from the segment nor a clean crossing, before the
/// general way decides: a piece cut to a 256th of its parameter is a short stretch of the curve; one that still comes
/// within the tolerance of the line without crossing it cleanly there is bent at the scale of the tolerance, a touch
/// or a corner, which is the general way's to decide. Depends on the resolution of the tolerance against the size of
/// a piece, not on the geometry.
const CROSSING_HALVINGS: usize = 8;

/// The share of the tolerance by which the reach of the line from an end of the segment is uncertain, where the curve
/// crosses the line beyond that end ([`Path::reaches`]): the reach follows from the tangent of the curve at the
/// crossing, and the curve bends away from it by about the tolerance over the length that matters. Half of it leaves
/// the reaches that clearly lie within and beyond the tolerance decided.
const END_REACH_UNCERTAINTY: f64 = 0.5;

/// How many clear distances two crossings of one curve must lie apart to be told apart: two, so that between them the
/// curve has room to leave the band of the clear distance about the line and come back, which is what two separate
/// crossings do; closer ones are one bend of the curve at the scale of the tolerance, one meeting to the general way.
const CLOSE_CROSSINGS: f64 = 2.0;

/// A segment of the parameter plane with the frame its curves are measured in: along its unit direction `along` and
/// across it.
///
/// Invariant: `along` and `across` are unit vectors, `across` the normal of `along` turned by +90°; `along_ends` are
/// the positions of the ends of the segment along its line from `origin`, ascending. Established by [`Path::new`].
struct Path {
    origin: Vec2,
    along: Vec2,
    across: Vec2,
    /// The length of the direction of the line: the position along the line is this times the parameter.
    speed: f64,
    /// The parameters of the ends.
    ends: (f64, f64),
    /// The positions of the ends along the line.
    along_ends: (f64, f64),
    tol: f64,
}

impl Path {
    /// The segment of `line` over [t0, t1], measured with the tolerance `tol`.
    fn new(line: &Line2, (t0, t1): (f64, f64), tol: f64) -> Path {
        let speed = line.direction().length();
        let along = line.direction() * (1.0 / speed);
        Path {
            origin: line.origin(),
            along,
            across: along.perpendicular(),
            speed,
            ends: (t0, t1),
            along_ends: (speed * t0, speed * t1),
            tol,
        }
    }

    /// The distance from the line at which a curve is clear of it: where the probe of the general way tells the sides.
    fn clear(&self) -> f64 {
        CONTACT_PROBE_FACTOR * self.tol
    }

    /// The distance from the segment beyond which a curve has no meeting with it.
    fn near(&self) -> f64 {
        self.tol + PROJECTION_TARGET
    }

    /// True if `value` lies beyond `bound` by more than the target of the projections.
    fn beyond(value: f64, bound: f64) -> bool {
        compare_with_tolerance(value, bound, PROJECTION_TARGET) == Comparison::Greater
    }

    /// Which side of the line a value of g lies on beyond the clear distance: `Less` below it, `Greater` above it,
    /// `Within` in the band of the clear distance about the line, where the sides of the probe are not told apart.
    fn side(&self, g: f64) -> Comparison {
        let clear = self.clear();
        match compare_with_tolerance(g, -clear, PROJECTION_TARGET) {
            Comparison::Less => Comparison::Less,
            Comparison::Within | Comparison::Greater => match compare_with_tolerance(g, clear, PROJECTION_TARGET) {
                Comparison::Greater => Comparison::Greater,
                Comparison::Within | Comparison::Less => Comparison::Within,
            },
        }
    }

    /// Whether the segment meets a curve that crosses its line at the position `position` along it at the sine `sine`
    /// of the angle between them, and where: the parameter of the segment. A crossing between the ends of the segment
    /// is at its parameter. One beyond an end meets the segment at that end where the curve passes within the tolerance
    /// of it, to first order at the distance of the end from the crossing times the sine: within it the parameter is
    /// that of the end, beyond it there is no meeting. Empty where the reach is within the uncertainty of that order
    /// ([`END_REACH_UNCERTAINTY`]) of the tolerance, not decided here.
    ///
    /// # Returns
    /// Empty if not decided, otherwise whether and where it meets.
    fn reaches(&self, position: f64, sine: f64) -> Option<Option<f64>> {
        let (first, last) = self.along_ends;
        let (t0, t1) = self.ends;
        let (parameter, beyond) = if compare_exact(
            position,
            first,
            "a position along the line against the start of the segment: at it the crossing is inside",
        ) == Ordering::Less
        {
            (t0, first - position)
        } else if compare_exact(
            position,
            last,
            "a position along the line against the end of the segment: at it the crossing is inside",
        ) == Ordering::Greater
        {
            (t1, position - last)
        } else {
            return Some(Some(position / self.speed));
        };
        match compare_with_tolerance(beyond * sine, self.tol, END_REACH_UNCERTAINTY * self.tol) {
            Comparison::Less => Some(Some(parameter)),
            Comparison::Greater => Some(None),
            Comparison::Within => None,
        }
    }
}

/// A monotone piece that comes from beyond the clear distance on one side of the line and ends within it, at the place
/// where the next piece must carry on across the line: the crossing runs over the joint of two pieces.
#[derive(Clone, Copy)]
struct Entering {
    piece: Segment<Vec2>,
    shift: Vec2,
    /// True if g rises along the piece, false if it falls.
    rising: bool,
    /// The value of g at the end of the piece.
    end: f64,
}

/// The scan of one curve, piece after piece in the order of its parameter.
///
/// Invariant: `entering` is the piece just before the one scanned next, if that was one that enters the band of the
/// clear distance and leaves the crossing to the next. Established by [`Scan::piece`].
struct Scan<'p> {
    path: &'p Path,
    found: Vec<CurvePoint>,
    entering: Option<Entering>,
}

impl Scan<'_> {
    /// Scans `piece` of a curve, moved by `shift`, for its crossings with the segment, kept in `found` ascending by the
    /// parameter of the curve. False where the piece is not provably one of: far from the segment; a monotone run from
    /// beyond the clear distance on one side of the line to beyond it on the other, or the first or the second half
    /// of such a run across the joint with its neighbour; a bend that halves into these, down to [`CROSSING_HALVINGS`]
    /// halvings.
    ///
    /// # Cost
    /// O(degree) per piece for the hull, its differences and the tests; a root search per crossing, two cuts of the
    /// piece per halving.
    fn piece(&mut self, piece: &Segment<Vec2>, shift: Vec2, depth: usize) -> bool {
        let path = self.path;
        if piece.is_rational() {
            return false;
        }
        let mut across = [0.0; SEGMENT_CAPACITY];
        let mut count = 0;
        let (mut g_lo, mut g_hi) = (f64::INFINITY, f64::NEG_INFINITY);
        let (mut p_lo, mut p_hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for point in piece.hull() {
            let q = point + shift - path.origin;
            let (g, p) = (path.across.dot(q), path.along.dot(q));
            across[count] = g;
            count += 1;
            g_lo = smaller_exact(
                g_lo,
                g,
                "values of the coefficients of one piece, the least of which bounds it",
            );
            g_hi = larger_exact(
                g_hi,
                g,
                "values of the coefficients of one piece, the greatest of which bounds it",
            );
            p_lo = smaller_exact(
                p_lo,
                p,
                "positions of the coefficients of one piece, the least of which bounds it",
            );
            p_hi = larger_exact(
                p_hi,
                p,
                "positions of the coefficients of one piece, the greatest of which bounds it",
            );
        }
        let near = path.near();
        let (first, last) = path.along_ends;
        // The hull holds the piece: beyond the tolerance of the line, or of the ends along it, nothing of it meets the
        // segment. A crossing that was entering the band then does not go on.
        if Path::beyond(g_lo, near)
            || Path::beyond(-g_hi, near)
            || Path::beyond(p_lo, last + near)
            || Path::beyond(first - near, p_hi)
        {
            return self.entering.is_none();
        }
        // A piece that stays within the clear distance of the line has nothing to cross it by, however it is cut.
        if path.side(g_lo) != Comparison::Less && path.side(g_hi) != Comparison::Greater {
            return false;
        }
        let steps = || (1..count).map(|k| across[k] - across[k - 1]);
        let rising = steps().all(|d| classify(d, PROJECTION_TARGET) != Comparison::Less);
        let falling = steps().all(|d| classify(d, PROJECTION_TARGET) != Comparison::Greater);
        if rising == falling {
            // A bend, or a piece that is flat: cut in two where a piece is bent.
            if rising || depth >= CROSSING_HALVINGS {
                return false;
            }
            let (a, b) = piece.range();
            let middle = a + (b - a) / 2.0;
            return self.piece(&piece.subdivided(a, middle), shift, depth + 1)
                && self.piece(&piece.subdivided(middle, b), shift, depth + 1);
        }
        // The values of g along the piece as a rise, whichever way it runs.
        let sign = if rising { 1.0 } else { -1.0 };
        let (from, to) = (sign * across[0], sign * across[count - 1]);
        match (path.side(from), path.side(to), self.entering.take()) {
            (Comparison::Less, Comparison::Greater, None) => self.cross(piece, shift),
            (Comparison::Less, Comparison::Within, None) => {
                self.entering = Some(Entering {
                    piece: *piece,
                    shift,
                    rising,
                    end: across[count - 1],
                });
                true
            }
            (Comparison::Within, Comparison::Greater, Some(before)) if before.rising == rising => {
                let joined = equal_exact(
                    &before.piece.range().1,
                    &piece.range().0,
                    "the end of a piece and the start of the next, bounds that are copies of one number",
                );
                // The crossing lies in the piece before where g has reached the line at the joint, else in this one.
                let reached = if rising { before.end } else { -before.end };
                let before_joint = compare_exact(
                    reached,
                    0.0,
                    "the value of g at the joint against the line: at it the root is the joint",
                ) != Ordering::Less;
                joined
                    && if before_joint {
                        self.cross(&before.piece, before.shift)
                    } else {
                        self.cross(piece, shift)
                    }
            }
            _ => false,
        }
    }

    /// The crossing of the monotone `piece`, moved by `shift`, whose values of g at its ends lie on opposite sides of
    /// the line (at the joint of two pieces one may lie on it), kept in `found` if the segment reaches it
    /// ([`Path::reaches`]). False where that is not decided.
    fn cross(&mut self, piece: &Segment<Vec2>, shift: Vec2) -> bool {
        let path = self.path;
        let (a, b) = piece.range();
        let signed = |t: f64| {
            let (point, slope) = piece.value_and_derivative(t);
            (path.across.dot(point + shift - path.origin), path.across.dot(slope))
        };
        let Some(root) = root_between(signed, (a, signed(a).0), (b, signed(b).0)) else {
            return false;
        };
        let (point, slope) = piece.value_and_derivative(root);
        let point = point + shift;
        let speed = slope.length();
        // A curve at a standstill has no angle to cross at.
        if compare_exact(
            speed,
            0.0,
            "the speed of a curve at a crossing, nothing to divide by at zero",
        ) != Ordering::Greater
        {
            return false;
        }
        let sine = path.across.dot(slope).abs() / speed;
        let position = path.along.dot(point - path.origin);
        let Some(parameter) = path.reaches(position, sine) else {
            return false;
        };
        if let Some(t) = parameter {
            let at = path.origin + path.along * (path.speed * t);
            self.found.push(CurvePoint {
                t,
                s: root,
                position: Vec3::new(at.x, at.y, 0.0),
                contact: Contact::Transversal,
            });
        }
        true
    }
}

/// The most steps of the search for the root of a monotone piece ([`root_between`]): Newton's steps from the root of the
/// chord reach the parameter resolution in a handful of steps on a smooth monotone piece, and a step that leaves the
/// bracket halves it, which reaches the resolution in about 53 halvings; the rest is margin for a derivative that is
/// nearly zero over the stretch.
const ROOT_STEPS: usize = 100;

/// The root of `f` between `a` and `b`, where its values `fa` and `fb` have opposite signs (or one is zero), to the
/// parameter resolution: `f` gives its value and its slope; Newton's step from the root of the chord, and the middle of
/// the bracket wherever the step leaves it; the root is found where the step is shorter than the resolution. Not to the
/// target of the projections: a crossing of the path at a flat angle lies as far from the root of g, along the path,
/// as the value of g there divided by the sine of the angle, and where a crossing lies within the tolerance of the start
/// of the path decides which side of it the path has begun. Empty where the values do not have opposite signs or the
/// steps do not end within [`ROOT_STEPS`].
///
/// # Cost
/// One evaluation of `f` per step, a handful for a smooth monotone function; no allocation.
fn root_between(f: impl Fn(f64) -> (f64, f64), (a, fa): (f64, f64), (b, fb): (f64, f64)) -> Option<f64> {
    let sign = |v: f64| {
        compare_exact(
            v,
            0.0,
            "the value of a function against zero: its sign is the side of the root",
        )
    };
    match (sign(fa), sign(fb)) {
        (Ordering::Equal, _) => return Some(a),
        (_, Ordering::Equal) => return Some(b),
        (x, y) if x == y => return None,
        _ => {}
    }
    // f is negative at `below` and positive at `above`.
    let (mut below, mut above) = if sign(fa) == Ordering::Less { (a, b) } else { (b, a) };
    let mut x = a + (b - a) * (fa / (fa - fb));
    for _ in 0..ROOT_STEPS {
        let (value, slope) = f(x);
        match sign(value) {
            Ordering::Equal => return Some(x),
            Ordering::Less => below = x,
            Ordering::Greater => above = x,
        }
        let (lo, hi) = (
            smaller_exact(below, above, "the ends of a bracket, ordered"),
            larger_exact(below, above, "the ends of a bracket, ordered"),
        );
        let newton = x - value / slope;
        // A step shorter than the resolution is the root, whether or not it lies in the bracket the rounding left.
        if same_parameter(newton, x) {
            return Some(newton);
        }
        let inside = compare_exact(
            newton,
            lo,
            "a Newton step against the bracket: on its end it has not moved in",
        ) == Ordering::Greater
            && compare_exact(
                newton,
                hi,
                "a Newton step against the bracket: on its end it has not moved in",
            ) == Ordering::Less;
        x = if inside { newton } else { lo + (hi - lo) / 2.0 };
        if same_parameter(below, above) {
            return Some(x);
        }
    }
    None
}

/// The intersection of the segment of `line` over [t0, t1] with the curve `b` over [s0, s1] in the parameter plane, if
/// every part of `b` that comes within the tolerance of the segment is a clean crossing of it, as the module
/// explains: the points where it crosses, ascending by t, each transversal, and no section. Empty where any part is not
/// (the answer then is the general way's) and for a curve that is no piecewise polynomial.
///
/// # Preconditions
/// `line` is a line of the parameter plane; the ranges are ordered; `tol` is positive. Where they are not (or are not
/// finite) the answer is empty, for the general way to refuse.
///
/// # Cost
/// O(degree) per piece of `b` that is far from the segment; O(degree²) for each that crosses it; a few halvings of a
/// piece that has a bend near the line. No allocation for a curve that does not meet the segment.
pub(crate) fn clean_crossings(
    line: &Line2,
    (t0, t1): (f64, f64),
    b: &PCurve,
    (s0, s1): (f64, f64),
    tol: f64,
) -> Option<CurveIntersection> {
    if !is_segment_question((t0, t1), (s0, s1), tol) {
        return None;
    }
    let path = Path::new(line, (t0, t1), tol);
    let mut scan = Scan {
        path: &path,
        found: Vec::new(),
        entering: None,
    };
    let mut clean = true;
    let complete = b.bernstein_pieces(s0, s1, |piece, shift| {
        clean = clean && scan.piece(piece, shift, 0);
    });
    // A crossing that entered the band at the end of the last piece goes on beyond the curve: not clean.
    if !(complete && clean && scan.entering.is_none()) {
        return None;
    }
    let found = scan.found;
    let mut points = found;
    points.sort_by(|x, y| {
        compare_exact(
            x.t,
            y.t,
            "parameters of crossings, sorted exactly: a tolerance would not be transitive",
        )
    });
    // Two crossings that close are a bend of the curve at the scale of the tolerance: one meeting to the general way.
    let apart = points
        .windows(2)
        .all(|w| !w[0].position.coincides(w[1].position, CLOSE_CROSSINGS * path.clear()));
    apart.then_some(CurveIntersection {
        points,
        overlaps: Vec::new(),
    })
}

/// True if the curve `b` over [s0, s1] surely runs along the segment of `line` over [t0, t1]: every coefficient of its
/// pieces lies within the tolerance of the line, and by the positions of its two ends along the line it has a stretch
/// in common with the segment that is longer than the clear distance. The curve is continuous, so over that stretch
/// each of both has a point of the other within the tolerance beside it, and the stretch ends where one of the ranges
/// ends: a section, as [`crate::curve_curve`] defines one. False where this does not decide it, and for a curve that is
/// no piecewise polynomial, which may run along the segment all the same.
///
/// # Preconditions
/// As for [`clean_crossings`]; where they do not hold the answer is false.
///
/// # Cost
/// O(degree) per piece of `b` up to the first that leaves the tolerance; no allocation.
pub(crate) fn lies_along(line: &Line2, (t0, t1): (f64, f64), b: &PCurve, (s0, s1): (f64, f64), tol: f64) -> bool {
    if !is_segment_question((t0, t1), (s0, s1), tol) {
        return false;
    }
    let path = Path::new(line, (t0, t1), tol);
    let mut within = true;
    // The positions along the line of the start of the first piece and of the end of the last one.
    let mut ends: Option<(f64, f64)> = None;
    let complete = b.bernstein_pieces(s0, s1, |piece, shift| {
        if !within {
            return;
        }
        for point in piece.hull() {
            let q = point + shift - path.origin;
            within = within
                && compare_with_tolerance(path.across.dot(q).abs(), path.tol, PROJECTION_TARGET) == Comparison::Less;
            let position = path.along.dot(q);
            ends = Some((ends.map_or(position, |(start, _)| start), position));
        }
    });
    complete
        && within
        && ends.is_some_and(|(start, end)| {
            let (first, last) = path.along_ends;
            let low = smaller_exact(
                start,
                end,
                "the ends of one curve along a line, the lower of which starts it",
            );
            let high = larger_exact(
                start,
                end,
                "the ends of one curve along a line, the higher of which ends it",
            );
            let from = larger_exact(
                low,
                first,
                "starts of two stretches, the later of which starts what they share",
            );
            let to = smaller_exact(
                high,
                last,
                "ends of two stretches, the earlier of which ends what they share",
            );
            compare_with_tolerance(to - from, path.clear(), PROJECTION_TARGET) == Comparison::Greater
        })
}

/// True if an end of a piece of the curve `b` over [s0, s1] lies within the tolerance of the segment of `line` over
/// [t0, t1]: a point of the curve, so the two surely come within the tolerance of each other there. False where no such
/// point does, which says nothing about the curve between them, and for a curve that is no piecewise polynomial.
///
/// # Preconditions
/// As for [`clean_crossings`]; where they do not hold the answer is false.
///
/// # Cost
/// O(1) per piece of `b` up to the first such point, and the pieces; no allocation.
pub(crate) fn passes_within(line: &Line2, (t0, t1): (f64, f64), b: &PCurve, (s0, s1): (f64, f64), tol: f64) -> bool {
    if !is_segment_question((t0, t1), (s0, s1), tol) {
        return false;
    }
    let path = Path::new(line, (t0, t1), tol);
    let (first, last) = path.along_ends;
    let is_near = |point: Vec2| {
        let q = point - path.origin;
        let position = path.along.dot(q);
        // Beside the segment, not beyond an end of it, where the distance is that across the line.
        let beside = |from: f64, to: f64| {
            compare_exact(
                from,
                to,
                "a position along a line against an end of a segment: at it the point is beside it",
            ) != Ordering::Greater
        };
        beside(first, position)
            && beside(position, last)
            && compare_with_tolerance(path.across.dot(q).abs(), path.tol, PROJECTION_TARGET) == Comparison::Less
    };
    let mut found = false;
    b.bernstein_pieces(s0, s1, |piece, shift| {
        let mut hull = piece.hull();
        let ends = [hull.next(), hull.last()];
        found = found || ends.into_iter().flatten().any(|end| is_near(end + shift));
    });
    found
}

/// Whether the ranges of a segment and a curve and the tolerance are as the questions of this module need
/// them: the ranges ordered and finite, the tolerance positive.
fn is_segment_question((t0, t1): (f64, f64), (s0, s1): (f64, f64), tol: f64) -> bool {
    let ordered = |a: f64, b: f64| {
        compare_exact(a, b, "the ends of a range as given: the order is a precondition") != Ordering::Greater
    };
    ordered(t0, t1)
        && ordered(s0, s1)
        && is_finite_range(t0, t1)
        && is_finite_range(s0, s1)
        && compare_exact(tol, 0.0, "a tolerance as given: positive is a precondition") == Ordering::Greater
}

/// The parameter in [a, b] at which the coordinate `k` of `curve` (0 for u, 1 for v) is `value`, where the curve is one
/// polynomial over the range and the coordinate is monotone on it by its coefficients: an end of the range where the
/// coordinate is within `tol` of the value there, else the place where it passes it, and none where it stays on one side.
/// Empty where this does not decide: for a bend, a stretch that lies within `tol` of the value from end to end, and a
/// curve that is no polynomial over the range.
///
/// # Preconditions
/// a ≤ b, both finite; `k` < 2; `tol` > 0.
///
/// # Returns
/// Empty if not decided, otherwise whether and where the coordinate takes the value.
///
/// # Cost
/// O(degree) for the coefficients, and a root search ([`root_between`]) where the value is passed inside the range.
pub(crate) fn coordinate_meeting(
    curve: &PCurve,
    (a, b): (f64, f64),
    k: usize,
    value: f64,
    tol: f64,
) -> Option<Option<f64>> {
    let (mut pieces, mut met) = (0, None);
    let complete = curve.bernstein_pieces(a, b, |piece, shift| {
        pieces += 1;
        met = piece_meeting(piece, k, value - shift.component(k), tol);
    });
    met.filter(|_| complete && pieces == 1)
}

/// [`coordinate_meeting`] for one piece in Bernstein form.
fn piece_meeting(piece: &Segment<Vec2>, k: usize, value: f64, tol: f64) -> Option<Option<f64>> {
    if piece.is_rational() {
        return None;
    }
    let mut above = piece.hull().map(|point| point.component(k) - value);
    let first = above.next()?;
    let (mut last, mut rises, mut falls) = (first, false, false);
    for next in above {
        match compare_exact(
            next,
            last,
            "coefficients of one polynomial in a row: rounding that turns one round leaves the piece undecided",
        ) {
            Ordering::Less => falls = true,
            Ordering::Greater => rises = true,
            Ordering::Equal => {}
        }
        last = next;
    }
    if rises == falls {
        return None;
    }
    let (a, b) = piece.range();
    match (classify(first, tol), classify(last, tol)) {
        (Comparison::Within, Comparison::Within) => None,
        (Comparison::Within, _) => Some(Some(a)),
        (_, Comparison::Within) => Some(Some(b)),
        (Comparison::Less, Comparison::Less) | (Comparison::Greater, Comparison::Greater) => Some(None),
        (Comparison::Less, Comparison::Greater) | (Comparison::Greater, Comparison::Less) => {
            let signed = |t: f64| {
                let (point, slope) = piece.value_and_derivative(t);
                (point.component(k) - value, slope.component(k))
            };
            root_between(signed, (a, first), (b, last)).map(Some)
        }
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use pm_geometry::{Circle2, Frame2, KnotVector, NurbsCurve2, PCurveEval};
    use pm_numerics::{LINEAR_RESOLUTION, sin};

    use super::*;
    use crate::PreparedPCurve;
    use crate::curve_curve::intersect_prepared_general;

    const TOL: f64 = LINEAR_RESOLUTION;

    /// How far the parameters of a crossing of the clean way may lie from those of the general way: the general way
    /// finds them to the target of its projections, about a hundredth of the tolerance.
    const SAME: f64 = TOL / 10.0;

    /// A cubic NURBS curve in the plane through the control points `points`, uniform clamped knots; empty where the
    /// points do not make a regular curve.
    fn try_cubic(points: Vec<Vec2>) -> Option<PCurve> {
        let last = (points.len() - 3) as f64;
        let mut knots = vec![0.0; 4];
        knots.extend((1..points.len() - 3).map(|k| k as f64));
        knots.extend([last; 4]);
        let knots = KnotVector::new(3, knots, false).expect("uniform clamped knots");
        let curve = NurbsCurve2::new(Arc::new(knots), points, Vec::new()).ok()?;
        Some(PCurve::Nurbs2(Arc::new(curve)))
    }

    /// [`try_cubic`] of control points known to make a regular curve.
    fn cubic(points: Vec<Vec2>) -> PCurve {
        try_cubic(points).expect("a regular cubic")
    }

    /// The range of the knots of `curve`.
    fn range_of(curve: &PCurve) -> (f64, f64) {
        let PCurve::Nurbs2(nurbs) = curve else {
            panic!("a NURBS curve");
        };
        nurbs.knots().range()
    }

    /// The segment from `from` to `to`: its line with the unit direction, and the range of its length.
    fn segment(from: Vec2, to: Vec2) -> (Line2, (f64, f64)) {
        let d = to - from;
        (Line2::new(from, d * (1.0 / d.length())), (0.0, d.length()))
    }

    /// The general way over the same ranges.
    fn general(line: &Line2, range: (f64, f64), b: &PCurve, other: (f64, f64)) -> CurveIntersection {
        intersect_prepared_general(
            &PCurve::Line2(*line),
            range,
            &PreparedPCurve::new(b.clone(), other.0, other.1),
            TOL,
        )
        .expect("converges")
    }

    #[test]
    fn a_curve_that_lies_along_a_segment_is_a_section_to_the_general_way() {
        // Curves of length 9 of seven spans and of one, that wave about a line in an oblique direction, by shares of
        // the tolerance below and above it, against segments of the line that hold the curve, lie inside it, down to a
        // few tolerances long, overhang it at an end down to a few tolerances, or miss it. The general way alone takes
        // the short ones for a crossing at an end of the segment.
        let along = Vec2::new(0.8, 0.6);
        let across = Vec2::new(-0.6, 0.8);
        let origin = Vec2::new(2.0, -1.0);
        let clear = CONTACT_PROBE_FACTOR * TOL;
        let segments = [
            (-1.0, 10.0),
            (0.0, 9.0),
            (3.0, 4.5),
            (3.1, 3.1 + 100.0 * TOL),
            (3.1, 3.1 + 2.0 * clear),
            (3.1, 3.1 + 0.5 * clear),
            (4.0, 12.0),
            (8.0, 12.0),
            (8.0, 9.5),
            (9.0 - 3.0 * clear, 9.0 + clear),
            (9.0 - 3.0 * clear, 11.0),
            (9.0 - 0.5 * clear, 11.0),
            (9.5, 11.0),
        ];
        let (mut decided, mut left, mut near) = (0, 0, 0);
        for (wave, seed, count) in [0.0, 0.3, 0.9, 1.1, 3.0, 40.0]
            .into_iter()
            .flat_map(|wave| (0..5).flat_map(move |seed| [10, 4].map(|count| (wave, seed, count))))
        {
            let points = (0..count).map(|k| {
                let height = wave * TOL * sin(2.4 * f64::from(k * (seed + 1)) + f64::from(seed));
                origin + along * (9.0 * f64::from(k) / f64::from(count - 1)) + across * height
            });
            let curve = cubic(points.collect());
            let other = range_of(&curve);
            for (from, to) in segments {
                let (line, range) = segment(origin + along * from, origin + along * to);
                let case = format!("wave {wave}, seed {seed}, {count} points, [{from}, {to}]");
                let common = f64::min(to, 9.0) - f64::max(from, 0.0);
                let prepared = PreparedPCurve::new(curve.clone(), other.0, other.1);
                let path = PCurve::Line2(line);
                let found = crate::curve_curve::intersect_prepared(&path, range, &prepared, TOL).expect("converges");
                if lies_along(&line, range, &curve, other, TOL) {
                    decided += 1;
                    let [section] = found.overlaps.as_slice() else {
                        panic!("{case}: one section, got {found:?}");
                    };
                    assert!(
                        (section.t1 - section.t0 - common).abs() < 3.0 * TOL,
                        "{case}: {section:?}"
                    );
                } else {
                    left += 1;
                    // What clearly runs along the segment is decided.
                    assert!(wave > 0.9 || common < 1.1 * clear, "not decided: {case}");
                }
                // Where the general way decides and finds a section it stays the same one.
                let whole = general(&line, range, &curve, other);
                if !whole.overlaps.is_empty() && clean_crossings(&line, range, &curve, other, TOL).is_none() {
                    assert_eq!(found, whole, "{case}");
                }
                let meets = !(found.points.is_empty() && found.overlaps.is_empty());
                assert_eq!(
                    crate::curve_curve::touches(&path, range, &prepared, TOL),
                    meets,
                    "{case}"
                );
                near += usize::from(passes_within(&line, range, &curve, other, TOL));
            }
        }
        assert!(
            decided > 200 && left > 200 && near > 200,
            "{decided} decided, {left} left, {near} near"
        );
    }

    #[test]
    fn a_curve_near_a_segment_touches_it_by_an_end_of_a_piece_or_between_them() {
        let (line, range) = segment(Vec2::ZERO, Vec2::new(5.0, 0.0));
        let asked = |curve: &PCurve| {
            let (other, path) = (range_of(curve), PCurve::Line2(line));
            let prepared = PreparedPCurve::new(curve.clone(), other.0, other.1);
            let found = crate::curve_curve::intersect_prepared(&path, range, &prepared, TOL).expect("converges");
            let touches = crate::curve_curve::touches(&path, range, &prepared, TOL);
            assert_eq!(
                touches,
                !(found.points.is_empty() && found.overlaps.is_empty()),
                "{found:?}"
            );
            (passes_within(&line, range, curve, other, TOL), touches)
        };
        // Leaves the segment at its start along it, by the third power of the way: the ends of the first pieces lie on
        // it.
        let cube = |x: f64| x * x * x;
        let leaving = (0..12).map(|k| Vec2::new(0.5 * f64::from(k), 1e-4 * cube(f64::from((k - 2).max(0)))));
        assert_eq!(asked(&cubic(leaving.collect())), (true, true));
        // One piece that comes down to half the tolerance above the segment in its middle, its ends far above.
        let low = |least: f64| {
            let lift = -4.0 * least / 3.0;
            cubic(vec![
                Vec2::new(1.0, 1.0),
                Vec2::new(2.0, -1.0 / 3.0 - lift),
                Vec2::new(3.0, -1.0 / 3.0 - lift),
                Vec2::new(4.0, 1.0),
            ])
        };
        assert_eq!(asked(&low(0.5 * TOL)), (false, true));
        assert_eq!(asked(&low(3.0 * TOL)), (false, false));
        // Beyond the end of the segment nothing of it is beside.
        let beyond = cubic((0..5).map(|k| Vec2::new(5.5 + f64::from(k), 0.0)).collect());
        assert_eq!(asked(&beyond), (false, false));
    }

    #[test]
    fn a_curve_that_leaves_the_line_or_is_no_polynomial_is_not_said_to_lie_along_it() {
        let straight = cubic((0..6).map(|k| Vec2::new(f64::from(k), 0.0)).collect());
        let bent = cubic(
            (0..6)
                .map(|k| Vec2::new(f64::from(k), if k == 5 { 0.1 } else { 0.0 }))
                .collect(),
        );
        let (line, range) = segment(Vec2::ZERO, Vec2::new(5.0, 0.0));
        let asked = |b: &PCurve| lies_along(&line, range, b, range_of(b), TOL);
        assert!(asked(&straight) && !asked(&bent));
        // Its first part alone lies on the line.
        assert!(lies_along(&line, range, &bent, (0.0, 0.5), TOL));
        let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 1e9));
        assert!(!lies_along(&line, range, &circle, (0.0, 1e-9), TOL));
        // Ranges and tolerances that are none.
        assert!(!lies_along(&line, (1.0, 0.0), &straight, range_of(&straight), TOL));
        assert!(!lies_along(&line, range, &straight, range_of(&straight), 0.0));
    }

    #[test]
    fn a_coordinate_takes_a_value_where_the_general_way_meets_its_line() {
        // A curve that winds along u and along v: each of its knot intervals against lines of either direction, at the
        // values the coordinate has at its ends and at places inside, and beyond the interval.
        let curve = cubic(
            [
                (0.0, 0.0),
                (1.0, 2.0),
                (2.5, 2.5),
                (4.0, 0.5),
                (4.5, -1.0),
                (3.0, -2.0),
                (1.0, -1.5),
                (0.5, 0.5),
            ]
            .map(|(x, y)| Vec2::new(x, y))
            .to_vec(),
        );
        let (lo, hi) = range_of(&curve);
        let (mut decided, mut met_at_an_end, mut passed, mut missed) = (0, 0, 0, 0);
        for span in curve.spans(lo, hi).windows(2) {
            let (a, b) = (span[0], span[1]);
            for k in 0..2 {
                let at = |share: f64| curve.eval(a + (b - a) * share).component(k);
                for value in [
                    at(0.0),
                    at(0.1),
                    at(0.5),
                    at(0.8),
                    at(1.0),
                    at(0.0) - 9.0,
                    at(1.0) + 9.0,
                ] {
                    let Some(met) = coordinate_meeting(&curve, (a, b), k, value, TOL) else {
                        continue;
                    };
                    decided += 1;
                    let (origin, along) = if k == 0 {
                        (Vec2::new(value, 0.0), Vec2::Y)
                    } else {
                        (Vec2::new(0.0, value), Vec2::X)
                    };
                    let general = general(&Line2::new(origin, along), (-10.0, 10.0), &curve, (a, b));
                    assert!(general.overlaps.is_empty());
                    match met {
                        None => {
                            assert!(general.points.is_empty(), "{general:?}");
                            missed += 1;
                        }
                        Some(t) => {
                            let [point] = general.points[..] else {
                                panic!("one meeting at {t}: {general:?}");
                            };
                            // As far apart as the coordinate moves within the tolerance there.
                            let gap = (curve.eval(point.s) - curve.eval(t)).component(k).abs();
                            assert!(gap <= 2.0 * TOL, "{t} against {}", point.s);
                            if equal_exact(&t, &a, "a copy") || equal_exact(&t, &b, "a copy") {
                                met_at_an_end += 1;
                            } else {
                                passed += 1;
                            }
                        }
                    }
                }
            }
        }
        assert!(decided >= 40 && met_at_an_end >= 10 && passed >= 15 && missed >= 10);
    }

    #[test]
    fn a_coordinate_that_is_not_proven_monotone_is_left_to_the_general_way() {
        // v bends back over the range, stays at one value, or belongs to a circle; and a range over a knot has two pieces.
        let bend = cubic(
            [(0.0, 0.0), (1.0, 1.0), (2.0, 1.0), (3.0, 0.0)]
                .map(|(x, y)| Vec2::new(x, y))
                .to_vec(),
        );
        assert_eq!(coordinate_meeting(&bend, (0.0, 1.0), 1, 0.5, TOL), None);
        assert!(coordinate_meeting(&bend, (0.0, 1.0), 0, 1.5, TOL).is_some_and(|met| met.is_some()));
        assert!(
            coordinate_meeting(&bend, (0.0, 0.4), 1, 0.5, TOL).is_some(),
            "before the bend"
        );
        let flat = PCurve::Line2(Line2::new(Vec2::new(0.0, 2.0), Vec2::X));
        assert_eq!(coordinate_meeting(&flat, (0.0, 1.0), 1, 2.0, TOL), None);
        assert_eq!(coordinate_meeting(&flat, (0.0, 4.0), 0, 3.0, TOL), Some(Some(3.0)));
        assert_eq!(
            coordinate_meeting(&flat, (0.0, 4.0), 0, 4.0 + TOL / 2.0, TOL),
            Some(Some(4.0))
        );
        assert_eq!(coordinate_meeting(&flat, (0.0, 4.0), 0, 5.0, TOL), Some(None));
        let axes = Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y);
        let circle = PCurve::Circle2(Circle2::new(axes, 1.0));
        assert_eq!(coordinate_meeting(&circle, (0.0, 1.0), 1, 0.5, TOL), None);
        let two = cubic((0..5).map(|k| Vec2::new(f64::from(k), 0.5 * f64::from(k))).collect());
        assert_eq!(coordinate_meeting(&two, (0.0, 2.0), 0, 2.0, TOL), None);
    }

    /// Asserts that the clean way and the general way meet in the same points.
    fn agree(clean: &CurveIntersection, general: &CurveIntersection) {
        assert!(
            clean.overlaps.is_empty() && general.overlaps.is_empty(),
            "{clean:?} {general:?}"
        );
        assert_eq!(clean.points.len(), general.points.len(), "{clean:?} {general:?}");
        for (c, g) in clean.points.iter().zip(&general.points) {
            assert!((c.t - g.t).abs() <= SAME && (c.s - g.s).abs() <= SAME, "{c:?} {g:?}");
            assert!(c.position.dist(g.position) <= SAME, "{c:?} {g:?}");
            assert_eq!(c.contact, g.contact, "{c:?} {g:?}");
        }
    }

    /// An S bend of two spans across v = 0.
    fn bend() -> PCurve {
        cubic(
            [
                (0.0, 2.0),
                (2.0, -2.0),
                (4.0, 3.0),
                (6.0, -3.0),
                (8.0, 2.0),
                (10.0, -1.0),
            ]
            .into_iter()
            .map(|(u, v)| Vec2::new(u, v))
            .collect(),
        )
    }

    #[test]
    fn a_segment_across_a_bend_crosses_it_where_the_general_way_finds_it() {
        let curve = bend();
        let range = range_of(&curve);
        for (from, to, crossings) in [
            (Vec2::new(-1.0, 0.0), Vec2::new(11.0, 0.3), 5),
            (Vec2::new(3.1, -6.0), Vec2::new(3.2, 6.0), 1),
            (Vec2::new(0.0, 4.0), Vec2::new(10.0, 4.5), 0),
            (Vec2::new(4.0, -5.0), Vec2::new(4.0, -4.0), 0),
        ] {
            let (line, ends) = segment(from, to);
            let clean = clean_crossings(&line, ends, &curve, range, TOL).expect("a clean crossing");
            assert_eq!(clean.points.len(), crossings, "{clean:?}");
            agree(&clean, &general(&line, ends, &curve, range));
        }
    }

    #[test]
    fn the_parameter_of_a_crossing_is_that_of_the_segment_whatever_the_length_of_its_direction() {
        let curve = bend();
        let range = range_of(&curve);
        let (unit, ends) = segment(Vec2::new(3.1, -6.0), Vec2::new(3.2, 6.0));
        let fast = Line2::new(unit.origin(), unit.direction() * 4.0);
        let scaled = (ends.0 / 4.0, ends.1 / 4.0);
        let a = clean_crossings(&unit, ends, &curve, range, TOL).expect("clean");
        let b = clean_crossings(&fast, scaled, &curve, range, TOL).expect("clean");
        assert_eq!((a.points.len(), b.points.len()), (1, 1));
        assert!((a.points[0].t - 4.0 * b.points[0].t).abs() <= SAME, "{a:?} {b:?}");
        assert!((a.points[0].s - b.points[0].s).abs() <= SAME, "{a:?} {b:?}");
        assert!(a.points[0].position.dist(b.points[0].position) <= SAME, "{a:?} {b:?}");
    }

    /// A deterministic sequence of numbers in [0, 1): the splitmix64 generator.
    struct Numbers(u64);

    impl Numbers {
        fn next(&mut self) -> f64 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
        }

        fn point(&mut self) -> Vec2 {
            Vec2::new(10.0 * self.next(), 10.0 * self.next())
        }
    }

    #[test]
    fn where_the_clean_way_answers_it_answers_as_the_general_way_does() {
        let mut numbers = Numbers(7);
        let (mut answered, mut crossed) = (0, 0);
        for _ in 0..400 {
            let points = 4 + (numbers.next() * 5.0) as usize;
            let Some(curve) = try_cubic((0..points).map(|_| numbers.point()).collect()) else {
                continue;
            };
            let range = range_of(&curve);
            let (from, to) = (numbers.point(), numbers.point());
            if (to - from).length() <= 1.0 {
                continue;
            }
            let (line, ends) = segment(from, to);
            let Some(clean) = clean_crossings(&line, ends, &curve, range, TOL) else {
                continue;
            };
            agree(&clean, &general(&line, ends, &curve, range));
            answered += 1;
            crossed += clean.points.len();
        }
        // The general way is the exception: random curves and segments cross cleanly almost always.
        assert!(answered >= 380, "answered {answered} of 400");
        assert!(crossed >= 200, "crossings {crossed}");
    }

    #[test]
    fn a_line_as_the_curve_crosses_cleanly_unless_it_runs_along_the_segment() {
        let across = PCurve::Line2(Line2::new(Vec2::new(1.0, -1.0), Vec2::new(0.0, 1.0)));
        let (line, ends) = segment(Vec2::ZERO, Vec2::new(4.0, 0.0));
        let clean = clean_crossings(&line, ends, &across, (0.0, 2.0), TOL).expect("a crossing");
        agree(&clean, &general(&line, ends, &across, (0.0, 2.0)));
        assert_eq!(clean.points.len(), 1);
        // Beside it, farther than the tolerance: no meeting, which is an answer too.
        let beside = PCurve::Line2(Line2::new(Vec2::new(0.0, 3.0 * TOL), Vec2::new(1.0, 0.0)));
        let nothing = clean_crossings(&line, ends, &beside, (0.0, 4.0), TOL).expect("beside");
        assert!(nothing.points.is_empty() && nothing.overlaps.is_empty());
        // Along it, or within the tolerance of it: a section, for the general way.
        for offset in [0.0, TOL / 2.0, TOL] {
            let along = PCurve::Line2(Line2::new(Vec2::new(0.0, offset), Vec2::new(1.0, 0.0)));
            assert!(
                clean_crossings(&line, ends, &along, (0.0, 4.0), TOL).is_none(),
                "{offset}"
            );
        }
    }

    #[test]
    fn a_touch_a_corner_and_a_curve_ending_on_the_segment_are_left_to_the_general_way() {
        // A parabola whose vertex lies on the line v = 0: a touch.
        let touching = cubic(
            [(0.0, 1.0), (2.0, -1.0), (4.0, -1.0), (6.0, 1.0)]
                .into_iter()
                .map(|(u, v)| Vec2::new(u, v))
                .collect(),
        );
        let (line, ends) = segment(Vec2::new(-1.0, -0.5), Vec2::new(7.0, -0.5));
        assert!(clean_crossings(&line, ends, &touching, range_of(&touching), TOL).is_none());
        // A curve that ends on the line of the segment: the end is within the clear distance of it.
        let ending = cubic(
            [(1.0, 1.0), (2.0, 0.5), (3.0, 0.2), (4.0, 0.0)]
                .into_iter()
                .map(|(u, v)| Vec2::new(u, v))
                .collect(),
        );
        let (line, ends) = segment(Vec2::new(0.0, 0.0), Vec2::new(8.0, 0.0));
        assert!(clean_crossings(&line, ends, &ending, range_of(&ending), TOL).is_none());
        // A curve that runs along the segment over a stretch, then leaves it.
        let along = cubic(
            [(0.0, 0.0), (2.0, 0.0), (4.0, 0.0), (6.0, 0.0), (8.0, 0.0), (9.0, 3.0)]
                .into_iter()
                .map(|(u, v)| Vec2::new(u, v))
                .collect(),
        );
        assert!(clean_crossings(&line, ends, &along, range_of(&along), TOL).is_none());
    }

    #[test]
    fn a_crossing_beyond_the_end_of_the_segment_meets_it_where_the_curve_passes_within_the_tolerance() {
        let upright = PCurve::Line2(Line2::new(Vec2::new(4.0, -1.0), Vec2::new(0.0, 1.0)));
        // A segment from 0 that ends before the crossing at u = 4, or beyond it, at a right angle: the curve meets the
        // segment where it passes within the tolerance of its end.
        for (end, meets) in [
            (4.0 + TOL / 10.0, true),
            (4.0 - TOL / 10.0, true),
            (4.0 - 0.8 * TOL, true),
            (4.0 - 1.2 * TOL, false),
            (4.0 - 10.0 * TOL, false),
        ] {
            let (line, ends) = segment(Vec2::ZERO, Vec2::new(end, 0.0));
            let clean = clean_crossings(&line, ends, &upright, (0.0, 2.0), TOL);
            let reference = general(&line, ends, &upright, (0.0, 2.0));
            assert_eq!(reference.points.len() == 1, meets, "{end} {reference:?}");
            if let Some(clean) = clean {
                agree(&clean, &reference);
            }
        }
        // Well beyond it, in the middle between within and beyond, and for a crossing at a flat angle (a reach of ten
        // tolerances for the sine 0.1): decided or left, never wrong.
        let flat = PCurve::Line2(Line2::new(Vec2::new(4.0, -0.1), Vec2::new(1.0, 0.1)));
        for end in [3.0, 3.99, 3.9999, 4.0, 4.0001, 4.01, 4.1, 5.0] {
            let (line, ends) = segment(Vec2::ZERO, Vec2::new(end, 0.0));
            let reference = general(&line, ends, &flat, (0.0, 2.0));
            if let Some(clean) = clean_crossings(&line, ends, &flat, (0.0, 2.0), TOL) {
                agree(&clean, &reference);
            }
        }
    }

    #[test]
    fn a_crossing_at_the_joint_of_two_pieces_is_found_as_one_from_either_side_of_it() {
        let curve = bend();
        let range = range_of(&curve);
        let joints = [1.0, 2.0];
        // Vertical segments through the point of the curve at a joint, and beside it by a fraction of the tolerance
        // on either side along the curve, so that the root lies in the piece before the joint, at it, or after it.
        for joint in joints {
            let at = curve.eval(joint);
            for offset in [-3.0 * TOL, -0.5 * TOL, 0.0, 0.5 * TOL, 3.0 * TOL] {
                let (line, ends) = segment(Vec2::new(at.x + offset, -9.0), Vec2::new(at.x + offset, 9.0));
                let reference = general(&line, ends, &curve, range);
                let clean = clean_crossings(&line, ends, &curve, range, TOL).expect("a crossing over a joint is clean");
                agree(&clean, &reference);
            }
        }
    }

    #[test]
    fn the_root_of_a_monotone_function_is_found_between_values_of_opposite_signs_and_nowhere_else() {
        let cubic = |t: f64| (t * t * t + t - 3.0, 3.0 * t * t + 1.0);
        let root = root_between(cubic, (0.0, cubic(0.0).0), (3.0, cubic(3.0).0)).expect("a sign change");
        assert!(cubic(root).0.abs() <= 1e-7, "{root}");
        // A root on an end is that end; the same values on either side of zero have no root between them.
        let line = |t: f64| (t - 1.0, 1.0);
        assert_eq!(root_between(line, (1.0, 0.0), (2.0, 1.0)), Some(1.0));
        assert_eq!(root_between(line, (0.0, -1.0), (1.0, 0.0)), Some(1.0));
        assert_eq!(root_between(line, (2.0, 1.0), (3.0, 2.0)), None);
        // Where the slope vanishes at the first guess, the bracket is halved instead.
        let flat = |t: f64| ((t - 0.3) * (t - 0.3) * (t - 0.3), 3.0 * (t - 0.3) * (t - 0.3));
        let root = root_between(flat, (0.0, flat(0.0).0), (1.0, flat(1.0).0)).expect("a sign change");
        assert!((root - 0.3).abs() <= 1e-2, "{root}");
    }

    #[test]
    fn a_segment_that_starts_on_the_curve_meets_it_at_its_start_however_flat_the_angle() {
        // The path begins on the curve, as the path of a classification begins on its reference lane: the crossing is
        // at its start to the rounding, though the curve leaves the path's line at the sine 0.02 only, so that a value
        // of the signed distance of a hundredth of the target of the projections would put the root 50 times as far
        // from the start along the path.
        let curve = bend();
        let range = range_of(&curve);
        for parameter in [0.37, 1.0, 1.5, 2.2] {
            let start = curve.eval(parameter);
            let slope = curve.derivative(parameter);
            let direction =
                (slope * (1.0 / slope.length()) + slope.perpendicular() * (0.02 / slope.length())).normalized();
            let end = start + direction.expect("not zero") * 1.0;
            let (line, ends) = segment(start, end);
            let clean = clean_crossings(&line, ends, &curve, range, TOL).expect("a crossing at the start");
            assert!(
                !clean.points.is_empty() && clean.points[0].t.abs() <= 1e-9,
                "{parameter} {clean:?}"
            );
            assert!((clean.points[0].s - parameter).abs() <= 1e-6, "{parameter} {clean:?}");
        }
    }

    #[test]
    fn a_closed_curve_over_a_whole_period_from_anywhere_is_crossed_in_the_range_asked_for() {
        // A periodic cubic loop of the period 5, and ranges of one period from the start of its knots and from within
        // them: the crossings lie at the parameters of the range, as the general way gives them.
        let knots = KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true).expect("valid knots");
        let points = [(0.0, 0.0), (2.0, -1.0), (4.0, 0.0), (5.0, 2.0), (2.0, 4.0)]
            .map(|(x, y)| Vec2::new(x, y))
            .to_vec();
        let ring = PCurve::Nurbs2(Arc::new(
            NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("a loop"),
        ));
        let (line, ends) = segment(Vec2::new(-1.0, 1.1), Vec2::new(7.0, 1.3));
        for from in [0.0, 1.3, 2.0, 4.9, -0.7] {
            let range = (from, from + 5.0);
            let clean = clean_crossings(&line, ends, &ring, range, TOL).expect("a clean crossing");
            assert_eq!(clean.points.len(), 2, "{from} {clean:?}");
            assert!(
                clean.points.iter().all(|p| p.s >= range.0 && p.s <= range.1),
                "{from} {clean:?}"
            );
            agree(&clean, &general(&line, ends, &ring, range));
        }
    }

    #[test]
    fn a_curve_that_is_no_polynomial_is_left_to_the_general_way() {
        let circle = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::new(2.0, 0.0), Vec2::X, Vec2::Y), 1.0));
        let (line, ends) = segment(Vec2::new(-1.0, 0.0), Vec2::new(5.0, 0.0));
        assert!(clean_crossings(&line, ends, &circle, (0.0, 6.0), TOL).is_none());
    }

    #[test]
    fn a_rational_piece_is_left_to_the_general_way() {
        // A quarter of a circle as a rational quadratic.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("a single span");
        let points = vec![Vec2::new(1.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(0.0, 1.0)];
        let quarter = PCurve::Nurbs2(Arc::new(
            NurbsCurve2::new(Arc::new(knots), points, vec![1.0, w, 1.0]).expect("a rational quadratic"),
        ));
        let (line, ends) = segment(Vec2::new(0.0, 0.0), Vec2::new(2.0, 2.0));
        assert!(clean_crossings(&line, ends, &quarter, (0.0, 1.0), TOL).is_none());
    }

    #[test]
    fn a_curve_cut_by_the_range_crosses_only_within_it() {
        let curve = bend();
        let (line, ends) = segment(Vec2::new(-1.0, 0.0), Vec2::new(11.0, 0.3));
        let whole = clean_crossings(&line, ends, &curve, (0.0, 3.0), TOL).expect("clean");
        // The cut at 1.37 lies inside a span: the part of it before the cut meets the segment as the whole does.
        let cut = clean_crossings(&line, ends, &curve, (0.0, 1.37), TOL);
        let reference = general(&line, ends, &curve, (0.0, 1.37));
        if let Some(cut) = cut {
            agree(&cut, &reference);
        }
        assert!(whole.points.len() >= reference.points.len());
    }
}
