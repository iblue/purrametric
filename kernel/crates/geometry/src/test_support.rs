//! Checks shared by the tests of every type: derivatives against difference quotients, boxes and cones against
//! sampled points and directions, bounds of derivatives against sampled derivatives, and transforms against
//! transformed points; and shapes several tests share. Also blend surfaces as data ([`blend_fixtures`]).
//!
//! No part of the API of the kernel: the module exists in the tests of this crate and, with the feature
//! `test-support`, which only the dev-dependencies of the crates above enable, for their tests, so that a check or a
//! shape both need is written once. What only the tests of this crate need stays visible to the crate alone.

use std::f64::consts::PI;
use std::sync::Arc;

use pm_numerics::{Box2, Box3, InnerProductSpace, OrientedBox, Range, Transform, Vec2, Vec3, sqrt, tan};
#[cfg(test)]
use pm_numerics::{JetScalar, UpperBound, cos};

#[cfg(test)]
use crate::eval::{AnalyticSurface, PCurveEval};
use crate::eval::{CurveEval, SurfaceEval};
use crate::{
    ChainPiece, Circle, Curve, CurveChain, ExtrusionSurface, FirstOrderEnclosures, Frame, HigherDerivativeBounds, Line,
    MAX_DERIVATIVE_ORDER, NormalCone, Nurbs, NurbsCurve, NurbsCurve2, OffsetSurface, PCurve, Plane, Surface,
    SurfaceDerivatives,
};

pub use crate::blend_curvature::moving::{PolynomialSections, rim_section_error};

pub mod blend_fixtures;

/// The offset by 0.5 of the circle of radius 2 about z extruded along z: a procedural surface, the cylinder of radius
/// 2.5, parametrized by the angle and the height. An offset has no partial derivatives of the fourth order, so a curve
/// drawn on it has no derivative of that order in closed form either.
///
/// # Preconditions
/// None.
///
/// # Examples
/// ```
/// use pm_geometry::{SurfaceEval, test_support::{offset_cylinder, same_vector}};
/// use pm_numerics::Vec3;
///
/// assert!(same_vector(offset_cylinder().eval(0.0, 2.0), Vec3::new(2.5, 0.0, 2.0)));
/// ```
pub fn offset_cylinder() -> Surface {
    let ground = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let base = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Circle(Circle::new(ground, 2.0)),
        Vec3::Z,
    )));
    Surface::Offset(Arc::new(
        OffsetSurface::on(base, 0.5).expect("an extrusion of a circle carries an offset"),
    ))
}

/// A guided loft of the radial segment from 1 to 3 through a
/// quarter turn about z. Radius 1 + 2u, angle πv/4 and height 0.
///
/// # Preconditions
/// None.
///
/// # Examples
/// ```
/// use pm_geometry::{SurfaceEval, test_support::{quarter_turn, same_vector}};
/// use pm_numerics::Vec3;
///
/// assert!(same_vector(quarter_turn().eval(0.5, 2.0), Vec3::Y * 2.0));
/// ```
pub fn quarter_turn() -> crate::GuidedLoftSurface {
    use crate::{
        GuidedLoftSurface, LoftAnchor, LoftBlend, LoftGuidance, LoftGuide, LoftSection, LoftSurface, SectionMap,
        StretchMap,
    };
    use std::f64::consts::FRAC_PI_2;

    let segment = |from: Vec3, along: Vec3| {
        LoftSection::new(
            Curve::Line(Line::new(from, along)),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: 2.0,
            },
        )
    };
    let loft = LoftSurface::new(
        vec![segment(Vec3::X, Vec3::X), segment(Vec3::Y, Vec3::Y)],
        LoftBlend::new(&[0.0, 2.0]),
    );
    let quarter = |r: f64| {
        let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular axes");
        let circle = Curve::Circle(Circle::new(frame, r));
        LoftAnchor::Guide(LoftGuide {
            chain: CurveChain::single(circle, 0.0, FRAC_PI_2),
            parameters: vec![0.0, FRAC_PI_2],
            alone: None,
        })
    };
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Span {
            anchors: vec![quarter(1.0), quarter(3.0)],
            normals: vec![Vec3::Y, -Vec3::X],
            between: [0, 1],
            fractions: [0.0, 1.0],
            map: StretchMap::Affine,
        },
    )
}

/// The tolerances of a folded blend that the tests of the build check against, not part of the API of the kernel:
/// where a centre or a contact point lies on the axis of the edge, and the margin of the range of a chord.
pub use crate::blend::{CHORD_RANGE_MARGIN, ON_AXIS};

/// The share of its size by which a value may differ between two ways of computing it and still be the same value in
/// a test: the accuracy of a measurement of the kernel. Far above the rounding of either way and far below what a
/// wrong result differs by.
pub const SAME_VALUE: f64 = pm_numerics::MEASURE_ACCURACY;

/// Whether two ways of computing one number give the same value: they are equal (infinities of one sign among them)
/// or differ by at most [`SAME_VALUE`] of the larger of the two, and of 1 for numbers below it.
///
/// # Examples
/// ```
/// use pm_geometry::test_support::{SAME_VALUE, same_value};
/// assert!(same_value(1000.0, 1000.0 * (1.0 + 0.5 * SAME_VALUE)));
/// assert!(!same_value(1000.0, 1000.0 * (1.0 + 2.0 * SAME_VALUE)));
/// ```
pub fn same_value(a: f64, b: f64) -> bool {
    a == b || (a - b).abs() <= SAME_VALUE * a.abs().max(b.abs()).max(1.0)
}

/// Whether two ways of computing one vector give the same vector: their distance is at most [`SAME_VALUE`] of the
/// longer of the two, and of 1 for vectors shorter than it.
pub fn same_vector(a: Vec3, b: Vec3) -> bool {
    a.dist(b) <= SAME_VALUE * a.length().max(b.length()).max(1.0)
}

/// [`same_vector`] in the plane.
pub fn same_vector2(a: Vec2, b: Vec2) -> bool {
    (a - b).length() <= SAME_VALUE * a.length().max(b.length()).max(1.0)
}

/// Checks that two tables of the derivatives of a surface hold the same vectors ([`same_vector`]) up to the order
/// both have; `what` names the place in the message.
///
/// # Preconditions
/// Both tables have the same order.
pub fn check_same_derivatives(a: &SurfaceDerivatives, b: &SurfaceDerivatives, what: &str) {
    assert_eq!(a.order(), b.order(), "{what}: the orders");
    for i in 0..=a.order() {
        for j in 0..=a.order() - i {
            assert!(
                same_vector(a.at(i, j), b.at(i, j)),
                "{what}: the derivative ({i}, {j}) is {:?} against {:?}",
                a.at(i, j),
                b.at(i, j)
            );
        }
    }
}

/// Checks that two lists of the derivatives of a curve, C, C′, … as one of them gives them, hold the same vectors
/// ([`same_vector`]); `what` names the place in the message.
///
/// # Preconditions
/// Both lists have the same length.
pub fn check_same_curve_derivatives(a: &[Vec3], b: &[Vec3], what: &str) {
    assert_eq!(a.len(), b.len(), "{what}: the orders");
    for (k, (p, q)) in a.iter().zip(b).enumerate() {
        assert!(same_vector(*p, *q), "{what}: the derivative {k} is {p:?} against {q:?}");
    }
}

/// Whether two ways of computing one box give the same box: both empty, or their smallest and their largest corners
/// the same vectors ([`same_vector`]).
pub fn same_box3(a: &Box3, b: &Box3) -> bool {
    (a.is_empty() && b.is_empty()) || (same_vector(a.min, b.min) && same_vector(a.max, b.max))
}

/// Whether two ways of computing one NURBS curve in space give the same curve: knots of the same degree, periodicity
/// and count at the same values, the same weights ([`same_value`]), control points and winding ([`same_vector`]), and
/// the same limits at the ends of its knots.
pub fn same_nurbs_curve(a: &NurbsCurve, b: &NurbsCurve) -> bool {
    same_nurbs(a, b, same_vector)
}

/// [`same_nurbs_curve`] in the parameter plane ([`same_vector2`]).
pub fn same_nurbs_curve2(a: &NurbsCurve2, b: &NurbsCurve2) -> bool {
    same_nurbs(a, b, same_vector2)
}

/// Whether two ways of computing one curve in space give the same curve: two NURBS curves the same
/// ([`same_nurbs_curve`]), any other the same definition.
pub fn same_curve(a: &Curve, b: &Curve) -> bool {
    match (a, b) {
        (Curve::Nurbs(a), Curve::Nurbs(b)) => same_nurbs_curve(a, b),
        (a, b) => a == b,
    }
}

/// [`same_curve`] in the parameter plane ([`same_nurbs_curve2`]).
pub fn same_pcurve(a: &PCurve, b: &PCurve) -> bool {
    match (a, b) {
        (PCurve::Nurbs2(a), PCurve::Nurbs2(b)) => same_nurbs_curve2(a, b),
        (a, b) => a == b,
    }
}

/// [`same_nurbs_curve`] with `same_point` for the control points and the winding.
fn same_nurbs<P: InnerProductSpace>(a: &Nurbs<P>, b: &Nurbs<P>, same_point: impl Fn(P, P) -> bool) -> bool {
    let (ka, kb) = (a.knots(), b.knots());
    let (lo, hi) = ka.range();
    let (da, db) = (a.domain(lo, hi), b.domain(lo, hi));
    (ka.degree(), ka.is_periodic(), ka.knots().len()) == (kb.degree(), kb.is_periodic(), kb.knots().len())
        && ka.knots().iter().zip(kb.knots()).all(|(x, y)| same_value(*x, *y))
        && a.weights().len() == b.weights().len()
        && a.weights().iter().zip(b.weights()).all(|(x, y)| same_value(*x, *y))
        && a.points().len() == b.points().len()
        && a.points().iter().zip(b.points()).all(|(p, q)| same_point(*p, *q))
        && same_point(a.winding(), b.winding())
        && (da.start, da.end) == (db.start, db.end)
}

/// Whether two ways of computing one range give the same range: the same ends ([`same_value`]).
pub fn same_range(a: Range, b: Range) -> bool {
    same_value(a.lo(), b.lo()) && same_value(a.hi(), b.hi())
}

/// Whether two ways of computing one cone of normals give the same cone: the same axis ([`same_vector`]) and the
/// same half angle ([`same_value`]).
pub fn same_cone(a: &NormalCone, b: &NormalCone) -> bool {
    same_vector(a.axis(), b.axis()) && same_value(a.half_angle(), b.half_angle())
}

/// Whether two ways of computing one oriented box give the same box: the same axes ([`same_vector`]) and the same
/// ranges along them ([`same_range`]).
pub fn same_oriented_box(a: &OrientedBox, b: &OrientedBox) -> bool {
    a.axes().iter().zip(b.axes()).all(|(p, q)| same_vector(*p, q))
        && a.ranges().iter().zip(b.ranges()).all(|(p, q)| same_range(*p, q))
}

/// Whether two ways of computing the bounds of the derivatives of a surface ([`SurfaceEval::derivative_bounds`])
/// give the same bounds: both absent, or the same bounds per direction ([`same_value`], so that infinite bounds are
/// the same where both are infinite).
pub fn same_derivative_bounds(a: Option<Vec2>, b: Option<Vec2>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => same_value(a.x, b.x) && same_value(a.y, b.y),
        (a, b) => a.is_none() && b.is_none(),
    }
}

/// Whether two ways of computing the enclosures of the first order of a surface over one region give the same
/// enclosures: the same box ([`same_box3`]), oriented box ([`same_oriented_box`]), cone ([`same_cone`]) and bounds of
/// the derivatives ([`same_derivative_bounds`]).
pub fn same_first_order_enclosures(a: &FirstOrderEnclosures, b: &FirstOrderEnclosures) -> bool {
    same_box3(&a.space, &b.space)
        && same_oriented_box(&a.oriented, &b.oriented)
        && same_cone(&a.cone, &b.cone)
        && same_derivative_bounds(a.derivatives, b.derivatives)
}

/// Whether two ways of computing the bounds of the third and the fourth derivatives of a surface give the same bounds:
/// both absent, or every bound the same value ([`same_value`]).
pub fn same_higher_derivative_bounds(a: Option<HigherDerivativeBounds>, b: Option<HigherDerivativeBounds>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => a
            .third
            .iter()
            .chain(&a.fourth)
            .zip(b.third.iter().chain(&b.fourth))
            .all(|(p, q)| same_value(p.value(), q.value())),
        (a, b) => a.is_none() && b.is_none(),
    }
}

/// Step of the central difference quotients.
const STEP: f64 = 1e-5;

/// Accepted error of a central difference against an analytic derivative, relative to the size of the values
/// (the quotient has an error of order STEP² plus rounding over STEP).
const DIFFERENCE_TOLERANCE: f64 = 1e-6;

/// Samples per direction when checking boxes and cones.
const SAMPLES: usize = 24;

/// Slack of boxes against sampled points: rounding of the evaluation. Cones have none: every type grows its cone by
/// the angular resolution for the rounding.
const SLACK: f64 = 1e-9;

/// Samples per direction when checking a bound of a derivative: denser than for boxes, because the bound is compared
/// with the largest sampled value from below as well (its quality).
#[cfg(test)]
const BOUND_SAMPLES: usize = 64;

/// Relative slack of a bound of a derivative against the sampled values: the rounding of the evaluation.
#[cfg(test)]
const BOUND_SLACK: f64 = 1e-12;

/// Accepted error of the inverse of an analytic surface (distance, gradient and parameters), in the units of the
/// surfaces of the tests (of the order of 1): a few hundred times the rounding of a double near 1, the most the
/// evaluation of the least accurate surface of the tests (the cone) needs.
#[cfg(test)]
const INVERSE_TOLERANCE: f64 = 1e-13;

/// Checks that the signed distance and `uv_of` of `s` invert its evaluation: the point at height `h` over (`u`, `v`)
/// along the normal has the signed distance `h`, the gradient of it is the normal, and `uv_of` started at `near`
/// returns (`u`, `v`).
#[cfg(test)]
pub(crate) fn check_analytic_inverse(s: &(impl AnalyticSurface + SurfaceEval), (u, v, h): (f64, f64, f64), near: Vec2) {
    let q = s.eval(u, v) + s.normal(u, v) * h;
    let (d, gradient) = s.signed_distance(q);
    assert!((d - h).abs() < INVERSE_TOLERANCE, "the distance {d} against {h}");
    assert!((gradient - s.normal(u, v)).length() < INVERSE_TOLERANCE, "the gradient");
    assert!(
        (s.uv_of(q, near) - Vec2::new(u, v)).length() < INVERSE_TOLERANCE,
        "the parameters"
    );
}

/// A plane through `origin` with the normal `normal`, its x axis any direction perpendicular to the normal.
pub fn plane(origin: Vec3, normal: Vec3) -> Surface {
    Surface::Plane(Plane::new(
        Frame::new(origin, normal, normal.any_perpendicular()).expect("a frame"),
    ))
}

/// The radius of the arcs that round the corners of [`rounded_skew_quadrilateral`], in mm.
pub const CORNER_RADIUS: f64 = 1.0;

/// The arc of the circle about `centre` in the plane with the normal `axis`, from the point `from` through the angle
/// `angle`, counterclockwise about the axis.
pub fn arc_from(centre: Vec3, axis: Vec3, from: Vec3, angle: f64) -> ChainPiece {
    let x = (from - centre).normalized().expect("a point off the centre");
    let frame = Frame::new(centre, axis, x).expect("a frame");
    ChainPiece::new(
        Curve::Circle(Circle::new(frame, (from - centre).length())),
        0.0,
        angle,
        false,
    )
}

/// The closed chain of lines along z, w = −(1, 1, 1) / √3, x and y of the lengths 10, 10√3, 10 and 10 (so that it closes),
/// its corners rounded by arcs of the radius [`CORNER_RADIUS`], each in the plane of its two lines: every joint is
/// tangent and the pieces lie in four planes, so that the frame that does not turn about the tangent comes back turned.
/// It starts at the origin, up the line along z; the last arc, from the line along y into that along z, ends there, its
/// centre of curvature at (0, −1, 0).
pub fn rounded_skew_quadrilateral() -> CurveChain {
    let w = Vec3::new(-1.0, -1.0, -1.0).normalized().expect("not zero");
    let directions = [Vec3::Z, w, Vec3::X, Vec3::Y];
    let lengths = [10.0, 10.0 * sqrt(3.0), 10.0, 10.0];
    let n = directions.len();
    // The trim of a corner from a to b along each of its lines: the radius times the tangent of half its angle.
    let trim = |a: Vec3, b: Vec3| CORNER_RADIUS * tan(a.angle(b) / 2.0);
    let mut corner = Vec3::Z * -trim(directions[n - 1], directions[0]);
    let mut pieces = Vec::new();
    for k in 0..n {
        let (d, next) = (directions[k], directions[(k + 1) % n]);
        let start = corner + d * trim(directions[(k + n - 1) % n], d);
        corner = corner + d * lengths[k];
        let end = corner - d * trim(d, next);
        pieces.push(ChainPiece::new(
            Curve::Line(Line::new(start, d)),
            0.0,
            start.dist(end),
            false,
        ));
        let axis = d.cross(next).normalized().expect("no two lines parallel");
        let centre = end + axis.cross(d) * CORNER_RADIUS;
        pieces.push(arc_from(centre, axis, end, d.angle(next)));
    }
    CurveChain::new(pieces, true)
}

/// The closed chain of the half circle of radius 2 about the origin in z = 0 from (2, 0, 0) to (−2, 0, 0), the half
/// circle of radius 1 about (−2, 0, 1) in the plane x = −2 from there to (−2, 0, 2), and the line back to the start: the
/// first two join tangentially (both run along −y at (−2, 0, 0)), the others at corners. The carriage turns by half a turn
/// about z and then about x, so that it returns the tangent at the start, along y, turned by half a turn about it.
pub fn two_half_circles_and_a_line() -> CurveChain {
    let flat = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let first = ChainPiece::new(Curve::Circle(Circle::new(flat, 2.0)), 0.0, PI, false);
    let second = arc_from(Vec3::new(-2.0, 0.0, 1.0), -Vec3::X, Vec3::new(-2.0, 0.0, 0.0), PI);
    let from = Vec3::new(-2.0, 0.0, 2.0);
    let back = (Vec3::new(2.0, 0.0, 0.0) - from).normalized().expect("two points");
    let line = ChainPiece::new(
        Curve::Line(Line::new(from, back)),
        0.0,
        from.dist(Vec3::new(2.0, 0.0, 0.0)),
        false,
    );
    CurveChain::new(vec![first, second, line], true)
}

/// The quality of a bound of a derivative in closed form, exact, against the samples: the derivatives of the analytic
/// types are sinusoids of the parameter, and over a range of at most a period the grid of [`BOUND_SAMPLES`] meets an
/// extreme within half its spacing, π / [`BOUND_SAMPLES`], where the value is at least the cosine of that times the
/// extreme.
#[cfg(test)]
pub(crate) fn exact_bound() -> f64 {
    1.0 / cos(PI / BOUND_SAMPLES as f64)
}

/// A rigid motion with a rotation about an oblique axis and a translation.
pub fn motion() -> Transform {
    Transform::from_rotation(Vec3::new(1.0, -2.0, 0.5), 0.7)
        .then(&Transform::from_translation(Vec3::new(3.0, -1.0, 2.0)))
}

/// A scaling by 2.5 about the point (1, −2, 0.5): a similarity that is no rigid motion, e.g. to check the images of
/// curves and surfaces against those of rigid motions.
pub fn scaling() -> Transform {
    Transform::from_scale_about(Vec3::new(1.0, -2.0, 0.5), 2.5)
}

/// A reflection in the plane x = 1.
pub fn reflection() -> Transform {
    Transform::from_reflection(Vec3::X, Vec3::X)
}

fn close3(a: Vec3, b: Vec3, scale: f64) -> bool {
    a.dist(b) <= DIFFERENCE_TOLERANCE * (1.0 + scale)
}

#[cfg(test)]
fn close2(a: Vec2, b: Vec2, scale: f64) -> bool {
    (a - b).length() <= DIFFERENCE_TOLERANCE * (1.0 + scale)
}

fn samples(lo: f64, hi: f64) -> impl Iterator<Item = f64> {
    (0..=SAMPLES).map(move |i| lo + (hi - lo) * i as f64 / SAMPLES as f64)
}

/// Every derivative up to the maximal order matches the central difference of the derivative one order below, the
/// point matches `eval` and the normal is the normalized S_u × S_v.
pub fn check_surface_derivatives(s: &impl SurfaceEval, u: f64, v: f64) {
    let d = s.derivatives(u, v, MAX_DERIVATIVE_ORDER);
    let scale = d.at(0, 0).length() + d.at(1, 0).length() + d.at(0, 1).length();
    assert!(close3(d.at(0, 0), s.eval(u, v), scale), "the point at ({u}, {v})");
    for k in 1..=MAX_DERIVATIVE_ORDER {
        for i in 0..=k {
            let j = k - i;
            let quotient = if i > 0 {
                let plus = s.derivatives(u + STEP, v, MAX_DERIVATIVE_ORDER).at(i - 1, j);
                let minus = s.derivatives(u - STEP, v, MAX_DERIVATIVE_ORDER).at(i - 1, j);
                (plus - minus) * (0.5 / STEP)
            } else {
                let plus = s.derivatives(u, v + STEP, MAX_DERIVATIVE_ORDER).at(i, j - 1);
                let minus = s.derivatives(u, v - STEP, MAX_DERIVATIVE_ORDER).at(i, j - 1);
                (plus - minus) * (0.5 / STEP)
            };
            assert!(
                close3(d.at(i, j), quotient, scale),
                "the derivative ({i}, {j}) at ({u}, {v}): {:?} against {quotient:?}",
                d.at(i, j)
            );
        }
    }
    if let Some(n) = d.normal() {
        assert!(close3(s.normal(u, v), n, 0.0), "the normal at ({u}, {v})");
    }
    let low = s.derivatives(u, v, 1);
    assert_eq!(low.at(1, 0), d.at(1, 0));
}

/// Every partial derivative of the fourth order ([`SurfaceEval::fourth_derivatives`]) matches the central difference
/// of the third one below it: along u where it has a derivative by u, along v for ∂v⁴.
///
/// # Preconditions
/// The surface has fourth derivatives, and its third ones are continuous about (u, v).
pub fn check_fourth_derivatives(s: &impl SurfaceEval, u: f64, v: f64) {
    let fourth = s.fourth_derivatives(u, v).expect("a surface with fourth derivatives");
    let at = s.derivatives(u, v, MAX_DERIVATIVE_ORDER);
    let scale = at.at(0, 0).length() + at.at(1, 0).length() + at.at(0, 1).length();
    for (i, found) in fourth.into_iter().enumerate() {
        let j = fourth.len() - 1 - i;
        let quotient = if i > 0 {
            let plus = s.derivatives(u + STEP, v, MAX_DERIVATIVE_ORDER).at(i - 1, j);
            let minus = s.derivatives(u - STEP, v, MAX_DERIVATIVE_ORDER).at(i - 1, j);
            (plus - minus) * (0.5 / STEP)
        } else {
            let plus = s.derivatives(u, v + STEP, MAX_DERIVATIVE_ORDER).at(i, j - 1);
            let minus = s.derivatives(u, v - STEP, MAX_DERIVATIVE_ORDER).at(i, j - 1);
            (plus - minus) * (0.5 / STEP)
        };
        assert!(
            close3(found, quotient, scale + quotient.length()),
            "the fourth derivative ({i}, {j}) at ({u}, {v}): {found:?} against {quotient:?}"
        );
    }
}

/// Every partial derivative of the fifth order ([`SurfaceEval::fifth_derivatives`]) matches the central difference of
/// the fourth one below it ([`SurfaceEval::fourth_derivatives`]): along u where it has a derivative by u, along v for
/// ∂v⁵.
///
/// # Preconditions
/// The surface has fourth and fifth derivatives, and its fourth ones are continuous about (u, v).
pub fn check_fifth_derivatives(s: &impl SurfaceEval, u: f64, v: f64) {
    let fifth = s.fifth_derivatives(u, v).expect("a surface with fifth derivatives");
    let fourth = |u: f64, v: f64| s.fourth_derivatives(u, v).expect("a surface with fourth derivatives");
    let at = s.derivatives(u, v, 1);
    let scale = at.at(0, 0).length() + at.at(1, 0).length() + at.at(0, 1).length();
    for (i, found) in fifth.into_iter().enumerate() {
        let quotient = if i > 0 {
            (fourth(u + STEP, v)[i - 1] - fourth(u - STEP, v)[i - 1]) * (0.5 / STEP)
        } else {
            (fourth(u, v + STEP)[0] - fourth(u, v - STEP)[0]) * (0.5 / STEP)
        };
        assert!(
            close3(found, quotient, scale + quotient.length()),
            "the fifth derivative ({i}, {}) at ({u}, {v}): {found:?} against {quotient:?}",
            fifth.len() - 1 - i
        );
    }
}

/// The bounds of the fifth partial derivatives over `region` ([`SurfaceEval::fifth_derivative_bounds`]) hold at samples
/// of it.
#[cfg(test)]
pub(crate) fn check_fifth_derivative_bounds(s: &impl SurfaceEval, region: Box2) {
    let bounds = s.fifth_derivative_bounds(region).expect("bounds");
    let n = APPROXIMATION_SAMPLES;
    let (wu, wv) = (region.max.x - region.min.x, region.max.y - region.min.y);
    for i in 0..=n {
        for j in 0..=n {
            let u = region.min.x + wu * i as f64 / n as f64;
            let v = region.min.y + wv * j as f64 / n as f64;
            let fifth = s.fifth_derivatives(u, v).expect("a surface with fifth derivatives");
            for (k, (found, bound)) in fifth.iter().zip(bounds).enumerate() {
                assert!(
                    found.length() <= bound.value() * (1.0 + BOUND_SLACK) + BOUND_SLACK,
                    "|∂u^{k} ∂v^{} S| = {} exceeds {} at ({u}, {v})",
                    fifth.len() - 1 - k,
                    found.length(),
                    bound.value()
                );
            }
        }
    }
}

/// The extent of `region` along directions that are no axes is that of its points: it holds every sampled one, up to
/// the rounding [`SLACK`], and reaches no further beyond the outermost than the points between the samples may.
#[cfg(test)]
pub fn check_extent_along(s: &impl SurfaceEval, region: Box2) {
    // Samples per direction: over a whole turn 1/64 of it lies between two, and a circle rises by 1 − cos(π/64) =
    // 0.0012 of its radius above the nearer of them.
    const EXTENT_SAMPLES: usize = 64;
    // The share of the extent by which the outermost point may exceed the outermost sample: that rise in each of the
    // two directions, with room for both.
    const BETWEEN_SAMPLES: f64 = 5e-3;
    let part = |lo: f64, hi: f64, i: usize| lo + (hi - lo) * i as f64 / EXTENT_SAMPLES as f64;
    for d in EXTENT_DIRECTIONS.map(|d| d.normalized().expect("not zero")) {
        let (lo, hi) = s.extent_along(region, d);
        let heights = (0..=EXTENT_SAMPLES).flat_map(|i| {
            (0..=EXTENT_SAMPLES).map(move |j| {
                let u = part(region.min.x, region.max.x, i);
                d.dot(s.eval(u, part(region.min.y, region.max.y, j)))
            })
        });
        let (low, high) = heights.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), h| {
            (low.min(h), high.max(h))
        });
        let beyond = BETWEEN_SAMPLES * (hi - lo) + SLACK;
        assert!(
            lo <= low + SLACK && low - lo <= beyond,
            "{lo} against {low} along {d:?}"
        );
        assert!(
            hi >= high - SLACK && hi - high <= beyond,
            "{hi} against {high} along {d:?}"
        );
    }
}

/// Every sampled point of `region` lies in the box, and every sampled normal in the cone.
pub fn check_surface_bounds(s: &impl SurfaceEval, region: Box2) {
    let b = s.bounding_box(region).expanded(SLACK);
    let cone = s.normal_cone(region);
    let extents = EXTENT_DIRECTIONS.map(|d| {
        let d = d.normalized().expect("not zero");
        let (lo, hi) = s.extent_along(region, d);
        let (box_lo, box_hi) = s.bounding_box(region).extent_along(d);
        assert!(
            lo >= box_lo - SLACK && hi <= box_hi + SLACK,
            "the extent along {d:?}, [{lo}, {hi}], is wider than that of the box, [{box_lo}, {box_hi}]"
        );
        (d, lo - SLACK, hi + SLACK)
    });
    let directions = extents.map(|(d, _, _)| d);
    for (&d, (lo, hi)) in directions.iter().zip(s.extents_along(region, &directions)) {
        let (each_lo, each_hi) = s.extent_along(region, d);
        assert!(
            same_value(lo, each_lo) && same_value(hi, each_hi),
            "the extents along several directions are those along each: [{lo}, {hi}] against [{each_lo}, {each_hi}]"
        );
    }
    for u in samples(region.min.x, region.max.x) {
        for v in samples(region.min.y, region.max.y) {
            let p = s.eval(u, v);
            assert!(b.contains(p), "the point at ({u}, {v}) = {p:?} lies outside {b:?}");
            check_in_cone(&cone, s.normal(u, v));
            for &(d, lo, hi) in &extents {
                let x = p.dot(d);
                assert!(
                    lo <= x && x <= hi,
                    "the point at ({u}, {v}) lies outside the extent along {d:?}"
                );
            }
        }
    }
}

/// Directions along no axis, along which [`check_surface_bounds`] checks the extent of a surface.
const EXTENT_DIRECTIONS: [Vec3; 3] = [
    Vec3::new(1.0, 1.0, 0.0),
    Vec3::new(0.3, -0.5, 1.0),
    Vec3::new(-2.0, 0.7, 0.4),
];

/// The box is not much larger than the sampled points: every face of the box is reached within `tightness`.
#[cfg(test)]
pub(crate) fn check_surface_box_is_tight(s: &impl SurfaceEval, region: Box2, tightness: f64) {
    let b = s.bounding_box(region);
    let sampled = Box3::from_points(
        samples(region.min.x, region.max.x)
            .flat_map(|u| samples(region.min.y, region.max.y).map(move |v| s.eval(u, v))),
    );
    assert!(
        sampled.expanded(tightness).contains(b.min) && sampled.expanded(tightness).contains(b.max),
        "the box {b:?} is not tight around {sampled:?}"
    );
}

fn check_in_cone(cone: &NormalCone, direction: Vec3) {
    assert!(
        cone.contains(direction),
        "the direction {direction:?} lies outside the cone {cone:?}"
    );
}

/// The transformed surface evaluates to the transformed points, under `t` and, where the surface has an image under a
/// scaling ([`SurfaceEval::similar`]), under `t` followed by [`scaling`] at its parameters times their factors: the
/// rigid motion is the special case of the factor 1.
pub fn check_surface_transform(s: &impl SurfaceEval, t: &Transform, u: f64, v: f64) {
    for (t, required) in [(*t, true), (t.then(&scaling()), false)] {
        let Some(image) = s.similar(&t) else {
            assert!(!required, "every surface has its image under a rigid motion");
            continue;
        };
        let k = s.parameter_factors(&t);
        let (ku, kv) = (k.x * u, k.y * v);
        let p = t.apply_point(s.eval(u, v));
        assert!(
            close3(image.eval(ku, kv), p, p.length()),
            "the transformed point at ({u}, {v})"
        );
        let n = image.normal(ku, kv);
        let expected = t.apply_direction(s.normal(u, v)) * if t.is_mirror() { -1.0 } else { 1.0 };
        assert!(close3(n, expected, 0.0), "the transformed normal at ({u}, {v})");
    }
    assert_eq!(
        s.transformed(t),
        s.similar(t).expect("an image"),
        "the rigid motion is the factor 1"
    );
}

/// Every derivative up to the maximal order matches the central difference of the derivative one order below.
#[cfg(test)]
pub(crate) fn check_curve_derivatives(c: &impl CurveEval, t: f64) {
    let d = c.derivatives(t, MAX_DERIVATIVE_ORDER);
    let scale = d.at(0).length() + d.at(1).length();
    assert!(close3(d.at(0), c.eval(t), scale), "the point at {t}");
    for k in 1..=MAX_DERIVATIVE_ORDER {
        let plus = c.derivatives(t + STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
        let minus = c.derivatives(t - STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
        let quotient = (plus - minus) * (0.5 / STEP);
        assert!(close3(d.at(k), quotient, scale), "the derivative {k} at {t}");
    }
}

/// Every sampled point lies in the box and in the extent along each of [`EXTENT_DIRECTIONS`], which is no wider than
/// that of the box, and every sampled tangent in the tangent cone and in the hull tangent cone.
#[cfg(test)]
pub(crate) fn check_curve_bounds(c: &impl CurveEval, t0: f64, t1: f64) {
    let b = c.bounding_box(t0, t1).expanded(SLACK);
    let cone = c.tangent_cone(t0, t1);
    let hull = c.hull_tangent_cone(t0, t1);
    let extents = EXTENT_DIRECTIONS.map(|d| {
        let d = d.normalized().expect("not zero");
        let (lo, hi) = c.extent_along(t0, t1, d);
        let (box_lo, box_hi) = c.bounding_box(t0, t1).extent_along(d);
        assert!(
            lo >= box_lo - SLACK && hi <= box_hi + SLACK,
            "the extent along {d:?}, [{lo}, {hi}], is wider than that of the box, [{box_lo}, {box_hi}]"
        );
        (d, lo - SLACK, hi + SLACK)
    });
    for t in samples(t0, t1) {
        let p = c.eval(t);
        assert!(b.contains(p), "the point at {t} lies outside {b:?}");
        for &(d, lo, hi) in &extents {
            let x = p.dot(d);
            assert!(
                lo <= x && x <= hi,
                "the point at {t} lies outside the extent along {d:?}"
            );
        }
        let tangent = c.derivative(t).normalized().expect("regular");
        check_in_cone(&cone, tangent);
        check_in_cone(&hull, tangent);
    }
}

/// Every sampled derivative over [t0, t1] lies in the derivative box, up to the rounding of the evaluation.
#[cfg(test)]
pub(crate) fn check_curve_derivative_box(c: &impl CurveEval, t0: f64, t1: f64) {
    let b = c.derivative_box(t0, t1);
    for t in samples(t0, t1) {
        let d = c.derivative(t);
        assert!(
            b.expanded(SLACK * (1.0 + d.length())).contains(d),
            "the derivative at {t}, {d:?}, lies outside {b:?}"
        );
    }
}

/// The transformed curve evaluates to the transformed points.
#[cfg(test)]
pub(crate) fn check_curve_transform(c: &impl CurveEval, t: &Transform, at: f64) {
    for t in [*t, t.then(&scaling())] {
        let image = c
            .similar(&t)
            .expect("every curve of the tests has an image under a similarity");
        let k = c.parameter_factor(&t);
        let p = t.apply_point(c.eval(at));
        assert!(
            close3(image.eval(k * at), p, p.length()),
            "the transformed point at {at}"
        );
        let speed = image.derivative(k * at) * k;
        let expected = t.apply_vector(c.derivative(at));
        assert!(
            close3(speed, expected, expected.length()),
            "the transformed tangent at {at}"
        );
    }
}

/// Every derivative matches the central difference, and every sampled point lies in the box.
#[cfg(test)]
pub(crate) fn check_pcurve(c: &impl PCurveEval, t0: f64, t1: f64) {
    for t in samples(t0, t1) {
        let d = c.derivatives(t, MAX_DERIVATIVE_ORDER);
        let scale = d.at(0).length() + d.at(1).length();
        assert!(close2(d.at(0), c.eval(t), scale), "the point at {t}");
        for k in 1..=MAX_DERIVATIVE_ORDER {
            let plus = c.derivatives(t + STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
            let minus = c.derivatives(t - STEP, MAX_DERIVATIVE_ORDER).at(k - 1);
            let quotient = (plus - minus) * (0.5 / STEP);
            assert!(close2(d.at(k), quotient, scale), "the derivative {k} at {t}");
        }
    }
    let b = c.bounding_box(t0, t1).expanded(SLACK);
    for t in samples(t0, t1) {
        assert!(b.contains(c.eval(t)), "the point at {t} lies outside {b:?}");
    }
}

/// Checks a bound against the largest sampled value: not below it (conservative, up to the rounding of the evaluation)
/// and at most `quality` times it.
#[cfg(test)]
fn check_bound(what: &str, bound: f64, sampled: f64, quality: f64) {
    assert!(
        bound >= sampled * (1.0 - BOUND_SLACK),
        "{what}: the bound {bound} lies below the sampled {sampled}"
    );
    assert!(
        bound <= quality * sampled,
        "{what}: the bound {bound} exceeds {quality} times the sampled {sampled}"
    );
}

#[cfg(test)]
fn bound_samples(lo: f64, hi: f64) -> impl Iterator<Item = f64> {
    (0..=BOUND_SAMPLES).map(move |i| lo + (hi - lo) * i as f64 / BOUND_SAMPLES as f64)
}

/// The bound of the speed over [t0, t1] holds every sampled |C′| and is at most `quality` times the largest; returns
/// it.
#[cfg(test)]
pub(crate) fn check_curve_derivative_bound(c: &impl CurveEval, t0: f64, t1: f64, quality: f64) -> f64 {
    let bound = c.derivative_bound(t0, t1).expect("a bound");
    let sampled = bound_samples(t0, t1).fold(0.0, |m: f64, t| m.max(c.derivative(t).length()));
    check_bound("|C′|", bound, sampled, quality);
    bound
}

/// The bounds of |u′| and |v′| over [t0, t1] hold every sampled value and are at most `quality` times the largest;
/// returns them.
#[cfg(test)]
pub(crate) fn check_pcurve_derivative_bound(c: &impl PCurveEval, t0: f64, t1: f64, quality: f64) -> Vec2 {
    let bound = c.derivative_bound(t0, t1).expect("a bound");
    let sampled = bound_samples(t0, t1).fold(Vec2::ZERO, |m, t| {
        let d = c.derivative(t);
        Vec2::new(m.x.max(d.x.abs()), m.y.max(d.y.abs()))
    });
    check_bound("|u′|", bound.x, sampled.x, quality);
    check_bound("|v′|", bound.y, sampled.y, quality);
    bound
}

/// The bounds of |S_u| and |S_v| over `region` hold every sampled value and are at most `quality` (per direction)
/// times the largest; the Lipschitz constant is their euclidean length and holds for sampled pairs of points. Returns
/// the bounds.
#[cfg(test)]
pub(crate) fn check_surface_derivative_bounds(s: &impl SurfaceEval, region: Box2, quality: Vec2) -> Vec2 {
    let bound = s.derivative_bounds(region).expect("bounds");
    let mut sampled = Vec2::ZERO;
    for u in bound_samples(region.min.x, region.max.x) {
        for v in bound_samples(region.min.y, region.max.y) {
            let d = s.derivatives(u, v, 1);
            sampled = Vec2::new(sampled.x.max(d.at(1, 0).length()), sampled.y.max(d.at(0, 1).length()));
        }
    }
    check_bound("|S_u|", bound.x, sampled.x, quality.x);
    check_bound("|S_v|", bound.y, sampled.y, quality.y);
    let lipschitz = s.lipschitz(region).expect("a constant");
    assert_eq!(lipschitz, bound.length());
    let (lo, size) = (region.min, region.max - region.min);
    let at = |k: f64| lo + Vec2::new(size.x * k, size.y * (1.0 - k) * k * 4.0);
    for (a, b) in [(0.0, 1.0), (0.1, 0.7), (0.45, 0.55)] {
        let (p, q) = (at(a), at(b));
        let apart = s.eval(p.x, p.y).dist(s.eval(q.x, q.y));
        assert!(
            apart <= lipschitz * (p - q).length() * (1.0 + BOUND_SLACK),
            "|S(p) − S(q)| = {apart} exceeds L · |p − q| between {p:?} and {q:?}"
        );
    }
    bound
}

/// Samples per direction when checking an approximation against its surface.
#[cfg(test)]
const APPROXIMATION_SAMPLES: usize = 24;

/// Relative slack of the bounds of an approximation against the sampled deviations: the rounding of the evaluation of
/// the surface and of the patch, relative to the size of the values.
#[cfg(test)]
const APPROXIMATION_SLACK: f64 = 1e-12;

/// The approximation of `s` over `region` holds its bounds at every sample of a grid: the position, both first
/// derivatives and the angle between the normals, and the bounds of the exact surface: its second derivatives, the
/// least length of its normal and the cone of its normals; the patch spans `region`. Returns the approximation.
#[cfg(test)]
pub(crate) fn check_approximation(s: &Surface, region: Box2) -> crate::Approximation {
    check_approximation_at(s, region, APPROXIMATION_SAMPLES)
}

/// [`check_approximation`] at a grid of `n` + 1 samples per direction.
#[cfg(test)]
pub(crate) fn check_approximation_at(s: &Surface, region: Box2, n: usize) -> crate::Approximation {
    let a = s.approximate(region).expect("an approximation");
    assert_eq!(a.patch.region(), region);
    let bounds = a.deviation;
    for i in 0..=n {
        for j in 0..=n {
            let u = region.min.x + (region.max.x - region.min.x) * i as f64 / n as f64;
            let v = region.min.y + (region.max.y - region.min.y) * j as f64 / n as f64;
            let (f, fu, fv) = a.patch.derivatives_at(u, v);
            let d = s.derivatives(u, v, 2);
            let (p, su, sv) = (d.at(0, 0), d.at(1, 0), d.at(0, 1));
            let slack = |size: f64| APPROXIMATION_SLACK * (1.0 + size);
            assert!(
                p.dist(f) <= bounds.position.value() + slack(p.length()),
                "|S − F| = {} exceeds {} at ({u}, {v})",
                p.dist(f),
                bounds.position.value()
            );
            assert!(
                su.dist(fu) <= bounds.u_derivative.value() + slack(su.length()),
                "|S_u − F_u| = {} exceeds {} at ({u}, {v})",
                su.dist(fu),
                bounds.u_derivative.value()
            );
            assert!(
                sv.dist(fv) <= bounds.v_derivative.value() + slack(sv.length()),
                "|S_v − F_v| = {} exceeds {} at ({u}, {v})",
                sv.dist(fv),
                bounds.v_derivative.value()
            );
            let angle = su.cross(sv).angle(fu.cross(fv));
            assert!(
                angle <= bounds.normal_angle.value() + APPROXIMATION_SLACK,
                "the normals differ by {angle} > {} at ({u}, {v})",
                bounds.normal_angle.value()
            );
            for (k, (i, j)) in [(2, 0), (1, 1), (0, 2)].into_iter().enumerate() {
                let x = d.at(i, j).length();
                assert!(
                    x <= a.second_derivatives[k] + slack(x),
                    "|∂u^{i} ∂v^{j} S| = {x} exceeds {} at ({u}, {v})",
                    a.second_derivatives[k]
                );
            }
            let unit = su.cross(sv).normalized().expect("a regular point");
            assert!(
                a.normal_cone.contains(unit),
                "the normal {unit:?} lies outside the cone {:?} at ({u}, {v})",
                a.normal_cone
            );
            let normal = su.cross(sv).length();
            assert!(
                normal >= a.least_normal - slack(normal),
                "|S_u × S_v| = {normal} lies below {} at ({u}, {v})",
                a.least_normal
            );
        }
    }
    a
}

/// The bounds of the partial derivatives of the orders 1 to 3 over `region` ([`SurfaceEval::partial_bounds_to_fourth`])
/// hold the derivatives of `s` at samples inside it, and those of the fourth order are those of
/// [`SurfaceEval::higher_derivative_bounds`], which [`check_higher_derivative_bounds`] checks.
#[cfg(test)]
pub(crate) fn check_partial_bounds(s: &impl SurfaceEval, region: Box2) {
    let partials = s.partial_bounds_to_fourth(region).expect("bounds");
    assert_eq!(partials[3], s.higher_derivative_bounds(region).expect("bounds").fourth);
    let n = APPROXIMATION_SAMPLES;
    let (wu, wv) = (region.max.x - region.min.x, region.max.y - region.min.y);
    for i in 1..n {
        for j in 1..n {
            let u = region.min.x + wu * i as f64 / n as f64;
            let v = region.min.y + wv * j as f64 / n as f64;
            let d = s.derivatives(u, v, 3);
            for (m, bounds) in (1..=3).zip(&partials) {
                for (k, bound) in bounds.iter().enumerate().take(m + 1) {
                    let x = d.at(k, m - k).length();
                    let bound = bound.value();
                    assert!(
                        x <= bound * (1.0 + BOUND_SLACK) + BOUND_SLACK,
                        "|∂u^{k} ∂v^{} S| = {x} exceeds {bound} at ({u}, {v})",
                        m - k
                    );
                }
            }
        }
    }
}

/// The bounds of the third and the fourth derivatives of `s` over `region` hold at a grid of samples: the third
/// against the evaluated ones, the fourth against central difference quotients of the third (where they are finite).
#[cfg(test)]
pub(crate) fn check_higher_derivative_bounds(s: &impl SurfaceEval, region: Box2) {
    let b = s.higher_derivative_bounds(region).expect("bounds");
    let n = APPROXIMATION_SAMPLES;
    let (wu, wv) = (region.max.x - region.min.x, region.max.y - region.min.y);
    for i in 1..n {
        for j in 1..n {
            let u = region.min.x + wu * i as f64 / n as f64;
            let v = region.min.y + wv * j as f64 / n as f64;
            let d = s.derivatives(u, v, 3);
            for k in 0..=3 {
                let x = d.at(k, 3 - k).length();
                assert!(
                    x <= b.third[k].value() * (1.0 + BOUND_SLACK) + BOUND_SLACK,
                    "|∂u^{k} ∂v^{} S| = {x} exceeds {} at ({u}, {v})",
                    3 - k,
                    b.third[k].value()
                );
            }
            if b.fourth.iter().any(|x| !x.is_finite()) {
                continue;
            }
            let (hu, hv) = (STEP * wu, STEP * wv);
            let (du_plus, du_minus) = (s.derivatives(u + hu, v, 3), s.derivatives(u - hu, v, 3));
            let (dv_plus, dv_minus) = (s.derivatives(u, v + hv, 3), s.derivatives(u, v - hv, 3));
            for k in 0..=4 {
                let x = if k == 0 {
                    ((dv_plus.at(0, 3) - dv_minus.at(0, 3)) * (0.5 / hv)).length()
                } else {
                    ((du_plus.at(k - 1, 4 - k) - du_minus.at(k - 1, 4 - k)) * (0.5 / hu)).length()
                };
                assert!(
                    x <= b.fourth[k].value() * (1.0 + DIFFERENCE_TOLERANCE)
                        + DIFFERENCE_TOLERANCE * (1.0 + b.third[0].value()),
                    "|∂u^{k} ∂v^{} S| ≈ {x} exceeds {} at ({u}, {v})",
                    4 - k,
                    b.fourth[k].value()
                );
            }
        }
    }
}

/// The bounds of |C⁽ᵏ⁾| over [t0, t1] hold at samples: k ≤ 3 against the evaluated derivatives, k = 4 against central
/// difference quotients of the third where finite.
#[cfg(test)]
pub(crate) fn check_curve_bounds_to_fourth(c: &impl CurveEval, t0: f64, t1: f64) {
    let b = c
        .derivative_bounds_to_fourth(t0, t1)
        .expect("bounds")
        .map(UpperBound::value);
    let h = STEP * (t1 - t0);
    for t in bound_samples(t0 + h, t1 - h) {
        let d = c.derivatives(t, 3);
        for k in 1..=3 {
            assert!(
                d.at(k).length() <= b[k - 1] * (1.0 + BOUND_SLACK) + BOUND_SLACK,
                "|C^({k})| = {} exceeds {} at {t}",
                d.at(k).length(),
                b[k - 1]
            );
        }
        if b[3].is_finite() {
            let fourth = ((c.derivatives(t + h, 3).at(3) - c.derivatives(t - h, 3).at(3)) * (0.5 / h)).length();
            assert!(
                fourth <= b[3] * (1.0 + DIFFERENCE_TOLERANCE) + DIFFERENCE_TOLERANCE * (1.0 + b[0]),
                "|C⁗| ≈ {fourth} exceeds {} at {t}",
                b[3]
            );
        }
    }
}

/// The bounds per coordinate of |c⁽ᵏ⁾| of a curve in the parameter plane over [t0, t1] hold at samples: k ≤ 3 against
/// the evaluated derivatives, k = 4 against central difference quotients of the third where finite.
#[cfg(test)]
pub(crate) fn check_pcurve_bounds_to_fourth(c: &impl PCurveEval, t0: f64, t1: f64) {
    let b = c.derivative_bounds_to_fourth(t0, t1).expect("bounds");
    let h = STEP * (t1 - t0);
    let holds = |x: f64, bound: f64, slack: f64| x.abs() <= bound * (1.0 + slack) + slack;
    for t in bound_samples(t0 + h, t1 - h) {
        let d = c.derivatives(t, 3);
        for k in 1..=3 {
            let (x, bound) = (d.at(k), b[k - 1]);
            assert!(
                holds(x.x, bound.x, BOUND_SLACK) && holds(x.y, bound.y, BOUND_SLACK),
                "c^({k}) = {x:?} exceeds {bound:?} at {t}"
            );
        }
        let fourth = (c.derivatives(t + h, 3).at(3) - c.derivatives(t - h, 3).at(3)) * (0.5 / h);
        let bound = b[3];
        let slack = DIFFERENCE_TOLERANCE * (1.0 + b[0].length());
        assert!(
            (!bound.x.is_finite() || holds(fourth.x, bound.x, slack))
                && (!bound.y.is_finite() || holds(fourth.y, bound.y, slack)),
            "c⁗ ≈ {fourth:?} exceeds {bound:?} at {t}"
        );
    }
}

/// How far the fall of a bound per halving may stay below its order: the rounding of the bounds.
#[cfg(test)]
const ORDER_SLACK: f64 = 0.99;

/// The region of the same middle as `r`, `factor` times as wide in each direction.
#[cfg(test)]
pub(crate) fn scaled(r: Box2, factor: f64) -> Box2 {
    let (c, h) = (r.center(), (r.max - r.min) * (factor / 2.0));
    Box2::new(c - h, c + h)
}

/// The position bounds over `r` shrunk by half `halvings` times, each over the one before, checked to fall at least by
/// 2^`order` per halving (by more where the bounds of the derivatives tighten with the region, as interval bounds do).
/// Returns the factors per halving.
#[cfg(test)]
pub(crate) fn shrinking(s: &Surface, r: Box2, halvings: usize, order: i32) -> Vec<f64> {
    falling_by(s, r, halvings, f64::from(1_i32 << order) * ORDER_SLACK)
}

/// The position bounds over `r` shrunk by half `halvings` times, each over the one before, checked to fall at least by
/// `factor` per halving. Returns the factors per halving.
#[cfg(test)]
pub(crate) fn falling_by(s: &Surface, r: Box2, halvings: usize, factor: f64) -> Vec<f64> {
    let mut ratios = Vec::new();
    let mut before = check_approximation(s, r).deviation.position.value();
    for k in 1..=halvings {
        let now = check_approximation(s, scaled(r, 1.0 / f64::from(1_i32 << k)))
            .deviation
            .position
            .value();
        let ratio = before / now;
        assert!(
            ratio >= factor,
            "the bound fell by {ratio} per halving, less than {factor}"
        );
        ratios.push(ratio);
        before = now;
    }
    println!("the bounds fell per halving by {ratios:?}");
    ratios
}

/// The region about `at` whose sides the surface maps to about 1 mm each: the half widths 0.5 mm over the lengths of
/// S_u and S_v there.
#[cfg(test)]
pub(crate) fn millimetre_region(s: &impl SurfaceEval, at: Vec2) -> Box2 {
    let d = s.derivatives(at.x, at.y, 1);
    let half = Vec2::new(0.5 / d.at(1, 0).length(), 0.5 / d.at(0, 1).length());
    Box2::new(at - half, at + half)
}

/// The largest distance of the patch of `a` from `s` at a grid of samples over its region: the deviation the bound of
/// the approximation is to be compared with.
#[cfg(test)]
pub(crate) fn sampled_deviation(s: &Surface, a: &crate::Approximation) -> f64 {
    let region = a.patch.region();
    let n = APPROXIMATION_SAMPLES;
    let mut largest: f64 = 0.0;
    for i in 0..=n {
        for j in 0..=n {
            let u = region.min.x + (region.max.x - region.min.x) * i as f64 / n as f64;
            let v = region.min.y + (region.max.y - region.min.y) * j as f64 / n as f64;
            let (f, ..) = a.patch.derivatives_at(u, v);
            largest = largest.max(s.eval(u, v).dist(f));
        }
    }
    largest
}

/// The step to either side of a joint at which the derivatives below its order are compared: small against the
/// sizes of the surfaces of the tests (of the order of 1 to 10) so that the change over twice the step stays below the
/// slack, large against the rounding.
#[cfg(test)]
const JOINT_STEP: f64 = 1e-7;

/// Accepted change, relative to the size of the values, of a derivative that is continuous across a joint over twice
/// [`JOINT_STEP`]: the next derivative times the step, of the order 10⁻⁶ for the surfaces of the tests, with room; a
/// jump is of the order of the values.
#[cfg(test)]
const JOINT_SLACK: f64 = 1e-4;

/// Accepted distance, relative to the size of the surface at the point, of the points of a pole line from each other
/// and of the points one period apart: the rounding of the evaluation.
#[cfg(test)]
const LINE_SLACK: f64 = 1e-9;

/// Every line `s` names over `region` ([`SurfaceEval::singularities`]) lies in it and is what its kind says, and the
/// lines are in their canonical order: a pole is one point along its line; a seam lies in a periodic direction, where
/// the surface one period on is the same; across a joint of order k the derivatives below k are continuous (compared
/// at [`JOINT_STEP`] to either side). Returns the lines.
#[cfg(test)]
pub(crate) fn check_singularities(s: &impl SurfaceEval, region: Box2) -> Vec<crate::Singularity> {
    use crate::SingularityKind;
    let lines = s.singularities(region);
    for w in lines.windows(2) {
        let key = |l: &crate::Singularity| (l.axis.index(), l.at);
        assert!(
            key(&w[0]) < key(&w[1]) || (key(&w[0]) == key(&w[1]) && w[0].kind != w[1].kind),
            "the lines are in their canonical order: {lines:?}"
        );
    }
    let (pu, pv) = s.periods();
    for line in &lines {
        let (along, across) = (line.axis.index(), line.across());
        assert!(
            region.min.component(across) <= line.at && line.at <= region.max.component(across),
            "{line:?} lies in {region:?}"
        );
        let (lo, hi) = (region.min.component(along), region.max.component(along));
        let point = |t: f64, at: f64| Vec2::ZERO.with_component(along, t).with_component(across, at);
        match line.kind {
            SingularityKind::Pole => {
                let p = point(lo, line.at);
                let first = s.eval(p.x, p.y);
                for k in 1..=4 {
                    let q = point(lo + (hi - lo) * k as f64 / 4.0, line.at);
                    assert!(
                        s.eval(q.x, q.y).dist(first) <= LINE_SLACK * (first.length() + 1.0),
                        "{line:?} is one point: {first:?} against {:?}",
                        s.eval(q.x, q.y)
                    );
                }
            }
            SingularityKind::Seam => {
                let period = if across == 0 { pu } else { pv };
                let period = period.expect("a seam lies in a periodic direction");
                let p = point((lo + hi) / 2.0, line.at);
                let q = p.with_component(across, line.at + period);
                let size = s.eval(p.x, p.y).length() + 1.0;
                assert!(
                    s.eval(p.x, p.y).dist(s.eval(q.x, q.y)) <= LINE_SLACK * size,
                    "{line:?} is a seam"
                );
            }
            SingularityKind::Joint(order) => {
                let p = point((lo + hi) / 2.0, line.at);
                let below = order.min(MAX_DERIVATIVE_ORDER + 1) - 1;
                let side = |sign: f64| {
                    let q = p.with_component(across, line.at + sign * JOINT_STEP);
                    s.derivatives(q.x, q.y, below)
                };
                let (minus, plus) = (side(-1.0), side(1.0));
                for k in 0..=below {
                    for i in 0..=k {
                        let (a, b) = (minus.at(i, k - i), plus.at(i, k - i));
                        assert!(
                            (a - b).length() <= JOINT_SLACK * (a.length() + b.length() + 1.0),
                            "the derivative ({i}, {}) is continuous across {line:?}: {a:?} against {b:?}",
                            k - i
                        );
                    }
                }
            }
        }
    }
    lines
}

/// The places per direction at which [`check_derivative_enclosures`] samples a region, its ends included.
#[cfg(test)]
const ENCLOSURE_PLACES: usize = 9;

/// The quarters of a region over which [`check_enclosures_shrink`] follows the widest enclosure.
#[cfg(test)]
const ENCLOSURE_QUARTERINGS: usize = 4;

/// The largest share of the widest enclosure over a region that remains over its quarter: about a half, as the
/// enclosures in the centred form or of a wave fall with the width of the region; three quarters with room, as for
/// the sweep.
#[cfg(test)]
const ENCLOSURE_FALL: f64 = 0.75;

/// The enclosures of the partial derivatives over `region` ([`SurfaceEval::derivative_enclosures`]) hold every
/// coordinate, with its sign, of the derivatives at [`ENCLOSURE_PLACES`]² places of the region: those up to the third
/// order as evaluated, within [`BOUND_SLACK`] relative to their size; the fourth as central difference quotients of
/// the third, within [`DIFFERENCE_TOLERANCE`] relative to the size of the third. Returns the width of the widest
/// range of the orders 1 to `through`.
#[cfg(test)]
pub(crate) fn check_derivative_enclosures(s: &impl SurfaceEval, region: Box2, through: usize) -> f64 {
    let e = s.derivative_enclosures(region).expect("enclosures");
    let (wu, wv) = (region.max.x - region.min.x, region.max.y - region.min.y);
    let n = ENCLOSURE_PLACES - 1;
    let holds = |r: pm_numerics::Range, x: f64, slack: f64, what: String| {
        assert!(r.lo() <= x + slack && x - slack <= r.hi(), "{what}: {x} outside {r:?}");
    };
    for a in 0..=n {
        for b in 0..=n {
            let u = region.min.x + wu * a as f64 / n as f64;
            let v = region.min.y + wv * b as f64 / n as f64;
            let d = s.derivatives(u, v, 3);
            let mut third = 0.0_f64;
            for order in 1..=3 {
                for i in 0..=order {
                    let x = d.at(i, order - i);
                    if order == 3 {
                        third = third.max(x.length());
                    }
                    for k in 0..3 {
                        let what = format!("∂u^{i} ∂v^{} coordinate {k} at ({u}, {v})", order - i);
                        holds(
                            e.at(i, order - i)[k],
                            x.component(k),
                            BOUND_SLACK * (1.0 + x.length()),
                            what,
                        );
                    }
                }
            }
            let (hu, hv) = (STEP * wu, STEP * wv);
            let (du_plus, du_minus) = (s.derivatives(u + hu, v, 3), s.derivatives(u - hu, v, 3));
            let (dv_plus, dv_minus) = (s.derivatives(u, v + hv, 3), s.derivatives(u, v - hv, 3));
            for i in 0..=4 {
                let x = if i == 0 {
                    (dv_plus.at(0, 3) - dv_minus.at(0, 3)) * (0.5 / hv)
                } else {
                    (du_plus.at(i - 1, 4 - i) - du_minus.at(i - 1, 4 - i)) * (0.5 / hu)
                };
                for k in 0..3 {
                    let what = format!("∂u^{i} ∂v^{} coordinate {k} at ({u}, {v})", 4 - i);
                    let slack = DIFFERENCE_TOLERANCE * (1.0 + third + x.length());
                    holds(e.at(i, 4 - i)[k], x.component(k), slack, what);
                }
            }
        }
    }
    (1..=through)
        .flat_map(|order| (0..=order).map(move |i| (i, order - i)))
        .flat_map(|(i, j)| e.at(i, j))
        .map(|r| r.hi() - r.lo())
        .fold(0.0, f64::max)
}

/// The tight bounds of the higher derivatives of `s` over `region` ([`SurfaceEval::tight_higher_derivative_bounds`])
/// are never above the cheap ones ([`SurfaceEval::higher_derivative_bounds`]), entry by entry.
#[cfg(test)]
pub(crate) fn check_tight_not_above_cheap(s: &impl SurfaceEval, region: Box2) {
    let tight = s.tight_higher_derivative_bounds(region).expect("bounds");
    let cheap = s.higher_derivative_bounds(region).expect("bounds");
    let pairs = tight
        .third
        .iter()
        .zip(&cheap.third)
        .chain(tight.fourth.iter().zip(&cheap.fourth));
    for (t, c) in pairs {
        assert!(
            t.value() <= c.value(),
            "{region:?}: the tight bound {t:?} above the cheap {c:?}"
        );
    }
}

/// The enclosures hold the derivatives ([`check_derivative_enclosures`]) over `region` and over its quarters towards
/// its middle, [`ENCLOSURE_QUARTERINGS`] times, and the widest of them falls to at most [`ENCLOSURE_FALL`] of itself
/// per quartering: they shrink with the region to the values at a point. Over each region the tight bounds are never
/// above the cheap ones ([`check_tight_not_above_cheap`]). Those of the orders 1 to `through`: a type
/// whose highest order is built from bounds of lengths that nothing centres passes 3: the sweep, whose fourth takes
/// the fifth derivative of the spine symmetric about 0. A loft may also lack signed fourth derivatives
/// on its sections or guides.
#[cfg(test)]
pub(crate) fn check_enclosures_shrink(s: &impl SurfaceEval, region: Box2, through: usize) {
    let mut region = region;
    let mut before = check_derivative_enclosures(s, region, through);
    check_tight_not_above_cheap(s, region);
    for _ in 0..ENCLOSURE_QUARTERINGS {
        let c = region.center();
        let half = Vec2::new((region.max.x - region.min.x) / 4.0, (region.max.y - region.min.y) / 4.0);
        region = Box2::new(c - half, c + half);
        let width = check_derivative_enclosures(s, region, through);
        check_tight_not_above_cheap(s, region);
        assert!(
            width <= ENCLOSURE_FALL * before,
            "the enclosures over a quarter, {width}, against {before}"
        );
        before = width;
    }
}

/// A number in double-double arithmetic, hi + lo with |lo| at most half a unit of hi: about 106 bits, the reference
/// against which the levels over ranges are checked. Dekker's splitting and products, no fused operation.
#[derive(Clone, Copy, Debug)]
#[cfg(test)]
pub(crate) struct Dd {
    pub(crate) hi: f64,
    pub(crate) lo: f64,
}

#[cfg(test)]
impl Dd {
    /// a + b exactly as a sum and its rounding error.
    pub(crate) fn two_sum(a: f64, b: f64) -> Dd {
        let s = a + b;
        let bb = s - a;
        Dd {
            hi: s,
            lo: (a - (s - bb)) + (b - bb),
        }
    }

    /// The halves of a number whose products are exact (Dekker).
    pub(crate) fn split(a: f64) -> (f64, f64) {
        let c = 134_217_729.0 * a;
        let hi = c - (c - a);
        (hi, a - hi)
    }

    /// a · b exactly as a product and its rounding error.
    pub(crate) fn two_product(a: f64, b: f64) -> Dd {
        let p = a * b;
        let ((ah, al), (bh, bl)) = (Dd::split(a), Dd::split(b));
        Dd {
            hi: p,
            lo: ((ah * bh - p) + ah * bl + al * bh) + al * bl,
        }
    }

    /// hi + lo renormalized.
    pub(crate) fn normal(hi: f64, lo: f64) -> Dd {
        let s = hi + lo;
        Dd {
            hi: s,
            lo: lo - (s - hi),
        }
    }

    /// The sign of the number.
    pub(crate) fn sign(self) -> f64 {
        if self.hi != 0.0 { self.hi } else { self.lo }
    }
}

#[cfg(test)]
impl JetScalar for Dd {
    fn constant(value: f64) -> Dd {
        Dd { hi: value, lo: 0.0 }
    }

    fn plus(self, other: Dd) -> Dd {
        let s = Dd::two_sum(self.hi, other.hi);
        Dd::normal(s.hi, s.lo + self.lo + other.lo)
    }

    fn minus(self, other: Dd) -> Dd {
        self.plus(Dd {
            hi: -other.hi,
            lo: -other.lo,
        })
    }

    fn times(self, other: Dd) -> Dd {
        let p = Dd::two_product(self.hi, other.hi);
        Dd::normal(p.hi, p.lo + self.hi * other.lo + self.lo * other.hi)
    }

    fn scaled(self, factor: f64) -> Dd {
        self.times(Dd::constant(factor))
    }

    fn over(self, other: Dd) -> Dd {
        let q1 = self.hi / other.hi;
        let r = self.minus(other.scaled(q1));
        let q2 = r.hi / other.hi;
        let r = r.minus(other.scaled(q2));
        let q3 = r.hi / other.hi;
        Dd::normal(q1, q2).plus(Dd::constant(q3))
    }

    fn root(self) -> Dd {
        let x = Dd::constant(pm_numerics::sqrt(self.hi));
        x.plus(self.minus(x.times(x)).over(x.scaled(2.0)))
    }
}

/// The line `origin` + t · `direction` over [lo, hi] as the data of an intersection: a quintic bounded at both ends,
/// with [`crate::DomainLimit::EndOfData`] unless `limits` says otherwise.
pub fn straight_data<P: pm_numerics::InnerProductSpace>(
    origin: P,
    direction: P,
    (lo, hi): (f64, f64),
    limits: [crate::DomainLimit; 2],
) -> crate::Nurbs<P> {
    let points: [P; 6] = std::array::from_fn(|k| origin + direction * (lo + (hi - lo) * k as f64 / 5.0));
    crate::Nurbs::from_c2_quintics(&[lo, hi], &[points], None)
        .expect("a straight quintic is regular")
        .bounded(limits)
}

/// A continuation of the line `origin` + t · `direction` on two planes, whose data reach over `data`: every piece is
/// the line from where it starts to its target, with its straight images in both parameter planes, as far as `reach`;
/// beyond it [`crate::DomainLimit::Singular`]. Counts the pieces asked per end.
#[derive(Debug)]
pub struct StraightContinuation {
    origin: Vec3,
    direction: Vec3,
    images: [(Vec2, Vec2); 2],
    data: (f64, f64),
    reach: (f64, f64),
    asked: [std::sync::atomic::AtomicUsize; 2],
}

impl StraightContinuation {
    /// The continuation of the line on `surfaces` (planes), with data over `data`, as far as `reach`.
    pub fn new(
        origin: Vec3,
        direction: Vec3,
        surfaces: [&Surface; 2],
        data: (f64, f64),
        reach: (f64, f64),
    ) -> StraightContinuation {
        let image = |s: &Surface| {
            let uv = |p: Vec3| s.uv_of(p, Vec2::ZERO).expect("a plane");
            let at = uv(origin);
            (at, uv(origin + direction) - at)
        };
        StraightContinuation {
            origin,
            direction,
            images: surfaces.map(image),
            data,
            reach,
            asked: [Default::default(), Default::default()],
        }
    }

    /// The pieces asked at `end` so far.
    pub fn asked(&self, end: usize) -> usize {
        self.asked[end].load(std::sync::atomic::Ordering::SeqCst)
    }

    /// The curve of the data on the plane `lane`.
    pub fn image(&self, lane: usize, range: (f64, f64)) -> crate::NurbsCurve2 {
        let (at, along) = self.images[lane];
        straight_data(at, along, range, [crate::DomainLimit::EndOfData; 2])
    }
}

impl crate::Continuation for StraightContinuation {
    fn beyond(
        &self,
        from: Option<&crate::CurveContinuation>,
        end: usize,
        target: f64,
    ) -> Result<crate::CurveContinuation, crate::DomainLimit> {
        self.asked[end].fetch_add(1, std::sync::atomic::Ordering::SeqCst);
        let at = match from {
            None => [self.data.0, self.data.1][end],
            Some(piece) => {
                let r = piece
                    .curve
                    .domain(f64::NEG_INFINITY, f64::INFINITY)
                    .range
                    .expect("a piece has a domain");
                [r.lo(), r.hi()][end]
            }
        };
        let range = if end == 0 { (target, at) } else { (at, target) };
        if range.0 < self.reach.0 || range.1 > self.reach.1 {
            return Err(crate::DomainLimit::Singular);
        }
        let curve = straight_data(self.origin, self.direction, range, [crate::DomainLimit::EndOfData; 2]);
        Ok(crate::CurveContinuation {
            curve: crate::Curve::Nurbs(std::sync::Arc::new(curve)),
            pcurves: [0, 1].map(|k| crate::PCurve::Nurbs2(std::sync::Arc::new(self.image(k, range)))),
        })
    }

    fn extended(
        &self,
        own: &crate::CurveContinuation,
        end: usize,
        target: f64,
    ) -> Result<crate::CurveContinuation, crate::DomainLimit> {
        own.followed_by(&self.beyond(None, end, target)?, end)
    }
}
