//! Where a piece of a curve crosses a plane, e.g. where an edge of the model pierces the plane of a sketch: in closed
//! form, because the height of every analytic curve above a plane is a line or a sinusoid of its parameter.
//!
//! A curve that lies in the plane, or in a parallel one, crosses it nowhere: whether it does is decided with the rule
//! for directions of the tolerance model, its direction (or the normal of its plane) against the normal of the plane
//! times the size of the piece. A piece that ends in the plane, e.g. an edge at the plane of a face it ends at, crosses
//! it at that end, however little the computed end falls short of it within the tolerance. An intersection curve, whose
//! height has no closed form, crosses where the general way of a curve against a surface finds it piercing or touching
//! the plane.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval, Frame, Plane, Surface, Wave, WaveZeros, representative_from};
use pm_numerics::{Box2, Comparison, Placement, Range, clamp_exact, classify, compare_exact};

use crate::curve_surface::intersect_surface;
use crate::{Contact, IntersectionError};

/// The height of a curve above the plane z = 0 of a frame as a function of its parameter: a line rises linearly, a
/// conic o + a·cos t·x + b·sin t·y oscillates as the wave h₀ + p·cos t + q·sin t. The one place where the height of a
/// curve is written in closed form, for the crossings with a plane and the intersection of a curve with a plane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Height {
    /// h(t) = `h0` + `rate` · t.
    Linear {
        /// The height at t = 0.
        h0: f64,
        /// The change per unit of t.
        rate: f64,
    },
    /// h(t) is the wave about the height of the centre.
    Conic(Wave),
}

impl Height {
    /// The height of `curve` above the plane z = 0 of `frame`; empty for a NURBS curve, an intersection curve or a curve
    /// on a surface, whose height has no closed form.
    pub(crate) fn of(curve: &Curve, frame: &Frame) -> Option<Height> {
        let normal = frame.z();
        let conic = |f: &Frame, a: f64, b: f64| {
            let (p, q) = (a * f.x().dot(normal), b * f.y().dot(normal));
            Height::Conic(Wave::new(frame.local(f.origin()).z, p, q))
        };
        Some(match curve {
            Curve::Line(line) => Height::Linear {
                h0: frame.local(line.origin()).z,
                rate: line.direction().dot(normal),
            },
            Curve::Circle(circle) => conic(circle.frame(), circle.radius(), circle.radius()),
            Curve::Ellipse(ellipse) => conic(ellipse.frame(), ellipse.major(), ellipse.minor()),
            Curve::Nurbs(_) | Curve::Surface(_) => return None,
        })
    }

    /// The parameters where the height reaches 0 within `tol`, with how: a line once, a conic twice or in one touch where
    /// the depth R − |h₀| of the sinusoid is within `tol`, or not at all. Only for a curve not parallel to the plane.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn zeros(&self, tol: f64) -> Vec<(f64, Contact)> {
        match *self {
            Height::Linear { h0, rate } => vec![(-h0 / rate, Contact::Transversal)],
            Height::Conic(wave) => match wave.zeros(tol) {
                WaveZeros::None => Vec::new(),
                WaveZeros::Touch(t) => vec![(t, Contact::Tangential)],
                WaveZeros::Two(a, b) => vec![(a, Contact::Transversal), (b, Contact::Transversal)],
            },
        }
    }

    /// The height at t.
    pub(crate) fn at(&self, t: f64) -> f64 {
        match *self {
            Height::Linear { h0, rate } => h0 + rate * t,
            Height::Conic(wave) => wave.at(t),
        }
    }

    /// The signed heights over [t0, t1], including the ends and every extremum within the requested range.
    ///
    /// # Preconditions
    /// t0 <= t1, both finite.
    ///
    /// # Cost
    /// O(1), no allocation: the ends of a line, the range of a sinusoid for a conic.
    pub(crate) fn range(&self, t0: f64, t1: f64) -> Range {
        match *self {
            Height::Linear { .. } => Range::spanning(self.at(t0), self.at(t1)),
            Height::Conic(wave) => wave.range(t0, t1),
        }
    }

    /// Whether the height stays within `tol` of 0 between the parameters `a` and `b`, given in any order; on a conic
    /// the shorter way around.
    ///
    /// # Cost
    /// O(1).
    fn stays_within(&self, a: f64, b: f64, tol: f64) -> bool {
        let b = match self {
            Height::Linear { .. } => b,
            Height::Conic(_) => representative_from(b, a - 0.5 * TAU, TAU),
        };
        let (from, to) = Range::spanning(a, b).ends();
        let (lowest, highest) = self.range(from, to).ends();
        [lowest, highest].map(|h| classify(h, tol)) == [Comparison::Within; 2]
    }
}

/// True if the piece of `curve` of size `size` (the diagonal of its box) lies parallel to the plane z = 0 of `frame`
/// by the rule for directions of the tolerance model: the sine of the angle between its direction (a line) or the
/// normal of its plane (a conic) and the plane, times `size`, is at most `tol`. Never a NURBS curve, an intersection
/// curve or a curve on a surface: they have no single direction or plane.
pub(crate) fn is_parallel(curve: &Curve, frame: &Frame, size: f64, tol: f64) -> bool {
    let normal = frame.z();
    match curve {
        Curve::Nurbs(_) | Curve::Surface(_) => false,
        Curve::Line(line) => line.direction().is_perpendicular_within(normal, size, tol),
        Curve::Circle(circle) => circle.frame().z().is_parallel_within(normal, size, tol),
        Curve::Ellipse(ellipse) => ellipse.frame().z().is_parallel_within(normal, size, tol),
    }
}

/// See [`crate::GeometricAlgorithmsCurve::plane_crossings`].
pub(crate) fn plane_crossings(
    curve: &Curve,
    t0: f64,
    t1: f64,
    frame: &Frame,
    tol: f64,
) -> Result<Vec<f64>, IntersectionError> {
    assert!(
        compare_exact(
            t0,
            t1,
            "the ends of a piece, whose order is a precondition checked as given"
        ) != Ordering::Greater
            && t0.is_finite()
            && t1.is_finite(),
        "a piece of a curve has a finite range t0 <= t1, got {t0} and {t1}"
    );
    assert!(
        compare_exact(tol, 0.0, "a tolerance, whose sign is a precondition checked as given") == Ordering::Greater,
        "a tolerance is positive, got {tol}"
    );
    let Some(height) = Height::of(curve, frame) else {
        // The general way: the points of the curve × the plane as a surface, without its sections.
        let plane = Surface::Plane(Plane::new(*frame));
        let x = intersect_surface(curve, &plane, t0, t1, Box2::unbounded(), tol)?;
        return Ok(x.points.iter().map(|p| p.t).collect());
    };
    let size = curve.bounding_box(t0, t1).diagonal();
    if is_parallel(curve, frame, size, tol) {
        return Ok(Vec::new());
    }
    let linear = matches!(height, Height::Linear { .. });
    let mut crossings: Vec<f64> = height
        .zeros(tol)
        .into_iter()
        .map(|(t, _)| if linear { t } else { representative_from(t, t0, TAU) })
        .collect();
    // Parameters from the closed form, compared with the range by the parameter resolution; one within it at an end
    // is that end, moved onto it, so that the parameters lie in [t0, t1] as the caller evaluates them.
    let range = Range::new(t0, t1);
    crossings.retain(|&t| match range.holds(t) {
        Placement::Within => true,
        Placement::Before | Placement::Beyond => false,
    });
    for t in &mut crossings {
        *t = clamp_exact(
            *t,
            t0,
            t1,
            "a parameter within the range by its resolution, moved onto it",
        );
    }
    // An end in the plane whose crossing the closed form puts beyond it: the height decides, not the parameter.
    for end in [t0, t1] {
        let is_in_plane = classify(height.at(end), tol) == Comparison::Within;
        if is_in_plane && !crossings.iter().any(|&t| height.stays_within(end, t, tol)) {
            crossings.push(end);
        }
    }
    crossings.sort_by(|a, b| {
        compare_exact(
            *a,
            *b,
            "parameters of crossings, sorted exactly: a tolerance would not be transitive, and equal ones are merged",
        )
    });
    crossings.dedup();
    Ok(crossings)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI};

    use std::sync::Arc;

    use pm_geometry::{Circle, DomainLimit, Line};

    use crate::march::{Side, SurfacePair, TracedBranch};
    use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

    use super::*;

    fn ground() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    #[test]
    fn a_line_crosses_once_within_its_range_and_never_in_the_plane() {
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, -3.0), Vec3::new(0.0, 0.6, 0.8)));
        assert_eq!(
            plane_crossings(&line, 0.0, 10.0, &ground(), LINEAR_RESOLUTION)
                .expect("a line or a conic crosses in closed form"),
            vec![3.75]
        );
        assert!(
            plane_crossings(&line, 0.0, 3.0, &ground(), LINEAR_RESOLUTION)
                .expect("a line or a conic crosses in closed form")
                .is_empty()
        );
        let flat = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
        assert!(
            plane_crossings(&flat, 0.0, 10.0, &ground(), LINEAR_RESOLUTION)
                .expect("a line or a conic crosses in closed form")
                .is_empty()
        );
    }

    #[test]
    fn an_upright_circle_crosses_twice_in_the_order_of_its_parameter() {
        // Radius 2 around (0, 0, 1) in the plane y = 0, its y axis along −z: its height is 1 − 2·sin t.
        let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let crossings = plane_crossings(&circle, 0.0, TAU, &ground(), LINEAR_RESOLUTION)
            .expect("a line or a conic crosses in closed form");
        assert_eq!(crossings.len(), 2);
        for &t in &crossings {
            assert!(circle.eval(t).z.abs() <= 1e-12, "{t}");
        }
        assert!(crossings[0] < crossings[1]);
        // The half from π to 2π stays above the plane; the quarter up to π/2 crosses once.
        assert!(
            plane_crossings(&circle, PI, TAU, &ground(), LINEAR_RESOLUTION)
                .expect("a line or a conic crosses in closed form")
                .is_empty()
        );
        assert_eq!(
            plane_crossings(&circle, 0.0, FRAC_PI_2, &ground(), LINEAR_RESOLUTION)
                .expect("a line or a conic crosses in closed form")
                .len(),
            1
        );
    }

    #[test]
    fn a_circle_reaching_the_plane_within_the_tolerance_touches_it_once_at_its_extreme() {
        // Radius 2 in the plane y = 0 about (0, 0, h), its y axis along −z: its height is h − 2·sin t, lowest at π/2.
        let circle_at = |h: f64| {
            let frame = Frame::new(Vec3::new(0.0, 0.0, h), Vec3::Y, Vec3::X).expect("not parallel");
            Curve::Circle(Circle::new(frame, 2.0))
        };
        let tol = LINEAR_RESOLUTION;
        // Short of the plane, or into it, by less than the tolerance: one touch at the lowest point.
        for h in [2.0 + 0.5 * tol, 2.0 - 0.5 * tol, 2.0] {
            let crossings = plane_crossings(&circle_at(h), 0.0, TAU, &ground(), tol)
                .expect("a line or a conic crosses in closed form");
            assert_eq!(crossings.len(), 1, "{h}: {crossings:?}");
            assert!((crossings[0] - FRAC_PI_2).abs() <= 1e-12, "{h}: {crossings:?}");
        }
        // Beyond the tolerance: nothing above the plane, two crossings into it.
        let crossings = |h: f64| {
            plane_crossings(&circle_at(h), 0.0, TAU, &ground(), tol).expect("a line or a conic crosses in closed form")
        };
        assert!(crossings(2.0 + 2.0 * tol).is_empty());
        assert_eq!(crossings(2.0 - 2.0 * tol).len(), 2);
    }

    #[test]
    fn a_crossing_within_the_parameter_resolution_of_an_end_lies_at_the_end() {
        // The line crosses at t = 3.75; a range ending a rounding before it holds the crossing, moved onto its end.
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, -3.0), Vec3::new(0.0, 0.6, 0.8)));
        let end = 3.75 - 1e-15;
        let crossings = plane_crossings(&line, 0.0, end, &ground(), LINEAR_RESOLUTION)
            .expect("a line or a conic crosses in closed form");
        assert_eq!(crossings, vec![end]);
    }

    #[test]
    fn a_piece_that_ends_in_the_plane_within_the_tolerance_crosses_it_there_once() {
        let tol = LINEAR_RESOLUTION;
        let crossings = |curve: &Curve, t0: f64, t1: f64| {
            plane_crossings(curve, t0, t1, &ground(), tol).expect("a line or a conic crosses in closed form")
        };
        // Upright from −3 to just short of the plane, and past it.
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, -3.0), Vec3::Z));
        for off in [0.9, 1e-3, 0.0, -1e-3, -0.9] {
            let end = 3.0 - off * tol;
            let found = crossings(&line, 0.0, end);
            assert!(found.len() == 1 && (found[0] - 3.0).abs() <= tol, "{off}: {found:?}");
            // The same from the other side: the piece that starts there.
            assert_eq!(crossings(&line, end, 10.0).len(), 1, "{off}");
        }
        assert!(crossings(&line, 0.0, 3.0 - 1.1 * tol).is_empty());
        // The height of the half circle of radius 2 about the origin is −2·sin t: both ends lie in the plane.
        let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let short = 0.25 * tol;
        assert_eq!(crossings(&circle, short, PI - short), [short, PI - short]);
        // The whole circle from just behind its crossing on: the crossing at the seam counts once.
        assert_eq!(crossings(&circle, short, short + TAU).len(), 2);
        // Near its lowest point 1e-7 below the plane a circle touches it over a piece, which is one contact.
        let low = Frame::new(Vec3::new(0.0, 0.0, 2.0 - 0.1 * tol), Vec3::Y, Vec3::X).expect("not parallel");
        let low = Curve::Circle(Circle::new(low, 2.0));
        assert_eq!(crossings(&low, 0.0, FRAC_PI_2 - 1e-5).len(), 1);
    }

    #[test]
    fn a_circle_parallel_to_the_plane_or_out_of_reach_crosses_nowhere() {
        let parallel = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Z, Vec3::X).expect("not parallel"),
            2.0,
        ));
        assert!(
            plane_crossings(&parallel, 0.0, TAU, &ground(), LINEAR_RESOLUTION)
                .expect("a line or a conic crosses in closed form")
                .is_empty()
        );
        let high = Curve::Circle(Circle::new(
            Frame::new(Vec3::new(0.0, 0.0, 5.0), Vec3::Y, Vec3::X).expect("not parallel"),
            2.0,
        ));
        assert!(
            plane_crossings(&high, 0.0, TAU, &ground(), LINEAR_RESOLUTION)
                .expect("a line or a conic crosses in closed form")
                .is_empty()
        );
    }

    /// A closed intersection curve: an oblique plane through the origin cuts the cylinder of radius 2 about z in an
    /// ellipse, traced, as the data of the branch.
    fn traced_ellipse() -> Curve {
        let normal = Vec3::new(0.0, 1.0, 2.0).normalized().expect("not zero");
        let plane = Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, normal, Vec3::X).expect("not parallel"),
        ));
        let cylinder = Surface::Cylinder(pm_geometry::Cylinder::new(ground(), 2.0));
        let pair = SurfacePair::new(plane, cylinder, Some(Side::A));
        let start = pair
            .correct(
                Vec3::new(2.0, 0.0, 0.0),
                Vec3::Y,
                Vec2::new(2.0, 0.0),
                Vec2::new(0.0, 0.0),
            )
            .expect("on both");
        let branch = TracedBranch::new(pair, start, true);
        let period = branch.period().expect("a closed branch");
        let data = branch
            .curves(0.0, period, [DomainLimit::EndOfData; 2])
            .expect("regular");
        Curve::Nurbs(Arc::new(data.curve))
    }

    #[test]
    fn an_intersection_curve_crosses_a_plane_where_the_general_way_finds_it() {
        let ellipse = traced_ellipse();
        let p = ellipse.period().expect("closed");
        let across = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
        let crossings = plane_crossings(&ellipse, 0.0, p, &across, LINEAR_RESOLUTION).expect("converges");
        assert_eq!(crossings.len(), 2, "{crossings:?}");
        for t in crossings {
            assert!(ellipse.eval(t).x.abs() < LINEAR_RESOLUTION, "at {t}");
        }
    }
}
