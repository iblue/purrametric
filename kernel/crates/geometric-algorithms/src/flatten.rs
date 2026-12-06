//! The orthogonal projection of a piece of a curve into a plane, e.g. of an edge of the model into the plane of a
//! sketch: what the piece becomes there, decided with a tolerance.
//!
//! The projection along the normal is affine, so a line stays a line and a conic a conic. Which of them the image is
//! depends on how the curve lies to the plane, and that decision needs a tolerance: a line along the normal shrinks to
//! a point, a circle in a parallel plane keeps its shape, one whose plane contains the normal (seen edge-on) becomes a
//! segment, every other one an ellipse. The rule is that for directions in the tolerance model: a direction counts as
//! parallel if the sine of its angle times the size of the piece is at most the tolerance, because that is how far the
//! image can be off.
//!
//! A NURBS curve has no direction to decide by; its image is decided by the points of its pieces in Bernstein form,
//! whose hull holds the curve and so its image: the image is a point if they lie within the tolerance of one point, a
//! segment if they lie within the tolerance of one line, and neither otherwise. A segment reaches from the smallest to
//! the largest place the piece reaches along the line, which the curve itself decides, not its hull.

use std::cmp::Ordering;

use pm_geometry::{Curve, CurveEval, Ellipse2, Frame, Frame2, NurbsCurve, Wave};
use pm_numerics::{Comparison, SymmetricEigen2, Vec2, Vec3, classify, compare_exact, largest_exact};

/// What a piece of a curve becomes in a plane, in the coordinates of the plane (the plane z = 0 of a frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Flattened {
    /// One point: a line along the normal.
    Point(Vec2),
    /// A segment from the first point to the second: a line (the images of its ends), or a circle or an ellipse seen
    /// edge-on (the images of the outermost points of the piece, the one nearer to the image of its start first).
    Segment(Vec2, Vec2),
    /// A circle in a plane parallel to the plane, shown at its size: the image of every point of the piece lies on
    /// it, at the same angle.
    Circle {
        /// The image of the centre.
        center: Vec2,
        /// The radius, unchanged.
        radius: f64,
    },
    /// An ellipse: a circle in a tilted plane, or an ellipse not seen edge-on. The same set of points as the image;
    /// its parameter is its own, not that of the curve.
    Ellipse(Ellipse2),
}

/// See [`crate::GeometricAlgorithmsCurve::flatten`].
pub(crate) fn flatten(curve: &Curve, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Option<Flattened> {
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
    let size = curve.bounding_box(t0, t1).diagonal();
    let image = |p: Vec3| frame.local(p).xy();
    let parallel = |d: Vec3| d.is_parallel_within(frame.z(), size, tol);
    // A conic c(t) = o + a·cos t·x + b·sin t·y (a circle has a = b): a segment if its plane contains the normal,
    // otherwise its image is o′ + cos t·u + sin t·v with u and v the images of a·x and b·y.
    let conic = |f: &Frame, a: f64, b: f64| {
        let center = image(f.origin());
        let u = frame.local_vector(f.x() * a).xy();
        let v = frame.local_vector(f.y() * b).xy();
        if f.z().is_perpendicular_within(frame.z(), size, tol) {
            edge_on(center, u, v, t0, t1)
        } else {
            Flattened::Ellipse(ellipse_of(center, u, v))
        }
    };
    Some(match curve {
        Curve::Line(line) => {
            if parallel(line.direction()) {
                Flattened::Point(image(line.eval(t0)))
            } else {
                Flattened::Segment(image(line.eval(t0)), image(line.eval(t1)))
            }
        }
        Curve::Circle(circle) => {
            if parallel(circle.frame().z()) {
                Flattened::Circle {
                    center: image(circle.frame().origin()),
                    radius: circle.radius(),
                }
            } else {
                conic(circle.frame(), circle.radius(), circle.radius())
            }
        }
        Curve::Ellipse(ellipse) => conic(ellipse.frame(), ellipse.major(), ellipse.minor()),
        Curve::Nurbs(nurbs) => return nurbs_image(nurbs, t0, t1, frame, tol),
        Curve::Surface(_) => return None,
    })
}

/// What a NURBS curve over [t0, t1] becomes in the plane z = 0 of `frame` where its image is a point or a segment,
/// decided by the images of the points of its pieces in Bernstein form (see the module); none where it is neither, and
/// where a ray of its extension reaches to infinity over the range.
///
/// The line is the one through `first` and `last`, the image of the point farthest from the image of the first point
/// and the image of the point farthest from `first`: found in two passes instead of by comparing every pair. Every
/// image lies within the length of that chord of `first`, and where the images lie on a line it is that line.
///
/// # Preconditions
/// Those of [`flatten`].
fn nurbs_image(nurbs: &NurbsCurve, t0: f64, t1: f64, frame: &Frame, tol: f64) -> Option<Flattened> {
    let image = |p: Vec3| frame.local(p).xy();
    let hull: Vec<Vec2> = nurbs.hull(t0, t1)?.into_iter().map(image).collect();
    let farthest_from = |from: Vec2| {
        hull.iter().copied().fold(from, |far, q| {
            let nearer = compare_exact(
                (q - from).length(),
                (far - from).length(),
                "distances of the images of the points of a hull from one of them, the farthest of which ends the \
                 chord; on a tie either gives a chord of the same length",
            ) != Ordering::Greater;
            if nearer { far } else { q }
        })
    };
    let start = image(nurbs.eval(t0));
    let first = farthest_from(*hull.first()?);
    let last = farthest_from(first);
    let chord = last - first;
    match classify(chord.length(), tol) {
        Comparison::Less | Comparison::Within => return Some(Flattened::Point(start)),
        Comparison::Greater => {}
    }
    let w = chord.normalized()?;
    let width = largest_exact(
        hull.iter().map(|&q| (q - first).cross(w).abs()),
        0.0,
        "distances of the images of the points of a hull from the line of the chord, the largest of which is the width",
    );
    match classify(width, tol) {
        Comparison::Less | Comparison::Within => {}
        Comparison::Greater => return None,
    }
    // The place along the line of a point of the curve is w · (image − first), which is the product of the curve with
    // the direction w of the plane in space, less what the origin and the first point put in.
    let along = frame.x() * w.x + frame.y() * w.y;
    let offset = along.dot(frame.origin()) + w.dot(first);
    let (lo, hi) = nurbs.extent_along_tightly(t0, t1, along, tol)?;
    Some(segment_from_nearer_end(
        first,
        w,
        lo - offset,
        hi - offset,
        w.dot(start - first),
    ))
}

/// The segment on the line through `origin` along the unit vector `w` from the place `lo` to the place `hi` along it,
/// the end nearer to the place `start` of the image of the start of the piece first; where the start lies midway,
/// either order is the same segment, and the lower end comes first.
fn segment_from_nearer_end(origin: Vec2, w: Vec2, lo: f64, hi: f64, start: f64) -> Flattened {
    let (first, second) = match compare_exact(
        (start - lo).abs(),
        (hi - start).abs(),
        "distances of the start from the two ends of the segment, the nearer first; a tie gives the same segment",
    ) {
        Ordering::Less | Ordering::Equal => (lo, hi),
        Ordering::Greater => (hi, lo),
    };
    Flattened::Segment(origin + w * first, origin + w * second)
}

/// The ellipse o + cos t·u + sin t·v given by the conjugate semi-diameters u and v: its semi-axes are the square
/// roots of the eigenvalues of u·uᵀ + v·vᵀ, along its eigenvectors, and it runs counterclockwise if u × v is positive.
fn ellipse_of(center: Vec2, u: Vec2, v: Vec2) -> Ellipse2 {
    let eigen = SymmetricEigen2::new(u.x * u.x + v.x * v.x, u.x * u.y + v.x * v.y, u.y * u.y + v.y * v.y);
    let (major, minor) = (eigen.larger_root(), eigen.smaller_root());
    let axis = eigen.axis();
    // The conic is not seen edge-on (decided by the caller with the tolerance): u × v, the area of its image spanned by
    // the semi-diameters, is not zero, and its sign is the sense of the image.
    let turn = match compare_exact(
        u.cross(v),
        0.0,
        "the area spanned by the images of the semi-diameters of a conic not seen edge-on, which is not zero",
    ) {
        Ordering::Greater | Ordering::Equal => 1.0,
        Ordering::Less => -1.0,
    };
    Ellipse2::new(Frame2::new(center, axis, axis.perpendicular() * turn), major, minor)
}

/// A conic seen edge-on: its image runs along one direction w, at the wave s(t) = (u · w)·cos t + (v · w)·sin t from the
/// image of the centre. The segment reaches from the smallest to the largest s over [t0, t1], from the end nearer to
/// the image of the start.
fn edge_on(center: Vec2, u: Vec2, v: Vec2, t0: f64, t1: f64) -> Flattened {
    let longer = match compare_exact(
        u.length(),
        v.length(),
        "lengths of the images of parallel semi-diameters, of which the longer gives the direction; on a tie either \
         gives the same line",
    ) {
        Ordering::Greater | Ordering::Equal => u,
        Ordering::Less => v,
    };
    let Some(w) = longer.normalized() else {
        return Flattened::Point(center);
    };
    let wave = Wave::new(0.0, u.dot(w), v.dot(w));
    let (lo, hi) = wave.range(t0, t1).ends();
    segment_from_nearer_end(center, w, lo, hi, wave.at(t0))
}

#[cfg(test)]
mod tests {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};
    use std::sync::Arc;

    use pm_geometry::{Circle, KnotVector, Line, PCurveEval};
    use pm_numerics::LINEAR_RESOLUTION;

    use super::*;

    fn ground() -> Frame {
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
    }

    fn near(a: Vec2, b: Vec2) -> bool {
        a.coincides(b, 1e-12)
    }

    #[test]
    fn a_line_keeps_its_ends_and_one_along_the_normal_is_a_point() {
        let line = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 5.0), Vec3::new(0.6, 0.0, 0.8)));
        let Flattened::Segment(a, b) =
            flatten(&line, 0.0, 10.0, &ground(), LINEAR_RESOLUTION).expect("a line or a conic has a closed image")
        else {
            panic!("a segment");
        };
        assert!(near(a, Vec2::new(1.0, 2.0)) && near(b, Vec2::new(7.0, 2.0)));
        let along = Curve::Line(Line::new(Vec3::new(1.0, 2.0, 5.0), Vec3::Z));
        assert_eq!(
            flatten(&along, 0.0, 10.0, &ground(), LINEAR_RESOLUTION).expect("a line or a conic has a closed image"),
            Flattened::Point(Vec2::new(1.0, 2.0))
        );
    }

    #[test]
    fn a_circle_in_a_parallel_plane_keeps_its_size() {
        let frame = Frame::new(Vec3::new(3.0, 4.0, 7.0), -Vec3::Z, Vec3::Y).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.5));
        assert_eq!(
            flatten(&circle, 0.0, 1.0, &ground(), LINEAR_RESOLUTION).expect("a line or a conic has a closed image"),
            Flattened::Circle {
                center: Vec2::new(3.0, 4.0),
                radius: 2.5
            }
        );
    }

    #[test]
    fn a_circle_seen_edge_on_is_the_segment_it_covers() {
        // A circle of radius 2 around (1, 0, 0) in the plane y = 0: its image runs along x from −1 to 3.
        let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let Flattened::Segment(a, b) =
            flatten(&circle, 0.0, TAU, &ground(), LINEAR_RESOLUTION).expect("a line or a conic has a closed image")
        else {
            panic!("a segment");
        };
        let (lo, hi) = if a.x <= b.x { (a, b) } else { (b, a) };
        assert!(
            near(lo, Vec2::new(-1.0, 0.0)) && near(hi, Vec2::new(3.0, 0.0)),
            "{a:?} {b:?}"
        );
        // A quarter from the start at x = 3 does not turn: from 3 to the centre.
        let Flattened::Segment(a, b) = flatten(&circle, 0.0, FRAC_PI_2, &ground(), LINEAR_RESOLUTION)
            .expect("a line or a conic has a closed image")
        else {
            panic!("a segment");
        };
        assert!(
            near(a, Vec2::new(3.0, 0.0)) && near(b, Vec2::new(1.0, 0.0)),
            "{a:?} {b:?}"
        );
    }

    #[test]
    fn a_short_piece_around_an_extreme_of_a_circle_seen_edge_on_is_the_range_of_its_wave() {
        /// The half width of the piece: short, but with a size beyond the tolerance, under which it would be parallel.
        const HALF_WIDTH: f64 = 1e-3;
        let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 2.0));
        let Flattened::Segment(a, b) = flatten(&circle, -HALF_WIDTH, HALF_WIDTH, &ground(), LINEAR_RESOLUTION)
            .expect("a line or a conic has a closed image")
        else {
            panic!("a segment");
        };
        let range = Wave::new(0.0, 2.0, 0.0).range(-HALF_WIDTH, HALF_WIDTH);
        assert_eq!(a.x.min(b.x), 1.0 + range.lo());
        assert_eq!(a.x.max(b.x), 1.0 + range.hi());
    }

    #[test]
    fn a_tilted_circle_is_an_ellipse_through_its_images() {
        let normal = Vec3::new(0.0, 0.6, 0.8);
        let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), normal, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 5.0));
        let Flattened::Ellipse(ellipse) =
            flatten(&circle, 0.0, PI, &ground(), LINEAR_RESOLUTION).expect("a line or a conic has a closed image")
        else {
            panic!("an ellipse");
        };
        assert!((ellipse.major() - 5.0).abs() <= 1e-12 && (ellipse.minor() - 4.0).abs() <= 1e-12);
        // Every image of a point of the circle lies on the ellipse: its own parameter is the angle in its frame.
        for k in 0..8 {
            let p = ground().local(circle.eval(f64::from(k) * 0.7)).xy();
            let local = ellipse.frame().local(p);
            let (x, y) = (local.x / ellipse.major(), local.y / ellipse.minor());
            let on = x * x + y * y;
            assert!((on - 1.0).abs() <= 1e-12, "{on}");
        }
        assert!(near(
            ellipse.eval(0.0) - ellipse.frame().origin(),
            ellipse.frame().x() * 5.0
        ));
    }

    /// A NURBS curve of degree `points.len() − 1` over [0, 1] through nothing but its control points.
    fn bezier(points: &[(f64, f64, f64)], weights: Vec<f64>) -> Curve {
        let degree = points.len() - 1;
        let knots = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
        let knots = Arc::new(KnotVector::new(degree, knots, false).expect("valid knots"));
        let points = points.iter().map(|&(x, y, z)| Vec3::new(x, y, z)).collect();
        Curve::Nurbs(Arc::new(
            NurbsCurve::new(knots, points, weights).expect("a regular curve"),
        ))
    }

    /// A quadratic in the plane y = 0 that runs out and back in x: x = 4 t (1 − t), z = 2 t. Seen along z it covers
    /// [0, 1] of the x axis, and turns at t = 1/2.
    fn upright() -> Curve {
        bezier(&[(0.0, 0.0, 0.0), (2.0, 0.0, 1.0), (0.0, 0.0, 2.0)], Vec::new())
    }

    #[test]
    fn a_nurbs_curve_in_a_plane_that_contains_the_normal_is_the_segment_it_covers() {
        let curve = upright();
        // The whole piece turns at its middle: the segment reaches the farthest place it turns at, from the start.
        let Flattened::Segment(a, b) =
            flatten(&curve, 0.0, 1.0, &ground(), LINEAR_RESOLUTION).expect("an image that is a segment")
        else {
            panic!("a segment");
        };
        assert!(
            a.coincides(Vec2::new(0.0, 0.0), LINEAR_RESOLUTION) && b.coincides(Vec2::new(1.0, 0.0), LINEAR_RESOLUTION),
            "{a:?} {b:?}"
        );
        // Against sampling the image: the ends are its smallest and largest place along the line.
        let places: Vec<f64> = (0..=1000).map(|k| curve.eval(f64::from(k) / 1000.0).x).collect();
        let (lo, hi) = places.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &x| {
            (lo.min(x), hi.max(x))
        });
        assert!((lo - a.x.min(b.x)).abs() <= LINEAR_RESOLUTION && (hi - a.x.max(b.x)).abs() <= LINEAR_RESOLUTION);
        // A part before the turn runs from its start to its end; a part from the turn on starts at the far end.
        let Flattened::Segment(a, b) =
            flatten(&curve, 0.0, 0.25, &ground(), LINEAR_RESOLUTION).expect("an image that is a segment")
        else {
            panic!("a segment");
        };
        assert!(
            a.coincides(Vec2::new(0.0, 0.0), LINEAR_RESOLUTION) && b.coincides(Vec2::new(0.75, 0.0), LINEAR_RESOLUTION)
        );
        let Flattened::Segment(a, b) =
            flatten(&curve, 0.5, 1.0, &ground(), LINEAR_RESOLUTION).expect("an image that is a segment")
        else {
            panic!("a segment");
        };
        assert!(
            a.coincides(Vec2::new(1.0, 0.0), LINEAR_RESOLUTION) && b.coincides(Vec2::new(0.0, 0.0), LINEAR_RESOLUTION)
        );
    }

    #[test]
    fn a_rational_nurbs_curve_in_a_plane_that_contains_the_normal_is_a_segment_too() {
        // A quarter of the unit circle in the plane y = 0, from (1, 0, 0) to (0, 0, 1): its image runs from x = 1 to 0.
        let arc = bezier(
            &[(1.0, 0.0, 0.0), (1.0, 0.0, 1.0), (0.0, 0.0, 1.0)],
            vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
        );
        let Flattened::Segment(a, b) =
            flatten(&arc, 0.0, 1.0, &ground(), LINEAR_RESOLUTION).expect("an image that is a segment")
        else {
            panic!("a segment");
        };
        assert!(
            a.coincides(Vec2::new(1.0, 0.0), LINEAR_RESOLUTION) && b.coincides(Vec2::new(0.0, 0.0), LINEAR_RESOLUTION)
        );
    }

    #[test]
    fn a_nurbs_curve_along_the_normal_is_a_point() {
        let line = bezier(&[(1.0, 2.0, 0.0), (1.0, 2.0, 1.0), (1.0, 2.0, 3.0)], Vec::new());
        assert_eq!(
            flatten(&line, 0.0, 1.0, &ground(), LINEAR_RESOLUTION).expect("an image that is a point"),
            Flattened::Point(Vec2::new(1.0, 2.0))
        );
    }

    #[test]
    fn the_image_of_a_nurbs_curve_off_a_line_by_more_than_the_tolerance_is_none() {
        // The images of the control points are (0, 0), (2, d) and (1, 0): the last lies about d / 2 off the line
        // through the others.
        let off = |d: f64| bezier(&[(0.0, 0.0, 0.0), (2.0, d, 1.0), (1.0, 0.0, 2.0)], Vec::new());
        assert_eq!(flatten(&off(1.0), 0.0, 1.0, &ground(), LINEAR_RESOLUTION), None);
        // Within the tolerance the image counts as the segment, as a tilt within it counts as parallel.
        assert!(matches!(
            flatten(&off(0.1 * LINEAR_RESOLUTION), 0.0, 1.0, &ground(), LINEAR_RESOLUTION),
            Some(Flattened::Segment(..))
        ));
        assert_eq!(
            flatten(&off(10.0 * LINEAR_RESOLUTION), 0.0, 1.0, &ground(), LINEAR_RESOLUTION),
            None
        );
    }

    #[test]
    fn a_tilt_within_the_tolerance_counts_as_parallel() {
        // Tilted so that the rim of a circle of radius 1 lies 10⁻⁷ off its plane: parallel.
        let normal = Vec3::new(0.0, 5e-8, 1.0).normalized().expect("not zero");
        let frame = Frame::new(Vec3::ZERO, normal, Vec3::X).expect("not parallel");
        let circle = Curve::Circle(Circle::new(frame, 1.0));
        assert!(matches!(
            flatten(&circle, 0.0, TAU, &ground(), LINEAR_RESOLUTION).expect("a line or a conic has a closed image"),
            Flattened::Circle { .. }
        ));
    }
}
