use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

use pm_numerics::{LINEAR_RESOLUTION, TENTH, Vec2, Vec3, sin_cos};

use super::*;
use crate::{
    Circle, Cylinder, ExtrusionSurface, Frame, KnotVector, Line2, NurbsCurve, NurbsSurface, PCurve, Surface,
    SurfaceCurve,
};

/// The plane through `origin` with the normal `normal`.
fn plane(origin: Vec3, normal: Vec3) -> Plane {
    Plane::new(Frame::new(origin, normal, normal.any_perpendicular()).expect("a frame"))
}

/// A part of `curve` over [t0, t1] with the linear resolution as its tolerance.
fn part(curve: &Curve, t0: f64, t1: f64) -> CurvePart<'_> {
    CurvePart {
        curve,
        t0,
        t1,
        tol: LINEAR_RESOLUTION,
    }
}

#[test]
fn the_whole_arc_must_clear_the_oriented_plane_by_more_than_its_tolerance() {
    // The unit circle is tangent to the plane through its rightmost point.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("perpendicular directions");
    let circle = Curve::Circle(Circle::new(frame, 1.0));
    let full = part(&circle, 0.0, TAU);
    let far = Vec3::X * (1.0 + 2.0 * LINEAR_RESOLUTION);
    assert!(full.lies_beyond(far, -Vec3::X));
    assert!(!full.lies_beyond(far, Vec3::X));
    assert!(!full.lies_beyond(Vec3::X, -Vec3::X));
    assert!(!full.lies_beyond(Vec3::X * (1.0 + LINEAR_RESOLUTION / 2.0), -Vec3::X));
    // On the left semicircle the same plane through the rightmost point has clearance.
    let left = part(&circle, FRAC_PI_2, TAU - FRAC_PI_2);
    assert!(left.lies_beyond(Vec3::X, -Vec3::X));
    // A turn crosses the plane twice even when both ends clear it.
    assert!(!full.lies_beyond(Vec3::ZERO, Vec3::X));
}

#[test]
#[should_panic(expected = "the normal used to measure clearance has unit length")]
fn plane_clearance_needs_a_unit_normal() {
    let curve = Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::Y));
    part(&curve, 0.0, 1.0).lies_beyond(Vec3::X, Vec3::ZERO);
}

/// The line from `a` to `b`, over [0, |b − a|].
fn segment(a: Vec3, b: Vec3) -> (Curve, f64) {
    let length = a.dist(b);
    let direction = (b - a) * (1.0 / length);
    (Curve::Line(crate::Line::new(a, direction)), length)
}

/// The quartic Bézier curve from (0, 0, 0) to (4, 0, 0) that bulges along y and rises along z by h · p(t) with
/// p(t) = t (3t − 1)(3t − 2)(t − 1), whose Bernstein coefficients are 0, −½, ⅚, −½, 0: it passes z = 0 at t = 0, ⅓, ⅔
/// and 1, the points the plane through curves is laid through, and leaves it between them.
fn waving(h: f64) -> Curve {
    let knots = Arc::new(KnotVector::new(4, [[0.0; 5], [1.0; 5]].concat(), false).expect("knots"));
    let z = [0.0, -0.5, 5.0 / 6.0, -0.5, 0.0];
    let y = [0.0, 1.0, 1.5, 1.0, 0.0];
    let points = (0..5).map(|k| Vec3::new(k as f64, y[k], h * z[k])).collect();
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(knots, points, Vec::new()).expect("a regular quartic"),
    ))
}

/// The largest |p(t)| of [`waving`] over [0, 1], sampled at a hundred thousand points: accurate to its square, far
/// below a tenth of the tolerance it is compared to.
fn largest_wave() -> f64 {
    let samples = 100_000;
    (0..=samples)
        .map(|k| {
            let t = k as f64 / samples as f64;
            (t * (3.0 * t - 1.0) * (3.0 * t - 2.0) * (t - 1.0)).abs()
        })
        .fold(0.0, f64::max)
}

#[test]
fn curves_at_a_corner_lie_in_the_plane_through_their_samples() {
    let (a, la) = segment(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let (b, lb) = segment(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 3.0, 0.0));
    let CurvesPlane::In(found) = Plane::of_curves(&[part(&a, 0.0, la), part(&b, 0.0, lb)], &[]) else {
        panic!("two lines at a corner lie in a plane");
    };
    assert!(found.frame().z().cross(Vec3::Z).length() < 1e-12);
    assert!(found.frame().origin().dist(Vec3::ZERO) < 1e-12);
}

#[test]
fn curves_on_one_line_or_at_one_point_are_straight() {
    let (a, la) = segment(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let (b, lb) = segment(Vec3::new(2.0, 0.0, 0.0), Vec3::new(5.0, 0.0, 0.0));
    let CurvesPlane::Straight {
        point,
        line: Some(line),
    } = Plane::of_curves(&[part(&a, 0.0, la), part(&b, 0.0, lb)], &[])
    else {
        panic!("two lines on one line are straight");
    };
    assert_eq!(point, Vec3::ZERO);
    assert!(line.direction().cross(Vec3::X).length() < 1e-12);
    // A part shorter than its tolerance lies at one point.
    let tiny = part(&a, 0.0, LINEAR_RESOLUTION / TENTH);
    assert!(matches!(
        Plane::of_curves(&[tiny], &[]),
        CurvesPlane::Straight { line: None, .. }
    ));
}

#[test]
fn a_known_plane_that_holds_the_curves_keeps_its_normal_and_one_that_does_not_is_passed_over() {
    let (a, la) = segment(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let (b, lb) = segment(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 3.0, 0.0));
    let parts = [part(&a, 0.0, la), part(&b, 0.0, lb)];
    let below = plane(Vec3::ZERO, -Vec3::Z);
    let away = plane(Vec3::new(0.0, 0.0, 1.0), Vec3::Z);
    assert_eq!(Plane::of_curves(&parts, &[away, below]), CurvesPlane::Known(1));
    // Without a plane that holds them, the plane through the samples decides, as without known planes.
    assert_eq!(Plane::of_curves(&parts, &[away]), Plane::of_curves(&parts, &[]));
}

#[test]
fn a_curve_that_leaves_the_plane_at_a_sample_is_off() {
    let (a, la) = segment(Vec3::ZERO, Vec3::new(2.0, 0.0, 0.0));
    let (b, lb) = segment(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 3.0, 0.0));
    // A line that rises by a hundredth towards the inside of the corner: its samples lie near the line through the
    // farthest points, so the plane through the samples stays z = 0.
    let (c, lc) = segment(Vec3::new(2.0, 3.0, 0.0), Vec3::new(1.5, 2.0, 0.01));
    let parts = [part(&a, 0.0, la), part(&b, 0.0, lb), part(&c, 0.0, lc)];
    assert_eq!(Plane::of_curves(&parts, &[]), CurvesPlane::Off(2));
}

#[test]
fn a_nurbs_piece_whose_samples_lie_in_the_plane_and_whose_middle_does_not_is_off() {
    // The samples of both parts lie in z = 0; the quartic leaves it between them by about a ten-thousandth.
    let curve = waving(1e-3);
    let (closing, length) = segment(Vec3::new(4.0, 0.0, 0.0), Vec3::ZERO);
    let parts = [part(&curve, 0.0, 1.0), part(&closing, 0.0, length)];
    let ground = plane(Vec3::ZERO, Vec3::Z);
    assert_eq!(Plane::of_curves(&parts, &[]), CurvesPlane::Off(0));
    assert_eq!(Plane::of_curves(&parts, &[ground]), CurvesPlane::Off(0));
    // The same curve with its rise a hundredth of the tolerance lies in z = 0.
    let flat = waving(LINEAR_RESOLUTION / TENTH / TENTH / largest_wave());
    let parts = [part(&flat, 0.0, 1.0), part(&closing, 0.0, length)];
    assert_eq!(Plane::of_curves(&parts, &[ground]), CurvesPlane::Known(0));
    assert!(matches!(Plane::of_curves(&parts, &[]), CurvesPlane::In(_)));
}

#[test]
fn a_circle_and_an_arc_lie_in_their_plane_and_a_tilted_circle_in_no_other() {
    let frame = Frame::new(
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::new(1.0, -1.0, 0.0),
    )
    .expect("a frame");
    let circle = Curve::Circle(Circle::new(frame, 4.0));
    let CurvesPlane::In(found) = Plane::of_curves(&[part(&circle, 0.0, TAU)], &[]) else {
        panic!("a circle lies in a plane");
    };
    assert!(found.frame().z().cross(frame.z()).length() < 1e-12);
    let CurvesPlane::In(arc) = Plane::of_curves(&[part(&circle, 0.0, FRAC_PI_2)], &[]) else {
        panic!("an arc lies in a plane");
    };
    assert!(arc.frame().z().cross(frame.z()).length() < 1e-12);
    // Against the plane tilted by a degree about its x axis the circle rises by 4 sin 1° at the far side.
    let (sine, cosine) = sin_cos(1f64.to_radians());
    let tilted =
        Plane::new(Frame::new(frame.origin(), frame.z() * cosine + frame.y() * sine, frame.x()).expect("a frame"));
    let turn = (0.0, TAU);
    assert_eq!(
        circle.height_against(&tilted, turn, LINEAR_RESOLUTION),
        PlaneHeight::Off
    );
    let PlaneHeight::In(bound) = circle.height_against(&Plane::new(frame), turn, LINEAR_RESOLUTION) else {
        panic!("a circle lies in the plane of its frame");
    };
    assert!(bound < 1e-12, "{bound}");
}

#[test]
fn a_part_at_its_tolerance_from_the_plane_is_undecided() {
    // A line from z = 0 to z = tol lies at its tolerance from z = 0 at its end, an exact height.
    let tol = LINEAR_RESOLUTION;
    let (rising, length) = segment(Vec3::ZERO, Vec3::new(4.0, 0.0, tol));
    let ground = plane(Vec3::ZERO, Vec3::Z);
    assert_eq!(
        rising.height_against(&ground, (0.0, length), tol),
        PlaneHeight::AtTolerance
    );
    // Beyond a tenth of the tolerance on either side the height decides.
    let (low, low_length) = segment(Vec3::ZERO, Vec3::new(4.0, 0.0, tol * 0.8));
    let (high, high_length) = segment(Vec3::ZERO, Vec3::new(4.0, 0.0, tol * 1.2));
    let PlaneHeight::In(bound) = low.height_against(&ground, (0.0, low_length), tol) else {
        panic!("a line that rises by less than its tolerance lies in the plane");
    };
    assert!(
        (bound - tol * 0.8).abs() < 1e-15,
        "the height of its end, exact: {bound}"
    );
    assert_eq!(high.height_against(&ground, (0.0, high_length), tol), PlaneHeight::Off);
    // A quartic whose samples lie in z = 0 and which rises to the tolerance between them leaves the plane through the
    // samples undecided; a further part off the plane decides that the curves lie in none.
    let bulging = waving(tol / largest_wave());
    let (closing, closing_length) = segment(Vec3::new(4.0, 0.0, 0.0), Vec3::ZERO);
    let parts = [part(&closing, 0.0, closing_length), part(&bulging, 0.0, 1.0)];
    assert_eq!(Plane::of_curves(&parts, &[]), CurvesPlane::AtTolerance(1));
    // A short line that rises from the middle of the closing line: its samples lie nearer to that line than those of the
    // quartic, so the plane through the samples stays z = 0.
    let (away, away_length) = segment(Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.1, 0.05));
    let parts = [
        part(&bulging, 0.0, 1.0),
        part(&closing, 0.0, closing_length),
        part(&away, 0.0, away_length),
    ];
    assert_eq!(Plane::of_curves(&parts, &[]), CurvesPlane::Off(2));
}

#[test]
fn a_curve_on_a_surface_is_bounded_by_its_boxes() {
    // The circle v = 2 on a cylinder of radius 3 about z lies in the plane z = 2 and in no plane z = 2 + 2·tol.
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        3.0,
    ));
    let rim = PCurve::Line2(Line2::new(Vec2::new(0.0, 2.0), Vec2::X));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder.clone(), rim)));
    let at = |z: f64| plane(Vec3::new(0.0, 0.0, z), Vec3::Z);
    let half = (0.0, TAU / 2.0);
    assert!(matches!(
        curve.height_against(&at(2.0), half, LINEAR_RESOLUTION),
        PlaneHeight::In(bound) if bound < LINEAR_RESOLUTION
    ));
    assert_eq!(
        curve.height_against(&at(2.0 + 2.0 * LINEAR_RESOLUTION), half, LINEAR_RESOLUTION),
        PlaneHeight::Off
    );
    // The analytic circle there gives the same answers.
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 2.0), Vec3::Z, Vec3::X).expect("a frame"),
        3.0,
    ));
    assert!(matches!(
        circle.height_against(&at(2.0), half, LINEAR_RESOLUTION),
        PlaneHeight::In(_)
    ));
    assert_eq!(
        circle.height_against(&at(2.0 + 2.0 * LINEAR_RESOLUTION), half, LINEAR_RESOLUTION),
        PlaneHeight::Off
    );
    // A helix on the cylinder lies in no plane: a point of it lies beyond the tolerance at once.
    let helix = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::new(1.0, 0.5)));
    let helix = Curve::Surface(Arc::new(SurfaceCurve::new(cylinder, helix)));
    assert_eq!(
        helix.height_against(&at(0.0), half, LINEAR_RESOLUTION),
        PlaneHeight::Off
    );
    // Lifted off the plane by half the tolerance, the circle on the cylinder lies in it with a bound that holds that
    // height and stays below the tolerance.
    let PlaneHeight::In(bound) = curve.height_against(&at(2.0 - LINEAR_RESOLUTION / 2.0), half, LINEAR_RESOLUTION)
    else {
        panic!("the circle lies within its tolerance of the plane");
    };
    assert!((LINEAR_RESOLUTION / 2.0..LINEAR_RESOLUTION).contains(&bound), "{bound}");
}

/// A curve along a row of a Surface whose own box is grown by the linear resolution lies in the plane of that row at
/// the same tolerance as the row itself: the growth is no distance of the curve.
#[test]
fn a_flat_row_of_a_net_and_of_an_extruded_net_curve_lies_in_its_plane_at_the_linear_resolution() {
    // The row v = 0 is an arc in the plane y = 0; across it the net rises and curves away from that plane.
    let rows = [(0.0, 0.0, 0.0), (0.0, 4.0, 1.0), (0.0, 8.0, 4.0)];
    let points: Vec<Vec3> = [(0.0, 0.0), (5.0, 6.0), (10.0, 0.0)]
        .iter()
        .flat_map(|&(x, z)| rows.iter().map(move |&(dx, y, dz)| Vec3::new(x + dx, y, z + dz)))
        .collect();
    let knots = || KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("knots of a parabola");
    let net = Surface::Nurbs(Arc::new(
        NurbsSurface::new(knots().into(), knots().into(), points, vec![1.0; 9]).expect("a net"),
    ));
    let arc =
        NurbsCurve::bezier(vec![Vec3::ZERO, Vec3::new(5.0, 0.0, 6.0), Vec3::new(10.0, 0.0, 0.0)]).expect("an arc");
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(Curve::Nurbs(Arc::new(arc)), Vec3::Y)));
    let row = |surface: &Surface| {
        let along = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
        Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), along)))
    };
    let at = |y: f64| plane(Vec3::new(0.0, y, 0.0), Vec3::Y);
    for surface in [&net, &wall] {
        let row = row(surface);
        assert!(matches!(
            row.height_against(&at(0.0), (0.0, 1.0), LINEAR_RESOLUTION),
            PlaneHeight::In(bound) if bound < LINEAR_RESOLUTION / 1e3
        ));
        let sides = [
            CurvePart {
                curve: &row,
                t0: 0.0,
                t1: 1.0,
                tol: LINEAR_RESOLUTION,
            },
            CurvePart {
                curve: &Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
                t0: 0.0,
                t1: 10.0,
                tol: LINEAR_RESOLUTION,
            },
        ];
        assert!(matches!(Plane::of_curves(&sides, &[]), CurvesPlane::In(_)));
        // Beside the plane the answers stay what they are: half a tolerance is within, two are not.
        let PlaneHeight::In(bound) = row.height_against(&at(LINEAR_RESOLUTION / 2.0), (0.0, 1.0), LINEAR_RESOLUTION)
        else {
            panic!("the row lies within its tolerance of the plane");
        };
        assert!((LINEAR_RESOLUTION / 2.0..LINEAR_RESOLUTION).contains(&bound), "{bound}");
        assert_eq!(
            row.height_against(&at(2.0 * LINEAR_RESOLUTION), (0.0, 1.0), LINEAR_RESOLUTION),
            PlaneHeight::Off
        );
    }
}

#[test]
fn a_part_lies_in_a_given_plane_by_its_distance_from_it_for_every_kind_of_curve() {
    let frame = Frame::new(Vec3::new(1.0, 2.0, 3.0), Vec3::new(0.0, 1.0, 1.0), Vec3::X).expect("a frame");
    let on_plane = Plane::new(frame);
    let tol = LINEAR_RESOLUTION;
    let lies_in = |curve: &Curve, range: (f64, f64)| match curve.height_against(&on_plane, range, tol) {
        PlaneHeight::In(bound) => Some(bound),
        PlaneHeight::AtTolerance | PlaneHeight::Off => None,
    };
    // Circles and ellipses: about a point of the plane, lifted off it by a fifth of the tolerance (a rounding), by
    // twice the tolerance, and turned about a line through their centre by more than the tolerance over the radius.
    let on = frame.origin() + frame.x() * 5.0;
    let lifted = on + frame.z() * (tol / 5.0);
    let conics = |origin: Vec3, axis: Vec3| {
        let f = Frame::new(origin, axis, frame.x()).expect("a frame");
        [
            Curve::Circle(Circle::new(f, 2.0)),
            Curve::Ellipse(crate::Ellipse::new(f, 3.0, 2.0)),
        ]
    };
    let arc = (0.0, 1.0);
    for conic in conics(on, frame.z()) {
        assert!(lies_in(&conic, arc).is_some_and(|bound| bound < 1e-12), "{conic:?}");
    }
    for conic in conics(lifted, frame.z()) {
        let bound = lies_in(&conic, arc).expect("a rounding off the plane lies in it");
        assert!((tol / 5.0 * (1.0 - 1e-9)..tol / 4.0).contains(&bound), "{bound}");
    }
    for conic in conics(on + frame.z() * 2.0 * tol, frame.z()) {
        assert_eq!(lies_in(&conic, arc), None);
    }
    let tilted = (frame.z() + frame.y() * 1e-3).normalized().expect("not zero");
    for conic in conics(on, tilted) {
        assert_eq!(lies_in(&conic, (0.0, TAU)), None);
    }
    // A line, by its points over the range: along the plane, through it, and parallel above it.
    let line = |origin: Vec3, direction: Vec3| Curve::Line(crate::Line::new(origin, direction));
    assert!(lies_in(&line(on, frame.y()), (0.0, 4.0)).is_some());
    assert_eq!(lies_in(&line(on, frame.z()), (0.0, 4.0)), None);
    assert_eq!(lies_in(&line(on + frame.z(), frame.y()), (0.0, 4.0)), None);
    // A NURBS curve whose control points lie in the plane up to a rounding, bounded by them, and one with a point well
    // off it.
    let bezier = |points: Vec<Vec3>| {
        let knots = Arc::new(KnotVector::new(3, [[0.0; 4], [1.0; 4]].concat(), false).expect("knots"));
        Curve::Nurbs(Arc::new(NurbsCurve::new(knots, points, Vec::new()).expect("a cubic")))
    };
    let flat = bezier(vec![
        frame.origin(),
        frame.origin() + frame.x(),
        frame.origin() + frame.x() + frame.y() + frame.z() * (tol / 5.0),
        frame.origin() + frame.y() * 2.0,
    ]);
    let bound = lies_in(&flat, (0.0, 1.0)).expect("a cubic in the plane up to a rounding");
    assert!(
        bound <= tol / 5.0 * (1.0 + 1e-9),
        "the height of its control points: {bound}"
    );
    let raised = bezier(vec![
        frame.origin(),
        frame.origin() + frame.x(),
        frame.origin() + frame.x() + frame.y() + frame.z() * 0.5,
        frame.origin() + frame.y() * 2.0,
    ]);
    assert_eq!(lies_in(&raised, (0.0, 1.0)), None);
}

#[test]
fn the_bound_of_a_nurbs_piece_whose_hull_reaches_into_the_tolerance_is_its_extent() {
    // The quartic rises to half the tolerance between its samples; its control points reach farther, beyond the
    // tolerance, so its extent decides, and the bound holds the true height within the precision.
    let tol = LINEAR_RESOLUTION;
    let curve = waving(tol / 2.0 / largest_wave());
    let ground = plane(Vec3::ZERO, Vec3::Z);
    let PlaneHeight::In(bound) = curve.height_against(&ground, (0.0, 1.0), tol) else {
        panic!("the quartic lies within its tolerance of z = 0");
    };
    assert!((tol / 2.0..=tol / 2.0 + tol / TENTH).contains(&bound), "{bound}");
}

/// The curve (10 t, 4 t (1 − t), h · (2 t − 1)·t (1 − t)) over [0, 1] as a cubic Bézier curve: an arch in z = 0 that
/// leaves the plane by h · x, as far to one side as to the other.
fn twisted_arch(h: f64) -> Curve {
    // t (1 − t) (2 t − 1) has the Bernstein coefficients 0, −⅓, ⅓, 0, and 4 t (1 − t) has 0, 4/3, 4/3, 0.
    let points = [(0.0, 0.0, 0.0), (1.0, 4.0, -1.0), (2.0, 4.0, 1.0), (3.0, 0.0, 0.0)]
        .map(|(x, y, z)| Vec3::new(10.0 * x, y, h * z) * (1.0 / 3.0));
    let knots = Arc::new(KnotVector::new(3, [[0.0; 4], [1.0; 4]].concat(), false).expect("knots"));
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(knots, points.to_vec(), vec![]).expect("a curve"),
    ))
}

#[test]
fn the_nearest_plane_of_flat_curves_holds_them_whatever_their_parameters() {
    let frame = Frame::new(
        Vec3::new(1.0, 2.0, 3.0),
        Vec3::new(1.0, 2.0, 2.0) * (1.0 / 3.0),
        Vec3::X,
    )
    .expect("a frame");
    let arc = Curve::Circle(Circle::new(frame, 5.0));
    let nearest = Plane::nearest_to_curves(&[part(&arc, 0.3, 2.0)]);
    assert!(nearest.deviation < 1e-12, "{nearest:?}");
    assert!(
        nearest.plane.frame().z().cross(frame.z()).length() < 1e-12,
        "{nearest:?}"
    );
    // The width is the height of the arc over its chord, r (1 − cos of half the angle), to a hundredth: it is measured
    // on samples, which stand unevenly about the middle of the arc.
    let height = 5.0 * (1.0 - pm_numerics::cos(0.85));
    assert!((nearest.width - height).abs() < 0.01 * height, "{nearest:?}");
}

#[test]
fn a_curve_that_leaves_its_plane_equally_to_both_sides_has_it_between_them() {
    let (flat, twisted) = (twisted_arch(0.0), twisted_arch(0.03));
    let whole = |curve| Plane::nearest_to_curves(&[part(curve, 0.0, 1.0)]);
    assert!(whole(&flat).deviation < 1e-12);
    let nearest = whole(&twisted);
    // Along z the curve reaches ±h/(6√3); the nearest plane turns a little about its long direction and comes nearer.
    let of_z = 0.03 / (6.0 * pm_numerics::sqrt(3.0));
    assert!(
        nearest.deviation > of_z / 10.0 && nearest.deviation <= of_z,
        "{nearest:?}"
    );
    assert!((nearest.width - 1.0).abs() < 1e-2, "{nearest:?}");
    // No point of the curve lies farther than the samples but for a hundredth.
    assert!(matches!(
        twisted.height_against(&nearest.plane, (0.0, 1.0), nearest.deviation * 1.2),
        PlaneHeight::In(_)
    ));
    assert_eq!(
        twisted.height_against(&nearest.plane, (0.0, 1.0), nearest.deviation * 0.8),
        PlaneHeight::Off
    );
}

#[test]
fn a_long_curve_counts_by_its_length_and_not_by_its_samples() {
    // Two long lines in z = 0 and a short one of the same number of samples beside them, 0.3 higher: it tilts the plane
    // little.
    let (long, l) = segment(Vec3::ZERO, Vec3::new(100.0, 0.0, 0.0));
    let (across, a) = segment(Vec3::ZERO, Vec3::new(0.0, 100.0, 0.0));
    let (short, s) = segment(Vec3::new(50.0, 50.0, 0.3), Vec3::new(50.1, 50.0, 0.3));
    let nearest = Plane::nearest_to_curves(&[part(&long, 0.0, l), part(&across, 0.0, a), part(&short, 0.0, s)]);
    assert!(nearest.plane.frame().z().cross(Vec3::Z).length() < 1e-4, "{nearest:?}");
    assert!((nearest.deviation - 0.15).abs() < 1e-2, "{nearest:?}");
}
