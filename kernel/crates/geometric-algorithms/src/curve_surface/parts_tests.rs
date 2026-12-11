//! A curve that lies on a surface over a part of its range only, where the surface ends: the part of the band is
//! bounded by the rim of the range of the surface, or by the curve leaving it, and is a section, whatever bounds it;
//! the parts that are no section (a crossing, a touch, a curve that passes the rim without facing the surface) keep
//! their points. The surfaces are planar patches of one unit, as the faces of the flat bottom of a SubD solid are, so
//! that what a curve in their plane does at their rim is known in closed form: the distance from the rim.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::{
    Circle, Curve, CurveEval, Frame, KnotVector, Line, NurbsSurface, PCurveEval, Plane, Surface, SurfaceEval,
};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3, acos, sqrt};

use super::{Contact, CurveSurfaceIntersection, CurveSurfaceSection, Job, Probe, intersect_surface};
use crate::surface_test_support::frame;

const TOL: f64 = LINEAR_RESOLUTION;

/// The planar patch S(u, v) = (x + u, y + v, 0) over [0, 1]² as a NURBS of `degree` with a regular net of control
/// points, so that it is the plane exactly: bilinear, or bicubic as the faces of a flat bottom are.
pub(super) fn flat_patch(origin: (f64, f64), degree: usize) -> Surface {
    let ends = vec![0.0; degree + 1].into_iter().chain(vec![1.0; degree + 1]).collect();
    let knots = Arc::new(KnotVector::new(degree, ends, false).expect("knots"));
    let at = |i: usize| i as f64 / degree as f64;
    let points = (0..=degree)
        .flat_map(|i| (0..=degree).map(move |j| (i, j)))
        .map(|(i, j)| Vec3::new(origin.0 + at(i), origin.1 + at(j), 0.0))
        .collect();
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a patch"),
    ))
}

/// The range of the parameters of [`flat_patch`].
fn unit() -> Box2 {
    Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))
}

/// The circle in the plane z = 0 about `centre` whose parameter 0 lies in the direction `start`.
fn circle(centre: (f64, f64), radius: f64, start: Vec3) -> Curve {
    let frame = Frame::new(Vec3::new(centre.0, centre.1, 0.0), Vec3::Z, start).expect("not parallel");
    Curve::Circle(Circle::new(frame, radius))
}

/// The line along `direction` through `origin`, whose parameter is the length from `origin`.
fn line(origin: Vec3, direction: Vec3) -> Curve {
    Curve::Line(Line::new(origin, direction.normalized().expect("not zero")))
}

/// The intersection of `curve` over [t0, t1] with `surface` over the unit range.
fn meet(curve: &Curve, surface: &Surface, (t0, t1): (f64, f64)) -> CurveSurfaceIntersection {
    intersect_surface(curve, surface, t0, t1, unit(), TOL).expect("decided")
}

/// The section lies on the curve and on the surface at the same parameter within its tolerance, along its whole range.
fn assert_lies_on(curve: &Curve, surface: &Surface, section: &CurveSurfaceSection) {
    for k in 0..=32 {
        let t = section.t0 + (section.t1 - section.t0) * (k as f64 / 32.0);
        let uv = section.pcurve.eval(t);
        let distance = surface.eval(uv.x, uv.y).dist(curve.eval(t));
        assert!(
            distance <= section.tolerance(),
            "at {t}: {distance} beyond {}",
            section.tolerance()
        );
    }
}

/// How far a section may extend beyond the rim it ends at: the stretch of the curve that stays within the tolerance of
/// the rim, τ over the sine of the angle between the curve and the rim, here at most 2 τ over `sine`.
fn zone(sine: f64) -> f64 {
    2.0 * TOL / sine
}

#[test]
fn a_circle_across_the_rim_of_a_flat_patch_lies_on_it_over_the_arc_inside() {
    // The circle about (0.9, 0.5) of radius 0.3 leaves the patch over x = 1 where cos t = 1/3; the whole circle lies
    // in the plane of the patch, the closed form of the plane gives the section over the whole range, and the patch
    // has it from the one rim crossing to the other. Without the rule the arc was one touch, in its middle.
    let circle = circle((0.9, 0.5), 0.3, Vec3::X);
    let crossing = acos(1.0 / 3.0);
    let sine = sqrt(1.0 - 1.0 / 9.0);
    let plane = Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)));
    let wide = Box2::new(Vec2::new(-2.0, -2.0), Vec2::new(2.0, 2.0));
    let whole = intersect_surface(&circle, &plane, 0.0, TAU, wide, TOL).expect("closed form");
    assert_eq!(whole.sections.len(), 1);
    assert_eq!((whole.sections[0].t0, whole.sections[0].t1), (0.0, TAU));
    for degree in [1, 3] {
        let patch = flat_patch((0.0, 0.0), degree);
        let x = meet(&circle, &patch, (0.0, TAU));
        assert!(x.points.is_empty(), "degree {degree}: {:?}", x.points);
        let [section] = &x.sections[..] else {
            panic!("degree {degree}: one section, got {:?}", x.sections);
        };
        // The section reaches the rim and the stretch beyond it within the tolerance, and no more.
        let (ends, reach) = ([section.t0, TAU - section.t1], zone(sine) / 0.3);
        for end in ends {
            assert!(
                crossing - reach <= end && end <= crossing,
                "degree {degree}: {end} against {crossing}"
            );
        }
        assert_lies_on(&circle, &patch, section);
    }
}

#[test]
fn a_line_along_a_flat_patch_lies_on_it_from_rim_to_rim() {
    // The line along x through the middle of the patch leaves it at x = 0 and x = 1, at the right angle to the rims: it
    // lies on the patch between them, and the section ends where it has left the rim by the tolerance.
    let line = line(Vec3::new(-1.0, 0.5, 0.0), Vec3::X);
    for degree in [1, 3] {
        let patch = flat_patch((0.0, 0.0), degree);
        let x = meet(&line, &patch, (0.0, 3.0));
        assert!(x.points.is_empty(), "degree {degree}: {:?}", x.points);
        let [section] = &x.sections[..] else {
            panic!("degree {degree}: one section, got {:?}", x.sections);
        };
        assert!(
            (section.t0 - (1.0 - TOL)).abs() < 1e-8,
            "degree {degree}: {}",
            section.t0
        );
        assert!(
            (section.t1 - (2.0 + TOL)).abs() < 1e-8,
            "degree {degree}: {}",
            section.t1
        );
        assert_lies_on(&line, &patch, section);
    }
}

#[test]
fn a_line_beside_a_flat_patch_within_the_tolerance_lies_on_it_to_the_distance_from_the_rim() {
    // Half a tolerance above the plane, the distance from the patch is that from the rim beyond it: the section ends
    // where sqrt((x − 1)² + (τ / 2)²) = τ, at x − 1 = τ √3 / 2, not where the plane would be left.
    let height = TOL / 2.0;
    let line = line(Vec3::new(-1.0, 0.5, height), Vec3::X);
    let patch = flat_patch((0.0, 0.0), 3);
    let x = meet(&line, &patch, (0.0, 3.0));
    let [section] = &x.sections[..] else {
        panic!("one section, got {:?}", x.sections);
    };
    let beyond = TOL * sqrt(3.0) / 2.0;
    assert!((section.t0 - (1.0 - beyond)).abs() < 1e-8, "{}", section.t0);
    assert!((section.t1 - (2.0 + beyond)).abs() < 1e-8, "{}", section.t1);
}

#[test]
fn a_circle_across_two_flat_patches_lies_on_each_over_its_arc_and_its_seam_is_no_end() {
    // The circle about the common rim x = 1 of two patches meets each in a half: the left one in the middle of its
    // range, the right one across the seam of the circle, whose parameter 0 lies on it. The range of a closed curve
    // has no end: the half to the right is a section on each side of the seam.
    let circle = circle((1.0, 0.5), 0.3, Vec3::X);
    let left = flat_patch((0.0, 0.0), 3);
    let right = flat_patch((1.0, 0.0), 3);
    let reach = zone(1.0) / 0.3;
    let x = meet(&circle, &left, (0.0, TAU));
    assert!(x.points.is_empty(), "{:?}", x.points);
    let [half] = &x.sections[..] else {
        panic!("one section, got {:?}", x.sections);
    };
    assert!(
        (half.t0 - FRAC_PI_2).abs() <= reach && half.t0 <= FRAC_PI_2,
        "{}",
        half.t0
    );
    assert!(
        (half.t1 - 3.0 * FRAC_PI_2).abs() <= reach && half.t1 >= 3.0 * FRAC_PI_2,
        "{}",
        half.t1
    );
    assert_lies_on(&circle, &left, half);
    let x = meet(&circle, &right, (0.0, TAU));
    assert!(x.points.is_empty(), "{:?}", x.points);
    let [from_seam, to_seam] = &x.sections[..] else {
        panic!("a section on each side of the seam, got {:?}", x.sections);
    };
    assert_eq!(from_seam.t0, 0.0);
    assert!(
        from_seam.t1 >= FRAC_PI_2 && from_seam.t1 - FRAC_PI_2 <= reach,
        "{}",
        from_seam.t1
    );
    assert_eq!(to_seam.t1, TAU);
    assert!(
        to_seam.t0 <= 3.0 * FRAC_PI_2 && 3.0 * FRAC_PI_2 - to_seam.t0 <= reach,
        "{}",
        to_seam.t0
    );
    assert_lies_on(&circle, &right, from_seam);
    assert_lies_on(&circle, &right, to_seam);
}

#[test]
fn a_circle_across_four_flat_patches_lies_on_each_over_a_quarter_though_its_seam_lies_on_a_rim() {
    // The circle about the common corner of four patches with its parameter 0 on the rim between two of them: the
    // pebble with its cylinder across the four faces of its flat bottom. Each patch has the quarter the circle runs in
    // as one section; the quarters meet at the rims within the zone of the tolerance.
    let circle = circle((1.0, 1.0), 0.5, Vec3::X);
    let patches = [
        (flat_patch((1.0, 1.0), 3), 0.0),
        (flat_patch((0.0, 1.0), 3), FRAC_PI_2),
        (flat_patch((0.0, 0.0), 3), PI),
        (flat_patch((1.0, 0.0), 3), 3.0 * FRAC_PI_2),
    ];
    let reach = zone(1.0) / 0.5;
    for (k, (patch, from)) in patches.iter().enumerate() {
        let x = meet(&circle, patch, (0.0, TAU));
        let [section] = &x.sections[..] else {
            panic!("patch {k}: one section, got {:?}", x.sections);
        };
        assert!(
            (section.t0 - from).abs() <= reach && (section.t1 - (from + FRAC_PI_2)).abs() <= reach,
            "patch {k}: [{}, {}] against the quarter from {from}",
            section.t0,
            section.t1
        );
        assert_lies_on(&circle, patch, section);
        // What stays a point lies at the end of a section: a place of the rim the circle passes.
        for p in &x.points {
            let at = |t: f64| circle.eval(t);
            assert!(
                p.position.coincides(at(section.t0), 2.0 * TOL) || p.position.coincides(at(section.t1), 2.0 * TOL),
                "patch {k}: {p:?}"
            );
        }
    }
}

#[test]
fn a_line_that_crosses_a_flat_patch_pierces_it_and_lies_on_nothing() {
    // Across the plane of the patch at the right angle and at a flat angle, in the middle of the range and a tolerance
    // before the rim, where the part of the band reaches beyond the rim: the sides of the borders differ, a crossing.
    let patch = flat_patch((0.0, 0.0), 3);
    let slope = 0.002;
    let flat_at = |x: f64, crossing: f64| Vec3::new(x, 0.5, slope * (x - crossing));
    for (origin, direction, length) in [
        (Vec3::new(0.5, 0.5, -1.0), Vec3::Z, 2.0),
        (flat_at(0.2, 0.7), Vec3::new(1.0, 0.0, slope), 1.0),
        (flat_at(0.98, 1.0 - TOL), Vec3::new(1.0, 0.0, slope), 0.05),
    ] {
        let line = line(origin, direction);
        let x = meet(&line, &patch, (0.0, length));
        assert!(x.sections.is_empty(), "{origin:?} {direction:?}: {:?}", x.sections);
        assert_eq!(x.points.len(), 1, "{origin:?} {direction:?}: {:?}", x.points);
    }
}

#[test]
fn a_curve_that_passes_the_corner_of_a_flat_patch_within_the_tolerance_does_not_lie_on_it() {
    // The diagonal past the corner (1, 1) at half a tolerance: every place of the band is beyond the rim, the foot
    // held on the corner, and the curve faces nothing. It touches the rim once, where it comes closest.
    let patch = flat_patch((0.0, 0.0), 3);
    let line = line(
        Vec3::new(1.5, 0.5 + TOL / 2.0 * sqrt(2.0), 0.0),
        Vec3::new(-1.0, 1.0, 0.0),
    );
    let x = meet(&line, &patch, (0.0, 1.5));
    assert!(x.sections.is_empty(), "{:?}", x.sections);
    assert_eq!(x.points.len(), 1, "{:?}", x.points);
    assert_eq!(x.points[0].contact, Contact::Tangential);
}

#[test]
fn a_part_that_reaches_the_end_of_the_range_of_an_open_curve_keeps_its_point() {
    // The line starts on the patch and leaves it at the rim: its part runs to the end of the range, which an open
    // curve ends there. Decided by the rule at the end of the range, still open for the probes: one touch, as before.
    let patch = flat_patch((0.0, 0.0), 3);
    let line = line(Vec3::new(-1.0, 0.5, 0.0), Vec3::X);
    let x = meet(&line, &patch, (1.5, 3.0));
    assert!(x.sections.is_empty(), "{:?}", x.sections);
    assert_eq!(x.points.len(), 1, "{:?}", x.points);
}

#[test]
fn a_circle_that_lies_on_a_flat_patch_over_its_whole_range_is_one_section_over_it() {
    // The whole range is no part: the question of the whole range decides, as before.
    let patch = flat_patch((0.0, 0.0), 3);
    let circle = circle((0.5, 0.5), 0.2, Vec3::X);
    let x = meet(&circle, &patch, (0.0, TAU));
    assert!(x.points.is_empty(), "{:?}", x.points);
    let [section] = &x.sections[..] else {
        panic!("one section, got {:?}", x.sections);
    };
    assert_eq!((section.t0, section.t1), (0.0, TAU));
    assert_lies_on(&circle, &patch, section);
}

/// The job of `curve` against `surface` over the unit range and [t0, t1].
fn job<'g>(curve: &'g Curve, surface: &'g Surface, (t0, t1): (f64, f64)) -> Job<'g> {
    Job::new(curve, surface, t0, t1, unit(), TOL)
}

#[test]
fn the_distance_runs_through_a_part_where_every_rate_leads_one_way_beyond_the_accuracy() {
    let patch = flat_patch((0.0, 0.0), 1);
    let line = line(Vec3::new(0.0, 0.5, 0.0), Vec3::X);
    let job = job(&line, &patch, (0.0, 1.0));
    // A change of the distance over the reach far beyond the accuracy, in one direction, in either: runs through.
    assert!(job.runs_through([1e-3, 2e-3].into_iter(), 1.0));
    assert!(job.runs_through([-1e-3, -2e-3].into_iter(), 1.0));
    // A rate that changes its sign: an extremum in the part. One within the accuracy: the curve runs along the surface.
    assert!(!job.runs_through([1e-3, -1e-3].into_iter(), 1.0));
    assert!(!job.runs_through([1e-3, 0.0].into_iter(), 1.0));
    assert!(!job.runs_through([1e-3, 1e-12].into_iter(), 1.0));
}

#[test]
fn a_stretch_is_longer_than_the_tolerance_where_the_curve_travels_more_than_it_between_its_places() {
    let patch = flat_patch((0.0, 0.0), 1);
    let line = line(Vec3::new(0.0, 0.5, 0.0), Vec3::X);
    let job = job(&line, &patch, (0.0, 1.0));
    let at = |t: f64| (t, job.probe(t));
    assert!(job.stretch_is_longer_than_tolerance(&[at(0.2), at(0.3)]));
    assert!(!job.stretch_is_longer_than_tolerance(&[at(0.2), at(0.2 + TOL / 2.0)]));
    assert!(!job.stretch_is_longer_than_tolerance(&[at(0.2)]));
    assert!(!job.stretch_is_longer_than_tolerance(&[]));
}

#[test]
fn only_a_closed_range_is_closed() {
    let patch = flat_patch((0.0, 0.0), 1);
    let circle = circle((0.5, 0.5), 0.2, Vec3::X);
    assert!(job(&circle, &patch, (0.0, TAU)).is_closed());
    assert!(!job(&circle, &patch, (0.0, PI)).is_closed());
    let line = line(Vec3::ZERO, Vec3::X);
    assert!(!job(&line, &patch, (0.0, TAU)).is_closed());
}

/// The probe of a point of the line y = ½ in the plane of the patch at x: on the patch for x within [0, 1], beyond its rim
/// otherwise.
#[test]
fn a_probe_beyond_the_rim_holds_its_foot_and_faces_nothing() {
    let patch = flat_patch((0.0, 0.0), 1);
    let line = line(Vec3::new(-1.0, 0.5, 0.0), Vec3::X);
    let job = job(&line, &patch, (0.0, 3.0));
    let [inside, beyond]: [Probe; 2] = [1.5, 0.25].map(|t| job.probe(t));
    assert!(!inside.held && inside.distance < TOL);
    assert!(beyond.held && (beyond.distance - 0.75).abs() < 1e-9);
    // The distance leads away from the rim at the rate 1 beyond it, and its unsigned form is the same on either side.
    assert!((beyond.unsigned().1 + 1.0).abs() < 1e-9, "{:?}", beyond);
    let after = job.probe(2.75);
    assert!((after.unsigned().1 - 1.0).abs() < 1e-9, "{after:?}");
}
