//! Tests of the intersection curve: tracing, the pieces, the ends of a branch and the views on it (swapped,
//! transformed, the curves in the parameter planes).

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::hash::Hasher;
use std::sync::Arc;

use pm_numerics::{
    BitHash, Box2, Comparison, LINEAR_RESOLUTION, Range, SolveError, StableHasher, Transform, Vec2, Vec3, cbrt,
    compare_parameters, sqrt, tan,
};

use crate::test_support::{
    check_curve_derivative_bound, check_curve_derivatives, check_pcurve_derivative_bound, motion, reflection,
    winding_ellipse,
};
use crate::{
    AnalyticSurface, CORRECTOR_TARGET, Circle, Condition, Cone, Curve, CurveDomain, CurveEval, Cylinder, Direction,
    DomainLimit, ExtrusionSurface, FIT_ACCURACY, Frame, GuidePoint, IntersectionCurve, KnotVector, Line,
    MARCH_MAX_ANGLE, MARCH_TARGET_ANGLE, NurbsSurface, PCurve, PCurveEval, ParameterAxis, Plane, Side, Sphere, Surface,
    SurfaceEval, SurfacePair, SweepSurface, Torus, TouchZone, Twist,
};

/// The cup and the tool of a part that did not build: a cylinder of radius 50 about the z axis and one of radius 36
/// about the x axis, 24.61 off the first axis in y. They meet in one loop through (0, −50, ±z).
fn crossed() -> (Surface, Surface) {
    let cup = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let tool = Frame::new(Vec3::new(0.0, -24.61, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    (
        Surface::Cylinder(Cylinder::new(cup, 50.0)),
        Surface::Cylinder(Cylinder::new(tool, 36.0)),
    )
}

/// The seed of a pair near `near`: the start values from the inverses of both surfaces, then the corrector along the
/// tangent n_a × n_b there.
fn seed(pair: &SurfacePair, near: Vec3) -> GuidePoint {
    let uv = |side: Side| pair.surface(side).implicit().expect("analytic").uv_of(near, Vec2::ZERO);
    let (uv_a, uv_b) = (uv(Side::A), uv(Side::B));
    let n = pair
        .surface(Side::A)
        .normal(uv_a.x, uv_a.y)
        .cross(pair.surface(Side::B).normal(uv_b.x, uv_b.y));
    let tangent = n.normalized().expect("the surfaces cut across");
    pair.correct(near, tangent, uv_a, uv_b)
        .expect("the corrector converges near the intersection")
}

/// A point of the loop of [`crossed`]: x = 0 on the tool at the height where the cup meets it.
fn crossed_start() -> Vec3 {
    let y: f64 = -50.0;
    let z = sqrt(36.0 * 36.0 - (y + 24.61) * (y + 24.61));
    Vec3::new(0.0, y, z)
}

/// The relative difference of the parameter of an intersection curve from the arc length: each step counts as the
/// arc of a circle with the turn of its tangent, which differs from the true arc by terms of the order θ⁴ at the turn
/// θ = `MARCH_TARGET_ANGLE` per step.
const ARC_DEVIATION: f64 = 1e-6;

/// The parameter i / n of the way through [t0, t1], exactly t1 at the end.
fn through(t0: f64, t1: f64, i: usize, n: usize) -> f64 {
    if i == n {
        t1
    } else {
        t0 + (t1 - t0) * i as f64 / n as f64
    }
}

/// Asserts that the curve, both surfaces at its curves in the parameter planes and the exact point agree at t.
fn assert_on_both(curve: &IntersectionCurve, t: f64) {
    let p = curve.eval(t);
    for side in [Side::A, Side::B] {
        let uv = curve.uv(side, t);
        let on = curve.surface(side).eval(uv.x, uv.y);
        assert!(on.dist(p) <= 2.0 * FIT_ACCURACY, "{side:?} at {t}: {}", on.dist(p));
    }
    let exact = curve.exact(t).expect("the corrector converges on the branch");
    assert!(
        exact.position.dist(p) <= 2.0 * FIT_ACCURACY,
        "exact at {t}: {}",
        exact.position.dist(p)
    );
}

#[test]
fn the_reduced_corrector_finds_the_point_of_the_full_one() {
    // The special case (one surface by its distance) against the general one (four unknowns).
    let (a, b) = crossed();
    let full = SurfacePair::new(a.clone(), b.clone(), None);
    let reduced = SurfacePair::new(a, b, Some(Side::A));
    let near = crossed_start() + Vec3::new(0.3, 0.2, -0.1);
    let x = seed(&full, near);
    let y = seed(&reduced, near);
    assert!(x.position.dist(y.position) < 1e-7, "{x:?} against {y:?}");
    assert!((x.uv_a - y.uv_a).length() < 1e-8 && (x.uv_b - y.uv_b).length() < 1e-8);
}

#[test]
fn a_parameter_condition_on_the_implicit_side_solves_with_four_unknowns() {
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let moved = GuidePoint {
        uv_a: start.uv_a + Vec2::new(0.01, 0.0),
        ..start
    };
    let value = start.uv_a.y + 0.5;
    let q = pair
        .correct_with(
            moved,
            Condition::Parameter {
                side: Side::A,
                axis: ParameterAxis::V,
                value,
            },
        )
        .expect("the bound cuts the branch");
    assert!((q.uv_a.y - value).abs() < 1e-12);
    assert!(pair.surface(Side::B).eval(q.uv_b.x, q.uv_b.y).dist(q.position) < 1e-7);
}

#[test]
fn a_corrector_held_in_windows_finds_the_point_within_them_and_none_beyond() {
    // Both ways (four unknowns, and reduced by the distance of a), against the plain corrector: the same point where
    // the windows hold it, a failure where the condition puts it beyond them.
    let (a, b) = crossed();
    for implicit in [None, Some(Side::A)] {
        let pair = SurfacePair::new(a.clone(), b.clone(), implicit);
        let start = seed(&pair, crossed_start());
        let moved = GuidePoint {
            uv_a: start.uv_a + Vec2::new(0.01, 0.0),
            ..start
        };
        let condition = Condition::Parameter {
            side: Side::B,
            axis: ParameterAxis::V,
            value: start.uv_b.y + 0.05,
        };
        let plain = pair.correct_with(moved, condition).expect("the bound cuts the branch");
        let around = |uv: Vec2, r: f64| Box2::new(uv - Vec2::new(r, r), uv + Vec2::new(r, r));
        let wide = [around(moved.uv_a, 1.0), around(moved.uv_b, 1.0)];
        let held = pair
            .correct_with_within(moved, condition, wide)
            .expect("the point lies in the windows");
        assert!(held.position.dist(plain.position) < 1e-9, "{held:?} against {plain:?}");
        // Windows that end before the line v = value on b: no point.
        let narrow = [around(moved.uv_a, 1.0), around(moved.uv_b, 0.01)];
        assert!(pair.correct_with_within(moved, condition, narrow).is_err());
    }
}

#[test]
fn an_open_branch_around_a_loop_ends_at_its_seed() {
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, Some(Side::A));
    let curve = IntersectionCurve::new(
        pair,
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        false,
    );
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!((d.start, d.end), (Some(DomainLimit::Loop), Some(DomainLimit::Loop)));
    assert!(d.range.expect("a branch").hi() > 0.0 && d.range.expect("a branch").lo() < 0.0);
    // Both directions run once around the same loop.
    assert!(
        (d.range.expect("a branch").hi() + d.range.expect("a branch").lo()).abs()
            < 1e-3 * d.range.expect("a branch").hi(),
        "{} against {}",
        d.range.expect("a branch").hi(),
        -d.range.expect("a branch").lo()
    );
    for i in 0..=40 {
        assert_on_both(
            &curve,
            through(d.range.expect("a branch").lo(), d.range.expect("a branch").hi(), i, 40),
        );
    }
}

#[test]
fn a_closed_branch_is_periodic_and_lies_on_both_surfaces() {
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let curve = IntersectionCurve::new(pair, start, true);
    let p = curve.period().expect("a closed branch has a period");
    assert!(p > 100.0, "the loop is long, got {p}");
    for i in 0..=60 {
        assert_on_both(&curve, p * i as f64 / 60.0);
    }
    // Periodic in space and, without winding, in both parameter planes.
    assert!(curve.eval(0.3).dist(curve.eval(0.3 + p)) < 1e-9);
    assert!(curve.eval(-0.3).dist(curve.eval(p - 0.3)) < 1e-9);
    assert!((curve.uv(Side::B, 1.0) - curve.uv(Side::B, 1.0 + p)).length() < 1e-9);
    // C2 across the seam and across the chunks.
    let before = curve.derivatives(p - 1e-9, 2);
    let after = curve.derivatives(1e-9, 2);
    for k in 0..3 {
        assert!(before.at(k).dist(after.at(k)) < 1e-5, "derivative {k} at the seam");
    }
    for t in [0.5, 17.0, 60.0, p - 2.0] {
        check_curve_derivatives(&curve, t);
    }
    assert_eq!(curve.domain(-1e9, 1e9), CurveDomain::unlimited(-1e9, 1e9));
}

#[test]
fn the_guide_turns_little_per_step_and_starts_at_the_seed() {
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let curve = IntersectionCurve::new(pair, start, true);
    let chunk = curve.guide_chunk(Direction::Ahead, 0).expect("a first chunk");
    assert_eq!(chunk.nodes()[0].point(), start);
    for w in chunk.nodes().windows(2) {
        assert!(w[1].t > w[0].t);
        assert!(w[0].tangent.angle(w[1].tangent) <= MARCH_MAX_ANGLE);
    }
    assert!(
        curve.guide_chunk(Direction::Behind, 0).is_none(),
        "a closed branch is traced ahead only"
    );
}

#[test]
fn a_branch_through_the_pole_of_a_sphere_ends_there() {
    // A plane through the axis of a sphere cuts a meridian; tracing on the sphere ends at its poles.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let plane = Surface::Plane(Plane::new(
        Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("not parallel"),
    ));
    let sphere = Surface::Sphere(Sphere::new(frame, 3.0));
    let pair = SurfacePair::new(plane, sphere, Some(Side::A));
    let start = seed(&pair, Vec3::new(3.0, 0.0, 0.1));
    let curve = IntersectionCurve::new(pair, start, false);
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!((d.start, d.end), (Some(DomainLimit::Pole), Some(DomainLimit::Pole)));
    // From the equator to each pole is a quarter of the great circle.
    let quarter = 3.0 * FRAC_PI_2;
    assert!(
        (d.range.expect("a branch").hi() - d.range.expect("a branch").lo() - 2.0 * quarter).abs()
            < ARC_DEVIATION * quarter,
        "{} against {}",
        d.range.expect("a branch").hi() - d.range.expect("a branch").lo(),
        2.0 * quarter
    );
    assert!(
        (curve
            .eval(d.range.expect("a branch").hi())
            .dist(Vec3::new(0.0, 0.0, 3.0))
            < 1e-6)
            != (curve
                .eval(d.range.expect("a branch").lo())
                .dist(Vec3::new(0.0, 0.0, 3.0))
                < 1e-6)
    );
    // At the poles u of the sphere, which does not determine the point there, is that of the meridian: the limit
    // along the branch, not any value the corrector found.
    let step = (d.range.expect("a branch").hi() - d.range.expect("a branch").lo()) / 1000.0;
    for (end, inner) in [
        (d.range.expect("a branch").lo(), d.range.expect("a branch").lo() + step),
        (d.range.expect("a branch").hi(), d.range.expect("a branch").hi() - step),
    ] {
        let (at, near) = (curve.uv(Side::B, end), curve.uv(Side::B, inner));
        assert!(
            (at.x - near.x).abs() < 1e-6,
            "u {} at the pole, {} beside it",
            at.x,
            near.x
        );
        assert!((curve.exact(end).expect("at the pole").uv_b.x - near.x).abs() < 1e-6);
    }
}

#[test]
fn the_foot_on_a_surface_is_its_nearest_point() {
    // The closed form (a cylinder) against Newton (the same cylinder as the extrusion of its circle).
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let cylinder = Surface::Cylinder(Cylinder::new(frame, 2.0));
    let extrusion = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Circle(Circle::new(frame, 2.0)),
        Vec3::Z,
    )));
    let pair = SurfacePair::new(cylinder, extrusion, None);
    let q = Vec3::new(3.0, 1.0, 5.0);
    let nearest = Vec3::new(3.0, 1.0, 0.0).normalized().expect("not zero") * 2.0 + Vec3::new(0.0, 0.0, 5.0);
    for side in [Side::A, Side::B] {
        let uv = pair.foot(side, q, Vec2::new(0.5, 4.0)).expect("Newton converges");
        let p = pair.surface(side).eval(uv.x, uv.y);
        assert!(p.dist(nearest) < CORRECTOR_TARGET, "{side:?}: {p:?}");
    }
}

#[test]
fn zones_of_touch_take_the_foot_of_the_guide_and_belong_to_the_definition() {
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let open = IntersectionCurve::new(pair, start, false);
    assert_eq!(open.touch_zones(), [None, None]);
    let zones = [
        Some(TouchZone { length: 0.5, end: None }),
        Some(TouchZone {
            length: 0.25,
            end: None,
        }),
    ];
    let zoned = open.with_touch_zones(zones);
    assert_eq!(zoned.touch_zones(), zones);
    let hash = |c: &IntersectionCurve| {
        let mut h = StableHasher::new();
        c.bit_hash(&mut h);
        h.finish()
    };
    assert_ne!(hash(&open), hash(&zoned), "the zones belong to the definition");
    // The surfaces cut across here, so the foot of the guide lies on the intersection within the fit as well: the
    // special case (the foot) against the general one (the corrector).
    let d = zoned.domain(f64::NEG_INFINITY, f64::INFINITY);
    for t in [
        d.range.expect("a branch").lo(),
        d.range.expect("a branch").lo() + 0.1,
        d.range.expect("a branch").lo() + 0.4,
        d.range.expect("a branch").hi() - 0.2,
        d.range.expect("a branch").hi(),
    ] {
        assert!(zoned.eval(t).dist(open.eval(t)) < 1e-6, "at {t}");
        let exact = zoned.exact(t).expect("the foot converges");
        assert!(
            zoned
                .surface(Side::A)
                .eval(exact.uv_a.x, exact.uv_a.y)
                .dist(exact.position)
                < 1e-9
        );
    }
}

/// The lobe of the figure eight of a torus (R = 3, r = 1) about z and a cylinder of radius 2 + `gap` about the
/// parallel axis through (2, 0, 0), traced from a point on it with both ends fixed at the crossing (4, 0, 0), where
/// the cylinder touches the outside of the tube for `gap` = 0; with the domain of the curve.
fn lobe_to_the_crossing(gap: f64) -> (IntersectionCurve, CurveDomain) {
    // The reach of the crossing, beyond the vertex √(2 · gap / |λ|) ≈ 2·10⁻³ of the hyperbola for |gap| = 10⁻⁶.
    lobe_with_zone(gap, 0.05)
}

/// [`lobe_to_the_crossing`] with zones of the length `length`.
fn lobe_with_zone(gap: f64, length: f64) -> (IntersectionCurve, CurveDomain) {
    let axis = |origin: Vec3| Frame::new(origin, Vec3::Z, Vec3::X).expect("not parallel");
    let torus = Surface::Torus(Torus::new(axis(Vec3::ZERO), 3.0, 1.0));
    let cylinder = Surface::Cylinder(Cylinder::new(axis(Vec3::new(2.0, 0.0, 0.0)), 2.0 + gap));
    let crossing = Vec3::new(4.0, 0.0, 0.0);
    let uv = |s: &Surface| s.implicit().expect("analytic").uv_of(crossing, Vec2::ZERO);
    let end = GuidePoint {
        position: crossing,
        uv_a: uv(&cylinder),
        uv_b: uv(&torus),
    };
    let pair = SurfacePair::new(cylinder, torus, Some(Side::A));
    // On the lobe at the angle 0.5 about the axis of the cylinder.
    let start = seed(&pair, Vec3::new(3.755, 0.959, 0.483));
    let zone = Some(TouchZone { length, end: Some(end) });
    let curve = IntersectionCurve::new(pair, start, false).with_touch_zones([zone, zone]);
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    (curve, d)
}

#[test]
fn a_zone_of_touch_holds_the_parameters_next_to_its_end_and_no_others() {
    let length = 0.5;
    let (curve, d) = lobe_with_zone(0.0, length);
    let range = d.range.expect("a branch");
    let (lo, hi) = (range.lo(), range.hi());
    assert!(curve.in_touch_zone(lo + length / 4.0));
    assert!(curve.in_touch_zone(hi - length / 4.0));
    assert!(!curve.in_touch_zone((lo + hi) / 2.0));
    // A curve without zones has none to hold anything.
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    assert!(!IntersectionCurve::new(pair, start, false).in_touch_zone(0.0));
}

#[test]
fn a_guide_ends_at_the_fixed_end_of_its_zone_also_where_it_passes_it() {
    // Where the surfaces miss each other at the crossing by a gap within the tolerance, the intersection near it is a
    // hyperbola, and tracing follows its arm past the crossing instead of running into it: the guide ends at the
    // fixed end either way. The special case of an exact crossing (gap 0) against gaps of either sign.
    let (exact, de) = lobe_to_the_crossing(0.0);
    let crossing = Vec3::new(4.0, 0.0, 0.0);
    for gap in [-1e-6, 0.0, 1e-6] {
        let (curve, d) = lobe_to_the_crossing(gap);
        assert_eq!(
            (d.start, d.end),
            (Some(DomainLimit::Singular), Some(DomainLimit::Singular)),
            "{gap}"
        );
        for t in [d.range.expect("a branch").lo(), d.range.expect("a branch").hi()] {
            assert!(
                curve.eval(t).dist(crossing) <= LINEAR_RESOLUTION,
                "{gap}: {:?}",
                curve.eval(t)
            );
        }
        // Away from the crossing the lobe is that of the exact crossing within the gap over the angle of the surfaces.
        assert!(
            ((d.range.expect("a branch").hi() - d.range.expect("a branch").lo())
                - (de.range.expect("a branch").hi() - de.range.expect("a branch").lo()))
            .abs()
                < 1e-2,
            "{gap}: {} against {}",
            d.range.expect("a branch").hi() - d.range.expect("a branch").lo(),
            de.range.expect("a branch").hi() - de.range.expect("a branch").lo()
        );
        assert!(curve.eval(0.0).dist(exact.eval(0.0)) < 1e-4, "{gap}");
        // Into the end along the tangent of its last node: the pieces stay on both surfaces within the tolerance of
        // the zone.
        assert!(
            curve.deviation(d.range.expect("a branch").lo(), d.range.expect("a branch").hi()) <= 1e-5,
            "{gap}: {}",
            curve.deviation(d.range.expect("a branch").lo(), d.range.expect("a branch").hi())
        );
    }
}

#[test]
fn a_step_of_tracing_does_not_jump_into_the_zone_of_a_fixed_end() {
    // A zone far shorter than the steps towards the crossing: the guide reaches it with a node just outside its
    // border, from which the zone begins, not with a step from far outside that would take all of it into the zone.
    let length = 1e-3;
    let (curve, d) = lobe_with_zone(0.0, length);
    let crossing = Vec3::new(4.0, 0.0, 0.0);
    for direction in [Direction::Behind, Direction::Ahead] {
        let mut nodes = Vec::new();
        for k in 0.. {
            let Some(chunk) = curve.guide_chunk(direction, k) else {
                break;
            };
            nodes.extend(chunk.nodes().iter().map(|n| n.position.dist(crossing)));
        }
        let border = nodes
            .iter()
            .rev()
            .copied()
            .find(|&x| x >= length)
            .expect("the guide comes from outside the zone");
        assert!(
            border < 2.0 * length,
            "{direction:?}: the zone begins {border} from the end"
        );
    }
    for t in [d.range.expect("a branch").lo(), d.range.expect("a branch").hi()] {
        assert!(curve.eval(t).dist(crossing) <= LINEAR_RESOLUTION);
    }
    assert!(
        curve.deviation(d.range.expect("a branch").lo(), d.range.expect("a branch").hi()) <= 1e-5,
        "{}",
        curve.deviation(d.range.expect("a branch").lo(), d.range.expect("a branch").hi())
    );
}

#[test]
#[should_panic(expected = "zones of touch belong to an open branch")]
fn a_closed_branch_has_no_zones_of_touch() {
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let zone = TouchZone { length: 1.0, end: None };
    let _ = IntersectionCurve::new(pair, start, true).with_touch_zones([Some(zone), None]);
}

#[test]
fn a_branch_that_winds_without_coming_back_to_its_seed_ends_after_the_most_chunks() {
    // The branch winds around an ellipse without coming back to its seed in the parameters and stays within the
    // model space ([`winding_ellipse`]), so only the bound on its chunks ends it.
    let ellipse = winding_ellipse();
    assert_eq!(ellipse.a().periods(), (None, None));
    let d = ellipse.domain(0.0, f64::INFINITY);
    assert_eq!(d.end, Some(DomainLimit::Length));
    let last = ellipse
        .guide_chunk(Direction::Ahead, crate::MAX_GUIDE_CHUNKS - 1)
        .expect("the last chunk");
    assert_eq!(last.limit(), Some(DomainLimit::Length));
    assert!(ellipse.guide_chunk(Direction::Ahead, crate::MAX_GUIDE_CHUNKS).is_none());
    // Turn after turn on the same ellipse in space, u 2 further each turn.
    let end = last.nodes()[last.nodes().len() - 1];
    assert!((end.position.z - 1.0 - end.position.x / 5.0).abs() < CORRECTOR_TARGET);
    assert!((end.position.x * end.position.x + end.position.y * end.position.y - 9.0).abs() < 1e-6);
    assert!(end.uv_a.x.abs() > 100.0, "{:?}", end.uv_a);
}

#[test]
fn an_unbounded_branch_ends_at_the_model_extent() {
    // A plane along the axis of a cylinder, at a slant: two lines along the axis, unbounded.
    let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let normal = Vec3::new(1.0, 0.3, 0.0).normalized().expect("not zero");
    let along = Frame::new(Vec3::new(1.0, 0.0, 0.0), normal, Vec3::Z).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(along)),
        Surface::Cylinder(Cylinder::new(axis, 2.0)),
        Some(Side::A),
    );
    let start = seed(&pair, Vec3::new(1.0, 1.7, 0.0));
    let line = IntersectionCurve::new(pair, start, false);
    let d = line.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::ModelExtent), Some(DomainLimit::ModelExtent))
    );
    assert_on_both(&line, 100.0);
    assert_on_both(&line, -1000.0);
}

#[test]
fn a_straight_branch_is_traced_in_steps_short_enough_that_its_points_near_the_seed_are_not_rounded() {
    // A line swept along a line and twisted, cut by the plane across the spine at y = 3: the cut is the profile there,
    // straight on both surfaces, with no curvature to bound the steps. Its curve on the plane is a straight line in t;
    // near the seed its points lie on it within the rounding of their own coordinates, not that of a piece reaching
    // to the edge of the model space.
    let at = 3.0;
    let spine = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    let direction = Vec3::new(1.0, 0.0, 0.3).normalized().expect("not zero");
    let profile = Curve::Line(Line::new(Vec3::new(1.0, at, 0.0), direction));
    let side = Surface::Sweep(Arc::new(SweepSurface::new(
        profile,
        spine,
        Vec3::Z,
        at,
        Twist::Rate(0.1),
    )));
    let across = Frame::new(Vec3::new(0.0, at, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(side.clone(), Surface::Plane(Plane::new(across)), Some(Side::B));
    let near = side.eval(4.0, at);
    let on_plane = pair
        .surface(Side::B)
        .implicit()
        .expect("analytic")
        .uv_of(near, Vec2::ZERO);
    let tangent = side
        .derivatives(4.0, at, 1)
        .at(1, 0)
        .normalized()
        .expect("a line has a direction");
    let start = pair
        .correct(near, tangent, Vec2::new(4.0, at), on_plane)
        .expect("the point lies on both surfaces");
    let line = IntersectionCurve::new(pair, start, false);
    let plane = Arc::new(line).pcurve(Side::B);
    let (t0, t1) = (-0.6, 0.0);
    let (a, b) = (plane.eval(t0), plane.eval(t1));
    for k in 0..=60 {
        let t = t0 + (t1 - t0) * f64::from(k) / 60.0;
        let straight = a + (b - a) * ((t - t0) / (t1 - t0));
        let off = (plane.eval(t) - straight).length();
        assert!(off < 1e-12, "at t = {t} the curve on the plane lies {off} off its line");
    }
}

#[test]
fn a_branch_past_the_axis_of_a_twisted_sweep_stays_on_its_sheet() {
    // A straight edge of a profile in the plane x = 0, swept around a circle in the plane z = 0 and twisted slowly:
    // that plane holds the start of the side as a line, a branch with the plane. Past the axis of the circle, where
    // the side touches the plane, a long step found another line of the side in the plane, half turns away. Whether a
    // step finds one depends on the rounding of the tangent there: the values are those of the part that showed it,
    // a profile twisted by 34° over the whole circle.
    let radius = 220.39436630612477;
    let frame = Frame::new(Vec3::new(0.0, -radius, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
    let profile = Curve::Line(Line::new(
        Vec3::new(0.0, 6.1088168075538345, 45.18194871385673),
        Vec3::new(0.0, 0.7688270449796449, -0.639456781110238),
    ));
    let at = FRAC_PI_2;
    let twist = Twist::Rate(0.00042852476688656554);
    let spine = Curve::Circle(Circle::new(frame, radius));
    let side = Surface::Sweep(Arc::new(SweepSurface::new(profile, spine, Vec3::Z, at, twist)));
    let turned = Frame::new(
        Vec3::new(5.3981051049380996e-14, 0.0, 0.0),
        Vec3::new(1.0, -2.553977893067171e-16, -3.424068996706825e-17),
        Vec3::new(1.9258721244323813e-16, 0.8290375725550416, -0.5591929034707469),
    )
    .expect("not parallel");
    let pair = SurfacePair::new(side.clone(), Surface::Plane(Plane::new(turned)), Some(Side::B));
    let near = side.eval(0.0, at);
    let on_cap = pair
        .surface(Side::B)
        .implicit()
        .expect("analytic")
        .uv_of(near, Vec2::ZERO);
    let tangent = side
        .derivatives(0.0, at, 1)
        .at(1, 0)
        .normalized()
        .expect("a line has a direction");
    let start = pair
        .correct(near, tangent, Vec2::new(0.0, at), on_cap)
        .expect("the point lies on both surfaces");
    let line = IntersectionCurve::new(pair, start, false);
    for direction in [Direction::Ahead, Direction::Behind] {
        let mut k = 0;
        while let Some(chunk) = line.guide_chunk(direction, k) {
            for node in chunk.nodes() {
                assert!(
                    (node.uv_a.y - at).abs() < 1e-6,
                    "the branch left its line at {:?}: v = {}",
                    node.position,
                    node.uv_a.y
                );
            }
            if chunk.limit().is_some() {
                break;
            }
            k += 1;
        }
    }
    // The line runs on away from the axis to the edge of the model, and ends at the axis, where the surfaces touch.
    let d = line.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::Singular), Some(DomainLimit::ModelExtent))
    );
    let reach = d.range.expect("the seed lies on the branch");
    assert!(
        (reach.lo() + 294.6).abs() < 0.1,
        "the axis lies 294.6 along the line, got {}",
        reach.lo()
    );
    assert_on_both(&line, -100.0);
    assert_on_both(&line, 1000.0);
}

#[test]
fn a_winding_branch_moves_on_by_its_winding_in_the_parameter_planes() {
    // A sphere centred on the axis of a cylinder of smaller radius: two circles, each winding once around both.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Cylinder(Cylinder::new(frame, 3.0)),
        Surface::Sphere(Sphere::new(frame, 5.0)),
        Some(Side::A),
    );
    let start = seed(&pair, Vec3::new(3.0, 0.0, 4.0));
    let curve = Arc::new(IntersectionCurve::new(pair, start, true));
    let p = curve.period().expect("closed");
    assert!(
        (p - TAU * 3.0).abs() < ARC_DEVIATION * p,
        "the circle of radius 3, got {p}"
    );
    let pcurve = PCurve::Intersection(curve.pcurve(Side::A));
    assert_eq!(
        pcurve.period(),
        None,
        "a curve that winds around a cylinder is not closed in its plane"
    );
    let shift = pcurve.eval(0.7 + p) - pcurve.eval(0.7);
    assert!((shift.x.abs() - TAU).abs() < 1e-9 && shift.y.abs() < 1e-9, "{shift:?}");
    let winding = pcurve.repeat_shift().expect("a closed branch repeats");
    assert!(
        (winding - shift).length() < 1e-9,
        "the winding {winding:?} is the shift over a period"
    );
    for t in [0.0, 1.0, 9.0, p + 2.0] {
        assert!(pcurve.eval_on(curve.a(), t).dist(curve.eval(t)) <= 2.0 * FIT_ACCURACY);
        let b = pcurve.bounding_box(t - 0.5, t + 0.5);
        assert!(b.contains(pcurve.eval(t)));
    }
    let shifted = pcurve.shifted(Vec2::new(-TAU, 0.0));
    assert!((shifted.eval(2.0) - pcurve.eval(2.0) - Vec2::new(-TAU, 0.0)).length() < 1e-12);
}

#[test]
fn swapping_and_moving_the_curve_keeps_its_points() {
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, Some(Side::A));
    let curve = IntersectionCurve::new(
        pair,
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        true,
    );
    let swapped = curve.swapped();
    for t in [0.0, 3.0, 40.0] {
        assert_eq!(swapped.eval(t), curve.eval(t));
        assert_eq!(swapped.uv(Side::A, t), curve.uv(Side::B, t));
        assert_eq!(swapped.uv(Side::B, t), curve.uv(Side::A, t));
    }
    for t in [motion(), reflection()] {
        let Curve::Intersection(moved) = curve.transformed(&t) else {
            panic!("an intersection curve stays one");
        };
        for s in [0.0, 5.0, 77.0] {
            assert!(moved.eval(s).dist(t.apply_point(curve.eval(s))) < 1e-9);
            assert_eq!(moved.uv(Side::B, s), curve.uv(Side::B, s));
            let uv = moved.uv(Side::A, s);
            assert!(moved.a().eval(uv.x, uv.y).dist(moved.eval(s)) <= 2.0 * FIT_ACCURACY);
            let exact = moved.exact(s).expect("on the branch");
            assert!(exact.position.dist(moved.eval(s)) <= 2.0 * FIT_ACCURACY);
        }
        let b = moved.bounding_box(0.0, 50.0);
        for i in 0..=20 {
            assert!(b.contains(moved.eval(50.0 * i as f64 / 20.0)));
        }
    }
    assert_eq!(
        curve.transformed(&Transform::IDENTITY),
        Curve::Intersection(Arc::new(curve.clone()))
    );
}

#[test]
fn boxes_cones_and_spans_hold_the_curve() {
    let (a, b) = crossed();
    let curve = IntersectionCurve::new(
        SurfacePair::new(a, b, Some(Side::A)),
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        true,
    );
    let (t0, t1) = (-20.0, 35.0);
    let b = curve.bounding_box(t0, t1);
    let cone = curve.tangent_cone(t0, t1);
    for i in 0..=100 {
        let t = t0 + (t1 - t0) * i as f64 / 100.0;
        assert!(
            b.contains(curve.eval(t)),
            "{t}: {:?} beyond {b:?}, {}",
            curve.eval(t),
            b.distance_to(curve.eval(t))
        );
        let d = curve.derivative(t).normalized().expect("regular");
        assert!(cone.contains(d) || cone.is_all());
    }
    let spans = curve.spans(t0, t1);
    assert_eq!((spans[0], spans[spans.len() - 1]), (t0, t1));
    assert!(spans.windows(2).all(|w| w[0] < w[1]));
    let (s0, s1) = curve.span_at(3.0);
    assert!(s0 <= 3.0 && 3.0 < s1 && s1 - s0 < 10.0);
    assert!(spans.contains(&s0) && spans.contains(&s1), "a span of the spans");
    let p = curve.period().expect("closed");
    let length = curve.length(0.0, p).expect("converges");
    assert!(
        (length - p).abs() < ARC_DEVIATION * p,
        "the parameter is about the arc length"
    );
    assert!(curve.deviation(t0, t1) <= FIT_ACCURACY);
}

#[test]
fn the_spans_of_a_part_are_the_nodes_of_the_whole_inside_it() {
    // The special case: only the nodes of the pieces over the range are visited. The general one: every node of the
    // spans of a range around it that lies strictly inside the part, with the ends of the part.
    let (a, b) = crossed();
    let curve = IntersectionCurve::new(
        SurfacePair::new(a, b, Some(Side::A)),
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        true,
    );
    let whole = curve.spans(-20.0, 35.0);
    for (t0, t1) in [
        (-3.3, 4.1),
        (0.0, 2.0),
        (whole[2], whole[5]),
        (7.25, 7.5),
        (-20.0, 35.0),
    ] {
        let mut expected = vec![t0];
        expected.extend(whole.iter().copied().filter(|&k| {
            compare_parameters(k, t0) == Comparison::Greater && compare_parameters(k, t1) == Comparison::Less
        }));
        expected.push(t1);
        assert_eq!(curve.spans(t0, t1), expected, "over [{t0}, {t1}]");
    }
}

#[test]
fn the_boxes_of_the_spans_in_a_parameter_plane_are_those_of_each_span() {
    // The special case: one walk over the pieces. The general one: the box of each span on its own.
    let (a, b) = crossed();
    let curve = Arc::new(IntersectionCurve::new(
        SurfacePair::new(a, b, Some(Side::A)),
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        true,
    ));
    let period = curve.period().expect("closed");
    for side in [Side::A, Side::B] {
        let pcurve = curve.pcurve(side).shifted(Vec2::new(TAU, 0.0));
        for (t0, t1) in [(-20.0, 35.0), (1.3, 2.9), (period - 3.0, period + 4.0)] {
            let (spans, boxes) = pcurve.span_boxes(t0, t1);
            assert_eq!(spans, pcurve.spans(t0, t1));
            assert_eq!(boxes.len() + 1, spans.len());
            for (w, b) in spans.windows(2).zip(&boxes) {
                assert_eq!(*b, pcurve.bounding_box(w[0], w[1]), "over {w:?} on {side:?}");
            }
        }
    }
}

#[test]
fn a_span_from_node_to_node_has_the_box_and_the_bound_of_its_own_piece() {
    // Each span of the loop of `crossed`: its box and the bound of its speed are those of a range strictly inside it,
    // which meets its piece alone, the general case; neither reaches into the piece before or after it. A range of
    // one node has the box of the piece before it, which holds the point. The box of a part of the span, of the
    // Bézier points of the cut piece, holds the curve there and lies in the box of the span, which is that of its
    // whole piece.
    let (a, b) = crossed();
    let curve = IntersectionCurve::new(
        SurfacePair::new(a, b, Some(Side::A)),
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        true,
    );
    let spans = curve.spans(-20.0, 35.0);
    assert!(spans.len() > 4, "{spans:?}");
    for w in spans[1..spans.len() - 1].windows(2) {
        let inside = (through(w[0], w[1], 1, 4), through(w[0], w[1], 3, 4));
        assert_eq!(
            curve.bounding_box(w[0], w[1]),
            curve.bounding_box(inside.0, inside.1),
            "over {w:?}"
        );
        let (whole, cut) = (curve.part_box(w[0], w[1]), curve.part_box(inside.0, inside.1));
        assert_eq!(whole, curve.bounding_box(w[0], w[1]), "over {w:?}");
        assert_eq!(whole.union(&cut), whole, "over {w:?}");
        assert!(cut.diagonal() < whole.diagonal(), "over {w:?}");
        for i in 0..=8 {
            let t = through(inside.0, inside.1, i, 8);
            assert!(
                cut.expanded(1e-12).contains(curve.eval(t)),
                "{t} beyond the box of {inside:?}"
            );
        }
        assert_eq!(
            curve.derivative_bound(w[0], w[1]),
            curve.derivative_bound(inside.0, inside.1),
            "over {w:?}"
        );
        let node = curve.bounding_box(w[0], w[0]);
        assert!(node.contains(curve.eval(w[0])), "at {}", w[0]);
    }
}

#[test]
fn a_seed_off_the_surfaces_is_a_bug() {
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, None);
    let off = GuidePoint {
        position: Vec3::new(0.0, 0.0, 0.0),
        uv_a: Vec2::ZERO,
        uv_b: Vec2::ZERO,
    };
    let result = std::panic::catch_unwind(|| IntersectionCurve::new(pair, off, false));
    assert!(result.is_err());
}

#[test]
fn the_corrector_fails_where_the_surfaces_do_not_meet() {
    let (a, _) = crossed();
    let far = Frame::new(Vec3::new(0.0, 500.0, 0.0), Vec3::X, Vec3::Y).expect("not parallel");
    let pair = SurfacePair::new(a, Surface::Cylinder(Cylinder::new(far, 1.0)), None);
    let r = pair.correct(
        Vec3::new(0.0, 500.0, 1.0),
        Vec3::Z,
        Vec2::new(PI / 2.0, 1.0),
        Vec2::new(0.0, 0.0),
    );
    assert!(matches!(r, Err(SolveError::NotConverged | SolveError::Singular)));
}

#[test]
fn the_node_of_a_great_circle_has_its_tangent_and_curvature() {
    // A plane through the centre of a sphere of radius 3: the great circle, with the curvature vector −x / 9 at x.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(frame)),
        Surface::Sphere(Sphere::new(frame, 3.0)),
        Some(Side::A),
    );
    let p = seed(&pair, Vec3::new(3.0, 0.1, 0.0));
    let node = pair.node(p, 0.0).expect("they cut across");
    assert!(
        node.tangent.dot(p.position).abs() < 1e-9 && node.tangent.z.abs() < 1e-12,
        "{:?}",
        node.tangent
    );
    assert!(
        (node.curvature - p.position * (-1.0 / 9.0)).length() < 1e-9,
        "{:?}",
        node.curvature
    );
}

#[test]
fn the_node_of_two_planes_within_a_hair_of_parallel_is_straight() {
    // Two planes through the x axis at an angle of 10⁻⁹ (above the angular resolution): their line along x, with
    // the curvature zero. Their normals are within 10⁻⁹ of parallel, where 1 − (n_a · n_b)² cancels to nothing.
    let angle = 1e-9;
    let a = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let b = Frame::new(Vec3::ZERO, Vec3::new(0.0, -angle, 1.0), Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(Surface::Plane(Plane::new(a)), Surface::Plane(Plane::new(b)), None);
    let p = GuidePoint {
        position: Vec3::new(1.0, 0.0, 0.0),
        uv_a: Vec2::new(1.0, 0.0),
        uv_b: Vec2::new(1.0, 0.0),
    };
    let node = pair.node(p, 0.0).expect("they cut across");
    assert!((node.tangent.x.abs() - 1.0).abs() < 1e-12, "{:?}", node.tangent);
    assert_eq!(node.curvature, Vec3::ZERO);
}

#[test]
fn the_node_has_the_second_derivatives_of_both_parameters() {
    // A plane through the centre of a sphere of radius 3: on the plane (u, v) are the coordinates of the point, so
    // d²(u, v)/dt² is the curvature vector −x / 9 in the plane; on the sphere the great circle is the equator, along
    // which the longitude runs at the speed 1/3 and the latitude stays 0.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(frame)),
        Surface::Sphere(Sphere::new(frame, 3.0)),
        None,
    );
    let p = seed(&pair, Vec3::new(3.0, 0.1, 0.0));
    let node = pair.node(p, 0.0).expect("they cut across");
    let expected = Vec2::new(p.position.x, p.position.y) * (-1.0 / 9.0);
    assert!((node.accel_a - expected).length() < 1e-9, "{:?}", node.accel_a);
    assert!(
        node.rate_b.x.abs() > 0.3 && node.rate_b.y.abs() < 1e-9,
        "{:?}",
        node.rate_b
    );
    assert!(node.accel_b.length() < 1e-9, "{:?}", node.accel_b);
}

#[test]
fn the_piece_between_two_nodes_starts_and_ends_at_them_and_lies_in_the_hull_of_its_points() {
    // On the great circle of radius 3 of a plane through a sphere, where refinement leaves the nodes adjacent: the
    // interpolation runs from node to node, lies on the circle between them, and its (u, v) on the sphere lies within
    // the box of the Bézier points of the piece.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(frame)),
        Surface::Sphere(Sphere::new(frame, 3.0)),
        Some(Side::A),
    );
    let start = seed(&pair, Vec3::new(3.0, 0.1, 0.0));
    let curve = IntersectionCurve::new(pair, start, true);
    let chunk = curve.guide_chunk(Direction::Ahead, 0).expect("a first chunk");
    let (n0, n1) = (chunk.nodes()[0], chunk.nodes()[1]);
    assert_eq!(n0.interpolate(&n1, 0.0), n0.point());
    assert!(n0.interpolate(&n1, 1.0).position.dist(n1.position) < 1e-12);
    let points = n0.uv_piece(&n1, Side::B);
    assert_eq!(points[0], n0.uv_b);
    assert!((points[points.len() - 1] - n1.uv_b).length() < 1e-12);
    let hull = pm_numerics::Box2::from_points(points);
    for i in 0..=16 {
        let s = i as f64 / 16.0;
        let p = n0.interpolate(&n1, s);
        assert!((p.position.length() - 3.0).abs() < 1e-9, "on the circle at {s}: {p:?}");
        assert!(
            p.position.dist(curve.eval(n0.t + s * (n1.t - n0.t))) < 1e-9,
            "the curve at {s}"
        );
        assert!(hull.expanded(1e-12).contains(p.uv_b), "in the hull at {s}: {p:?}");
    }
}

#[test]
fn a_step_of_constant_curvature_runs_at_its_full_width() {
    // A step of a great circle turns by slightly more than the target, every step by the same: without a margin each
    // would fail and leave a node half the width from the one before.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(frame)),
        Surface::Sphere(Sphere::new(frame, 3.0)),
        Some(Side::A),
    );
    let start = seed(&pair, Vec3::new(3.0, 0.1, 0.0));
    let curve = IntersectionCurve::new(pair, start, true);
    let chunk = curve.guide_chunk(Direction::Ahead, 0).expect("a first chunk");
    let nodes = chunk.nodes();
    // A step ends its width along the tangent, so it turns by asin θ. The last step closes on the seed and is shorter.
    let full = pm_numerics::asin(MARCH_TARGET_ANGLE);
    for w in nodes[..nodes.len() - 1].windows(2) {
        let turn = w[0].tangent.angle(w[1].tangent);
        assert!((turn - full).abs() < 1e-6, "{turn} against {full}");
    }
    assert!(full > MARCH_TARGET_ANGLE && full < MARCH_MAX_ANGLE);
}

#[test]
fn the_pieces_between_the_nodes_meet_the_circle_far_below_the_accuracy() {
    // The great circle of radius 3: a quintic piece between two nodes θ apart deviates by about 3 · θ⁶ / 46080, a few
    // 10⁻¹¹; the curve and both curves in the parameter planes lie on the circle also between the nodes.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(frame)),
        Surface::Sphere(Sphere::new(frame, 3.0)),
        Some(Side::A),
    );
    let start = seed(&pair, Vec3::new(3.0, 0.1, 0.0));
    let curve = IntersectionCurve::new(pair, start, true);
    let period = curve.period().expect("a closed branch");
    assert!((period - TAU * 3.0).abs() < 1e-6, "{period}");
    assert!(curve.deviation(0.0, period) <= FIT_ACCURACY);
    for i in 0..=997 {
        let t = period * i as f64 / 997.0;
        let p = curve.eval(t);
        assert!((p.length() - 3.0).abs() < 1e-9 && p.z.abs() < 1e-12, "at {t}: {p:?}");
        let on_plane = curve.uv(Side::A, t);
        assert!((on_plane.length() - 3.0).abs() < 1e-9, "at {t}: {on_plane:?}");
        let on_sphere = curve.uv(Side::B, t);
        assert!(
            curve.surface(Side::B).eval(on_sphere.x, on_sphere.y).dist(p) < 1e-9,
            "at {t}"
        );
    }
}

#[test]
fn the_critical_point_of_a_sphere_on_a_plane_is_where_they_touch() {
    // A sphere of radius 3 about the origin, its axis along x so that the point (0, 0, 3) lies on its equator, and the
    // plane z = 3 touching it there.
    let axis = Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).expect("not parallel");
    let top = Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(top)),
        Surface::Sphere(Sphere::new(axis, 3.0)),
        None,
    );
    let start = GuidePoint {
        position: Vec3::new(0.2, 0.1, 3.0),
        uv_a: Vec2::new(0.2, 0.1),
        uv_b: Vec2::new(FRAC_PI_2 + 0.05, 0.03),
    };
    let c = pair
        .critical_point(start, [Box2::unbounded(); 2])
        .expect("an isolated touch");
    let windows = [Side::A, Side::B].map(|side| pair.surface(side).search_window(start.uv(side)));
    assert_eq!(
        pair.critical_point(start, windows),
        Ok(c),
        "the windows about the start bound Newton where the whole domains do"
    );
    let gap = |p: &GuidePoint| {
        let (a, b) = (pair.surface(Side::A), pair.surface(Side::B));
        a.eval(p.uv_a.x, p.uv_a.y).dist(b.eval(p.uv_b.x, p.uv_b.y))
    };
    assert!(gap(&c) < LINEAR_RESOLUTION, "the surfaces meet there, {}", gap(&c));
    assert!(
        c.position.dist(Vec3::new(0.0, 0.0, 3.0)) < 10.0 * cbrt(CORRECTOR_TARGET),
        "{c:?}"
    );
}

#[test]
fn the_corrector_of_a_moved_curve_works_in_the_space_of_the_curve() {
    let (a, b) = crossed();
    let curve = IntersectionCurve::new(
        SurfacePair::new(a, b, Some(Side::A)),
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        true,
    );
    let Curve::Intersection(moved) = curve.transformed(&motion()) else {
        panic!("an intersection curve stays one");
    };
    let swapped = moved.swapped();
    let t = 12.0;
    let near = swapped.eval(t) + Vec3::new(0.01, -0.02, 0.01);
    let tangent = swapped.derivative(t).normalized().expect("regular");
    let p = swapped
        .correct(near, tangent, swapped.uv(Side::A, t), swapped.uv(Side::B, t))
        .expect("near the branch");
    for side in [Side::A, Side::B] {
        let uv = p.uv(side);
        assert!(
            swapped.surface(side).eval(uv.x, uv.y).dist(p.position) < 1e-7,
            "{side:?}"
        );
    }
    assert!(p.position.dist(swapped.eval(t)) < 0.05);
}

#[test]
fn the_arms_of_a_hyperbola_on_a_wide_cone_lie_on_both_surfaces_out_to_the_model_extent() {
    // A plane parallel to the axis of a cone of half angle 1.22 rad (70°), 0.4 off its apex at the origin: a
    // hyperbola, whose arms run straight off to the model extent in a few steps, each the longer the straighter the
    // arm. Over such a step the rates of u on the cone fall like the inverse of the distance travelled, and the
    // quintic in (u, v) between the nodes misses by periods: the exact points were unrolled next to it, a period away
    // from their neighbours, refining never converged, and the deviation of every range of the curve grew to 10⁵.
    let half_angle: f64 = 1.22;
    let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Z, Vec3::X).expect("not parallel");
    let cone = Cone::new(frame, tan(half_angle), half_angle);
    let offset = 0.4;
    let plane = Frame::new(Vec3::new(offset, 0.0, 0.0), Vec3::X, Vec3::Z).expect("not parallel");
    let pair = SurfacePair::new(Surface::Plane(Plane::new(plane)), Surface::Cone(cone), Some(Side::A));
    let vertex = Vec3::new(offset, 0.0, offset / tan(half_angle));
    let start = seed(&pair, vertex);
    let curve = IntersectionCurve::new(pair, start, false);
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::ModelExtent), Some(DomainLimit::ModelExtent))
    );
    let deviation = curve.deviation(-100.0, 100.0);
    assert!(deviation <= FIT_ACCURACY, "{deviation}");
    // The curve on the plane and the cone by their distances, and both curves in the parameter planes at its points.
    for t in [0.0, 1.0, -1.0, 100.0, -100.0, 1e4, -1e4, 2e5, -2e5] {
        let p = curve.eval(t);
        assert!((p.x - offset).abs() <= FIT_ACCURACY, "on the plane at {t}: {p:?}");
        let (on_cone, _) = cone.signed_distance(p);
        assert!(on_cone.abs() <= FIT_ACCURACY, "on the cone at {t}: {on_cone}");
        for side in [Side::A, Side::B] {
            let uv = curve.uv(side, t);
            let at = curve.surface(side).eval(uv.x, uv.y).dist(p);
            assert!(at <= 2.0 * FIT_ACCURACY, "{side:?} at {t}: {at}");
        }
    }
}

/// The quality of the bound of the speed of an intersection curve: its pieces are quintics between nodes a step of
/// the march apart, whose tangents turn by at most [`MARCH_MAX_ANGLE`], so the hull of the hodograph of a piece lies
/// close to the derivative; twice the sampled speed leaves a wide margin.
const GUIDE_QUALITY: f64 = 2.0;

#[test]
fn the_derivative_bounds_hold_the_speed_of_the_pieces_and_of_their_sides() {
    let (a, b) = crossed();
    let curve = Arc::new(IntersectionCurve::new(
        SurfacePair::new(a, b, Some(Side::A)),
        seed(&SurfacePair::new(crossed().0, crossed().1, None), crossed_start()),
        true,
    ));
    for (t0, t1) in [(-20.0, 35.0), (3.0, 3.5), (0.0, 0.0)] {
        // The parameter is about the arc length, so the speed is about 1.
        let bound = curve.derivative_bound(t0, t1).expect("a bound");
        assert!((bound - 1.0).abs() < 0.1, "{bound} over [{t0}, {t1}]");
        for side in [Side::A, Side::B] {
            let pcurve = curve.pcurve(side);
            if t1 > t0 {
                check_pcurve_derivative_bound(&pcurve, t0, t1, GUIDE_QUALITY);
            }
            assert_eq!(
                pcurve.shifted(Vec2::new(TAU, 3.0)).derivative_bound(t0, t1),
                pcurve.derivative_bound(t0, t1)
            );
        }
    }
    check_curve_derivative_bound(&*curve, -20.0, 35.0, GUIDE_QUALITY);
    check_curve_derivative_bound(&*curve, 3.0, 3.5, GUIDE_QUALITY);
    // A rigid motion and swapping the surfaces keep the speed.
    let moved = curve.transformed(&motion());
    let bound = curve.derivative_bound(-20.0, 35.0);
    assert!((moved.derivative_bound(-20.0, 35.0).expect("a bound") - bound.expect("a bound")).abs() < 1e-12);
    assert_eq!(curve.swapped().derivative_bound(-20.0, 35.0), bound);
}

/// The plane z = 0 over [0, 100]² as a NURBS surface, x = 100 u and y = 100 v, cubic in u with four narrow spans of
/// 0.01 at the start and one wide span after them, linear in v: the step width of a guide along x grows from 0.5 to
/// 48 where it enters the wide span. The control points in u lie at the Greville abscissae, where a spline of degree 3
/// reproduces the linear x exactly.
fn narrow_then_wide_plane() -> Surface {
    let u_knots = [0.0, 0.0, 0.0, 0.0, 0.01, 0.02, 0.03, 0.04, 1.0, 1.0, 1.0, 1.0];
    let u = Arc::new(KnotVector::new(3, u_knots.to_vec(), false).expect("valid knots"));
    let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
    let mut points = Vec::new();
    for i in 0..u_knots.len() - 4 {
        let greville = (u_knots[i + 1] + u_knots[i + 2] + u_knots[i + 3]) / 3.0;
        for j in 0..2 {
            points.push(Vec3::new(100.0 * greville, 100.0 * j as f64, 0.0));
        }
    }
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(u, v, points, Vec::new()).expect("a regular plane"),
    ))
}

#[test]
fn a_step_width_that_grows_beyond_the_way_back_to_the_seed_is_no_return() {
    // The line y = 50 on the plane of narrow and wide spans, cut by the plane y = 50, from a seed at x = 0.5 in a
    // narrow span: steps of 0.5 take the guide more than two widths away, and where it leaves the narrow spans (at
    // x = 4 ahead, at x = 0 behind, where the surface goes on beyond its range) the step width grows past the way
    // back to the seed, which lies behind it. Before, the branch ended there behind, 8 from the seed, in a loop. The
    // open branch runs on both ways to the edge of the model space, as a line on surfaces that go on does.
    let wall = Frame::new(Vec3::new(0.0, 50.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(narrow_then_wide_plane(), Surface::Plane(Plane::new(wall)), None);
    let near = Vec3::new(0.5, 50.0, 0.0);
    let on_wall = pair
        .surface(Side::B)
        .implicit()
        .expect("analytic")
        .uv_of(near, Vec2::ZERO);
    let start = pair
        .correct(near, Vec3::X, Vec2::new(0.005, 0.5), on_wall)
        .expect("the corrector converges on the line");
    let curve = IntersectionCurve::new(pair, start, false);
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::ModelExtent), Some(DomainLimit::ModelExtent)),
        "{d:?}"
    );
}

#[test]
fn a_node_just_beyond_the_width_from_the_seed_but_within_it_along_the_tangent_closes_the_branch_once_around() {
    // Library part 00997523: a hole of radius 4.25 along −z at x = 8 into a bore of radius 28 along x, the axes
    // crossing at right angles. The seed lies where the loop is lowest on the hole. A node of the first lap lay 0.42042
    // from the seed at a step width of 0.42036, but only 0.41989 ahead along its tangent: its step passed the seed,
    // and the branch closed only on the second lap, twice around the hole.
    let bore = Frame::new(Vec3::new(16.0, 0.0, 24.0), Vec3::X, Vec3::Y).expect("not parallel");
    let hole = Frame::new(Vec3::new(8.0, 0.0, -24.0), -Vec3::Z, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Cylinder(Cylinder::new(bore, 28.0)),
        Surface::Cylinder(Cylinder::new(hole, 4.25)),
        Some(Side::A),
    );
    let low = 24.0 - sqrt(28.0 * 28.0 - 4.25 * 4.25);
    let start = seed(&pair, Vec3::new(8.0, -4.25, low));
    let curve = IntersectionCurve::new(pair, start, true);
    let period = curve.period().expect("a closed branch");
    // Once around the hole: a little longer than its circle, as the loop rises and falls along it by 0.32.
    let circle = TAU * 4.25;
    assert!(period > circle && period < 1.01 * circle, "{period} against {circle}");
    let turns = (curve.uv(Side::B, period) - curve.uv(Side::B, 0.0)).x / TAU;
    assert!((turns.abs() - 1.0).abs() < 1e-9, "{turns} turns around the hole");
    for i in 0..=60 {
        assert_on_both(&curve, period * i as f64 / 60.0);
    }
}

#[test]
fn the_deviation_of_a_range_is_that_of_its_pieces_not_of_a_crossing_beyond_it() {
    // Two cylinders that touch in one point, where their contact lines on a common wall cross: their intersection
    // crosses itself there, some 30 beyond the range below, in the same chunk of the guide. The pieces through the
    // crossing deviate; the range before it keeps its accuracy.
    let along = Vec3::new(0.0, 0.729647117752176, 0.6838238688112181);
    let inner = Frame::new(
        Vec3::new(-13.574512300037206, 161.32649844537968, 41.0),
        Vec3::Y,
        Vec3::X,
    )
    .expect("not parallel");
    let outer = Frame::new(
        Vec3::new(-8.574512300037213, -14.217603589304296, 233.43623258339989),
        along,
        Vec3::X,
    )
    .expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Cylinder(Cylinder::new(inner, 41.000000001)),
        Surface::Cylinder(Cylinder::new(outer, 46.0)),
        Some(Side::A),
    );
    let start = seed(
        &pair,
        Vec3::new(1.0961647270724644, -194.6345279570524, 2.7146080656572167),
    );
    let curve = IntersectionCurve::new(pair, start, false);
    let before = curve.deviation(-52.7, 0.0);
    assert!(before <= FIT_ACCURACY, "{before}");
    let reach = curve.domain(f64::NEG_INFINITY, 0.0).range.expect("a branch").lo();
    let through = curve.deviation(reach, 0.0);
    assert!(
        through > 10.0 * before,
        "up to the crossing at {reach}: {through} against {before}"
    );
}

#[test]
fn a_pair_of_surfaces_that_cut_across_does_not_fold_on_regular_surfaces() {
    // Two planes at right angles: their rates are resolved everywhere, and two parallel ones have no tangent to resolve.
    let plane = |normal: Vec3| {
        Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, normal, normal.cross(Vec3::new(1.0, 2.0, 3.0))).expect("frame"),
        ))
    };
    let pair = SurfacePair::new(plane(Vec3::Z), plane(Vec3::X), Some(Side::A));
    let start = seed(&pair, Vec3::ZERO);
    assert!(!pair.folds_at(start));
    let parallel = SurfacePair::new(plane(Vec3::Z), plane(Vec3::Z), Some(Side::A));
    assert!(!parallel.folds_at(start));
}

/// A side face of a square twisted slowly along a straight spine: the line x = 1, z ∈ [−1, 1] of the plane y = 0 swept
/// along the y axis and turned by 0.1 per unit; and the plane z = 0.5, which cuts it at a slant.
fn twisted_side_and_plane() -> SurfacePair {
    let sweep = crate::SweepSurface::new(
        Curve::Line(crate::Line::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z)),
        Curve::Line(crate::Line::new(Vec3::ZERO, Vec3::Y)),
        Vec3::Z,
        0.0,
        crate::Twist::Rate(0.1),
    );
    let plane = Frame::new(Vec3::new(0.0, 0.0, 0.5), Vec3::Z, Vec3::X).expect("not parallel");
    SurfacePair::new(
        Surface::Plane(Plane::new(plane)),
        Surface::Sweep(Arc::new(sweep)),
        Some(Side::A),
    )
}

/// The branch of [`twisted_side_and_plane`] through (1, 0, 0.5), which runs off from the spine both ways.
fn branch_off_the_twisted_side() -> IntersectionCurve {
    let pair = twisted_side_and_plane();
    let near = Vec3::new(1.0, 0.0, 0.5);
    let (uv_a, uv_b) = (Vec2::new(1.0, 0.0), Vec2::new(1.5, 0.0));
    let n = pair
        .surface(Side::A)
        .normal(uv_a.x, uv_a.y)
        .cross(pair.surface(Side::B).normal(uv_b.x, uv_b.y));
    let tangent = n.normalized().expect("the surfaces cut across");
    let start = pair.correct(near, tangent, uv_a, uv_b).expect("the seed lies on both");
    IntersectionCurve::new(pair, start, false)
}

#[test]
fn a_branch_running_off_a_twisted_sweep_ends_where_its_exact_points_end_not_at_its_seed() {
    // The branch through (1, 0, 0.5) runs off from the spine both ways: its curvature vanishes, the steps grow to the
    // model extent, and far out the corrector gives out. Near the spine the curve is there and lies on both surfaces.
    let curve = branch_off_the_twisted_side();
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    let range = d.range.expect("the branch reaches beyond its seed");
    assert!(range.lo() < -5.0 && range.hi() > 5.0, "{d:?}");
    assert!(d.start.is_some() && d.end.is_some(), "{d:?}");
    // On both surfaces through its curves in the parameter planes. Not against `exact`, which starts from the guide:
    // the steps here are long, and the exact point in the plane across the guide lies along the branch from the point
    // of the curve.
    for i in 0..=10 {
        let t = through(-5.0, 5.0, i, 10);
        let p = curve.eval(t);
        for side in [Side::A, Side::B] {
            let uv = curve.uv(side, t);
            let on = curve.surface(side).eval(uv.x, uv.y);
            assert!(on.dist(p) <= 2.0 * FIT_ACCURACY, "{side:?} at {t}: {}", on.dist(p));
        }
    }
}

#[test]
fn the_end_where_an_exact_point_fails_is_the_same_however_far_the_curve_was_asked_before() {
    // In one go: the whole reach. Step by step: the reach asked out to ever farther t each way, every answer short of
    // the end, before the whole reach is asked. Both end at the same parameter for the same reason, and the point at
    // the end has the same bits.
    let whole = branch_off_the_twisted_side();
    let reach = whole.domain(f64::NEG_INFINITY, f64::INFINITY);
    let range = reach.range.expect("the branch reaches beyond its seed");
    let stepwise = branch_off_the_twisted_side();
    let mut t = 0.25;
    while t < range.hi() || -t > range.lo() {
        let (lo, hi) = ((-t).max(range.lo()), t.min(range.hi()));
        assert_eq!(stepwise.domain(lo, hi).range, Some(Range::new(lo, hi)), "up to ±{t}");
        t *= 2.0;
    }
    let asked = stepwise.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (asked.range, asked.start, asked.end),
        (reach.range, reach.start, reach.end)
    );
    for end in [range.lo(), range.hi()] {
        assert_eq!(stepwise.derivatives(end, 2), whole.derivatives(end, 2), "at {end}");
    }
}
