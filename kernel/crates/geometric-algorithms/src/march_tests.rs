//! Tests of tracing a branch: the corrector, the guide, the pieces, the ends of a branch and its data.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::{
    AnalyticSurface, Circle, Cone, Curve, CurveEval, Cylinder, Ellipse, ExtrusionSurface, Frame, KnotVector, Line,
    NurbsCurve, NurbsSurface, OffsetSurface, PCurve, PCurveEval, PIECE_DEGREE, Plane, Sphere, SweepSurface, Torus,
    Twist,
};
use pm_numerics::{Box2, CORRECTOR_TARGET, FIT_ACCURACY, cbrt, sqrt, tan};

use super::*;

/// (u, v) of the pieces of `branch` at t on the surface of `side`.
fn uv_on(branch: &TracedBranch, side: Side, t: f64) -> Vec2 {
    let j = branch.joint(t, 0)[0];
    match side {
        Side::A => j.a,
        Side::B => j.b,
    }
}

/// The point of the pieces of `branch` at t with its derivatives up to `order`.
fn derivatives_on(branch: &TracedBranch, t: f64, order: usize) -> [Vec3; MAX_DERIVATIVE_ORDER + 1] {
    branch.joint(t, order).map(|j| j.xyz)
}

/// Step of the central difference quotients of [`check_derivatives`].
const STEP: f64 = 1e-5;

/// Accepted error of a central difference against the derivative of a piece, relative to the size of the values: the
/// quotient has an error of the order STEP² plus the rounding over STEP.
const DIFFERENCE_MATCH: f64 = 1e-6;

/// The first and second derivatives of the pieces of `branch` at t against central differences of the points and of
/// the first derivatives.
fn check_derivatives(branch: &TracedBranch, t: f64) {
    let d = derivatives_on(branch, t, 2);
    let (before, after) = (derivatives_on(branch, t - STEP, 1), derivatives_on(branch, t + STEP, 1));
    for k in 1..=2 {
        let difference = (after[k - 1] - before[k - 1]) * (1.0 / (2.0 * STEP));
        assert!(
            difference.dist(d[k]) <= DIFFERENCE_MATCH * (1.0 + d[k].length()),
            "derivative {k} at {t}: {:?} against {difference:?}",
            d[k]
        );
    }
}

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
fn assert_on_both(curve: &TracedBranch, t: f64) {
    let p = curve.eval(t);
    for side in [Side::A, Side::B] {
        let uv = uv_on(curve, side, t);
        let on = curve.pair.surface(side).eval(uv.x, uv.y);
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
fn what_belongs_to_a_side_goes_to_its_place_in_the_order_of_the_pair() {
    let (own, other) = (Vec2::new(1.0, 2.0), Vec2::new(3.0, 4.0));
    assert_eq!(Side::A.in_order(own, other), [own, other]);
    assert_eq!(Side::B.in_order(own, other), [other, own]);
    for side in [Side::A, Side::B] {
        assert_eq!(side.in_order(own, other)[side.index()], own);
        let point = GuidePoint::on(side, Vec3::X, own, other);
        assert_eq!((point.uv(side), point.uv(side.other())), (own, other));
        let result = point.as_result(PointKind::Touching);
        assert_eq!(
            (result.position, result.uv_a, result.uv_b),
            (point.position, point.uv_a, point.uv_b)
        );
        assert_eq!((result.kind, result.hint), (PointKind::Touching, None));
    }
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
    let curve = TracedBranch::new(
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
    let curve = TracedBranch::new(pair, start, true);
    let p = curve.period().expect("a closed branch has a period");
    assert!(p > 100.0, "the loop is long, got {p}");
    for i in 0..=60 {
        assert_on_both(&curve, p * i as f64 / 60.0);
    }
    // Periodic in space and, without winding, in both parameter planes.
    assert!(curve.eval(0.3).dist(curve.eval(0.3 + p)) < 1e-9);
    assert!(curve.eval(-0.3).dist(curve.eval(p - 0.3)) < 1e-9);
    assert!((uv_on(&curve, Side::B, 1.0) - uv_on(&curve, Side::B, 1.0 + p)).length() < 1e-9);
    // C2 across the seam and across the chunks.
    let before = derivatives_on(&curve, p - 1e-9, 2);
    let after = derivatives_on(&curve, 1e-9, 2);
    for k in 0..3 {
        assert!(before[k].dist(after[k]) < 1e-5, "derivative {k} at the seam");
    }
    for t in [0.5, 17.0, 60.0, p - 2.0] {
        check_derivatives(&curve, t);
    }
    assert_eq!(curve.domain(-1e9, 1e9), CurveDomain::unlimited(-1e9, 1e9));
}

#[test]
fn the_guide_turns_little_per_step_and_starts_at_the_seed() {
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let curve = TracedBranch::new(pair, start, true);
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
    let curve = TracedBranch::new(pair, start, false);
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
        let (at, near) = (uv_on(&curve, Side::B, end), uv_on(&curve, Side::B, inner));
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
    let open = TracedBranch::new(pair, start, false);
    assert_eq!(open.touch_zones(), [None, None]);
    let zones = [
        Some(TouchZone {
            length: 0.5,
            foot: 0.5,
            end: None,
        }),
        Some(TouchZone {
            length: 0.25,
            foot: 0.25,
            end: None,
        }),
    ];
    let zoned = open.with_touch_zones(zones);
    assert_eq!(zoned.touch_zones(), zones);
    assert!(open != zoned, "the zones belong to the definition");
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
                .pair
                .surface(Side::A)
                .eval(exact.uv_a.x, exact.uv_a.y)
                .dist(exact.position)
                < 1e-9
        );
    }
}

#[test]
fn beyond_the_foot_of_a_zone_of_touch_the_corrector_gives_its_points() {
    // The crossed cylinders with a zone ahead that is longer than its foot: the range in which the foot of the guide
    // counts is the one of a zone as long as the foot alone.
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let ranges = |length: f64, foot: f64| {
        let zone = TouchZone {
            length,
            foot,
            end: None,
        };
        TracedBranch::new(pair.clone(), start, false)
            .with_touch_zones([None, Some(zone)])
            .zone_ranges()
    };
    assert_eq!(ranges(10.0, 0.5), ranges(0.5, 0.5));
    assert_ne!(ranges(10.0, 0.5), ranges(10.0, 10.0));
}

#[test]
fn a_zone_of_touch_traces_towards_the_other_end_only_up_to_its_border() {
    // The crossed cylinders traced open with a zone ahead only: its border lies on the guide ahead, and nothing is
    // traced behind for it. The general way: every node of the guide from the end ahead to the end behind, the first
    // at least the length of the zone from the end; with a zone longer than the guide the end behind.
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let whole = TracedBranch::new(pair.clone(), start, false);
    let mut nodes = whole.chain_nodes(Direction::Ahead);
    nodes.reverse();
    nodes.extend(whole.chain_nodes(Direction::Behind).into_iter().skip(1));
    let end = nodes[0];
    for length in [0.5, 1e6] {
        let zone = TouchZone {
            length,
            foot: length,
            end: None,
        };
        let zoned = TracedBranch::new(pair.clone(), start, false).with_touch_zones([None, Some(zone)]);
        let [behind, ahead] = zoned.zone_ranges();
        assert_eq!(behind, None);
        let border = nodes
            .iter()
            .copied()
            .find(|t| !zone.holds((t - end).abs()))
            .unwrap_or(nodes[nodes.len() - 1]);
        assert_eq!(
            ahead,
            Some((border.min(end), border.max(end))),
            "zone of length {length}"
        );
        if length < 1.0 {
            assert!(
                zoned.behind.built(0).is_none(),
                "nothing traced behind for a border ahead"
            );
        }
    }
}

#[test]
fn a_branch_with_zones_shares_the_guide_it_leaves_the_same_and_has_the_points_of_one_traced_anew() {
    // The crossed cylinders traced open, then with zones without fixed ends: the guide is shared in both directions,
    // nothing is traced again, and every point is that of the same zones on a branch traced anew, within the linear
    // resolution. A zone with a fixed end ahead is no longer the same guide there, only behind.
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let open = TracedBranch::new(pair.clone(), start, false);
    let d = open.domain(f64::NEG_INFINITY, f64::INFINITY).range.expect("a branch");
    let zones = [
        Some(TouchZone {
            length: 0.5,
            foot: 0.5,
            end: None,
        }),
        Some(TouchZone {
            length: 0.25,
            foot: 0.25,
            end: None,
        }),
    ];
    let (zoned, record) = pm_trace::Trace::record(
        pm_trace::TraceLevel::Spans,
        "Test".to_string(),
        pm_trace::monotonic_clock,
        || {
            let zoned = open.with_touch_zones(zones);
            let _ = zoned.domain(d.lo(), d.hi());
            zoned
        },
    );
    let steps = record.expect("recorded").counters.get(pm_trace::Counter::MarchingSteps);
    assert_eq!(steps, 0, "the guide is shared, nothing traced again");
    assert!(Arc::ptr_eq(&zoned.ahead, &open.ahead) && Arc::ptr_eq(&zoned.behind, &open.behind));
    let anew = TracedBranch::new(pair.clone(), start, false).with_touch_zones(zones);
    for k in 0..=8 {
        let t = d.lo() + (d.hi() - d.lo()) * f64::from(k) / 8.0;
        let (p, q) = (zoned.eval(t), anew.eval(t));
        assert!(
            p.dist(q) <= pm_numerics::LINEAR_RESOLUTION,
            "at {t}: {p:?} against {q:?}"
        );
    }
    let end = open.exact(d.hi()).expect("the end of the branch lies on both surfaces");
    let fixed = open.with_touch_zones([
        None,
        Some(TouchZone {
            length: 0.25,
            foot: 0.25,
            end: Some(end),
        }),
    ]);
    assert!(!Arc::ptr_eq(&fixed.ahead, &open.ahead) && Arc::ptr_eq(&fixed.behind, &open.behind));
}

/// The lobe of the figure eight of a torus (R = 3, r = 1) about z and a cylinder of radius 2 + `gap` about the
/// parallel axis through (2, 0, 0), traced from a point on it with both ends fixed at the crossing (4, 0, 0), where
/// the cylinder touches the outside of the tube for `gap` = 0; with the domain of the curve.
fn lobe_to_the_crossing(gap: f64) -> (TracedBranch, CurveDomain) {
    // The reach of the crossing, beyond the vertex √(2 · gap / |λ|) ≈ 2·10⁻³ of the hyperbola for |gap| = 10⁻⁶.
    lobe_with_zone(gap, 0.05)
}

/// [`lobe_to_the_crossing`] with zones of the length `length`.
fn lobe_with_zone(gap: f64, length: f64) -> (TracedBranch, CurveDomain) {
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
    let zone = Some(TouchZone {
        length,
        foot: length,
        end: Some(end),
    });
    let curve = TracedBranch::new(pair, start, false).with_touch_zones([zone, zone]);
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    (curve, d)
}

/// The lobe of [`lobe_to_the_crossing`] with the end fixed for its guide ahead not at the crossing, where the guide
/// stops, but half a unit beyond it: no place the guide comes near. The guide did not run into that end, and ends
/// where it stopped, as without it; before, the end was hung on to it as its last node, whatever lay between (between
/// two lofts a piece of 77 across from the point where the guide stopped, 0.37 off one of them).
#[test]
fn a_guide_that_stops_short_of_the_zone_of_the_end_fixed_for_it_ends_where_it_stopped() {
    let (at_crossing, d) = lobe_to_the_crossing(0.0);
    let crossing = Vec3::new(4.0, 0.0, 0.0);
    let hi = d.range.expect("a branch").hi();
    // Beyond the crossing along the way the lobe arrives there, ten times the length of the zone on.
    let arriving = (crossing - at_crossing.eval(hi - 0.1))
        .normalized()
        .expect("a direction");
    let zones = at_crossing.touch_zones();
    let zone = zones[1].expect("a zone ahead");
    let fixed = zone.end.expect("a fixed end");
    let beyond = TouchZone {
        end: Some(GuidePoint {
            position: crossing + arriving * 0.5,
            ..fixed
        }),
        ..zone
    };
    let curve = TracedBranch::new(at_crossing.pair.clone(), at_crossing.seed.point(), false)
        .with_touch_zones([zones[0], Some(beyond)]);
    // The last node of the guide lies at the crossing, within the shortest step of it, not at the point fixed.
    let last = (0..)
        .map(|k| {
            curve
                .guide_chunk(Direction::Ahead, k)
                .expect("a chunk before the guide ends")
        })
        .find(|chunk| chunk.limit().is_some())
        .and_then(|chunk| chunk.nodes().last().copied())
        .expect("the guide ends at the crossing");
    assert!(
        last.position.dist(crossing) < 10.0 * MARCH_MIN_STEP,
        "the guide ends at {:?}",
        last.position
    );
}

/// A circle of radius 0.05 with an end fixed for its guide 0.01 beside its centre, inside a zone that holds the whole
/// circle: the end lies behind the seed, ahead of the guide on the far half and behind it again, so the guide passes
/// the end without having run into it. It goes on and comes back to its seed, as without the end.
#[test]
fn a_guide_that_turns_around_beside_the_end_fixed_for_it_goes_on() {
    const RADIUS: f64 = 0.05;
    const BESIDE: f64 = 0.01;
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let plane = Surface::Plane(Plane::new(frame));
    let cylinder = Surface::Cylinder(Cylinder::new(frame, RADIUS));
    let pair = SurfacePair::new(plane, cylinder, Some(Side::A));
    let start = seed(&pair, Vec3::new(RADIUS, 0.0, 0.0));
    let tangent = TracedBranch::new(pair.clone(), start, false).seed.direction();
    for direction in [Direction::Ahead, Direction::Behind] {
        let behind = tangent * (-direction.sign() * BESIDE);
        let zone = TouchZone {
            length: 1.0,
            foot: 1.0,
            end: Some(GuidePoint {
                position: behind,
                ..start
            }),
        };
        let mut zones = [None, None];
        zones[direction.index()] = Some(zone);
        let curve = TracedBranch::new(pair.clone(), start, false).with_touch_zones(zones);
        let last = (0..)
            .map(|k| curve.guide_chunk(direction, k).expect("a chunk before the guide ends"))
            .find(|chunk| chunk.limit().is_some())
            .expect("the guide comes back to its seed");
        assert_eq!(last.limit(), Some(DomainLimit::Loop), "{direction:?}");
        let end = last.nodes().last().expect("a chunk has a node").position;
        assert!(
            end.coincides(start.position, LINEAR_RESOLUTION),
            "{direction:?}: {end:?}"
        );
    }
}

#[test]
fn a_zone_of_touch_holds_the_parameters_next_to_its_end_and_no_others() {
    let length = 0.5;
    let (curve, d) = lobe_with_zone(0.0, length);
    let range = d.range.expect("a branch");
    let (lo, hi) = (range.lo(), range.hi());
    assert!(curve.in_zone(lo + length / 4.0));
    assert!(curve.in_zone(hi - length / 4.0));
    assert!(!curve.in_zone((lo + hi) / 2.0));
    // A curve without zones has none to hold anything.
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    assert!(!TracedBranch::new(pair, start, false).in_zone(0.0));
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
            curve.deviation_over(d.range.expect("a branch").lo(), d.range.expect("a branch").hi()) <= 1e-5,
            "{gap}: {}",
            curve.deviation_over(d.range.expect("a branch").lo(), d.range.expect("a branch").hi())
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
        curve.deviation_over(d.range.expect("a branch").lo(), d.range.expect("a branch").hi()) <= 1e-5,
        "{}",
        curve.deviation_over(d.range.expect("a branch").lo(), d.range.expect("a branch").hi())
    );
}

#[test]
#[should_panic(expected = "zones of touch belong to an open branch")]
fn a_closed_branch_has_no_zones_of_touch() {
    let (cup, tool) = crossed();
    let pair = SurfacePair::new(cup, tool, Some(Side::A));
    let start = seed(&pair, crossed_start());
    let zone = TouchZone {
        length: 1.0,
        foot: 1.0,
        end: None,
    };
    let _ = TracedBranch::new(pair, start, true).with_touch_zones([Some(zone), None]);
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
    let line = TracedBranch::new(pair, start, false);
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
    let line = TracedBranch::new(pair, start, false);
    let plane = |t: f64| uv_on(&line, Side::B, t);
    let (t0, t1) = (-0.6, 0.0);
    let (a, b) = (plane(t0), plane(t1));
    for k in 0..=60 {
        let t = t0 + (t1 - t0) * f64::from(k) / 60.0;
        let straight = a + (b - a) * ((t - t0) / (t1 - t0));
        let off = (plane(t) - straight).length();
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
    let line = TracedBranch::new(pair, start, false);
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
    let curve = TracedBranch::new(pair, start, true);
    let p = curve.period().expect("closed");
    assert!(
        (p - TAU * 3.0).abs() < ARC_DEVIATION * p,
        "the circle of radius 3, got {p}"
    );
    let [a, _] = curve
        .curves(0.0, p, [DomainLimit::EndOfData; 2])
        .expect("regular")
        .pcurves;
    let pcurve = PCurve::Nurbs2(Arc::new(a));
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
        assert!(pcurve.eval_on(curve.pair.surface(Side::A), t).dist(curve.eval(t)) <= 2.0 * FIT_ACCURACY);
        let b = pcurve.bounding_box(t - 0.5, t + 0.5);
        assert!(b.contains(pcurve.eval(t)));
    }
    let shifted = pcurve.shifted(Vec2::new(-TAU, 0.0));
    assert!((shifted.eval(2.0) - pcurve.eval(2.0) - Vec2::new(-TAU, 0.0)).length() < 1e-12);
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
    let result = std::panic::catch_unwind(|| TracedBranch::new(pair, off, false));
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
    let curve = TracedBranch::new(pair, start, true);
    let chunk = curve.guide_chunk(Direction::Ahead, 0).expect("a first chunk");
    let (n0, n1) = (chunk.nodes()[0], chunk.nodes()[1]);
    let interpolate = |s: f64| {
        let [j, ..] = polynomial(&piece_polynomial(&n0, &n1), s, 0);
        GuidePoint {
            position: j.xyz,
            uv_a: j.a,
            uv_b: j.b,
        }
    };
    assert_eq!(interpolate(0.0), n0.point());
    assert!(interpolate(1.0).position.dist(n1.position) < 1e-12);
    let points = n0.uv_piece(&n1, Side::B);
    assert_eq!(points[0], n0.uv_b);
    assert!((points[points.len() - 1] - n1.uv_b).length() < 1e-12);
    let hull = pm_numerics::Box2::from_points(points);
    for i in 0..=16 {
        let s = i as f64 / 16.0;
        let p = interpolate(s);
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
    let curve = TracedBranch::new(pair, start, true);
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
    let curve = TracedBranch::new(pair, start, true);
    let period = curve.period().expect("a closed branch");
    assert!((period - TAU * 3.0).abs() < 1e-6, "{period}");
    assert!(curve.deviation_over(0.0, period) <= FIT_ACCURACY);
    for i in 0..=997 {
        let t = period * i as f64 / 997.0;
        let p = curve.eval(t);
        assert!((p.length() - 3.0).abs() < 1e-9 && p.z.abs() < 1e-12, "at {t}: {p:?}");
        let on_plane = uv_on(&curve, Side::A, t);
        assert!((on_plane.length() - 3.0).abs() < 1e-9, "at {t}: {on_plane:?}");
        let on_sphere = uv_on(&curve, Side::B, t);
        assert!(
            curve.pair.surface(Side::B).eval(on_sphere.x, on_sphere.y).dist(p) < 1e-9,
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
    let curve = TracedBranch::new(pair, start, false);
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::ModelExtent), Some(DomainLimit::ModelExtent))
    );
    let deviation = curve.deviation_over(-100.0, 100.0);
    assert!(deviation <= FIT_ACCURACY, "{deviation}");
    // The curve on the plane and the cone by their distances, and both curves in the parameter planes at its points.
    for t in [0.0, 1.0, -1.0, 100.0, -100.0, 1e4, -1e4, 2e5, -2e5] {
        let p = curve.eval(t);
        assert!((p.x - offset).abs() <= FIT_ACCURACY, "on the plane at {t}: {p:?}");
        let (on_cone, _) = cone.signed_distance(p);
        assert!(on_cone.abs() <= FIT_ACCURACY, "on the cone at {t}: {on_cone}");
        for side in [Side::A, Side::B] {
            let uv = uv_on(&curve, side, t);
            let at = curve.pair.surface(side).eval(uv.x, uv.y).dist(p);
            assert!(at <= 2.0 * FIT_ACCURACY, "{side:?} at {t}: {at}");
        }
    }
}

/// The plane z = 0 over [0, 100]² as a NURBS surface, x = 100 u and y = 100 v, cubic in u with the inner knots
/// `inner` (increasing, inside (0, 1)), linear in v. The control points in u lie at the Greville abscissae, where a
/// spline of degree 3 reproduces the linear x exactly.
fn plane_with_knots_in_u(inner: &[f64]) -> Surface {
    let u_knots: Vec<f64> = [0.0; 4]
        .into_iter()
        .chain(inner.iter().copied())
        .chain([1.0; 4])
        .collect();
    let mut points = Vec::new();
    for i in 0..u_knots.len() - 4 {
        let greville = (u_knots[i + 1] + u_knots[i + 2] + u_knots[i + 3]) / 3.0;
        for j in 0..2 {
            points.push(Vec3::new(100.0 * greville, 100.0 * j as f64, 0.0));
        }
    }
    let u = Arc::new(KnotVector::new(3, u_knots, false).expect("valid knots"));
    let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(u, v, points, Vec::new()).expect("a regular plane"),
    ))
}

/// [`plane_with_knots_in_u`] with four narrow spans of 0.01 at the start and one wide span after them: the step width
/// of a guide along x grows from 0.5 to 48 where it enters the wide span.
fn narrow_then_wide_plane() -> Surface {
    plane_with_knots_in_u(&[0.01, 0.02, 0.03, 0.04])
}

/// [`plane_with_knots_in_u`] refined geometrically towards u = 1/2 from both sides, as a fit refines towards a place:
/// knots at 1/2 ± 10⁻³ · 10⁻ᵏ for k from 0 to 6, the narrowest spans 10⁻⁹ in u, 10⁻⁷ along x, far below the smallest
/// step of the march.
fn plane_refined_towards_its_middle() -> Surface {
    let reaches = [1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9];
    let inner: Vec<f64> = reaches
        .iter()
        .map(|r| 0.5 - r)
        .chain(reaches.iter().rev().map(|r| 0.5 + r))
        .collect();
    plane_with_knots_in_u(&inner)
}

/// The saddle z = ±x·y over [−1, 1]² as a bilinear NURBS patch, x = 2u − 1 and y = 2v − 1 (`sign` the sign of z):
/// the patch through the four corners reproduces x·y exactly. Two of them, of opposite signs, cross along both axes and
/// touch at the origin, where the branches cross; along the x axis both normal curvatures vanish, but not their change
/// with the direction.
fn saddle(sign: f64) -> Surface {
    let bilinear = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("valid knots"));
    let points = vec![
        Vec3::new(-1.0, -1.0, sign),
        Vec3::new(-1.0, 1.0, -sign),
        Vec3::new(1.0, -1.0, -sign),
        Vec3::new(1.0, 1.0, sign),
    ];
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(Arc::clone(&bilinear), bilinear, points, Vec::new()).expect("a saddle"),
    ))
}

#[test]
fn a_node_beside_a_crossing_has_its_jet_only_where_the_rounding_of_the_normals_leaves_it_determined() {
    // On the x axis at x = d the normals of the two saddles are (0, ∓d, 1) up to length: sin θ ≈ 2d. At d = 0.1 the
    // node is regular and the branch straight. At d = 10⁻⁹ the normals are not parallel within the angular resolution
    // (sin θ ≈ 2 · 10⁻⁹), but their rounding turns the tangent by about 4 · 10⁻⁷, the normal curvatures change by twice
    // that, and the curvature of the branch, divided by sin²θ, by some 10³: no node there.
    let pair = SurfacePair::new(saddle(1.0), saddle(-1.0), None);
    let at = |d: f64| {
        let uv = Vec2::new((d + 1.0) / 2.0, 0.5);
        GuidePoint {
            position: Vec3::new(d, 0.0, 0.0),
            uv_a: uv,
            uv_b: uv,
        }
    };
    let regular = pair.node(at(0.1), 0.0).expect("a regular node");
    assert!(regular.tangent.cross(Vec3::X).length() < 1e-12, "{:?}", regular.tangent);
    assert!(regular.curvature.length() < 1e-12, "{:?}", regular.curvature);
    let beside = at(1e-9);
    let da = pair.surface(Side::A).derivatives(beside.uv_a.x, beside.uv_a.y, 1);
    let db = pair.surface(Side::B).derivatives(beside.uv_b.x, beside.uv_b.y, 1);
    let sine = da
        .normal()
        .expect("regular")
        .cross(db.normal().expect("regular"))
        .length();
    assert!(sine > 100.0 * ANGULAR_RESOLUTION, "{sine}");
    assert_eq!(pair.node(beside, 0.0), None);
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
    let curve = TracedBranch::new(pair, start, false);
    let d = curve.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::ModelExtent), Some(DomainLimit::ModelExtent)),
        "{d:?}"
    );
}

/// The line y = 50 where a wall cuts [`plane_refined_towards_its_middle`], seeded at x = 50, z = 0, in its narrowest
/// span.
fn line_across_the_refined_middle() -> TracedBranch {
    let wall = Frame::new(Vec3::new(0.0, 50.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        plane_refined_towards_its_middle(),
        Surface::Plane(Plane::new(wall)),
        None,
    );
    let near = Vec3::new(50.0, 50.0, 0.0);
    let on_wall = pair
        .surface(Side::B)
        .implicit()
        .expect("analytic")
        .uv_of(near, Vec2::ZERO);
    let start = pair
        .correct(near, Vec3::X, Vec2::new(0.5, 0.5), on_wall)
        .expect("the corrector converges on the line");
    TracedBranch::new(pair, start, false)
}

#[test]
fn the_march_sees_a_span_no_narrower_than_the_smallest_steps_across_it() {
    // In the wide spans the march sees the spans of the surface: at x = 10 the span in u reaches from 0 to 0.499, the
    // linear v has one span, both as the surface gives them.
    let branch = line_across_the_refined_middle();
    let pair = &branch.pair;
    let node_at = |x: f64| {
        let position = Vec3::new(x, 50.0, 0.0);
        let point = GuidePoint {
            position,
            uv_a: Vec2::new(x / 100.0, 0.5),
            uv_b: pair
                .surface(Side::B)
                .implicit()
                .expect("analytic")
                .uv_of(position, Vec2::ZERO),
        };
        pair.node(point, 0.0).expect("a regular node")
    };
    let wide = node_at(10.0);
    let spans = pair.surface(Side::A).span_widths(0.1, 0.5);
    assert_eq!(pair.spans_seen(&wide, Side::A), spans);
    // In the narrowest span, 10⁻⁹ in u at u = 1/2, the march sees the change of u over its smallest steps: u moves by
    // 1/100 per unit along x, by 2 · 10⁻⁶ over two steps of 10⁻⁴. The step from there is the smallest step, where
    // the spans of the surface would ask for 5 · 10⁻⁸; v does not change along the line, and its span stays.
    let narrow = node_at(50.0);
    let seen = pair.spans_seen(&narrow, Side::A);
    let least = MARCH_STEPS_PER_SPAN * MARCH_MIN_STEP / 100.0;
    // The rate of u at the node is 1/100 up to the rounding of the control points between the dense knots.
    assert!((seen.x / least - 1.0).abs() < 1e-6, "{seen:?} against {least}");
    assert_eq!(seen.y, pair.surface(Side::A).span_widths(0.5, 0.5).y);
    let h = pair.step_width(&narrow);
    assert!((h / MARCH_MIN_STEP - 1.0).abs() < 1e-6, "{h}");
}

#[test]
fn a_branch_runs_through_spans_below_the_smallest_step_as_through_wide_ones() {
    // The line seeded in the narrowest span of the refined middle runs on both ways to the edge of the model space, as
    // the same line on the plane without the refined knots does: the knots change the parameters, not the shape. Spans
    // of 10⁻⁷ along x stop no step of the smallest width and hold no jump to another sheet.
    let refined = line_across_the_refined_middle();
    let d = refined.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::ModelExtent), Some(DomainLimit::ModelExtent)),
        "{d:?}"
    );
    let wall = Frame::new(Vec3::new(0.0, 50.0, 0.0), Vec3::Y, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(plane_with_knots_in_u(&[]), Surface::Plane(Plane::new(wall)), None);
    let near = Vec3::new(50.0, 50.0, 0.0);
    let on_wall = pair
        .surface(Side::B)
        .implicit()
        .expect("analytic")
        .uv_of(near, Vec2::ZERO);
    let start = pair
        .correct(near, Vec3::X, Vec2::new(0.5, 0.5), on_wall)
        .expect("on the line");
    let plain = TracedBranch::new(pair, start, false).domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!((plain.start, plain.end), (d.start, d.end));
    // In and beyond the refined middle the branch lies on the line, its parameter the length from the seed.
    for t in [-40.0, -0.1, 0.0, 1e-6, 0.1, 40.0] {
        let p = refined.eval(t);
        assert!(p.dist(Vec3::new(p.x, 50.0, 0.0)) < 1e-9, "{p:?} at {t}");
        assert!(((p.x - 50.0).abs() - t.abs()).abs() < 1e-9, "{p:?} at {t}");
    }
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
    let curve = TracedBranch::new(pair, start, true);
    let period = curve.period().expect("a closed branch");
    // Once around the hole: a little longer than its circle, as the loop rises and falls along it by 0.32.
    let circle = TAU * 4.25;
    assert!(period > circle && period < 1.01 * circle, "{period} against {circle}");
    let turns = (uv_on(&curve, Side::B, period) - uv_on(&curve, Side::B, 0.0)).x / TAU;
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
    let curve = TracedBranch::new(pair, start, false);
    let before = curve.deviation_over(-52.7, 0.0);
    assert!(before <= FIT_ACCURACY, "{before}");
    let reach = curve.domain(f64::NEG_INFINITY, 0.0).range.expect("a branch").lo();
    let through = curve.deviation_over(reach, 0.0);
    assert!(
        through > 10.0 * before,
        "up to the crossing at {reach}: {through} against {before}"
    );
}

#[test]
fn a_pair_of_surfaces_that_cut_across_does_not_fold_on_regular_surfaces() {
    // Two planes at right angles: their rates are resolved everywhere, and two parallel ones have no tangent to
    // resolve.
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
    let sweep = SweepSurface::new(
        Curve::Line(Line::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z)),
        Curve::Line(Line::new(Vec3::ZERO, Vec3::Y)),
        Vec3::Z,
        0.0,
        Twist::Rate(0.1),
    );
    let plane = Frame::new(Vec3::new(0.0, 0.0, 0.5), Vec3::Z, Vec3::X).expect("not parallel");
    SurfacePair::new(
        Surface::Plane(Plane::new(plane)),
        Surface::Sweep(Arc::new(sweep)),
        Some(Side::A),
    )
}

/// The branch of [`twisted_side_and_plane`] through (1, 0, 0.5), which runs off from the spine both ways.
fn branch_off_the_twisted_side() -> TracedBranch {
    let pair = twisted_side_and_plane();
    let near = Vec3::new(1.0, 0.0, 0.5);
    let (uv_a, uv_b) = (Vec2::new(1.0, 0.0), Vec2::new(1.5, 0.0));
    let n = pair
        .surface(Side::A)
        .normal(uv_a.x, uv_a.y)
        .cross(pair.surface(Side::B).normal(uv_b.x, uv_b.y));
    let tangent = n.normalized().expect("the surfaces cut across");
    let start = pair.correct(near, tangent, uv_a, uv_b).expect("the seed lies on both");
    TracedBranch::new(pair, start, false)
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
            let uv = uv_on(&curve, side, t);
            let on = curve.pair.surface(side).eval(uv.x, uv.y);
            assert!(on.dist(p) <= 2.0 * FIT_ACCURACY, "{side:?} at {t}: {}", on.dist(p));
        }
    }
}

#[test]
fn a_straight_branch_along_which_the_normal_of_a_twisted_sweep_turns_by_more_than_a_right_angle_is_refined_whole() {
    // The plane y = 0 across the spine cuts the side of `twisted_side_and_plane` along its profile, the line x = 1. The
    // normal of the side along it is −X + 0.1·z·Y: it turns by nearly a half turn from one end to the other, by more
    // than a right angle from z = −20 to z = 10 and beyond. The branch is straight, so the steps of the march are
    // long, and the normals at the nodes of one piece point apart; the branch is not ended at the middle of a piece as
    // if a fold lay between them.
    let sweep = SweepSurface::new(
        Curve::Line(Line::new(Vec3::new(1.0, 0.0, -1.0), Vec3::Z)),
        Curve::Line(Line::new(Vec3::ZERO, Vec3::Y)),
        Vec3::Z,
        0.0,
        Twist::Rate(0.1),
    );
    let frame = Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(frame)),
        Surface::Sweep(Arc::new(sweep)),
        Some(Side::A),
    );
    let near = Vec3::new(1.0, 0.0, -20.0);
    let on_plane = pair
        .surface(Side::A)
        .implicit()
        .expect("analytic")
        .uv_of(near, Vec2::ZERO);
    let start = pair
        .correct(near, Vec3::Z, on_plane, Vec2::new(-19.0, 0.0))
        .expect("the point lies on both surfaces");
    let line = TracedBranch::new(pair, start, false);
    let d = line.domain(f64::NEG_INFINITY, f64::INFINITY);
    let range = d.range.expect("the branch reaches beyond its seed");
    assert!(range.lo() < -100.0 && range.hi() > 100.0, "{d:?}");
    for i in 0..=20 {
        let t = through(-100.0, 100.0, i, 20);
        let p = line.eval(t);
        let off = (p.x - 1.0).abs() + p.y.abs();
        assert!(
            off <= 2.0 * FIT_ACCURACY,
            "at {t} the branch lies {off} off the line: {p:?}"
        );
    }
}

/// The offset by −1.5 of a wall swept along a planar cubic of two spans and twisted on the way: its first derivatives
/// jump across v = 0.5, the knot of the spine.
fn offset_across_a_knot() -> Surface {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points =
        [(-30.0, 0.0), (-25.0, 18.0), (0.0, 42.0), (25.0, 18.0), (30.0, 0.0)].map(|(x, y)| Vec3::new(x, y, 0.0));
    let spine = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points.to_vec(), Vec::new()).expect("regular"),
    ));
    let across = Vec3::Z.cross(spine.derivative(0.0).normalized().expect("a tangent"));
    let profile = Curve::Line(Line::new(spine.eval(0.0) + across * 4.0, Vec3::Z));
    let sweep = SweepSurface::new(profile, spine, Vec3::Z, 0.0, Twist::Rate(0.04));
    Surface::Offset(Arc::new(
        OffsetSurface::on(Surface::Sweep(Arc::new(sweep)), -1.5).expect("a sweep carries an offset"),
    ))
}

#[test]
fn a_branch_across_a_line_where_a_surface_is_not_c2_keeps_its_accuracy_on_both_sides_of_it() {
    // Wherever the branch is seeded, its nodes lie elsewhere beside the knot: the piece across it has the accuracy
    // along the whole of it, not at its middle only.
    let wall = offset_across_a_knot();
    let plane = Surface::Plane(Plane::new(
        Frame::new(Vec3::new(0.0, 0.0, 0.4), Vec3::Z, Vec3::X).expect("not parallel"),
    ));
    let mut divided = 0;
    for k in 0..48 {
        let v = 0.4 + 0.004 * k as f64 + 0.003;
        let pair = SurfacePair::new(wall.clone(), plane.clone(), Some(Side::B));
        let u = {
            // The place on the profile line at the height of the plane.
            let (mut u, rate) = (0.0, 1e-6);
            for _ in 0..40 {
                let f = wall.eval(u, v).z - 0.4;
                let slope = (wall.eval(u + rate, v).z - wall.eval(u - rate, v).z) / (2.0 * rate);
                u -= f / slope;
            }
            u
        };
        let near = wall.eval(u, v);
        let on_plane = plane.implicit().expect("analytic").uv_of(near, Vec2::ZERO);
        let along = wall.normal(u, v).cross(Vec3::Z).normalized().expect("they cross");
        let start = pair
            .correct(near, along, Vec2::new(u, v), on_plane)
            .expect("the point lies on both surfaces");
        let branch = TracedBranch::new(pair, start, false);
        let range = branch.domain(-20.0, 20.0).range.expect("a branch");
        let places = 4000;
        for i in 0..=places {
            let t = through(range.lo(), range.hi(), i, places);
            let uv = uv_on(&branch, Side::A, t);
            let off = wall.eval(uv.x, uv.y).dist(branch.eval(t));
            assert!(
                off <= 2.0 * FIT_ACCURACY,
                "seeded at v = {v}: {off} off the wall at {t}"
            );
        }
        let on_knot = |t: f64| (uv_on(&branch, Side::A, t).y - 0.5).abs() < 1e-12;
        let on_both_sides = [Direction::Ahead, Direction::Behind];
        let mut spans = on_both_sides
            .into_iter()
            .flat_map(|d| branch.spans_from(d, 0, 0).take(6));
        divided += usize::from(spans.any(|p| p.spline.pieces.breaks().iter().any(|&t| on_knot(t))));
    }
    assert!(divided > 0, "some of the pieces across the knot are divided on it");
}

#[test]
fn the_end_where_an_exact_point_fails_is_the_same_however_far_the_curve_was_asked_before() {
    // In one go: the whole reach. Step by step: the reach asked out to ever farther t each way, every answer short of
    // the end, before the whole reach is asked. Both end at the same parameter for the same reason, and the point at
    // the end has the same derivatives within the accuracy of a measurement.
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
    assert_eq!((asked.start, asked.end), (reach.start, reach.end));
    let asked_range = asked.range.expect("the branch reaches beyond its seed");
    assert!(
        pm_numerics::same_parameter(asked_range.lo(), range.lo())
            && pm_numerics::same_parameter(asked_range.hi(), range.hi()),
        "{asked_range:?} against {range:?}"
    );
    for end in [range.lo(), range.hi()] {
        pm_geometry::test_support::check_same_curve_derivatives(
            &derivatives_on(&stepwise, end, 2),
            &derivatives_on(&whole, end, 2),
            &format!("at {end}"),
        );
    }
}

/// The relative difference beyond which the data of a branch and its pieces are not the same curve: the data evaluate
/// the same Bézier points by the basis functions of the B-spline instead of Horner's scheme, which rounds differently
/// by some units of the last place of the coordinates.
const DATA_MATCH: f64 = 1e-12;

/// Asserts that the data `data` of `branch` over [t0, t1] are its pieces there: the same points of the curve and of
/// both curves in the parameter planes, on one knot vector of degree 5 with knots of multiplicity 3 inside.
fn assert_data_are_the_pieces(branch: &TracedBranch, data: &BranchCurves, t0: f64, t1: f64) {
    let knots = data.curve.knots();
    assert_eq!(knots.degree(), PIECE_DEGREE);
    for pcurve in &data.pcurves {
        assert!(
            Arc::ptr_eq(pcurve.knots(), knots),
            "one knot vector for all three curves"
        );
    }
    let inner = knots.knots();
    let p = knots.degree();
    if !knots.is_periodic() {
        let distinct = &inner[p + 1..inner.len() - p - 1];
        for group in distinct.chunk_by(|a, b| a == b) {
            assert_eq!(
                group.len(),
                3,
                "a node between two pieces is a knot of multiplicity 3: {group:?}"
            );
        }
    }
    let scale = 1.0 + branch.eval(t0).length().max(branch.eval(t1).length());
    for k in 0..=200 {
        let t = through(t0, t1, k, 200);
        let j = branch.joint(t, 0)[0];
        assert!(
            data.curve.eval(t).dist(j.xyz) <= DATA_MATCH * scale,
            "at {t}: {:?} against {:?}",
            data.curve.eval(t),
            j.xyz
        );
        for (pcurve, uv) in data.pcurves.iter().zip([j.a, j.b]) {
            let on = PCurveEval::eval(pcurve, t);
            assert!(
                (on - uv).length() <= DATA_MATCH * (1.0 + uv.length()),
                "at {t}: {on:?} against {uv:?}"
            );
        }
    }
}

/// The pair of [`crossed`] without a side that enters by its distance.
fn pair_of_crossed() -> SurfacePair {
    let (a, b) = crossed();
    SurfacePair::new(a, b, None)
}

#[test]
fn t_lies_in_the_zone_of_touch_of_a_direction_between_its_ends_within_the_parameter_resolution() {
    // The lobe with zones at both ends: t lies in the zone of a direction from the end of the guide to the node at
    // the border of the zone, both within the parameter resolution (half of it inside the zone, two beyond it not),
    // and only in the zone of its own direction; a branch without zones has none.
    let (curve, _) = lobe_with_zone(0.0, 0.05);
    let ranges = curve.zone_ranges();
    for direction in [Direction::Behind, Direction::Ahead] {
        let (lo, hi) = ranges[direction.index()].expect("a zone each way");
        let other = match direction {
            Direction::Behind => Direction::Ahead,
            Direction::Ahead => Direction::Behind,
        };
        let res = |t: f64| pm_numerics::parameter_resolution_at(t);
        for (t, inside) in [
            ((lo + hi) / 2.0, true),
            (lo, true),
            (hi, true),
            (lo - 0.5 * res(lo), true),
            (hi + 0.5 * res(hi), true),
            (lo - 2.0 * res(lo), false),
            (hi + 2.0 * res(hi), false),
        ] {
            assert_eq!(
                curve.in_touch_zone(direction, t),
                inside,
                "{direction:?} at {t} in [{lo}, {hi}]"
            );
        }
        assert!(
            !curve.in_touch_zone(other, (lo + hi) / 2.0),
            "{direction:?}: the zone of one direction only"
        );
    }
    let plain = open_loop();
    assert!(!plain.in_touch_zone(Direction::Ahead, 0.0) && !plain.in_touch_zone(Direction::Behind, 0.0));
}

/// The open branch of the loop of [`crossed`], the cup entering by its distance.
fn open_loop() -> TracedBranch {
    let (a, b) = crossed();
    TracedBranch::new(
        SurfacePair::new(a, b, Some(Side::A)),
        seed(&pair_of_crossed(), crossed_start()),
        false,
    )
}

#[test]
fn the_data_of_an_open_range_are_its_pieces_bounded_at_its_ends() {
    // An open branch over a range cut inside two pieces: the data begin and end at the range, with the reasons given,
    // and evaluating them beyond is a violated precondition, never a point of a ray (see the next test).
    let branch = open_loop();
    let (t0, t1) = (-17.3, 41.9);
    let limits = [DomainLimit::Singular, DomainLimit::EndOfData];
    let data = branch.curves(t0, t1, limits).expect("regular");
    assert_data_are_the_pieces(&branch, &data, t0, t1);
    let whole = CurveEval::domain(&data.curve, f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(
        (whole.range, whole.start, whole.end),
        (Some(Range::new(t0, t1)), Some(limits[0]), Some(limits[1]))
    );
    for pcurve in &data.pcurves {
        let d = PCurveEval::domain(pcurve, f64::NEG_INFINITY, f64::INFINITY);
        assert_eq!(
            (d.range, d.start, d.end),
            (Some(Range::new(t0, t1)), Some(limits[0]), Some(limits[1]))
        );
    }
}

#[test]
#[should_panic(expected = "beyond an end it is not continued at")]
fn evaluating_the_data_beyond_their_range_is_a_violated_precondition() {
    let data = open_loop()
        .curves(-17.3, 41.9, [DomainLimit::EndOfData; 2])
        .expect("regular");
    let _ = CurveEval::eval(&data.curve, 41.9 + 1e-6);
}

#[test]
fn the_data_of_a_closed_branch_are_periodic_and_wind_with_it() {
    // A sphere centred on the axis of a smaller cylinder: a circle that winds once around the cylinder, closed in
    // space and on the sphere, moving by 2π in u per period on the cylinder; and the loop of `crossed`, closed on both.
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let around = SurfacePair::new(
        Surface::Cylinder(Cylinder::new(frame, 3.0)),
        Surface::Sphere(Sphere::new(frame, 5.0)),
        Some(Side::A),
    );
    let start = seed(&around, Vec3::new(3.0, 0.0, 4.0));
    let (a, b) = crossed();
    let pair = SurfacePair::new(a, b, Some(Side::A));
    for branch in [
        TracedBranch::new(around, start, true),
        TracedBranch::new(pair, seed(&pair_of_crossed(), crossed_start()), true),
    ] {
        let period = branch.period().expect("closed");
        let data = branch
            .curves(0.0, period, [DomainLimit::EndOfData; 2])
            .expect("regular");
        assert_data_are_the_pieces(&branch, &data, 0.0, period);
        assert_eq!(CurveEval::period(&data.curve), Some(period));
        for (pcurve, side) in data.pcurves.iter().zip([Side::A, Side::B]) {
            let winding = uv_on(&branch, side, period) - uv_on(&branch, side, 0.0);
            let shift = PCurveEval::eval(pcurve, 0.7 + period) - PCurveEval::eval(pcurve, 0.7);
            assert!(
                (shift - winding).length() < 1e-9,
                "{side:?}: {shift:?} against {winding:?}"
            );
            let closed = winding.length() < 1e-9;
            assert_eq!(PCurveEval::period(pcurve).is_some(), closed, "{side:?}");
        }
    }
}

#[test]
fn a_part_of_a_piece_within_the_resolution_of_an_end_is_no_piece_of_the_data() {
    // The range ends a rounding beyond a node of the guide: the data end at the node, and the end of the range is that
    // end within the parameter resolution. A range within the resolution as a whole is the piece that holds it.
    let branch = open_loop();
    let node = branch.guide_chunk(Direction::Ahead, 0).expect("a first chunk").nodes()[2].t;
    let beyond = node + 0.5 * pm_numerics::parameter_resolution_at(node);
    let data = branch
        .curves(0.0, beyond, [DomainLimit::EndOfData; 2])
        .expect("regular");
    let range = CurveEval::domain(&data.curve, f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("data");
    assert_eq!((range.lo(), range.hi()), (0.0, node));
    assert_eq!(CurveEval::eval(&data.curve, beyond), CurveEval::eval(&data.curve, node));
    let point = branch.curves(node, node, [DomainLimit::EndOfData; 2]).expect("regular");
    let held = CurveEval::domain(&point.curve, f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("data");
    assert!(
        held.lo() <= node && node <= held.hi() && held.lo() < held.hi(),
        "{held:?}"
    );
}

/// The bytes the data of a branch hold per control point: a point in space and one in each parameter plane.
const DATA_BYTES_PER_POINT: usize = 3 * 8 + 2 * 2 * 8;

/// The largest memory of the data of a branch of 100 mm on a curvature of 0.05 per mm (test D7 of the plan): 64 KB.
const DATA_BUDGET_BYTES: usize = 64 * 1024;

#[test]
fn the_data_of_a_branch_hold_three_control_points_and_three_knots_per_node() {
    // A plane through the axis of a cylinder of radius 20 (κ = 0.05 per mm) at a slant: an ellipse, 100 mm of it as
    // data. Every curve has 3 control points per node of the pieces (3 per piece and 3 at the start), the knots are
    // shared, 3 per node inside, and the data of 100 mm stay below the budget.
    let axis = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let normal = Vec3::new(0.0, 0.2, 1.0).normalized().expect("not zero");
    let slant = Frame::new(Vec3::ZERO, normal, Vec3::X).expect("not parallel");
    let pair = SurfacePair::new(
        Surface::Plane(Plane::new(slant)),
        Surface::Cylinder(Cylinder::new(axis, 20.0)),
        Some(Side::A),
    );
    let start = seed(&pair, Vec3::new(20.0, 0.0, 0.0));
    let branch = TracedBranch::new(pair, start, false);
    let data = branch.curves(0.0, 100.0, [DomainLimit::EndOfData; 2]).expect("regular");
    let knots = data.curve.knots();
    let pieces = knots.intervals().count();
    assert_eq!(data.curve.points().len(), 3 * pieces + 3);
    for pcurve in &data.pcurves {
        assert_eq!(pcurve.points().len(), 3 * pieces + 3);
    }
    assert_eq!(
        knots.knots().len(),
        3 * (pieces - 1) + 2 * PIECE_POINTS,
        "3 per inner node and the ends clamped"
    );
    let bytes = data.curve.points().len() * DATA_BYTES_PER_POINT + knots.knots().len() * 8;
    assert!(bytes < DATA_BUDGET_BYTES, "{bytes} bytes for {pieces} pieces");
}

/// The semi-axes of the spine of [`folded_sweep_and_plane`], an ellipse about the origin in the plane z = 0: 2 along x,
/// 1 along y. Its radius of curvature runs from 0.5 at the ends of the major axis to 4 at those of the minor one, so
/// that a profile reaching 1 inwards crosses the centres of curvature at four places.
const FOLD_SPINE_AXES: (f64, f64) = (2.0, 1.0);

/// The height of the plane of [`folded_sweep_and_plane`]: the profile, rising at half a right angle, reaches it 1
/// inwards of the spine, between the least and the largest radius of curvature of the spine.
const FOLD_PLANE_HEIGHT: f64 = 1.0;

/// The places at which the pieces of the branch of [`folded_sweep_and_plane`] are checked to lie on the sheet of its
/// seed: a few per piece over the dozens of pieces of the branch, so that a piece on the other sheet shows.
const FOLD_SAMPLES: usize = 400;

/// The sweep of a line along an ellipse that folds, and a plane that cuts it beside its folds. The profile is the line
/// through the end (2, 0, 0) of the major axis rising inwards at half a right angle; swept without a twist, it lies at
/// v in the plane of the normal N and the binormal z of the spine, and S_v = |P′|·(1 − κ(v)·x)·T with x the reach of
/// the point along N: the sweep folds where the profile crosses the centre of curvature of the spine, x = ρ(v). The
/// plane z = 1 cuts it along the line u = √2 of the profile, x = 1: on one sheet where ρ(v) > 1, about the ends of the
/// minor axis, on the other about the ends of the major axis, and it crosses the folds at sin² v = (2^(2/3) − 1) / 3,
/// where the curve in space has a cusp and runs back beside itself on the other sheet. The plane is a.
fn folded_sweep_and_plane() -> SurfacePair {
    let (a, b) = FOLD_SPINE_AXES;
    let spine = Curve::Ellipse(Ellipse::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        a,
        b,
    ));
    let rising = Vec3::new(-1.0, 0.0, 1.0).normalized().expect("not zero");
    let profile = Curve::Line(Line::new(Vec3::new(a, 0.0, 0.0), rising));
    let sweep = SweepSurface::new(profile, spine, Vec3::Z, 0.0, Twist::Rate(0.0));
    let plane = Frame::new(Vec3::new(0.0, 0.0, FOLD_PLANE_HEIGHT), Vec3::Z, Vec3::X).expect("not parallel");
    SurfacePair::new(
        Surface::Plane(Plane::new(plane)),
        Surface::Sweep(Arc::new(sweep)),
        Some(Side::A),
    )
}

/// The orientation S_u × S_v of the sweep of `pair` at `uv`, by which its sheets are told apart.
fn orientation_of_the_sweep(pair: &SurfacePair, uv: Vec2) -> Vec3 {
    let d = pair.surface(Side::B).derivatives(uv.x, uv.y, 1);
    d.at(1, 0).cross(d.at(0, 1))
}

#[test]
fn a_branch_towards_the_fold_of_a_sweep_is_refined_on_the_sheet_of_its_nodes_up_to_the_end_of_its_guide() {
    // From (0, 0, 1) over the end of the minor axis, the branch of `folded_sweep_and_plane` runs both ways towards a
    // fold. Near it the cut on the other sheet runs back beside the branch, closer the nearer the fold, and a corrector
    // started from the guide converged there (the tangent reversed); the pieces then ended at the last node before,
    // short of the end of the guide. Held on the sheet at the chord of its nodes, every exact point of a piece lies on
    // the sheet of the nodes, the pieces reach the end of the guide each way, and the data over the whole branch are
    // regular.
    let pair = folded_sweep_and_plane();
    let near = Vec3::new(0.0, 0.0, FOLD_PLANE_HEIGHT);
    let reach = FOLD_PLANE_HEIGHT * std::f64::consts::SQRT_2;
    let start = pair
        .correct(near, Vec3::X, Vec2::ZERO, Vec2::new(reach, FRAC_PI_2))
        .expect("the seed lies on both surfaces");
    let sheet = orientation_of_the_sweep(&pair, start.uv_b);
    let branch = TracedBranch::new(pair, start, false);
    let d = branch.domain(f64::NEG_INFINITY, f64::INFINITY);
    let range = d.range.expect("the branch reaches beyond its seed");
    for (direction, end) in [(Direction::Ahead, range.hi()), (Direction::Behind, range.lo())] {
        let chunks: Vec<&GuideChunk> = (0..).map_while(|k| branch.chunk(direction, k)).collect();
        let last = chunks
            .iter()
            .rev()
            .find_map(|c| c.nodes.last())
            .expect("a guide has nodes");
        for chunk in &chunks {
            for pair_of_nodes in chunk.nodes.windows(2) {
                let piece = if direction == Direction::Ahead {
                    [pair_of_nodes[0], pair_of_nodes[1]]
                } else {
                    [pair_of_nodes[1], pair_of_nodes[0]]
                };
                let middle = (piece[0].t + piece[1].t) / 2.0;
                let exact = branch
                    .exact_on_sheets(&piece, middle)
                    .expect("an exact point between two nodes on one sheet");
                let on = orientation_of_the_sweep(&branch.pair, exact.uv_b);
                assert!(on.dot(sheet) > 0.0, "at {middle} on the other sheet: {:?}", exact.uv_b);
            }
        }
        assert_eq!(end, last.t, "{direction:?}: the pieces reach the end of the guide");
    }
    for i in 0..=FOLD_SAMPLES {
        let t = through(range.lo(), range.hi(), i, FOLD_SAMPLES);
        let on = orientation_of_the_sweep(&branch.pair, uv_on(&branch, Side::B, t));
        assert!(on.dot(sheet) > 0.0, "the pieces at {t} on the other sheet");
    }
    branch
        .curves(range.lo(), range.hi(), [DomainLimit::EndOfData; 2])
        .expect("the data of the whole branch are regular");
}

/// The quintic piece whose curve on a has the u-coordinates `u` (Bézier points) and v = 0.3 + 0.2·s, the curve in space
/// and on b left at the origin: what [`lies_in_domains`] reads of a piece.
fn piece_with_u_on_a(u: [f64; PIECE_POINTS]) -> Coefficients<Joint> {
    std::array::from_fn(|i| Joint {
        xyz: Vec3::ZERO,
        a: Vec2::new(u[i], 0.3 + 0.2 * i as f64 / (PIECE_POINTS - 1) as f64),
        b: Vec2::ZERO,
    })
}

/// The u-coordinates in Bézier form of `depth` · (2s − 1)² + `offset` over s ∈ [0, 1], degree 5: a parabola whose
/// lowest value `offset` lies at s = 1/2, below which its Bézier points reach by `depth`.
fn parabola(depth: f64, offset: f64) -> [f64; PIECE_POINTS] {
    let mut b = [0.0; PIECE_POINTS];
    pm_numerics::power_to_bernstein(&[depth + offset, -4.0 * depth, 4.0 * depth, 0.0, 0.0, 0.0], &mut b);
    b
}

/// The depth of the parabolas of the tests of [`lies_in_domains`]: the Bézier points reach a thousandth below the
/// lowest value, as those of a piece of a few millimetres along a curve that touches an end from within.
const PARABOLA_DEPTH: f64 = 1e-3;

#[test]
fn a_piece_lies_in_the_domains_where_its_curves_do_though_its_points_reach_beyond() {
    // The domain of a: u in [0, 10], v unbounded; of b unbounded. A curve that touches u = 0 from within, its points
    // below it: in the domain (the bound of the curve). The same curve a hundred resolutions lower: beyond. Points all
    // within: at once. The ends at infinity bind nothing.
    let domains = [
        Box2::new(Vec2::new(0.0, f64::NEG_INFINITY), Vec2::new(10.0, f64::INFINITY)),
        Box2::unbounded(),
    ];
    let touching = parabola(PARABOLA_DEPTH, 0.0);
    assert!(
        touching.iter().any(|&u| u < 0.0),
        "the points reach below: {touching:?}"
    );
    assert!(lies_in_domains(&piece_with_u_on_a(touching), &domains));
    let beyond = parabola(PARABOLA_DEPTH, -100.0 * PARAMETER_RESOLUTION);
    assert!(!lies_in_domains(&piece_with_u_on_a(beyond), &domains));
    let inside = parabola(PARABOLA_DEPTH, 2.0 * PARABOLA_DEPTH);
    assert!(inside.iter().all(|&u| u > 0.0));
    assert!(lies_in_domains(&piece_with_u_on_a(inside), &domains));
    // The general case against the special one: the curve sampled densely lies within the resolution of the domain
    // exactly where the bound says so.
    for offset in [-1e-9, -1e-11, 0.0, 1e-11, 1e-9] {
        let u = parabola(PARABOLA_DEPTH, offset);
        let lowest = (0..=4096)
            .map(|k| pm_numerics::bernstein_value_and_slope(&u, f64::from(k) / 4096.0).0)
            .fold(f64::INFINITY, f64::min);
        let within = lowest >= -pm_numerics::parameter_resolution_at(0.0);
        assert_eq!(
            lies_in_domains(&piece_with_u_on_a(u), &domains),
            within,
            "lowest {lowest:e}"
        );
    }
}

#[test]
fn a_piece_not_proven_in_the_domains_is_refined_and_at_the_shortest_step_ends_the_pieces() {
    // Its deviation is not measured: the middle may lie beyond an end, where the surface is not evaluated.
    let long = 4.0 * MARCH_MIN_STEP;
    let short = MARCH_MIN_STEP;
    assert!(matches!(piece_verdict(None, long), PieceVerdict::Refined));
    assert!(matches!(piece_verdict(None, short), PieceVerdict::Ended));
    // As before for a piece in the domains: refined beyond the accuracy, accepted at it or at the shortest step.
    assert!(matches!(
        piece_verdict(Some(2.0 * FIT_ACCURACY), long),
        PieceVerdict::Refined
    ));
    assert!(matches!(piece_verdict(Some(FIT_ACCURACY), long), PieceVerdict::Accepted(d) if d == FIT_ACCURACY));
    assert!(matches!(
        piece_verdict(Some(2.0 * FIT_ACCURACY), short),
        PieceVerdict::Accepted(_)
    ));
}

/// How near the cut of [`a_piece_out_of_the_domain_is_refined_and_the_pieces_end_before_it`] comes to the end of the
/// spine: within the target of the corrector, which converges on the end where a step crosses it.
const GAP_WITHIN_THE_TARGET: f64 = CORRECTOR_TARGET / 10.0;

/// The length of the spine of [`a_piece_out_of_the_domain_is_refined_and_the_pieces_end_before_it`].
const SPINE_LENGTH: f64 = 10.0;

#[test]
fn a_piece_out_of_the_domain_is_refined_and_the_pieces_end_before_it() {
    // The cylinder of radius 2 about the line y = 2, z = 8 as the circle swept along the data of that line over x in
    // [0, 10] (u the angle, v = x), and the plane through (1 + gap + 6α, 0, 0) with the normal (1, −α, α), α = 1/(2√2),
    // which cuts it in v = gap + 1 + cos(u + π/4): it comes within the gap of the end v = 0 of the spine, beyond which
    // the sweep is not evaluated. Tracing from v = 1 runs past the touch both ways. Near it the exact points of the
    // pieces come within the target of the corrector of the end, where its bounds hold them, with a rate out of the
    // domain: a piece next to them reaches beyond the end, is not proven in the domain, is refined, and at the shortest
    // step the pieces end at the node before it, as singular, short of the end of the guide. Every piece the branch
    // keeps lies in the domain.
    let origin = Vec3::new(0.0, 2.0, 8.0);
    let points: [Vec3; PIECE_POINTS] =
        std::array::from_fn(|k| origin + Vec3::X * (SPINE_LENGTH * k as f64 / PIECE_DEGREE as f64));
    let spine = pm_geometry::NurbsCurve::from_c2_quintics(&[0.0, SPINE_LENGTH], &[points], None)
        .expect("regular")
        .bounded([DomainLimit::EndOfData; 2]);
    let axis = Frame::new(origin, Vec3::X, Vec3::Y).expect("not parallel");
    let sweep = Surface::Sweep(Arc::new(SweepSurface::new(
        Curve::Circle(Circle::new(axis, 2.0)),
        Curve::Nurbs(Arc::new(spine)),
        Vec3::Z,
        0.0,
        Twist::Rate(0.0),
    )));
    let alpha = 1.0 / (2.0 * std::f64::consts::SQRT_2);
    let normal = Vec3::new(1.0, -alpha, alpha).normalized().expect("not zero");
    let cut = Frame::new(
        Vec3::new(1.0 + GAP_WITHIN_THE_TARGET + 6.0 * alpha, 0.0, 0.0),
        normal,
        Vec3::Y,
    )
    .expect("not parallel");
    let pair = SurfacePair::new(sweep, Surface::Plane(Plane::new(cut)), Some(Side::B));
    // At u = π/4 the cut lies at v = 1 + gap.
    let near = origin + Vec3::new(1.0, sqrt(2.0), sqrt(2.0));
    let seed = pair
        .correct(near, Vec3::X, Vec2::new(PI / 4.0, 1.0), Vec2::ZERO)
        .expect("the seed lies on both surfaces");
    let branch = TracedBranch::new(pair, seed, false);
    let d = branch.domain(f64::NEG_INFINITY, f64::INFINITY);
    let range = d.range.expect("the branch reaches beyond its seed");
    assert_eq!(
        (d.start, d.end),
        (Some(DomainLimit::Singular), Some(DomainLimit::Singular))
    );
    let domains = [&branch.pair.a, &branch.pair.b].map(|s| s.held_at_ends(Box2::unbounded()));
    for direction in [Direction::Ahead, Direction::Behind] {
        // The guide runs on past the touch, the pieces end before it.
        let last = (0..)
            .map_while(|k| branch.chunk(direction, k))
            .last()
            .and_then(|c| c.nodes().last())
            .expect("a guide has nodes");
        let short = match direction {
            Direction::Ahead => range.hi() < last.t,
            Direction::Behind => range.lo() > last.t,
        };
        assert!(
            short,
            "{direction:?}: the pieces end before the guide, got {range:?} and {}",
            last.t
        );
    }
    for piece in branch.pieces(range.lo(), range.hi()) {
        for points in &piece.spline.points {
            assert!(
                lies_in_domains(points, &domains),
                "a piece of the branch out of the domain"
            );
        }
    }
}

/// Where the part of [`a_part_of_a_closed_branch_is_open_data_bounded_at_its_ends_across_the_seam`] starts, in periods
/// from the seed: inside the loop, so that the part runs across its seam.
const PART_START: f64 = 0.3;

/// How far the winding of a part of a loop once around may come back from 2π: the rounding of its control points.
const WINDING_MATCH: f64 = 1e-9;

/// How far beyond the end of a part of a loop it is evaluated, far beyond the parameter resolution.
const BEYOND_THE_PART: f64 = 1e-6;

/// The circle where a sphere of radius 5 centred on the axis of a cylinder of radius 3 meets it, winding once around
/// the cylinder (2π in u per period), as a closed branch.
fn winding_circle() -> TracedBranch {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
    let around = SurfacePair::new(
        Surface::Cylinder(Cylinder::new(frame, 3.0)),
        Surface::Sphere(Sphere::new(frame, 5.0)),
        Some(Side::A),
    );
    let start = seed(&around, Vec3::new(3.0, 0.0, 4.0));
    TracedBranch::new(around, start, true)
}

#[test]
fn a_part_of_a_closed_branch_is_open_data_bounded_at_its_ends_across_the_seam() {
    // A part of a loop once around from a place inside it, as a part from a crossing around to it: open data over the
    // range, bounded at both ends, its ends the range itself, the pieces of the loop across its seam, the curve on the
    // cylinder winding on by 2π there.
    let branch = winding_circle();
    let period = branch.period().expect("closed");
    let (t0, t1) = (PART_START * period, (PART_START + 1.0) * period);
    let data = branch
        .open_curves(t0, t1, [DomainLimit::EndOfData; 2])
        .expect("regular");
    assert!(!data.curve.knots().is_periodic());
    assert_data_are_the_pieces(&branch, &data, t0, t1);
    for curve in [CurveEval::domain(&data.curve, f64::NEG_INFINITY, f64::INFINITY)]
        .into_iter()
        .chain(
            data.pcurves
                .iter()
                .map(|c| PCurveEval::domain(c, f64::NEG_INFINITY, f64::INFINITY)),
        )
    {
        assert_eq!(curve.range, Some(Range::new(t0, t1)));
        assert_eq!(
            (curve.start, curve.end),
            (Some(DomainLimit::EndOfData), Some(DomainLimit::EndOfData))
        );
    }
    let on_cylinder = &data.pcurves[0];
    let turn = PCurveEval::eval(on_cylinder, t1) - PCurveEval::eval(on_cylinder, t0);
    assert!((turn.x.abs() - TAU).abs() < WINDING_MATCH, "once around: {turn:?}");
}

#[test]
#[should_panic(expected = "beyond an end it is not continued at")]
fn evaluating_a_part_of_a_closed_branch_beyond_its_range_is_a_violated_precondition() {
    let branch = winding_circle();
    let period = branch.period().expect("closed");
    let (t0, t1) = (PART_START * period, (PART_START + 1.0) * period);
    let data = branch
        .open_curves(t0, t1, [DomainLimit::EndOfData; 2])
        .expect("regular");
    let _ = CurveEval::eval(&data.curve, t1 + BEYOND_THE_PART);
}

#[test]
fn a_branch_that_passes_a_pole_of_a_sphere_closely_runs_on_in_its_parameter_plane_from_node_to_node() {
    // A sphere of radius 30 and a cylinder of radius 16 whose axis passes 6.7 from its centre meet in a loop that comes
    // within 1.5 of the north pole, where u of the sphere turns by about a quarter turn per step: the prediction of a
    // step there and the end the corrector finds may lie a period away from the node. Followed from this place, a
    // guide that kept such an end would hold pieces between nodes a period apart, which meet no accuracy.
    use crate::{BranchEnds, BranchGuess, SearchRegion};
    use pm_numerics::Box3;
    let v = Vec3::new;
    let sphere = Surface::Sphere(Sphere::new(
        Frame::from_axes(v(-20.0, -10.0, -20.0), Vec3::X, Vec3::Y, Vec3::Z),
        30.0,
    ));
    let third = 1.0 / 3.0;
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::from_axes(
            v(-15.333333333333334, -0.666666666666667, -20.333333333333332),
            v(2.0 * third, third, 2.0 * third),
            v(-2.0 * third, 2.0 * third, third),
            v(-third, -2.0 * third, 2.0 * third),
        ),
        16.0,
    ));
    let region = SearchRegion {
        uv_a: Box2::new(
            Vec2::new(3.3110477351427567, -FRAC_PI_2),
            Vec2::new(9.594233042322344, FRAC_PI_2),
        ),
        uv_b: Box2::new(
            Vec2::new(-3.0867418342401156, 23.772440273961003),
            Vec2::new(3.1964434729394706, 64.00001),
        ),
        space: Box3::new(
            v(-50.00001, -40.00001, -16.410745697358212),
            v(-8.17252542600732, -4.589254302641788, 10.00001),
        ),
    };
    let guess = BranchGuess {
        point: v(-36.80750648003079, -31.384422591548788, -7.342425336945673),
        along: v(-0.7068966837323398, 0.6769519184634483, 0.20501994687560768),
        uv_a: Vec2::new(4.046261890809677, 0.4355610731437414),
        uv_b: Vec2::new(3.256349729848684, 36.29716699641233),
    };
    let found = sphere
        .branch_near(&cylinder, &region, &guess, &[], LINEAR_RESOLUTION)
        .expect("a transversal cut")
        .expect("the loop through the guess");
    let branch = &found.branch;
    assert_eq!(branch.ends, BranchEnds::Closed);
    assert!(
        branch.deviation <= LINEAR_RESOLUTION,
        "the curves of the branch hold to {}",
        branch.deviation
    );
    // The curve on the sphere takes the points of the curve in space all around, also beside the pole.
    const SAMPLES: usize = 400;
    for i in 0..=SAMPLES {
        let t = through(branch.t0, branch.t1, i, SAMPLES);
        let uv = PCurveEval::eval(&branch.pcurve_a, t);
        let off = sphere.eval(uv.x, uv.y).dist(CurveEval::eval(&branch.curve, t));
        assert!(off <= 2.0 * FIT_ACCURACY, "at {t}: {off}");
    }
}

#[test]
fn a_loop_that_returns_to_its_seed_beside_a_pole_closes_once_around() {
    // A ball about the origin and a column along z whose side passes beside the axis of the ball: its upper loop on
    // the ball runs beside the pole, where u of the ball turns fast, and the seed lies there. The step that returns to
    // the seed moves u by more than half a span, as every step near the pole may, and is judged as one. With half a
    // span for the return, these loops closed only after 4 and 10 laps.
    for (radius, width, gap) in [(60.0, 15.0, 0.8), (40.0, 10.0, 0.5)] {
        let ball = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel");
        let column = Frame::new(Vec3::new(width + gap, 0.0, 0.0), Vec3::Z, Vec3::X).expect("not parallel");
        let pair = SurfacePair::new(
            Surface::Sphere(Sphere::new(ball, radius)),
            Surface::Cylinder(Cylinder::new(column, width)),
            Some(Side::A),
        );
        let start = seed(&pair, Vec3::new(gap, 0.0, sqrt(radius * radius - gap * gap)));
        let curve = TracedBranch::new(pair, start, true);
        let period = curve.period().expect("a closed branch");
        let turns = (uv_on(&curve, Side::B, period) - uv_on(&curve, Side::B, 0.0)).x / TAU;
        assert!(
            (turns.abs() - 1.0).abs() < 1e-9,
            "{radius}: {turns} turns around the column"
        );
        // Once around: longer than the circle of the column, which the loop rises and falls along, and less than twice.
        let circle = TAU * width;
        assert!(
            period > circle && period < 2.0 * circle,
            "{radius}: {period} against {circle}"
        );
    }
}

#[test]
fn an_intersection_whose_data_end_is_continued_though_its_curve_on_one_surface_reaches_on() {
    // The x axis as the meeting of the planes z = 0 and y = 0, data over x in [0, 5] that end there; its curve on the
    // first plane ends with the data, its curve on the second goes on beyond (a curve of a face that covers more than
    // the edge). The data of the branch end, nothing ends for another reason: the continuation is traced on to x = 7.
    use pm_geometry::{Continuation, CurveEval, DomainLimit, Frame, NurbsCurve, NurbsCurve2, PCurve, Plane, Surface};
    let along: [Vec3; 6] = std::array::from_fn(|k| Vec3::new(k as f64, 0.0, 0.0));
    let flat: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(k as f64, 0.0));
    let curve = NurbsCurve::from_c2_quintics(&[0.0, 5.0], &[along], None)
        .expect("regular")
        .bounded([DomainLimit::EndOfData; 2]);
    let ending = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[flat], None)
        .expect("regular")
        .bounded([DomainLimit::EndOfData; 2]);
    let reaching_on = NurbsCurve2::from_c2_quintics(&[0.0, 5.0], &[flat], None).expect("regular");
    let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    let wall = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Y, Vec3::X).expect("a frame")));
    let continuation = crate::IntersectionContinuation::new(
        pm_geometry::Curve::Nurbs(std::sync::Arc::new(curve)),
        [
            (floor, PCurve::Nurbs2(std::sync::Arc::new(ending))),
            (wall, PCurve::Nurbs2(std::sync::Arc::new(reaching_on))),
        ],
    );
    let beyond = continuation.beyond(None, 1, 7.0).expect("traced on beyond the data");
    for x in [5.5, 6.0, 7.0] {
        let p = beyond.curve.eval(x);
        assert!(p.dist(Vec3::new(x, 0.0, 0.0)) < 1e-9, "{x}: {p:?}");
    }
}
