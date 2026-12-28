//! The band of a conic up to the points where its supports touch, at one end of the Edge or at both.

use pm_numerics::{CORRECTOR_TARGET, FIT_ACCURACY, LINEAR_RESOLUTION, Vec2, Vec3, part_bounds, sqrt};

use super::*;

/// The axes of two tubes in a T, that of the left support first.
const AXES: [Vec3; 2] = [Vec3::Y, Vec3::X];

/// The shares of the way to a touch at which a band is measured: from the solved sections into the row that closes.
const SHARES: [f64; 9] = [0.3, 0.1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8];

/// How a band ends at a touch of its supports, with their parameters in the point.
type Closing = fn([Vec2; 2]) -> RunOutEnd;

/// The band with the cross section `curve` of a ball of radius `ball` outside of two tubes of radius `tube` along the half
/// of their ellipse on the side x, y > 0, between the points at the top and at the bottom where the tubes touch: over
/// the range `(t0, t1)` within [−π/2, π/2], of which each end at ±π/2 is one where they do.
fn between_tubes(
    tube: f64,
    ball: f64,
    curve: &BallCurve,
    (t0, t1): (f64, f64),
    end: Closing,
) -> Result<Blended, BlendSurfaceError> {
    let [left, right] = AXES.map(|axis| {
        let frame = Frame::new(Vec3::ZERO, axis, axis.any_perpendicular()).expect("an axis");
        Surface::Cylinder(Cylinder::new(frame, tube))
    });
    let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
    let edge = Curve::Ellipse(Ellipse::new(plane, tube * sqrt(2.0), tube));
    let touch = |t: f64| (t.abs() == PI / 2.0).then(|| end(seeds(&left, &right, &edge, t)));
    let middle = (t0 + t1) / 2.0;
    let start = BlendStart::RunOuts(BlendRunOuts {
        start: RunOutStart::Grown(middle, seeds(&left, &right, &edge, middle)),
        ends: [touch(t0), touch(t1)],
    });
    let [a, b] = [&left, &right].map(|tube| BlendSupport::Surface(tube.clone(), NormalSide::Positive));
    let section = Arc::new(BlendSection::Ball {
        size: BallSize::Radius(Law::Constant(ball)),
        curve: curve.clone(),
    });
    Surface::blend_opening(&a, &b, &section, &edge, (t0, t1), true, start, None, None)
}

/// The largest gap of the band from its tubes and tilt against them at the springs, the tilt alone and as the length by
/// which it moves the band over its width.
#[derive(Debug, Default)]
struct Worst {
    gap: f64,
    tilt: f64,
    tilted_by: f64,
}

/// [`Worst`] at both springs of `band` between tubes of radius `tube` at u.
fn measured(band: &Blended, tube: f64, u: f64) -> Worst {
    let mut worst = Worst::default();
    let width = band.surface.eval(u, -1.0).dist(band.surface.eval(u, 1.0));
    for (v, axis) in [-1.0, 1.0].into_iter().zip(AXES) {
        let at = band.surface.eval(u, v);
        let away = at - axis * at.dot(axis);
        let out = away * (1.0 / away.length());
        let normal = band.surface.normal(u, v);
        let tilt = normal.dist(out * normal.dot(out).signum());
        worst.gap = worst.gap.max((away.length() - tube).abs());
        worst.tilt = worst.tilt.max(tilt);
        worst.tilted_by = worst.tilted_by.max(tilt * width);
    }
    worst
}

#[test]
fn a_conic_closes_in_the_point_where_its_supports_touch() {
    let half = PI / 2.0;
    let conic = |rho| BallCurve::Conic {
        rho: Law::Constant(rho),
    };
    for (tube, ball, curve, range) in [
        (24.0, 2.0, conic(0.5), (-half, half)),
        (24.0, 2.0, conic(0.2), (0.0, half)),
        (24.0, 2.0, conic(0.8), (-half, half)),
        (24.0, 0.3, conic(0.3), (0.0, half)),
        (7.25, 20.0, conic(0.3), (0.0, half)),
        (7.25, 10.0, conic(0.7), (-half, 0.5)),
    ] {
        let case = format!("tubes of {tube}, ball of {ball}, {curve:?}, {range:?}");
        let band = between_tubes(tube, ball, &curve, range, RunOutEnd::Tangent)
            .unwrap_or_else(|why| panic!("{case}: {why:?}"));
        let (_, strip) = band.fitted().expect("a strip");
        let closing = [0, 1].map(|end| strip.closing_row(end));
        for (k, end) in [range.0, range.1].into_iter().enumerate() {
            assert_eq!(closing[k].is_some(), end.abs() == half, "{case}: {closing:?}");
            if closing[k].is_none() {
                continue;
            }
            let point = Vec3::Z * (-end.signum() * tube);
            for v in [-1.0, 0.0, 1.0] {
                assert!(
                    band.surface.eval(end, v).dist(point) < LINEAR_RESOLUTION,
                    "{case}: not in the point"
                );
            }
            let middle = (range.0 + range.1) / 2.0;
            for share in SHARES {
                let u = end + (middle - end) * share;
                let worst = measured(&band, tube, u);
                assert!(worst.gap < FIT_ACCURACY, "{case} at {share}: {worst:?}");
                assert!(worst.tilted_by < LINEAR_RESOLUTION, "{case} at {share}: {worst:?}");
            }
            // The normal goes on into the point, where it is that of both tubes.
            let normal = band.surface.normal(end, 0.0);
            assert!(normal.cross(Vec3::Z).length() < 1e-3, "{case}: {normal:?}");
        }
    }
}

/// Beside u = 0 the contacts move by the radius r of the tubes per unit of u, and the point in which the tangents at
/// both meet by r − R for the ball R. The point of the section at the share τ of the way to it moves by r − τR: the
/// band folds where τ = r / R lies on the section, whose largest share is ρ.
#[test]
fn a_conic_that_folds_is_refused() {
    let (tube, ball) = (7.25, 20.0);
    let curve = BallCurve::Conic {
        rho: Law::Constant(0.5),
    };
    let refused = between_tubes(tube, ball, &curve, (0.0, PI / 2.0), RunOutEnd::Tangent);
    let Err(BlendSurfaceError::NoSection(stop)) = &refused else {
        panic!("a fold, got {refused:?}")
    };
    let Some(SectionRejection::Interpolation(NurbsError::Singular(at))) = stop.rejection else {
        panic!("no regular net, got {stop:?}")
    };
    // For ρ = 1/2 the section is a parabola, whose share at v is (1 − v²) / 2.
    assert!(at.x.abs() < 1e-3, "at the middle of the edge: {at:?}");
    assert!(((1.0 - at.y * at.y) / 2.0 - tube / ball).abs() < 1e-2, "{at:?}");
}

#[test]
fn a_conic_is_refused_at_an_end_whose_sections_are_modelled() {
    let curve = BallCurve::Conic {
        rho: Law::Constant(0.5),
    };
    let refused = between_tubes(24.0, 2.0, &curve, (0.0, PI / 2.0), RunOutEnd::Modelled);
    assert!(matches!(refused, Err(BlendSurfaceError::Unsupported)));
}

/// The blend of `section` over a part of the oblique rim, along which it folds nowhere.
fn on_the_rim(section: Arc<BlendSection>) -> BlendSurface {
    let (mantle, cut, rim) = oblique_rim();
    let start = BlendStart::Edge(seeds(&mantle, &cut, &rim, 0.0));
    let [mantle, cut] = [mantle, cut].map(|wall| BlendSupport::Surface(wall, NormalSide::Negative));
    BlendSurface::new(mantle, cut, section, rim, 0.0, 2.0, start).expect("the ball fits")
}

/// A straight path over the nodes of `surface` and the middle of its first span, which the band does not depend on.
fn some_centres(surface: &BlendSurface) -> Pieces<Vec3> {
    let mut nodes = super::super::conic_band::nodes_of(surface);
    nodes.insert(1, (nodes[0] + nodes[1]) / 2.0);
    let spans = nodes.len() - 1;
    Pieces::from_bezier(nodes, &vec![std::array::from_fn(|k| Vec3::X * (k as f64)); spans])
}

#[test]
fn the_strip_of_a_conic_is_its_blend_surface() {
    /// Places per direction at which both are compared.
    const PLACES: usize = 9;
    for rho in [0.2, 0.5, 0.8] {
        let surface = on_the_rim(Arc::new(BlendSection::conic(Law::Constant(BALL), Law::Constant(rho))));
        let strip = CurvatureStrip::of_conic(&surface, some_centres(&surface)).unwrap();
        assert_eq!(strip.order, SpringOrder::Normal);
        // The net is divided where the path of the centres is.
        let knots: Vec<f64> = strip.net.u_knots().intervals().map(|(_, u, _)| u).collect();
        let breaks = strip.centres.breaks();
        assert_eq!(knots, breaks[..breaks.len() - 1]);
        let (t0, t1) = surface.range();
        for u in part_bounds(t0, t1, PLACES) {
            for v in part_bounds(-1.0, 1.0, PLACES) {
                let gap = strip.net.eval(u, v).dist(surface.eval(u, v));
                assert!(gap < CORRECTOR_TARGET, "{rho} at {u}, {v}: {gap}");
                let turned = strip.net.normal(u, v).cross(surface.normal(u, v)).length();
                assert!(turned < FIT_ACCURACY, "{rho} at {u}, {v}: {turned}");
            }
        }
        let data = strip.net.domain(strip.net.knot_range());
        assert!(
            SurfaceSide::ALL
                .iter()
                .all(|&side| data.limit(side) == Some(DomainLimit::EndOfData))
        );
    }
}

#[test]
#[should_panic(expected = "a conic section")]
fn an_arc_has_no_strip_of_a_conic() {
    let surface = on_the_rim(Arc::new(BlendSection::circular(Law::Constant(BALL))));
    let _ = CurvatureStrip::of_conic(&surface, some_centres(&surface));
}
