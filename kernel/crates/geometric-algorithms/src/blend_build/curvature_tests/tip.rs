//! A curvature-continuous band up to the points where its supports touch, at one end of the Edge or at both.

use pm_numerics::{CORRECTOR_TARGET, FIT_ACCURACY, LINEAR_RESOLUTION, Vec3, part_bounds, sqrt};

use super::*;

/// The axes of two tubes in a T, that of the left support first.
const AXES: [Vec3; 2] = [Vec3::Y, Vec3::X];

/// The shares of the way to a touch at which a band is measured: from the solved sections into the row that closes.
const SHARES: [f64; 9] = [0.3, 0.1, 1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8];

/// The band with the cross section `curve` of a ball of radius `ball` outside of two tubes of radius `tube` along the half
/// of their ellipse on the side x, y > 0, between the points at the top and at the bottom where the tubes touch: over
/// the range `(t0, t1)` within [−π/2, π/2], of which each end at ±π/2 is one where they do.
fn between_tubes(tube: f64, ball: f64, curve: &BallCurve, (t0, t1): (f64, f64)) -> Result<Blended, BlendSurfaceError> {
    let [left, right] = AXES.map(|axis| {
        let frame = Frame::new(Vec3::ZERO, axis, axis.any_perpendicular()).expect("an axis");
        Surface::Cylinder(Cylinder::new(frame, tube))
    });
    let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
    let edge = Curve::Ellipse(Ellipse::new(plane, tube * sqrt(2.0), tube));
    let touch = |t: f64| (t.abs() == PI / 2.0).then(|| RunOutEnd::Tangent(seeds(&left, &right, &edge, t)));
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

/// The largest gap of the band from its tubes, tilt against them and difference of the curvature across from that of
/// the tubes at the springs, each of the latter two alone and as the length by which it moves the band over its width.
#[derive(Debug, Default)]
struct Worst {
    gap: f64,
    tilt: f64,
    bend: f64,
    tilted_by: f64,
    bent_by: f64,
}

/// [`Worst`] at both springs of `band` between tubes of radius `tube` at u.
fn measured(band: &Blended, tube: f64, u: f64) -> Worst {
    let mut worst = Worst::default();
    let width = band.surface.eval(u, -1.0).dist(band.surface.eval(u, 1.0));
    for (v, axis) in [-1.0, 1.0].into_iter().zip(AXES) {
        let d = band.surface.derivatives(u, v, 2);
        let away = d.at(0, 0) - axis * d.at(0, 0).dot(axis);
        let out = away * (1.0 / away.length());
        let normal = band.surface.normal(u, v);
        let side = normal.dot(out).signum();
        worst.gap = worst.gap.max((away.length() - tube).abs());
        let tilt = normal.dist(out * side);
        let speed = d.at(0, 1).dot(d.at(0, 1));
        let across = d.at(0, 1) * (1.0 / sqrt(speed));
        let wall = -(1.0 - across.dot(axis) * across.dot(axis)) / tube;
        let bend = (d.at(0, 2).dot(normal) / speed * side - wall).abs();
        worst.tilt = worst.tilt.max(tilt);
        worst.bend = worst.bend.max(bend);
        worst.tilted_by = worst.tilted_by.max(tilt * width);
        worst.bent_by = worst.bent_by.max(bend * width * width / 2.0);
    }
    worst
}

#[test]
fn a_section_closes_in_the_point_where_its_supports_touch() {
    let half = PI / 2.0;
    let blended = |shape| BallCurve::Curvature { shape, g3: false };
    let conic = |rho| BallCurve::Conic {
        rho: Law::Constant(rho),
    };
    for (tube, ball, curve, range) in [
        (24.0, 2.0, blended(0.5), (-half, half)),
        (24.0, 2.0, blended(0.2), (0.0, half)),
        (24.0, 2.0, blended(0.8), (-half, 0.5)),
        (24.0, 0.3, blended(0.5), (0.0, half)),
        (7.25, 10.0, blended(0.5), (-half, half)),
        (7.25, 20.0, blended(0.5), (0.0, half)),
        (24.0, 2.0, conic(0.5), (-half, half)),
        (24.0, 0.3, conic(0.3), (0.0, half)),
        (7.25, 10.0, conic(0.7), (-half, 0.5)),
    ] {
        let case = format!("tubes of {tube}, ball of {ball}, {curve:?}, {range:?}");
        let band = between_tubes(tube, ball, &curve, range).unwrap_or_else(|why| panic!("{case}: {why:?}"));
        let (_, strip) = band.fitted().expect("a strip");
        let closing = strip.closing_rows();
        for (k, end) in [range.0, range.1].into_iter().enumerate() {
            assert_eq!(closing[k].is_some(), end.abs() == half, "{case}: {closing:?}");
            let Some(row) = closing[k] else { continue };
            println!("{case}: end {end}, last row {} long", (row.hi() - row.lo()) * tube);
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
                println!("  {share:e} {worst:?}");
                assert!(worst.gap < FIT_ACCURACY, "{case} at {share}: {worst:?}");
                assert!(worst.tilted_by < LINEAR_RESOLUTION, "{case} at {share}: {worst:?}");
                let bends = matches!(curve, BallCurve::Curvature { .. });
                assert!(
                    !bends || worst.bent_by < LINEAR_RESOLUTION,
                    "{case} at {share}: {worst:?}"
                );
            }
            // The normal goes on into the point, where it is that of both tubes.
            let normal = band.surface.normal(end, 0.0);
            assert!(normal.cross(Vec3::Z).length() < 1e-3, "{case}: {normal:?}");
        }
    }
}

/// The blend of `section` over a part of the oblique rim, along which it folds nowhere.
fn on_the_rim(section: Arc<BlendSection>) -> BlendSurface {
    let (mantle, cut, rim) = oblique_rim();
    let start = BlendStart::Edge(seeds(&mantle, &cut, &rim, 0.0));
    let [mantle, cut] = [mantle, cut].map(|wall| BlendSupport::Surface(wall, NormalSide::Negative));
    BlendSurface::new(mantle, cut, section, rim, 0.0, 2.0, start).expect("the ball fits")
}

/// A straight path over the data of `surface`, which the band does not depend on.
fn some_centres(surface: &BlendSurface) -> Pieces<Vec3> {
    let (t0, t1) = surface.range();
    Pieces::from_bezier(vec![t0, t1], &[std::array::from_fn(|k| Vec3::X * (k as f64))])
}

#[test]
fn the_strip_of_a_conic_is_its_blend_surface() {
    /// Places per direction at which both are compared.
    const PLACES: usize = 9;
    for rho in [0.2, 0.5, 0.8] {
        let surface = on_the_rim(Arc::new(BlendSection::conic(Law::Constant(BALL), Law::Constant(rho))));
        let strip = CurvatureStrip::of_conic(&surface, some_centres(&surface)).unwrap();
        assert_eq!(strip.order, SpringOrder::Normal);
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
