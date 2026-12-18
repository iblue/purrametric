//! The procedural chord against the chord that folds, row by row of the folding: the special case gives within the
//! accuracy of the fit what the general case gives, for every side of the supports on which the chord folds.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::{chamfer, seeds};
use pm_geometry::test_support::plane;
use pm_geometry::*;
use pm_numerics::{Box2, LINEAR_RESOLUTION, TARGET_DIVISOR, Vec2, Vec3};

use crate::prelude::*;

/// How close the fit comes to the closed form: its accuracy, doubled for the error between the places of measurement.
const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// How close an exact cross section comes to the closed form: the target of Newton.
const SECTION_MATCH: f64 = LINEAR_RESOLUTION / TARGET_DIVISOR;

/// The surface of a cone of the half angle `angle` about z with the radius `rho` at the height `z`, widening upwards
/// for `angle` > 0 and downwards otherwise.
fn cone(z: f64, rho: f64, angle: f64) -> Surface {
    let axis = if angle > 0.0 { Vec3::Z } else { -Vec3::Z };
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), axis, Vec3::X).expect("a frame");
    Surface::Cone(Cone::new(frame, rho, angle.abs()))
}

fn rim(z: f64, rho: f64) -> Curve {
    Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("a frame"),
        rho,
    ))
}

/// The chord between both supports for every pair of their sides on which it folds, folded and procedural, the two
/// compared: the same centres, contact points and points at the same fraction of the chord, and the normals the same
/// after the reversal of the folded one. Returns the number of pairs compared.
fn compare(
    left: &Surface,
    right: &Surface,
    section: &Arc<BlendSection>,
    edge: &Curve,
    (t0, t1): (f64, f64),
    us: &[f64],
) -> usize {
    let start = BlendStart::Edge(seeds(left, right, edge, t0));
    let mut compared = 0;
    for (l, r) in [
        (NormalSide::Negative, NormalSide::Negative),
        (NormalSide::Negative, NormalSide::Positive),
        (NormalSide::Positive, NormalSide::Negative),
        (NormalSide::Positive, NormalSide::Positive),
    ] {
        let (a, b) = (
            BlendSupport::Surface(left.clone(), l),
            BlendSupport::Surface(right.clone(), r),
        );
        // The procedural surface reports a left support on the wrong side as no cross section, the fold as a bug.
        let Ok(general) = Surface::blend(&a, &b, section, edge, t0, t1, false, start) else {
            continue;
        };
        let folded = Surface::blend(&a, &b, section, edge, t0, t1, true, start).expect("as the general one");
        assert!(folded.symmetry.is_some(), "a chord on these supports folds");
        check_row(&folded, &general, section, us);
        compared += 1;
    }
    compared
}

fn check_row(folded: &Blended, general: &Blended, section: &Arc<BlendSection>, us: &[f64]) {
    let Surface::Blend(procedural) = &general.surface else {
        panic!("a blend surface, got {:?}", general.surface)
    };
    let (t0, t1) = procedural.range();
    let procedural = procedural.extended(
        us.iter().fold(t0, |a, &u| a.min(u)),
        us.iter().fold(t1, |a, &u| a.max(u)),
    );
    assert!(procedural.is_chord());
    assert_eq!(general.contact_places(), (-1.0, 1.0));
    assert_eq!(general.radius(), None);
    assert!((general.size() - folded.size()).abs() < SECTION_MATCH);
    let offsets = section.constant_offsets().expect("constant");
    let (vl, vr) = folded.contact_places();
    for &u in us {
        let c = procedural.section_at(u).expect("a cross section");
        assert!(c.ball.dist(folded.centre_at(u)) < SECTION_MATCH, "the centre at {u}");
        for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
            let want = folded.contact_at(side, u).expect("folded");
            assert!(
                c.contacts[i].position.dist(want) < SECTION_MATCH,
                "the contact point {i} at {u}"
            );
            assert!(
                (c.contacts[i].position.dist(c.ball) - offsets[i]).abs() < SECTION_MATCH,
                "the offset {i} at {u}"
            );
        }
        for k in 0..=4 {
            let fraction = k as f64 / 4.0;
            let (v_f, v_p) = (vl + (vr - vl) * fraction, -1.0 + 2.0 * fraction);
            let f = folded.on_surface(u, v_f);
            let (on_fold, on_fit) = (folded.surface.eval(f.x, f.y), procedural.eval(u, v_p));
            assert!(
                on_fit.dist(on_fold) < FIT_MATCH,
                "the surface at {u}, {fraction}: {on_fit:?} {on_fold:?}"
            );
            let sign = if folded.normal_reversed { -1.0 } else { 1.0 };
            let (n_f, n_p) = (folded.surface.normal(f.x, f.y) * sign, procedural.normal(u, v_p));
            assert!(n_f.dist(n_p) < 1e-5, "the normal at {u}, {fraction}: {n_f:?} {n_p:?}");
        }
    }
}

#[test]
fn the_edge_of_a_box_gives_the_plane_of_the_fold() {
    let (front, top, edge) = pm_geometry::test_support::blend_fixtures::box_parts();
    let us = [0.0, 1.3, 5.0, 7.5, -3.0];
    for section in [chamfer(2.0, 2.0), chamfer(1.0, 3.0), chamfer(3.0, 1.0)] {
        let fit = BlendSurface::new(
            BlendSupport::Surface(front.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            section.clone(),
            edge.clone(),
            0.0,
            5.0,
            BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
        )
        .unwrap();
        let region = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(5.0, 1.0));
        let band = Surface::Blend(Arc::new(fit.clone()));
        for wall in [&front, &top] {
            use crate::surface_crest::{Gap, Other};
            let level = wall.implicit().unwrap();
            fit.clearance_spans(region, level, NormalSide::Negative, -FIT_MATCH)
                .unwrap();
            Gap::new(&band, Other::Distance(level), -1.0)
                .clearance_by_derivatives(region, -FIT_MATCH)
                .unwrap();
        }
        assert_eq!(
            compare(&front, &top, &section, &edge, (0.0, 5.0), &us),
            2,
            "{section:?}"
        );
    }
}

#[test]
fn an_oblique_edge_gives_the_plane_of_the_fold() {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let slope = plane(
        Vec3::new(0.0, 0.0, 10.0),
        Vec3::new(0.0, -1.0, 0.5).normalized().expect("a direction"),
    );
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    for section in [chamfer(2.0, 2.0), chamfer(1.0, 1.5)] {
        assert!(
            compare(&slope, &top, &section, &edge, (0.0, 5.0), &[0.0, 2.5, 5.0]) > 0,
            "{section:?}"
        );
    }
}

#[test]
fn the_rim_of_a_cylinder_gives_the_cone_of_the_fold() {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let us = [0.0, 1.0, 3.0, 2.0 * PI];
    for section in [chamfer(1.5, 1.5), chamfer(0.5, 2.0), chamfer(2.0, 0.5)] {
        let compared = compare(&mantle, &top, &section, &rim(3.0, 5.0), (0.0, 2.0 * PI), &us);
        assert!(compared > 0, "{section:?}");
    }
}

#[test]
fn a_ridge_of_two_cones_gives_the_cylinder_of_the_fold() {
    // Both cones widen away from the edge at the height 0, so that the two contact points of equal offsets lie above
    // each other at the same distance from the axis.
    let (upper, lower) = (cone(0.0, 5.0, -FRAC_PI_4), cone(0.0, 5.0, FRAC_PI_4));
    let compared = compare(
        &upper,
        &lower,
        &chamfer(1.0, 1.0),
        &rim(0.0, 5.0),
        (0.0, 2.0 * PI),
        &[0.0, 2.0],
    );
    assert!(compared > 0);
}

#[test]
fn a_groove_of_two_cones_gives_the_annulus_of_the_fold() {
    // Above the edge at height 0 one cone widens outwards and the other inwards: the contact points of equal offsets
    // lie at one height.
    let (outer, inner) = (cone(0.0, 5.0, FRAC_PI_4), cone(0.0, 5.0, -FRAC_PI_4));
    let compared = compare(
        &outer,
        &inner,
        &chamfer(1.0, 1.0),
        &rim(0.0, 5.0),
        (0.0, 2.0 * PI),
        &[0.0, 2.0],
    );
    assert!(compared > 0);
}

#[test]
fn a_chord_has_a_period_only_along_a_closed_edge_and_ends_at_its_reach() {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let edge = rim(3.0, 5.0);
    let start = BlendStart::Edge(seeds(&mantle, &top, &edge, 0.0));
    let surface = BlendSurface::new(
        BlendSupport::Surface(mantle, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        chamfer(1.0, 2.0),
        edge,
        0.0,
        2.0 * PI,
        start,
    )
    .expect("a chord");
    assert_eq!(surface.periods(), (Some(2.0 * PI), None));
    let wide = Box2::new(Vec2::new(0.0, -100.0), Vec2::new(1.0, 100.0));
    let domain = surface.domain(wide);
    assert_eq!(
        (domain.range.min.y, domain.range.max.y),
        (-CHORD_PLACE_REACH, CHORD_PLACE_REACH)
    );
    assert_eq!(domain.limits[SurfaceSide::VMax.index()], Some(DomainLimit::NoSection));
    assert_eq!(
        surface.domain(Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0))).limits[SurfaceSide::VMax.index()],
        None
    );
    // In v a straight line.
    let (p, q, r) = (surface.eval(0.5, -1.0), surface.eval(0.5, 0.0), surface.eval(0.5, 1.0));
    assert!(((p + r) * 0.5).dist(q) < 1e-12);
    let d = surface.derivatives(0.5, 0.3, 2);
    assert!(d.at(0, 2).length() == 0.0);
    assert!((d.at(0, 1) - (r - p) * 0.5).length() < 1e-9);
}

#[test]
fn a_chord_of_varying_offsets_on_a_curve_or_that_runs_out_is_not_supported() {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 3.0), Vec3::X));
    let start = BlendStart::Edge(seeds(&front, &top, &edge, 0.0));
    let varying = Arc::new(BlendSection::Chamfer(
        Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 }),
        Law::Constant(1.0),
    ));
    let built = BlendSurface::new(
        BlendSupport::Surface(front, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        varying,
        edge,
        0.0,
        5.0,
        start,
    );
    assert!(matches!(built, Err(BlendSurfaceError::Unsupported)));
}

#[test]
fn boxes_cones_and_the_nearest_point_hold_for_a_chord() {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let edge = rim(3.0, 5.0);
    let start = BlendStart::Edge(seeds(&mantle, &top, &edge, 0.0));
    let surface = BlendSurface::new(
        BlendSupport::Surface(mantle, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        chamfer(1.0, 2.0),
        edge,
        0.0,
        2.0 * PI,
        start,
    )
    .expect("a chord");
    let region = Box2::new(Vec2::new(0.3, -1.2), Vec2::new(FRAC_PI_2 + 0.3, 1.5));
    let (bounds, cone, spans) = (
        surface.bounding_box(region),
        surface.normal_cone(region),
        surface.span_boxes(region),
    );
    let derivative = surface.derivative_bounds(region).expect("bounds");
    for i in 0..=8 {
        for j in 0..=8 {
            let u = 0.3 + FRAC_PI_2 * i as f64 / 8.0;
            let v = -1.2 + 2.7 * j as f64 / 8.0;
            let p = surface.eval(u, v);
            assert!(bounds.distance_to(p) < 1e-9, "the box holds {p:?}");
            assert!(spans.iter().any(|b| b.distance_to(p) < 1e-9), "a span box holds {p:?}");
            assert!(
                cone.contains(surface.normal(u, v)),
                "the cone holds the normal at {u}, {v}"
            );
            let d = surface.derivatives(u, v, 1);
            assert!(d.at(1, 0).length() <= derivative.x + 1e-9 && d.at(0, 1).length() <= derivative.y + 1e-9);
            // A point just off the surface has its foot there.
            let off = p + surface.normal(u, v) * 0.01;
            let (uv, distance) = surface.nearest(off, region, 1e-9);
            assert!(distance <= 0.01 + 1e-7, "the nearest of {off:?}: {distance} at {uv:?}");
            let walked = (0..=64)
                .flat_map(|a| {
                    let s = &surface;
                    (0..=64).map(move |b| {
                        s.eval(0.3 + FRAC_PI_2 * a as f64 / 64.0, -1.2 + 2.7 * b as f64 / 64.0)
                            .dist(off)
                    })
                })
                .fold(f64::INFINITY, f64::min);
            assert!(distance <= walked + 1e-7, "{distance} against a walk {walked}");
        }
    }
    // The density is positive on a band that moves forward, and the band of this rim does not fold.
    assert!(surface.area_density(1.0, 0.5) > 0.0);
    assert_eq!(surface.band_folds(0.0, 2.0 * PI), None);
    // Beyond its reach the search stays on the chord.
    let far = surface.eval(1.0, 1.0) + surface.derivatives(1.0, 1.0, 1).at(0, 1) * 100.0;
    let (uv, _) = surface.nearest(far, Box2::new(Vec2::new(0.9, -100.0), Vec2::new(1.1, 100.0)), 1e-9);
    assert_eq!(uv.y, CHORD_PLACE_REACH);
}
