//! The conic cross section that folds against the circle of the same ball: the same contact points and contact curves,
//! the arc tangent to the supports at them with its shoulder at rho, the circle itself where rho is that of the circle;
//! and a conic that does not fold is not supported.

use std::f64::consts::{FRAC_1_SQRT_2, PI};
use std::sync::Arc;

use pm_geometry::test_support::blend_fixtures::seeds;
use pm_geometry::test_support::plane;
use pm_geometry::*;
use pm_numerics::{Vec2, Vec3};

use crate::prelude::*;

/// How close two closed forms of the same point come: rounding.
const CLOSED_FORM: f64 = 1e-9;

fn conic(radius: f64, rho: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::Conic {
        radius: Law::Constant(radius),
        rho: Law::Constant(rho),
    })
}

fn circle(radius: f64) -> Arc<BlendSection> {
    Arc::new(BlendSection::Circular(Law::Constant(radius)))
}

/// The folded blend of `section` between `left` and `right` along `edge` over [t0, t1], both supports with the centre
/// on their negative side.
fn fold(left: &Surface, right: &Surface, section: &Arc<BlendSection>, edge: &Curve, (t0, t1): (f64, f64)) -> Blended {
    let start = BlendStart::Edge(seeds(left, right, edge, t0));
    let blended = Surface::blend(
        &BlendSupport::Surface(left.clone(), NormalSide::Negative),
        &BlendSupport::Surface(right.clone(), NormalSide::Negative),
        section,
        edge,
        t0,
        t1,
        true,
        start,
    )
    .expect("the ball fits");
    assert!(blended.symmetry.is_some(), "a conic on these supports folds");
    blended
}

/// The box edge along x at the height 10 between the front y = 0 and the top z = 10.
fn box_edge() -> (Surface, Surface, Curve) {
    (
        plane(Vec3::ZERO, -Vec3::Y),
        plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z),
        Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X)),
    )
}

/// The rim of a cylinder of radius 5 about z with its top at z = 3.
fn rim_of_a_cylinder() -> (Surface, Surface, Curve) {
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    (mantle, top, rim)
}

/// The point of the blend at (u, v).
fn at(b: &Blended, u: f64, v: f64) -> Vec3 {
    let s = b.on_surface(u, v);
    b.surface.eval(s.x, s.y)
}

/// The contacts, the shoulder and the tangency of the conic against the circle of the same ball, at the parameters `us`.
fn check_against_the_ball(left: &Surface, right: &Surface, edge: &Curve, range: (f64, f64), us: &[f64]) {
    let radius = 2.0;
    let ball = fold(left, right, &circle(radius), edge, range);
    for rho in [0.15, 0.5, 0.7] {
        let arc = fold(left, right, &conic(radius, rho), edge, range);
        assert!(arc.radius().is_none());
        assert_eq!(arc.size(), radius);
        assert!(arc.contacts_tangential() && arc.edges_smooth());
        let (v_left, v_right) = arc.contact_places();
        assert!(
            (v_left + v_right).abs() < CLOSED_FORM,
            "the contact places are symmetric"
        );
        let (lo, hi) = arc.section_range();
        assert!(lo < v_left && v_right < hi);
        for &u in us {
            for side in [SupportSide::Left, SupportSide::Right] {
                let contact = arc.folded_contact_at(side, u);
                assert!(
                    contact.dist(ball.folded_contact_at(side, u)) < CLOSED_FORM,
                    "{rho} {u}: the feet of the ball"
                );
                let v = if side == SupportSide::Left { v_left } else { v_right };
                assert!(
                    at(&arc, u, v).dist(contact) < CLOSED_FORM,
                    "{rho} {u}: the arc ends at the contact"
                );
                // Tangent to the support: the normal of the blend is that of the support, towards the centre or away.
                let support = if side == SupportSide::Left { left } else { right };
                let s = arc.on_surface(u, v);
                let n = arc.surface.normal(s.x, s.y);
                let uv = support.uv_of(contact, Vec2::ZERO).expect("on the support");
                let m = support.normal(uv.x, uv.y);
                assert!(
                    n.cross(m).length() < 1e-9,
                    "{rho} {u}: tangent to the support, {n:?} {m:?}"
                );
            }
            // The shoulder at rho from the middle of the contact points towards the apex, where the tangents meet.
            let centre = arc.folded_centre_at(u);
            let (l, r) = (
                arc.folded_contact_at(SupportSide::Left, u),
                arc.folded_contact_at(SupportSide::Right, u),
            );
            let cos_two = (l - centre).dot(r - centre) / (radius * radius);
            let apex = centre + (l + r - centre * 2.0) * (1.0 / (1.0 + cos_two));
            let middle = (l + r) * 0.5;
            let shoulder = middle + (apex - middle) * rho;
            assert!(at(&arc, u, 0.0).dist(shoulder) < CLOSED_FORM, "{rho} {u}: the shoulder");
            // The place of a point of the blend is the place it came from.
            let p = at(&arc, u, 0.3 * v_right);
            let place = arc.place(p, u);
            assert!(
                (place.x - u).abs() < 1e-7 && (place.y - 0.3 * v_right).abs() < 1e-7,
                "{rho} {u}: {place:?}"
            );
            // Beyond the arc towards the edge, before it towards the centre.
            let towards_edge = (shoulder - centre).normalized().expect("apart");
            assert!(arc.beyond_section(shoulder + towards_edge * 0.1, u, centre, l) > 0.0);
            assert!(arc.beyond_section(shoulder - towards_edge * 0.1, u, centre, l) < 0.0);
        }
    }
}

#[test]
fn a_conic_along_the_edge_of_a_box_is_the_extrusion_of_its_arc() {
    let (front, top, edge) = box_edge();
    check_against_the_ball(&front, &top, &edge, (0.0, 5.0), &[0.0, 1.3, 5.0, -2.0]);
    let arc = fold(&front, &top, &conic(2.0, 0.5), &edge, (0.0, 5.0));
    assert!(matches!(arc.surface, Surface::Extrusion(_)), "{:?}", arc.surface);
}

#[test]
fn a_conic_about_the_rim_of_a_cylinder_is_the_sweep_of_its_arc() {
    let (mantle, top, rim) = rim_of_a_cylinder();
    check_against_the_ball(&mantle, &top, &rim, (0.0, 2.0 * PI), &[0.0, 1.0, 3.0, 2.0 * PI]);
    let arc = fold(&mantle, &top, &conic(2.0, 0.5), &rim, (0.0, 2.0 * PI));
    assert!(matches!(arc.surface, Surface::Sweep(_)), "{:?}", arc.surface);
}

#[test]
fn the_conic_of_the_circle_is_the_circle() {
    // At a right angle the circle of the ball is the conic of the weight cos 45°, rho = w / (1 + w).
    let rho = FRAC_1_SQRT_2 / (1.0 + FRAC_1_SQRT_2);
    let (front, top, edge) = box_edge();
    let ball = fold(&front, &top, &circle(2.0), &edge, (0.0, 5.0));
    let arc = fold(&front, &top, &conic(2.0, rho), &edge, (0.0, 5.0));
    let (v_left, v_right) = arc.contact_places();
    for u in [0.0, 2.0, 4.5] {
        let centre = ball.folded_centre_at(u);
        for k in 0..=8 {
            let v = v_left + (v_right - v_left) * f64::from(k) / 8.0;
            let p = at(&arc, u, v);
            assert!(
                (p.dist(centre) - 2.0).abs() < CLOSED_FORM,
                "{u} {v}: {p:?} off the ball"
            );
        }
    }
}

#[test]
fn a_conic_that_does_not_fold_is_not_supported() {
    let (front, top, edge) = box_edge();
    let start = BlendStart::Edge(seeds(&front, &top, &edge, 0.0));
    let built = BlendSurface::new(
        BlendSupport::Surface(front, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        conic(2.0, 0.5),
        edge,
        0.0,
        5.0,
        start,
    );
    assert!(matches!(built, Err(BlendSurfaceError::Unsupported)));
}
