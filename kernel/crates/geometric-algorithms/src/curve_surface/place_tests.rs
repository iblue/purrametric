//! A curve over a range of no width is the single place at its parameter: it meets a surface there where that place
//! lies within the tolerance of the surface, as the same curve over a range about the place meets it; otherwise not at
//! all. A curve that lies on the surface over a range no longer than the tolerance is a point there, not a section.
//! The curves are NURBS, which have no closed form against a plane or a NURBS surface, so the general way decides.

use std::sync::Arc;

use pm_geometry::{Curve, KnotVector, NurbsCurve, Plane, Surface};
use pm_numerics::{Box2, LINEAR_RESOLUTION, Vec2, Vec3};

use super::parts_tests::flat_patch;
use super::{Contact, CurveSurfaceIntersection, intersect_surface};
use crate::surface_test_support::frame;

const TOL: f64 = LINEAR_RESOLUTION;

/// The cubic NURBS over [0, 1] that runs straight from `from` to `to` with the speed |to − from|.
fn segment(from: Vec3, to: Vec3) -> Curve {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("knots");
    let points = (0..4).map(|k| from + (to - from) * (k as f64 / 3.0)).collect();
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

/// The segment that rises from (0, 0, −1) to (0, 0, 1) and pierces the plane z = 0 at the parameter 1/2.
fn rising() -> Curve {
    segment(Vec3::new(0.0, 0.0, -1.0), Vec3::new(0.0, 0.0, 1.0))
}

/// The segment along x at y = 0.2 in the plane z = 0, over the unit patch of [`flat_patch`] from x = 0 to x = 1.
fn lying() -> Curve {
    segment(Vec3::new(0.0, 0.2, 0.0), Vec3::new(1.0, 0.2, 0.0))
}

/// The plane z = 0.
fn ground() -> Surface {
    Surface::Plane(Plane::new(frame(Vec3::ZERO, Vec3::Z)))
}

/// The intersection of `curve` over [t0, t1] with `surface` over the unit range, which holds every foot here.
fn meet(curve: &Curve, surface: &Surface, (t0, t1): (f64, f64)) -> CurveSurfaceIntersection {
    let uv = Box2::new(Vec2::ZERO, Vec2::new(1.0, 1.0));
    intersect_surface(curve, surface, t0, t1, uv, TOL).expect("decided")
}

/// The one point of `x`, without a section.
fn single(x: &CurveSurfaceIntersection) -> (f64, Vec3, Contact) {
    assert!(x.sections.is_empty(), "no section: {x:?}");
    match x.points.as_slice() {
        [p] => (p.t, p.position, p.contact),
        _ => panic!("one point: {x:?}"),
    }
}

#[test]
fn a_curve_over_a_range_of_no_width_pierces_where_it_does_over_a_range_about_it() {
    for surface in [ground(), flat_patch((-0.5, -0.5), 3)] {
        let (t, position, contact) = single(&meet(&rising(), &surface, (0.5, 0.5)));
        let (t_about, position_about, contact_about) = single(&meet(&rising(), &surface, (0.4, 0.6)));
        assert_eq!(t, 0.5);
        assert!((t - t_about).abs() < TOL, "{t} against {t_about}");
        assert!(
            position.dist(position_about) < TOL,
            "{position:?} against {position_about:?}"
        );
        assert_eq!(contact, contact_about);
    }
}

#[test]
fn a_curve_over_a_range_of_no_width_away_from_the_surface_meets_it_nowhere() {
    for surface in [ground(), flat_patch((-0.5, -0.5), 3)] {
        let x = meet(&rising(), &surface, (0.25, 0.25));
        assert!(x.points.is_empty() && x.sections.is_empty(), "{x:?}");
    }
}

#[test]
fn a_curve_lying_on_a_surface_over_a_range_of_no_width_is_a_point_there() {
    for surface in [ground(), flat_patch((0.0, 0.0), 3)] {
        let (t, position, _) = single(&meet(&lying(), &surface, (0.5, 0.5)));
        assert_eq!(t, 0.5);
        assert!(position.dist(Vec3::new(0.5, 0.2, 0.0)) < TOL, "{position:?}");
    }
}

#[test]
fn a_curve_lying_on_a_surface_over_less_than_the_tolerance_is_a_point_as_over_no_width() {
    // On a NURBS surface the probes decide the whole range: over half the tolerance the curve lies on the surface, and
    // is a touch within the range, as over no width.
    let surface = flat_patch((0.0, 0.0), 3);
    let (t, position, contact) = single(&meet(&lying(), &surface, (0.5, 0.5 + TOL / 2.0)));
    let (_, at_place, contact_at_place) = single(&meet(&lying(), &surface, (0.5, 0.5)));
    assert!((0.5..=0.5 + TOL / 2.0).contains(&t), "{t}");
    assert!(position.dist(at_place) < TOL, "{position:?} against {at_place:?}");
    assert_eq!(contact, Contact::Tangential);
    assert_eq!(contact_at_place, contact);
}
