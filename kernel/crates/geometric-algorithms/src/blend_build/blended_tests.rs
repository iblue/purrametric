//! The tests of the blends built on their surfaces: the folded forms against the blend surface, the questions to a
//! blend that need an exact cross section, and the blends of the operation along edges of every kind.

use pm_geometry::SectionStop;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI, TAU};
use std::sync::Arc;

use pm_geometry::*;
use pm_numerics::*;

use crate::RowsBeyond;
use crate::prelude::*;
use pm_geometry::test_support::blend_fixtures::{
    R, box_parts, chamfer, circular, rim_of_a_bore, rim_parts, rod, round_and_hole, section, seeds, support,
};
use pm_geometry::test_support::{CHORD_RANGE_MARGIN, ON_AXIS, plane};

/// [`Blended::beyond_section`] with the centre and the contact point of its cross section.
fn beyond(blended: &Blended, x: Vec3, u: f64) -> f64 {
    let left = blended
        .contact_at(SupportSide::Left, u)
        .expect("a contact point on the left");
    blended.beyond_section(x, u, blended.centre_at(u), left)
}

/// The start of a blend that folds, which it does not use.
const SEEDS: BlendStart = BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]);

/// The general definition every folded blend is tested against: at every u the cross section is a circle of the
/// radius about the centre whose contact points lie on their supports, the centre at distance r from both, and the
/// contact and cross curves of the blend run through them on every surface.
fn check_against_definition(b: &Blended, supports: [&Surface; 2], us: &[f64]) {
    let (vl, vr) = b.contact_places();
    let tol = 1e-12;
    for &u in us {
        let m = b.centre_at(u);
        for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
            let contact = b.contact(side, u, u).expect("folded");
            let p = contact.curve.eval(u);
            assert!(
                (p.dist(m) - b.radius().expect("a circle")).abs() < tol,
                "the contact point lies on the ball"
            );
            let on = contact.on_support.eval(u);
            assert!(supports[i].eval(on.x, on.y).dist(p) < tol, "the curve on the support");
            let s = contact.on_blend.eval(u);
            assert!(b.surface.eval(s.x, s.y).dist(p) < tol, "the curve on the blend");
            let n = supports[i].normal(on.x, on.y);
            assert!(
                n.cross(m - p).length() < tol,
                "the centre lies along the normal of the support"
            );
            let v = if i == 0 { vl } else { vr };
            assert!(
                b.cross_curve(u).eval(v).dist(p) < tol,
                "the cross curve ends at the contact point"
            );
            let c = b.cross(u).eval(v);
            assert!(b.surface.eval(c.x, c.y).dist(p) < tol, "the cross curve on the blend");
        }
        if let Some(spine) = b.spine() {
            assert!(spine.eval(u).dist(m) < tol, "the spine runs through the centre");
        }
        for v in [vl, 0.0, vr] {
            let s = b.on_surface(u, v);
            let place = b.place(b.surface.eval(s.x, s.y), u);
            assert!(
                (place - Vec2::new(u, v)).length() < tol,
                "the place inverts the map onto the surface"
            );
        }
        let s = b.on_surface(u, 0.0);
        let n = b.surface.normal(s.x, s.y) * if b.normal_reversed { -1.0 } else { 1.0 };
        let shoulder = b.surface.eval(s.x, s.y);
        assert!(
            (shoulder - m).normalized().expect("off the centre").dist(n) < tol,
            "the normal leaves the centre"
        );
        for p in [shoulder, shoulder + (shoulder - m) * 2.0] {
            let section = b.section_through(p, u).expect("folded in closed form");
            assert!(
                (section - u).abs() < tol,
                "the cross section through a point of it: {section} for {u}"
            );
        }
    }
}

#[test]
fn the_edge_of_a_box_folds_to_a_cylinder_with_its_axis_at_the_radius_from_both_faces() {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    let b = Surface::blend(
        &support(&front, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(R),
        &edge,
        0.0,
        5.0,
        true,
        SEEDS,
    )
    .expect("folds");
    let Surface::Cylinder(c) = b.surface else {
        panic!("a cylinder, got {:?}", b.surface)
    };
    assert_eq!(c.radius(), R);
    assert!(b.centre_at(3.0).dist(Vec3::new(3.0, R, 10.0 - R)) < 1e-14);
    let (vl, vr) = b.contact_places();
    assert!((vl + FRAC_PI_2 / 2.0).abs() < 1e-14 && (vr - FRAC_PI_2 / 2.0).abs() < 1e-14);
    assert!(!b.normal_reversed);
    check_against_definition(&b, [&front, &top], &[-3.0, 0.0, 2.5, 7.0]);
}

#[test]
fn a_concave_edge_puts_the_ball_into_the_air() {
    let floor = plane(Vec3::ZERO, Vec3::Z);
    let wall = plane(Vec3::ZERO, Vec3::X);
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    let b = Surface::blend(
        &support(&wall, NormalSide::Positive),
        &support(&floor, NormalSide::Positive),
        &section(R),
        &edge,
        0.0,
        5.0,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(b.centre_at(1.0).dist(Vec3::new(R, 1.0, R)) < 1e-14);
    check_against_definition(&b, [&wall, &floor], &[0.0, 1.0, 4.0]);
}

/// The ring between two spheres where they meet, as a spindle unites them: radii 5 about the origin and 4 about
/// 6 along `axis`, each parametrized about `pole`, their circle about `axis`; with the blend of radius 1 there.
fn spindle_ring(axis: Vec3, pole: Vec3) -> (Blended, [Surface; 2]) {
    let (ra, rb, d) = (5.0, 4.0, 6.0);
    let sphere = |centre: Vec3, radius: f64| {
        Surface::Sphere(Sphere::new(
            Frame::new(centre, pole, pole.any_perpendicular()).expect("a frame"),
            radius,
        ))
    };
    let (a, b) = (sphere(Vec3::ZERO, ra), sphere(axis * d, rb));
    // The circle where the spheres meet: at h along the axis, of radius √(ra² − h²).
    let h = (d * d + ra * ra - rb * rb) / (2.0 * d);
    let x = axis.any_perpendicular().normalized().expect("a unit vector");
    let edge = Curve::Circle(Circle::new(
        Frame::from_axes(axis * h, x, axis.cross(x), axis),
        sqrt(ra * ra - h * h),
    ));
    let blended = Surface::blend(
        &support(&b, NormalSide::Positive),
        &support(&a, NormalSide::Positive),
        &section(1.0),
        &edge,
        0.0,
        TAU,
        true,
        SEEDS,
    )
    .expect("folds");
    (blended, [b, a])
}

#[test]
fn the_ring_between_two_spheres_folds_to_a_torus_with_its_contact_curves_on_spheres_about_another_axis() {
    let axis = Vec3::new(0.0, -0.9, 0.3).normalized().expect("a direction");
    let (b, supports) = spindle_ring(axis, Vec3::Z);
    assert!(matches!(b.surface, Surface::Torus(_)), "a torus, got {:?}", b.surface);
    for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
        let contact = b.contact(side, 0.0, TAU).expect("fits");
        assert!(matches!(contact.on_support, PCurve::Nurbs2(_)), "a fit, not an isoline");
        assert!(contact.deviation <= pm_numerics::FIT_ACCURACY, "{}", contact.deviation);
        for k in 0..=64 {
            let u = TAU * f64::from(k) / 64.0 - 1.0;
            let p = contact.curve.eval(u);
            let on = contact.on_support.eval(u);
            assert!(
                supports[i].eval(on.x, on.y).dist(p) <= pm_numerics::FIT_ACCURACY,
                "the curve on the support at {u}"
            );
            let s = contact.on_blend.eval(u);
            assert!(b.surface.eval(s.x, s.y).dist(p) < 1e-12, "the curve on the blend");
        }
    }
}

#[test]
fn the_isoline_on_a_sphere_about_the_axis_of_the_ring_is_its_fit() {
    // The special case against the general one: about the axis of the ring the contact curve is a circle of
    // latitude, exact; the fit through the parameters of its points lies on it within the accuracy of fits.
    let axis = Vec3::new(0.0, -0.9, 0.3).normalized().expect("a direction");
    let (b, supports) = spindle_ring(axis, axis);
    for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
        let contact = b.contact(side, 0.0, TAU).expect("folded");
        assert!(matches!(contact.on_support, PCurve::Line2(_)), "the isoline");
        assert_eq!(contact.deviation, 0.0);
        let Surface::Sphere(sphere) = &supports[i] else {
            unreachable!("the supports are spheres")
        };
        let Curve::Circle(circle) = &contact.curve else {
            unreachable!("a contact curve about an axis is a circle")
        };
        let start = contact.on_support.eval(0.0);
        let winding = sphere.winding_of(circle).expect("the contact circle passes no pole");
        let (fit, error) = supports[i]
            .fit_pcurve(vec![0.0, TAU], Some(Vec2::new(winding, 0.0)), |t| {
                let near = Vec2::new(start.x + winding * t / TAU, start.y);
                supports[i]
                    .uv_of(contact.curve.eval(t), near)
                    .ok_or(SolveError::NotConverged)
            })
            .expect("fits");
        assert!(error <= pm_numerics::FIT_ACCURACY, "{error}");
        for k in 0..=64 {
            let u = TAU * f64::from(k) / 64.0;
            let (a, f) = (contact.on_support.eval(u), fit.eval(u));
            let gap = supports[i].eval(a.x, a.y).dist(supports[i].eval(f.x, f.y));
            assert!(gap <= pm_numerics::FIT_ACCURACY, "{gap} at {u}");
        }
    }
}

#[test]
fn the_rim_of_a_boss_folds_to_a_torus_and_with_its_own_radius_to_a_sphere_with_a_pole() {
    let (radius, height) = (5.0, 3.0);
    let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let b = Surface::blend(
        &support(&mantle, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(R),
        &rim,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    let Surface::Torus(t) = b.surface else {
        panic!("a torus, got {:?}", b.surface)
    };
    assert!((t.major() - (radius - R)).abs() < 1e-14 && t.minor() == R);
    check_against_definition(&b, [&mantle, &top], &[0.0, 1.0, 4.0]);
    // With the radius of the boss the ball touches the top on the axis: its centre lies on the axis, the blend
    // is the sphere about it, and the contact curve on the top is a pole.
    let ball = Surface::blend(
        &support(&mantle, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(radius),
        &rim,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    let Surface::Sphere(sphere) = &ball.surface else {
        panic!("a sphere, got {:?}", ball.surface)
    };
    assert!(sphere.frame().origin().dist(Vec3::new(0.0, 0.0, height - radius)) < 1e-12);
    let Some(Touch::Circle(wall)) = ball.touch(SupportSide::Left) else {
        panic!(
            "the ball touches the mantle in its circle at the centre, got {:?}",
            ball.touch(SupportSide::Left)
        )
    };
    assert!(wall.frame().origin().dist(Vec3::new(0.0, 0.0, height - radius)) < 1e-12 && wall.radius() == radius);
    assert!(wall.frame().z().cross(Vec3::Z).length() < 1e-12, "about the axis");
    let pole = ball
        .touch(SupportSide::Right)
        .and_then(Touch::point)
        .expect("the contact on the top is a pole");
    assert!(pole.dist(Vec3::new(0.0, 0.0, height)) < 1e-12, "{pole:?}");
    // The sphere and the pole stand for a circle of contact whose diameter meets the linear resolution, no wider.
    let with = |r: f64| {
        Surface::blend(
            &support(&mantle, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(r),
            &rim,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
        .expect("folds")
    };
    let narrow = with(radius - 0.9 * ON_AXIS);
    assert!(
        matches!(narrow.surface, Surface::Sphere(_))
            && narrow.touch(SupportSide::Right).and_then(Touch::point).is_some()
    );
    let wide = with(radius - 1.1 * ON_AXIS);
    assert!(
        matches!(wide.surface, Surface::Torus(_)) && wide.touch(SupportSide::Right).and_then(Touch::point).is_none()
    );
    wide.contact(SupportSide::Right, 0.0, 1.0)
        .expect("a circle that small is a contact curve");
    assert!(
        b.touch(SupportSide::Left).and_then(Touch::point).is_none()
            && b.touch(SupportSide::Right).and_then(Touch::point).is_none(),
        "the torus has none"
    );
    let wall = ball.contact(SupportSide::Left, 0.0, 2.0 * PI).expect("exact");
    assert!((wall.curve.eval(1.0).z - (height - radius)).abs() < 1e-12);
}

#[test]
fn a_ball_wider_than_the_boss_crosses_the_axis_at_the_apex_of_its_band() {
    let (radius, height) = (5.0, 3.0);
    let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let blend = |r: f64| {
        Surface::blend(
            &support(&mantle, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(r),
            &rim,
            0.0,
            2.0 * PI,
            true,
            SEEDS,
        )
    };
    let with = |r: f64| blend(r).expect("folds");
    // r = 6: the centre lies 1 beyond the axis, 6 below the top; the circle of the tube meets the axis √35 above
    // the centre, and the contact on the top runs backwards beyond it.
    let lemon = with(6.0);
    assert!(lemon.band_folds(0.0, 1.0).is_some(), "the band folds");
    let apex = lemon.apex().expect("the band crosses the axis once");
    // The contact point on the top runs back all around the axis, the one on the mantle nowhere.
    let throughout = |side| lemon.contact_runs_back_throughout(side, 0.0, 1.0);
    assert!(throughout(apex.side) && !throughout(apex.side.other()));
    assert_eq!(
        apex.side,
        SupportSide::Right,
        "the contact on the top lies beyond the axis"
    );
    let want = Vec3::new(0.0, 0.0, height - 6.0 + sqrt(35.0));
    assert!(apex.position.dist(want) < 1e-12, "{:?}", apex.position);
    let (v_left, v_right) = lemon.contact_places();
    assert!(
        v_left < apex.v && apex.v < v_right,
        "{} in ({v_left}, {v_right})",
        apex.v
    );
    for u in [0.0, 1.0, 4.0] {
        let s = lemon.on_surface(u, apex.v);
        assert!(
            lemon.surface.eval(s.x, s.y).dist(want) < 1e-12,
            "every cross section meets the axis at {u}"
        );
        assert!(
            lemon.surface.is_pole(s, LINEAR_RESOLUTION),
            "the apex is the pole of the lemon at {u}"
        );
    }
    // A band that does not fold has none, nor one that touches the axis in a pole.
    assert_eq!(with(4.0).apex(), None);
    let ball = with(radius);
    assert!(ball.touch(SupportSide::Right).and_then(Touch::point).is_some() && ball.apex().is_none());
    // From the axis on, within which the ball stands on it, the lemon folds; the contact on the top lies as far beyond
    // the axis as the centre.
    for past in [1.1 * ON_AXIS, 10.0 * ON_AXIS, 1.0] {
        let lemon = with(radius + past);
        let apex = lemon.apex().expect("the band crosses the axis once");
        assert!((apex.beyond - past).abs() < 1e-12, "{past}: {}", apex.beyond);
        assert!(lemon.band_folds(0.0, 1.0).is_some());
    }
}

/// The blend of radius `radius` between a cylinder of radius `mantle` up to z = 10 and a cone at 45° above it
/// with its apex at z = 10 + `mantle`: a pencil.
fn pencil(mantle: f64, radius: f64) -> (Blended, [Surface; 2]) {
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        mantle,
    ));
    let tip = Surface::Cone(Cone::new(
        Frame::new(Vec3::new(0.0, 0.0, 10.0), -Vec3::Z, Vec3::X).expect("frame"),
        mantle,
        PI / 4.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 10.0), Vec3::Z, Vec3::X).expect("frame"),
        mantle,
    ));
    let ball = Surface::blend(
        &support(&cylinder, NormalSide::Negative),
        &support(&tip, NormalSide::Negative),
        &section(radius),
        &rim,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    (ball, [cylinder, tip])
}

#[test]
fn a_ball_of_the_radius_of_a_cylinder_under_a_cone_folds_to_a_sphere() {
    let radius = 5.0;
    let (ball, [mantle, tip]) = pencil(radius, radius);
    assert!(matches!(ball.surface, Surface::Sphere(_)), "got {:?}", ball.surface);
    assert_eq!(ball.spine(), None);
    let h = 15.0 - radius * sqrt(2.0);
    assert!(ball.centre_at(1.0).dist(Vec3::new(0.0, 0.0, h)) < 1e-13);
    check_against_definition(&ball, [&mantle, &tip], &[0.0, 2.0]);
}

/// The blend of radius `radius` of the rim of the cylinder of radius 20 about z cut at z = 200 on its axis by a plane
/// whose normal leans `angle` from z towards x: the edge is the ellipse of the cut, with the half axes 20 / cos(angle)
/// and 20, and the ball lies inside the cylinder below the cut.
fn oblique_rim(angle: f64, radius: f64) -> (Result<Blended, BlendSurfaceError>, [Surface; 2], Curve) {
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        20.0,
    ));
    let normal = Vec3::new(sin(angle), 0.0, cos(angle));
    let cut = plane(Vec3::new(0.0, 0.0, 200.0), normal);
    let down = Vec3::new(cos(angle), 0.0, -sin(angle));
    let rim = Curve::Ellipse(Ellipse::new(
        Frame::new(Vec3::new(0.0, 0.0, 200.0), normal, down).expect("frame"),
        20.0 / cos(angle),
        20.0,
    ));
    let blend = Surface::blend(
        &support(&mantle, NormalSide::Negative),
        &support(&cut, NormalSide::Negative),
        &section(radius),
        &rim,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    );
    (blend, [mantle, cut], rim)
}

#[test]
fn a_ball_of_the_radius_of_a_cylinder_under_an_oblique_cut_stands_still_off_their_axes() {
    let angle = PI / 3.0;
    let (blend, [mantle, cut], rim) = oblique_rim(angle, 20.0);
    let ball = blend.expect("the ball stands still");
    // The axis meets the plane 20 below the cut at 200 − 20 / cos 60° = 160; the ball touches the mantle in the
    // circle across the axis there and the cut in the foot of the centre.
    let centre = Vec3::new(0.0, 0.0, 160.0);
    let foot = centre + Vec3::new(sin(angle), 0.0, cos(angle)) * 20.0;
    let Surface::Sphere(sphere) = &ball.surface else {
        panic!("a sphere, got {:?}", ball.surface)
    };
    assert!(sphere.frame().origin().dist(centre) < 1e-9 && sphere.radius() == 20.0);
    let standing = ball.standing_ball().expect("a ball that stands still");
    assert!(standing.centre.dist(centre) < 1e-9 && standing.radius == 20.0);
    let [Touch::Circle(wall), Touch::Point(on_cut)] = standing.touches else {
        panic!(
            "a circle on the mantle and a point on the cut, got {:?}",
            standing.touches
        )
    };
    assert!(wall.frame().origin().dist(centre) < 1e-9 && wall.frame().z().cross(Vec3::Z).length() < 1e-12);
    assert!(on_cut.dist(foot) < 1e-9, "{on_cut:?}");
    assert_eq!(ball.touch(SupportSide::Left), Some(Touch::Circle(wall)));
    assert_eq!(ball.touch(SupportSide::Right), Some(Touch::Point(on_cut)));
    let Some(Symmetry::Rotation(frame)) = ball.symmetry else {
        panic!("turned about its own axis")
    };
    assert!(
        frame.z().cross(foot - centre).length() < 1e-9,
        "the axis runs through the touch in a point"
    );
    let mantle_region = Box2::new(Vec2::new(-10.0, -1000.0), Vec2::new(10.0, 1000.0));
    for u in [0.0, 0.5, 2.0, 4.0, 6.0] {
        assert!(ball.centre_at(u).dist(centre) < 1e-9, "the centre stands still at {u}");
        // The contact with the mantle: where the half plane about the axis at u crosses the circle.
        let p = ball.folded_contact_at(SupportSide::Left, u);
        assert!(
            (p.dist(centre) - 20.0).abs() < 1e-9 && (p.z - 160.0).abs() < 1e-9,
            "on the circle at {u}"
        );
        let q = p - centre;
        let ahead = frame.z().cross(frame.radial(u));
        assert!(
            q.dot(ahead).abs() < 1e-9 && q.dot(frame.radial(u)) > -1e-9,
            "in the half plane at {u}"
        );
        assert!(
            ball.folded_contact_at(SupportSide::Right, u).dist(foot) < 1e-9,
            "the point at {u}"
        );
        // The cross section at u runs from the one to the other.
        let (v_left, v_right) = ball.contact_places_at(u);
        assert!(v_left < 0.0 && 0.0 < v_right, "({v_left}, {v_right}) at {u}");
        assert!(
            ball.cross_curve(u).eval(v_left).dist(p) < 1e-9,
            "the cross curve ends on the mantle at {u}"
        );
        assert!(
            ball.cross_curve(u).eval(v_right).dist(foot) < 1e-9,
            "and at the point at {u}"
        );
        // The edge at u lies in the same half plane, on the ellipse, and its derivative by u is the rate there.
        let e = ball.edge_point(&rim, u);
        let off = e - centre;
        assert!(
            off.dot(ahead).abs() < 1e-9 && off.dot(frame.radial(u)) > 0.0,
            "the edge in the half plane at {u}"
        );
        let on_mantle = sqrt(e.x * e.x + e.y * e.y) - 20.0;
        let on_cut = (e - Vec3::new(0.0, 0.0, 200.0)).dot(Vec3::new(sin(angle), 0.0, cos(angle)));
        assert!(
            on_mantle.abs() < 1e-9 && on_cut.abs() < 1e-9,
            "on the ellipse at {u}: {e:?}"
        );
        let h = 1e-6;
        let rate = (ball.edge_point(&rim, u + h) - ball.edge_point(&rim, u - h)) * (0.5 / h);
        assert!(
            (ball.edge_derivative(&rim, u) - rate).length() < 1e-5,
            "the derivative by u at {u}"
        );
        // Against the definition: the mantle has the centre along its normal at the contact, 20 away.
        let uv = mantle
            .foot(p, Vec2::new(u, 160.0), mantle_region, 1e-12)
            .expect("a foot on the mantle");
        assert!(mantle.eval(uv.x, uv.y).dist(p) < 1e-9);
        assert!(mantle.normal(uv.x, uv.y).cross(centre - p).length() < 1e-9);
    }
    assert!(
        (ball.edge_length(&rim, 0.0, 2.0 * PI).expect("a length") - rim.length(0.0, 2.0 * PI).expect("a length")).abs()
            < 1e-6,
        "the whole turn of the edge"
    );
    // The contact curve on the mantle is fitted, in u, on the sphere and on the mantle.
    let contact = ball
        .contact(SupportSide::Left, 0.0, 2.0 * PI)
        .expect("a fit along the circle");
    assert!(contact.deviation < 1e-6, "{}", contact.deviation);
    for u in [0.3, 1.7, 3.1, 5.9] {
        let p = contact.curve.eval(u);
        assert!(
            p.dist(ball.folded_contact_at(SupportSide::Left, u)) <= contact.tolerance(),
            "at {u}"
        );
        let on = contact.on_support.eval(u);
        assert!(
            mantle.eval(on.x, on.y).dist(p) <= contact.tolerance(),
            "on the mantle at {u}"
        );
        let s = contact.on_blend.eval(u);
        assert!(
            ball.surface.eval(s.x, s.y).dist(p) <= contact.tolerance(),
            "on the sphere at {u}"
        );
    }
    let _ = cut;
}

/// The rim `ellipse` of [`oblique_rim`] fitted as a closed cubic spline over (0, `period`), its point at t that of the
/// ellipse at t · 2π / `period`: a closed edge whose parameter is no angle, as an intersection curve has.
fn refitted_rim(ellipse: &Curve, period: f64) -> Curve {
    let breaks = (0..=64).map(|i| period * f64::from(i) / 64.0).collect();
    let exact = |t: f64| Ok(ellipse.eval(t * TAU / period));
    let (fit, error) = NurbsCurve::fit_closed(breaks, Vec3::ZERO, exact, |_, p: Vec3, q: Vec3| p.dist(q))
        .expect("a smooth closed curve");
    assert!(error < 1e-6, "{error}");
    Curve::Nurbs(Arc::new(fit))
}

#[test]
fn the_period_of_a_closed_rim_is_read_as_a_whole_turn_about_the_axis_of_a_ball_that_stands_still() {
    let angle = PI / 3.0;
    let (turn, [mantle, cut], ellipse) = oblique_rim(angle, 20.0);
    let turn = turn.expect("the ball stands still on the ellipse");
    let period = 37.0;
    let rim = refitted_rim(&ellipse, period);
    let ball = Surface::blend(
        &support(&mantle, NormalSide::Negative),
        &support(&cut, NormalSide::Negative),
        &section(20.0),
        &rim,
        0.0,
        period,
        true,
        SEEDS,
    )
    .expect("the ball stands still on a rim of any period");
    assert!(matches!(ball.surface, Surface::Sphere(_)) && ball.standing_ball().is_some());
    // The special case against the general one: the angle of the ellipse is the parameter of a rim whose period is
    // 2π, and the cross section at t of the rim of the period 37 is that of the ellipse at t · 2π / 37.
    assert_eq!(turn.u_period(), Some(TAU));
    assert!((ball.u_period().expect("closed") - period).abs() < 1e-12);
    assert!(
        !turn.carried_by_symmetry() && !ball.carried_by_symmetry(),
        "the places move with u"
    );
    for u in [0.0, 0.5, 2.0, 4.0, 6.0] {
        let t = u * period / TAU;
        let (left, right) = ball.contact_places_at(t);
        let (own_left, own_right) = turn.contact_places_at(u);
        assert!(
            (left - own_left).abs() < 1e-6 && (right - own_right).abs() < 1e-6,
            "the places at {u}"
        );
        // The cross section ends on the right at the pole, the touch in a point, which has no u of its own.
        for v in [left, 0.0, right / 2.0] {
            let p = ball.cross_curve(t).eval(v);
            assert!(p.dist(turn.cross_curve(u).eval(v)) < 1e-5, "the cross curve at {u}");
            let place = ball.place(p, t);
            assert!(
                (place.x - t).abs() < 1e-9 && (place.y - v).abs() < 1e-9,
                "the place of {p:?} at {u}"
            );
        }
        let p = ball.folded_contact_at(SupportSide::Left, t);
        assert!(
            p.dist(turn.folded_contact_at(SupportSide::Left, u)) < 1e-5,
            "the contact at {u}"
        );
        assert!(
            ball.edge_point(&rim, t).dist(turn.edge_point(&ellipse, u)) < 1e-5,
            "the edge at {u}"
        );
        let h = 1e-6;
        let rate = (ball.edge_point(&rim, t + h) - ball.edge_point(&rim, t - h)) * (0.5 / h);
        assert!(
            (ball.edge_derivative(&rim, t) - rate).length() < 1e-4,
            "the derivative by t at {u}"
        );
        assert!(
            (ball.edge_derivative(&rim, t) * (period / TAU) - turn.edge_derivative(&ellipse, u)).length() < 1e-4,
            "the derivative by the angle at {u}"
        );
    }
    let length = ball.edge_length(&rim, 0.0, period).expect("a length");
    assert!(
        (length - ellipse.length(0.0, TAU).expect("a length")).abs() < 1e-5,
        "the whole turn of the edge"
    );
    // The contact curve on the mantle runs once around the circle over the period.
    let contact = ball
        .contact(SupportSide::Left, 0.0, period)
        .expect("a fit along the circle");
    assert!(contact.deviation < 1e-6, "{}", contact.deviation);
    for u in [0.3, 1.7, 3.1, 5.9] {
        let t = u * period / TAU;
        let p = contact.curve.eval(t);
        assert!(p.dist(turn.folded_contact_at(SupportSide::Left, u)) < 1e-5, "at {u}");
        let on = contact.on_support.eval(t);
        assert!(
            mantle.eval(on.x, on.y).dist(p) <= contact.tolerance(),
            "on the mantle at {u}"
        );
        let s = contact.on_blend.eval(t);
        assert!(
            ball.surface.eval(s.x, s.y).dist(p) <= contact.tolerance(),
            "on the sphere at {u}"
        );
    }
    assert!(
        contact.curve.eval(period).dist(contact.curve.eval(0.0)) < 1e-9,
        "closed after the period"
    );
}

#[test]
fn a_folded_blend_closes_on_itself_about_an_axis_and_its_symmetry_carries_its_cross_sections() {
    let (mantle, top, rim) = rod(5.0);
    let round = Surface::blend(
        &support(&mantle, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(1.0),
        &rim,
        0.0,
        TAU,
        true,
        SEEDS,
    )
    .expect("folds to a torus");
    assert_eq!(round.u_period(), Some(TAU), "about the axis of the rod");
    let (front, top, edge) = box_parts();
    let straight = Surface::blend(
        &support(&front, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(1.0),
        &edge,
        0.0,
        10.0,
        true,
        SEEDS,
    )
    .expect("folds to a cylinder");
    assert_eq!(straight.u_period(), None, "along a line");
    assert!(round.carried_by_symmetry() && straight.carried_by_symmetry());
    let fitted = procedural(
        (&front, NormalSide::Negative),
        (&top, NormalSide::Negative),
        section(1.0),
        &edge,
        (0.0, 10.0),
    );
    assert!(!fitted.carried_by_symmetry(), "a blend surface has no symmetry");
    assert_eq!(fitted.u_period(), None, "nor a period along an open edge");
}

#[test]
fn a_ball_off_the_radius_of_the_cylinder_by_more_than_half_the_resolution_does_not_stand_still() {
    let angle = PI / 3.0;
    let stands = |radius: f64| {
        let (blend, ..) = oblique_rim(angle, radius);
        blend.ok().and_then(|b| b.standing_ball()).is_some()
    };
    assert!(stands(20.0 - 0.9 * ON_AXIS), "the circle of the centres is a point");
    assert!(!stands(20.0 - 1.1 * ON_AXIS));
    assert!(!stands(19.0), "a band whose centres run around an ellipse");
    // At every angle of the cut the ball at the full radius stands still where the axis meets the offset of the cut.
    for degrees in [15.0, 30.0, 45.0, 75.0] {
        let angle = degrees * PI / 180.0;
        let (blend, ..) = oblique_rim(angle, 20.0);
        let ball = blend
            .expect("stands still")
            .standing_ball()
            .expect("a ball that stands still");
        assert!(
            ball.centre.dist(Vec3::new(0.0, 0.0, 200.0 - 20.0 / cos(angle))) < 1e-9,
            "at {degrees}°"
        );
    }
}

/// The tilt of the contact points of [`channel`] from the vertical towards the axis, in rad: enough that the cones
/// through them are no planes, small enough that the cones of a path of 2 at the radius 5 keep a positive radius.
const CHANNEL_TILT: f64 = 0.35;

/// The procedural blend of radius `radius` whose ball runs on the circle of radius `path` about z at z = 0 between
/// two cones about z that touch it above and below, tilted by [`CHANNEL_TILT`] towards the axis, along a quarter of
/// the circle of radius `path` / 2 inside it as its edge: the band runs from the upper cone over the side towards
/// the axis to the lower one, a channel about the circle of the centres.
fn channel(path: f64, radius: f64) -> Blended {
    let (s, c) = (sin(CHANNEL_TILT), cos(CHANNEL_TILT));
    let centre = Vec3::new(path, 0.0, 0.0);
    // The cone through the contact point centre + r · d, perpendicular to d, about z: its radius grows by cot γ per
    // unit along its axis, away from the side of the ball.
    let cone = |up: f64| {
        let contact = centre + Vec3::new(-s, 0.0, up * c) * radius;
        let frame = Frame::new(Vec3::new(0.0, 0.0, contact.z), Vec3::Z * up, Vec3::X).expect("frame");
        let surface = Surface::Cone(Cone::new(frame, contact.x, FRAC_PI_2 - CHANNEL_TILT));
        let uv = surface.uv_of(contact, Vec2::ZERO).expect("a cone has a closed form");
        let side = if surface.normal(uv.x, uv.y).dot(centre - contact) > 0.0 {
            NormalSide::Positive
        } else {
            NormalSide::Negative
        };
        (surface, side, uv)
    };
    let ((upper, upper_side, upper_uv), (lower, lower_side, lower_uv)) = (cone(1.0), cone(-1.0));
    let edge = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        path / 2.0,
    ));
    Surface::blend(
        &support(&upper, upper_side),
        &support(&lower, lower_side),
        &section(radius),
        &edge,
        0.0,
        FRAC_PI_2,
        false,
        BlendStart::Section(0.0, [upper_uv, lower_uv]),
    )
    .expect("the ball fits between the cones")
}

#[test]
fn a_band_folds_where_the_path_of_its_centre_is_curved_more_tightly_than_its_radius_towards_it() {
    // At the side towards the axis, θ = 0, the band moves forward by 1 − r · κ = 1 − r / path: the tipping point
    // is a path as wide as the radius, while both contact curves run forward on their planes either way.
    let radius = 5.0;
    for (path, folds) in [(4.9, true), (5.1, false), (2.0, true), (8.0, false)] {
        let b = channel(path, radius);
        assert!(matches!(b.surface, Surface::Blend(_)), "procedural");
        assert_eq!(b.band_folds(0.0, FRAC_PI_2).is_some(), folds, "path {path}");
        for side in [SupportSide::Left, SupportSide::Right] {
            assert!(!b.contact_runs_back_throughout(side, 0.0, FRAC_PI_2), "path {path}");
        }
    }
    // Folded blends: a cylinder never folds, a torus and a sphere whose band reaches the axis only in a pole
    // neither.
    let (rim, sphere) = (pencil(5.0, 2.0).0, pencil(5.0, 5.0).0);
    assert!(matches!(rim.surface, Surface::Torus(_)) && matches!(sphere.surface, Surface::Sphere(_)));
    assert_eq!(rim.band_folds(0.0, 1.0), None);
    assert_eq!(sphere.band_folds(0.0, 1.0), None);
    let nowhere = |b: &Blended| {
        let mut sides = [SupportSide::Left, SupportSide::Right].into_iter();
        sides.all(|side| !b.contact_runs_back_throughout(side, 0.0, 1.0))
    };
    assert!(nowhere(&rim) && nowhere(&sphere));
    let top = plane(Vec3::ZERO, Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let line = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let cylinder = Surface::blend(
        &support(&front, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(R),
        &line,
        0.0,
        1.0,
        true,
        SEEDS,
    )
    .expect("folds");
    assert_eq!(cylinder.band_folds(0.0, 1.0), None);
    assert!(nowhere(&cylinder));
}

#[test]
fn a_centre_within_the_resolution_of_the_axis_folds_to_the_same_sphere() {
    // The mantle a hundredth of the linear resolution wider or narrower than the ball: the centre lies that far
    // from the axis, on either side, and the blend is the sphere of the exact case, not a torus whose major radius
    // is rounding noise nor a failure beyond the axis.
    let radius = 5.0;
    let (exact, _) = pencil(radius, radius);
    let Surface::Sphere(exact) = exact.surface else {
        panic!("the exact case is a sphere");
    };
    for mantle in [radius + LINEAR_RESOLUTION / 100.0, radius - LINEAR_RESOLUTION / 100.0] {
        let (ball, _) = pencil(mantle, radius);
        let Surface::Sphere(s) = ball.surface else {
            panic!("a sphere for the mantle {mantle}, got {:?}", ball.surface);
        };
        assert!(s.frame().origin().dist(exact.frame().origin()) < LINEAR_RESOLUTION);
        assert_eq!(s.frame().origin().x, 0.0, "the centre lies on the axis");
    }
}

#[test]
fn a_ball_along_the_rim_of_a_bore_beside_a_ring_folds_to_a_torus() {
    // Checked by hand: the ball of radius 2 inside the wall of radius 20 has its centre at radius 18; through the
    // rim of radius 19 in z = 0 it stands at z = -sqrt(2^2 - 1^2).
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame");
    let wall = Surface::Cylinder(Cylinder::new(frame, 20.0));
    let edge = Curve::Circle(Circle::new(frame, 20.0));
    let blended = Surface::blend(
        &support(&wall, NormalSide::Negative),
        &BlendSupport::Curve(Arc::new(rim_of_a_bore())),
        &section(R),
        &edge,
        0.0,
        2.0 * PI,
        true,
        BlendStart::Section(0.0, [Vec2::new(0.0, -1.0), Vec2::ZERO]),
    )
    .expect("folds");
    let Surface::Torus(t) = &blended.surface else {
        panic!("a torus")
    };
    assert!((t.major() - 18.0).abs() < 1e-12);
    assert!((t.minor() - R).abs() < 1e-12);
    let height = -sqrt(R * R - 1.0);
    assert!(
        blended
            .centre_at(0.7)
            .dist(Vec3::new(18.0 * cos(0.7), 18.0 * sin(0.7), height))
            < 1e-12
    );
    let places = blended.start_places(0.7).expect("the places on both supports");
    let on_wall = wall.eval(places[0].x, places[0].y);
    assert!(on_wall.dist(Vec3::new(20.0 * cos(0.7), 20.0 * sin(0.7), height)) < 1e-12);
}

#[test]
fn the_rim_of_a_hole_and_the_foot_of_a_boss_fold_to_tori_around_the_edge() {
    let (radius, height) = (5.0, 3.0);
    let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, height), Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    // The rim of a hole: the material lies outside the cylinder and below the top, the ball in the material.
    let hole = Surface::blend(
        &support(&top, NormalSide::Negative),
        &support(&mantle, NormalSide::Positive),
        &section(R),
        &circle,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    let Surface::Torus(t) = hole.surface else {
        panic!("a torus")
    };
    assert!((t.major() - (radius + R)).abs() < 1e-14);
    check_against_definition(&hole, [&top, &mantle], &[0.5, 3.0]);
    // The foot of a boss standing on the plane: the ball in the air outside the cylinder and above the plane.
    let foot = Surface::blend(
        &support(&mantle, NormalSide::Positive),
        &support(&top, NormalSide::Positive),
        &section(R),
        &circle,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(foot.centre_at(0.0).dist(Vec3::new(radius + R, 0.0, height + R)) < 1e-14);
    check_against_definition(&foot, [&mantle, &top], &[0.5, 3.0]);
}

/// An edge tilted by 1e-5 against its plane, as the tolerance 1e-4 of an imported circle of radius 10 allows.
#[test]
fn the_contact_curve_on_a_plane_of_a_circle_tilted_within_the_tolerance_of_its_edge_is_a_circle_in_the_plane() {
    let (radius, height, tilt) = (5.0, 3.0, 1e-5);
    let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, height), Vec3::new(tilt, 0.0, 1.0), Vec3::X).expect("frame"),
        radius,
    ));
    let hole = Surface::blend(
        &support(&top, NormalSide::Negative),
        &support(&mantle, NormalSide::Positive),
        &section(R),
        &circle,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    let contact = hole.contact(SupportSide::Left, 0.0, 2.0 * PI).expect("a contact curve");
    let PCurve::Circle2(on_plane) = &contact.on_support else {
        panic!("a circle")
    };
    assert!(on_plane.frame().x().is_unit() && on_plane.frame().y().is_unit());
    assert!(!on_plane.frame().is_mirrored());
    // The shortening of the projection, s²·r/2 with s the tilt, is far below the tolerance of the edge.
    let Surface::Plane(p) = &top else { panic!("a plane") };
    for t in [0.0, 1.0, 2.5, 4.0] {
        let projected = p.frame().local(contact.curve.eval(t)).xy();
        assert!((projected - on_plane.eval(t)).length() < tilt * tilt * (radius + R));
    }
}

#[test]
fn a_cone_and_a_plane_fold_along_their_circle() {
    let cone = Surface::Cone(Cone::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        6.0,
        PI / 6.0,
    ));
    let base = plane(Vec3::ZERO, -Vec3::Z);
    let circle = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        6.0,
    ));
    let b = Surface::blend(
        &support(&base, NormalSide::Negative),
        &support(&cone, NormalSide::Negative),
        &section(1.0),
        &circle,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(matches!(b.surface, Surface::Torus(_)));
    check_against_definition(&b, [&base, &cone], &[0.0, 1.5]);
}

#[test]
fn two_cylinders_along_a_line_fold_to_a_cylinder() {
    // Two arcs of an extruded profile meeting at a sharp corner on the x axis: circles of radius 5 about
    // (0, ±3), crossing at (±4, 0).
    let frame = |y: f64| Frame::new(Vec3::new(0.0, y, 0.0), Vec3::Z, Vec3::X).expect("frame");
    let a = Surface::Cylinder(Cylinder::new(frame(3.0), 5.0));
    let b = Surface::Cylinder(Cylinder::new(frame(-3.0), 5.0));
    let edge = Curve::Line(Line::new(Vec3::new(4.0, 0.0, 0.0), Vec3::Z));
    // The lens between them is the material: inside both, the ball inside both.
    let blended = Surface::blend(
        &support(&b, NormalSide::Negative),
        &support(&a, NormalSide::Negative),
        &section(0.5),
        &edge,
        0.0,
        1.0,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(matches!(blended.surface, Surface::Cylinder(_)));
    let m = blended.centre_at(0.0);
    assert!(
        m.x < 4.0 && m.y.abs() < 1e-12,
        "the centre lies inside the lens on its axis: {m:?}"
    );
    assert!((m.dist(Vec3::new(0.0, 3.0, 0.0)) - 4.5).abs() < 1e-12);
    check_against_definition(&blended, [&b, &a], &[0.0, 2.0]);
}

#[test]
fn a_radius_too_large_for_the_edge_folds_its_band_beyond_the_axis() {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        2.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        2.0,
    ));
    let result = Surface::blend(
        &support(&mantle, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(3.0),
        &rim,
        0.0,
        2.0 * PI,
        true,
        SEEDS,
    )
    .expect("the tube of the ball crosses the axis");
    // The centre lies 1 beyond the axis: a lemon, whose contact on the top runs backwards, so its band folds over
    // its whole length; it crosses the axis at the apex.
    let Surface::Torus(t) = result.surface else {
        panic!("a torus, got {:?}", result.surface)
    };
    assert!((t.major() + 1.0).abs() < 1e-14 && t.minor() == 3.0, "{t:?}");
    assert_eq!(result.band_folds(0.0, 1.0), Some(0.0));
    let apex = result.apex().expect("the band crosses the axis once");
    assert_eq!(apex.side, SupportSide::Right);
    assert!(
        apex.position.dist(Vec3::new(0.0, 0.0, sqrt(8.0))) < 1e-12,
        "{:?}",
        apex.position
    );
}

#[test]
fn a_blend_whose_edge_is_not_known_on_its_supports_is_procedural() {
    let top = plane(Vec3::ZERO, Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let result = Surface::blend(
        &support(&front, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(R),
        &edge,
        0.0,
        1.0,
        false,
        BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
    )
    .expect("builds");
    assert!(result.symmetry.is_none() && matches!(result.surface, Surface::Blend(_)));
    assert!(result.spine().is_none(), "no closed form for the path of the centre");
    let Surface::Blend(procedural) = &result.surface else {
        unreachable!("matched above")
    };
    let c = procedural.section_at(0.5).expect("a cross section");
    assert!(
        c.ball.dist(Vec3::new(0.5, R, -R)) < 1e-9,
        "the ball between the front and the top"
    );
}

#[test]
fn a_procedural_blend_extends_its_surface_and_a_folded_one_stays() {
    let top = plane(Vec3::ZERO, Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let blend = |on_supports: bool| {
        Surface::blend(
            &support(&front, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            &edge,
            0.0,
            1.0,
            on_supports,
            BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
        )
        .expect("builds")
    };
    let procedural = blend(false);
    let extended = procedural.extended(-1.0, 3.0, RowsBeyond::Proven);
    let window = Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(3.0, 1.0));
    assert_eq!(
        procedural.surface.domain(window).limit(SurfaceSide::UMax),
        Some(DomainLimit::EndOfData)
    );
    let domain = extended.surface.domain(window);
    assert_eq!(domain.limits, [None; 4], "the extension holds the window");
    assert_eq!(extended.contact_ref, procedural.contact_ref);
    assert_eq!(extended.surface.eval(0.5, 0.2), procedural.surface.eval(0.5, 0.2));
    let folded = blend(true);
    assert!(folded.symmetry.is_some());
    assert_eq!(folded.extended(-1.0, 3.0, RowsBeyond::Proven), folded);
}

#[test]
fn a_ball_between_tangent_supports_lies_on_the_side_the_edge_opens_to() {
    let rod = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        2.6,
    ));
    let wall = plane(Vec3::new(2.6, 0.0, 0.0), Vec3::X);
    let edge = Curve::Line(Line::new(Vec3::new(2.6, 0.0, 0.0), Vec3::Z));
    let (rim, side) = (
        support(&rod, NormalSide::Positive),
        support(&wall, NormalSide::Negative),
    );
    let cases = [(&rim, &side, -Vec3::Y, -1.0), (&side, &rim, Vec3::Y, 1.0)];
    for (left, right, opening, sign) in cases {
        let b = Surface::blend_opening(
            left,
            right,
            &section(0.3),
            &edge,
            (0.0, 1.0),
            true,
            SEEDS,
            Some(opening),
            None,
        )
        .expect("builds");
        let height = sqrt(2.9 * 2.9 - 2.3 * 2.3);
        assert!(b.centre_at(0.0).dist(Vec3::new(2.3, sign * height, 0.0)) < 1e-12);
    }
}

#[test]
fn the_contact_points_of_the_procedural_blend_match_the_folded_one() {
    let top = plane(Vec3::ZERO, Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let blend = |on_supports: bool| {
        Surface::blend(
            &support(&front, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            &edge,
            0.0,
            1.0,
            on_supports,
            BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
        )
        .expect("builds")
    };
    let (folded, procedural) = (blend(true), blend(false));
    assert!(folded.symmetry.is_some() && procedural.symmetry.is_none());
    for side in [SupportSide::Left, SupportSide::Right] {
        let a = folded.contact_at(side, 0.25).expect("a cross section");
        let b = procedural.contact_at(side, 0.25).expect("a cross section");
        assert!(a.dist(b) < 1e-9, "{side:?}: {a:?} against {b:?}");
        assert!((a.x - 0.25).abs() < 1e-12, "in the plane of the cross section");
    }
    // The cross section through a point, the special case of the folded blend against the general one, also
    // beyond the edge (within the range grown by its length, to which the blend surface is extended) and off the ball.
    let procedural = procedural.extended(-1.0, 2.0, RowsBeyond::Proven);
    for p in [
        Vec3::new(0.25, 1.0, -0.5),
        Vec3::new(-0.8, 5.0, 3.0),
        Vec3::new(1.5, R, -R),
    ] {
        let a = folded.section_through(p, 0.5).expect("folded in closed form");
        let b = procedural.section_through(p, 0.5).expect("Newton converges");
        assert!((a - p.x).abs() < 1e-12 && (b - p.x).abs() < 1e-12, "{p:?}: {a} and {b}");
    }
}

#[test]
fn the_cross_circle_runs_along_the_cross_curve_of_a_folded_and_a_procedural_blend_alike() {
    let top = plane(Vec3::ZERO, Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let blend = |on_supports: bool| {
        Surface::blend(
            &support(&front, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            &edge,
            0.0,
            1.0,
            on_supports,
            BlendStart::Edge([Vec2::ZERO, Vec2::ZERO]),
        )
        .expect("builds")
    };
    let (folded, procedural) = (blend(true), blend(false));
    assert!(folded.symmetry.is_some() && procedural.symmetry.is_none());
    let (vl, vr) = folded.contact_places();
    for u in [0.0, 0.25, 0.7] {
        let special = folded.cross_circle(u).expect("a circle");
        let general = procedural.cross_circle(u).expect("a circle");
        assert!((special.radius() - R).abs() < 1e-12 && (general.radius() - R).abs() < 1e-9);
        for v in [vl, 0.0, 0.5, vr, 2.5] {
            // The folded circle is its cross curve; the circle of the fit lies on the line u = const of its
            // surface within the accuracy of the fit, at the same place v; both are one circle.
            let p = special.eval(v);
            assert!(folded.cross_curve(u).eval(v).dist(p) < 1e-12, "u = {u}, v = {v}");
            let on = procedural.cross_curve(u).eval(v);
            assert!(general.eval(v).dist(on) < FIT_ACCURACY, "u = {u}, v = {v}");
            assert!(general.eval(v).dist(p) < 1e-9, "u = {u}, v = {v}");
        }
    }
}

#[test]
fn the_cross_section_through_a_point_of_a_sphere_whose_first_contact_is_a_pole_lies_at_the_angle_of_the_point() {
    // The rim of a boss with its own radius, the top first: the contact point there lies on the axis and has no
    // angle about it, so the cross section takes its angle from the contact point on the mantle.
    let (radius, height) = (5.0, 3.0);
    let top = plane(Vec3::new(0.0, 0.0, height), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, height), -Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let ball = Surface::blend(
        &support(&top, NormalSide::Negative),
        &support(&mantle, NormalSide::Negative),
        &section(radius),
        &rim,
        0.7,
        0.7 + 2.0 * PI,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(
        ball.touch(SupportSide::Left).and_then(Touch::point).is_some(),
        "the contact on the top is a pole"
    );
    for angle in [-1.0, -2.0, -3.5] {
        let p = Vec3::new(3.0 * cos(angle), 3.0 * sin(angle), 1.0);
        let u = ball.section_through(p, -angle).expect("folded in closed form");
        let contact = ball.contact_at(SupportSide::Right, u).expect("a contact point");
        let at = Vec3::new(radius * cos(angle), radius * sin(angle), height - radius);
        assert!(contact.dist(at) < 1e-9, "{angle}: {contact:?}");
    }
}

/// The edge of the box (front y = 0, top z = 10) along x, as data over [0, 10] continued along the line, and the
/// line itself, each with its blend of radius `R` over [0, 10]: (the data, their blend, the continuation of the
/// data, which counts the pieces asked, the line, its blend).
fn blends_along_the_edge_of_a_box() -> (
    Curve,
    Blended,
    Arc<pm_geometry::test_support::StraightContinuation>,
    Curve,
    Blended,
) {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let origin = Vec3::new(0.0, 0.0, 10.0);
    let data = Curve::Nurbs(Arc::new(pm_geometry::test_support::straight_data(
        origin,
        Vec3::X,
        (0.0, 10.0),
        [DomainLimit::EndOfData; 2],
    )));
    let seeds = [&front, &top].map(|s| s.uv_of(origin, Vec2::ZERO).expect("a plane"));
    let along = |edge: &Curve, continuation: Option<Arc<dyn Continuation>>| {
        Surface::blend_opening(
            &support(&front, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(R),
            edge,
            (0.0, 10.0),
            true,
            BlendStart::Edge(seeds),
            None,
            continuation,
        )
        .expect("builds")
    };
    let continuation = Arc::new(pm_geometry::test_support::StraightContinuation::new(
        origin,
        Vec3::X,
        [&front, &top],
        (0.0, 10.0),
        (-100.0, 100.0),
    ));
    let continued = along(&data, Some(continuation.clone()));
    let line = Curve::Line(Line::new(origin, Vec3::X));
    let folded = along(&line, None);
    (data, continued, continuation, line, folded)
}

#[test]
fn the_length_of_a_blended_edge_runs_along_its_continuation_beyond_its_data_and_along_a_curve_that_goes_on() {
    // The procedural blend along the data reads the length beyond them along the continuation (the general case,
    // the line's length), within them the length of the data; the blend along the line folds and reads the line.
    let (data, continued, _, line, folded) = blends_along_the_edge_of_a_box();
    assert!(continued.procedural().is_some(), "a NURBS edge has no symmetry");
    let beyond = continued.edge_length(&data, -5.0, 15.0).expect("a line");
    assert!((beyond - 20.0).abs() < 1e-12, "{beyond}");
    let within = continued.edge_length(&data, 2.0, 7.0).expect("a line");
    assert_eq!(within, data.length(2.0, 7.0).expect("a line"));
    assert!(folded.procedural().is_none(), "a line between two planes folds");
    assert_eq!(
        folded.edge_length(&line, -5.0, 15.0),
        line.length(-5.0, 15.0),
        "the line goes on as it is"
    );
}

#[test]
fn the_tangent_of_a_blended_edge_runs_along_its_continuation_beyond_its_data_and_along_a_curve_that_goes_on() {
    // The procedural blend along the data reads the tangent within them from the data, beyond them from the
    // continuation (the general case, the direction of the line at speed 1); the blend along the line folds and
    // reads the line.
    let (data, continued, continuation, line, folded) = blends_along_the_edge_of_a_box();
    let continued = continued.extended(-5.0, 15.0, RowsBeyond::Proven);
    assert!(continued.procedural().is_some(), "a NURBS edge has no symmetry");
    assert_eq!(continued.edge_derivative(&data, 3.0), data.derivative(3.0));
    for u in [-4.0, 12.5] {
        let d = continued.edge_derivative(&data, u);
        assert!(d.dist(Vec3::X) < 1e-12, "at {u}: {d:?}");
    }
    assert!(
        continuation.asked(0) > 0 && continuation.asked(1) > 0,
        "beyond both ends the pieces of the continuation"
    );
    assert!(folded.procedural().is_none(), "a line between two planes folds");
    assert_eq!(folded.edge_derivative(&line, 12.5), line.derivative(12.5));
}

#[test]
fn the_cross_section_through_a_point_of_a_procedural_blend_along_an_arc_lies_in_its_radial_plane() {
    // The rim of a disc of radius 5 at the height 3 with its procedural blend: the cross section through a point
    // lies in the half plane through the axis, at its angle about the axis, the plane of the fit within the accuracy
    // of the fit at the point 4 from the axis.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let b = Surface::blend(
        &support(&mantle, NormalSide::Negative),
        &support(&top, NormalSide::Negative),
        &section(1.0),
        &rim,
        0.0,
        PI,
        false,
        BlendStart::Edge([Vec2::new(0.0, 3.0), Vec2::new(5.0, 0.0)]),
    )
    .expect("builds");
    assert!(b.symmetry.is_none());
    for angle in [0.3, 1.2, 2.9] {
        let p = Vec3::new(4.0 * cos(angle), 4.0 * sin(angle), 2.5);
        let u = b.section_through(p, angle + 0.2).expect("Newton converges");
        assert!((u - angle).abs() * 4.0 < FIT_ACCURACY, "{angle}: {u}");
    }
}

/// The tolerance of a chord whose direction was not taken as an axis or a radial line: rounding.
const CHORD_EXACT: f64 = 1e-11;

/// The general definition every folded chord is tested against: at every u the centre lies at its offset from each
/// support, along the normal there; the contact points are its feet; the cross section is the straight line through
/// them with the middle at v = 0; and all curves of the blend run through them on every surface. `tol` holds
/// everything that lies on a surface, the contact points of a chord taken as an axis or a radial line within half
/// the linear resolution.
fn check_chord(b: &Blended, supports: [&Surface; 2], offsets: [f64; 2], us: &[f64], tol: f64) {
    let (vl, vr) = b.contact_places();
    assert!(
        vl < 0.0 && vr > 0.0 && (vl + vr).abs() < CHORD_EXACT,
        "the middle is at v = 0: {vl} and {vr}"
    );
    assert!(b.radius().is_none(), "a chord has no radius");
    assert_eq!(b.size(), offsets[0].max(offsets[1]));
    assert!(!b.contacts_tangential() && !b.edges_smooth());
    for &u in us {
        let m = b.centre_at(u);
        let mut feet = [Vec3::ZERO; 2];
        let sides = [SupportSide::Left, SupportSide::Right];
        for (i, side) in sides.into_iter().enumerate() {
            let contact = b.contact(side, u, u).expect("folded");
            let p = contact.curve.eval(u);
            feet[i] = p;
            assert!(
                (p.dist(m) - offsets[i]).abs() < tol,
                "the contact point at the offset: {}",
                p.dist(m)
            );
            let on = contact.on_support.eval(u);
            assert!(supports[i].eval(on.x, on.y).dist(p) < tol, "the curve on the support");
            let s = contact.on_blend.eval(u);
            assert!(b.surface.eval(s.x, s.y).dist(p) < tol, "the curve on the blend at {u}");
            assert!(b.contact_at(side, u).expect("folded").dist(p) < tol);
            let n = supports[i].normal(on.x, on.y);
            assert!(
                n.cross(m - p).length() < tol,
                "the centre lies along the normal of the support"
            );
            let v = if i == 0 { vl } else { vr };
            assert!(
                b.cross_curve(u).eval(v).dist(p) < tol,
                "the cross curve ends at the contact point"
            );
            let c = b.cross(u).eval(v);
            assert!(b.surface.eval(c.x, c.y).dist(p) < tol, "the cross curve on the blend");
            assert!(beyond(b, p, u).abs() < tol, "the contact point lies on the chord");
        }
        let curve = b.cross_curve(u);
        assert!(matches!(curve, Curve::Line(_)), "a chord is a line, got {curve:?}");
        assert!(b.cross_circle(u).is_none());
        let (middle, x) = (curve.eval(0.0), curve.derivative(0.0));
        assert!(((feet[0] + feet[1]) * 0.5).dist(middle) < tol, "v = 0 is the middle");
        assert!(
            (feet[1] - feet[0]).normalized().expect("apart").dist(x) < tol,
            "X runs from left to right"
        );
        let (lo, hi) = b.section_range();
        assert!(lo <= vl && vr <= hi, "the range holds the band: {lo}, {hi}");
        for v in [vl, 0.0, vr, 0.25 * vl + 0.75 * vr, 0.5 * (vr + hi)] {
            let s = b.on_surface(u, v);
            let point = b.surface.eval(s.x, s.y);
            assert!(point.dist(curve.eval(v)) < tol, "the surface is the line at v = {v}");
            let place = b.place(point, u);
            assert!((place - Vec2::new(u, v)).length() < tol, "the place at {v}: {place:?}");
            let place = b.place_of(s, u);
            assert!(
                (place - Vec2::new(u, v)).length() < tol,
                "the place of parameters at {v}: {place:?}"
            );
        }
        let s = b.on_surface(u, 0.0);
        let n = b.surface.normal(s.x, s.y) * if b.normal_reversed { -1.0 } else { 1.0 };
        assert!(
            n.is_perpendicular_within(x, 1.0, tol),
            "the normal is perpendicular to the chord"
        );
        assert!(n.dot(middle - m) > 0.0, "the normal leaves the centre");
        assert!(
            (beyond(b, middle + n, u) - 1.0).abs() < tol,
            "beyond the chord, positive"
        );
        assert!(beyond(b, m, u) < 0.0, "the centre lies on its own side");
        let section = b.section_through(middle + n, u).expect("folded in closed form");
        assert!(
            (section - u).abs() < tol,
            "the cross section through a point of it: {section} for {u}"
        );
        assert!(
            b.band_folds(u, u + 1.0).is_none() && b.apex().is_none(),
            "a chord does not fold"
        );
        assert_eq!(b.start_places(u).map(|p| p.len()), Some(2));
    }
}

/// The contact curves of the chamfer with both offsets r lie on those of the round of radius r: the definition of
/// the chamfer, and the general case of its contact curves. Each of its surfaces has the same contact curves as a
/// space curve on every support.
fn check_contacts_of_round(chord: &Blended, round: &Blended, us: &[f64]) {
    for side in [SupportSide::Left, SupportSide::Right] {
        assert_eq!(
            chord.touch(side).and_then(Touch::point).is_some(),
            round.touch(side).and_then(Touch::point).is_some()
        );
        for &u in us {
            let (a, b) = (
                chord.contact_at(side, u).expect("folded"),
                round.contact_at(side, u).expect("folded"),
            );
            assert!(a.dist(b) < 1e-11, "contact point {side:?} at {u}: {a:?} and {b:?}");
            assert!(chord.centre_at(u).dist(round.centre_at(u)) < 1e-11, "the centre at {u}");
        }
    }
}

/// A line along +x through the origin between two planes with normals at the angle `a`, their bisector at (0, −1,
/// 1)/√2. At a = π/2 the normals are −y and z: the edge of a box.
fn opened_planes(a: f64) -> (Surface, Surface, Curve) {
    let normal = |psi: f64| Vec3::new(0.0, sin(psi), cos(psi));
    let middle = -FRAC_PI_2 / 2.0;
    let left = plane(Vec3::ZERO, normal(middle - a / 2.0));
    let right = plane(Vec3::ZERO, normal(middle + a / 2.0));
    (left, right, Curve::Line(Line::new(Vec3::ZERO, Vec3::X)))
}

fn fold_convex(left: &Surface, right: &Surface, edge: &Curve, offsets: [f64; 2]) -> Result<Blended, BlendSurfaceError> {
    Surface::blend(
        &support(left, NormalSide::Negative),
        &support(right, NormalSide::Negative),
        &chamfer(offsets[0], offsets[1]),
        edge,
        0.0,
        5.0,
        true,
        SEEDS,
    )
}

const AROUND: [f64; 4] = [0.0, 1.0, 4.0, 7.5];

#[test]
fn the_edge_of_a_box_chamfers_to_a_plane_through_the_feet_of_the_centre() {
    let (left, right, edge) = opened_planes(FRAC_PI_2);
    let b = fold_convex(&left, &right, &edge, [R, R]).expect("folds");
    assert!(matches!(b.surface, Surface::Plane(_)), "a plane, got {:?}", b.surface);
    assert!(b.centre_at(3.0).dist(Vec3::new(3.0, R, -R)) < 1e-14);
    // Left the plane of normal −y at (y, z) = (0, −R), right the one of normal z at (R, 0).
    assert!(
        b.contact_at(SupportSide::Left, 3.0)
            .expect("folded")
            .dist(Vec3::new(3.0, 0.0, -R))
            < 1e-14
    );
    assert!(
        b.contact_at(SupportSide::Right, 3.0)
            .expect("folded")
            .dist(Vec3::new(3.0, R, 0.0))
            < 1e-14
    );
    let (vl, vr) = b.contact_places();
    assert!((vr - vl - R * sqrt(2.0)).abs() < 1e-13, "the width of the band is w√2");
    check_chord(&b, [&left, &right], [R, R], &[-3.0, 0.0, 2.5, 7.0], CHORD_EXACT);
}

#[test]
fn a_chord_answers_its_range_and_side_where_a_circle_answers_its_own() {
    let (left, right, edge) = opened_planes(FRAC_PI_2);
    let round = Surface::blend(
        &support(&left, NormalSide::Negative),
        &support(&right, NormalSide::Negative),
        &section(R),
        &edge,
        0.0,
        5.0,
        true,
        SEEDS,
    )
    .expect("folds");
    assert_eq!(round.radius(), Some(R));
    assert_eq!(round.size(), R);
    assert_eq!(round.section_range(), (-PI, PI));
    assert!(round.contacts_tangential() && round.edges_smooth());
    assert!(round.cross_circle(1.0).is_some());
    // The edge lies r(√2 − 1) beyond the ball.
    let beyond_ball = beyond(&round, Vec3::new(2.0, 0.0, 0.0), 2.0);
    assert!((beyond_ball - R * (sqrt(2.0) - 1.0)).abs() < 1e-13, "{beyond_ball}");
    let b = fold_convex(&left, &right, &edge, [R, R]).expect("folds");
    let width = R * sqrt(2.0);
    let (lo, hi) = b.section_range();
    assert!((lo + width * (0.5 + CHORD_RANGE_MARGIN)).abs() < 1e-13);
    assert!((hi - width * (0.5 + CHORD_RANGE_MARGIN)).abs() < 1e-13);
    // The edge lies r/√2 beyond the chord: the corner a chamfer takes off, half the diagonal of the square.
    let beyond_chord = beyond(&b, Vec3::new(2.0, 0.0, 0.0), 2.0);
    assert!((beyond_chord - R / sqrt(2.0)).abs() < 1e-13, "{beyond_chord}");
    let region = b.surface_region((1.0, 2.0), (lo, hi));
    assert!((region.min - Vec2::new(1.0, lo)).length() < 1e-13 && (region.max - Vec2::new(2.0, hi)).length() < 1e-13);
}

#[test]
fn a_chamfer_with_equal_offsets_has_the_contact_curves_of_the_round_of_that_radius() {
    let us = [-1.0, 0.0, 2.0, 4.5];
    for a in [0.4, FRAC_PI_2, 2.2] {
        let (left, right, edge) = opened_planes(a);
        let chord = fold_convex(&left, &right, &edge, [R, R]).expect("folds");
        let round = Surface::blend(
            &support(&left, NormalSide::Negative),
            &support(&right, NormalSide::Negative),
            &section(R),
            &edge,
            0.0,
            5.0,
            true,
            SEEDS,
        )
        .expect("folds");
        check_contacts_of_round(&chord, &round, &us);
    }
    let (mantle, top, rim) = rod(5.0);
    for w in [0.5, 2.0, 5.0] {
        let chord = fold_convex(&mantle, &top, &rim, [w, w]).expect("folds");
        let round = Surface::blend(
            &support(&mantle, NormalSide::Negative),
            &support(&top, NormalSide::Negative),
            &section(w),
            &rim,
            0.0,
            TAU,
            true,
            SEEDS,
        )
        .expect("folds");
        check_contacts_of_round(&chord, &round, &us);
    }
}

#[test]
fn edge_case_1_a_nearly_flat_edge_gives_a_narrow_chord_and_below_the_minimum_size_fails() {
    // The contact points lie w·tan(a/2) from the edge: 5e-4 at a = 1e-3 and w = 1, valid and narrow.
    let (left, right, edge) = opened_planes(1e-3);
    let b = fold_convex(&left, &right, &edge, [1.0, 1.0]).expect("a narrow band");
    assert!(matches!(b.surface, Surface::Plane(_)));
    let reach = 1.0 * pm_numerics::tan(0.5e-3);
    let at = b.contact_at(SupportSide::Right, 0.0).expect("folded");
    assert!((at.length() - reach).abs() < 1e-12, "{}", at.length());
    check_chord(&b, [&left, &right], [1.0, 1.0], &[0.0, 2.0], CHORD_EXACT);
    // A band below the minimum size fails as too small, not with noise: 5e-5 wide.
    let (left, right, edge) = opened_planes(5e-5);
    assert_eq!(
        fold_convex(&left, &right, &edge, [1.0, 1.0]),
        Err(BlendSurfaceError::TooNarrow(0.0))
    );
    // Flat: the offsets are one line, no section at all.
    let (left, right, edge) = opened_planes(0.0);
    assert_eq!(
        fold_convex(&left, &right, &edge, [1.0, 1.0]),
        Err(BlendSurfaceError::NoSection(SectionStop::limit(0.0)))
    );
}

#[test]
fn edge_case_2_a_blade_has_no_section_instead_of_a_huge_centre_of_noise() {
    // At an angle of 0.1 between the faces the contact points lie about 20 w from the edge, decided.
    let (left, right, edge) = opened_planes(PI - 0.1);
    let b = fold_convex(&left, &right, &edge, [1.0, 1.0]).expect("a decided blade");
    let reach = pm_numerics::tan((PI - 0.1) / 2.0);
    assert!((b.contact_at(SupportSide::Left, 0.0).expect("folded").length() - reach).abs() < 1e-9);
    // At 1e-4 the centre lies 2 · 10⁴ w off and moves by more than the linear resolution with the direction of a
    // support at the angular resolution.
    let (left, right, edge) = opened_planes(PI - 1e-4);
    assert_eq!(
        fold_convex(&left, &right, &edge, [1.0, 1.0]),
        Err(BlendSurfaceError::NoSection(SectionStop::limit(0.0)))
    );
    // Exactly antiparallel: the offsets never meet.
    let (left, right, edge) = (
        plane(Vec3::ZERO, Vec3::Z),
        plane(Vec3::ZERO, -Vec3::Z),
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    );
    assert_eq!(
        fold_convex(&left, &right, &edge, [1.0, 1.0]),
        Err(BlendSurfaceError::NoSection(SectionStop::limit(0.0)))
    );
}

#[test]
fn edge_case_3_a_concave_edge_fills_the_throat_with_the_same_formula() {
    let floor = plane(Vec3::ZERO, Vec3::Z);
    let wall = plane(Vec3::ZERO, Vec3::X);
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::Y));
    let b = Surface::blend(
        &support(&wall, NormalSide::Positive),
        &support(&floor, NormalSide::Positive),
        &chamfer(R, 3.0),
        &edge,
        0.0,
        5.0,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(matches!(b.surface, Surface::Plane(_)));
    // The centre in the air, at the offsets from wall and floor.
    assert!(b.centre_at(1.0).dist(Vec3::new(R, 1.0, 3.0)) < 1e-14);
    assert!(
        b.contact_at(SupportSide::Left, 1.0)
            .expect("folded")
            .dist(Vec3::new(0.0, 1.0, 3.0))
            < 1e-14
    );
    assert!(
        b.contact_at(SupportSide::Right, 1.0)
            .expect("folded")
            .dist(Vec3::new(R, 1.0, 0.0))
            < 1e-14
    );
    // The edge lies beyond the chord, seen from the centre: the throat it fills.
    assert!(beyond(&b, Vec3::new(0.0, 1.0, 0.0), 1.0) > 0.0);
    check_chord(&b, [&wall, &floor], [R, 3.0], &[0.0, 1.0, 4.0], CHORD_EXACT);
}

#[test]
#[should_panic(expected = "the left support of a blend lies at negative place")]
fn supports_given_in_the_wrong_order_are_a_bug_of_the_caller() {
    let (left, right, edge) = opened_planes(FRAC_PI_2);
    let _ = fold_convex(&right, &left, &edge, [R, R]);
}

#[test]
fn a_chord_whose_foot_falls_on_the_edge_or_beyond_it_has_no_section() {
    // On planes whose normals form the angle a the feet of the offsets l and r lie (r − l · cos a) / sin a from the
    // edge on the left plane and (l − r · cos a) / sin a on the right one.
    let feet = |a: f64, [l, r]: [f64; 2]| [(r - l * cos(a)) / sin(a), (l - r * cos(a)) / sin(a)];
    for (a, offsets, has_section) in [
        // An acute edge of the material, with the centre beyond a plane: both feet lie on the planes.
        (0.85 * PI, [0.4, -0.3], true),
        (0.85 * PI, [-0.3, 0.4], true),
        // The same offsets on the edge of a box: the foot on the left plane or on the right one lies beyond the edge.
        (FRAC_PI_2, [0.4, -0.3], false),
        (FRAC_PI_2, [-0.3, 0.4], false),
        // A flat edge and two centres before both planes: similar offsets have a section, unlike ones have none.
        (FRAC_PI_4, [0.8, 1.0], true),
        (FRAC_PI_4, [0.6, 1.0], false),
        (FRAC_PI_4, [1.0, 0.6], false),
        // A foot on the edge itself, within the linear resolution.
        (FRAC_PI_4, [FRAC_1_SQRT_2, 1.0], false),
    ] {
        let (left, right, edge) = opened_planes(a);
        let chord = fold_convex(&left, &right, &edge, offsets);
        let lengths = feet(a, offsets);
        if has_section {
            let chord = chord.expect("both feet lie on their planes");
            for (side, length) in [SupportSide::Left, SupportSide::Right].into_iter().zip(lengths) {
                let foot = chord.contact_at(side, 0.0).expect("folded");
                assert!(
                    length > 0.0 && (foot.length() - length).abs() < 1e-12,
                    "{a} {offsets:?} {foot:?}"
                );
            }
        } else {
            assert!(
                lengths.iter().any(|&length| length < LINEAR_RESOLUTION),
                "{a} {offsets:?}"
            );
            assert!(
                matches!(chord, Err(BlendSurfaceError::NoSection(_))),
                "{a} {offsets:?} {chord:?}"
            );
        }
    }
}

#[test]
fn edge_case_4_an_offset_of_the_radius_of_a_rod_ends_in_an_apex_and_more_has_no_section() {
    let radius = 5.0;
    let (mantle, top, rim) = rod(radius);
    let tip = Vec3::new(0.0, 0.0, 3.0);
    for w in [radius, radius - 0.9 * ON_AXIS, radius + 0.9 * ON_AXIS] {
        let b = fold_convex(&mantle, &top, &rim, [w, w]).expect("a cone to its apex");
        let Surface::Cone(cone) = &b.surface else {
            panic!("a cone, got {:?}", b.surface)
        };
        assert!(b.touch(SupportSide::Left).and_then(Touch::point).is_none());
        let pole = b
            .touch(SupportSide::Right)
            .and_then(Touch::point)
            .expect("the contact curve on the top is a point");
        assert!(pole.dist(tip) < 1e-12, "exactly on the axis: {pole:?}");
        assert!(
            cone.apex().dist(tip) < 1e-12,
            "the apex of the cone is the pole: {:?}",
            cone.apex()
        );
        // The contact curve on the wall stays a curve; the other side has none to ask for.
        let wall = b.contact(SupportSide::Left, 0.0, 1.0).expect("exact");
        assert!((wall.curve.eval(1.0).z - (3.0 - w)).abs() < 1e-12);
        let s = b.on_surface(2.0, b.contact_places().1);
        assert!(b.surface.eval(s.x, s.y).dist(tip) < 1e-11, "the band ends in the apex");
    }
    // Just above the axis a tiny circle: a contact curve on the top, whose edge the check of the body measures.
    let b = fold_convex(&mantle, &top, &rim, [radius - 2.0 * ON_AXIS; 2]).expect("a tiny circle");
    assert!(b.touch(SupportSide::Right).and_then(Touch::point).is_none());
    let small = b.contact(SupportSide::Right, 0.0, TAU).expect("exact");
    let Curve::Circle(circle) = &small.curve else {
        panic!("a circle, got {:?}", small.curve)
    };
    assert!((circle.radius() - 2.0 * ON_AXIS).abs() < 1e-11);
    check_chord(&b, [&mantle, &top], [radius - 2.0 * ON_AXIS; 2], &AROUND, 1e-10);
    // Beyond the axis the band folds from the apex of its cone on, w − radius below the top.
    for w in [radius + 1.1 * ON_AXIS, radius + 0.1, 2.0 * radius] {
        let b = fold_convex(&mantle, &top, &rim, [w, w]).expect("the top goes on beyond the axis");
        let apex = b.apex().expect("the chord crosses the axis");
        assert!(
            apex.position.dist(Vec3::new(0.0, 0.0, 3.0 + radius - w)) < 1e-12,
            "w = {w}"
        );
        assert!(b.band_folds(0.0, 1.0).is_some(), "w = {w}");
    }
}

#[test]
fn edge_case_5_an_offset_past_the_radius_of_a_bore_has_no_section() {
    let radius = 4.0;
    let bore = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let cut = plane(Vec3::ZERO, Vec3::Y);
    let generator = Curve::Line(Line::new(Vec3::new(radius, 0.0, 0.0), Vec3::Z));
    let fold = |w: f64| {
        Surface::blend(
            &support(&bore, NormalSide::Negative),
            &support(&cut, NormalSide::Positive),
            &chamfer(w, w),
            &generator,
            0.0,
            5.0,
            true,
            SEEDS,
        )
    };
    let b = fold(1.0).expect("fits");
    assert!(matches!(b.surface, Surface::Plane(_)));
    check_chord(&b, [&bore, &cut], [1.0, 1.0], &[0.0, 3.0], CHORD_EXACT);
    // The offset of the wall inward has the radius 4 − w: it misses the offset of the plane from w = 2 on, and
    // from w = 4 on it is no circle.
    for w in [2.1, radius, 6.0] {
        assert_eq!(
            fold(w),
            Err(BlendSurfaceError::NoSection(SectionStop::limit(0.0))),
            "w = {w}"
        );
    }
}

/// The two cones of half angle π/4 through a circle of radius 6 about `axis`: one widens along the axis, the other
/// against it. Their generators stand at a right angle, with the bisector along the axis or the radial direction.
fn two_cones(axis: Vec3) -> (Surface, Surface, Curve) {
    let x = axis.any_perpendicular().normalized().expect("a unit vector");
    let origin = Vec3::new(1.0, -2.0, 0.5);
    let cone =
        |z: Vec3, half_angle: f64| Surface::Cone(Cone::new(Frame::new(origin, z, x).expect("frame"), 6.0, half_angle));
    let circle = Curve::Circle(Circle::new(Frame::new(origin, axis, x).expect("frame"), 6.0));
    (cone(axis, FRAC_PI_2 / 2.0), cone(-axis, FRAC_PI_2 / 2.0), circle)
}

/// Axes in general position, whose components carry rounding into every product.
fn turned_axes() -> Vec<Vec3> {
    [
        Vec3::Z,
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::new(-0.3, 0.7, 0.2),
        Vec3::new(0.91, -0.13, -0.47),
        Vec3::new(1e-3, 2.0, -3.0),
    ]
    .map(|a| a.normalized().expect("not zero"))
    .to_vec()
}

#[test]
fn edge_case_6_a_chord_along_the_axis_within_rounding_is_a_cylinder_not_a_huge_cone() {
    for axis in turned_axes() {
        let (up, down, circle) = two_cones(axis);
        // The centre beside the waist of the two cones, out in the radial direction: the chord runs along the axis.
        let b = Surface::blend(
            &support(&up, NormalSide::Positive),
            &support(&down, NormalSide::Positive),
            &chamfer(1.0, 1.0),
            &circle,
            0.3,
            1.3,
            true,
            SEEDS,
        )
        .expect("folds");
        let Surface::Cylinder(c) = &b.surface else {
            panic!("a cylinder about {axis:?}, got {:?}", b.surface)
        };
        assert!((c.radius() - (6.0 + 1.0 / sqrt(2.0))).abs() < 1e-12);
        check_chord(&b, [&up, &down], [1.0, 1.0], &AROUND, LINEAR_RESOLUTION);
    }
}

#[test]
fn edge_case_6_a_chord_slightly_off_the_axis_stays_a_true_cone() {
    let origin = Vec3::new(0.0, 0.0, 0.0);
    let cone = |z: Vec3, half_angle: f64| {
        Surface::Cone(Cone::new(
            Frame::new(origin, z, Vec3::X).expect("frame"),
            6.0,
            half_angle,
        ))
    };
    // Tilting one support by an angle turns the chord by half of it; over a band of about √2 that departs by far
    // more than the linear resolution, and the cone is real.
    let (up, down) = (cone(Vec3::Z, FRAC_PI_2 / 2.0 + 1e-2), cone(-Vec3::Z, FRAC_PI_2 / 2.0));
    let circle = Curve::Circle(Circle::new(Frame::new(origin, Vec3::Z, Vec3::X).expect("frame"), 6.0));
    let b = Surface::blend(
        &support(&up, NormalSide::Positive),
        &support(&down, NormalSide::Positive),
        &chamfer(1.0, 1.0),
        &circle,
        0.0,
        1.0,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(matches!(b.surface, Surface::Cone(_)), "a cone, got {:?}", b.surface);
    check_chord(&b, [&up, &down], [1.0, 1.0], &AROUND, CHORD_EXACT);
}

#[test]
fn edge_case_7_the_range_of_a_chord_ends_at_the_apex_of_its_cone() {
    let radius = 5.0;
    let (mantle, top, rim) = rod(radius);
    for w in [radius, radius - 1e-3, 4.0] {
        let b = fold_convex(&mantle, &top, &rim, [w, w]).expect("a cone");
        let Surface::Cone(cone) = &b.surface else {
            panic!("a cone, got {:?}", b.surface)
        };
        let (lo, hi) = b.section_range();
        let (vl, vr) = b.contact_places();
        assert!(
            lo < vl && vr <= hi,
            "the band lies in the range: {lo}, {vl}, {vr}, {hi}"
        );
        // The contact point on the top has the smaller radius: the range stops at the apex beyond it, which lies
        // nearer than the margin.
        let (a, z) = (b.on_surface(0.0, lo), b.on_surface(0.0, hi));
        let (lowest, highest) = (a.y.min(z.y), a.y.max(z.y));
        assert!(
            lowest >= cone.apex_v(),
            "{lowest} is beyond the apex at {}",
            cone.apex_v()
        );
        assert!(
            (lowest - cone.apex_v()).abs() < 1e-12,
            "the range reaches the apex: {lowest}"
        );
        assert!(highest > cone.apex_v());
        let region = Box2::from_points([a, z]);
        let domain = b.surface.domain(region);
        assert_eq!(domain.range, region, "the domain of the surface does not cut the range");
    }
    // At the rim of a bore the chord widens towards the top: the apex lies far off, and both margins stand. The
    // centre lies in the material, outside the wall, so left and right exchange against the rod.
    let wall = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let b = Surface::blend(
        &support(&top, NormalSide::Negative),
        &support(&wall, NormalSide::Positive),
        &chamfer(1.0, 1.0),
        &rim,
        0.0,
        TAU,
        true,
        SEEDS,
    )
    .expect("a cone");
    let (lo, hi) = b.section_range();
    let width = b.contact_places().1 - b.contact_places().0;
    assert!(
        (hi - lo - width * (1.0 + 2.0 * CHORD_RANGE_MARGIN)).abs() < 1e-12,
        "both margins stand"
    );
}

#[test]
fn edge_case_8_a_radial_chord_is_a_ring_in_a_plane_with_circles_about_its_centre() {
    for axis in turned_axes() {
        let (up, down, circle) = two_cones(axis);
        // The centre above the bottom of the groove of the two cones: the chord runs radially.
        let b = Surface::blend(
            &support(&down, NormalSide::Positive),
            &support(&up, NormalSide::Negative),
            &chamfer(1.0, 1.0),
            &circle,
            0.3,
            1.3,
            true,
            SEEDS,
        )
        .expect("folds");
        let Surface::Plane(p) = &b.surface else {
            panic!("a plane about {axis:?}, got {:?}", b.surface)
        };
        check_chord(&b, [&down, &up], [1.0, 1.0], &AROUND, LINEAR_RESOLUTION);
        // No seam and no apex: the plane is not periodic, the symmetry says it is a ring.
        assert_eq!(b.surface.periods(), (None, None));
        assert!(matches!(b.symmetry, Some(Symmetry::Rotation(_))));
        assert!(
            b.touch(SupportSide::Left).and_then(Touch::point).is_none()
                && b.touch(SupportSide::Right).and_then(Touch::point).is_none()
        );
        let inner = sqrt(2.0) / 2.0;
        for (side, radius) in [(SupportSide::Left, 6.0 - inner), (SupportSide::Right, 6.0 + inner)] {
            let c = b.contact(side, 0.0, TAU).expect("exact");
            let PCurve::Circle2(on_blend) = &c.on_blend else {
                panic!("a circle about the centre, got {:?}", c.on_blend)
            };
            assert!((on_blend.radius() - radius).abs() < LINEAR_RESOLUTION);
            assert_eq!(on_blend.frame().origin(), Vec2::ZERO);
            assert!((c.on_blend.eval(0.0) - c.on_blend.eval(TAU)).length() < 1e-13, "closed");
            for u in [0.0, 2.0, 5.0] {
                assert!(p.eval(c.on_blend.eval(u).x, c.on_blend.eval(u).y).dist(c.curve.eval(u)) < LINEAR_RESOLUTION);
            }
            let PCurve::Line2(_) = b.cross(1.0) else {
                panic!("a radial line, got {:?}", b.cross(1.0))
            };
        }
        // Beyond a turn the place unrolls next to the u asked about.
        let s = b.on_surface(7.0, 0.1);
        assert!((b.place_of(s, 7.0) - Vec2::new(7.0, 0.1)).length() < 1e-12);
        assert!((b.place_of(s, 7.0 - TAU) - Vec2::new(7.0 - TAU, 0.1)).length() < 1e-12);
        // The corners of a quarter of the ring do not show its outer arc; the region holds it.
        let (lo, hi) = b.section_range();
        let (a, z) = (0.1, 0.1 + FRAC_PI_2 + 0.5);
        let region = b.surface_region((a, z), (lo, hi));
        for k in 0..=32 {
            let u = a + (z - a) * f64::from(k) / 32.0;
            for v in [lo, 0.0, hi] {
                assert!(region.expanded(1e-12).contains(b.on_surface(u, v)), "at ({u}, {v})");
            }
        }
        // Its range ends at the centre of the ring only where the margin reaches it.
        assert!(lo > -6.0 && hi > 0.0);
        // The box of a whole contact circle has corners far beyond it and holds the centre: the places across it
        // reach from the centre to the corners, and hold the band.
        let (vl, vr) = b.contact_places();
        let rim = b.contact(SupportSide::Right, 0.0, TAU).expect("exact").on_blend;
        let (near, far) = b.places_across(rim.bounding_box(0.0, TAU), 0.0);
        assert!(near <= vl && vr <= far, "{near}, {far} around {vl}, {vr}");
    }
}

#[test]
fn the_range_of_a_ring_ends_at_its_centre() {
    // A narrow ring with a band wider than its inner radius: the margin would reach beyond the centre.
    let origin = Vec3::ZERO;
    let cone = |z: Vec3| {
        Surface::Cone(Cone::new(
            Frame::new(origin, z, Vec3::X).expect("frame"),
            2.0,
            FRAC_PI_2 / 2.0,
        ))
    };
    let (up, down) = (cone(Vec3::Z), cone(-Vec3::Z));
    let circle = Curve::Circle(Circle::new(Frame::new(origin, Vec3::Z, Vec3::X).expect("frame"), 2.0));
    let b = Surface::blend(
        &support(&down, NormalSide::Positive),
        &support(&up, NormalSide::Negative),
        &chamfer(1.5, 1.5),
        &circle,
        0.0,
        TAU,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(matches!(b.surface, Surface::Plane(_)), "a plane, got {:?}", b.surface);
    // ρ(M) = 2: the range stops at v = −2, inside the margin of the band of width 3 / √2 · √2 = 2.12...
    let (lo, _) = b.section_range();
    assert!((lo + 2.0).abs() < LINEAR_RESOLUTION, "{lo}");
}

#[test]
fn a_centre_beyond_a_support_keeps_the_feet_at_their_lengths_and_the_chord_its_sides() {
    // The wedge θ = π − a is narrow: the lengths 1 and 5 along the supports put the centre beyond one of them.
    let a = 2.0 * PI / 3.0;
    let (left, right, edge) = opened_planes(a);
    let wedge = PI - a;
    let (c, s) = (cos(wedge), sin(wedge));
    for [on_right, on_left] in [[1.0, 5.0], [5.0, 1.0]] {
        // With the wedge: l = (c_R − c_L cos θ) / sin θ and r = (c_L − c_R cos θ) / sin θ.
        let offsets = [(on_right - on_left * c) / s, (on_left - on_right * c) / s];
        assert!(offsets[0] < 0.0 || offsets[1] < 0.0, "{offsets:?}");
        let b = fold_convex(&left, &right, &edge, offsets).expect("folds");
        assert!(matches!(b.surface, Surface::Plane(_)));
        let (vl, vr) = b.contact_places();
        assert!(
            vl < 0.0 && vr > 0.0,
            "the left support at negative place: {vl} and {vr}"
        );
        for u in [0.0, 1.0, 4.0] {
            let length = |side: SupportSide| b.contact_at(side, u).expect("folded").dist(edge.eval(u));
            assert!((length(SupportSide::Right) - on_right).abs() < CHORD_EXACT, "{u}");
            assert!((length(SupportSide::Left) - on_left).abs() < CHORD_EXACT, "{u}");
        }
    }
}

#[test]
fn edge_case_9_different_offsets_keep_the_feet_and_the_chord_on_any_supports() {
    // At an oblique edge: the centre at two distances, the contact points the feet. At the flat edge the distances are
    // less unlike, for both feet to lie on their planes.
    for (a, far) in [(0.7, 1.25), (FRAC_PI_2, 2.5), (2.4, 2.5)] {
        let (left, right, edge) = opened_planes(a);
        let b = fold_convex(&left, &right, &edge, [1.0, far]).expect("folds");
        assert!(matches!(b.surface, Surface::Plane(_)));
        check_chord(&b, [&left, &right], [1.0, far], &[0.0, 1.0, 4.0], CHORD_EXACT);
        let flipped = fold_convex(&left, &right, &edge, [far, 1.0]).expect("folds");
        check_chord(&flipped, [&left, &right], [far, 1.0], &[0.0, 3.0], CHORD_EXACT);
        let (at, other) = (
            b.contact_at(SupportSide::Left, 1.0).expect("folded"),
            flipped.contact_at(SupportSide::Left, 1.0).expect("folded"),
        );
        assert!(at.dist(other) > 0.1, "the sides are not exchangeable");
    }
    // On a curved support about an axis: the rim of a rod; the chord is the generator of a cone.
    let (mantle, top, rim) = rod(5.0);
    let b = fold_convex(&mantle, &top, &rim, [1.0, 2.5]).expect("folds");
    assert!(matches!(b.surface, Surface::Cone(_)), "a cone, got {:?}", b.surface);
    // Offset 1 from the wall and 2.5 from the top: the centre at (4, 0.5), the feet (5, 0.5) and (4, 3).
    assert!(
        b.contact_at(SupportSide::Left, 0.0)
            .expect("folded")
            .dist(Vec3::new(5.0, 0.0, 0.5))
            < 1e-12
    );
    assert!(
        b.contact_at(SupportSide::Right, 0.0)
            .expect("folded")
            .dist(Vec3::new(4.0, 0.0, 3.0))
            < 1e-12
    );
    check_chord(&b, [&mantle, &top], [1.0, 2.5], &AROUND, CHORD_EXACT);
    // On a cylinder along a translation: two generators on a cylinder and a plane.
    let radius = 4.0;
    let bore = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        radius,
    ));
    let cut = plane(Vec3::ZERO, Vec3::Y);
    let generator = Curve::Line(Line::new(Vec3::new(radius, 0.0, 0.0), Vec3::Z));
    let b = Surface::blend(
        &support(&bore, NormalSide::Negative),
        &support(&cut, NormalSide::Positive),
        &chamfer(0.5, 1.0),
        &generator,
        0.0,
        5.0,
        true,
        SEEDS,
    )
    .expect("folds");
    assert!(matches!(b.surface, Surface::Plane(_)));
    check_chord(&b, [&bore, &cut], [0.5, 1.0], &[0.0, 3.0], CHORD_EXACT);
    // The chord is not perpendicular to the direction from the centre to its middle.
    let curve = b.cross_curve(0.0);
    let (middle, x) = (curve.eval(0.0), curve.derivative(0.0));
    assert!(
        (middle - b.centre_at(0.0)).dot(x).abs() > 0.1,
        "the shoulder is the normal of the chord, not M − C"
    );
}

/// The chamfer of the circle `rim` against the round of the same radius: the nearer of the two meetings of the
/// offsets, the same in both.
fn check_rotation_support(support_a: &Surface, top: &Surface, rim: &Curve, w: f64) {
    let chord = fold_convex(support_a, top, rim, [w, w]).expect("folds");
    check_chord(&chord, [support_a, top], [w, w], &AROUND, 1e-10);
    let round = Surface::blend(
        &support(support_a, NormalSide::Negative),
        &support(top, NormalSide::Negative),
        &section(w),
        rim,
        0.0,
        TAU,
        true,
        SEEDS,
    )
    .expect("folds");
    check_contacts_of_round(&chord, &round, &AROUND);
    let unequal = fold_convex(support_a, top, rim, [w, 1.5 * w]).expect("folds");
    check_chord(&unequal, [support_a, top], [w, 1.5 * w], &AROUND, 1e-10);
}

#[test]
fn edge_case_10_supports_about_the_axis_take_the_nearer_of_two_meetings_as_a_round_does() {
    // The cap of a sphere of radius 8 about the origin cut by the plane z = 3.
    let h: f64 = 3.0;
    let (big, top_at) = (8.0, Vec3::new(0.0, 0.0, h));
    let ball = Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        big,
    ));
    let top = plane(top_at, Vec3::Z);
    let rim = Curve::Circle(Circle::new(
        Frame::new(top_at, Vec3::Z, Vec3::X).expect("frame"),
        sqrt(big * big - h * h),
    ));
    check_rotation_support(&ball, &top, &rim, 0.5);
    // A torus cut at a latitude of its outside.
    let (major, minor, latitude): (f64, f64, f64) = (10.0, 3.0, 0.6);
    let z = minor * sin(latitude);
    let torus = Surface::Torus(Torus::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        major,
        minor,
    ));
    let top_at = Vec3::new(0.0, 0.0, z);
    let top = plane(top_at, Vec3::Z);
    let rim = Curve::Circle(Circle::new(
        Frame::new(top_at, Vec3::Z, Vec3::X).expect("frame"),
        major + minor * cos(latitude),
    ));
    check_rotation_support(&torus, &top, &rim, 0.5);
    // A cone narrowing towards its flat top, with the normal outward.
    let top_at = Vec3::new(0.0, 0.0, 4.0);
    let cone = Surface::Cone(Cone::new(
        Frame::new(top_at, -Vec3::Z, Vec3::X).expect("frame"),
        6.0,
        0.4,
    ));
    let top = plane(top_at, Vec3::Z);
    let rim = Curve::Circle(Circle::new(Frame::new(top_at, Vec3::Z, Vec3::X).expect("frame"), 6.0));
    check_rotation_support(&cone, &top, &rim, 0.5);
}

#[test]
fn edge_case_11_contact_points_on_each_other_fail_cleanly() {
    // A cylinder of radius 4 touching a plane along a generator: the offsets touch where the feet fall into the
    // edge. There is no chord, and no direction to normalize.
    let radius = 4.0;
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::new(0.0, 0.0, radius), Vec3::X, Vec3::Y).expect("frame"),
        radius,
    ));
    let touching = plane(Vec3::ZERO, Vec3::Z);
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let b = Surface::blend(
        &support(&cylinder, NormalSide::Negative),
        &support(&touching, NormalSide::Positive),
        &chamfer(1.0, 1.0),
        &edge,
        0.0,
        5.0,
        true,
        SEEDS,
    );
    assert_eq!(b, Err(BlendSurfaceError::TooNarrow(0.0)));
}

#[test]
fn a_chamfer_that_does_not_fold_is_procedural_and_with_a_varying_course_refused_visibly() {
    let (left, right, line) = opened_planes(FRAC_PI_2);
    let refused = Err(BlendSurfaceError::Unsupported);
    // The caller does not say the edge lies on the supports.
    let not_on = Surface::blend(
        &support(&left, NormalSide::Negative),
        &support(&right, NormalSide::Negative),
        &chamfer(1.0, 1.0),
        &line,
        0.0,
        5.0,
        false,
        SEEDS,
    )
    .expect("a chord between two planes");
    assert!(matches!(&not_on.surface, Surface::Blend(b) if b.is_chord()));
    assert_eq!(not_on.radius(), None);
    // A course that varies.
    let growing = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 });
    let varying = Surface::blend(
        &support(&left, NormalSide::Negative),
        &support(&right, NormalSide::Negative),
        &Arc::new(BlendSection::Chamfer(growing, Law::Constant(1.0))),
        &line,
        0.0,
        5.0,
        true,
        SEEDS,
    );
    assert_eq!(varying, refused);
    // The constructor of the procedural surface itself.
    let direct = BlendSurface::new(
        support(&left, NormalSide::Negative),
        support(&right, NormalSide::Negative),
        Arc::new(BlendSection::Chamfer(
            Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 2.0 }),
            Law::Constant(1.0),
        )),
        line,
        0.0,
        5.0,
        SEEDS,
    );
    assert_eq!(direct.err(), Some(BlendSurfaceError::Unsupported));
}

/// The example of [`Blended::place_scale_from`]: a folded chord against a procedural one between the same planes, and a
/// round against itself.
#[test]
fn a_folded_chord_scales_the_places_of_a_procedural_one_by_the_ratio_of_their_widths() {
    let plane = |n: Vec3| {
        Surface::Plane(Plane::new(
            Frame::new(Vec3::ZERO, n, n.any_perpendicular()).expect("frame"),
        ))
    };
    let (front, top) = (plane(-Vec3::Y), plane(Vec3::Z));
    let edge = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let blend = |section: BlendSection, folds: bool| {
        Surface::blend(
            &BlendSupport::Surface(front.clone(), NormalSide::Negative),
            &BlendSupport::Surface(top.clone(), NormalSide::Negative),
            &Arc::new(section),
            &edge,
            0.0,
            5.0,
            folds,
            BlendStart::Edge([
                front.uv_of(Vec3::ZERO, Vec2::ZERO).expect("a plane"),
                top.uv_of(Vec3::ZERO, Vec2::ZERO).expect("a plane"),
            ]),
        )
        .expect("both fit between two perpendicular planes")
    };
    let chamfer = || BlendSection::Chamfer(Law::Constant(1.0), Law::Constant(1.0));
    let (folded, procedural) = (blend(chamfer(), true), blend(chamfer(), false));
    assert!((folded.place_scale_from(&procedural) - sqrt(2.0) / 2.0).abs() < 1e-12);
    let round = blend(BlendSection::circular(Law::Constant(1.0)), true);
    assert_eq!(round.place_scale_from(&round), 1.0);
}

/// How far the cross section through a point of a blend surface may lie from the u the point was evaluated at: Newton
/// stops at a hundredth of the accuracy of the fit, a length, and the cross sections of these blends move by about a
/// millimetre or more per unit of u.
const SECTION_THROUGH_U: f64 = 1e-7;

/// The blend surface of `section` between `left` and `right` along `edge` over [t0, t1], started at the edge, as a
/// blend.
fn procedural(
    left: (&Surface, NormalSide),
    right: (&Surface, NormalSide),
    section: Arc<BlendSection>,
    edge: &Curve,
    (t0, t1): (f64, f64),
) -> Blended {
    let start = BlendStart::Edge(seeds(left.0, right.0, edge, t0));
    let surface = BlendSurface::new(
        BlendSupport::Surface(left.0.clone(), left.1),
        BlendSupport::Surface(right.0.clone(), right.1),
        section,
        edge.clone(),
        t0,
        t1,
        start,
    )
    .expect("a cross section everywhere");
    Blended::new(surface).expect("a cross section at the start")
}

/// Blend surfaces whose cross sections move in every way, with places u inside their ranges: along the edge of a box
/// with a constant radius, a growing radius and a chamfer; along the rim of a cylinder; and along the rim of a hole in
/// a round (both supports curved, the edge an intersection curve) with a constant radius and a chamfer.
fn moving_blends() -> Vec<(&'static str, Blended, Vec<f64>)> {
    let (front, top, edge) = box_parts();
    let (mantle, rim_top, rim) = rim_parts();
    let (round, hole, hole_rim) = round_and_hole();
    let negative = NormalSide::Negative;
    let growing = circular(Law::linear(
        Sample { at: 0.0, value: 1.0 },
        Sample { at: 1.0, value: 3.0 },
    ));
    let on_box = |section| procedural((&front, negative), (&top, negative), section, &edge, (0.0, 10.0));
    let on_hole = |section| {
        procedural(
            (&round, negative),
            (&hole, NormalSide::Positive),
            section,
            &hole_rim,
            (0.0, 44.0),
        )
    };
    let along_box = vec![1.0, 5.0, 9.0];
    let along_hole = vec![3.0, 20.0, 41.0];
    vec![
        ("box, r = 2", on_box(section(2.0)), along_box.clone()),
        ("box, r from 1 to 3", on_box(growing), along_box.clone()),
        ("box, chamfer 1 and 2", on_box(chamfer(1.0, 2.0)), along_box),
        (
            "rim, r = 1",
            procedural(
                (&mantle, negative),
                (&rim_top, negative),
                section(1.0),
                &rim,
                (0.0, 2.0),
            ),
            vec![0.3, 1.0, 1.7],
        ),
        ("hole, r = 1", on_hole(section(1.0)), along_hole.clone()),
        ("hole, chamfer 0.8", on_hole(chamfer(0.8, 0.8)), along_hole),
    ]
}

#[test]
fn the_cross_section_through_a_point_of_a_blend_surface_is_the_u_it_lies_at() {
    // Every point of the cross curve at u, between the contact points and beyond them, and every point of the plane
    // of that cross section off the surface gives u back. The plane of the edge at u holds the centre of the ball but
    // not the circle where the ball does not move along the edge: the shoulder of the growing radius lay up to 0.23
    // off in u, the band along the rim of the hole up to 0.09.
    for (name, b, us) in moving_blends() {
        let (vl, vr) = b.contact_places();
        let (lo, hi) = b.section_range();
        let beyond_band = (vr - vl) / 4.0;
        let (t0, t1) = b.procedural().expect("a blend surface").range();
        let middle = (t0 + t1) / 2.0;
        for u in us {
            let circle = b.procedural().expect("a blend surface").circle(u);
            for v in [vl, (vl + vr) / 2.0, vr, vl - beyond_band, vr + beyond_band] {
                assert!(lo <= v && v <= hi, "{name}: the place {v} lies on the cross section");
                let s = b.on_surface(u, v);
                let p = b.surface.eval(s.x, s.y);
                // From beside u and from the middle of the edge, as the operation asks for a piece.
                for near in [u + 0.3, middle] {
                    let section = b
                        .section_through(p, near)
                        .expect("a cross section through a point of the blend");
                    assert!(
                        (section - u).abs() < SECTION_THROUGH_U,
                        "{name}: the point at ({u}, {v}) lies on the cross section at {section}, from {near}"
                    );
                }
                // Points of the plane off the surface: outwards from the centre of the circle, and along its axis Y.
                for off in [p + (p - circle.centre) * 0.5, p + circle.y * 0.5] {
                    let section = b
                        .section_through(off, u - 0.3)
                        .expect("a cross section through a point of its plane");
                    assert!(
                        (section - u).abs() < SECTION_THROUGH_U,
                        "{name}: a point of the plane at {u} beside ({u}, {v}) lies on the cross section at {section}"
                    );
                }
            }
        }
    }
}

#[test]
fn the_ball_through_its_centre_is_the_cross_section_through_it() {
    // The centre of the ball at u lies in the plane of the edge at u, which the ball is found by; it is also the
    // centre of the circle of the cross section at u, the great circle of the ball through its contact points, for a
    // growing radius as for a constant one, within the accuracy of the fit. Its plane holds the centre, so the cross
    // section through the centre lies at u: between the planes of a box the ball of a growing radius moves along the
    // edge, and its cross sections lie across it.
    for (name, b, us) in moving_blends() {
        let surface = b.procedural().expect("a blend surface");
        for u in us {
            let centre = b.centre_at(u);
            let ball = b
                .ball_through(centre, u + 0.3)
                .expect("the foot of the centre on the edge");
            assert!(
                (ball - u).abs() < SECTION_THROUGH_U,
                "{name}: the ball at {u} lies at {ball}"
            );
            let section = b
                .section_through(centre, u + 0.3)
                .expect("a cross section through the centre");
            assert!(
                (section - u).abs() < 1e-5,
                "{name}: the cross section through the centre at {u} lies at {section}"
            );
            if !surface.section().is_chord() {
                let along = surface.circle(u);
                assert!(
                    centre.dist(along.centre) <= 2.0 * FIT_ACCURACY,
                    "{name}: the circle lies off the centre at {u} by {}",
                    centre.dist(along.centre)
                );
            }
        }
    }
}

#[test]
fn the_cross_section_through_a_point_beyond_the_data_of_a_blend_surface_ends_with_them() {
    // The round of radius 2 of the edge of a box over [0, 10] has data over its edge alone: the plane through a point
    // at x = 12 lies beyond them, and the surface holds no cross section there until it is extended, as far as the
    // range grown by the length of the edge, [−10, 20]. A point at x = 25 lies beyond that range.
    let (front, top, edge) = box_parts();
    let negative = NormalSide::Negative;
    let b = procedural((&front, negative), (&top, negative), section(2.0), &edge, (0.0, 10.0));
    let p = |x: f64| Vec3::new(x, 1.0, 9.0);
    assert_eq!(
        b.section_through(p(12.0), 5.0),
        Err(SectionThroughError::Ends(DomainLimit::EndOfData))
    );
    let wider = b.extended(-10.0, 30.0, RowsBeyond::Proven);
    let u = wider
        .section_through(p(12.0), 5.0)
        .expect("a cross section on the extension");
    assert!((u - 12.0).abs() < SECTION_THROUGH_U, "{u}");
    assert_eq!(
        wider.section_through(p(25.0), 5.0),
        Err(SectionThroughError::Solve(SolveError::Beyond))
    );
    // Up to the linear resolution beyond the end of the data the point lies on the cross section at the end, which
    // Newton held there does not reach by its target.
    let (_, end) = b.procedural().expect("a blend surface").data_range();
    for share in [2.25e-3, 0.5, 0.9] {
        assert_eq!(
            b.section_through(p(end + share * LINEAR_RESOLUTION), 5.0),
            Ok(end),
            "{share} of the resolution beyond the end"
        );
    }
}

#[test]
fn the_cross_section_through_a_point_holds_it_in_front_of_its_plane_only() {
    // The procedural round of radius 1 of the rim of a disc of radius 5, extended half a turn beyond both ends: its
    // planes turn about the axis, and the centres of its balls run on the circle of radius 4 at the height 2. A point
    // at the angle 0.3 lies in the plane at 0.3 + π too, behind the axis, where that plane holds the cross section of
    // the other side: from a start beside it Newton finds that plane, and the point has no cross section there. A point
    // on the axis lies in every plane, on the line about which they turn, and in front of none.
    let (mantle, top, rim) = rim_parts();
    let negative = NormalSide::Negative;
    let b = procedural((&mantle, negative), (&top, negative), section(1.0), &rim, (0.0, PI)).extended(
        -PI,
        2.0 * PI,
        RowsBeyond::Proven,
    );
    let p = Vec3::new(4.0 * cos(0.3), 4.0 * sin(0.3), 2.5);
    let u = b.section_through(p, 0.2).expect("the cross section in front");
    assert!((u - 0.3).abs() < SECTION_THROUGH_U, "{u}");
    assert_eq!(
        b.section_through(p, 0.3 + PI - 1e-3),
        Err(SectionThroughError::Solve(SolveError::NotConverged))
    );
    assert_eq!(
        b.section_through(Vec3::new(0.0, 0.0, 2.5), 0.3),
        Err(SectionThroughError::Solve(SolveError::NotConverged))
    );
}
