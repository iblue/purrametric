use super::*;
use crate::CurveEval;
use crate::circle::Circle;
use crate::cylinder::Cylinder;
use crate::extrusion::ExtrusionSurface;
use crate::frame::Frame;
use crate::knots::KnotVector;
use crate::line::Line;
use crate::loft_surface::{LoftBlend, LoftSection, LoftSurface, SectionMap};
use crate::nurbs::NurbsCurve;
use crate::sweep_surface::{SweepSurface, Twist};
use crate::test_support::*;

fn frame() -> Frame {
    Frame::new(Vec3::new(0.5, -1.0, 0.25), Vec3::Z, Vec3::X).expect("not parallel")
}

/// A planar cubic in the plane z = 0.25 with two knot intervals: a gentle S, 12 long, whose third derivative jumps at
/// its knot 0.5.
fn spine() -> Curve {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.25),
        Vec3::new(3.0, 0.5, 0.25),
        Vec3::new(6.0, -0.5, 0.25),
        Vec3::new(9.0, 0.6, 0.25),
        Vec3::new(12.0, 0.0, 0.25),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

/// A wall swept along the spine with a twist: a line along the normal of the plane of the spine, 0.4 beside the spine
/// at v = 0.3, turned by 0.15 per length. Its second derivatives jump across v = 0.5, where those of the third order of
/// the spine do.
fn twisted_wall() -> Surface {
    let spine = spine();
    let at = 0.3;
    let tangent = spine.derivative(at).normalized().expect("a tangent");
    let beside = Vec3::Z.cross(tangent);
    let profile = Curve::Line(Line::new(spine.eval(at) + beside * 0.4, Vec3::Z));
    Surface::Sweep(Arc::new(SweepSurface::new(
        profile,
        spine,
        Vec3::Z,
        at,
        Twist::Rate(0.15),
    )))
}

/// A tube of radius 0.5 swept along the spine: periodic in u, the angle about the spine.
fn tube() -> Surface {
    let spine = spine();
    let at = 0.3;
    let tangent = spine.derivative(at).normalized().expect("a tangent");
    let circle = Frame::new(spine.eval(at), tangent, Vec3::Z).expect("not parallel");
    Surface::Sweep(Arc::new(SweepSurface::new(
        Curve::Circle(Circle::new(circle, 0.5)),
        spine,
        Vec3::Z,
        at,
        Twist::Rate(0.0),
    )))
}

/// A cubic in the plane z = 0, bent both ways, extruded along a direction oblique to that plane.
fn extruded_wave() -> Surface {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 1.5, 0.0),
        Vec3::new(2.0, -1.0, 0.0),
        Vec3::new(3.0, 0.5, 0.0),
    ];
    let profile = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ));
    let direction = Vec3::new(0.3, 0.2, 1.0).normalized().expect("not zero");
    Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, direction)))
}

/// The box of the wall within which the straight surface is the wall, reaching across the knot of its spine.
fn wall_box() -> Box2 {
    Box2::new(Vec2::new(-0.4, 0.3), Vec2::new(0.4, 0.7))
}

/// The box of the extruded wave.
fn wave_box() -> Box2 {
    Box2::new(Vec2::new(0.2, -0.5), Vec2::new(0.7, 1.0))
}

fn straight(base: Surface, over: Box2) -> StraightSurface {
    StraightSurface::beside(base, over).expect("a base that runs on straight")
}

/// The two bases with their boxes.
fn bases() -> [(Surface, Box2); 2] {
    [(twisted_wall(), wall_box()), (extruded_wave(), wave_box())]
}

/// Places inside the box, before and beyond it in u, in v, and beyond each corner, each farther than the step of the
/// difference quotients from the rim.
fn places(over: Box2) -> Vec<Vec2> {
    let (lo, hi) = (over.min, over.max);
    let size = hi - lo;
    let us = [lo.x - 0.4 * size.x, lo.x + 0.3 * size.x, hi.x + 0.6 * size.x];
    let vs = [lo.y - 0.5 * size.y, lo.y + 0.7 * size.y, hi.y + 0.3 * size.y];
    us.iter()
        .flat_map(|&u| vs.iter().map(move |&v| Vec2::new(u, v)))
        .collect()
}

/// S(u, v) by the definition: B + a · B_u + b · B_v + a · b · B_uv at the nearest place of the box.
fn by_definition(base: &Surface, over: Box2, uv: Vec2) -> Vec3 {
    let c = over.held(uv);
    let (a, b) = (uv.x - c.x, uv.y - c.y);
    let d = base.derivatives(c.x, c.y, 2);
    d.at(0, 0) + d.at(1, 0) * a + d.at(0, 1) * b + d.at(1, 1) * (a * b)
}

#[test]
fn inside_the_box_it_is_the_base() {
    for (base, over) in bases() {
        let s = straight(base.clone(), over);
        let (lo, hi) = (over.min, over.max);
        for uv in [
            over.center(),
            lo,
            hi,
            Vec2::new(lo.x, hi.y),
            Vec2::new(0.5 * (lo.x + hi.x), hi.y),
        ] {
            assert_eq!(s.eval(uv.x, uv.y), base.eval(uv.x, uv.y), "at {uv:?}");
            assert_eq!(s.normal(uv.x, uv.y), base.normal(uv.x, uv.y), "at {uv:?}");
            assert_eq!(s.area_density(uv.x, uv.y), base.area_density(uv.x, uv.y));
            check_same_derivatives(
                &s.derivatives(uv.x, uv.y, MAX_DERIVATIVE_ORDER),
                &base.derivatives(uv.x, uv.y, MAX_DERIVATIVE_ORDER),
                "inside the box",
            );
        }
        let inside = Box2::new(lo + (hi - lo) * 0.25, hi - (hi - lo) * 0.25);
        assert_eq!(s.bounding_box(inside), base.bounding_box(inside));
        assert_eq!(s.normal_cone(inside), base.normal_cone(inside));
        assert_eq!(s.derivative_bounds(inside), base.derivative_bounds(inside));
        assert_eq!(
            s.higher_derivative_bounds(inside),
            base.higher_derivative_bounds(inside)
        );
        assert_eq!(s.derivative_enclosures(inside), base.derivative_enclosures(inside));
    }
}

#[test]
fn the_derivatives_and_the_area_density_together_are_each_of_them_inside_and_beyond_the_box() {
    for (base, over) in bases() {
        let s = straight(base, over);
        for uv in places(over).into_iter().chain([over.center()]) {
            let (d, density) = s.derivatives_and_area_density(uv.x, uv.y);
            assert_eq!(d, s.derivatives(uv.x, uv.y, 1), "at {uv:?}");
            assert_eq!(density, s.area_density(uv.x, uv.y), "at {uv:?}");
        }
    }
}

#[test]
fn beyond_the_box_the_points_are_those_of_the_definition() {
    for (base, over) in bases() {
        let s = straight(base.clone(), over);
        for uv in places(over) {
            let expected = by_definition(&base, over, uv);
            assert!(same_vector(s.eval(uv.x, uv.y), expected), "at {uv:?}");
            assert!(same_vector(s.derivatives(uv.x, uv.y, 2).at(0, 0), expected));
        }
    }
    // Beyond a side across which the base bends it is not the base: the wall bends along its spine, in v, the wave
    // along its profile, in u.
    for (base, over, beyond) in [
        (twisted_wall(), wall_box(), Vec2::new(0.0, 0.9)),
        (extruded_wave(), wave_box(), Vec2::new(1.0, 0.3)),
    ] {
        let s = straight(base.clone(), over);
        assert!(!same_vector(s.eval(beyond.x, beyond.y), base.eval(beyond.x, beyond.y)));
    }
}

#[test]
fn beyond_a_side_the_parameter_lines_across_it_run_along_their_tangents_and_beyond_a_corner_both_do() {
    let (base, over) = (twisted_wall(), wall_box());
    let s = straight(base, over);
    let (u, v) = (over.max.x + 0.3, 0.45);
    let d = s.derivatives(u, v, MAX_DERIVATIVE_ORDER);
    for (i, j) in [(2, 0), (3, 0), (2, 1)] {
        assert_eq!(d.at(i, j), Vec3::ZERO, "∂u^{i} ∂v^{j} beyond in u");
    }
    let corner = s.derivatives(over.max.x + 0.3, over.min.y - 0.2, MAX_DERIVATIVE_ORDER);
    for (i, j) in [(2, 0), (0, 2), (2, 1), (1, 2), (3, 0), (0, 3)] {
        assert_eq!(corner.at(i, j), Vec3::ZERO, "∂u^{i} ∂v^{j} beyond a corner");
    }
    assert!(corner.at(1, 1).length() > 0.0, "the twist of the base");
}

#[test]
fn the_surface_is_c1_across_the_rim_of_the_box() {
    // The second derivatives are of the order 1, so a step ε apart the points and the first derivatives differ by a
    // few ε.
    let epsilon = 1e-7;
    let close = |a: Vec3, b: Vec3| a.dist(b) < 1e3 * epsilon;
    for (base, over) in bases() {
        let s = straight(base, over);
        let (lo, hi) = (over.min, over.max);
        let rims = [
            (Vec2::new(hi.x, 0.5 * (lo.y + hi.y)), Vec2::X),
            (Vec2::new(lo.x, 0.4 * lo.y + 0.6 * hi.y), Vec2::X),
            (Vec2::new(0.5 * (lo.x + hi.x), hi.y), Vec2::Y),
            (Vec2::new(0.3 * lo.x + 0.7 * hi.x, lo.y), Vec2::Y),
            // The line between the region beyond the side in u and that beyond the corner.
            (Vec2::new(hi.x + 0.3, hi.y), Vec2::Y),
            (Vec2::new(lo.x - 0.2, lo.y), Vec2::Y),
            (Vec2::new(hi.x, hi.y + 0.4), Vec2::X),
        ];
        for (at, across) in rims {
            let (p, q) = (at - across * epsilon, at + across * epsilon);
            let (a, b) = (s.derivatives(p.x, p.y, 1), s.derivatives(q.x, q.y, 1));
            for (i, j) in [(0, 0), (1, 0), (0, 1)] {
                assert!(close(a.at(i, j), b.at(i, j)), "({i}, {j}) across {at:?}");
            }
            assert!(
                close(s.normal(p.x, p.y), s.normal(q.x, q.y)),
                "the normal across {at:?}"
            );
        }
    }
}

#[test]
fn derivatives_match_differences() {
    for (base, over) in bases() {
        let s = straight(base, over);
        for uv in places(over) {
            check_surface_derivatives(&s, uv.x, uv.y);
        }
    }
}

/// Regions inside the box, beyond each side, beyond a corner, across one end, across two and over all nine parts.
fn regions(over: Box2) -> Vec<Box2> {
    let (lo, hi) = (over.min, over.max);
    let size = hi - lo;
    let at = |fu: f64, fv: f64| Vec2::new(lo.x + fu * size.x, lo.y + fv * size.y);
    let region = |a: Vec2, b: Vec2| Box2::new(a, b);
    vec![
        region(at(0.2, 0.3), at(0.7, 0.8)),
        region(at(1.1, 0.2), at(1.6, 0.9)),
        region(at(-0.7, 0.1), at(-0.05, 0.6)),
        region(at(0.2, 1.05), at(0.8, 1.5)),
        region(at(0.1, -0.6), at(0.9, -0.2)),
        region(at(1.2, 1.1), at(1.6, 1.7)),
        region(at(-0.5, -0.5), at(-0.1, -0.1)),
        region(at(0.6, 0.2), at(1.4, 0.7)),
        region(at(0.3, 0.6), at(0.8, 1.4)),
        region(at(0.6, 0.6), at(1.3, 1.3)),
        region(at(-0.3, -0.3), at(1.3, 1.3)),
    ]
}

#[test]
fn boxes_cones_and_extents_hold_every_point_and_normal() {
    for (base, over) in bases() {
        let s = straight(base, over);
        for region in regions(over) {
            check_surface_bounds(&s, region);
        }
    }
}

/// The largest angle of the normals at a grid over `region` from `axis`.
fn sampled_angle(s: &StraightSurface, region: Box2, axis: Vec3) -> f64 {
    let n = 10;
    let (lo, size) = (region.min, region.max - region.min);
    (0..=n)
        .flat_map(|i| (0..=n).map(move |j| (i, j)))
        .map(|(i, j)| {
            let uv = lo + Vec2::new(size.x * i as f64, size.y * j as f64) * (1.0 / n as f64);
            s.normal(uv.x, uv.y).angle(axis)
        })
        .fold(0.0, f64::max)
}

#[test]
fn beyond_a_side_the_box_and_the_cone_are_not_much_wider_than_the_surface() {
    let (base, over) = (twisted_wall(), wall_box());
    let s = straight(base, over);
    let side = Box2::new(Vec2::new(0.45, 0.35), Vec2::new(0.6, 0.45));
    check_surface_box_is_tight(&s, side, 0.05);
    let cone = s.normal_cone(side);
    assert!(
        cone.half_angle() < 2.5 * sampled_angle(&s, side, cone.axis()),
        "{cone:?}"
    );
    // Beyond a corner the hulls of the values at its corners: exact up to the rounding.
    let corner = Box2::new(Vec2::new(0.45, 0.75), Vec2::new(0.6, 0.85));
    check_surface_box_is_tight(&s, corner, 1e-9);
    let cone = s.normal_cone(corner);
    assert!(
        cone.half_angle() < 1.01 * sampled_angle(&s, corner, cone.axis()),
        "{cone:?}"
    );
}

#[test]
fn the_bounds_of_the_derivatives_hold() {
    for (base, over) in bases() {
        let s = straight(base.clone(), over);
        for region in regions(over) {
            check_surface_derivative_bounds(&s, region, Vec2::new(3.0, 3.0));
            // The wall has no higher bounds across the knot of its spine at v = 0.5, nor beyond the box over it.
            match s.higher_derivative_bounds(region) {
                Some(_) => check_higher_derivative_bounds(&s, region),
                None => assert!(
                    base.higher_derivative_bounds(s.clamped(region)).is_none(),
                    "over {region:?}"
                ),
            }
        }
    }
}

#[test]
fn beyond_the_box_the_third_derivatives_are_bounded_and_across_its_end_only_those_whose_second_ones_jump_are_not() {
    let (base, over) = (extruded_wave(), wave_box());
    let s = straight(base, over);
    let beyond_u = Box2::new(Vec2::new(0.8, 0.0), Vec2::new(1.0, 0.5));
    let b = s.higher_derivative_bounds(beyond_u).expect("bounds");
    assert!(b.third.iter().all(|x| x.is_finite()), "{b:?}");
    assert!(!b.fourth[0].is_finite() && b.fourth[1].is_finite(), "{b:?}");
    let corner = Box2::new(Vec2::new(0.8, 1.2), Vec2::new(1.0, 1.5));
    let b = s.higher_derivative_bounds(corner).expect("bounds");
    assert!(b.third.iter().chain(&b.fourth).all(|x| x.value() == 0.0), "{b:?}");
    // Across the end in u S_uu jumps: |∂u³ S| has no bound, the others have, the fourth ones none.
    let across = Box2::new(Vec2::new(0.6, 0.0), Vec2::new(0.8, 0.5));
    let b = s.higher_derivative_bounds(across).expect("bounds");
    assert!(
        !b.third[3].is_finite() && b.third[..3].iter().all(|x| x.is_finite()),
        "{b:?}"
    );
    assert!(b.fourth.iter().all(|x| !x.is_finite()), "{b:?}");
    // A region that ends at the end of the box up to the rounding lies on one side of it.
    let touching = Box2::new(Vec2::new(0.7 - 1e-17, 0.0), Vec2::new(0.9, 0.5));
    let b = s.higher_derivative_bounds(touching).expect("bounds");
    assert!(b.third.iter().all(|x| x.is_finite()), "{b:?}");
}

#[test]
fn a_straight_surface_is_approximated_by_taylor_patches_beyond_its_box() {
    let s = Surface::Straight(Arc::new(straight(extruded_wave(), wave_box())));
    for region in [
        Box2::new(Vec2::new(0.8, 0.0), Vec2::new(1.0, 0.5)),
        Box2::new(Vec2::new(0.8, 1.2), Vec2::new(1.0, 1.5)),
        Box2::new(Vec2::new(0.3, 0.2), Vec2::new(0.5, 0.5)),
    ] {
        check_approximation(&s, region);
    }
}

#[test]
fn a_periodic_direction_is_not_straightened() {
    let base = tube();
    assert!(base.periods().0.is_some() && base.periods().1.is_none());
    let s = straight(base.clone(), Box2::new(Vec2::new(0.5, 0.3), Vec2::new(1.0, 0.6)));
    assert_eq!(s.over().min.x, 0.0);
    assert_eq!(Some(s.over().max.x), base.periods().0);
    // Beyond the range of u that was asked the surface is the base; beyond the box in v it runs straight.
    for u in [-2.0, 0.2, 3.0, 9.0] {
        assert_eq!(s.eval(u, 0.45), base.eval(u, 0.45), "at u = {u}");
        let beyond = Vec2::new(u, 0.8);
        let expected = by_definition(&base, Box2::new(Vec2::new(u, 0.3), Vec2::new(u, 0.6)), beyond);
        assert!(same_vector(s.eval(beyond.x, beyond.y), expected), "at u = {u}");
        check_surface_derivatives(&s, u, 0.8);
    }
    assert_eq!(s.periods(), base.periods());
    check_surface_bounds(&s, Box2::new(Vec2::new(-1.0, 0.5), Vec2::new(2.0, 0.9)));
    // Across u only the seams of the tube; across v the ends of the box.
    let lines = s.singularities(Box2::new(Vec2::new(0.0, 0.2), Vec2::new(7.0, 0.7)));
    assert!(
        lines
            .iter()
            .all(|line| line.axis == ParameterAxis::U || line.kind == SingularityKind::Seam),
        "{lines:?}"
    );
    let end = Singularity::new(ParameterAxis::U, 0.6, SingularityKind::Joint(C1_JOINT_ORDER));
    assert!(lines.contains(&end), "{lines:?}");
}

#[test]
fn similar_and_transformed_commute_with_evaluation() {
    for (base, over) in bases() {
        let s = straight(base, over);
        for uv in places(over) {
            check_surface_transform(&s, &motion(), uv.x, uv.y);
            check_surface_transform(&s, &reflection(), uv.x, uv.y);
        }
    }
}

#[test]
fn the_constructor_refuses_the_analytic_surfaces_those_without_fourth_derivatives_and_those_with_a_pole() {
    let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0));
    let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
    assert!(StraightSurface::beside(cylinder, region).is_none());
    // A quarter circle as a rational quadratic has no fourth derivative in closed form.
    let w = std::f64::consts::FRAC_1_SQRT_2;
    let knots = KnotVector::new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(1.0, 1.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
    ];
    let rational = Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, vec![1.0, w, 1.0]).expect("regular"),
    ));
    let extruded = Surface::Extrusion(Arc::new(ExtrusionSurface::new(rational, Vec3::Z)));
    assert!(!extruded.has_fourth_derivatives());
    assert!(StraightSurface::beside(extruded, region).is_none());
    // A cone of lines from a circle to a point: a pole at the node of the point.
    let quarter = {
        let map = SectionMap::Affine {
            t_start: 0.0,
            t_end: std::f64::consts::FRAC_PI_2,
        };
        LoftSection::new(Curve::Circle(Circle::new(frame(), 2.0)), map)
    };
    let apex = LoftSection::of_point(Vec3::new(0.5, -1.0, 2.0));
    let cone = Surface::Loft(Arc::new(LoftSurface::new(
        vec![quarter, apex],
        LoftBlend::new(&[0.0, 1.0]),
    )));
    assert!(cone.has_fourth_derivatives() && !cone.poles().is_empty());
    assert!(StraightSurface::beside(cone, Box2::new(Vec2::new(0.2, 0.2), Vec2::new(0.8, 0.8))).is_none());
}

#[test]
#[should_panic(expected = "a finite box that is not empty")]
fn an_unbounded_box_is_a_violated_precondition() {
    let _ = StraightSurface::beside(extruded_wave(), Box2::unbounded());
}

#[test]
fn the_straight_continuation_of_a_straight_surface_is_that_of_its_base_beside_the_box_clamped_into_its_box() {
    let (base, over) = (extruded_wave(), wave_box());
    let inner = Surface::Straight(Arc::new(straight(base.clone(), over)));
    // Over the end of the inner box in u, and beyond it in v.
    let outer = Box2::new(Vec2::new(0.5, 1.2), Vec2::new(1.1, 1.6));
    let nested = straight(inner.clone(), outer);
    let clamped = Box2::new(Vec2::new(0.5, 1.0), Vec2::new(0.7, 1.0));
    assert_eq!(nested, straight(base.clone(), clamped));
    // The general case: the definition on the inner straight surface as the base.
    for uv in places(outer).into_iter().chain(places(over)) {
        let expected = by_definition(&inner, outer, uv);
        assert!(same_vector(nested.eval(uv.x, uv.y), expected), "at {uv:?}");
    }
}

#[test]
fn the_ends_of_the_box_are_joints_and_beyond_them_the_joints_of_the_base_are_one_order_lower() {
    let (base, over) = (twisted_wall(), wall_box());
    let s = straight(base.clone(), over);
    let knot = Singularity::new(ParameterAxis::U, 0.5, SingularityKind::Joint(C1_JOINT_ORDER));
    assert!(
        base.singularities(over).contains(&knot),
        "the knot of the spine is a joint of the wall"
    );
    let ends = [
        Singularity::new(ParameterAxis::U, 0.3, SingularityKind::Joint(C1_JOINT_ORDER)),
        Singularity::new(ParameterAxis::U, 0.7, SingularityKind::Joint(C1_JOINT_ORDER)),
        Singularity::new(ParameterAxis::V, -0.4, SingularityKind::Joint(C1_JOINT_ORDER)),
        Singularity::new(ParameterAxis::V, 0.4, SingularityKind::Joint(C1_JOINT_ORDER)),
    ];
    let around = Box2::new(Vec2::new(-0.4, 0.2), Vec2::new(0.4, 0.8));
    let lines = s.singularities(around);
    for line in ends.iter().chain([&knot]) {
        assert!(lines.contains(line), "{line:?} in {lines:?}");
    }
    // Beyond the box in u, S_v = B_v + a · B_uv at the end of the box, and B_uv is a derivative of the second order
    // of the wall, which may jump across the knot: there the first ones may jump. They do by the distance times the
    // jump of the twist.
    let wider = Box2::new(Vec2::new(-0.4, 0.2), Vec2::new(1.0, 0.8));
    let kink = Singularity::new(ParameterAxis::U, 0.5, SingularityKind::Joint(1));
    assert!(s.singularities(wider).contains(&kink), "{:?}", s.singularities(wider));
    let step = 1e-9;
    let (below, above) = (s.derivatives(0.9, 0.5 - step, 1), s.derivatives(0.9, 0.5 + step, 1));
    let (twist_below, twist_above) = (
        base.derivatives(0.4, 0.5 - step, 2),
        base.derivatives(0.4, 0.5 + step, 2),
    );
    let jump = (twist_above.at(1, 1) - twist_below.at(1, 1)) * 0.5;
    assert!((above.at(0, 1) - below.at(0, 1) - jump).length() < 1e-6);
    // Over a region beyond the box away from its ends, no line of the box.
    let away = Box2::new(Vec2::new(0.6, 0.35), Vec2::new(0.9, 0.45));
    assert!(s.singularities(away).is_empty());
}

#[test]
fn the_spans_end_at_the_ends_of_the_box_and_beyond_it_are_one_span() {
    let (base, over) = (twisted_wall(), wall_box());
    let s = straight(base.clone(), over);
    let region = Box2::new(Vec2::new(-1.0, 0.1), Vec2::new(0.2, 0.9));
    let (us, vs) = s.spans(region);
    let (_, base_vs) = base.spans(Box2::new(Vec2::new(-0.4, 0.3), Vec2::new(0.2, 0.7)));
    assert_eq!(us.first(), Some(&-1.0));
    assert!(
        us.contains(&-0.4) && !us.iter().any(|&u| u < -0.4 && u > -1.0),
        "{us:?}"
    );
    assert_eq!((vs[0], vs[vs.len() - 1]), (0.1, 0.9));
    for v in &base_vs[1..base_vs.len() - 1] {
        assert!(vs.contains(v), "{v} of the base in {vs:?}");
    }
    assert!(vs.contains(&0.3) && vs.contains(&0.7), "{vs:?}");
    let width_in = |bounds: &[f64], x: f64| {
        bounds
            .windows(2)
            .find(|w| w[0] <= x && x <= w[1])
            .map(|w| w[1] - w[0])
            .expect("a span")
    };
    let inside = Vec2::new(0.1, 0.4);
    let (all_us, all_vs) = s.spans(over);
    let widths = s.span_widths(inside.x, inside.y);
    assert_eq!(
        widths,
        Vec2::new(width_in(&all_us, inside.x), width_in(&all_vs, inside.y))
    );
    assert_eq!(s.span_widths(0.9, 0.4).x, f64::INFINITY);
    assert_eq!(s.span_widths(0.9, 0.4).y, widths.y);
    assert_eq!(s.span_widths(0.1, 1.2), Vec2::new(widths.x, f64::INFINITY));
}

#[test]
fn the_parameter_lines_run_on_the_surface_with_its_parameter() {
    let (base, over) = (twisted_wall(), wall_box());
    let s = straight(base, over);
    for (axis, at, t) in [(ParameterAxis::U, 0.9, 1.2), (ParameterAxis::V, -1.0, 0.5)] {
        let line = s.parameter_line(axis, at).expect("no pole");
        let uv = match axis {
            ParameterAxis::U => (t, at),
            ParameterAxis::V => (at, t),
        };
        assert!(same_vector(line.eval(t), s.eval(uv.0, uv.1)));
    }
}

#[test]
fn the_parameter_plane_is_that_of_the_base_and_unbounded() {
    let (base, over) = (twisted_wall(), wall_box());
    let s = straight(base.clone(), over);
    assert_eq!(s.domain(Box2::unbounded()), Domain::unlimited(Box2::unbounded()));
    assert_eq!(s.parameters_are_lengths(), base.parameters_are_lengths());
    assert_eq!(s.held_at_ends(Box2::unbounded()), Box2::unbounded());
    assert!(s.poles().is_empty());
    let defined = s.defined_region().expect("a region");
    assert!(defined.contains(over.min) && defined.contains(over.max));
}

#[test]
fn the_enum_forwards_to_the_straight_surface() {
    let s = straight(twisted_wall(), wall_box());
    let surface = Surface::Straight(Arc::new(s.clone()));
    assert_eq!(surface.eval(0.9, 0.3), s.eval(0.9, 0.3));
    assert_eq!(surface.variant_name(), "Straight");
    assert_eq!(surface.variant_index(), 12);
    assert!(surface.is_procedural() && surface.can_fold() && !surface.is_analytic());
    assert!(!surface.carries_offset() && !surface.has_fourth_derivatives());
    assert!(surface.implicit().is_none() && surface.uv_of(Vec3::ZERO, Vec2::ZERO).is_none());
    assert!(surface.has_taylor_patches(Box2::new(Vec2::new(0.5, 0.0), Vec2::new(1.0, 1.0))));
    assert!(
        surface
            .to_string()
            .starts_with("straight beside [-0.4, 0.4] × [0.3, 0.7] of sweep of line")
    );
}

#[test]
fn a_sweep_an_extrusion_and_a_straight_surface_run_straight_beside_a_region_and_a_cylinder_as_itself() {
    let region = Box2::new(Vec2::new(-0.2, 0.35), Vec2::new(0.3, 0.6));
    let wall = twisted_wall();
    let Surface::Straight(on_wall) = wall.straight_beside(region) else {
        panic!("a sweep runs straight beside a region")
    };
    assert_eq!(*on_wall, straight(wall.clone(), region));
    let wave = extruded_wave();
    assert!(matches!(wave.straight_beside(wave_box()), Surface::Straight(_)));
    // Beside a region within its box a straight surface runs straight beside that region.
    let inner = Box2::new(Vec2::new(0.0, 0.4), Vec2::new(0.1, 0.5));
    assert_eq!(
        Surface::Straight(on_wall.clone()).straight_beside(inner),
        wall.straight_beside(inner)
    );
    let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
    assert_eq!(cylinder.straight_beside(region), cylinder);
    // As an operation that grows a face needs them, a sweep, an extrusion and a straight surface go on as they are.
    assert_eq!(wall.straight_beyond(region), wall);
    assert_eq!(wave.straight_beyond(wave_box()), wave);
    let straight_wall = Surface::Straight(on_wall);
    assert_eq!(straight_wall.straight_beyond(inner), straight_wall);
}
