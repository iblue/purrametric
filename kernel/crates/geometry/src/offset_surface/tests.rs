use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_numerics::{LINEAR_RESOLUTION, asin, sin_cos, sqrt};

use super::*;
use crate::circle::Circle;
use crate::cone::Cone;
use crate::cylinder::Cylinder;
use crate::ellipse::Ellipse;
use crate::extrusion::ExtrusionSurface;
use crate::frame::Frame;
use crate::knots::KnotVector;
use crate::line::Line;
use crate::loft_surface::{LoftBlend, LoftSection, LoftSurface, SectionMap};
use crate::nurbs::{NurbsCurve, NurbsCurve2};
use crate::nurbs_surface::NurbsSurface;
use crate::sweep_surface::{SweepSurface, Twist};
use crate::test_support::*;
use crate::{CurveEval, DomainLimit, Line2, PCurve, PCurveEval, SurfaceCurve};
use pm_numerics::Vec2;

fn frame() -> Frame {
    Frame::new(Vec3::new(0.5, -1.0, 0.25), Vec3::Z, Vec3::X).expect("not parallel")
}

/// A circle of the radius `radius` about z extruded along z: a cylinder as an extrusion, whose normal points away from
/// its axis.
fn extruded_circle(radius: f64) -> Surface {
    Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Circle(Circle::new(frame(), radius)),
        Vec3::Z,
    )))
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
/// at v = 0.3, turned by 0.15 per length. The side of a twisted prism, as a hollow offsets it.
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

fn offset(base: Surface, distance: f64) -> OffsetSurface {
    OffsetSurface::on(base, distance).expect("a base that carries an offset surface")
}

/// A region of the twisted wall within the first piece of its spine.
fn within_a_piece() -> Box2 {
    Box2::new(Vec2::new(-0.4, 0.12), Vec2::new(0.4, 0.42))
}

/// The normal at (10, 0) on (u cos v, u sin v, v) points almost along z. After a full turn the base
/// enters the ball of radius 4 tangent there, although the offset is regular on each turn.
#[test]
fn an_offset_must_be_hidden_everywhere_behind_the_plane() {
    let cylinder = extruded_circle(1.0);
    let region = Box2::new(Vec2::ZERO, Vec2::new(TAU, 1.0));
    let hidden = |d, level| {
        cylinder.offset_hidden_behind(
            region,
            d,
            frame().origin() + Vec3::Z * level,
            Vec3::Z,
            pm_numerics::LINEAR_RESOLUTION,
        )
    };
    // Past the axis, the other side is nearer everywhere. On the axis all distances tie.
    assert!(hidden(-1.5, 1.0));
    assert!(!hidden(-1.0, 1.0));
    assert!(!hidden(-0.5, 1.0));
    assert!(!hidden(0.5, 1.0));
    // A plane wholly below the cylinder excludes even an exposed offset. Contact does not.
    assert!(hidden(0.5, -1.0));
    assert!(!hidden(0.5, 0.0));
}

#[test]
fn normal_reach_checks_distant_chords_even_on_a_regular_offset() {
    use std::f64::consts::TAU;

    let radial = Curve::Line(Line::new(Vec3::ZERO, Vec3::X));
    let axis = Curve::Line(Line::new(Vec3::ZERO, Vec3::Z));
    let base = Surface::Sweep(Arc::new(SweepSurface::new(
        radial,
        axis,
        Vec3::X,
        0.0,
        Twist::Rate(1.0),
    )));
    let region = |v| Box2::new(Vec2::new(10.0, 0.0), Vec2::new(11.0, v));
    let radius = 4.0;
    let wall = offset(base.clone(), radius);
    let far = base.eval(10.0, TAU);
    assert!((far - wall.eval(10.0, 0.0)).length() < radius);
    assert!(wall.is_regular_over(region(TAU)));
    assert!(base.has_normal_reach(region(FRAC_PI_2), radius, 4096));
    assert!(!base.has_normal_reach(region(TAU), radius, 4096));
    assert!(base.has_normal_reach(region(FRAC_PI_2), radius, 4096));
}

#[test]
fn normal_reach_depends_on_the_radius_and_the_entire_rectangle() {
    let cylinder = extruded_circle(2.0);
    let region = Box2::new(Vec2::ZERO, Vec2::new(FRAC_PI_2, 1.0));
    // The true reach is 2. At 3 the inward offset lies closer to the other end than to its own foot.
    assert!(!cylinder.has_normal_reach(region, 1.0, 0));
    assert!(!cylinder.has_normal_reach(region, 1.0, 1));
    assert!(cylinder.has_normal_reach(region, 1.0, 4096));
    assert!(!cylinder.has_normal_reach(region, 3.0, 4096));
    for d in [-1.0, -0.5, 0.5, 1.0] {
        let wall = offset(cylinder.clone(), d);
        let point = wall.eval(0.0, 0.0);
        assert!(((point - cylinder.eval(0.0, 0.0)).length() - d.abs()).abs() < 1e-14);
        assert!((point - cylinder.eval(FRAC_PI_2, 0.0)).length() > d.abs());
    }
}

#[test]
fn the_offset_of_an_extruded_circle_is_the_extruded_circle_of_the_radius_moved() {
    for (distance, radius) in [(0.5, 2.5), (-0.5, 1.5)] {
        let general = offset(extruded_circle(2.0), distance);
        let special = extruded_circle(radius);
        for (u, v) in [(0.3, 1.0), (2.9, -0.4), (5.1, 0.0)] {
            check_same_derivatives(
                &general.derivatives(u, v, MAX_DERIVATIVE_ORDER),
                &special.derivatives(u, v, MAX_DERIVATIVE_ORDER),
                "the offset of an extruded circle",
            );
            assert!(same_vector(general.eval(u, v), special.eval(u, v)));
            assert!(same_vector(general.normal(u, v), special.normal(u, v)));
        }
    }
}

#[test]
fn every_point_lies_the_distance_along_the_normal_of_the_base_and_has_its_normal() {
    let base = twisted_wall();
    for distance in [0.15, -0.15] {
        let o = offset(base.clone(), distance);
        for (u, v) in [(-0.3, 0.15), (0.1, 0.3), (0.35, 0.8)] {
            let moved = base.eval(u, v) + base.normal(u, v) * distance;
            assert!(same_vector(o.eval(u, v), moved), "at ({u}, {v})");
            assert!(same_vector(o.derivatives(u, v, 0).at(0, 0), moved));
            let own = o.derivatives(u, v, 1).normal().expect("regular");
            assert!(same_vector(own, base.normal(u, v)), "the normal at ({u}, {v})");
        }
    }
}

#[test]
fn derivatives_match_differences() {
    for distance in [0.15, -0.15] {
        let o = offset(twisted_wall(), distance);
        // Off the knot of the spine, across which the first derivatives of the offset jump.
        for (u, v) in [(-0.3, 0.15), (0.1, 0.3), (0.35, 0.8)] {
            check_surface_derivatives(&o, u, v);
        }
    }
    check_surface_derivatives(&offset(extruded_circle(2.0), 0.5), 0.8, -0.4);
}

#[test]
fn the_principal_curvatures_are_those_of_the_base_over_one_less_the_distance_times_them() {
    let base = twisted_wall();
    let distance = 0.15;
    let o = offset(base.clone(), distance);
    for (u, v) in [(-0.3, 0.15), (0.1, 0.3), (0.35, 0.8)] {
        let of = |d: SurfaceDerivatives| d.fundamental_forms().expect("regular").principal();
        let (k, moved) = (of(base.derivatives(u, v, 2)), of(o.derivatives(u, v, 2)));
        for (base_k, offset_k) in [(k.k1, moved.k1), (k.k2, moved.k2)] {
            let expected = base_k / (1.0 - distance * base_k);
            assert!(
                (offset_k - expected).abs() < 1e-11 * (1.0 + expected.abs()),
                "{offset_k} against {expected} at ({u}, {v})"
            );
        }
    }
}

#[test]
fn box_cone_and_extents_contain_the_region() {
    for distance in [0.15, -0.15] {
        let o = offset(twisted_wall(), distance);
        check_surface_bounds(&o, within_a_piece());
        check_surface_bounds(&o, Box2::new(Vec2::new(-0.5, 0.0), Vec2::new(0.5, 1.0)));
    }
    check_surface_bounds(
        &offset(extruded_circle(2.0), 0.5),
        Box2::new(Vec2::new(0.2, -1.0), Vec2::new(1.3, 2.0)),
    );
}

/// A bicubic patch over [0, 1]² of 4 × 4 control points on a gentle bump, a body's face as a subdivision cage makes it.
fn bump() -> Surface {
    let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots"));
    let points = (0..4)
        .flat_map(|i| (0..4).map(move |j| Vec3::new(i as f64, j as f64, 0.3 * ((i + 2 * j) % 3) as f64)))
        .collect();
    Surface::Nurbs(Arc::new(
        NurbsSurface::new(Arc::clone(&knots), knots, points, Vec::new()).expect("a regular bump"),
    ))
}

#[test]
fn the_box_of_an_offset_over_a_line_of_the_parameter_plane_is_that_of_the_line_moved() {
    // The edges of a face run along such lines, and the boxes of the curves on the offset of a patch are those of this
    // surface over them: grown by the distance times the spread of the normals along the line, a fraction of it, and
    // not by the distance to every side, which would make the diagonal grow by 2 √3 times the distance.
    let base = bump();
    for distance in [0.5, -2.0] {
        let o = offset(base.clone(), distance);
        for line in [
            Box2::new(Vec2::new(0.0, 0.2), Vec2::new(0.0, 0.4)),
            Box2::new(Vec2::new(0.3, 1.0), Vec2::new(0.35, 1.0)),
            Box2::new(Vec2::new(0.6, 0.1), Vec2::new(0.6, 0.15)),
        ] {
            check_surface_bounds(&o, line);
            let (grown, plain) = (o.bounding_box(line), base.bounding_box(line));
            let (width, reach) = (grown.diagonal() - plain.diagonal(), distance.abs());
            assert!(
                width < reach,
                "over {line:?} at {distance}: the box grew by {width}, against the distance {reach}"
            );
        }
    }
}

#[test]
fn along_the_normal_a_small_piece_of_the_offset_lies_apart_from_its_base_where_their_boxes_meet() {
    let base = twisted_wall();
    let o = offset(base.clone(), 0.15);
    let region = Box2::new(Vec2::new(-0.1, 0.28), Vec2::new(0.1, 0.32));
    let middle = region.center();
    let normal = base.normal(middle.x, middle.y);
    let (_, base_hi) = base.extent_along(region, normal);
    let (offset_lo, _) = o.extent_along(region, normal);
    // The offset lies the distance from its base there, less what the extents of both hold beyond their points.
    assert!(offset_lo > base_hi, "{offset_lo} against {base_hi}");
    // Without the cone of the normals the extent of the offset would reach the distance to every side.
    let (grown_lo, _) = (base.extent_along(region, normal).0 - 0.15, 0.0);
    assert!(grown_lo < base_hi);
}

#[test]
fn the_two_orders_reuse_the_bounds_of_each_exact_rectangle() {
    let o = offset(twisted_wall(), 0.15);
    let cloned = o.clone();
    let span = within_a_piece();
    let across = Box2::new(span.min, Vec2::new(span.max.x, 0.6));
    let cut = Box2::new(span.min, span.center());
    for region in [span, across, cut, span] {
        let fresh = offset(twisted_wall(), 0.15);
        assert_eq!(o.derivative_bounds(region), fresh.derivative_bounds(region));
        let third = o.higher_derivative_bounds(region).map(|bound| bound.third);
        let expected = fresh.bounds_over_halves(region, 0);
        assert_eq!(third, expected.map(|bound| bound.third));
        assert_eq!(cloned.bounds.get(region.total_order_key()), Some(expected));
    }
    assert_eq!(o, offset(twisted_wall(), 0.15));
    assert_ne!(o, offset(twisted_wall(), -0.15));
}

#[test]
fn the_bounds_of_the_derivatives_hold() {
    for distance in [0.15, -0.15] {
        let o = offset(twisted_wall(), distance);
        let region = within_a_piece();
        // Interval arithmetic on the normal: within a factor of 2 over a region of a tenth of the spine.
        check_surface_derivative_bounds(&o, region, Vec2::new(2.0, 2.0));
        check_higher_derivative_bounds(&o, region);
        let bounds = o
            .higher_derivative_bounds(region)
            .expect("bounds within a piece of the spine");
        assert!(bounds.third.iter().all(|b| b.is_finite()), "{bounds:?}");
        assert!(
            bounds.fourth.iter().all(|b| !b.is_finite()),
            "the fourth ones need the fifth of the base"
        );
    }
}

#[test]
fn the_bounds_fall_to_the_halves_where_the_normal_turns_far() {
    // Over a quarter of a turn, a span of the circle, the lower bound of |S_u × S_v| falls to 0, and the bounds
    // over it are loose; over its halves and theirs the length of the normal is held within a factor of two.
    let o = offset(extruded_circle(2.0), 0.5);
    let span = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(FRAC_PI_2, 1.0));
    let tight = o.length_bounds(span).expect("bounds of a circle").is_tight();
    assert!(
        !tight,
        "over a quarter of a turn the normal divides by a length that reaches 0"
    );
    let region = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(3.0 * FRAC_PI_2, 1.0));
    check_surface_derivative_bounds(&o, region, Vec2::new(4.0, 1.5));
    check_higher_derivative_bounds(&o, region);
    // ∂u³ of a circle of radius 2.5 is 2.5 long: the bound over a span holds it, and over a sixteenth of the span,
    // where the normal turns by less than 6°, within a factor of two.
    let third = o.higher_derivative_bounds(span).expect("bounds within a span").third;
    assert!(third[3].is_finite() && third[3].value() >= 2.5, "{third:?}");
    let narrow = Box2::new(Vec2::new(0.4, -1.0), Vec2::new(0.4 + FRAC_PI_2 / 16.0, 1.0));
    let third = o.higher_derivative_bounds(narrow).expect("bounds within a span").third;
    assert!(third[3].value() >= 2.5 && third[3].value() < 2.0 * 2.5, "{third:?}");
}

#[test]
fn a_piece_is_halved_along_the_direction_that_changes_more_and_along_its_longer_side_where_nothing_tells() {
    let piece = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(4.0, 1.0));
    let along = |u: f64, v: f64, piece: Box2| {
        let halves = Variation::new([UpperBound::new(u), UpperBound::new(v)]).halves(piece);
        halves.map(|[a, b]| (a.max.x < b.max.x, a.max.y < b.max.y))
    };
    let (in_u, in_v) = (Some((true, false)), Some((false, true)));
    assert_eq!(along(1.0, 2.0, piece), in_v);
    assert_eq!(along(2.0, 1.0, piece), in_u);
    assert_eq!(along(1.0, 1.0, piece), in_u, "a tie");
    // An infinite contribution outweighs a finite one; two infinite ones leave the longer side.
    assert_eq!(along(1.0, f64::INFINITY, piece), in_v);
    assert_eq!(along(f64::INFINITY, f64::INFINITY, piece), in_u);
    let tall = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 4.0));
    assert_eq!(along(f64::INFINITY, f64::INFINITY, tall), in_v);
    // A piece without a width in one direction is halved along the other, one without any not at all.
    let line = Box2::new(Vec2::new(0.0, 1.0), Vec2::new(4.0, 1.0));
    assert_eq!(along(1.0, 2.0, line), in_u);
    assert_eq!(along(1.0, 2.0, Box2::new(line.min, line.min)), None);
}

/// The wall of a cup: a line that leans `lean` from the axis of an ellipse of the half axes 17.5 and `minor`, swept
/// around the ellipse.
fn elliptical_wall(minor: f64, lean: f64) -> Surface {
    let ellipse = Ellipse::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"),
        17.5,
        minor,
    );
    let (sine, cosine) = sin_cos(lean);
    let line = Line::new(Vec3::new(17.5, 0.0, 0.0), Vec3::new(-sine, 0.0, cosine));
    Surface::Sweep(Arc::new(SweepSurface::new(
        Curve::Line(line),
        Curve::Ellipse(ellipse),
        Vec3::Z,
        0.0,
        Twist::Rate(0.0),
    )))
}

#[test]
fn the_bounds_of_a_wall_are_finite_and_do_not_grow_with_its_height() {
    // One turn about the axis: the normal turns fastest at the narrow ends of the ellipse, and the wall repeats along
    // the axis, so a bound at any height is one at every height.
    let around = |low: f64, high: f64| Box2::new(Vec2::new(low, 0.0), Vec2::new(high, TAU));
    for minor in [10.5, 5.0] {
        let o = offset(elliptical_wall(minor, 0.0), 2.5);
        let at_the_foot = check_surface_derivative_bounds(&o, around(0.0, 0.0), Vec2::new(1.5, 2.0));
        assert!(at_the_foot.y.is_finite());
        for (low, high) in [(25.6, 25.6), (0.0, 25.6), (0.0, 2560.0)] {
            let bounds = o.derivative_bounds(around(low, high)).expect("bounds of a wall");
            assert_eq!(bounds, at_the_foot, "from {low} to {high}");
        }
    }
    // A wall that leans: the point it turns about drifts with the height, by the sine of the lean.
    for lean in [0.0349, 0.0873] {
        let o = offset(elliptical_wall(10.5, lean), -2.5);
        for region in [around(25.6, 25.6), around(0.0, 25.6), around(0.0, 3.2)] {
            check_surface_derivative_bounds(&o, region, Vec2::new(1.5, 2.0));
        }
    }
}

/// The side of a pocket sunk into a cone along its normals: the ruled surface from a curve on the cone inwards to the
/// curve above it on the cone 0.5 inside. Both are cubics with a knot at the middle of u in the parameter planes of
/// their cones.
fn side_of_a_pocket_in_a_cone() -> Surface {
    let along = |radius: f64| {
        let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
        let points = [(0.0, 0.0), (0.0, -0.3), (0.05, -0.8), (0.1, -1.0), (0.13, -1.0)]
            .map(|(u, v)| Vec2::new(u, v))
            .to_vec();
        let pcurve = NurbsCurve2::new(Arc::new(knots), points, Vec::new()).expect("regular");
        let cone = Surface::Cone(Cone::new(frame(), radius, 0.1));
        let map = SectionMap::Affine {
            t_start: 0.0,
            t_end: 1.0,
        };
        LoftSection::new(
            Curve::Surface(Arc::new(SurfaceCurve::new(cone, PCurve::Nurbs2(Arc::new(pcurve))))),
            map,
        )
    };
    Surface::Loft(Arc::new(LoftSurface::new(
        vec![along(7.0), along(7.5)],
        LoftBlend::new(&[0.0, 1.0]),
    )))
}

#[test]
fn a_line_along_the_rulings_of_the_offset_of_a_wall_between_curves_on_cones_has_a_bound_of_its_speed() {
    let o = offset(side_of_a_pocket_in_a_cone(), 2.5);
    // Within a span of the sections and on their knot, over the wall and beyond its foot.
    for u in [0.3, 0.5] {
        let line = o.parameter_line(ParameterAxis::V, u).expect("a line");
        for (low, high) in [(0.0, 1.0), (-1.0, 1.0)] {
            let bound = line.derivative_bound(low, high).expect("a bound");
            let fastest = (0..=16)
                .map(|k| low + (high - low) * f64::from(k) / 16.0)
                .map(|v| line.derivatives(v, 1).at(1).length())
                .fold(0.0, f64::max);
            assert!(
                fastest <= bound && bound <= 1.1 * fastest,
                "u = {u} from {low} to {high}: {fastest} against the bound {bound}"
            );
        }
    }
}

#[test]
fn a_region_with_a_piece_that_stays_unbounded_has_no_finite_bound() {
    // The rulings of a wall that leans meet the axis: at the apex S_v vanishes, and no lower bound of |S_u × S_v| over a
    // piece that holds it is positive.
    let lean = 0.5;
    let o = offset(elliptical_wall(17.5, lean), 2.5);
    let apex = 17.5 / sin_cos(lean).0;
    let around = Box2::new(Vec2::new(apex - 1.0, 0.0), Vec2::new(apex, 1.0));
    let bounds = o.derivative_bounds(around).expect("the base has bounds");
    assert!(!bounds.x.is_finite() && !bounds.y.is_finite(), "{bounds:?}");
}

#[test]
fn across_a_joint_of_the_base_the_first_bounds_are_those_of_both_sides_and_there_are_no_higher_ones() {
    let o = offset(twisted_wall(), 0.15);
    let across = Box2::new(Vec2::new(-0.4, 0.4), Vec2::new(0.4, 0.6));
    let (below, above) = (
        Box2::new(across.min, Vec2::new(0.4, 0.5)),
        Box2::new(Vec2::new(-0.4, 0.5), across.max),
    );
    let bounds = check_surface_derivative_bounds(&o, across, Vec2::new(2.0, 2.0));
    let (lower, upper) = (
        o.derivative_bounds(below).expect("bounds within a piece"),
        o.derivative_bounds(above).expect("bounds within a piece"),
    );
    assert_eq!(bounds, Vec2::new(lower.x.max(upper.x), lower.y.max(upper.y)));
    assert!(o.higher_derivative_bounds(across).is_none());
    assert!(!o.base().has_normal_reach(across, o.distance(), 4096));
    assert!(Surface::Offset(Arc::new(o)).approximate(across).is_none());
}

#[test]
fn the_offset_is_approximated_by_its_base_and_its_normal_within_a_piece() {
    for distance in [0.15, -0.15] {
        let general = offset(twisted_wall(), distance);
        let o = Surface::Offset(Arc::new(general.clone()));
        let wide = check_approximation(&o, within_a_piece());
        let narrow_region = Box2::new(Vec2::new(-0.1, 0.26), Vec2::new(0.1, 0.335));
        let narrow = check_approximation(&o, narrow_region);
        // A quarter of the width in each direction: the remainders of the third and the fourth order fall by 4³ or
        // more.
        assert!(narrow.deviation.position.value() < wide.deviation.position.value() / 32.0);
        // The Taylor patch of O itself, of the second degree, takes the remainder of the third order of the base as
        // well; the sum takes the base to the third degree and only the normal to the second.
        let own = crate::approximation::taylor_patch(&general, narrow_region).expect("a patch within a piece");
        assert!(
            narrow.deviation.position.value() <= own.deviation.position.value(),
            "{:?} against {:?}",
            narrow.deviation,
            own.deviation
        );
    }
}

/// The planar cubic of [`spine`], C2, whose third derivative jumps at its knot 0.5, extruded along z:
/// a surface whose third derivatives jump along the line u = 0.5 and whose second ones do not.
fn extruded_spine() -> Surface {
    Surface::Extrusion(Arc::new(ExtrusionSurface::new(spine(), Vec3::Z)))
}

#[test]
fn across_a_joint_of_the_third_order_of_the_base_the_offset_is_approximated_by_its_base_and_its_normal() {
    // Across the knot of the profile the base has no bounds of the fourth order: the offset has none of the third,
    // and no Taylor patch of its own. The sum of the base to the second degree and the normal to the first holds it.
    let general = offset(extruded_spine(), 0.15);
    let across = Box2::new(Vec2::new(0.45, -0.5), Vec2::new(0.55, 0.5));
    assert!(crate::approximation::taylor_patch(&general, across).is_none());
    let o = Surface::Offset(Arc::new(general));
    let wide = check_approximation(&o, across);
    let narrow = check_approximation(&o, Box2::new(Vec2::new(0.4875, -0.125), Vec2::new(0.5125, 0.125)));
    // A quarter of the width in each direction: the remainder of the second order of the normal falls by 4².
    assert!(
        narrow.deviation.position.value() < wide.deviation.position.value() / 8.0,
        "{:?} against {:?}",
        narrow.deviation,
        wide.deviation
    );
}

#[test]
fn the_joints_of_the_base_are_joints_one_order_lower() {
    let base = twisted_wall();
    let o = offset(base.clone(), 0.15);
    let region = Box2::new(Vec2::new(-0.4, 0.1), Vec2::new(0.4, 0.9));
    let lines = check_singularities(&o, region);
    let of_base = base.singularities(region);
    assert_eq!(lines.len(), of_base.len());
    assert!(!lines.is_empty(), "the knot of the spine");
    for (line, base_line) in lines.iter().zip(&of_base) {
        assert_eq!((line.axis, line.at), (base_line.axis, base_line.at));
        let order = base_line.joint_order().expect("a joint of the spine");
        assert_eq!(line.joint_order(), Some(order - 1));
    }
    // Across the knot of the spine the curvature of the base jumps, and with it the speed of the offset along v.
    let (below, above) = (o.derivatives(0.1, 0.5 - 1e-9, 1), o.derivatives(0.1, 0.5 + 1e-9, 1));
    assert!(below.at(0, 1).dist(above.at(0, 1)) > 1e-3);
    assert!(below.at(0, 0).dist(above.at(0, 0)) < 1e-6);
    assert!(o.poles().is_empty());
}

#[test]
fn the_parameter_plane_is_that_of_the_base() {
    let base = twisted_wall();
    let o = offset(base.clone(), 0.15);
    let region = Box2::new(Vec2::new(-0.4, 0.1), Vec2::new(0.4, 0.9));
    assert_eq!(o.spans(region), base.spans(region));
    assert_eq!(o.span_widths(0.1, 0.3), base.span_widths(0.1, 0.3));
    assert_eq!(o.periods(), base.periods());
    assert_eq!(o.domain(region), base.domain(region));
    assert_eq!(o.defined_region(), base.defined_region());
    assert_eq!(o.parameters_are_lengths(), base.parameters_are_lengths());
    assert_eq!(o.held_at_ends(region), base.held_at_ends(region));
    let round = offset(extruded_circle(2.0), 0.5);
    assert_eq!(round.periods(), extruded_circle(2.0).periods());
    assert!(round.has_principal_parameter_lines(region));
    // Beyond the end of the spine the base ends, and the offset with it.
    let beyond = Box2::new(Vec2::new(-0.4, 0.5), Vec2::new(0.4, 2.0e6));
    assert_eq!(o.domain(beyond).limits, base.domain(beyond).limits);
    assert!(
        o.domain(beyond)
            .limits
            .iter()
            .all(|limit| *limit != Some(DomainLimit::Pole))
    );
}

#[test]
fn the_parameter_lines_run_on_the_surface_with_its_parameter() {
    let o = offset(twisted_wall(), 0.15);
    let along_u = o.parameter_line(ParameterAxis::U, 0.3).expect("no pole");
    let along_v = o.parameter_line(ParameterAxis::V, 0.1).expect("no pole");
    for t in [0.15, 0.3, 0.45] {
        assert!(same_vector(along_u.eval(t - 0.3), o.eval(t - 0.3, 0.3)));
        assert!(same_vector(along_v.eval(t), o.eval(0.1, t)));
    }
    // Around a closed base the line closes with its period.
    let round = offset(extruded_circle(2.0), 0.5);
    let around = round.parameter_line(ParameterAxis::U, 1.0).expect("no pole");
    assert_eq!(around.period(), Some(std::f64::consts::TAU));
}

#[test]
fn the_image_is_the_offset_of_the_image_of_the_base() {
    for distance in [0.15, -0.15] {
        let o = offset(twisted_wall(), distance);
        check_surface_transform(&o, &motion(), 0.1, 0.3);
        check_surface_transform(&o, &reflection(), 0.1, 0.3);
    }
    // A reflection turns the normal of the image against the image of the normal: the distance changes its sign.
    let mirrored = offset(extruded_circle(2.0), 0.5)
        .similar(&reflection())
        .expect("an image");
    let Surface::Offset(image) = mirrored else {
        panic!("the image of an offset surface is one")
    };
    assert_eq!(image.distance(), -0.5);
}

#[test]
fn an_offset_short_of_the_centres_of_curvature_is_proven_regular() {
    let region = Box2::new(Vec2::new(-0.4, 0.05), Vec2::new(0.4, 0.95));
    for distance in [0.15, -0.15] {
        assert!(offset(twisted_wall(), distance).is_regular_over(region), "{distance}");
    }
    let around = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(std::f64::consts::TAU, 1.0));
    // Outwards a cylinder has an offset by any distance, inwards by less than its radius.
    assert!(offset(extruded_circle(2.0), 30.0).is_regular_over(around));
    assert!(offset(extruded_circle(2.0), -1.9).is_regular_over(around));
}

#[test]
fn one_look_at_a_piece_tells_whether_the_offset_is_regular_ends_at_its_middle_or_must_be_halved() {
    let half_turn = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(PI, 1.0));
    let [quarter, _] = ParameterAxis::U.halves(half_turn);
    let at = |distance: f64, piece: Box2| offset(extruded_circle(2.0), distance).regularity_in(piece);
    let open = |ends_at_middle: bool| Regularity::Open {
        ends_at_middle,
        halve: Some(ParameterAxis::U),
    };
    // The general case: clear of the axis by a half and proven over a small piece, not yet over a long one. The normal
    // turns along the circle alone, however tall the piece is.
    let small = Box2::new(Vec2::new(0.4, -1.0), Vec2::new(0.6, 1.0));
    assert_eq!(at(-1.0, small), Regularity::Regular);
    assert_eq!(at(-1.0, quarter), open(false));
    // On the axis, beyond it, and nearer to it than the least size of a feature.
    for distance in [-2.0, -3.0, -2.0 + 5.0 * LINEAR_RESOLUTION] {
        assert_eq!(at(distance, small), open(true), "{distance}");
    }
    // The middle tells of itself alone: here it is clear, and an end of the piece is not. An ellipse of the half axes 4
    // and 2 is bent by a radius of 1 at its vertex u = 0, by 2.2 at 0.5 and by 8 at π / 2.
    let ellipse = Curve::Ellipse(Ellipse::new(frame(), 4.0, 2.0));
    let side = Surface::Extrusion(Arc::new(ExtrusionSurface::new(ellipse, Vec3::Z)));
    let inside = offset(side, -1.5);
    let bent = |from: f64, to: f64| inside.regularity_in(Box2::new(Vec2::new(from, 0.0), Vec2::new(to, 1.0)));
    assert_eq!(bent(0.0, 1.0), open(false));
    assert_eq!(bent(0.0, 0.2), open(true));
    assert_eq!(bent(0.8, 0.9), Regularity::Regular);
}

/// The side of a pipe of radius 31.75 bent about an axis 116.47 away, its circle leaning against the path by 0.128: on
/// the flanks of the bend the normal of the pipe lies along the axis of the bend and does not turn along the path.
#[test]
fn the_offset_of_a_bent_pipe_is_proven_regular_where_its_normal_does_not_turn_along_the_path() {
    let far: f64 = 116.473;
    let axis = Frame::new(Vec3::new(far, 0.0, 15.0), Vec3::Y, -Vec3::X).expect("not parallel");
    let spine = Curve::Circle(Circle::new(axis, sqrt(far * far + 15.0 * 15.0)));
    let t0 = -asin(15.0 / sqrt(far * far + 15.0 * 15.0));
    assert!(
        spine.eval(t0).length() < 1e-12,
        "the path starts in the middle of the circle"
    );
    let circle = Circle::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel"), 31.75);
    let sweep = SweepSurface::new(Curve::Circle(circle), spine, Vec3::Y, t0, Twist::Rate(0.0));
    let pipe = Surface::Sweep(Arc::new(sweep));
    let outward = pipe.normal(0.0, t0).x.signum();
    let region = Box2::new(Vec2::new(-0.1, t0 - 0.05), Vec2::new(6.4, t0 + 1.25));
    for distance in [2.54, 30.0, -2.54, -30.0] {
        let moved = offset(pipe.clone(), outward * distance);
        assert!(moved.is_regular_over(region), "{distance}");
    }
    // Beyond the middle of the pipe, and beyond the axis of the bend.
    for distance in [-32.5, 90.0] {
        let moved = offset(pipe.clone(), outward * distance);
        assert!(!moved.is_regular_over(region), "{distance}");
    }
}

#[test]
fn an_offset_to_a_centre_of_curvature_or_beyond_it_is_not_regular() {
    let around = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(std::f64::consts::TAU, 1.0));
    for distance in [-2.0, -2.5] {
        assert!(
            !offset(extruded_circle(2.0), distance).is_regular_over(around),
            "{distance}"
        );
    }
    // The wall bends towards the spine, 0.4 beside it: far beyond the spine the offset has passed its centres.
    let region = Box2::new(Vec2::new(-0.4, 0.05), Vec2::new(0.4, 0.95));
    let far = [40.0, -40.0]
        .into_iter()
        .filter(|&distance| !offset(twisted_wall(), distance).is_regular_over(region))
        .count();
    assert!(far >= 1, "one side of the wall is concave somewhere");
}

#[test]
fn the_types_with_an_offset_of_their_own_type_and_those_without_fourth_derivatives_carry_no_offset_surface() {
    let cylinder = Surface::Cylinder(Cylinder::new(frame(), 2.0));
    assert!(OffsetSurface::on(cylinder, 0.5).is_none());
    let on_offset = Surface::Offset(Arc::new(offset(extruded_circle(2.0), 0.5)));
    assert!(!on_offset.carries_offset());
    assert!(OffsetSurface::on(on_offset, 0.5).is_none());
    // A circle drawn on an offset has no fourth derivative in closed form: an offset has no partial derivatives of the
    // fourth order.
    let ring = Curve::Surface(Arc::new(SurfaceCurve::new(
        offset_cylinder(),
        PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0))),
    )));
    let extruded = Surface::Extrusion(Arc::new(ExtrusionSurface::new(ring, Vec3::Z)));
    assert!(!extruded.has_fourth_derivatives() && extruded.fourth_derivatives(0.5, 0.0).is_none());
    assert!(OffsetSurface::on(extruded, 0.5).is_none());
    // A quarter circle as a rational quadratic has its fourth derivative in closed form: its extrusion carries one.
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
    let extruded_rational = Surface::Extrusion(Arc::new(ExtrusionSurface::new(rational, Vec3::Z)));
    // The surfaces that carry one have their fourth derivatives at every point.
    for base in [extruded_circle(2.0), twisted_wall(), extruded_rational] {
        assert!(base.carries_offset() && base.fourth_derivatives(0.1, 0.3).is_some());
    }
}

#[test]
#[should_panic(expected = "a finite distance that is not 0")]
fn an_offset_surface_at_no_distance_is_a_violated_precondition() {
    let _ = OffsetSurface::on(extruded_circle(2.0), 0.0);
}

#[test]
fn the_enum_forwards_to_the_offset_surface() {
    let o = offset(twisted_wall(), 0.15);
    let surface = Surface::Offset(Arc::new(o.clone()));
    assert_eq!(surface.eval(0.1, 0.3), o.eval(0.1, 0.3));
    assert_eq!(surface.variant_name(), "Offset");
    assert_eq!(surface.variant_index(), 11);
    assert!(surface.is_procedural() && surface.can_fold() && !surface.is_analytic());
    assert!(surface.implicit().is_none() && surface.uv_of(Vec3::ZERO, Vec2::ZERO).is_none());
    assert!(surface.has_taylor_patches(within_a_piece()));
    assert!(surface.fourth_derivatives(0.1, 0.3).is_none() && !surface.has_fourth_derivatives());
    assert!(surface.to_string().starts_with("offset by 0.15 of sweep of line"));
}

/// The offset by 0.3 of a wall of height 1 over a quarter of a circle of radius 2, run on straight beyond both ends of
/// the quarter: kinks on the lines u = 0 and u = 1.
fn kinked_wall() -> Surface {
    use crate::loft_surface::{LoftBlend, LoftSection, LoftSurface, SectionMap};
    let quarter = |z: f64| {
        let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("not parallel");
        let map = SectionMap::Affine {
            t_start: 0.0,
            t_end: FRAC_PI_2,
        };
        LoftSection::new(Curve::Circle(Circle::new(frame, 2.0)), map)
    };
    let loft = LoftSurface::new(vec![quarter(0.0), quarter(1.0)], LoftBlend::new(&[0.0, 1.0]));
    let wall = Surface::Loft(Arc::new(loft.straight_beyond(pm_numerics::Range::new(0.0, 1.0))));
    Surface::Offset(Arc::new(offset(wall, 0.3)))
}

#[test]
fn the_joints_in_a_region_include_those_a_rounding_beyond_its_rim() {
    let o = Surface::Offset(Arc::new(offset(twisted_wall(), 0.15)));
    let short = Box2::new(Vec2::new(-0.4, 0.1), Vec2::new(0.4, 0.5 - 1e-13));
    assert!(
        o.singularities(short).is_empty(),
        "the region as given ends before the knot"
    );
    let joints = o.joints_in(short, 1);
    assert_eq!(joints.len(), 1, "{joints:?}");
    assert_eq!(joints[0].at, 0.5);
    // Only joints up to the order asked for: a cylinder has none.
    let cylinder = Surface::Cylinder(Cylinder::new(frame(), 1.0));
    assert!(cylinder.joints_in(short, 3).is_empty());
    let far = Box2::new(Vec2::new(-0.4, 0.1), Vec2::new(0.4, 0.45));
    assert!(o.joints_in(far, 1).is_empty());
}

#[test]
fn the_sides_of_a_kink_lie_a_few_resolutions_beside_it_and_have_their_own_derivatives() {
    let wall = kinked_wall();
    let lines = wall.joints_in(Box2::new(Vec2::new(0.5, 0.2), Vec2::new(1.5, 0.8)), 1);
    assert_eq!(lines.len(), 1, "{lines:?}");
    let [below, above] = lines[0].sides();
    assert!(below < 1.0 && 1.0 < above && above - below < 1e-11, "{below} {above}");
    let speed = |u: f64| wall.derivatives(u, 0.5, 1).at(1, 0).length();
    // Within the quarter the offset runs 2.3/2 as fast as the circle, beyond it as fast as the line.
    let (inside, beyond) = (speed(below), speed(above));
    assert!((inside - 2.3 * FRAC_PI_2).abs() < 1e-9, "{inside}");
    assert!((beyond - 2.0 * FRAC_PI_2).abs() < 1e-9, "{beyond}");
}

#[test]
fn a_fit_on_an_offset_breaks_where_it_crosses_a_kink() {
    let wall = kinked_wall();
    let across = |t: f64| Ok(Vec2::new(t, 0.5));
    let breaks = wall.breaks_at_kinks(vec![0.5, 1.5], &across).expect("exact places");
    assert_eq!(breaks.len(), 5, "{breaks:?}");
    assert_eq!((breaks[0], breaks[4]), (0.5, 1.5));
    assert!((breaks[2] - 1.0).abs() < 1e-12, "{breaks:?}");
    assert!(
        breaks[1] < breaks[2] && breaks[2] < breaks[3] && breaks[3] - breaks[1] < 1e-5,
        "{breaks:?}"
    );
    // Along the kink, or on a surface without kinks, nothing breaks.
    let along = |t: f64| Ok(Vec2::new(1.0, t));
    assert_eq!(wall.breaks_at_kinks(vec![0.2, 0.8], &along), Ok(vec![0.2, 0.8]));
    let Surface::Offset(o) = &wall else {
        unreachable!("an offset")
    };
    assert_eq!(o.base().breaks_at_kinks(vec![0.5, 1.5], &across), Ok(vec![0.5, 1.5]));
    // A fit through such places keeps the breaks as knots and stays within its accuracy on both sides.
    let (pcurve, deviation) = wall.fit_pcurve(vec![0.5, 1.5], None, across).expect("a fit");
    assert!(deviation < pm_numerics::FIT_ACCURACY, "{deviation}");
    assert!((pcurve.eval(1.25) - Vec2::new(1.25, 0.5)).length() < 1e-9);
    let PCurve::Nurbs2(fitted) = &pcurve else {
        panic!("a fit is a spline: {pcurve:?}")
    };
    for b in &breaks {
        assert!(
            fitted.knots().knots().contains(b),
            "{b} in {:?}",
            fitted.knots().knots()
        );
    }
}

#[test]
fn the_breaks_beside_a_kink_lie_twice_the_accuracy_away_in_space_on_either_side_and_the_fit_keeps_them() {
    // A curve smooth in space across the kink: in the parameter plane its speed jumps by the ratio of the speeds of
    // the wall on both sides, 2.3 within the quarter against 2 beyond it, and it climbs as it goes.
    let wall = kinked_wall();
    let at = |uv: Vec2| wall.eval(uv.x, uv.y);
    for (climb, ratio) in [(0.0, 2.3 / 2.0), (0.2, 2.3 / 2.0), (0.2, 0.5), (0.2, 3.0)] {
        let smooth = move |t: f64| {
            let s = t - 1.0;
            let u = if s < 0.0 { t } else { 1.0 + s * ratio };
            Ok(Vec2::new(u, 0.5 + climb * s))
        };
        let breaks = wall.breaks_at_kinks(vec![0.5, 1.5], &smooth).expect("exact places");
        assert_eq!(breaks.len(), 5, "{breaks:?}");
        let place = |t: f64| at(smooth(t).expect("exact"));
        for side in [1, 3] {
            let chord = place(breaks[side]).dist(place(breaks[2]));
            assert!(
                (chord - 2.0 * pm_numerics::FIT_ACCURACY).abs() < 1e-9,
                "{chord} for {ratio}"
            );
        }
        let (pcurve, deviation) = wall.fit_pcurve(vec![0.5, 1.5], None, smooth).expect("a fit");
        assert!(deviation <= pm_numerics::FIT_ACCURACY, "{deviation}");
        let PCurve::Nurbs2(fitted) = &pcurve else {
            panic!("a fit is a spline: {pcurve:?}")
        };
        for b in &breaks {
            assert!(fitted.knots().knots().contains(b), "{b} for {ratio}");
        }
    }
}

#[test]
fn a_side_of_a_kink_gets_no_break_where_the_curve_stands_still_or_the_range_ends() {
    let wall = kinked_wall();
    // The range ends well within the step beyond the kink: the break behind it would lie outside.
    let across = |t: f64| Ok(Vec2::new(t, 0.5));
    let end = 1.0 + 1e-9;
    let breaks = wall.breaks_at_kinks(vec![0.5, end], &across).expect("exact places");
    assert_eq!(breaks.len(), 4, "{breaks:?}");
    assert!(
        breaks[1] < breaks[2] && (breaks[2] - 1.0).abs() < 1e-11 && breaks[3] == end,
        "{breaks:?}"
    );
    // Beyond the kink the curve stands still: no break behind the crossing, the one before it stays.
    let stopping = |t: f64| {
        Ok(if t < 1.0 {
            Vec2::new(t, 0.5)
        } else {
            Vec2::new(1.0 + 1e-9, 0.5)
        })
    };
    let breaks = wall.breaks_at_kinks(vec![0.5, 1.5], &stopping).expect("exact places");
    assert_eq!(breaks.len(), 4, "{breaks:?}");
    assert!(
        breaks[1] < breaks[2] && (breaks[2] - 1.0).abs() < 1e-11 && breaks[3] == 1.5,
        "{breaks:?}"
    );
}
