//! Tests of the drafted surface of every kind of the table of the draft, against the rule itself: each ruling turned
//! about its foot on the neutral plane onto the ruling at the draft angle, a point keeping its length along it.

use std::sync::Arc;

use pm_geometry::{
    Circle, Cone, Curve, Cylinder, Ellipse, ExtrusionSurface, Frame, Frame2, KnotVector, NormalSide, NurbsCurve, Plane,
    Sphere, Surface, SurfaceEval,
};
use pm_numerics::{Box2, Vec2, Vec3, sin_cos};

use crate::GeometricAlgorithmsSurface;
use crate::draft::{Draft, DraftRefusal};

/// The draft angle of most cases, 3°.
const ANGLE: f64 = 3.0 * std::f64::consts::PI / 180.0;

/// The tolerance of the decisions of the draft in these cases.
const TOL: f64 = 1e-6;

fn region(u: (f64, f64), v: (f64, f64)) -> Box2 {
    Box2::new(Vec2::new(u.0, v.0), Vec2::new(u.1, v.1))
}

/// The box with the corners `a` and `b`, in any order.
fn spanned(a: Vec2, b: Vec2) -> Box2 {
    region((a.x.min(b.x), a.x.max(b.x)), (a.y.min(b.y), a.y.max(b.y)))
}

/// The image of `r` under `map`, a map that keeps the axes or exchanges them.
fn mapped(map: Frame2, r: Box2) -> Box2 {
    spanned(map.global(r.min), map.global(r.max))
}

fn frame(origin: Vec3, z: Vec3) -> Frame {
    Frame::new(origin, z, Vec3::X).unwrap_or_else(|| Frame::new(origin, z, Vec3::Y).expect("not parallel"))
}

/// The image the rule gives of the point of `surface` at `uv`, whose ruling has the unit direction `ruling`: its foot
/// f on the neutral plane, the length t from it positive along the pull, and f + t · (cos α · d − sin α · m) with m the
/// normal the face faces made parallel to the plane (a drafted face is developable: its normal is that of the foot).
fn image_by_rule(surface: &Surface, uv: Vec2, ruling: Vec3, draft: &Draft, outside: NormalSide) -> Vec3 {
    let d = draft.pull();
    let p = surface.eval(uv.x, uv.y);
    let foot = p - ruling * ((p - draft.origin()).dot(d) / ruling.dot(d));
    let t = (p - foot).length() * (p - foot).dot(d).signum();
    let facing = surface.normal(uv.x, uv.y) * outside.sign();
    let m = facing
        .perpendicular_to(d)
        .normalized()
        .expect("a ruling across the plane");
    let (s, c) = sin_cos(draft.angle());
    foot + (d * c - m * s) * t
}

/// Checks the drafted surface of `surface` over `region` against the rule at a grid of its points, with `ruling` the
/// unit direction of the ruling through the point at (u, v): the image, the normal at the angle α to the neutral plane
/// and the same along the ruling, and the orientation, μ keeping it or mirroring it with the face.
fn check(
    surface: &Surface,
    region: Box2,
    draft: &Draft,
    outside: NormalSide,
    ruling: impl Fn(Vec2) -> Vec3,
) -> Surface {
    let (drafted, map) = surface.drafted(region, draft, outside, TOL).expect("a drafted surface");
    let on = |uv: Vec2| {
        let at = map.global(uv);
        (drafted.eval(at.x, at.y), drafted.normal(at.x, at.y))
    };
    let sense = map.x().cross(map.y());
    let size = surface.bounding_box(region).diagonal();
    for i in 0..=4 {
        for j in 0..=4 {
            let (a, b) = (i as f64 / 4.0, j as f64 / 4.0);
            let uv = Vec2::new(
                region.min.x + (region.max.x - region.min.x) * a,
                region.min.y + (region.max.y - region.min.y) * b,
            );
            let (point, normal) = on(uv);
            let expected = image_by_rule(surface, uv, ruling(uv), draft, outside);
            assert!(
                point.dist(expected) < 1e-9 * size,
                "the image at {uv:?}: {point:?} against {expected:?}"
            );
            let (s, _) = sin_cos(draft.angle());
            assert!(
                (normal.dot(draft.pull()).abs() - s).abs() < 1e-9,
                "the angle to the plane at {uv:?}"
            );
            let old = surface.normal(uv.x, uv.y);
            assert!(sense * normal.dot(old) > 0.0, "the orientation at {uv:?}");
        }
    }
    drafted
}

/// The normal of `drafted` under `map` is the same at every point of the ruling through the place at `uv`, whose
/// parameter along the ruling is its `along` coordinate.
fn normal_along_ruling(drafted: &Surface, map: Frame2, uv: Vec2, along: Vec2) {
    let normal = |w: Vec2| {
        let at = map.global(w);
        drafted.normal(at.x, at.y)
    };
    for k in 1..=4 {
        let other = uv + along * (5.0 * k as f64);
        assert!(
            normal(uv).dist(normal(other)) < 1e-9,
            "the normal along the ruling at {other:?}"
        );
    }
}

#[test]
fn a_side_plane_turns_about_its_line_on_the_neutral_plane_with_both_pulls() {
    // The side x = 20 of a block, facing +x, with u along y and v along z.
    let side = Surface::Plane(Plane::new(
        Frame::new(Vec3::new(20.0, 0.0, 0.0), Vec3::X, Vec3::Y).expect("a frame"),
    ));
    let r = region((0.0, 40.0), (0.0, 20.0));
    for pull in [Vec3::Z, -Vec3::Z] {
        let draft = Draft::new(Vec3::ZERO, pull, ANGLE);
        let drafted = check(&side, r, &draft, NormalSide::Positive, |_| Vec3::Z);
        assert!(matches!(drafted, Surface::Plane(_)));
        // The point at height 20 moves in by 20 · sin α along the pull, out against it.
        let (turned, map) = side.drafted(r, &draft, NormalSide::Positive, TOL).expect("a plane");
        assert_eq!(map, Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y));
        let top = turned.eval(5.0, 20.0);
        let (s, c) = sin_cos(ANGLE);
        assert!(top.dist(Vec3::new(20.0 - pull.z * 20.0 * s, 5.0, 20.0 * c)) < 1e-9);
    }
}

#[test]
fn a_leaning_plane_ends_at_the_angle_of_the_draft_whatever_it_leaned() {
    // A side leaning 10° inwards towards the top, about the line x = 20 on the ground.
    let (s, c) = sin_cos(10f64.to_radians());
    let normal = Vec3::new(c, 0.0, s);
    let side = Surface::Plane(Plane::new(
        Frame::new(Vec3::new(20.0, 0.0, 0.0), normal, Vec3::Y).expect("a frame"),
    ));
    let draft = Draft::new(Vec3::ZERO, Vec3::Z, ANGLE);
    let ruling = Vec3::new(-s, 0.0, c);
    check(
        &side,
        region((0.0, 40.0), (0.0, 20.0)),
        &draft,
        NormalSide::Positive,
        |_| ruling,
    );
}

#[test]
fn a_boss_and_a_hole_become_cones_narrowing_and_widening_along_the_pull() {
    let axis = frame(Vec3::new(1.0, 2.0, -5.0), Vec3::Z);
    let cylinder = Surface::Cylinder(Cylinder::new(axis, 10.0));
    let r = region((0.5, 5.0), (0.0, 20.0));
    for pull in [Vec3::Z, -Vec3::Z] {
        // The neutral plane at z = 0, five above the origin of the cylinder.
        let draft = Draft::new(Vec3::ZERO, pull, ANGLE);
        for outside in [NormalSide::Positive, NormalSide::Negative] {
            let cone = check(&cylinder, r, &draft, outside, |_| Vec3::Z);
            assert!(matches!(cone, Surface::Cone(_)), "{cone}");
        }
    }
    // The axis the other way round gives the same cones.
    let down = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 2.0, 15.0), -Vec3::Z), 10.0));
    let draft = Draft::new(Vec3::ZERO, Vec3::Z, ANGLE);
    let cone = check(&down, r, &draft, NormalSide::Positive, |_| Vec3::Z);
    assert!(matches!(cone, Surface::Cone(_)));
}

#[test]
fn a_cone_along_the_pull_becomes_the_cone_of_the_draft_through_its_circle_in_the_plane() {
    let (s, c) = sin_cos(0.3);
    let old = Cone::new(frame(Vec3::ZERO, Vec3::Z), 12.0, 0.3);
    let cone = Surface::Cone(old);
    let ruling = |uv: Vec2| old.frame().radial(uv.x) * s + Vec3::Z * c;
    let r = region((0.0, 2.0), (1.0, 15.0));
    for pull in [Vec3::Z, -Vec3::Z] {
        let draft = Draft::new(Vec3::new(0.0, 0.0, 5.0), pull, ANGLE);
        let drafted = check(&cone, r, &draft, NormalSide::Positive, ruling);
        assert!(matches!(drafted, Surface::Cone(_)), "{drafted}");
    }
    // Below the apex, at z ≈ −38.7, the half of the cone does not reach the plane; at the apex it has no circle there.
    let below = Draft::new(Vec3::new(0.0, 0.0, -50.0), Vec3::Z, ANGLE);
    assert_eq!(
        cone.drafted(r, &below, NormalSide::Positive, TOL),
        Err(DraftRefusal::NoNeutralCurve)
    );
    let apex = Draft::new(old.apex(), Vec3::Z, ANGLE);
    assert_eq!(
        cone.drafted(r, &apex, NormalSide::Positive, TOL),
        Err(DraftRefusal::NoNeutralCurve)
    );
}

/// A planar cubic in z = 0 with an inflection: the profile of a wall.
fn spline() -> Curve {
    let knots = KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0], false).expect("valid knots");
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(10.0, 6.0, 0.0),
        Vec3::new(20.0, -6.0, 0.0),
        Vec3::new(30.0, 0.0, 0.0),
    ];
    Curve::Nurbs(Arc::new(
        NurbsCurve::new(Arc::new(knots), points, Vec::new()).expect("regular"),
    ))
}

#[test]
fn an_extrusion_along_the_pull_becomes_the_sweep_of_its_ruling_along_its_profile() {
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(spline(), Vec3::Z)));
    let r = region((0.0, 1.0), (-5.0, 15.0));
    for pull in [Vec3::Z, -Vec3::Z] {
        let draft = Draft::new(Vec3::ZERO, pull, ANGLE);
        for outside in [NormalSide::Positive, NormalSide::Negative] {
            let drafted = check(&wall, r, &draft, outside, |_| Vec3::Z);
            assert!(matches!(drafted, Surface::Sweep(_)), "{drafted}");
        }
    }
    // An extruded circle becomes the cone of the draft, an extruded ellipse the sweep.
    let round = Curve::Circle(Circle::new(frame(Vec3::ZERO, Vec3::Z), 10.0));
    let tube = Surface::Extrusion(Arc::new(ExtrusionSurface::new(round, Vec3::Z)));
    let draft = Draft::new(Vec3::ZERO, Vec3::Z, ANGLE);
    let cone = check(
        &tube,
        region((0.0, 3.0), (0.0, 20.0)),
        &draft,
        NormalSide::Positive,
        |_| Vec3::Z,
    );
    assert!(matches!(cone, Surface::Cone(_)), "{cone}");
    let oval = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 10.0, 6.0));
    let elliptic = Surface::Extrusion(Arc::new(ExtrusionSurface::new(oval, Vec3::Z)));
    let swept = check(
        &elliptic,
        region((0.0, 3.0), (0.0, 20.0)),
        &draft,
        NormalSide::Positive,
        |_| Vec3::Z,
    );
    assert!(matches!(swept, Surface::Sweep(_)), "{swept}");
}

#[test]
fn a_drafted_sweep_drafted_again_ends_where_one_draft_by_the_second_angle_ends() {
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(spline(), Vec3::Z)));
    let r = region((0.0, 1.0), (0.0, 15.0));
    let first = Draft::new(Vec3::ZERO, Vec3::Z, 5f64.to_radians());
    let second = Draft::new(Vec3::ZERO, Vec3::Z, ANGLE);
    let (once, map) = wall.drafted(r, &first, NormalSide::Positive, TOL).expect("a sweep");
    let carried = mapped(map, r);
    // The image faces the side of the normal of the first draft where its map keeps the sense of the plane.
    let outside = if map.x().cross(map.y()) > 0.0 {
        NormalSide::Positive
    } else {
        NormalSide::Negative
    };
    // The rulings of the first draft lean by its angle, and turn about the same feet onto those of the second.
    let (s, c) = sin_cos(5f64.to_radians());
    let lean = |uv: Vec2| {
        let n = once.normal(uv.x, uv.y) * outside.sign();
        let m = n.perpendicular_to(Vec3::Z).normalized().expect("across");
        Vec3::Z * c - m * s
    };
    let twice = check(&once, carried, &second, outside, lean);
    let (again, then) = once.drafted(carried, &second, outside, TOL).expect("a sweep");
    let (direct, straight) = wall.drafted(r, &second, NormalSide::Positive, TOL).expect("a sweep");
    assert!(matches!(twice, Surface::Sweep(_)));
    for (u, v) in [(0.1, 0.0), (0.5, 7.0), (0.9, 15.0)] {
        let uv = Vec2::new(u, v);
        let a = then.global(map.global(uv));
        let b = straight.global(uv);
        assert!(again.eval(a.x, a.y).dist(direct.eval(b.x, b.y)) < 1e-9, "at {uv:?}");
    }
}

#[test]
fn surfaces_outside_the_table_are_refused() {
    let draft = Draft::new(Vec3::ZERO, Vec3::Z, ANGLE);
    let r = region((0.0, 1.0), (0.0, 1.0));
    // A plane parallel to the neutral plane has no line on it.
    let top = Surface::Plane(Plane::new(frame(Vec3::new(0.0, 0.0, 20.0), Vec3::Z)));
    assert_eq!(
        top.drafted(r, &draft, NormalSide::Positive, TOL),
        Err(DraftRefusal::NoNeutralCurve)
    );
    // A sphere has no rulings; a cylinder and an extrusion along another direction have them off the planes across
    // their feet.
    let ball = Surface::Sphere(Sphere::new(frame(Vec3::ZERO, Vec3::Z), 5.0));
    assert_eq!(
        ball.drafted(r, &draft, NormalSide::Positive, TOL),
        Err(DraftRefusal::NotDraftable)
    );
    let oblique = Vec3::new(0.0, 0.6, 0.8);
    let leaning = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, oblique), 5.0));
    assert_eq!(
        leaning.drafted(r, &draft, NormalSide::Positive, TOL),
        Err(DraftRefusal::NotDraftable)
    );
    let slanted = Surface::Extrusion(Arc::new(ExtrusionSurface::new(spline(), oblique)));
    assert_eq!(
        slanted.drafted(r, &draft, NormalSide::Positive, TOL),
        Err(DraftRefusal::NotDraftable)
    );
    // A profile in a plane that does not lie across the pull.
    let tilted = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::new(0.0, 0.6, 0.8)), 10.0, 6.0));
    let off = Surface::Extrusion(Arc::new(ExtrusionSurface::new(tilted, Vec3::Z)));
    assert_eq!(
        off.drafted(r, &draft, NormalSide::Positive, TOL),
        Err(DraftRefusal::NotDraftable)
    );
}

#[test]
fn a_drafted_boss_folds_at_its_apex_and_a_drafted_oval_where_its_radius_of_curvature_ends() {
    // A boss of radius 10 drafted by 30° closes at the length 10 / sin 30° = 20 along its rulings.
    let boss = Surface::Cylinder(Cylinder::new(frame(Vec3::ZERO, Vec3::Z), 10.0));
    let draft = Draft::new(Vec3::ZERO, Vec3::Z, 30f64.to_radians());
    let proven = |v1: f64, v0: f64| {
        let r = region((0.0, 2.0), (v0, v1));
        let (drafted, map) = boss.drafted(r, &draft, NormalSide::Positive, TOL).expect("a surface");
        drafted.is_proven_regular_over(mapped(map, r))
    };
    assert!(proven(15.0, 0.0), "short of the apex");
    assert!(!proven(25.0, 0.0), "through the apex");
    assert!(!proven(25.0, 21.0), "beyond the apex");
    // An oval of semi-axes 10 and 4 has the radius of curvature 4² / 10 = 1.6 at the ends of its major axis: drafted by
    // 30° it folds there at the length 1.6 / sin 30° = 3.2.
    let oval = Curve::Ellipse(Ellipse::new(frame(Vec3::ZERO, Vec3::Z), 10.0, 4.0));
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(oval, Vec3::Z)));
    let swept = |v1: f64| {
        let r = region((-0.2, 0.2), (0.0, v1));
        let (drafted, map) = wall.drafted(r, &draft, NormalSide::Positive, TOL).expect("a sweep");
        assert!(matches!(drafted, Surface::Sweep(_)));
        drafted.is_proven_regular_over(mapped(map, r))
    };
    assert!(swept(2.5), "short of the fold");
    assert!(!swept(4.0), "through the fold");
}

#[test]
fn the_normal_of_a_drafted_surface_is_the_same_along_each_ruling() {
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(spline(), Vec3::Z)));
    let r = region((0.0, 1.0), (0.0, 20.0));
    let draft = Draft::new(Vec3::ZERO, Vec3::Z, ANGLE);
    let (drafted, map) = wall.drafted(r, &draft, NormalSide::Positive, TOL).expect("a sweep");
    for u in [0.1, 0.5, 0.9] {
        normal_along_ruling(&drafted, map, Vec2::new(u, 0.0), Vec2::Y);
    }
}
