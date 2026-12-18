//! The singular lines every type of surface names ([`SurfaceEval::singularities`]): per type the poles, seams and
//! joints it has where its definition puts them, each checked against the surface (a pole is one point, a seam is
//! periodic, the derivatives below the order of a joint are continuous across it), and none where it is regular and
//! smooth.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_6, TAU};
use std::sync::Arc;

use pm_numerics::{Box2, Range, Vec2, Vec3, sin_cos};

use crate::approximation_tests::{
    circle, clamped, cubic_profile, loft, rational_quarter, rim_round, tilted_segment, twisted_ring, wave,
};
use crate::test_support::check_singularities;
use crate::{
    Cone, Curve, Cylinder, ExtrusionSurface, Frame, KnotVector, LoftBlend, LoftSection, LoftSurface, NurbsCurve,
    NurbsSurface, ParameterAxis, Plane, SectionMap, Singularity, SingularityKind, Sphere, Surface, SurfaceEval, Torus,
};

fn region(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

fn axes() -> Frame {
    Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("not parallel")
}

fn line(axis: ParameterAxis, at: f64, kind: SingularityKind) -> Singularity {
    Singularity::new(axis, at, kind)
}

/// The lines of `lines` of the kind `kind`, by their values.
fn values(lines: &[Singularity], axis: ParameterAxis, kind: SingularityKind) -> Vec<f64> {
    lines
        .iter()
        .filter(|l| l.axis == axis && l.kind == kind)
        .map(|l| l.at)
        .collect()
}

#[test]
fn a_plane_has_none() {
    let plane = Plane::new(axes());
    assert!(check_singularities(&plane, region(-5.0, 5.0, -5.0, 5.0)).is_empty());
}

#[test]
fn a_cylinder_has_the_seams_of_its_angle() {
    let cylinder = Cylinder::new(axes(), 2.0);
    let lines = check_singularities(&cylinder, region(-1.0, 7.0, -3.0, 3.0));
    assert_eq!(
        lines,
        vec![
            line(ParameterAxis::V, 0.0, SingularityKind::Seam),
            line(ParameterAxis::V, TAU, SingularityKind::Seam)
        ]
    );
    assert!(check_singularities(&cylinder, region(0.5, 1.5, -3.0, 3.0)).is_empty());
}

#[test]
fn a_cone_has_its_apex_as_a_pole() {
    let cone = Cone::new(axes(), 1.0, FRAC_PI_6);
    let apex = cone.apex_v();
    let lines = check_singularities(&cone, region(0.5, 7.0, apex, 3.0));
    assert_eq!(
        lines,
        vec![
            line(ParameterAxis::U, apex, SingularityKind::Pole),
            line(ParameterAxis::V, TAU, SingularityKind::Seam)
        ]
    );
    // Off the apex only the seams.
    assert!(check_singularities(&cone, region(0.5, 1.5, apex + 0.1, 3.0)).is_empty());
}

#[test]
fn a_sphere_has_its_poles_and_the_seams_of_its_angle() {
    let sphere = Sphere::new(axes(), 2.0);
    let lines = check_singularities(&sphere, region(-0.5, 6.0, -FRAC_PI_2, FRAC_PI_2));
    assert_eq!(
        values(&lines, ParameterAxis::U, SingularityKind::Pole),
        vec![-FRAC_PI_2, FRAC_PI_2]
    );
    assert_eq!(values(&lines, ParameterAxis::V, SingularityKind::Seam), vec![0.0]);
    assert_eq!(lines.len(), 3);
    assert!(check_singularities(&sphere, region(0.5, 1.5, -1.0, 1.0)).is_empty());
}

#[test]
fn a_torus_has_the_seams_of_both_angles_and_a_spindle_its_poles() {
    let ring = Torus::new(axes(), 5.0, 1.0);
    let lines = check_singularities(&ring, region(-1.0, 1.0, -1.0, 7.0));
    assert_eq!(
        lines,
        vec![
            line(ParameterAxis::U, 0.0, SingularityKind::Seam),
            line(ParameterAxis::U, TAU, SingularityKind::Seam),
            line(ParameterAxis::V, 0.0, SingularityKind::Seam)
        ]
    );
    let spindle = Torus::new(axes(), 1.0, 2.0);
    let end = spindle.spindle_end();
    let lines = check_singularities(&spindle, region(0.5, 1.5, -end, end));
    assert_eq!(
        lines,
        vec![
            line(ParameterAxis::U, -end, SingularityKind::Pole),
            line(ParameterAxis::U, end, SingularityKind::Pole)
        ]
    );
}

#[test]
fn a_nurbs_surface_has_its_knots_the_ends_of_its_extension_and_its_poles() {
    // The wave has the inner knot 0.5 in u, cubic and simple: the third derivative may jump.
    let wave = wave();
    let lines = check_singularities(&wave, region(0.1, 0.9, 0.1, 0.9));
    assert_eq!(lines, vec![line(ParameterAxis::V, 0.5, SingularityKind::Joint(3))]);
    // Beyond the knots the extension joins C2 at the ends of the range of the knots.
    let lines = check_singularities(&wave, region(-0.1, 1.1, 0.2, 0.8));
    assert_eq!(
        values(&lines, ParameterAxis::V, SingularityKind::Joint(3)),
        vec![0.0, 0.5, 1.0]
    );
    // The rational quarter has its knot in v.
    let quarter = rational_quarter();
    let lines = check_singularities(&quarter, region(0.1, 0.9, 0.1, 0.9));
    assert_eq!(lines, vec![line(ParameterAxis::U, 0.5, SingularityKind::Joint(3))]);
    // A periodic direction has a seam at its first knot and every period on, each knot a joint.
    let u = Arc::new(KnotVector::new(3, vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0], true).expect("periodic"));
    let ring = [(3.0, 0.0), (1.0, 2.5), (-2.0, 1.5), (-2.5, -1.5), (1.0, -3.0)];
    let mut points = Vec::new();
    for (x, y) in ring {
        for z in [0.0, 1.0, 2.0, 3.0] {
            points.push(Vec3::new(x, y, z));
        }
    }
    let tube = NurbsSurface::new(u, clamped(3, &[]), points, Vec::new()).expect("a tube");
    let lines = check_singularities(&tube, region(4.5, 6.5, 0.2, 0.8));
    assert_eq!(values(&lines, ParameterAxis::V, SingularityKind::Seam), vec![5.0]);
    assert_eq!(
        values(&lines, ParameterAxis::V, SingularityKind::Joint(3)),
        vec![5.0, 6.0]
    );
    // A side that is one point is a pole.
    let mut points = Vec::new();
    for i in 0..4 {
        points.push(Vec3::new(0.0, 0.0, 2.0));
        for j in 1..4 {
            let (sine, cosine) = sin_cos(i as f64 * 0.4 - 0.6);
            points.push(Vec3::new(j as f64 * cosine, j as f64 * sine, 2.0 - 0.5 * j as f64));
        }
    }
    let cap = NurbsSurface::new(clamped(3, &[]), clamped(3, &[]), points, Vec::new()).expect("a cap");
    let lines = check_singularities(&cap, region(0.1, 0.9, 0.0, 0.9));
    assert_eq!(lines, vec![line(ParameterAxis::U, 0.0, SingularityKind::Pole)]);
    // The pole side is not continued, the others are: the ends of the range of the knots there are joints.
    let lines = check_singularities(&cap, region(0.0, 1.0, 0.0, 1.0));
    assert_eq!(values(&lines, ParameterAxis::U, SingularityKind::Joint(3)), vec![1.0]);
    assert_eq!(
        values(&lines, ParameterAxis::V, SingularityKind::Joint(3)),
        vec![0.0, 1.0]
    );
}

#[test]
fn an_extrusion_has_those_of_its_profile() {
    let ring = ExtrusionSurface::new(circle(0.0, 5.0), Vec3::Z);
    let lines = check_singularities(&ring, region(-1.0, 7.0, -2.0, 3.0));
    assert_eq!(values(&lines, ParameterAxis::V, SingularityKind::Seam), vec![0.0, TAU]);
    assert_eq!(lines.len(), 2);
    let cubic = ExtrusionSurface::new(Curve::Nurbs(Arc::new(cubic_profile())), Vec3::new(0.0, 0.6, 0.8));
    let lines = check_singularities(&cubic, region(0.1, 0.9, -2.0, 3.0));
    assert_eq!(lines, vec![line(ParameterAxis::V, 0.5, SingularityKind::Joint(3))]);
}

#[test]
fn a_blend_surface_has_the_knots_of_its_fit_and_the_seams_of_its_angle() {
    let blend = rim_round();
    let lines = check_singularities(&blend, region(0.0, 2.0, -1.0, 1.0));
    let knots = blend.knots(0.0, 2.0);
    assert_eq!(
        values(&lines, ParameterAxis::V, SingularityKind::Joint(3)),
        knots[1..knots.len() - 1].to_vec()
    );
    assert_eq!(values(&lines, ParameterAxis::U, SingularityKind::Seam), vec![0.0]);
    assert!(!blend.runs_out(0) && !blend.runs_out(1));
    assert_eq!(
        values(&lines, ParameterAxis::V, SingularityKind::Pole),
        Vec::<f64>::new()
    );
}

#[test]
fn a_sweep_has_those_of_its_profile_and_of_its_spine() {
    // A circle swept around a circle: the seams of the profile in u; the twisted frame repeats in no period of v.
    let ring = twisted_ring();
    let lines = check_singularities(&ring, region(-1.0, 7.0, 0.0, TAU));
    assert_eq!(
        lines,
        vec![
            line(ParameterAxis::V, 0.0, SingularityKind::Seam),
            line(ParameterAxis::V, TAU, SingularityKind::Seam)
        ]
    );
}

#[test]
fn a_loft_has_the_joints_of_its_sections_and_the_knots_of_its_weights() {
    let loft = loft();
    let lines = check_singularities(&loft, region(0.0, 1.0, 0.0, 2.0));
    // No seam, the loft not being a ring.
    assert_eq!(loft.periods(), (None, None));
    // The weights through three sections join at the middle node, and their extension at the first and the last.
    assert_eq!(
        values(&lines, ParameterAxis::U, SingularityKind::Joint(3)),
        vec![0.0, 1.0, 2.0]
    );
    // The circles and the ellipse are smooth, also at the quarters where their spans end; the cubic map of the last
    // section ends at 0 and 1, where its extension joins it C2.
    assert_eq!(
        values(&lines, ParameterAxis::V, SingularityKind::Joint(3)),
        vec![0.0, 1.0]
    );
    assert!(values(&lines, ParameterAxis::V, SingularityKind::Joint(2)).is_empty());
}

#[test]
fn a_loft_has_the_knots_of_a_curve_of_a_section_with_their_order() {
    // The cubic with a simple knot at 0.5, lofted to its translate: C2 there.
    let profile = Curve::Nurbs(Arc::new(cubic_profile()));
    let map = SectionMap::Affine {
        t_start: 0.0,
        t_end: 1.0,
    };
    let base = cubic_profile();
    let points = base.points().iter().map(|&p| p + Vec3::Z * 3.0).collect();
    let lifted = NurbsCurve::new(base.knots().clone(), points, Vec::new()).expect("a regular cubic");
    let lifted = Curve::Nurbs(Arc::new(lifted));
    let loft = LoftSurface::new(
        vec![LoftSection::new(profile, map), LoftSection::new(lifted, map)],
        LoftBlend::new(&[0.0, 1.0]),
    );
    let lines = check_singularities(&loft, region(0.2, 0.8, 0.0, 1.0));
    assert_eq!(values(&lines, ParameterAxis::V, SingularityKind::Joint(3)), vec![0.5]);
}

#[test]
fn a_loft_that_runs_straight_on_has_a_joint_of_the_first_order_at_the_ends_of_its_range() {
    // Beyond its own range [0, 1], which holds the one given, the sections run on along their tangents, without their
    // curvature: the joint of the first order there is the lowest, below that of the cubic map at the same places.
    let straight = loft().straight_beyond(Range::new(0.25, 0.75));
    let lines = check_singularities(&straight, region(-0.5, 1.5, 0.0, 2.0));
    assert_eq!(
        values(&lines, ParameterAxis::V, SingularityKind::Joint(2)),
        vec![0.0, 1.0]
    );
    assert!(values(&lines, ParameterAxis::V, SingularityKind::Joint(3)).is_empty());
}

#[test]
fn a_guided_loft_has_those_of_its_loft_and_of_its_guides() {
    let guided = tilted_segment();
    let r = region(0.0, 1.0, 0.0, 2.0);
    let lines = check_singularities(&guided, r);
    let of_loft = guided.loft().singularities(r);
    assert!(of_loft.iter().all(|l| lines.contains(l)), "{lines:?} holds {of_loft:?}");
}

#[test]
fn the_surface_forwards_to_its_type() {
    let sphere = Sphere::new(axes(), 2.0);
    let r = region(-0.5, 6.0, -FRAC_PI_2, FRAC_PI_2);
    assert_eq!(Surface::Sphere(sphere).singularities(r), sphere.singularities(r));
}

#[test]
fn a_point_within_the_tolerance_of_a_pole_lies_on_it_and_one_beyond_does_not() {
    // The special case of a point on the pole against points beside it: within the tolerance on the pole, beyond it
    // not, whatever the angle along the pole.
    let sphere = Surface::Sphere(Sphere::new(axes(), 2.0));
    let tol = 1e-5;
    for u in [0.0, 1.0, 4.0] {
        assert_eq!(sphere.pole_axis(Vec2::new(u, FRAC_PI_2), tol), Some(ParameterAxis::U));
        // 2 · δ from the pole on a sphere of radius 2.
        assert_eq!(
            sphere.pole_axis(Vec2::new(u, FRAC_PI_2 - 0.4 * tol), tol),
            Some(ParameterAxis::U)
        );
        assert_eq!(
            sphere.pole_axis(Vec2::new(u, -FRAC_PI_2 + 0.4 * tol), tol),
            Some(ParameterAxis::U)
        );
        assert_eq!(sphere.pole_axis(Vec2::new(u, FRAC_PI_2 - 0.6 * tol), tol), None);
        assert_eq!(sphere.pole_axis(Vec2::new(u, 0.0), tol), None);
    }
}

#[test]
fn the_poles_of_a_type_are_those_its_lines_name_over_its_range() {
    // The fixed list of the poles against the lines of the kind over a region that holds them all.
    let cone = Cone::new(axes(), 1.0, FRAC_PI_6);
    let sphere = Sphere::new(axes(), 2.0);
    let spindle = Torus::new(axes(), 1.0, 2.0);
    let end = spindle.spindle_end();
    let cases: [(Surface, Box2); 5] = [
        (Surface::Cone(cone), region(0.5, 1.5, cone.apex_v(), 3.0)),
        (Surface::Sphere(sphere), region(0.5, 1.5, -FRAC_PI_2, FRAC_PI_2)),
        (Surface::Torus(spindle), region(0.5, 1.5, -end, end)),
        (Surface::Torus(Torus::new(axes(), 5.0, 1.0)), region(0.5, 1.5, 0.5, 1.5)),
        (
            Surface::Cylinder(Cylinder::new(axes(), 2.0)),
            region(0.5, 1.5, -3.0, 3.0),
        ),
    ];
    for (surface, r) in cases {
        let named: Vec<Singularity> = surface
            .singularities(r)
            .into_iter()
            .filter(|l| l.kind == SingularityKind::Pole)
            .collect();
        assert_eq!(surface.poles(), named, "{surface:?}");
    }
    assert_eq!(Surface::Sphere(sphere).poles().len(), 2);
    assert_eq!(Surface::Cone(cone).poles().len(), 1);
    assert!(Surface::Blend(Arc::new(rim_round())).poles().is_empty());
}

#[test]
fn a_joint_of_an_order_up_to_the_third_limits_the_patches() {
    let joint = |k: usize| line(ParameterAxis::U, 0.5, SingularityKind::Joint(k));
    assert!(joint(2).limits_patches() && joint(3).limits_patches());
    assert!(!joint(4).limits_patches());
    assert!(!line(ParameterAxis::U, 0.5, SingularityKind::Pole).limits_patches());
    assert!(!line(ParameterAxis::U, 0.5, SingularityKind::Seam).limits_patches());
    assert_eq!(joint(3).joint_order(), Some(3));
    assert_eq!(line(ParameterAxis::V, 0.5, SingularityKind::Seam).joint_order(), None);
    assert_eq!(
        (
            joint(3).across(),
            line(ParameterAxis::V, 0.5, SingularityKind::Seam).across()
        ),
        (1, 0)
    );
}

#[test]
fn a_curve_names_the_joins_of_its_pieces_and_the_start_of_its_period() {
    // The conics are smooth; a cubic NURBS curve is C2 at its simple knot; a periodic NURBS curve starts its period at
    // its first knot.
    assert!(circle(0.0, 2.0).joints(-1.0, 8.0).is_empty());
    assert_eq!(circle(0.0, 2.0).period_start(), 0.0);
    let cubic = Curve::Nurbs(Arc::new(cubic_profile()));
    assert_eq!(cubic.joints(0.1, 0.9), vec![(0.5, 3)]);
    let knots = Arc::new(KnotVector::new(3, vec![2.0, 3.0, 4.0, 5.0, 6.0, 7.0], true).expect("periodic"));
    let points: Vec<Vec3> = (0..5)
        .map(|k| Vec3::new(f64::from(k), f64::from(k * k % 3), 0.0))
        .collect();
    let closed = Curve::Nurbs(Arc::new(
        crate::NurbsCurve::new(knots, points, Vec::new()).expect("a closed curve"),
    ));
    assert_eq!(closed.period_start(), 2.0);
    assert_eq!(closed.joints(2.5, 4.5), vec![(3.0, 3), (4.0, 3)]);
}

#[test]
fn a_curve_on_a_surface_has_the_joints_of_its_curve_in_the_plane_and_of_the_lines_it_meets() {
    use crate::{Line2, NurbsCurve2, PCurve, SurfaceCurve};
    // On a plane, which has no joints, the joints are those of the curve in the parameter plane: none on a line, the
    // simple knot of a cubic; the parametrization has the same.
    let plane = Surface::Plane(Plane::new(axes()));
    let line = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.3), Vec2::new(1.0, 0.0)));
    assert!(line.joints(0.0, 4.0).is_empty());
    let knots = Arc::new(KnotVector::new(3, vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0], false).expect("knots"));
    let points: Vec<Vec2> = (0..5).map(|k| Vec2::new(f64::from(k), f64::from(k * k % 3))).collect();
    let cubic = PCurve::Nurbs2(Arc::new(NurbsCurve2::new(knots, points, Vec::new()).expect("a curve")));
    assert_eq!(cubic.joints(0.1, 0.9), vec![(0.5, 3)]);
    let on_plane = SurfaceCurve::new(plane.clone(), cubic.clone());
    assert_eq!(on_plane.joints(0.1, 0.9), vec![(0.5, 3)]);
    assert_eq!(
        Curve::Surface(Arc::new(on_plane)).parameter_joints(0.1, 0.9),
        vec![(0.5, 3)]
    );
    assert!(SurfaceCurve::new(plane, line.clone()).joints(0.0, 4.0).is_empty());
    // Along u on a blend, the curve meets every joint line of the surface, at the knots of the fit: each lies on a
    // joint or within a span of the curve both of whose ends are joints, of the order of the line; a span that meets
    // no line adds none, and its parametrization, a line, has none.
    let blend = Surface::Blend(Arc::new(rim_round()));
    let Surface::Blend(b) = &blend else { unreachable!() };
    let breaks = b.knots(0.0, 2.0);
    let along = SurfaceCurve::new(blend.clone(), line);
    let joints = along.joints(0.0, 2.0);
    let spans = crate::CurveEval::spans(&along, 0.0, 2.0);
    let is_joint = |t: f64| joints.iter().any(|j| j.0 == t);
    assert!(joints.iter().all(|j| j.1 == 3 && spans.contains(&j.0)));
    for &k in &breaks[1..breaks.len() - 1] {
        assert!(
            spans
                .windows(2)
                .any(|w| w[0] <= k && k <= w[1] && is_joint(w[0]) && is_joint(w[1])),
            "the line at {k} lies within a span between joints"
        );
    }
    let crossing = |w: &[f64]| breaks.iter().any(|&k| w[0] <= k && k <= w[1]);
    for j in &joints {
        assert!(
            spans.windows(2).any(|w| crossing(w) && (w[0] == j.0 || w[1] == j.0)),
            "the joint at {} ends a span that meets a line",
            j.0
        );
    }
    assert!(Curve::Surface(Arc::new(along)).parameter_joints(0.0, 2.0).is_empty());
}
