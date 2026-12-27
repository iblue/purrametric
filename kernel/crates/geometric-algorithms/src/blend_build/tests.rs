//! The tests of the build of a blend surface: its cross sections, its march and run-outs, its fit in chunks and their
//! extension, and the evaluation of the surfaces it builds.

use pm_geometry::SectionStop;
use std::cell::Cell;
use std::collections::BTreeMap;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use pm_geometry::*;
use pm_numerics::*;
use pm_trace::{Counter, CounterSet, Trace, TraceLevel, monotonic_clock};

use super::run_out::in_order;
use super::{BLEND_MARCH_HALVINGS, Build, Room, SupportPoint, nearest_solution};
use crate::march::{MARCH_MAX_ANGLE, MARCH_TARGET_ANGLE};
use crate::prelude::*;
use pm_geometry::test_support::blend_fixtures::{
    box_edge_as_data, box_parts, circular, moving_blends_of, rim_parts, round_and_hole, seeds,
};
use pm_geometry::test_support::{
    check_surface_bounds, check_surface_derivatives, check_surface_transform, motion, plane, reflection,
};

/// How close the procedural surface comes to the folded one: the accuracy of the fit, doubled for the error
/// between the places of measurement.
const FIT_MATCH: f64 = 2.0 * pm_numerics::FIT_ACCURACY;

/// How close an exact cross section comes to the closed form: Newton stops when the centres from both supports
/// agree within its target, which near the axis of a torus moves the contact points by a few times that.
const SECTION_MATCH: f64 = pm_numerics::LINEAR_RESOLUTION / pm_numerics::TARGET_DIVISOR;

/// The blend between two supports, folded and procedural, the two compared: the same centres and contact points
/// and the same points at the same places of the blend. Returns the procedural one.
fn compare_with_folded(
    left: (&Surface, NormalSide),
    right: (&Surface, NormalSide),
    r: f64,
    edge: &Curve,
    range: (f64, f64),
    us: &[f64],
) -> Blended {
    let (t0, t1) = range;
    let l = BlendSupport::Surface(left.0.clone(), left.1);
    let rr = BlendSupport::Surface(right.0.clone(), right.1);
    let s = seeds(left.0, right.0, edge, t0);
    let folded = Surface::blend(
        &l,
        &rr,
        &circular(Law::Constant(r)),
        edge,
        t0,
        t1,
        true,
        BlendStart::Edge(s),
    )
    .expect("folds");
    assert!(folded.symmetry.is_some(), "folds");
    let general = Surface::blend(
        &l,
        &rr,
        &circular(Law::Constant(r)),
        edge,
        t0,
        t1,
        false,
        BlendStart::Edge(s),
    )
    .expect("builds");
    let Surface::Blend(b) = &general.surface else {
        panic!("a blend surface, got {:?}", general.surface)
    };
    let span = pm_numerics::Range::new(t0, t1);
    for u in [t0, span.middle(), t1] {
        let (centre, contact) = general.ball_and_contacts(u).expect("the general cross section");
        let (exact, feet) = folded.ball_and_contacts(u).expect("a symmetry");
        assert!(centre.dist(exact) < SECTION_MATCH);
        for (i, p) in contact.iter().enumerate() {
            assert!(p.dist(feet[i]) < SECTION_MATCH);
        }
    }
    let exact = folded.centre_length(span).expect("a closed form");
    let fitted = general.centre_length(span).expect("a fitted centre path");
    assert!(
        (exact - fitted).abs() < SECTION_MATCH,
        "centre lengths {exact} and {fitted}"
    );
    let b = b.extended(
        us.iter().fold(t0, |a, &u| a.min(u)),
        us.iter().fold(t1, |a, &u| a.max(u)),
    );
    let (vl, vr) = folded.contact_places();
    for &u in us {
        let c = b.section_at(u).expect("a cross section");
        assert!(c.ball.dist(folded.centre_at(u)) < SECTION_MATCH, "the centre at {u}");
        for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
            let want = folded.contact(side, u, u).expect("folded").curve.eval(u);
            assert!(
                c.contacts[i].position.dist(want) < SECTION_MATCH,
                "the contact point at {u}"
            );
            assert!(
                (c.contacts[i].position.dist(c.ball) - r).abs() < SECTION_MATCH,
                "at distance r"
            );
        }
        for k in 0..=4 {
            let v = vl + (vr - vl) * k as f64 / 4.0;
            let f = folded.on_surface(u, v);
            assert!(
                b.eval(u, v).dist(folded.surface.eval(f.x, f.y)) < FIT_MATCH,
                "the surface at ({u}, {v})"
            );
        }
    }
    general
}

/// G1 at the supports: along each contact curve the normal of the blend is that of its support, up to the sign.
fn check_tangent_to_supports(b: &BlendSurface, us: &[f64]) {
    for &u in us {
        let c = b.section_at(u).expect("a cross section");
        for (i, side) in [SupportSide::Left, SupportSide::Right].into_iter().enumerate() {
            let s = b.support(side).surface();
            let uv = c.contacts[i].uv;
            let n = s.normal(uv.x, uv.y);
            let m = b.normal(u, c.contacts[i].v);
            assert!(n.cross(m).length() < 1e-5, "G1 at the {side:?} support at {u}");
        }
    }
}

/// The surface along the half of the ellipse where two cylinders of radius `tube`, about the axes x and y, cross
/// with z ≥ 0 or z ≤ 0 on the side x, y > 0, from the top of one to its bottom: the supports touch at both ends, a
/// T of two tubes.
pub(crate) fn tubes_in_a_t(tube: f64, r: f64) -> BlendSurface {
    let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
    let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
    let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
    // The ellipse in the plane x = y, its minor axis along −z at t = π/2.
    let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
    let edge = Curve::Ellipse(Ellipse::new(plane, tube * sqrt(2.0), tube));
    let (t0, t1) = (-PI / 2.0, PI / 2.0);
    let ends = |t: f64| seeds(&along_y, &along_x, &edge, t);
    let start = RunOutStart::Grown(0.0, ends(0.0));
    let (first, last) = (ends(t0), ends(t1));
    BlendSurface::new(
        BlendSupport::Surface(along_y, NormalSide::Positive),
        BlendSupport::Surface(along_x, NormalSide::Positive),
        circular(Law::Constant(r)),
        edge,
        t0,
        t1,
        BlendStart::RunOuts(BlendRunOuts {
            start,
            ends: [Some(RunOutEnd::Tangent(first)), Some(RunOutEnd::Tangent(last))],
        }),
    )
    .expect("a ball fits along the whole edge")
}

#[test]
fn a_ball_between_two_tubes_runs_out_where_they_touch() {
    let (tube, r) = (7.25, 10.0);
    let b = tubes_in_a_t(tube, r);
    let (t0, t1) = b.range();
    assert!(b.runs_out(0) && b.runs_out(1));
    for t in [t0, t1] {
        let c = b.section_at(t).expect("the limit is a cross section");
        let touch = c.contacts[0].position;
        assert!(touch.dist(c.contacts[1].position) < LINEAR_RESOLUTION);
        assert!(c.ball.dist(touch) - r < LINEAR_RESOLUTION);
        assert!(c.contacts[0].v.abs() < ANGULAR_RESOLUTION && c.contacts[1].v.abs() < ANGULAR_RESOLUTION);
    }
    // Everywhere the ball lies on the offset of both cylinders, in the plane of the ellipse, and the band between
    // its contact points on the ball: the rolled surface, by its definition.
    for i in 0..=32 {
        let u = t0 + (t1 - t0) * f64::from(i) / 32.0;
        let m = b.circle(u);
        let c = b.section_at(u).expect("a cross section along the edge");
        let (x, y, z) = (c.ball.x, c.ball.y, c.ball.z);
        assert!((sqrt(x * x + z * z) - tube - r).abs() < CARRIED_CONTACT_ACCURACY);
        assert!((sqrt(y * y + z * z) - tube - r).abs() < CARRIED_CONTACT_ACCURACY);
        assert!((x - y).abs() < CARRIED_CONTACT_ACCURACY);
        assert!((m.at(0.0).dist(c.ball) - r).abs() < FIT_MATCH);
        let span = c.contacts[1].v - c.contacts[0].v;
        assert!(
            span > -ANGULAR_RESOLUTION,
            "the contact points keep their order: {span}"
        );
    }
}

#[test]
fn a_surface_that_runs_out_has_nothing_beyond_that_end() {
    let b = tubes_in_a_t(7.25, 10.0);
    let (t0, t1) = b.range();
    let region = Box2::new(Vec2::new(t0 - 1.0, -PI), Vec2::new(t1 + 1.0, PI));
    let domain = b.domain(region);
    assert_eq!(domain.range.min.x, t0);
    assert_eq!(domain.range.max.x, t1);
    assert_eq!(domain.limit(SurfaceSide::UMin), Some(DomainLimit::NoSection));
    assert_eq!(domain.limit(SurfaceSide::UMax), Some(DomainLimit::NoSection));
}

#[test]
fn a_surface_that_runs_out_at_one_end_has_no_section_where_it_would_run_out_again_beyond_the_other() {
    let (tube, r) = (0.6, 0.4);
    let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
    let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
    let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
    let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
    let edge = Curve::Ellipse(Ellipse::new(plane, tube * sqrt(2.0), tube));
    let (t0, t1) = (-PI / 2.0, 0.0);
    let (start, first) = (
        seeds(&along_y, &along_x, &edge, (t0 + t1) / 2.0),
        seeds(&along_y, &along_x, &edge, t0),
    );
    let b = BlendSurface::new(
        BlendSupport::Surface(along_y, NormalSide::Positive),
        BlendSupport::Surface(along_x, NormalSide::Positive),
        circular(Law::Constant(r)),
        edge,
        t0,
        t1,
        BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown((t0 + t1) / 2.0, start),
            ends: [Some(RunOutEnd::Tangent(first)), None],
        }),
    )
    .expect("a ball fits along the edge");
    assert!(b.runs_out(0) && !b.runs_out(1));
    // The supports touch again at π/2, beyond the end of the range: the continuation ends before it, without a
    // section whose contact points lie at the shoulder.
    let far = PI / 2.0;
    let b = b.extended(t0, far + 1.0);
    let domain = b.domain(Box2::new(Vec2::new(t0, -PI), Vec2::new(far + 1.0, PI)));
    assert!(domain.range.max.x > t1, "the surface continues beyond its range");
    assert!(
        domain.range.max.x < far,
        "it ends before the supports touch: {}",
        domain.range.max.x
    );
    assert_eq!(domain.limit(SurfaceSide::UMax), Some(DomainLimit::NoSection));
    // What the continuation has is the ball of the blend: its far side stays on the tube of the ball, where beside
    // the second touch the plane of a circle would turn freely.
    let (lo, hi) = (t1, domain.range.max.x);
    let box_of_end = b.bounding_box(Box2::new(Vec2::new(lo, -PI), Vec2::new(hi, PI)));
    assert!(box_of_end.diagonal() < 4.0 * (tube + r), "{}", box_of_end.diagonal());
}

#[test]
fn a_band_that_runs_out_at_one_end_only_folds_at_its_shoulder_where_one_closed_at_both_ends_does_not() {
    // The round of r = 20 of two tubes of 7.25 in a T: at the middle of the edge the path of the centre has a
    // radius of 19.27, below the radius, so that the shoulder runs backwards there while the contact curves run
    // forward.
    let (tube, r) = (7.25, 20.0);
    let both = tubes_in_a_t(tube, r);
    let (t0, t1) = both.range();
    assert_eq!(
        both.band_folds(t0, t1),
        None,
        "closed at both run-outs: the contact points only"
    );
    let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
    let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
    let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
    let plane = Frame::new(Vec3::ZERO, Vec3::new(-1.0, 1.0, 0.0), Vec3::new(1.0, 1.0, 0.0)).expect("a frame");
    let edge = Curve::Ellipse(Ellipse::new(plane, tube * sqrt(2.0), tube));
    let half = 0.0;
    let (start, first) = (
        seeds(&along_y, &along_x, &edge, t0 / 2.0),
        seeds(&along_y, &along_x, &edge, t0),
    );
    let one = BlendSurface::new(
        BlendSupport::Surface(along_y, NormalSide::Positive),
        BlendSupport::Surface(along_x, NormalSide::Positive),
        circular(Law::Constant(r)),
        edge,
        t0,
        half,
        BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(t0 / 2.0, start),
            ends: [Some(RunOutEnd::Tangent(first)), None],
        }),
    )
    .expect("a ball fits along the half of the edge");
    // The same band, checked as a surface without run-outs: it folds at the end in the middle of the edge.
    let at = one
        .band_folds(t0, half)
        .expect("the shoulder runs backwards at the middle of the edge");
    assert!(at > t0 / 2.0, "the fold lies near the middle of the edge: {at}");
}

#[test]
fn a_surface_that_runs_out_is_regular_at_that_end() {
    let b = tubes_in_a_t(7.25, 10.0);
    let (t0, t1) = b.range();
    for u in [t0, t1] {
        let d = b.derivatives(u, 0.0, 1);
        assert!(d.at(1, 0).length() > ANGULAR_RESOLUTION);
        assert!(d.at(0, 1).length() > ANGULAR_RESOLUTION);
    }
}

/// The front plane y = 0 and the top plane z = 10 of a box, both with the centre of a ball in the material, and a line
/// along x on the top plane `shift` away from their corner edge towards the inside of the top: the supports, the
/// cross section of r = 2 and the edge of [`BlendSurface::contact_offsets`] and of a surface along it, with the seeds
/// at x = `at`.
fn shifted_corner(shift: f64, at: f64) -> (BlendSupport, BlendSupport, Arc<BlendSection>, Curve, [Vec2; 2]) {
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, shift, 10.0), Vec3::X));
    let s = seeds(&front, &top, &edge, at);
    (
        BlendSupport::Surface(front, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        circular(Law::Constant(2.0)),
        edge,
        s,
    )
}

#[test]
fn the_contact_offsets_of_a_ball_tell_on_which_side_of_the_edge_its_contact_curves_pass() {
    let offsets = |shift: f64| {
        let (left, right, section, edge, s) = shifted_corner(shift, 1.0);
        BlendSurface::contact_offsets(left, right, section, edge, (0.0, 5.0), 1.0, s).expect("a ball in the corner")
    };
    // At the corner both contact points lie an eighth of a turn from the shoulder, each on its side.
    let quarter = PI / 4.0 * 2.0;
    let [left, right] = offsets(0.0);
    assert!(
        (left + quarter).abs() < 1e-9 && (right - quarter).abs() < 1e-9,
        "{left}, {right}"
    );
    // The ball stays where it is; the edge 2 inside the top runs through its contact point there, and beyond it the
    // contact curve on the top passes the edge on the far side.
    let [left, right] = offsets(2.0);
    assert!(left < -LINEAR_RESOLUTION && right.abs() < 1e-9, "{left}, {right}");
    let [_, right] = offsets(3.0);
    assert!(right < -LINEAR_RESOLUTION, "{right}");
}

#[test]
fn a_ball_between_supports_that_touch_along_the_edge_has_no_contact_offsets() {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    let s = seeds(&top, &top, &edge, 1.0);
    let support = BlendSupport::Surface(top, NormalSide::Negative);
    let found = BlendSurface::contact_offsets(
        support.clone(),
        support,
        circular(Law::Constant(2.0)),
        edge,
        (0.0, 5.0),
        1.0,
        s,
    );
    assert_eq!(found, Err(super::unsolved(1.0)(pm_numerics::SolveError::Singular)));
}

#[test]
fn a_surface_whose_contact_curve_meets_the_edge_at_an_end_has_its_contact_point_at_the_shoulder_there() {
    // Along the edge 2 inside the top the contact curve on the top lies on it: at the shoulder of every cross section.
    // A plain surface has no cross section there; one that runs out where that contact curve meets the edge does, and
    // its cross section there is the one of the corner, without a limit.
    let (left, right, section, edge, s) = shifted_corner(2.0, 0.0);
    let plain = BlendSurface::new(
        left.clone(),
        right.clone(),
        section.clone(),
        edge.clone(),
        0.0,
        5.0,
        BlendStart::Edge(s),
    );
    assert!(matches!(plain, Err(BlendSurfaceError::NoSection(_))), "{plain:?}");
    let meets = BlendSurface::new(
        left,
        right,
        section,
        edge,
        0.0,
        5.0,
        BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(2.5, s),
            ends: [Some(RunOutEnd::Meets), None],
        }),
    )
    .expect("a ball along the whole edge");
    assert!(
        !meets.runs_out(0) && !meets.runs_out(1),
        "no limit at an end where the supports open"
    );
    let c = meets.section_at(0.0).expect("a cross section at the end");
    assert!(c.ball.dist(Vec3::new(0.0, 2.0, 8.0)) < SECTION_MATCH, "{:?}", c.ball);
    assert!(c.contacts[1].position.dist(Vec3::new(0.0, 2.0, 10.0)) < SECTION_MATCH);
}

#[test]
fn the_ends_where_a_blend_runs_out_name_where_its_supports_touch() {
    let point = [Vec2::new(1.0, 2.0), Vec2::new(3.0, 4.0)];
    assert_eq!(RunOutEnd::Tangent(point).touch(), Some(point));
    assert_eq!(RunOutEnd::Modelled(point).touch(), Some(point));
    assert_eq!(RunOutEnd::Meets.touch(), None);
    let ends = BlendRunOuts {
        start: RunOutStart::Grown(0.5, point),
        ends: [Some(RunOutEnd::Meets), Some(RunOutEnd::Tangent(point))],
    };
    assert_eq!(ends.touches(), [None, Some(point)]);
    // A start grown from the edge and one at a known cross section both name their place.
    assert_eq!(RunOutStart::Grown(0.5, point).at(), 0.5);
    assert_eq!(RunOutStart::Section(0.0, point).at(), 0.0);
}

/// The quarter of the ellipse of [`tubes_in_a_t`] from its middle to its end below, as a rational cubic NURBS over
/// [0, 1] (the rational quadratic arc raised by one degree), with the knots `extra` inserted: the same curve with
/// the same parameter and more spans.
pub(crate) fn quarter_ellipse_with_knots(tube: f64, extra: &[f64]) -> Curve {
    let corner = std::f64::consts::FRAC_1_SQRT_2;
    // The quadratic arc in homogeneous points (w · P, w), raised: Q₁ = (P₀ + 2 P₁) / 3, Q₂ = (2 P₁ + P₂) / 3.
    let quadratic = [
        (Vec3::new(tube, tube, 0.0), 1.0),
        (Vec3::new(tube, tube, -tube) * corner, corner),
        (Vec3::new(0.0, 0.0, -tube), 1.0),
    ];
    let between = |a: (Vec3, f64), b: (Vec3, f64)| ((a.0 + b.0 * 2.0) * (1.0 / 3.0), (a.1 + b.1 * 2.0) / 3.0);
    let mut lines = vec![vec![
        quadratic[0],
        between(quadratic[0], quadratic[1]),
        between(quadratic[2], quadratic[1]),
        quadratic[2],
    ]];
    let mut knots = vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    for &u in extra {
        insert_knot(3, &mut knots, &mut lines, u);
    }
    let (points, weights): (Vec<Vec3>, Vec<f64>) = lines[0].iter().map(|&(p, w)| (p * (1.0 / w), w)).unzip();
    let knots = Arc::new(KnotVector::new(3, knots, false).expect("clamped knots"));
    Curve::Nurbs(Arc::new(Nurbs::new(knots, points, weights).expect("a regular arc")))
}

/// The definition of the blend of r = `r` between two tubes of radius `tube` in a T along `edge`, a quarter of their
/// ellipse ([`quarter_ellipse_with_knots`]), which runs out at its end 1, where the tubes touch.
pub(crate) fn tubes_in_a_t_definition(tube: f64, edge: Curve, r: f64) -> BlendDefinition {
    let frame = |z: Vec3| Frame::new(Vec3::ZERO, z, z.any_perpendicular()).expect("an axis");
    let along_x = Surface::Cylinder(Cylinder::new(frame(Vec3::new(1.0, 0.0, 0.0)), tube));
    let along_y = Surface::Cylinder(Cylinder::new(frame(Vec3::new(0.0, 1.0, 0.0)), tube));
    let start = RunOutStart::Grown(0.5, seeds(&along_y, &along_x, &edge, 0.5));
    let last = seeds(&along_y, &along_x, &edge, 1.0);
    BlendDefinition::new(
        BlendSupport::Surface(along_y, NormalSide::Positive),
        BlendSupport::Surface(along_x, NormalSide::Positive),
        circular(Law::Constant(r)),
        edge,
        (0.0, 1.0),
        BlendStart::RunOuts(BlendRunOuts {
            start,
            ends: [None, Some(RunOutEnd::Tangent(last))],
        }),
    )
    .expect("a circle between two surfaces")
}

/// The surface of `definition` built along its edge, whatever guides its cross sections by the rule of the build
/// ([`super::guide::spine_guides`]): the build of the run-out along the edge, which a blend of a radius that varies
/// takes, on a fixture of constant radius.
pub(crate) fn along_the_edge(definition: BlendDefinition) -> BlendSurface {
    super::built(BlendBuild::new(definition, None).expect("a build"), None).expect("a ball fits along the whole edge")
}

/// The blend of r = `r` between two tubes of radius `tube` in a T along `edge`, a quarter of their ellipse
/// ([`quarter_ellipse_with_knots`]), which runs out at its end 1, where the tubes touch, built along the edge: the
/// fixture of the breaks of the edge beside a run-out.
fn tubes_in_a_t_along(tube: f64, edge: Curve, r: f64) -> BlendSurface {
    along_the_edge(tubes_in_a_t_definition(tube, edge, r))
}

/// The surface of `definition` built by the rule of the build, along its edge or over its spine.
fn by_the_rule(d: &BlendDefinition) -> Result<BlendSurface, BlendSurfaceError> {
    BlendSurface::new_continued(
        d.left().clone(),
        d.right().clone(),
        d.section().clone(),
        d.edge().clone(),
        (d.t0(), d.t1()),
        *d.start(),
        None,
    )
}

/// The definition `d` with the cross sections beside its tangent ends modelled ([`RunOutEnd::Modelled`]).
fn with_modelled_ends(d: &BlendDefinition) -> BlendDefinition {
    let BlendStart::RunOuts(run_outs) = *d.start() else {
        panic!("a blend that runs out");
    };
    let modelled = |end: RunOutEnd| end.touch().map_or(end, RunOutEnd::Modelled);
    BlendDefinition::new(
        d.left().clone(),
        d.right().clone(),
        d.section().clone(),
        d.edge().clone(),
        (d.t0(), d.t1()),
        BlendStart::RunOuts(BlendRunOuts {
            ends: run_outs.ends.map(|end| end.map(modelled)),
            ..run_outs
        }),
    )
    .expect("a circle between two surfaces")
}

/// The blend of r = `r` between two tubes of 7.25 in a T ([`tubes_in_a_t_along`]) with the cross sections beside its
/// end 1 modelled.
fn modelled_tubes_in_a_t(r: f64) -> BlendSurface {
    let edge = quarter_ellipse_with_knots(7.25, &[]);
    along_the_edge(with_modelled_ends(&tubes_in_a_t_definition(7.25, edge, r)))
}

#[test]
fn a_fit_through_an_edge_with_many_knots_merges_the_spans_it_does_not_need() {
    // The same quarter of an ellipse with 63 more knots, which leave its geometry as it is: the fit starts at every
    // span of the edge and halves them where it must, ending with 97 knots over [0, 0.75] where the fit of the plain
    // edge, which starts from one span, has 37. Coarsened, it keeps not a quarter more than the plain one and still
    // meets the accuracy against the exact cross sections.
    let (tube, r) = (7.25, 10.0);
    let extra: Vec<f64> = (1..64).map(|k| k as f64 / 64.0).collect();
    let plain = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &[]), r);
    let knotted = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &extra), r);
    let inner = |b: &BlendSurface| b.knots(0.0, 0.75).len();
    assert!(
        4 * inner(&knotted) <= 5 * inner(&plain),
        "{} against {}",
        inner(&knotted),
        inner(&plain)
    );
    for k in 0..=24 {
        let u = 0.75 * k as f64 / 24.0;
        let (a, b) = (plain.circle(u), knotted.circle(u));
        assert!(a.centre.dist(b.centre) < 2.0 * FIT_TRUE_ACCURACY, "the centres at {u}");
    }
}

#[test]
fn a_fit_that_runs_out_keeps_its_circles_where_the_breaks_of_the_edge_crowd_at_the_end() {
    // Breaks of the edge down to 4⁻¹² before the run-out at 1, as a trace refines towards the tangent point of its
    // supports. With the rate at the end from cross sections beside it within the last of them, where the system
    // resolves no rate, the fit did not converge at all; now its circles keep their radius and their plane follows
    // that of the same edge without the breaks. Both are measured beside the band, where only the motion of the
    // circle, not the band, decides them, and the band is what the fit is measured against near a run-out.
    let (tube, r) = (7.25, 10.0);
    let crowded: Vec<f64> = std::iter::successors(Some(0.25), |d| Some(d * 0.25))
        .take(12)
        .map(|d| 1.0 - d)
        .collect();
    let plain = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &[]), r);
    let refined = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &crowded), r);
    for d in std::iter::successors(Some(0.1), |d| Some(d * 0.1)).take(9) {
        let u = 1.0 - d;
        let (a, b) = (plain.circle(u), refined.circle(u));
        for c in [a, b] {
            assert!(
                (c.x.length() - r).abs() < LINEAR_RESOLUTION,
                "|X| = r at {u}: {}",
                c.x.length()
            );
            assert!(
                (c.y.length() - r).abs() < LINEAR_RESOLUTION,
                "|Y| = r at {u}: {}",
                c.y.length()
            );
        }
        // A thousandth: the planes turned freely by tens of degrees before.
        let axis = |c: SectionCircle| c.x.cross(c.y).normalized().expect("a circle");
        let turn = axis(a).cross(axis(b)).length();
        assert!(turn < 1e-3, "the planes of both circles at {u} agree: {turn}");
    }
}

/// The build of the definition of `b` before a limit at a run-out is known: every cross section it solves is one of
/// the general system, also where the surface has the limit or a modelled one.
fn without_limits(b: &BlendSurface) -> BlendBuild {
    BlendBuild::new(b.definition().clone(), None).expect("a build")
}

/// The anchor of the run-out at the end 1 of `b`, from its data.
fn anchor_at_one(b: &BlendSurface) -> SectionSolution {
    let limit = b.data().run_outs()[1].as_ref().expect("the surface runs out at 1");
    match limit.beside {
        BesideRunOut::Solved {
            anchor: (anchor, _), ..
        } => anchor,
        BesideRunOut::Modelled(_) => panic!("the cross sections beside the end are solved"),
    }
}

/// The ball by which the cross sections beside the run-out at the end `k` of `b` are modelled, from its data.
fn modelled_ball(b: &BlendSurface, k: usize) -> ModelledBall {
    let limit = b.data().run_outs()[k].as_ref().expect("the surface runs out there");
    match limit.beside {
        BesideRunOut::Modelled(ball) => ball,
        BesideRunOut::Solved { .. } => panic!("the cross sections beside the end are modelled"),
    }
}

/// Checks the contract of the anchor of a run-out at `end` of `b`: the anchor is conditioned, and the cross section
/// halfway from it to the end is not, so that the stretch from the anchor to the end is at most twice the part of it
/// where the cross sections are not conditioned (their opening grows with the distance from the end here).
fn check_anchor(b: &BlendSurface, anchor: &SectionSolution, end: f64) {
    let build = Build::of_surface(b);
    assert!(
        build.is_conditioned(anchor),
        "the anchor at {} is conditioned",
        anchor.u
    );
    let half = build.march(anchor, (anchor.u + end) / 2.0).expect("a cross section");
    assert!(
        !build.is_conditioned(&half),
        "halfway from the anchor at {} to the end the cross section is not conditioned",
        anchor.u
    );
}

#[test]
fn the_anchor_of_a_run_out_lies_next_to_where_its_cross_sections_are_not_conditioned() {
    // One span from the start of the march at 0.5 to the run-out at 1: no break of the edge bounds the stretch over
    // which the motion of the ball is modelled. Before, its anchor was the start, half the edge away from the end,
    // and a model over that long a stretch stalled the fit of a round along a loft rail of one span.
    let tube = 7.25;
    for r in [2.0, 10.0] {
        let b = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &[]), r);
        let anchor = anchor_at_one(&b);
        check_anchor(&b, &anchor, 1.0);
        assert!(anchor.u > 0.5, "the anchor at {} left the start", anchor.u);
        assert!(1.0 - anchor.u < 1e-2, "the anchor at {} lies next to the end", anchor.u);
    }
}

#[test]
fn the_anchor_of_a_run_out_is_the_last_conditioned_break_where_the_breaks_halve_towards_the_end() {
    // Breaks at 1 − 2⁻ᵏ, as a trace halves its spans towards the tangent point of its supports: the first break that
    // is not conditioned lies half as far from the end as the last one that is, the stretch is at most twice the part
    // not conditioned, and that break is the anchor, with no march of a bisection. The same contract as without the
    // breaks.
    let tube = 7.25;
    let r = 10.0;
    let halving: Vec<f64> = std::iter::successors(Some(0.25), |d| Some(d * 0.5))
        .take(16)
        .map(|d| 1.0 - d)
        .collect();
    let b = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &halving), r);
    let anchor = anchor_at_one(&b);
    check_anchor(&b, &anchor, 1.0);
    assert!(
        halving.contains(&anchor.u),
        "the anchor at {} is a break of the edge",
        anchor.u
    );
    let plain = anchor_at_one(&tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &[]), r));
    assert!(
        (1.0 - plain.u) <= 2.0 * (1.0 - anchor.u) && (1.0 - anchor.u) <= 2.0 * (1.0 - plain.u),
        "both anchors bracket the same part not conditioned: {} and {}",
        anchor.u,
        plain.u
    );
}

#[test]
fn the_anchor_of_a_run_out_takes_the_cross_sections_known_on_the_way_as_places_of_its_bisection() {
    let tube = 7.25;
    let b = tubes_in_a_t_along(tube, quarter_ellipse_with_knots(tube, &[]), 10.0);
    let build = Build::of_surface(&b);
    let start = solution_at(&b, 0.5);
    let bisected = build.run_out_anchor(1.0, (start, 1.0), [].iter()).expect("an anchor");
    check_anchor(&b, &bisected, 1.0);
    // Known cross sections within the bracket narrow it: a conditioned one becomes the anchor, one that is not its
    // other side; one outside the bracket is passed over. Each anchor keeps the contract of the bisection alone.
    let near = 1.0 - (1.0 - bisected.u) / 4.0;
    let known: Vec<SectionSolution> = [0.25, 0.75, 0.9, near]
        .iter()
        .map(|&u| build.march(&start, u).expect("a cross section"))
        .collect();
    assert!(build.is_conditioned(&known[2]) && !build.is_conditioned(&known[3]));
    let narrowed = build
        .run_out_anchor(1.0, (start, 1.0), known.iter())
        .expect("an anchor");
    check_anchor(&b, &narrowed, 1.0);
    assert!(
        narrowed.u > 0.9 && narrowed.u < near,
        "between the known ones: {}",
        narrowed.u
    );
    // Where the place not conditioned lies close enough to the end, halfway from the inner cross section to it, the
    // anchor is the inner cross section itself; the known ones lie outside that bracket.
    let halfway = (bisected.u + 1.0) / 2.0;
    let close = build
        .run_out_anchor(1.0, (bisected, halfway), known.iter())
        .expect("an anchor");
    assert_eq!(close.u, bisected.u);
    assert_eq!(close.x, bisected.x);
}

/// The plane z = 0 and the patch z = −(a·x² + `lacking`)·y over x in [0, `length`], y in [−`width`, `width`] (degree 2
/// in u = x / length, 1 in v = (y / width + 1) / 2), with the line along x where both meet: the normals of the two
/// differ by the angle a·x² + `lacking` along the line. Seen from above, the patch bends down beyond y = 0.
fn hardly_opening_parts(a: f64, lacking: f64, (length, width): (f64, f64)) -> (Surface, Surface, Curve) {
    opening_parts(&[lacking, lacking, a * length * length + lacking], (length, width))
}

/// The parts of [`hardly_opening_parts`] with the patch z = −s(x)·y, whose slope s is the polynomial of the Bernstein
/// coefficients `slopes` over [0, `length`], in u of the degree of that polynomial.
fn opening_parts(slopes: &[f64], (length, width): (f64, f64)) -> (Surface, Surface, Curve) {
    let degree = slopes.len() - 1;
    let ends = [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat();
    let u = Arc::new(KnotVector::new(degree, ends, false).expect("clamped"));
    let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("clamped"));
    let points: Vec<Vec3> = slopes
        .iter()
        .enumerate()
        .flat_map(|(i, slope)| {
            let x = length * i as f64 / degree as f64;
            [-width, width].map(|y| Vec3::new(x, y, -slope * y))
        })
        .collect();
    let weights = vec![1.0; points.len()];
    let patch = Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")));
    (
        plane(Vec3::ZERO, Vec3::Z),
        patch,
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
    )
}

/// The definition of the round of the law `radius` above the line of [`hardly_opening_parts`] over the length of the
/// patch, which runs out at 0, grown from its middle.
fn hardly_opening_definition(a: f64, lacking: f64, (length, width): (f64, f64), radius: Law) -> BlendDefinition {
    running_out_at_the_start(hardly_opening_parts(a, lacking, (length, width)), length, radius)
}

/// The definition of the round of the law `radius` above the line of `parts`, parts as those of
/// [`hardly_opening_parts`] over [0, `length`] (the first of them may be such a patch as well), which runs out at 0,
/// grown from its middle.
fn running_out_at_the_start(
    (flat, patch, edge): (Surface, Surface, Curve),
    length: f64,
    radius: Law,
) -> BlendDefinition {
    // On a patch v = 1/2 is the line y = 0; on the plane the place of the point of the line.
    let seeds = |t: f64| {
        let on_patch = Vec2::new(t / length, 0.5);
        [flat.uv_of(edge.eval(t), Vec2::ZERO).unwrap_or(on_patch), on_patch]
    };
    let (middle, end) = (seeds(length / 2.0), seeds(0.0));
    BlendDefinition::new(
        BlendSupport::Surface(flat.clone(), NormalSide::Positive),
        BlendSupport::Surface(patch, NormalSide::Positive),
        circular(radius),
        edge.clone(),
        (0.0, length),
        BlendStart::RunOuts(BlendRunOuts {
            start: RunOutStart::Grown(length / 2.0, middle),
            ends: [Some(RunOutEnd::Tangent(end)), None],
        }),
    )
    .expect("a circle between two surfaces")
}

/// The parts of [`hardly_opening_parts`] over x in [0, 1], y in [−1, 1] whose supports touch to the second order at
/// x = 0, as the two Faces of the spoke of a dart of a Subd body do at the dart.
fn second_order_touch_parts(a: f64) -> (Surface, Surface, Curve) {
    hardly_opening_parts(a, 0.0, (1.0, 1.0))
}

/// The definition of the round of r = `r` above the line of [`second_order_touch_parts`] over [0, 1], which runs out
/// at 0, where the supports touch to the second order, grown from its middle.
fn second_order_touch_definition(a: f64, r: f64) -> BlendDefinition {
    hardly_opening_definition(a, 0.0, (1.0, 1.0), Law::Constant(r))
}

/// The round of [`second_order_touch_definition`], built by the rule of the build: over its spine.
fn second_order_touch_round(a: f64, r: f64) -> BlendSurface {
    by_the_rule(&second_order_touch_definition(a, r)).expect("a ball fits along the whole edge and runs out at 0")
}

/// The round of [`second_order_touch_round`] with the cross sections beside its end 0 modelled.
fn modelled_second_order_touch_round(a: f64, r: f64) -> BlendSurface {
    by_the_rule(&with_modelled_ends(&second_order_touch_definition(a, r)))
        .expect("a ball fits along the whole edge and runs out at 0")
}

/// The opening of the supports at the contact points of the exact cross section of `b` at u.
fn opening_at(b: &BlendSurface, u: f64) -> f64 {
    let c = b.section_at(u).expect("a cross section");
    let normal = |side: SupportSide, uv: Vec2| b.support(side).surface().normal(uv.x, uv.y);
    normal(SupportSide::Left, c.contacts[0].uv)
        .cross(normal(SupportSide::Right, c.contacts[1].uv))
        .length()
}

#[test]
fn a_round_runs_out_where_its_supports_touch_to_the_second_order() {
    // The opening closes like the square of the distance from the end, x² here: the stretch whose cross sections are
    // not conditioned is long (the opening of a conditioned one, 3.2e-3, is reached at u = 0.057). The system, solved
    // below its target, tells where they lie down to an opening of 1.6e-5 at u = 0.004, and resolves their motion from
    // the opening on at which the rounding at the ball over the accuracy allows it (6e-5, at u = 0.008). The fit meets
    // the exact cross sections all over that stretch, whether the surface solves them there or models them.
    for (b, modelled) in [
        (second_order_touch_round(1.0, 0.1), false),
        (modelled_second_order_touch_round(1.0, 0.1), true),
    ] {
        assert!(matches!(b.definition().guide(), BlendGuide::Spine(_)));
        let ratio = opening_at(&b, 0.02) / opening_at(&b, 0.01);
        assert!(
            (ratio - 4.0).abs() < 0.1,
            "the supports touch to the second order: {ratio}"
        );
        let free = without_limits(&b);
        let build = Build::of(&free);
        let first = build.first().expect("a cross section at the start");
        for u in [0.004, 0.01, 0.02, 0.03, 0.045] {
            assert_eq!(Build::of_surface(&b).beside_run_out(u).is_some(), modelled, "at {u}");
            let s = build.march(&first, u).expect("a cross section of the general system");
            assert!(!build.is_conditioned(&s), "the cross section at {u} is not conditioned");
            assert!(u < 0.008 || build.resolves_its_motion(&s), "the motion at {u}");
            // The general case: the fit against the exact cross section there.
            let [left, right] = build.contact_deviation(&b.fitted_point(u), &s);
            assert!(
                left <= 2.0 * FIT_ACCURACY && right <= 2.0 * FIT_ACCURACY,
                "the fit carries the contact points at {u}: {left:e}, {right:e}"
            );
        }
    }
}

/// The places of [0, 1] halfway and nearer to a run-out at which the modelled cross sections are asked, as parts of the
/// way from the anchor to it.
const PARTS_OF_THE_WAY: [f64; 5] = [0.1, 0.3, 0.5, 0.8, 0.95];

#[test]
fn a_modelled_cross_section_beside_a_run_out_holds_the_ball_between_two_tubes() {
    // The ball outside two tubes in a T touches both with its centre at R + r from either axis, in the plane x = y:
    // C = ρ·(sin ψ, sin ψ, −cos ψ) with ρ = R + r. At the point R·(sin φ, sin φ, −cos φ) of the edge it lies in the
    // normal plane of the edge: 2ρ·sin ψ·cos φ − ρ·cos ψ·sin φ = R·sin φ·cos φ. The model takes the place across the
    // edge from the anchor and the limit, the centre from each tube, and meets that ball.
    let tube = 7.25;
    for r in [2.0, 10.0, 40.0] {
        let b = modelled_tubes_in_a_t(r);
        let build = Build::of_surface(&b);
        let [anchor, _] = modelled_ball(&b, 1).way;
        let rho = tube + r;
        for part in PARTS_OF_THE_WAY {
            let u = anchor + part * (1.0 - anchor);
            assert!(build.beside_run_out(u).is_some());
            let e = b.edge().eval(u);
            let (phi_sin, phi_cos) = (e.x / tube, -e.z / tube);
            let (a, c) = (2.0 * rho * phi_cos, rho * phi_sin);
            let psi = atan2(c, a) + asin(tube * phi_sin * phi_cos / sqrt(a * a + c * c));
            let ball = Vec3::new(sin(psi), sin(psi), -cos(psi)) * rho;
            let s = solution_at(&b, u);
            assert!(
                s.ball.dist(ball) < 10.0 * CORRECTOR_TARGET,
                "r = {r} at {u}: {:e}",
                s.ball.dist(ball)
            );
            // Both contact points lie on their tubes, a radius from the ball.
            for (contact, along) in s.contacts.iter().zip([Vec3::Y, Vec3::X]) {
                let off = contact.cross(along).length() - tube;
                assert!(
                    off.abs() < 10.0 * CORRECTOR_TARGET,
                    "r = {r} at {u}: {off:e} off its tube"
                );
                assert!((contact.dist(s.ball) - r).abs() < CORRECTOR_TARGET);
            }
        }
    }
}

#[test]
fn modelled_cross_sections_go_on_with_two_derivatives_from_the_anchor() {
    // The ball with its first two derivatives and the unknowns with their first beside the anchor are those at the
    // anchor itself, solved from both supports.
    for (b, k) in [
        (modelled_tubes_in_a_t(10.0), 1),
        (modelled_second_order_touch_round(1.0, 0.1), 0),
    ] {
        let build = Build::of_surface(&b);
        let [anchor, end] = modelled_ball(&b, k).way;
        let at = solution_at(&b, anchor);
        assert!(build.beside_run_out(at.u).is_none(), "the anchor itself is solved");
        let accel = build.ball_acceleration(&at).expect("its second order");
        let way = end - anchor;
        let step = 1e-6 * way;
        let beside = solution_at(&b, anchor + step);
        assert!(build.beside_run_out(beside.u).is_some(), "beside it is modelled");
        let beside_accel = build.ball_acceleration(&beside).expect("its second order");
        // Over the way each derivative counts with its power; the step moves them by its part of the way.
        let moved = |from: Vec3, to: Vec3, by: f64| from.dist(to) * by;
        assert!(moved(at.ball, beside.ball, 1.0) < 1e-5 * at.ball_rate.length() * way.abs() + 10.0 * CORRECTOR_TARGET);
        assert!(moved(at.ball_rate, beside.ball_rate, way.abs()) < 100.0 * CORRECTOR_TARGET);
        assert!(moved(accel, beside_accel, way * way) < 100.0 * CORRECTOR_TARGET);
        for i in 0..4 {
            assert!(
                (at.x[i] - beside.x[i]).abs() < 1e-5 * (at.rate[i] * way).abs() + 10.0 * CORRECTOR_TARGET,
                "x{i}"
            );
            assert!(
                (at.rate[i] - beside.rate[i]).abs() * way.abs() < 100.0 * CORRECTOR_TARGET,
                "the rate of x{i}"
            );
        }
    }
}

#[test]
fn the_derivatives_of_a_modelled_cross_section_are_those_of_the_cross_sections_beside_it() {
    // Against central differences of the modelled cross sections, the step a hundredth of the way: of a round of
    // constant radius along the edge and over its spine, and of one whose radius varies.
    let growing = Law::linear(Sample { at: 0.0, value: 0.08 }, Sample { at: 1.0, value: 0.16 });
    let varying = hardly_opening_definition(1.0, 0.0, (1.0, 1.0), growing);
    let surfaces = [
        (modelled_tubes_in_a_t(10.0), 1),
        (modelled_second_order_touch_round(1.0, 0.1), 0),
        (along_the_edge(with_modelled_ends(&varying)), 0),
    ];
    for (n, (b, k)) in surfaces.iter().enumerate() {
        let build = Build::of_surface(b);
        let [anchor, end] = modelled_ball(b, *k).way;
        let way = end - anchor;
        let h = 1e-2 * way.abs();
        for part in PARTS_OF_THE_WAY {
            let u = anchor + part * way;
            let (s, before, after) = (solution_at(b, u), solution_at(b, u - h), solution_at(b, u + h));
            let ball_accel = build.ball_acceleration(&s).expect("its second order");
            // In units of the way: the first derivative times it, the second one times its square.
            let by_way = |v: f64, power: i32| v * (0..power).fold(1.0, |p, _| p * way.abs());
            let rate = (after.ball - before.ball) * (0.5 / h);
            assert!(
                by_way(rate.dist(s.ball_rate), 1) < 1e-4 * by_way(s.ball_rate.length(), 1) + 1e-7,
                "{n} at {u}"
            );
            let accel = (after.ball_rate - before.ball_rate) * (0.5 / h);
            assert!(
                by_way(accel.dist(ball_accel), 2) < 1e-4 * by_way(s.ball_rate.length(), 1) + 1e-7,
                "{n} at {u}"
            );
            // A contact point is solved to the target of a Newton; the step passes that on a hundred times.
            for (i, &own) in s.rate.iter().enumerate() {
                let rate = (after.x[i] - before.x[i]) * (0.5 / h);
                assert!(
                    by_way((rate - own).abs(), 1) < 1e-4 * by_way(own.abs(), 1) + 100.0 * CORRECTOR_TARGET,
                    "{n}: x{i}"
                );
            }
        }
    }
}

#[test]
fn the_contact_points_beside_a_tangent_end_lie_in_the_plane_of_the_cross_section() {
    // The supports lean along the edge beside the end, so that a ball touches either by itself beside the plane its
    // cross section lies in. The contact points the model carries lie in it all the same, for a constant radius and for
    // one that varies, up to the end; so the contact curve and its place on the support are one point at one parameter.
    let growing = Law::linear(Sample { at: 0.0, value: 0.08 }, Sample { at: 1.0, value: 0.16 });
    let varying = hardly_opening_definition(1.0, 0.0, (1.0, 1.0), growing);
    let surfaces = [
        (modelled_tubes_in_a_t(10.0), 1),
        (modelled_second_order_touch_round(1.0, 0.1), 0),
        (along_the_edge(with_modelled_ends(&varying)), 0),
    ];
    for (n, (b, k)) in surfaces.iter().enumerate() {
        let build = Build::of_surface(b);
        let [anchor, end] = modelled_ball(b, *k).way;
        let way = end - anchor;
        for part in PARTS_OF_THE_WAY.into_iter().chain([1.0]) {
            let s = solution_at(b, anchor + part * way);
            assert!(build.beside_run_out(s.u).is_some());
            for side in 0..2 {
                let on = build.contact_on_support(&s, side);
                let level = (on - s.ball).dot(s.ball_rate) + s.radius * s.radius_rate;
                assert!(
                    level.abs() < 10.0 * CORRECTOR_TARGET * s.ball_rate.length(),
                    "{n}: {level:e} out of the plane at {part} of the way, side {side}"
                );
            }
        }
        let (t0, t1) = b.range();
        for side in [SupportSide::Left, SupportSide::Right] {
            let (on_blend, on_support, deviation) =
                b.contact_pcurves(side, t0, t1).expect("contact curves up to the end");
            assert!(deviation < pm_numerics::LINEAR_RESOLUTION, "{n}: {deviation:e}");
            let support = b.support(side).surface();
            for i in 0..=100 {
                let u = anchor + way * f64::from(i) / 100.0;
                let (p, q) = (on_blend.eval(u), on_support.eval(u));
                let apart = b.eval(p.x, p.y).dist(support.eval(q.x, q.y));
                assert!(apart <= deviation, "{n}: {apart:e} apart at {u}, {deviation:e} said");
            }
        }
    }
}

#[test]
fn a_round_closes_where_its_supports_lack_a_little_to_be_tangent_at_the_end_of_a_long_touch() {
    // The supports open by 6.4e-3·x² + 1e-5, as a fitted Face beside the wall it was made tangent to: within 0.15 of
    // the end they open by less than the waviness of such a Face, and what they lack at the end moves the contact
    // points of a ball of 6 by 6e-5 there. The cross sections solved from both do not run into the point, and the
    // build of a round whose supports are taken at their word fails; with those beside the end modelled it closes.
    let (lacking, r) = (1e-5, 6.0);
    let solved = hardly_opening_definition(6.4e-3, lacking, (8.0, 4.0), Law::Constant(r));
    assert!(super::built(BlendBuild::new(solved.clone(), None).expect("a build"), None).is_err());
    assert!(by_the_rule(&solved).is_err());
    let d = with_modelled_ends(&solved);
    for b in [
        along_the_edge(d.clone()),
        by_the_rule(&d).expect("a ball fits along the whole edge"),
    ] {
        let build = Build::of_surface(&b);
        let limit = b.data().run_outs()[0].as_ref().expect("a run-out at 0");
        let [left, right] = limit.solution.contacts;
        assert!(left.dist(right) < CORRECTOR_TARGET, "closed: {:e}", left.dist(right));
        assert!(
            left.length() < r * lacking,
            "in the point where the line ends: {left:?}"
        );
        for u in [0.0, 0.01, 0.05, 0.1, 0.5, 1.0, 4.0] {
            let s = solution_at(&b, u);
            let c = b.fitted_point(u);
            // The ball lies a radius above the plane and above the patch, within what they lack.
            assert!((s.ball.z - r).abs() < r * lacking, "{u}: {:e}", s.ball.z - r);
            for (side, contact) in [(0, c.left), (1, c.right)] {
                let on = b.definition().support_position(side, contact);
                let off = on.dist(s.ball) - r;
                assert!(off.abs() < r * lacking, "{u}: {off:e} on the support {side}");
            }
        }
        // The band is as wide as the opening turns the ball, its contact point on the patch a little farther along.
        for u in [0.01, 0.1, 1.0] {
            let s = solution_at(&b, u);
            let width = (s.contacts[0] - s.contacts[1]).dot(Vec3::Y);
            let turned = r * (6.4e-3 * u * u + lacking);
            assert!(
                (width - turned).abs() < 0.01 * turned + r * lacking,
                "{u}: {width:e} against {turned:e}"
            );
        }
        assert!(build.beside_run_out(limit.solution.u).is_some());
    }
}

#[test]
fn a_round_has_no_width_where_its_supports_turn_the_other_way_beside_the_end() {
    // The supports open by 3.4e-3·x²·(x − 0.3): 2.4e-3 at 1 from the end, and to the other side by up to 1.4e-5 within
    // 0.3 of it, as a fitted Face does beside the wall it was made tangent to. A ball of 6 on each of them by itself
    // has its right contact point up to 8e-5 left of the left one there. The round takes both at one place, on both
    // supports, and is as wide as the supports turn the ball from where they open to its side.
    let (steep, turn, r) = (3.4e-3, 0.3, 6.0);
    let (length, width) = (2.4, 4.0);
    let slope = |x: f64| steep * x * x * (x - turn);
    let most = steep * 4.0 / 27.0 * turn * turn * turn;
    let slopes = [0.0, 0.0, -steep * turn * length * length / 3.0, slope(length)];
    let d = with_modelled_ends(&running_out_at_the_start(
        opening_parts(&slopes, (length, width)),
        length,
        Law::Constant(r),
    ));
    for b in [
        along_the_edge(d.clone()),
        by_the_rule(&d).expect("a ball fits along the whole edge"),
    ] {
        for x in [0.02, 0.1, 0.2, 0.28] {
            let s = solution_at(&b, x);
            assert!(Build::of_surface(&b).beside_run_out(x).is_some());
            let apart = s.contacts[0].dist(s.contacts[1]);
            assert!(apart < 10.0 * CORRECTOR_TARGET, "{x}: {apart:e} apart");
        }
        for x in [0.32, 0.4, 0.6, 0.8, 1.0] {
            let s = solution_at(&b, x);
            let (band, turned) = ((s.contacts[0] - s.contacts[1]).dot(Vec3::Y), r * slope(x));
            assert!(
                (band - turned).abs() < 0.01 * turned + r * most,
                "{x}: {band:e} against {turned:e}"
            );
        }
        for i in 0..=40 {
            let x = length * f64::from(i) / 40.0;
            let (s, c) = (solution_at(&b, x), b.fitted_point(x));
            assert!((s.ball.z - r).abs() < r * most, "{x}: {:e}", s.ball.z - r);
            for (side, contact) in [(0, c.left), (1, c.right)] {
                let off = b.definition().support_position(side, contact).dist(s.ball) - r;
                assert!(off.abs() < 2.0 * FIT_ACCURACY, "{x}: {off:e} on the support {side}");
            }
        }
    }
}

#[test]
fn two_contact_points_the_wrong_way_round_take_the_place_halfway_between() {
    let at = |value: f64, rate: f64| Jet::new([value, rate]);
    // In their order, and at one place, each keeps its own with its motion.
    for told in [[at(-2.0, 1.0), at(3.0, 5.0)], [at(0.5, 1.0), at(0.5, 5.0)]] {
        assert_eq!(in_order(told), Ok(told));
    }
    // The wrong way round both take the middle, and its motion.
    let half = MAX_LOCAL_TOL / 2.0;
    let middle = at(0.25, 3.0);
    let told = [at(0.25 + 0.9 * half, 1.0), at(0.25 - 0.9 * half, 5.0)];
    let [left, right] = in_order(told).expect("within the largest local tolerance");
    for place in [left, right] {
        assert!((place.value() - middle.value()).abs() < 1e-15);
        assert_eq!(place.derivative(1), middle.derivative(1));
    }
    // By more than a tolerance can hold the supports tell another side.
    let told = [at(0.25 + 1.1 * half, 1.0), at(0.25 - 1.1 * half, 5.0)];
    assert_eq!(in_order(told), Err(SolveError::NotConverged));
}

/// The knots of degree 3 over [0, `length`], each end four times, with the knots `inner` between.
fn cubic_knots(length: f64, inner: &[f64]) -> Vec<f64> {
    let ends = |at: f64| [at; 4];
    ends(0.0)
        .into_iter()
        .chain(inner.iter().copied())
        .chain(ends(length))
        .collect()
}

#[test]
fn a_fit_beside_a_tangent_end_gets_no_breaks_at_the_knots_of_its_supports() {
    // A round of 6 whose supports lack 4e-6 to be tangent at its end, both cubics with knots close to the end. Between
    // them they part by up to about 8e-6, one up and one down, as Faces within the tolerance of their edge. The model
    // lays the ball halfway between both: the images of a contact point lie farther apart than a fit within its budget
    // leaves them, by half of what the supports part. The exact cross sections say so themselves and the fit meets
    // them, so no finer fit could bring the images together: the round gets no break at the knots, and says how far
    // the images lie apart.
    let (a, lacking, length, width) = (6.4e-3, 4e-6, 8.0, 4.0);
    let inner = [0.09, 0.23, 0.37, 0.52, 0.66, 0.93];
    let knots = cubic_knots(length, &inner);
    // The support z = −(a·x² + lacking)·y over the width, or the plane z = 0, moved by up to 2/3 of `apart` over the
    // span [0.09, 0.66] of the function of the fifth control point.
    let support = |[a, lacking]: [f64; 2], apart: f64| {
        let points: Vec<Vec3> = (0..knots.len() - 4)
            .flat_map(|i| {
                // The blossom of the point at the three knots of the control point.
                let [p, q, r] = [knots[i + 1], knots[i + 2], knots[i + 3]];
                let slope = a * (p * q + q * r + r * p) / 3.0 + lacking;
                let z = if i == 4 { apart } else { 0.0 };
                [-width, width].map(|y| Vec3::new((p + q + r) / 3.0, y, z - slope * y))
            })
            .collect();
        let weights = vec![1.0; points.len()];
        let of_length_one = knots.iter().map(|x| x / length).collect();
        let u = Arc::new(KnotVector::new(3, of_length_one, false).expect("simple knots"));
        let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("clamped"));
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let (flat, patch) = (support([0.0; 2], 6e-6), support([a, lacking], -6e-6));
    let (_, _, edge) = hardly_opening_parts(a, lacking, (length, width));
    let definition = running_out_at_the_start((flat, patch, edge), length, Law::Constant(6.0));
    let round = along_the_edge(with_modelled_ends(&definition));
    let apart = round.data().chunks()[0].contact_error().map(|error| error.apart);
    assert!(
        apart
            .iter()
            .all(|&apart| apart > CARRIED_CONTACT_ACCURACY && apart < 6e-6),
        "{apart:?}"
    );
    for u in round.breaks(0.0, length) {
        assert!(inner.iter().all(|knot| (u - knot).abs() > 1e-4), "a break at {u}");
    }
}

#[test]
fn a_fit_beside_a_modelled_end_gets_breaks_at_the_knots_between_which_its_support_is_unevenly_parametrized() {
    // A round of 1 between a floor and a patch that opens towards it along a line of 8, with modelled cross sections
    // beside its end 0. The floor is a plane whose parameter along the line runs back by up to `by` within a piece of
    // 0.0056 far from that end, as a Surface fitted along a Curve with a node that lies a little beside its place. The
    // cross sections at the ends and in the middle of the line know nothing of it, and the contact point on the floor
    // would lie `by` beside the ball there.
    let (length, width, at, piece) = (8.0, 4.0, 5.3, 0.0056);
    let inner: Vec<f64> = (0..=4).map(|k| at + piece * f64::from(k) / 4.0).collect();
    let floor = |by: f64| {
        let knots = cubic_knots(length, &inner);
        let points: Vec<Vec3> = (0..knots.len() - 4)
            .flat_map(|i| {
                // x = u · length from the means of the knots. The function of the fifth control point spans the piece
                // alone and has the height 2/3 at its middle.
                let even = (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0;
                let x = if i == 4 { even + 1.5 * by } else { even };
                [-width, width].map(|y| Vec3::new(x, y, 0.0))
            })
            .collect();
        let weights = vec![1.0; points.len()];
        let of_length_one = knots.iter().map(|x| x / length).collect();
        let u = Arc::new(KnotVector::new(3, of_length_one, false).expect("simple knots"));
        let v = Arc::new(KnotVector::new(1, vec![0.0, 0.0, 1.0, 1.0], false).expect("clamped"));
        Surface::Nurbs(Arc::new(NurbsSurface::new(u, v, points, weights).expect("regular")))
    };
    let (_, patch, edge) = hardly_opening_parts(6.4e-3, 0.0, (length, width));
    let definition = |by: f64| {
        let parts = (floor(by), patch.clone(), edge.clone());
        running_out_at_the_start(parts, length, Law::Constant(1.0))
    };
    let round = |by: f64| along_the_edge(with_modelled_ends(&definition(by)));
    let (even, uneven) = (round(0.0), round(1.4e-5));
    let breaks = uneven.breaks(0.0, length);
    for knot in &inner[1..4] {
        assert!(
            breaks.iter().any(|&u| same_parameter(u, *knot)),
            "{knot} is none of {breaks:?}"
        );
    }
    let floor = uneven.support(SupportSide::Left).surface().clone();
    for i in 0..=400 {
        let u = at + piece * (f64::from(i) / 200.0 - 0.5);
        let p = uneven.fitted_point(u);
        let off = floor
            .eval(p.left.x, p.left.y)
            .dist(Vec3::new(p.centre.x, p.centre.y, 0.0));
        assert!(off < CARRIED_CONTACT_ACCURACY, "{off:e} beside the ball at {u}");
    }
    // Where it runs back by less than a fit may miss a contact point, the fit needs no more breaks than without.
    assert_eq!(round(1e-6).breaks(0.0, length), even.breaks(0.0, length));
    let has_none_there = |b: &BlendSurface| b.breaks(0.0, length).iter().all(|u| (u - at).abs() > piece);
    assert!(has_none_there(&even), "none at an even parameter");
    // Where every cross section is solved from both supports, nobody asks between the knots.
    let solved = along_the_edge(definition(1.4e-5));
    assert!(has_none_there(&solved));
    assert_eq!(
        solved.data().chunks()[0].contact_error().map(|error| error.apart),
        [0.0; 2]
    );
}

#[test]
fn a_model_beside_a_run_out_that_places_the_ball_where_no_ball_fits_is_refused() {
    // The ball of the limit moved far across the edge: the centres over both supports part by the opening times the
    // way, more than a tolerance could hold.
    let b = modelled_tubes_in_a_t(10.0);
    let build = Build::of_surface(&b);
    let ball = modelled_ball(&b, 1);
    let [anchor, end] = ball.way;
    let u = anchor + 0.1 * (end - anchor);
    let x = solution_at(&b, u).x;
    assert!(build.modelled(&ball, u, x).is_ok());
    let across = Vec3::new(1.0, -1.0, 0.0);
    let mut moved = ball;
    moved.centre[0] = moved.centre[0] + across;
    assert_eq!(build.modelled(&moved, u, x).err(), Some(SolveError::NotConverged));
}

/// The definition `d` with its right support moved by `by`, and with it the places of the right one.
fn with_right_moved(d: &BlendDefinition, by: Vec3) -> BlendDefinition {
    let BlendSupport::Surface(right, side) = d.right() else {
        panic!("a support by a surface");
    };
    BlendDefinition::new(
        d.left().clone(),
        BlendSupport::Surface(right.transformed(&Transform::from_translation(by)), *side),
        d.section().clone(),
        d.edge().clone(),
        (d.t0(), d.t1()),
        *d.start(),
    )
    .expect("a circle between two surfaces")
}

#[test]
fn a_round_closes_at_a_tangent_end_where_its_supports_miss_each_other() {
    // The tube along x moved by a gap along the normal both have where they touch, at the end 1. Taken as they are,
    // the cross sections lie gap / opening from those of the tubes that touch; with the gap closed they are the same up
    // to a few gaps, and at the other end the right contact point lies on the moved tube itself.
    let (tube, r) = (7.25, 10.0);
    let solved = tubes_in_a_t_definition(tube, quarter_ellipse_with_knots(tube, &[]), r);
    let exact = along_the_edge(solved.clone());
    let gaps = [-LINEAR_RESOLUTION, -1e-6, -4e-8, 4e-8, 1e-6, LINEAR_RESOLUTION];
    let both = [&solved, &with_modelled_ends(&solved)];
    for (touching, gap) in both.into_iter().flat_map(|d| gaps.map(|gap| (d, gap))) {
        let missing = with_right_moved(touching, Vec3::new(0.0, 0.0, gap));
        let b = along_the_edge(missing.clone());
        let limit = b.data().run_outs()[1].as_ref().expect("a run-out at 1").solution;
        assert!(
            limit.contacts[0].dist(limit.contacts[1]) < CORRECTOR_TARGET,
            "{gap}: closed at the end"
        );
        for u in [0.5, 0.9, 0.99, 0.999, 0.9999] {
            let (s, t) = (solution_at(&b, u), solution_at(&exact, u));
            let off = s.ball.dist(t.ball);
            assert!(
                off < 10.0 * gap.abs() + 10.0 * CORRECTOR_TARGET,
                "{gap}: {off:e} at {u}"
            );
            assert!(
                b.fitted_point(u).centre.dist(t.ball) < 10.0 * gap.abs() + 2.0 * FIT_ACCURACY,
                "{gap}: the fit at {u}"
            );
        }
        let first = solution_at(&b, 0.0);
        let right = missing.support_position(1, first.on_support(1)[0]);
        assert_eq!(right, first.contacts[1], "{gap}: nothing is displaced at the other end");
    }
}

#[test]
fn the_displacement_that_closes_a_gap_has_the_derivatives_it_says() {
    // Against central differences, at places over the whole reach of the displacement and beyond it. A gap as large as
    // the tubes makes the displacement and its second derivatives large against the error of the differences.
    let tube = 7.25;
    let touching = tubes_in_a_t_definition(tube, quarter_ellipse_with_knots(tube, &[]), 10.0);
    let missing = with_right_moved(&touching, Vec3::new(0.0, 0.0, tube));
    let data = BlendBuild::new(missing.clone(), None).expect("a build");
    let build = Build::of(&data);
    let touch = missing.support_position(1, solution_seeds(&missing));
    let (h, close) = (1e-5, 1e-4);
    let mut displaced = 0;
    for (du, dv) in [(0.0, 0.0), (0.1, 0.3), (-0.3, 0.8), (0.2, -2.0), (0.4, 3.0), (1.5, 6.0)] {
        let at = solution_seeds(&missing) + Vec2::new(du, dv);
        let (p, bend) = build.support_bent(1, at.x, at.y).expect("a regular place");
        let place = |u: f64, v: f64| build.support_point(1, at.x + u, at.y + v).expect("a regular place");
        assert!(p.point.dist(place(0.0, 0.0).point) < CORRECTOR_TARGET);
        if p.point.dist(missing.support_position(1, at)) > LINEAR_RESOLUTION {
            displaced += 1;
        }
        let along = |a: SupportPoint, b: SupportPoint, of: fn(&SupportPoint) -> Vec3| (of(&a) - of(&b)) * (0.5 / h);
        let (east, west, north, south) = (place(h, 0.0), place(-h, 0.0), place(0.0, h), place(0.0, -h));
        for (name, want, got) in [
            ("u", along(east, west, |p| p.point), p.su),
            ("v", along(north, south, |p| p.point), p.sv),
            ("uu", along(east, west, |p| p.su), bend.suu),
            ("uv", along(north, south, |p| p.su), bend.suv),
            ("vv", along(north, south, |p| p.sv), bend.svv),
            ("normal by u", along(east, west, |p| p.normal), p.nu),
            ("normal by v", along(north, south, |p| p.normal), p.nv),
            ("normal by uu", along(east, west, |p| p.nu), bend.nuu),
            ("normal by uv", along(north, south, |p| p.nu), bend.nuv),
            ("normal by vv", along(north, south, |p| p.nv), bend.nvv),
        ] {
            assert!(want.dist(got) < close, "{name} at ({du}, {dv}): {want:?} {got:?}");
        }
    }
    assert!(
        (2..6).contains(&displaced),
        "places within the reach and beyond it: {displaced}"
    );
    // At the end itself the right support has the point of the left one.
    let [left, right] = [0, 1].map(|side| {
        let place = tangent_places(&missing)[side];
        build
            .support_point(side, place.x, place.y)
            .expect("a regular place")
            .point
    });
    assert!(left.dist(right) < CORRECTOR_TARGET && right.dist(touch) > 1.0);
}

/// The places where the supports of `d` touch at its end 1, left and right.
fn tangent_places(d: &BlendDefinition) -> [Vec2; 2] {
    let BlendStart::RunOuts(run_outs) = d.start() else {
        panic!("a blend that runs out");
    };
    run_outs.touches()[1].expect("a tangent end at 1")
}

/// The place of the right support of `d` at its tangent end 1.
fn solution_seeds(d: &BlendDefinition) -> Vec2 {
    tangent_places(d)[1]
}

#[test]
fn a_cross_section_that_slides_along_supports_that_hardly_open_leaves_them_by_as_little() {
    // The cross section a little farther along the edge against the exact one at u: both contact points lie the same
    // way off. Beside the tangent end the supports open by little, and the cross section leaves them by that part of
    // the way; at the middle they open by an angle of the order of one, and the way counts as it is.
    let b = tubes_in_a_t_along(7.25, quarter_ellipse_with_knots(7.25, &[]), 10.0);
    let build = Build::of_surface(&b);
    let slid = |u: f64, by: f64| {
        let s = solution_at(&b, u);
        let beside = solution_at(&b, u + by);
        let way = beside.contacts[0].dist(s.contacts[0]);
        let [left, right] = build.contact_deviation(&build.fit_point(&beside).expect("a circle"), &s);
        (left / way, right / way)
    };
    let (left, right) = slid(1.0 - 1e-3, 1e-6);
    let opening = opening_at(&b, 1.0 - 1e-3);
    assert!(opening < 0.01, "the supports hardly open: {opening}");
    assert!(left < 0.5 && right < 0.5, "a slide beside the end: {left}, {right}");
    let (left, right) = slid(0.5, 1e-6);
    assert!(left > 0.5 && right > 0.5, "a slide at the middle: {left}, {right}");
}

#[test]
fn a_cross_section_resolves_its_motion_by_the_residual_its_solve_reached() {
    let b = tubes_in_a_t_along(7.25, quarter_ellipse_with_knots(7.25, &[]), 10.0);
    let build = Build::of_surface(&b);
    // Conditioned: every solve resolves the motion there, and this one too.
    let far = solution_at(&b, 0.5);
    assert!(build.is_conditioned(&far) && build.resolves_its_motion(&far));
    // Beside the end, where a solve to the target of a run-out would not, the one that went below it does.
    let near = solution_at(&b, 1.0 - 1e-3);
    assert!(!build.is_conditioned(&near) && build.resolves_its_motion(&near));
    // The same unknowns moved off the solution: a residual of about 10⁻⁷ mm resolves nothing there.
    let off = SectionSolution {
        x: [near.x[0] + 1e-8, near.x[1], near.x[2], near.x[3]],
        ..near
    };
    assert!(!build.resolves_its_motion(&off));
    // At the end the supports touch: nothing resolves the motion of the limit.
    let limit = b.data().run_outs()[1].as_ref().expect("a run-out at 1").solution;
    assert!(!build.resolves_its_motion(&limit));
}

#[test]
fn a_part_beyond_a_change_over_a_spine_holds_at_its_far_end_the_ball_a_neighbour_along_the_edge_holds() {
    // A part on other supports beyond a change of support at 0.5 runs over the spine of the round up to the end 1,
    // where a neighbour along the edge meets it: both hold the same ball there, since the spine of the part ends in the
    // normal plane of the edge. The spine of the round passes through the ball of its own supports with the whole
    // motion of that ball, 0.06 rad off the edge there, and holds another ball on the other supports.
    let d = second_order_touch_definition(1.0, 0.1);
    let round = <Blended as GeometricAlgorithmsBlended>::new(second_order_touch_round(1.0, 0.1)).expect("a blend");
    let other = BlendSupport::Surface(second_order_touch_parts(1.05).1, NormalSide::Positive);
    let start = BlendStart::Section(0.5, round.start_places(0.5).expect("a cross section"));
    let part = round
        .continued_on(d.left(), &other, d.section(), d.edge(), (0.5, 1.0), start, None)
        .expect("the part beyond");
    let neighbour = Surface::blend_opening(
        d.left(),
        &other,
        d.section(),
        d.edge(),
        (0.5, 1.0),
        false,
        start,
        None,
        None,
    )
    .expect("the blend along the edge");
    let (a, b) = (part.centre_at(1.0), neighbour.centre_at(1.0));
    assert!(a.dist(b) < LINEAR_RESOLUTION / TARGET_DIVISOR, "{a:?} {b:?}");
    // Inside the range the two lie apart along the path of the ball: the planes differ there.
    assert!(part.centre_at(0.75).dist(neighbour.centre_at(0.75)) > LINEAR_RESOLUTION / TARGET_DIVISOR);
}

#[test]
fn a_blend_continued_on_other_supports_from_a_cross_section_of_a_blend_over_its_spine_shares_its_ball() {
    // A change of support inside a piece that runs over its spine: the part beyond runs over the same spine, and both
    // hold the same ball at the change. Along the edge the part beyond would hold the ball of the plane of the edge
    // there, which the spine reaches only at its nodes.
    let d = second_order_touch_definition(1.0, 0.1);
    let blended = <Blended as GeometricAlgorithmsBlended>::new(second_order_touch_round(1.0, 0.1)).expect("a blend");
    let change = 0.37;
    let places = blended.start_places(change).expect("a cross section");
    let beyond = blended
        .continued_on(
            d.left(),
            d.right(),
            d.section(),
            d.edge(),
            (change, 1.0),
            BlendStart::Section(change, places),
            None,
        )
        .expect("the part beyond");
    let guided = |x: &Blended| {
        matches!(
            x.procedural().map(|s| s.definition().guide()),
            Some(BlendGuide::Spine(_))
        )
    };
    assert!(guided(&blended) && guided(&beyond));
    assert!(
        beyond.centre_at(change).dist(blended.centre_at(change)) < LINEAR_RESOLUTION / TARGET_DIVISOR,
        "the ball at the change"
    );
    // A blend along its edge continues along its edge, as the plain build of the same blend.
    let plain = Surface::blend_opening(
        d.left(),
        d.right(),
        d.section(),
        d.edge(),
        (change, 1.0),
        false,
        BlendStart::Section(change, places),
        None,
        None,
    )
    .expect("a blend along the edge");
    let along_edge = plain
        .continued_on(
            d.left(),
            d.right(),
            d.section(),
            d.edge(),
            (change, 1.0),
            BlendStart::Section(change, places),
            None,
        )
        .expect("the part beyond");
    assert!(!guided(&along_edge));
    assert!(along_edge.centre_at(0.8).dist(plain.centre_at(0.8)) < LINEAR_RESOLUTION / TARGET_DIVISOR);
}

#[test]
fn the_second_order_of_a_blend_is_bounded_over_a_range() {
    // The T of two tubes: the circles move and turn along the ellipse; the bounds hold |S_uu| and |S_uuv| at
    // samples over the turn.
    let b = tubes_in_a_t(7.25, 10.0);
    let (t0, t1) = b.range();
    let (u0, u1) = (t0 + (t1 - t0) * 0.25, t0 + (t1 - t0) * 0.5);
    let (along, turning) = b.acceleration_bounds(u0, u1);
    assert!(along.is_finite() && turning.is_finite() && along > 0.0);
    for i in 0..=16 {
        for j in 0..16 {
            let (u, v) = (u0 + (u1 - u0) * f64::from(i) / 16.0, TAU * f64::from(j) / 16.0);
            let d = b.derivatives(u, v, 3);
            let (suu, suuv) = (d.at(2, 0).length(), d.at(2, 1).length());
            assert!(suu <= along * (1.0 + 1e-9), "|S_uu| {suu} at ({u}, {v}) within {along}");
            assert!(
                suuv <= turning * (1.0 + 1e-9),
                "|S_uuv| {suuv} at ({u}, {v}) within {turning}"
            );
        }
    }
}

#[test]
fn the_turn_of_the_tangents_of_a_blend_is_bounded_over_a_range_and_vanishes_along_a_straight_edge() {
    // The T of two tubes: the circles turn along the ellipse, and the bound holds |S_uv| at samples over the turn.
    let b = tubes_in_a_t(7.25, 10.0);
    let (t0, t1) = b.range();
    let (u0, u1) = (t0 + (t1 - t0) * 0.25, t0 + (t1 - t0) * 0.5);
    let bound = b.turn_rate_bound(u0, u1);
    assert!(bound.is_finite() && bound > 0.0);
    for i in 0..=16 {
        for j in 0..16 {
            let (u, v) = (u0 + (u1 - u0) * f64::from(i) / 16.0, TAU * f64::from(j) / 16.0);
            let suv = b.derivatives(u, v, 2).at(1, 1).length();
            assert!(suv <= bound * (1.0 + 1e-9), "|S_uv| {suv} at ({u}, {v}) within {bound}");
        }
    }
    // A straight round of constant radius: its circles do not turn.
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    let s = seeds(&front, &top, &edge, 0.0);
    let straight = BlendSurface::new(
        BlendSupport::Surface(front, NormalSide::Negative),
        BlendSupport::Surface(top, NormalSide::Negative),
        circular(Law::Constant(2.0)),
        edge,
        0.0,
        5.0,
        BlendStart::Edge(s),
    )
    .expect("a round along the edge");
    assert!(straight.turn_rate_bound(1.0, 4.0) < LINEAR_RESOLUTION);
}

#[test]
fn the_edge_of_a_box_gives_the_cylinder_of_the_folded_blend() {
    let top = plane(Vec3::new(0.0, 0.0, 10.0), Vec3::Z);
    let front = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 0.0, 10.0), Vec3::X));
    let g = compare_with_folded(
        (&front, NormalSide::Negative),
        (&top, NormalSide::Negative),
        2.0,
        &edge,
        (0.0, 5.0),
        &[0.0, 1.3, 5.0, 7.5, -3.0],
    );
    let Surface::Blend(b) = &g.surface else {
        unreachable!("compared above")
    };
    check_tangent_to_supports(b, &[0.0, 2.5, 5.0]);
    assert_eq!(b.periods(), (None, Some(TAU)));
}

#[test]
fn a_march_follows_the_ball_it_predicts_on_the_sheet_of_its_start() {
    // The rim of a cylinder: a step of 0.1 corrects the ball by far less than it moves it, so the solution follows.
    // A ball taken from elsewhere does not, nor the same ball a period off in the parameter of the mantle.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let b = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.0)),
        rim.clone(),
        0.5,
        2.0,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.5)),
    )
    .expect("a blend");
    let from = Build::of_surface(&b).first().expect("the first cross section");
    let to = Build::of_surface(&b).march(&from, 0.6).expect("the next one");
    assert!(Build::of_surface(&b).follows(&from, &to));
    let elsewhere = SectionSolution {
        ball: to.ball + Vec3::new(0.0, 0.0, 10.0),
        ..to
    };
    assert!(!Build::of_surface(&b).follows(&from, &elsewhere));
    let mut around = to;
    around.x[0] += TAU;
    assert!(!Build::of_surface(&b).follows(&from, &around));
}

#[test]
fn a_march_over_a_long_way_takes_the_steps_its_turn_allows_and_lands_where_short_steps_do() {
    // The ball of the round of the rim runs on a circle of radius 4 about the axis and turns by 2 rad from 0 to 2. One
    // march over the whole way lands where a march in 200 steps does, in steps that each turn the ball by at most
    // MARCH_MAX_ANGLE, and with the first attempts over the whole way and its halves, by about as many as the turn takes
    // at the aim.
    let b = rim_round();
    let build = Build::of_surface(&b);
    let from = build.first().expect("the first cross section");
    let (far, [_, solves]) = solves_of(|| build.march(&from, 2.0).expect("a cross section"));
    let mut near = from;
    for k in 1..=200 {
        near = build.march(&near, 2.0 * f64::from(k) / 200.0).expect("a cross section");
    }
    assert_eq!(near.u, 2.0);
    assert!(
        far.ball.dist(near.ball) < SECTION_MATCH,
        "{:?} {:?}",
        far.ball,
        near.ball
    );
    assert!(far.contacts[0].dist(near.contacts[0]) < SECTION_MATCH);
    assert!(far.contacts[1].dist(near.contacts[1]) < SECTION_MATCH);
    let turn = 2.0;
    let solves = solves as f64;
    assert!(solves >= turn / MARCH_MAX_ANGLE, "{solves} solves");
    assert!(
        solves <= turn / MARCH_TARGET_ANGLE + 2.0 * BLEND_MARCH_HALVINGS as f64,
        "{solves} solves"
    );
}

#[test]
fn a_march_does_not_take_the_ball_of_the_same_meridian_half_a_turn_on() {
    // Half a turn on, the plane of the cross section of the rim is that of the start again, and the ball of the start
    // is a solution there too: the other branch through that plane, on the near side of the axis. The rule before took
    // it, since Newton moved the ball back from the predictor exactly as far as the predictor had moved it: a whole
    // step corrected, which a continuation of the branch never needs. It does not follow, and the march lands on the
    // far side of the axis.
    let b = rim_round();
    let build = Build::of_surface(&b);
    let from = build.first().expect("the first cross section");
    let u = from.u + PI;
    let other = build.solve(u, from.x).expect("the ball of the start");
    assert!(
        other.ball.dist(from.ball) < SECTION_MATCH,
        "{:?} {:?}",
        other.ball,
        from.ball
    );
    let step = from.ball_rate * (u - from.u);
    let corrected = (other.ball - from.ball - step).length();
    assert!(
        corrected <= step.length() + LINEAR_RESOLUTION,
        "the rule before: {corrected} {step:?}"
    );
    assert!(!build.follows(&from, &other));
    let far = build.march(&from, u).expect("the far side");
    let across = Vec3::new(-from.ball.x, -from.ball.y, from.ball.z);
    assert!(far.ball.dist(across) < SECTION_MATCH, "{:?} {:?}", far.ball, across);
}

#[test]
fn a_support_whose_derivatives_are_parallel_has_no_point_for_the_system() {
    // A loft between a segment along x and the same line shifted along itself: S_v runs along S_u everywhere, so N
    // vanishes and the loft has no normal. Between two skew segments the loft is regular, with the unit normal of N.
    let map = SectionMap::Affine {
        t_start: 0.0,
        t_end: 2.0,
    };
    let section = |origin: Vec3, direction: Vec3| LoftSection::new(Curve::Line(Line::new(origin, direction)), map);
    let loft = |top: LoftSection| {
        Surface::Loft(Arc::new(LoftSurface::new(
            vec![section(Vec3::ZERO, Vec3::X), top],
            LoftBlend::new(&[0.0, 1.0]),
        )))
    };
    let flat = loft(section(Vec3::X, Vec3::X));
    assert!(SupportPoint::at(&flat, (0.5, 0.5), &flat.derivatives(0.5, 0.5, 2), &Cell::new(None)).is_none());
    let skew = loft(section(Vec3::Z, Vec3::Y));
    let p =
        SupportPoint::at(&skew, (0.5, 0.5), &skew.derivatives(0.5, 0.5, 2), &Cell::new(None)).expect("a regular point");
    assert!((p.normal.length() - 1.0).abs() < 1e-15);
    assert!(p.normal.dot(p.su).abs() < 1e-15 && p.normal.dot(p.sv).abs() < 1e-15);
    assert!(p.normal.dot(skew.normal(0.5, 0.5)) > 0.0);
}

#[test]
fn a_support_keeps_the_orientation_it_was_first_evaluated_with_within_a_solve() {
    // A cylinder with its normal outwards and a plane with its normal down: the first evaluation takes the sign from
    // the normal of the surface, and the places after it, near the first, the one kept; the same support as the
    // support evaluated alone with the normal of the surface at each of them.
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let down = plane(Vec3::ZERO, -Vec3::Z);
    for surface in [&cylinder, &down] {
        let kept = Cell::new(None);
        for (u, v) in [(0.7, 0.2), (0.71, 0.21), (0.69, 0.19)] {
            let again = SupportPoint::at(surface, (u, v), &surface.derivatives(u, v, 2), &kept).expect("no pole");
            let alone =
                SupportPoint::at(surface, (u, v), &surface.derivatives(u, v, 2), &Cell::new(None)).expect("no pole");
            assert_eq!((again.normal, again.nu, again.nv), (alone.normal, alone.nu, alone.nv));
            assert!(kept.get().is_some());
            assert!(again.normal.dot(surface.normal(u, v)) > 0.0);
        }
    }
    // The sign kept is the one used: a support kept with the opposite sign has the opposite normal.
    let d = cylinder.derivatives(0.7, 0.2, 2);
    let flipped = SupportPoint::at(&cylinder, (0.7, 0.2), &d, &Cell::new(None)).expect("no pole");
    let kept = Cell::new(Some(-flipped.normal.dot(cylinder.normal(0.7, 0.2)).signum()));
    let against = SupportPoint::at(&cylinder, (0.7, 0.2), &d, &kept).expect("no pole");
    assert_eq!(against.normal, -flipped.normal);
}

#[test]
fn a_blend_on_a_periodic_edge_ends_after_going_once_around() {
    // The rim of a cylinder rounded over [0.5, 2]: ahead the blend reaches its start once around at 0.5 + 2π,
    // behind its end at 2 − 2π, and ends there instead of going on around.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let b = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.0)),
        rim.clone(),
        0.5,
        2.0,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.5)),
    )
    .expect("a cross section everywhere")
    .extended(-1e3, 1e3);
    let domain = b.domain(Box2::unbounded());
    assert_eq!(domain.range.min.x, 2.0 - TAU);
    assert_eq!(domain.range.max.x, 0.5 + TAU);
    assert_eq!(domain.limit(SurfaceSide::UMin), Some(DomainLimit::Loop));
    assert_eq!(domain.limit(SurfaceSide::UMax), Some(DomainLimit::Loop));
    let inside = b.domain(Box2::new(Vec2::new(-1.0, -1.0), Vec2::new(3.0, 1.0)));
    assert_eq!(
        inside.limit(SurfaceSide::UMax),
        None,
        "a range within the turn has no end"
    );
}

/// The round of radius r of the meridian edge of a lemon torus (R = −300, r = 400 about z, poles at z = ±264.6)
/// and the meridian plane y = 0, over the edge from v = −0.57 to 0.06 of the tube circle at u = 0: the chunk
/// behind runs towards the lower pole at v = −0.7227, where the contact point on the torus turns fast about the
/// axis to keep its distance r from the plane.
fn lemon_round(r: f64) -> BlendSurface {
    let lemon = Surface::Torus(Torus::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        -300.0,
        400.0,
    ));
    let meridian = plane(Vec3::ZERO, -Vec3::Y);
    let edge = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(-300.0, 0.0, 0.0), -Vec3::Y, Vec3::X).expect("a frame"),
        400.0,
    ));
    BlendSurface::new(
        BlendSupport::Surface(lemon.clone(), NormalSide::Negative),
        BlendSupport::Surface(meridian.clone(), NormalSide::Negative),
        circular(Law::Constant(r)),
        edge.clone(),
        -0.57,
        0.06,
        BlendStart::Edge(seeds(&lemon, &meridian, &edge, -0.57)),
    )
    .expect("a cross section everywhere")
}

#[test]
fn a_blend_marched_towards_the_pole_of_a_support_keeps_its_parameters_on_one_sheet() {
    // Without the sheet of the start, Newton found the torus u a period off near the pole at r = 2 and 11, and
    // the contact points the chunk behind carried lay 58 and 67 mm off; with it they lie within 10⁻⁴ mm at every
    // radius. A parameter a period off carries a contact point tens of millimetres away, far beyond the largest
    // local tolerance.
    for r in (1..=11).map(f64::from) {
        let lemon = lemon_round(r);
        let b = lemon.extended(
            lemon.definition().t0() - (lemon.definition().t1() - lemon.definition().t0()) / 4.0,
            lemon.definition().t1(),
        );
        let behind = b.data().chunks().first().expect("the chunk behind the core");
        assert!(
            behind.contact_error()[0].off <= pm_numerics::MAX_LOCAL_TOL,
            "r = {r}: the contact points on the torus lie {} off",
            behind.contact_error()[0].off
        );
        let near_core = b.definition().t0() - (b.definition().t0() - behind.lo()) / 16.0;
        let exact = b.section_at(near_core).expect("a cross section near the core");
        let carried = b.fitted_point(near_core).left;
        assert!(
            (exact.contacts[0].uv - carried).length() < pm_numerics::MAX_LOCAL_TOL,
            "r = {r}: the exact contact {:?} against the carried {carried:?}",
            exact.contacts[0].uv
        );
    }
}

#[test]
fn a_cross_section_solved_from_a_start_a_period_off_lies_a_period_off() {
    // The special case of the sheet of the start: the same ball, its torus u a period from that of the start
    // on the sheet before.
    let b = lemon_round(2.0);
    let f = b.fitted_point(b.definition().t0());
    let s = Build::of_surface(&b)
        .solve(b.definition().t0(), [f.left.x, f.left.y, f.right.x, f.right.y])
        .expect("the cross section at t0");
    for turns in [-1.0, 1.0, 3.0] {
        let mut start = s.x;
        start[0] += turns * TAU;
        let shifted = Build::of_surface(&b)
            .solve(b.definition().t0(), start)
            .expect("the same cross section");
        assert!(
            shifted.ball.dist(s.ball) < SECTION_MATCH,
            "{turns} turns: the same ball"
        );
        assert!(
            (shifted.x[0] - s.x[0] - turns * TAU).abs() < SECTION_MATCH,
            "{turns} turns: u {} against {}",
            shifted.x[0],
            s.x[0]
        );
    }
}

#[test]
fn the_boxes_of_the_span_areas_are_those_of_each_area() {
    // Built once from the patches of each span, the boxes of the areas against the box of each area by itself.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let b = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.0)),
        rim.clone(),
        0.0,
        2.0,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
    )
    .expect("a cross section everywhere");
    for region in [
        Box2::new(Vec2::new(0.3, -3.0), Vec2::new(1.7, 0.5)),
        Box2::new(Vec2::new(1.0, -1.5), Vec2::new(1.0, 0.0)),
    ] {
        let (us, vs) = b.spans(region);
        let mut each = Vec::new();
        for w in us.windows(2) {
            for wv in vs.windows(2) {
                each.push(b.bounding_box(Box2::new(Vec2::new(w[0], wv[0]), Vec2::new(w[1], wv[1]))));
            }
        }
        assert_eq!(b.span_boxes(region), each, "over {region:?}");
    }
}

#[test]
fn the_pieces_of_a_line_of_constant_v_are_the_line() {
    // The special case against the general one: the Bézier pieces against the evaluation of the surface, for a
    // placed blend.
    let placed = growing().transformed(&motion());
    let Surface::Blend(placed) = &placed else {
        unreachable!("a transformed blend stays a blend")
    };
    for s in [placed.as_ref(), &growing(), &rim_round()] {
        let (t0, t1) = s.range();
        let (u0, u1) = (t0 + 0.13 * (t1 - t0), t0 + 0.77 * (t1 - t0));
        for v in [-0.4, 0.3, 1.1] {
            let pieces = s.line_pieces(v, u0, u1);
            assert_eq!((pieces[0].0, pieces[pieces.len() - 1].1), (u0, u1));
            for (a, b, points) in pieces {
                for i in 0..=8 {
                    let t = f64::from(i) / 8.0;
                    let (p, _) = pm_numerics::bernstein_value_and_slope(&points, t);
                    let u = a + (b - a) * t;
                    assert!(p.dist(s.eval(u, v)) < 1e-9, "({u}, {v})");
                }
            }
        }
    }
}

#[test]
fn the_pieces_of_a_cross_section_are_the_circle_at_their_places() {
    // The special case against the general one: the rational pieces at their parameters against the evaluation of
    // the surface at the place they give, over a range across quarters, for a placed blend.
    let placed = rim_round().transformed(&motion());
    let Surface::Blend(placed) = &placed else {
        unreachable!("a transformed blend stays a blend")
    };
    for s in [placed.as_ref(), &growing()] {
        let (t0, t1) = s.range();
        let u = t0 + 0.4 * (t1 - t0);
        let pieces = s.cross_pieces(u, -2.0, 1.0);
        assert_eq!((pieces[0].range().0, pieces[pieces.len() - 1].range().1), (-2.0, 1.0));
        for piece in pieces {
            let (a, b) = piece.range();
            assert_eq!((piece.place(0.0), piece.place(1.0)), (a, b));
            for i in 0..=8 {
                let t = f64::from(i) / 8.0;
                let homogeneous: Vec<Vec3> = piece.points.iter().zip(piece.weights).map(|(&p, w)| p * w).collect();
                let (h, _) = pm_numerics::bernstein_value_and_slope(&homogeneous, t);
                let (w, _) = pm_numerics::bernstein_value_and_slope(&piece.weights, t);
                let v = piece.place(t);
                assert!(a - 1e-12 <= v && v <= b + 1e-12, "{v} in [{a}, {b}]");
                assert!((h * (1.0 / w)).dist(s.eval(u, v)) < 1e-9, "({u}, {v})");
            }
        }
    }
}

#[test]
fn the_enclosures_of_a_region_of_several_spans_are_kept_and_hold_the_surface() {
    // The special case against the general one: the kept enclosures against those of a surface that has kept
    // none, and against the surface itself at samples; a placed surface keeps its own.
    let s = growing();
    let (t0, t1) = s.range();
    let fresh = || growing();
    for region in [
        Box2::new(Vec2::new(t0, -PI), Vec2::new(t1, PI)),
        Box2::new(Vec2::new(t0 + 0.1, -0.4), Vec2::new(t1 - 0.3, 1.2)),
    ] {
        let (us, _) = s.spans(region);
        assert!(us.len() > 2, "a region of several spans: {us:?}");
        let (cone, space, bounds) = (
            s.normal_cone(region),
            s.bounding_box(region),
            s.derivative_bounds(region),
        );
        assert_eq!(s.normal_cone(region), cone);
        assert_eq!(s.bounding_box(region), space);
        assert_eq!(s.derivative_bounds(region), bounds);
        let other = fresh();
        assert_eq!(other.normal_cone(region), cone);
        assert_eq!(other.bounding_box(region), space);
        assert_eq!(other.derivative_bounds(region), bounds);
        for i in 0..=8 {
            for j in 0..=8 {
                let u = region.min.x + (region.max.x - region.min.x) * f64::from(i) / 8.0;
                let v = region.min.y + (region.max.y - region.min.y) * f64::from(j) / 8.0;
                assert!(space.expanded(1e-9).contains(s.eval(u, v)), "({u}, {v})");
                assert!(cone.is_all() || cone.contains(s.normal(u, v)), "({u}, {v})");
            }
        }
        let Surface::Blend(placed) = s.transformed(&motion()) else {
            unreachable!("a transformed blend stays a blend")
        };
        let moved = placed.normal_cone(region);
        assert!(moved.is_all() || moved.contains(placed.normal(region.min.x, region.min.y)));
        assert_eq!(moved.is_all(), cone.is_all());
    }
}

/// How far the bounds over a region a rounding wider than its knots may lie from those over the knots, relative:
/// the bound of a patch is its differences over its width, and the width grows by the parameter resolution (10⁻¹²
/// relative) while the hull of its span stays; a thousandfold of that for the rounding of the subdivision.
const SLIVER_WIDTH_CHANGE: f64 = 1e-9;

#[test]
fn a_region_a_rounding_beside_a_knot_has_no_sliver_span_and_a_finite_bound() {
    // A region in u from a rounding below a knot of the fit (as the box of a contact curve reaches beyond the
    // knot it begins at) to a rounding above another: the same inner spans and, within the rounding of the width,
    // the same bounds as the region from knot to knot, the general case.
    let b = rim_round();
    let knots = b.knots(0.0, 2.0);
    assert!(knots.len() > 3, "{knots:?}");
    let (k0, k1) = (knots[1], knots[knots.len() - 2]);
    let exact = Box2::new(Vec2::new(k0, -1.5), Vec2::new(k1, -0.5));
    let (lo, hi) = (
        k0 - parameter_resolution_at(k0) / 2.0,
        k1 + parameter_resolution_at(k1) / 2.0,
    );
    let rounded = Box2::new(Vec2::new(lo, -1.5), Vec2::new(hi, -0.5));
    let (us, _) = b.spans(rounded);
    let (inner, _) = b.spans(exact);
    assert_eq!((us[0], us[us.len() - 1]), (lo, hi));
    assert_eq!(
        us[1..us.len() - 1],
        inner[1..inner.len() - 1],
        "{us:?} against {inner:?}"
    );
    let bound = b.derivative_bounds(rounded).expect("a bound");
    let general = b.derivative_bounds(exact).expect("a bound");
    assert!(bound.x.is_finite() && bound.y.is_finite(), "{bound:?}");
    assert!(
        (bound - general).length() <= SLIVER_WIDTH_CHANGE * general.length(),
        "{bound:?} against {general:?}"
    );
}

#[test]
fn the_box_of_a_cross_curve_holds_its_points() {
    // A region of no width in u, the cross curve at u = 1, bounded like any other region.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let b = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.0)),
        rim.clone(),
        0.0,
        2.0,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
    )
    .expect("a cross section everywhere");
    let region = Box2::new(Vec2::new(1.0, -1.5), Vec2::new(1.0, 0.0));
    let bounds = b.bounding_box(region);
    assert!(!bounds.is_empty(), "the box of a cross curve");
    for k in 0..=10 {
        let p = b.eval(1.0, -1.5 * f64::from(k) / 10.0);
        assert!(bounds.distance_to(p) < SECTION_MATCH, "{p:?} in {bounds:?}");
    }
    assert!(
        bounds.diagonal()
            < b.bounding_box(Box2::new(Vec2::new(0.5, -1.5), Vec2::new(1.5, 0.0)))
                .diagonal()
    );
}

#[test]
fn the_nearest_known_solution_is_that_of_a_walk_over_all() {
    let at = |u: f64| SectionSolution {
        u,
        x: [0.0; 4],
        rate: [0.0; 4],
        ball: Vec3::ZERO,
        ball_rate: Vec3::ZERO,
        radius: 1.0,
        radius_rate: 0.0,
        radius_accel: 0.0,
        contacts: [Vec3::ZERO; 2],
        contact_rates: [Vec3::ZERO; 2],
    };
    // Negative and positive parameters, and places halfway between two, where both are equally near.
    let us = [-4.0, -2.0, -1.0, -0.0, 0.5, 1.0, 3.0, 3.0 + 1e-12];
    let known: BTreeMap<i64, SectionSolution> = us.iter().map(|&u| (total_order_key(u), at(u))).collect();
    let by_bits: BTreeMap<u64, SectionSolution> = us.iter().map(|&u| (u.to_bits(), at(u))).collect();
    for u in [-5.0, -3.0, -1.5, -0.5, -1e-9, 0.25, 0.75, 2.0, 3.0 + 5e-13, 3.5, 9.0] {
        let walk = by_bits
            .values()
            .min_by(|a, b| (a.u - u).abs().total_cmp(&(b.u - u).abs()))
            .expect("not empty");
        assert_eq!(nearest_solution(&known, u).u.to_bits(), walk.u.to_bits(), "at {u}");
    }
}

#[test]
fn the_box_of_a_line_of_constant_v_holds_its_points() {
    // A region of no width in v, the line along the blend at v = -0.5: bounded like any other region, also among
    // the boxes of the span areas.
    let b = growing();
    let region = Box2::new(Vec2::new(2.0, -0.5), Vec2::new(8.0, -0.5));
    let bounds = b.bounding_box(region);
    assert!(!bounds.is_empty(), "the box of a line of constant v");
    let areas = b.span_boxes(region);
    let (us, _) = b.spans(region);
    assert_eq!(areas.len(), us.len() - 1);
    for k in 0..=20 {
        let p = b.eval(2.0 + 6.0 * f64::from(k) / 20.0, -0.5);
        assert!(bounds.distance_to(p) < SECTION_MATCH, "{p:?} in {bounds:?}");
        assert!(
            areas.iter().any(|a| a.distance_to(p) < SECTION_MATCH),
            "{p:?} in an area"
        );
    }
}

#[test]
fn a_blend_started_at_a_known_cross_section_is_that_started_at_the_edge() {
    // The rim of a cylinder rounded: started at the edge, and again at its cross section at either end of the
    // range, solved there with the full radius, where the edge need not lie on the supports.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let (t0, t1) = (0.5, 2.0);
    let left = BlendSupport::Surface(mantle.clone(), NormalSide::Negative);
    let right = BlendSupport::Surface(top.clone(), NormalSide::Negative);
    let section = circular(Law::Constant(1.0));
    let blend =
        |start| match BlendSurface::new(left.clone(), right.clone(), section.clone(), rim.clone(), t0, t1, start) {
            Ok(b) => b.extended(t0, 2.6),
            Err(e) => panic!("a cross section everywhere, got {e:?}"),
        };
    let edge = blend(BlendStart::Edge(seeds(&mantle, &top, &rim, t0)));
    for u in [t0, t1] {
        let known = edge.section_at(u).expect("a cross section");
        let at = blend(BlendStart::Section(u, known.contacts.map(|c| c.uv)));
        for w in [t0, 1.1, t1, 2.6] {
            let (a, b) = (edge.section_at(w).expect("built"), at.section_at(w).expect("built"));
            assert!(a.ball.dist(b.ball) < SECTION_MATCH, "the centre at {w} from {u}");
            for v in [-1.0, -0.5, 0.0] {
                assert!(
                    edge.eval(w, v).dist(at.eval(w, v)) < FIT_MATCH,
                    "the surface at ({w}, {v}) from {u}"
                );
            }
        }
    }
}

#[test]
fn a_blend_started_at_the_upper_end_of_a_long_range_is_that_started_at_the_lower_end() {
    // The round of radius 1 along the rim of the hole of `round_and_hole`, started at its cross section at the
    // upper end of a long range. The fit asks its places from the lower end on; a single march from the start
    // reached them only by extrapolating the cross section across the whole range, Newton converged there to a
    // ball that touches the cylinders elsewhere, and the fit failed. Marched down the spans of the edge first, the
    // blend has the cross sections and the surface of the blend started at the lower end.
    let (round, hole, edge) = round_and_hole();
    let (t0, t1) = (0.0, 44.0);
    let left = BlendSupport::Surface(round.clone(), NormalSide::Negative);
    let right = BlendSupport::Surface(hole.clone(), NormalSide::Positive);
    let blend = |start| match BlendSurface::new(
        left.clone(),
        right.clone(),
        circular(Law::Constant(1.0)),
        edge.clone(),
        t0,
        t1,
        start,
    ) {
        Ok(b) => b,
        Err(e) => panic!("a cross section everywhere, got {e:?}"),
    };
    let lower = blend(BlendStart::Edge(seeds(&round, &hole, &edge, t0)));
    let known = lower.section_at(t1).expect("a cross section");
    let upper = blend(BlendStart::Section(t1, known.contacts.map(|c| c.uv)));
    for w in [t0, 5.0, 13.0, 22.0, 37.0, t1] {
        let (a, b) = (lower.section_at(w).expect("built"), upper.section_at(w).expect("built"));
        assert!(a.ball.dist(b.ball) < SECTION_MATCH, "the centre at {w}");
        for v in [-1.0, -0.5, 0.0] {
            assert!(
                lower.eval(w, v).dist(upper.eval(w, v)) < FIT_MATCH,
                "the surface at ({w}, {v})"
            );
        }
    }
}

#[test]
fn the_rim_of_a_cylinder_gives_the_torus_of_the_folded_blend() {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let g = compare_with_folded(
        (&mantle, NormalSide::Negative),
        (&top, NormalSide::Negative),
        1.5,
        &rim,
        (0.0, 2.0 * PI),
        &[0.0, 1.0, 3.0, 2.0 * PI, 7.0, -1.0],
    );
    let Surface::Blend(b) = &g.surface else {
        unreachable!("compared above")
    };
    assert!(b.is_closed());
    assert_eq!(b.periods(), (Some(2.0 * PI), Some(TAU)));
    check_tangent_to_supports(b, &[0.5, 4.0]);
}

#[test]
fn the_closed_rim_of_one_and_a_half_is_its_folded_blend() {
    // The surface of the fixture of the next test, built and compared with its folded blend.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    compare_with_folded(
        (&mantle, NormalSide::Negative),
        (&top, NormalSide::Negative),
        1.5,
        &rim,
        (0.0, 2.0 * PI),
        &[0.0, 3.0],
    );
}

#[test]
fn the_contact_curves_around_a_closed_edge_are_periodic() {
    // The procedural round of the rim of a cylinder over the whole turn: on the blend each contact curve winds
    // once along u, the period of the blend surface, and closes there; on the mantle it winds with the turn, on
    // the top it is closed. Over part of the turn the curves are clamped and do not repeat.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let g = compare_with_folded(
        (&mantle, NormalSide::Negative),
        (&top, NormalSide::Negative),
        1.5,
        &rim,
        (0.0, 2.0 * PI),
        &[0.0, 3.0],
    );
    let Surface::Blend(b) = &g.surface else {
        unreachable!("compared above")
    };
    let period = 2.0 * PI;
    for side in [SupportSide::Left, SupportSide::Right] {
        let c = g.contact(side, 0.0, period).expect("fits");
        assert_eq!(c.curve.period(), Some(period), "closed in space");
        assert_eq!(c.on_blend.repeat_shift(), Some(Vec2::new(period, 0.0)));
        let shift = c.on_support.repeat_shift().expect("periodic on the support");
        assert_eq!(c.on_support.repeat(), Some(period));
        let support = b.support(side).surface();
        for t in [0.0, 1.3, 4.0, 6.0] {
            let p = c.curve.eval(t);
            assert!(
                c.curve.eval(t + period).dist(p) < 1e-12,
                "the same point a period on at {t}"
            );
            assert!(((c.on_support.eval(t + period) - c.on_support.eval(t)) - shift).length() < 1e-12);
            let on = c.on_support.eval(t + period);
            assert!(
                support.eval(on.x, on.y).dist(p) < FIT_MATCH,
                "on the support a period on at {t}"
            );
        }
        let part = g.contact(side, 0.0, 3.0).expect("fits");
        assert_eq!(part.curve.period(), None);
        assert_eq!(part.curve.repeat(), None);
    }
}

#[test]
fn a_torus_barely_off_its_axis_matches_the_folded_one() {
    // The rim of a boss of radius 2 rounded with 1.9: the torus of the folded blend has the major radius 0.1, a
    // twentieth of the radius off the sphere that a radius of 2 would give.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        2.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        2.0,
    ));
    compare_with_folded(
        (&mantle, NormalSide::Negative),
        (&top, NormalSide::Negative),
        1.9,
        &rim,
        (0.0, 2.0 * PI),
        &[0.0, 2.0],
    );
}

#[test]
fn a_radius_too_large_for_a_circle_has_no_section() {
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        2.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        2.0,
    ));
    // The centre travels on the other side of the axis. Orienting
    // the centre path along the Edge makes the mantle spring run
    // backwards. Open and closed guides must preserve the first stop.
    for end in [PI, 2.0 * PI] {
        let result = BlendSurface::new(
            BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
            BlendSupport::Surface(top.clone(), NormalSide::Negative),
            circular(Law::Constant(3.0)),
            rim.clone(),
            0.0,
            end,
            BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
        );
        assert_eq!(
            result.err(),
            Some(super::unsolved(0.0)(pm_numerics::SolveError::NotConverged))
        );
    }
}

/// The blend of the box edge with the radius growing linearly from 1 to 3 over the edge of length 10.
pub(super) fn growing() -> BlendSurface {
    let (front, top, edge) = box_parts();
    let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 3.0 });
    BlendSurface::new(
        BlendSupport::Surface(front.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(law),
        edge.clone(),
        0.0,
        10.0,
        BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
    )
    .expect("a growing radius fits")
}

/// The round of radius 1 of the rim of radius 5 of a cylinder over the first two radians, not folded: a fit of
/// several knots in u.
pub(super) fn rim_round() -> BlendSurface {
    let (mantle, top, rim) = rim_parts();
    BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.0)),
        rim.clone(),
        0.0,
        2.0,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
    )
    .expect("a cross section everywhere")
}

/// The round of radius 1 of the rim of radius 5 of a cylinder over the whole turn: a closed edge, whose blend
/// repeats in u with the period 2π.
pub(super) fn closed_rim() -> BlendSurface {
    let (mantle, top, rim) = rim_parts();
    BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.0)),
        rim.clone(),
        0.0,
        2.0 * PI,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
    )
    .expect("a cross section everywhere")
}

/// The round of radius 2 of the edge x in [0, 10] of a box (front y = 0, top z = 10), not folded.
pub(super) fn box_round() -> BlendSurface {
    let (front, top, edge) = box_parts();
    BlendSurface::new(
        BlendSupport::Surface(front.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(2.0)),
        edge.clone(),
        0.0,
        10.0,
        BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
    )
    .expect("a cross section everywhere")
}

/// What `f` returns, and what the counters of the trace count while it runs.
pub(super) fn counted<T>(f: impl FnOnce() -> T) -> (T, CounterSet) {
    let (result, record) = Trace::record(TraceLevel::Spans, "Test".to_string(), monotonic_clock, f);
    (result, record.expect("recorded").counters)
}

/// How many fits and exact cross sections `f` makes.
fn solves_of<T>(f: impl FnOnce() -> T) -> (T, [u64; 2]) {
    let (result, counters) = counted(f);
    (
        result,
        [counters.get(Counter::Fits), counters.get(Counter::BlendSections)],
    )
}

#[test]
fn a_blend_surface_does_not_grow() {
    let b = box_round();
    // Its data end with the window, [t0, t1]: the domain says so, and asking for it builds nothing.
    let (whole, solves) = solves_of(|| b.domain(Box2::unbounded()));
    assert_eq!(solves, [0, 0]);
    assert_eq!((whole.range.min.x, whole.range.max.x), (0.0, 10.0));
    assert_eq!(whole.limit(SurfaceSide::UMin), Some(DomainLimit::EndOfData));
    assert_eq!(whole.limit(SurfaceSide::UMax), Some(DomainLimit::EndOfData));
    // Evaluations, boxes, cones and bounds up to the ends of the window build no cross section and fit nothing.
    let region = Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 2.0));
    let (_, solves) = solves_of(|| {
        for u in [0.0, 3.3, 10.0] {
            b.derivatives(u, 0.4, 3);
        }
        b.bounding_box(region);
        b.normal_cone(region);
        b.higher_derivative_bounds(region);
        b.nearest(Vec3::new(5.0, 3.0, 9.0), region, LINEAR_RESOLUTION)
    });
    assert_eq!(solves, [0, 0]);
    // The same surface fresh and after evaluations elsewhere has the same values within the accuracy of a measurement.
    let wide = b.extended(-12.0, 22.0);
    let fresh = box_round().extended(-12.0, 22.0);
    let us = places_beyond();
    let far_first: Vec<_> = us.iter().rev().map(|&u| wide.derivatives(u, 0.3, 2)).collect();
    for (i, &u) in us.iter().enumerate() {
        let d = fresh.derivatives(u, 0.3, 2);
        let other = &far_first[us.len() - 1 - i];
        for (p, q) in [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)] {
            assert!(
                pm_geometry::test_support::same_vector(d.at(p, q), other.at(p, q)),
                "at u = {u}, derivative ({p}, {q}): {:?} against {:?}",
                d.at(p, q),
                other.at(p, q)
            );
        }
    }
    // An extension that reaches out of the model space ends where the centre (u, 2, 8) leaves it, at u = ±5 · 10⁵,
    // found by bisection within a step of 2⁻ᴷ of the chunk, K the halvings of the march.
    let unbounded = b.extended(-1e6, 1e6);
    let whole = unbounded.domain(Box2::unbounded());
    assert_eq!(whole.limit(SurfaceSide::UMax), Some(DomainLimit::ModelExtent));
    assert_eq!(whole.limit(SurfaceSide::UMin), Some(DomainLimit::ModelExtent));
    let step = 1e6 / f64::from(1u32 << BLEND_MARCH_HALVINGS);
    for end in [whole.range.max.x, -whole.range.min.x] {
        assert!(
            end <= MODEL_EXTENT && end > MODEL_EXTENT - step,
            "ends within a step of the bisection before the extent of the model, got {end}"
        );
    }
}

#[test]
fn a_cross_section_beyond_the_window_is_marched_as_its_extension_fits_it() {
    // Beyond an end of the window the exact cross section is marched from that end: the one the extension holds.
    let b = growing();
    let wide = b.extended(-2.0, 12.0);
    for u in [-2.0, 11.0, 12.0] {
        let (beyond, within) = (b.section_at(u).expect("marched"), wide.section_at(u).expect("fitted"));
        assert!(beyond.ball.dist(within.ball) < SECTION_MATCH, "the centre at {u}");
        for (p, q) in beyond.contacts.iter().zip(&within.contacts) {
            assert!(p.position.dist(q.position) < SECTION_MATCH, "a contact point at {u}");
        }
    }
    // Where the cross sections end, the radius 1 + u / 5 reaching 0 at u = −5, there is none.
    assert!(b.section_at(-6.0).is_err());
    let ended = b.extended(-6.0, 10.0);
    assert_eq!(
        ended.domain(Box2::unbounded()).limit(SurfaceSide::UMin),
        Some(DomainLimit::NoSection)
    );
    assert_eq!(
        ended.section_at(-5.5).err(),
        Some(BlendSurfaceError::NoSection(SectionStop::limit(-5.5)))
    );
}

#[test]
fn a_search_on_a_blend_surface_is_held_at_the_ends_of_its_data() {
    let b = Surface::Blend(Arc::new(box_round()));
    let wide = Box2::new(Vec2::new(-5.0, -1.0), Vec2::new(15.0, 2.0));
    assert_eq!(
        b.held_at_ends(wide),
        Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 2.0))
    );
    // A window inside the data has no end, yet its search is bounded by the ends of the data.
    let window = Box2::new(Vec2::new(2.0, -1.0), Vec2::new(8.0, 1.0));
    let bounds = b.bounds_within(window);
    assert_eq!((bounds.min.x, bounds.max.x), (0.0, 10.0));
    assert_eq!(bounds, b.search_bounds(Vec2::new(5.0, 0.0)).intersection(&bounds));
    // A closed edge repeats: nothing holds it.
    let ring = Surface::Blend(Arc::new(closed_rim()));
    assert_eq!(ring.held_at_ends(wide), wide);
}

#[test]
#[should_panic(expected = "evaluated within its data")]
fn evaluating_a_blend_surface_beyond_its_data_is_a_violated_precondition() {
    // Extended to 12, the data end with their first chunk beyond the range, at 12.5.
    box_round().extended(-2.0, 12.0).eval(12.6, 0.3);
}

/// The places of the curve on [`box_round`] that starts at the end u = 0 of its data running along it: u = 1 − cos
/// t, v = 0.3 + 0.2·t over [0, 1], as the curve of a cliff edge on a blend whose data end where its edge ends and
/// where the cliff meets the cross section there.
fn along_the_end_of_the_data(t: f64) -> Vec2 {
    Vec2::new(1.0 - pm_numerics::cos(t), 0.3 + 0.2 * t)
}

#[test]
fn a_curve_fitted_into_the_parameter_plane_of_a_blend_from_the_end_of_its_data_stays_in_them() {
    // The cubic fit through those places, unheld, starts 7.7·10⁻⁹ beyond u = 0, its first control point: the check
    // of a sheet evaluated the blend at such a place. Held, every control point lies in the data, so the curve
    // does, and it meets the accuracy measured on the held curve.
    let s = Surface::Blend(Arc::new(box_round()));
    let (lo, hi) = (0.0, 10.0);
    let (pcurve, error) = s
        .fit_pcurve(vec![0.0, 0.5, 1.0], None, |t| Ok(along_the_end_of_the_data(t)))
        .expect("a smooth curve fits");
    assert!(error <= pm_numerics::FIT_ACCURACY, "{error:e}");
    let PCurve::Nurbs2(fitted) = &pcurve else {
        panic!("a fit, got {pcurve:?}");
    };
    for p in fitted.points() {
        assert!(p.x >= lo && p.x <= hi, "a control point beyond the data: {p:?}");
    }
    for k in 0..=64 {
        let t = f64::from(k) / 64.0;
        let (f, e) = (pcurve.eval(t), along_the_end_of_the_data(t));
        assert!(f.x >= lo, "at {t} beyond the data: {f:?}");
        assert!(
            s.eval(f.x, f.y).dist(s.eval(e.x, e.y)) <= error + FIT_TRUE_ACCURACY,
            "at {t}"
        );
    }
}

#[test]
fn evaluating_a_blend_surface_within_the_resolution_of_its_window_is_at_its_end() {
    let b = box_round();
    let beside = 10.0 + parameter_resolution_at(10.0) / 2.0;
    assert_eq!(b.eval(beside, 0.3), b.eval(10.0, 0.3));
}

#[test]
fn a_growing_radius_keeps_the_great_circle_of_the_ball_through_its_contacts() {
    // Between two perpendicular planes the ball of radius r(u) = 1 + u / 5 has its centre at (u, r, 10 − r). The
    // cross section is the great circle of the ball through both contact points: about the centre of the ball, with
    // the radius r, both contact points on it at distance r from the centre, and its plane across the edge, since the
    // contact points lie straight beside the centre on the planes.
    let b = growing().extended(0.0, 12.0);
    for u in [0.0, 2.5, 7.0, 10.0, 12.0] {
        let r = 1.0 + u / 5.0;
        let c = b.section_at(u).expect("a cross section");
        assert!(c.ball.dist(Vec3::new(u, r, 10.0 - r)) < 1e-9, "the centre at {u}");
        assert!(
            c.centre.dist(c.ball) < 1e-9,
            "the circle about the centre of the ball at {u}"
        );
        for p in c.contacts {
            assert!(
                (p.position.dist(c.ball) - r).abs() < 1e-9,
                "the contact at distance r at {u}"
            );
            assert!(
                (p.position.dist(c.centre) - c.x.length()).abs() < 1e-9,
                "the contact on the circle at {u}"
            );
        }
        assert!(c.x.dot(c.y).abs() < 1e-9 && (c.x.length() - r).abs() < 1e-9 && (c.y.length() - r).abs() < 1e-9);
        assert!(
            c.x.dot(Vec3::X).abs() < 1e-9 && c.y.dot(Vec3::X).abs() < 1e-9,
            "the plane across the edge at {u}"
        );
    }
    check_tangent_to_supports(&b, &[1.0, 5.0, 9.0]);
}

#[test]
fn a_linear_radius_between_two_planes_lies_on_the_cone_over_its_first_cross_section() {
    // r(u) = 1 + u / 5 vanishes at u = −5, at the point A = (−5, 0, 10) of the edge. Every cross section is the one
    // at u = 0 scaled about A by r(u) / r(0): the centres (u, r, 10 − r) lie on the line from A through the first,
    // the radii grow in proportion, and the planes of all cross sections are parallel. So the point at (u, v) is
    // A + (r(u) / r(0)) · (S(0, v) − A), within the accuracy of the fit.
    let b = growing();
    let apex = Vec3::new(-5.0, 0.0, 10.0);
    for u in [0.0, 1.5, 4.0, 7.25, 10.0] {
        let scale = 1.0 + u / 5.0;
        for k in 0..=8 {
            let v = -PI + TAU * k as f64 / 8.0;
            let on_cone = apex + (b.eval(0.0, v) - apex) * scale;
            assert!(
                b.eval(u, v).dist(on_cone) <= FIT_MATCH,
                "the point at ({u}, {v}) lies off the cone by {}",
                b.eval(u, v).dist(on_cone)
            );
        }
    }
}

#[test]
fn a_linear_radius_along_a_rim_is_tangent_to_both_supports() {
    // The rim of radius 5 of a cylinder rounded with a radius from 1 to 1.5 over the first two radians: the
    // contact points of the frozen cross sections move across them, so the band is tangent to the mantle and the
    // top along its contact curves, and its cross sections are the great circles of their balls.
    let (mantle, top, rim) = rim_parts();
    let law = Law::linear(Sample { at: 0.0, value: 1.0 }, Sample { at: 1.0, value: 1.5 });
    let b = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(law.clone()),
        rim.clone(),
        0.0,
        2.0,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
    )
    .expect("a cross section everywhere");
    for u in [0.2, 1.0, 1.8] {
        let c = b.section_at(u).expect("a cross section");
        let r = law.at(u / 2.0);
        assert!(
            c.centre.dist(c.ball) < 1e-9 && (c.x.length() - r).abs() < 1e-9,
            "the great circle at {u}"
        );
    }
    check_tangent_to_supports(&b, &[0.2, 1.0, 1.8]);
}

#[test]
fn a_course_that_keeps_its_value_builds_the_surface_of_the_constant() {
    // The special case against the general one: a linear course from 2 to 2 has the value 2 and the rates 0 exactly
    // everywhere, so its surface is the one of the constant radius 2, to the last bit.
    let (front, top, edge) = box_parts();
    let (mantle, rim_top, rim) = rim_parts();
    let level = Law::linear(Sample { at: 0.0, value: 2.0 }, Sample { at: 1.0, value: 2.0 });
    let build = |left: &Surface, right: &Surface, edge: &Curve, law: Law, t1: f64| {
        BlendSurface::new(
            BlendSupport::Surface(left.clone(), NormalSide::Negative),
            BlendSupport::Surface(right.clone(), NormalSide::Negative),
            circular(law),
            edge.clone(),
            0.0,
            t1,
            BlendStart::Edge(seeds(left, right, edge, 0.0)),
        )
        .expect("a cross section everywhere")
    };
    for (left, right, edge, t1) in [(&front, &top, &edge, 10.0), (&mantle, &rim_top, &rim, 2.0)] {
        let constant = build(left, right, edge, Law::Constant(2.0), t1);
        let course = build(left, right, edge, level.clone(), t1);
        for k in 0..=10 {
            let u = t1 * k as f64 / 10.0;
            for v in [-2.0, -0.5, 0.0, 0.7, 2.5] {
                assert_eq!(constant.eval(u, v), course.eval(u, v), "at ({u}, {v})");
                assert_eq!(
                    constant.derivatives(u, v, 2),
                    course.derivatives(u, v, 2),
                    "at ({u}, {v})"
                );
            }
        }
    }
}

#[test]
fn the_contact_curves_lie_on_the_blend_and_on_the_supports() {
    let b = growing();
    for side in [SupportSide::Left, SupportSide::Right] {
        let (on_blend, on_support, deviation) = b.contact_pcurves(side, 0.0, 10.0).expect("fits");
        assert!(deviation <= 2.0 * pm_numerics::FIT_ACCURACY);
        let s = b.support(side).surface();
        for k in 0..=10 {
            let u = k as f64;
            let exact = b.contact(u, side).expect("a contact").position;
            let p = on_blend.eval(u);
            let q = on_support.eval(u);
            assert!(b.eval(p.x, p.y).dist(exact) < FIT_MATCH, "on the blend at {u}");
            assert!(s.eval(q.x, q.y).dist(exact) < FIT_MATCH, "on the support at {u}");
        }
    }
}

fn newton_solves(f: &dyn Fn()) -> u64 {
    counted(f).1.get(Counter::NewtonSolves)
}

#[test]
fn both_exact_contact_curves_solve_each_exact_contact_point_once() {
    // The fit on the support alone solves an exact cross section per place; both curves together, whose fits ask
    // at the same places here, solve no more, though the deviation on the blend measures at them again.
    let b = growing().extended(-2.0, 12.0);
    for side in [SupportSide::Left, SupportSide::Right] {
        let s = b.support(side).surface();
        let alone = newton_solves(&|| {
            Nurbs::fit(
                b.knots(-2.0, 12.0),
                |u| b.contact(u, side).map(|c| c.uv).map_err(|_| SolveError::NotConverged),
                |_, f: Vec2, e: Vec2| s.eval(f.x, f.y).dist(s.eval(e.x, e.y)),
            )
            .expect("fits");
        });
        let both = newton_solves(&|| {
            b.exact_contact_pcurves(side, -2.0, 12.0, |u| b.contact(u, side))
                .expect("fits");
        });
        assert_eq!(both, alone, "{side:?}");
    }
}

#[test]
fn the_carried_contact_curves_solve_no_cross_section() {
    let b = growing().extended(-2.0, 12.0);
    for side in [SupportSide::Left, SupportSide::Right] {
        b.contact_pcurves(side, -2.0, 12.0).expect("fits");
        assert!(
            b.carried_error(side, -2.0, 12.0) <= pm_numerics::FIT_ACCURACY,
            "{side:?}"
        );
        let solves = newton_solves(&|| {
            b.contact_pcurves(side, -2.0, 12.0).expect("fits");
        });
        assert_eq!(solves, 0, "{side:?}");
    }
}

#[test]
fn the_carried_contact_curves_are_the_exact_ones_within_their_deviation() {
    // The special case, the curves through the contact points the fit of the cross sections carries, against the
    // general one through the exact contact points: on a growing radius, the rim of a hole and a box edge, over the
    // edge and beyond it, and closed around the rim of a cylinder; both against the exact contact points.
    let top = plane(Vec3::new(0.0, 0.0, 3.0), Vec3::Z);
    let mantle = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let rim = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, 3.0), Vec3::Z, Vec3::X).expect("frame"),
        5.0,
    ));
    let closed = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(1.5)),
        rim.clone(),
        0.0,
        2.0 * PI,
        BlendStart::Edge(seeds(&mantle, &top, &rim, 0.0)),
    )
    .expect("a section everywhere");
    let cases = [
        (growing().extended(-2.0, 12.0), -2.0, 12.0),
        (growing(), 1.0, 4.0),
        (rim_round(), 0.0, 2.0),
        (rim_round().extended(-0.5, 2.5), -0.5, 2.5),
        (box_round().extended(-3.0, 13.0), -3.0, 13.0),
        (closed, 0.0, 2.0 * PI),
    ];
    for (b, u0, u1) in &cases {
        let (u0, u1) = (*u0, *u1);
        for side in [SupportSide::Left, SupportSide::Right] {
            let s = b.support(side).surface();
            let (carried_blend, carried_support, carried) = b
                .carried_contact_pcurves(side, u0, u1, b.carried_error(side, u0, u1))
                .expect("fits");
            let (exact_blend, exact_support, exact) = b
                .exact_contact_pcurves(side, u0, u1, |u| b.contact(u, side))
                .expect("fits");
            assert!(
                carried <= 2.0 * pm_numerics::FIT_ACCURACY,
                "{side:?} over [{u0}, {u1}]: {carried}"
            );
            for k in 0..=40 {
                let u = u0 + (u1 - u0) * k as f64 / 40.0;
                let at = |c: &PCurve, on_blend: bool| {
                    let p = c.eval(u);
                    if on_blend { b.eval(p.x, p.y) } else { s.eval(p.x, p.y) }
                };
                let point = b.contact(u, side).expect("a contact").position;
                for (c, e, on_blend) in [
                    (&carried_blend, &exact_blend, true),
                    (&carried_support, &exact_support, false),
                ] {
                    let (pc, pe) = (at(c, on_blend), at(e, on_blend));
                    assert!(pc.dist(pe) <= carried + exact + FIT_MATCH, "{side:?} at {u}");
                    assert!(pc.dist(point) <= carried + FIT_MATCH, "{side:?} carried at {u}");
                }
            }
        }
    }
}

#[test]
fn the_circle_at_u_is_the_line_of_constant_u_and_its_nearest_place_that_of_a_dense_walk() {
    // Placed by a motion and a mirror, inside the range and beyond it: the circle gives the points of the surface,
    // and its nearest place to a point is where the distance along a dense walk around it is least.
    let b = growing().extended(-2.0, 13.0);
    for surface in [
        Surface::Blend(Arc::new(b.clone())),
        b.transformed(&motion()),
        b.transformed(&reflection()),
    ] {
        let Surface::Blend(s) = &surface else {
            unreachable!("transformed blends stay blends")
        };
        for u in [0.0, 3.7, 10.0, 13.0, -2.0] {
            let circle = s.circle(u);
            for v in [-3.0, -0.4, 0.0, 1.2, 2.9] {
                assert!(circle.at(v).dist(s.eval(u, v)) < 1e-12, "the point at ({u}, {v})");
            }
            let on = s.eval(u, 0.7);
            for offset in [Vec3::ZERO, Vec3::new(0.0, 4.0, -1.5), Vec3::new(1.0, -2.0, 5.0)] {
                let p = on + offset;
                let nearest = circle.nearest_place(p);
                let walk = 4000;
                let least = (0..walk)
                    .map(|k| p.dist(circle.at(TAU * k as f64 / walk as f64)))
                    .fold(f64::INFINITY, f64::min);
                assert!(p.dist(circle.at(nearest)) <= least + 1e-9, "{p:?} at {u}");
            }
        }
    }
}

#[test]
fn the_area_density_is_the_norm_of_the_area_vector_and_turns_negative_behind_a_fold() {
    // The band of r = 20 on two tubes of 7.25 passes through a fold of its shoulder at the middle of its edge: the
    // path of the centre has the radius 19.27 there.
    let b = tubes_in_a_t(7.25, 20.0);
    let range = b
        .domain(Box2::new(
            Vec2::new(b.definition().t0(), -PI),
            Vec2::new(b.definition().t1(), PI),
        ))
        .range;
    let mut behind = 0;
    for i in 1..40 {
        let u = range.min.x + (range.max.x - range.min.x) * f64::from(i) / 40.0;
        for j in 0..64 {
            let v = -PI + TAU * f64::from(j) / 64.0;
            let d = b.derivatives(u, v, 1);
            let norm = d.at(1, 0).cross(d.at(0, 1)).length();
            let density = b.area_density(u, v);
            // The general case: the norm of S_u × S_v, up to the sign on one side of the fold.
            assert!(
                (density.abs() - norm).abs() <= 1e-6 * (1.0 + norm),
                "{density} {norm} at ({u}, {v})"
            );
            behind += usize::from(density < -1e-6);
            // Both from one evaluation are the same values, also behind the fold.
            let (together, its_density) = b.derivatives_and_area_density(u, v);
            assert_eq!((together, its_density), (d, density), "at ({u}, {v})");
        }
    }
    assert!(behind > 0, "the surface folds");
    // On a surface without a fold it is the norm itself, also through a mirror, which keeps the area.
    let regular = growing();
    let d = regular.derivatives(3.3, 0.4, 1);
    let norm = d.at(1, 0).cross(d.at(0, 1)).length();
    assert!((regular.area_density(3.3, 0.4) - norm).abs() <= 1e-9 * norm);
    let Surface::Blend(mirrored) = regular.transformed(&reflection()) else {
        panic!("a blend stays a blend");
    };
    assert!((mirrored.area_density(3.3, 0.4) - norm).abs() <= 1e-9 * norm);
}

#[test]
fn derivatives_bounds_and_transform_hold_for_the_fit() {
    let b = growing().extended(-2.0, 12.0);
    check_surface_derivatives(&b, 3.3, 0.4);
    check_surface_derivatives(&b, 11.0, -1.0);
    check_surface_bounds(&b, Box2::new(Vec2::new(-2.0, -1.0), Vec2::new(12.0, 2.5)));
    check_surface_bounds(&b, Box2::new(Vec2::new(4.0, 0.0), Vec2::new(4.5, 0.3)));
    check_surface_transform(&b, &motion(), 2.0, 0.5);
    check_surface_transform(&b, &reflection(), 8.0, -0.5);
}

#[test]
fn a_blend_surface_gets_the_next_chunk_of_its_data_at_each_end_where_more_follows() {
    // The round of a box edge over [0, 10], with data over its edge only: asked for more, it has one chunk beyond
    // each end, a quarter of the edge long; asked again, the next one, twice as long.
    let b = box_round();
    let (t0, t1) = b.range();
    assert_eq!(b.data_range(), (t0, t1));
    let quarter = (t1 - t0) / 4.0;
    let Some(Surface::Blend(more)) = Surface::Blend(Arc::new(b.clone())).with_more_data() else {
        panic!("the data of the round end before its definition does");
    };
    assert_eq!(more.data().chunks().len(), b.data().chunks().len() + 2);
    let (lo, hi) = more.data_range();
    assert!(
        (lo - (t0 - quarter)).abs() < 1e-12 && (hi - (t1 + quarter)).abs() < 1e-12,
        "[{lo}, {hi}]"
    );
    assert!(*more == b, "the same surface with more data");
    let Some(Surface::Blend(again)) = Surface::Blend(more).with_more_data() else {
        panic!("more follows");
    };
    let (lo, hi) = again.data_range();
    assert!(
        (lo - (t0 - 3.0 * quarter)).abs() < 1e-12 && (hi - (t1 + 3.0 * quarter)).abs() < 1e-12,
        "[{lo}, {hi}]"
    );
    // An end at which the cross sections end gets nothing more: the radius 1 + u / 5 of the growing round reaches 0
    // at u = −5, in its second chunk before the range.
    let ended = growing().extended(-30.0, 10.0);
    assert_eq!(ended.data().ends()[0], Some(DomainLimit::NoSection));
    let before = ended.data_range();
    let Some(Surface::Blend(ahead)) = Surface::Blend(Arc::new(ended)).with_more_data() else {
        panic!("more follows ahead");
    };
    assert_eq!(ahead.data_range().0, before.0);
    assert!(ahead.data_range().1 > before.1);
    // A surface that is defined wherever its domain reaches has no window to enlarge.
    assert!(plane(Vec3::ZERO, Vec3::Z).with_more_data().is_none());
}

#[test]
fn a_blend_surface_gets_data_over_a_region_its_window_does_not_hold() {
    let b = box_round();
    let (t0, t1) = b.range();
    let surface = |b: BlendSurface| Surface::Blend(Arc::new(b));
    let range = |s: &Surface| {
        let Surface::Blend(b) = s else {
            panic!("a blend surface");
        };
        b.data_range()
    };
    let region = |lo: f64, hi: f64| Box2::new(Vec2::new(lo, -1.0), Vec2::new(hi, 1.0));
    let narrow = surface(b.clone());
    // A region the window holds, up to its ends: no more data.
    assert!(narrow.with_data_over(region(t0, t1)).is_none());
    assert!(narrow.with_data_over(region(t0 + 1.0, t1 - 1.0)).is_none());
    // Beyond one end: the surface extended to it, the data of an extension to that window.
    let ahead = narrow
        .with_data_over(region(t0 + 1.0, t1 + 3.0))
        .expect("more data ahead");
    assert_eq!(range(&ahead), b.extended(t0, t1 + 3.0).data_range());
    assert!(range(&ahead).0 == range(&narrow).0 && range(&ahead).1 >= t1 + 3.0);
    // Beyond the other end of a window that reaches beyond the first: the data of both.
    let both = ahead.with_data_over(region(t0 - 3.0, t1)).expect("more data behind");
    assert_eq!(range(&both), b.extended(t0 - 3.0, t1 + 3.0).data_range());
    assert!(both == narrow, "the same surface");
    // A surface without a window holds every region.
    assert!(plane(Vec3::ZERO, Vec3::Z).with_data_over(region(-1e6, 1e6)).is_none());
}

#[test]
fn a_surface_and_its_extension_are_the_same_surface_with_other_data() {
    // The definition decides equality: the extension holds more chunks and a wider range of data, and is
    // the same surface; another placement of the same definition is another surface.
    let b = box_round();
    let (t0, t1) = b.range();
    let extended = b.extended(t0 - (t1 - t0), t1 + (t1 - t0));
    assert_ne!(extended.data_range(), b.data_range());
    assert!(extended.data().chunks().len() > b.data().chunks().len());
    assert!(extended == b);
    let Surface::Blend(moved) = b.transformed(&Transform::from_translation(Vec3::X)) else {
        panic!("a blend surface stays one when it is moved");
    };
    assert!(*moved != b);
}

#[test]
fn a_wider_window_keeps_the_values_of_the_narrower() {
    // Over [t0, t1] and over twice as wide a window, fresh and extended from the narrower one: the same values over
    // the narrower window within the accuracy of a measurement, and beyond it the chunks join C2 (see the test of the
    // joins).
    use pm_geometry::test_support::check_same_derivatives;
    for b in [box_round(), growing()] {
        let (t0, t1) = b.range();
        let half = (t1 - t0) / 2.0;
        let wide = b.extended(t0 - half, t1 + half);
        let narrow = b.extended(t0 - half / 2.0, t1 + half / 2.0);
        let wider = narrow.extended(t0 - half, t1 + half);
        for k in 0..=64 {
            let u = t0 + (t1 - t0) * f64::from(k) / 64.0;
            for v in [-1.0, 0.0, 0.7] {
                check_same_derivatives(
                    &wide.derivatives(u, v, 2),
                    &b.derivatives(u, v, 2),
                    &format!("at ({u}, {v})"),
                );
            }
        }
        let (lo, hi) = narrow.data_range();
        for k in 0..=64 {
            let u = lo + (hi - lo) * f64::from(k) / 64.0;
            check_same_derivatives(
                &wider.derivatives(u, 0.3, 2),
                &narrow.derivatives(u, 0.3, 2),
                &format!("at {u}"),
            );
        }
        // A surface and its extensions are one surface, with data over more or less of it.
        assert_eq!(wider, narrow, "an extension is the same surface");
        assert_eq!(wider, b, "and so is the surface over [t0, t1] alone");
    }
    let d = growing()
        .extended(-30.0, 30.0)
        .domain(Box2::new(Vec2::new(-30.0, -1.0), Vec2::new(30.0, 1.0)));
    // The radius 1 + u / 5 reaches 0 at u = −5: before it there is no cross section.
    assert_eq!(d.limit(SurfaceSide::UMin), Some(DomainLimit::NoSection));
    assert!(
        d.range.min.x > -5.0 && d.range.min.x < -4.0,
        "ends near the radius 0, got {:?}",
        d.range
    );
    assert_eq!(d.limit(SurfaceSide::UMax), None);
}

#[test]
fn the_data_of_an_extension_follow_from_the_window_alone_whatever_was_extended_before() {
    // The round of a box edge over [0, 10]: its chunks end 2.5, 7.5 and 17.5 beyond each end of the range.
    let b = box_round();
    // The data hold the whole chunks up to the first that holds the end of the window, not the window alone.
    for ((w0, w1), data) in [
        ((0.0, 10.0), (0.0, 10.0)),
        ((-1.0, 10.0), (-2.5, 10.0)),
        ((-2.5, 12.5), (-2.5, 12.5)),
        ((-3.0, 14.0), (-7.5, 17.5)),
        ((0.0, 18.0), (0.0, 27.5)),
    ] {
        assert_eq!(b.extended(w0, w1).data_range(), data, "the window [{w0}, {w1}]");
    }
    // Extended in steps, in either order of the sides, or at once: the same chunks, their ranges and the values of
    // the surface within the accuracy of a measurement.
    use pm_geometry::test_support::{check_same_derivatives, same_value};
    let at_once = b.extended(-3.0, 14.0);
    let in_steps = b.extended(-1.0, 11.0).extended(-1.0, 14.0).extended(-3.0, 12.0);
    let same_ends = |(a, b): (f64, f64), (c, d): (f64, f64)| same_value(a, c) && same_value(b, d);
    assert!(same_ends(in_steps.data_range(), at_once.data_range()));
    let ranges = |s: &BlendSurface| s.data().chunks().iter().map(|c| (c.lo(), c.hi())).collect::<Vec<_>>();
    let (steps, once) = (ranges(&in_steps), ranges(&at_once));
    assert_eq!(steps.len(), once.len(), "the chunks");
    assert!(
        steps.iter().zip(&once).all(|(a, b)| same_ends(*a, *b)),
        "{steps:?} against {once:?}"
    );
    let (lo, hi) = at_once.data_range();
    for k in 0..=200 {
        let u = lo + (hi - lo) * f64::from(k) / 200.0;
        check_same_derivatives(
            &in_steps.derivatives(u, 0.3, 2),
            &at_once.derivatives(u, 0.3, 2),
            &format!("at {u}"),
        );
    }
    // A window within the data asks nothing: the same data, not a copy of them.
    let again = at_once.extended(-5.0, 15.0);
    assert!(std::ptr::eq(again.data().chunks(), at_once.data().chunks()));
    // An end at which the cross sections end stays where it is: the radius 1 + u / 5 of the growing round reaches 0
    // at u = −5, in its second chunk before the range.
    let ended = growing().extended(-30.0, 10.0);
    assert_eq!(ended.data().ends()[0], Some(DomainLimit::NoSection));
    assert_eq!(ended.extended(-60.0, 10.0).data_range(), ended.data_range());
}

/// Places in u from t0 − 12 to t1 + 22 of a blend over [0, 10]: in the core and beyond each end.
fn places_beyond() -> Vec<f64> {
    vec![
        -12.0, -7.5, -2.5, -0.3, -0.01, 0.0, 0.01, 5.0, 9.99, 10.0, 10.01, 10.3, 12.5, 17.0, 17.5, 22.0,
    ]
}

/// How far the value and the first two derivatives of two chunks may differ at their common boundary: the outer
/// chunk takes them at its first node, and its piece there evaluates them back from its power form, which rounds a
/// few ulps of the largest coordinate, divided by the square of the first span for the second derivative.
const JOIN_ROUNDING: f64 = 1e-9;

#[test]
fn the_fit_is_c2_at_every_boundary_of_its_chunks() {
    // The growing radius tilts the cross sections, so that all three curves M, X, Y bend; behind t0 the chunks
    // run up to where the radius ends, at u = −5 in the second of them. Extended in three steps, so that chunks
    // join chunks as well as the core.
    let b = growing().extended(-1.0, 12.0).extended(-3.0, 17.0).extended(-1e3, 1e3);
    assert!(
        b.data().core() == 2 && b.data().chunks().len() - b.data().core() > 3,
        "two chunks behind the core and more than three ahead of it"
    );
    for (k, pair) in b.data().chunks().windows(2).enumerate() {
        let (inner, outer) = (&pair[0], &pair[1]);
        let at = inner.hi();
        assert_eq!(at, outer.lo(), "chunk {k} joins the next one");
        let (d0, d1) = (
            inner.spline().derivatives_at(at, 2),
            outer.spline().derivatives_at(at, 2),
        );
        for i in 0..=2 {
            let (p, q) = (d0[i], d1[i]);
            let scale = 1.0 + p.dot(p).max(q.dot(q));
            assert!(
                (p - q).dot(p - q) <= JOIN_ROUNDING * JOIN_ROUNDING * scale,
                "derivative {i} at the boundary {at} of chunk {k}: {p:?} against {q:?}"
            );
        }
    }
}

#[test]
fn the_extension_is_the_exact_surface_within_the_fit() {
    // The fit beyond the edge against the exact cross sections there, in every chunk up to t1 + 22 and down to
    // where the radius of the growing blend ends at u = −5.
    for b in [box_round(), growing()] {
        let b = b.extended(-12.0, 22.0);
        let (lo, _) = b.data_range();
        for u in places_beyond().into_iter().filter(|&u| u > lo) {
            for v in [-1.0, 0.0, 0.7] {
                let exact = b.exact(u, v).expect("a cross section within the domain");
                assert!(
                    b.eval(u, v).dist(exact) <= FIT_MATCH,
                    "at ({u}, {v}): {:?} against {exact:?}",
                    b.eval(u, v)
                );
            }
        }
    }
}

/// The round of radius 1 inside a cylinder of radius 5 about z, above the plane z = 0, along the line y = 5 in
/// that plane, which touches the cylinder at the origin, over [0, 1]: the centre runs on the circle of radius 4 at
/// height 1, at x = u in the plane of the cross section, and folds at u = ±4, where that plane leaves the circle.
pub(super) fn folding() -> BlendSurface {
    let (mantle, _, _) = rim_parts();
    let floor = plane(Vec3::ZERO, Vec3::Z);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 5.0, 0.0), Vec3::X));
    BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(floor.clone(), NormalSide::Positive),
        circular(Law::Constant(1.0)),
        edge.clone(),
        0.0,
        1.0,
        BlendStart::Edge(seeds(&mantle, &floor, &edge, 0.0)),
    )
    .expect("a cross section everywhere")
}

#[test]
fn a_chunk_across_a_fold_ends_at_the_last_cross_section_before_it() {
    // A chunk over [2.75, 4.75] reaches no cross section beyond the fold at u = 4, nor at the fold itself, where the
    // ball turns without bound and no step of the march is short enough: the march ends within 2⁻ᴷ of the chunk before
    // the fold, where the cross sections end, and the chunk ends one such precision before the last cross section it
    // reached, clear of the fold.
    let (inner, outer, fold) = (2.75, 4.75, 4.0);
    let b = folding().extended(0.0, inner).extended(0.0, outer);
    let d = b.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 1.0)));
    assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::NoSection));
    let end = d.range.max.x;
    let reach = (outer - inner) / f64::from(1u32 << BLEND_MARCH_HALVINGS);
    assert!(
        end < fold - reach / 2.0 && fold - end <= 3.0 * reach,
        "one precision before the last cross section before the fold, got {end}"
    );
    assert!(b.section_at(end).is_ok() && b.section_at(fold + reach).is_err());
    for u in [inner, (inner + end) / 2.0, end] {
        let exact = b.exact(u, 0.4).expect("a cross section");
        assert!(b.eval(u, 0.4).dist(exact) <= FIT_MATCH, "at {u}");
    }
}

#[test]
fn a_march_into_a_fold_ends_where_no_step_is_left_and_has_kept_every_solution_it_reached() {
    // From u = 2.75 towards 4.75 across the fold at 4: the steps shorten towards the fold until none longer than 2⁻ᴷ
    // of the way is left, so the march is settled, and its trail ascends from the start to a solution at the fold.
    let (inner, outer, fold) = (2.75, 4.75, 4.0);
    let b = folding().extended(0.0, inner);
    let build = Build::of_surface(&b);
    let from = solution_at(&b, inner);
    let mut trail = Vec::new();
    let Err(stopped) = build.march_trailed(&from, outer, Some(&mut trail), None) else {
        panic!("the march across the fold arrives");
    };
    assert!(stopped.settled);
    assert!(trail[0].u > inner && trail.windows(2).all(|w| w[0].u < w[1].u));
    let last = trail[trail.len() - 1];
    let reach = (outer - inner) / f64::from(1u32 << BLEND_MARCH_HALVINGS);
    assert!(
        last.u < fold && fold - last.u <= reach,
        "the last solution is at {}",
        last.u
    );
    // The march that does not ask for its trail fails alike.
    assert_eq!(build.march(&from, outer).err(), Some(stopped.error));
}

#[test]
fn a_blend_across_a_fold_ends_within_the_precision_of_the_march_before_it() {
    // The same round over [0, 4.75]: its first cross section is at 0, the march to the end of the range stops at the
    // fold, and the blend reports where its cross sections end: the last one the march reached, within the precision
    // (2⁻ᴷ of the range) before the fold. The position of the end is not cleared of the fold as the end of a fit is.
    let (mantle, _, _) = rim_parts();
    let floor = plane(Vec3::ZERO, Vec3::Z);
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 5.0, 0.0), Vec3::X));
    let failed = BlendSurface::new(
        BlendSupport::Surface(mantle.clone(), NormalSide::Negative),
        BlendSupport::Surface(floor.clone(), NormalSide::Positive),
        circular(Law::Constant(1.0)),
        edge.clone(),
        0.0,
        4.75,
        BlendStart::Edge(seeds(&mantle, &floor, &edge, 0.0)),
    );
    let Err(BlendSurfaceError::NoSection(end)) = failed else {
        panic!("the cross sections end at the fold");
    };
    let reach = 4.75 / f64::from(1u32 << BLEND_MARCH_HALVINGS);
    assert!(end.at < 4.0 && 4.0 - end.at <= reach, "the end is {end:?}");
    let Some(pm_geometry::SectionRejection::March { from, to, settled, .. }) = end.rejection else {
        panic!("the step that failed before bisection is retained: {end:?}");
    };
    assert!(settled && from < 4.0 && to == 4.75, "{end:?}");
}

#[test]
fn a_fit_that_carries_a_place_beyond_the_data_of_a_support_blend_deviates_without_bound() {
    // A blend whose left support is the round of a box, whose data end at u = 10. A fitted point that carries the
    // place u = 5 on it deviates by a distance, one beyond the end (where the support has no point) without bound; one
    // within the parameter resolution of the end is at it.
    let round = Surface::Blend(Arc::new(box_round()));
    let floor = plane(Vec3::ZERO, Vec3::Z);
    let definition = BlendDefinition::new(
        BlendSupport::Surface(round, NormalSide::Positive),
        BlendSupport::Surface(floor, NormalSide::Positive),
        circular(Law::Constant(1.0)),
        Curve::Line(Line::new(Vec3::new(0.0, 0.0, -10.0), Vec3::X)),
        (0.0, 10.0),
        BlendStart::Edge([Vec2::ZERO; 2]),
    )
    .expect("a circle between two surfaces");
    let build = BlendBuild::new(definition, None).expect("a hull");
    let exact = SectionSolution {
        u: 0.0,
        x: [0.0; 4],
        rate: [0.0; 4],
        ball: Vec3::ZERO,
        ball_rate: Vec3::ZERO,
        radius: 1.0,
        radius_rate: 0.0,
        radius_accel: 0.0,
        contacts: [Vec3::ZERO; 2],
        contact_rates: [Vec3::ZERO; 2],
    };
    let carrying = |place: f64| SectionPoint {
        left: Vec2::new(place, 0.3),
        ..SectionPoint::ZERO
    };
    let at = Build::of(&build);
    let beside = 10.0 + parameter_resolution_at(10.0) / 2.0;
    assert!(at.contact_deviation(&carrying(5.0), &exact)[0].is_finite());
    assert!(at.contact_deviation(&carrying(beside), &exact)[0].is_finite());
    assert_eq!(at.contact_deviation(&carrying(10.5), &exact)[0], f64::INFINITY);
    assert_eq!(at.contact_deviation(&carrying(-0.5), &exact)[0], f64::INFINITY);
    assert!(at.contact_deviation(&carrying(10.5), &exact)[1].is_finite());
}

/// The meridian in which the plane y = 0 cuts the sphere of `radius` about the z axis of `frame`, an axis in that
/// plane, from `p` on both: the half circle from pole to pole, along Y × the normal of the sphere at `p`, with the
/// arc length from `p` as its parameter, ending at the poles as a branch of their intersection does. The plane, the
/// sphere, the curve and its curve on the plane.
fn meridian(frame: Frame, radius: f64, p: Vec3) -> (Surface, Surface, Curve, PCurve) {
    let plane = plane(Vec3::ZERO, Vec3::Y);
    let sphere = Surface::Sphere(Sphere::new(frame, radius));
    let out = ((p - frame.origin()) * (1.0 / radius))
        .normalized()
        .expect("p lies on the sphere");
    let along = Vec3::Y.cross(out);
    let exact = |t: f64| -> Result<Vec3, SolveError> {
        let (sin, cos) = sin_cos(t / radius);
        Ok(frame.origin() + (out * cos + along * sin) * radius)
    };
    let quarter = radius * std::f64::consts::FRAC_PI_2;
    let breaks: Vec<f64> = (0..=MERIDIAN_BREAKS)
        .map(|k| -quarter + 2.0 * quarter * k as f64 / MERIDIAN_BREAKS as f64)
        .collect();
    let (curve, _) =
        NurbsCurve::fit(breaks.clone(), exact, |_, fitted, exact| fitted.dist(exact)).expect("a circle fits");
    let on_plane = |t: f64| -> Result<Vec2, SolveError> { Ok(plane.uv_of(exact(t)?, Vec2::ZERO).expect("a plane")) };
    let (pcurve, _) = NurbsCurve2::fit(breaks, on_plane, |t, fitted, _| {
        plane.eval(fitted.x, fitted.y).dist(exact(t).expect("in closed form"))
    })
    .expect("a circle fits");
    let ends = [DomainLimit::Pole; 2];
    (
        plane,
        sphere,
        Curve::Nurbs(Arc::new(curve.bounded(ends))),
        PCurve::Nurbs2(Arc::new(pcurve.bounded(ends))),
    )
}

/// The breaks the fit of a meridian starts from ([`meridian`]).
const MERIDIAN_BREAKS: usize = 8;

/// The round of radius 1/2 over [0, 1] between the plane y = 0 and a sphere of radius 3 about z along the meridian
/// in which they cut, from the equator on the x axis; with its edge, the meridian.
fn meridian_round() -> (BlendSurface, Curve) {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let (plane, sphere, edge, _) = meridian(frame, 3.0, Vec3::new(3.0, 0.0, 0.0));
    let b = BlendSurface::new(
        BlendSupport::Surface(sphere.clone(), NormalSide::Positive),
        BlendSupport::Surface(plane.clone(), NormalSide::Positive),
        circular(Law::Constant(0.5)),
        edge.clone(),
        0.0,
        1.0,
        BlendStart::Edge(seeds(&sphere, &plane, &edge, 0.0)),
    )
    .expect("a cross section everywhere");
    (b, edge)
}

#[test]
fn there_is_no_cross_section_where_the_edge_is_not_defined() {
    // The edge of the round, the meridian, ends at the pole of the sphere a quarter circle from the equator; the
    // exact cross section holds the point of the edge, so beyond the pole there is none, and the edge is not
    // asked there. That says nothing about the size of the round: no limit, but the end of the edge. Within its range
    // the same question finds the cross section.
    let (b, edge) = meridian_round();
    let end = edge
        .domain(f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("the seed lies on the edge")
        .hi();
    assert!(b.section_at(0.5).is_ok());
    for u in [end + 0.25, end + 100.0] {
        let ended = SectionStop::unresolved(u, SectionRejection::Domain(DomainLimit::Pole));
        assert_eq!(
            b.section_at(u).err(),
            Some(BlendSurfaceError::NoSection(ended)),
            "at {u}"
        );
    }
}

#[test]
fn the_cross_section_a_rounding_beyond_the_end_of_its_edge_is_that_of_the_end() {
    // The edge is data over [0, 10] and has no course beyond them.
    let (front, top, edge, _) = box_edge_as_data((0.0, 10.0));
    let b = BlendSurface::new(
        BlendSupport::Surface(front.clone(), NormalSide::Negative),
        BlendSupport::Surface(top.clone(), NormalSide::Negative),
        circular(Law::Constant(2.0)),
        edge.clone(),
        0.0,
        10.0,
        BlendStart::Edge(seeds(&front, &top, &edge, 0.0)),
    )
    .expect("a cross section everywhere");
    for (end, beyond) in [(0.0, -1.0), (10.0, 1.0)] {
        let at_end = b.section_at(end).expect("the edge comes to its end");
        let beside = b.section_at(end + beyond * 0.5 * parameter_resolution_at(end));
        assert_eq!(beside, Ok(at_end), "beside {end}");
        let u = end + beyond * 1e-6;
        let ended = SectionStop::unresolved(u, SectionRejection::Domain(DomainLimit::EndOfData));
        assert_eq!(
            b.section_at(u),
            Err(BlendSurfaceError::NoSection(ended)),
            "beyond {end}"
        );
    }
}

#[test]
fn a_ball_on_a_curve_that_ends_stays_within_its_reach() {
    // A ball of radius 3 on the plane z = 0 rolls along the meridian in which the plane y = 0 cuts the sphere of
    // radius 30 about the x axis through (0, 0, 31): the curve passes 1 above the plane at x = 0, as the line of
    // the ball on a line does, rises towards the poles at x = ±30 and ends there. Newton keeps the contact point
    // within the reach of the curve, so a cross section asked far beyond the pole is none, and the extension of
    // the surface ends before the pole, instead of evaluating the curve beyond its end.
    let frame = Frame::new(Vec3::new(0.0, 0.0, 31.0), Vec3::X, Vec3::Z).expect("a frame");
    let (side, _, curve, pcurve) = meridian(frame, 30.0, Vec3::new(0.0, 0.0, 1.0));
    let reach = curve
        .domain(f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("the seed lies on the curve");
    // A window far beyond the poles: the reach ends where the curve does.
    let cliff = CurveSupport::new(curve, side, pcurve, -1.0..1.0);
    assert_eq!(cliff.reach(), reach);
    assert!(reach.lo().is_finite() && reach.hi().is_finite(), "{reach:?}");
    let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame")));
    let centre = Vec3::new(0.0, sqrt(5.0), 3.0);
    let seeds = [Vec2::new(0.0, centre.y), cliff.place(0.0, centre)];
    let blend = BlendSurface::new(
        BlendSupport::Surface(floor, NormalSide::Positive),
        BlendSupport::Curve(Arc::new(cliff)),
        Arc::new(BlendSection::circular(Law::Constant(3.0))),
        Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.5), Vec3::X)),
        0.0,
        5.0,
        BlendStart::Section(0.0, seeds),
    )
    .expect("a blend");
    let (lower, upper) = Build::of_surface(&blend).bounds(&[0.0, centre.y, 0.0, 0.0]);
    assert_eq!((lower[2], upper[2]), (reach.lo(), reach.hi()));
    assert_eq!((lower[3], upper[3]), (f64::NEG_INFINITY, f64::INFINITY));
    assert!(blend.section_at(2.5).is_ok());
    let blend = blend.extended(-100.0, 100.0);
    assert_eq!(
        blend.section_at(100.0).err(),
        Some(BlendSurfaceError::NoSection(SectionStop::limit(100.0)))
    );
    let d = blend.domain(Box2::new(Vec2::new(-100.0, -1.0), Vec2::new(100.0, 1.0)));
    assert!(d.range.max.x < 30.0 && d.range.min.x > -30.0, "{d:?}");
}

#[test]
fn the_extension_ends_where_the_edge_ends() {
    // The round of radius 1/2 between the plane y = 0 and a sphere of radius 3 along the meridian in which they
    // cut, an intersection curve that ends at the poles of the sphere, a quarter circle from the equator. The
    // blend over [0, 1], extended to a window up to 10, reaches ahead to the end of the edge at the pole, 3π/2 − 1
    // beyond t1, in the fourth chunk of the extension, which reaches (2⁴ − 1) / 4 beyond.
    let (b, edge) = meridian_round();
    let b = b.extended(0.0, 10.0);
    let ends = edge.domain(f64::NEG_INFINITY, f64::INFINITY);
    assert_eq!(ends.end, Some(DomainLimit::Pole));
    let d = b.domain(Box2::new(Vec2::new(0.0, -1.0), Vec2::new(10.0, 1.0)));
    assert_eq!(d.limit(SurfaceSide::UMax), Some(DomainLimit::Pole));
    let end = ends.range.expect("the seed lies on the edge").hi();
    assert_eq!(d.range.max.x, end);
    assert_eq!(b.data().chunks().len(), 5, "the core and four chunks ahead");
}

#[test]
fn the_nearest_place_on_an_arc_is_that_of_a_dense_walk_over_it() {
    // On the whole circle and on arcs that hold the nearest place, miss it, or wrap past a turn: the place is on
    // the arc, free exactly where the nearest place of the circle lies on it, and no point of the walk is nearer.
    let b = growing();
    let circle = b.circle(3.7);
    let on = b.eval(3.7, 0.7);
    for offset in [Vec3::ZERO, Vec3::new(0.0, 4.0, -1.5), Vec3::new(1.0, -2.0, 5.0)] {
        let p = on + offset;
        let nearest = circle.nearest_place(p);
        for (v0, v1) in [(-PI, PI), (-0.5, 1.5), (1.0, 2.5), (-3.0, -1.0), (2.0, 9.0)] {
            let (v, free) = circle.nearest_in(p, v0, v1);
            assert!(v0 <= v && v <= v1, "{v} on [{v0}, {v1}]");
            assert_eq!(free, representative_in(nearest, v0, v1, Some(TAU)).is_some());
            let walk = 20_000;
            let least = (0..=walk)
                .map(|k| p.dist(circle.at(v0 + (v1 - v0) * k as f64 / walk as f64)))
                .fold(f64::INFINITY, f64::min);
            assert!(p.dist(circle.at(v)) <= least + 1e-9, "{p:?} on [{v0}, {v1}]");
        }
    }
}

#[test]
fn the_line_of_constant_u_is_the_circle_of_the_cross_section_within_the_fit() {
    // Inside the range and beyond it, placed by a motion and a mirror: the circle runs on the surface with its
    // parameter v, within the accuracy of the fit, whose X and Y are perpendicular and equally long only within it.
    let b = growing().extended(-2.0, 13.0);
    for surface in [
        Surface::Blend(Arc::new(b.clone())),
        b.transformed(&motion()),
        b.transformed(&reflection()),
    ] {
        for u in [0.0, 3.7, 10.0, 13.0, -2.0] {
            let Some(Curve::Circle(circle)) = surface.parameter_line(ParameterAxis::V, u) else {
                panic!("the cross section at {u} is a circle");
            };
            let mut deviation: f64 = 0.0;
            for k in 0..=64 {
                let v = -PI + TAU * k as f64 / 64.0;
                deviation = deviation.max(circle.eval(v).dist(surface.eval(u, v)));
            }
            assert!(deviation <= pm_numerics::FIT_ACCURACY, "{deviation} at {u}");
        }
        assert!(matches!(
            surface.parameter_line(ParameterAxis::U, 0.3),
            Some(Curve::Surface(_))
        ));
    }
}

/// The exact solution at u, solved from the fitted contact points as [`BlendSurface::section_at`] solves it.
fn solution_at(b: &BlendSurface, u: f64) -> SectionSolution {
    let f = b.fitted_point(u);
    Build::of_surface(b)
        .solve(u, [f.left.x, f.left.y, f.right.x, f.right.y])
        .expect("a cross section")
}

/// The step of the central differences against which the derivatives in closed form are checked: small enough that
/// the error of the difference, h² times the third derivative, lies far below the tolerance of the check, large
/// enough that the rounding of Newton's target (10⁻⁸ mm) over 2h stays below it.
const DIFFERENCE_STEP: f64 = 1e-4;

/// How far a derivative in closed form may lie from the central difference, relative to its size and 1: the error
/// of the difference, h² · f‴ / 6, and the rounding of the solutions over 2h.
const DIFFERENCE_MATCH: f64 = 1e-5;

#[test]
fn a_cross_section_between_two_known_ones_starts_from_their_cubic_interpolant() {
    // The round of the rim, whose contact points turn about the axis: between the solutions at 0.2 and 0.6 the
    // interpolant of their unknowns and rates is far nearer to the solution at 0.4 than the linear predictor from
    // either, whichever is the nearer one, by at least a factor of twenty; beside them, where there is a neighbour on one side only, there is none.
    let b = rim_round();
    let build = Build::of_surface(&b);
    let (low, high) = (solution_at(&b, 0.2), solution_at(&b, 0.6));
    let known: BTreeMap<i64, SectionSolution> = [low, high].into_iter().map(|s| (total_order_key(s.u), s)).collect();
    let error = |x: [f64; 4], exact: &SectionSolution| {
        x.iter()
            .zip(exact.x)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0_f64, |most, e| {
                larger_exact(most, e, "errors of one place, the largest")
            })
    };
    for u in [0.3, 0.4, 0.5] {
        let exact = solution_at(&b, u);
        let nearest = nearest_solution(&known, u);
        let hermite = build
            .interpolated(&known, &nearest, u)
            .expect("a neighbour on both sides");
        let du = u - nearest.u;
        let linear = std::array::from_fn(|i| nearest.x[i] + nearest.rate[i] * du);
        let (hermite, linear) = (error(hermite, &exact), error(linear, &exact));
        assert!(
            hermite < linear / 20.0,
            "at {u}: {hermite} against {linear} of the linear predictor"
        );
    }
    let outside = solution_at(&b, 0.8);
    assert!(build.interpolated(&known, &outside, 0.8).is_none());
    assert!(build.interpolated(&known, &low, 0.1).is_none());
}

#[test]
fn the_second_derivatives_of_a_support_are_the_differences_of_its_first() {
    // A torus and a cylinder, where the normal turns in both directions or in one.
    let torus = Surface::Torus(Torus::new(
        Frame::new(Vec3::new(1.0, -2.0, 0.5), Vec3::new(0.0, 0.6, 0.8), Vec3::X).expect("a frame"),
        7.0,
        2.5,
    ));
    let cylinder = Surface::Cylinder(Cylinder::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
    ));
    let h = DIFFERENCE_STEP;
    for (surface, (u, v)) in [(&torus, (0.7, -1.2)), (&torus, (2.9, 0.4)), (&cylinder, (1.1, 3.0))] {
        let (p, bend) = SupportPoint::bent(surface, (u, v), &surface.derivatives(u, v, 3)).expect("no pole");
        let at = |u: f64, v: f64| {
            SupportPoint::at(surface, (u, v), &surface.derivatives(u, v, 2), &Cell::new(None)).expect("no pole")
        };
        let (pu0, pu1, pv0, pv1) = (at(u - h, v), at(u + h, v), at(u, v - h), at(u, v + h));
        let near = |a: Vec3, b: Vec3| (a - b).length() <= DIFFERENCE_MATCH * (1.0 + b.length());
        let d = |a: Vec3, b: Vec3| (b - a) * (1.0 / (2.0 * h));
        assert!(near(bend.nuu, d(pu0.nu, pu1.nu)), "n_uu at ({u}, {v})");
        assert!(near(bend.nuv, d(pv0.nu, pv1.nu)), "n_uv at ({u}, {v})");
        assert!(near(bend.nuv, d(pu0.nv, pu1.nv)), "n_vu at ({u}, {v})");
        assert!(near(bend.nvv, d(pv0.nv, pv1.nv)), "n_vv at ({u}, {v})");
        assert!(near(bend.suu, d(pu0.su, pu1.su)) && near(bend.svv, d(pv0.sv, pv1.sv)));
        assert!(near(bend.suv, d(pu0.sv, pu1.sv)));
        assert!(near(p.nu, d(pu0.normal, pu1.normal)) && near(p.nv, d(pv0.normal, pv1.normal)));
    }
}

/// The blends of [`moving_blends_of`] as the build makes them, for the tests of the build: its cross sections, its
/// fit and the contact points the fit carries.
fn built_moving_blends() -> Vec<(BlendSurface, Vec<f64>)> {
    moving_blends_of([box_round(), rim_round(), growing(), hole_rim()])
}

/// The round of radius 1 of the edge where the hole meets the corner round ([`round_and_hole`]) over [0, 44], as
/// the build makes it.
fn hole_rim() -> BlendSurface {
    let (round, hole, edge) = round_and_hole();
    BlendSurface::new(
        BlendSupport::Surface(round.clone(), NormalSide::Negative),
        BlendSupport::Surface(hole.clone(), NormalSide::Positive),
        circular(Law::Constant(1.0)),
        edge.clone(),
        0.0,
        44.0,
        BlendStart::Edge(seeds(&round, &hole, &edge, 0.0)),
    )
    .expect("a cross section everywhere")
}

#[test]
fn the_derivatives_of_a_cross_section_are_the_differences_of_its_neighbours() {
    let h = DIFFERENCE_STEP;
    for (b, us) in built_moving_blends() {
        for u in us {
            let s = solution_at(&b, u);
            let (lo, hi) = (
                Build::of_surface(&b).march(&s, u - h).expect("near"),
                Build::of_surface(&b).march(&s, u + h).expect("near"),
            );
            let d = 1.0 / (2.0 * h);
            // The second order of the system: x″ and B″ against the differences of x′ and B′.
            let (accel, ball_accel) = Build::of_surface(&b).accelerations(&s).expect("regular");
            for (i, a) in accel.iter().enumerate() {
                let want = (hi.rate[i] - lo.rate[i]) * d;
                assert!(
                    (a - want).abs() <= DIFFERENCE_MATCH * (1.0 + want.abs()),
                    "x″[{i}] at {u}: {a} against {want}"
                );
            }
            let want = (hi.ball_rate - lo.ball_rate) * d;
            assert!(
                (ball_accel - want).length() <= DIFFERENCE_MATCH * (1.0 + want.length()),
                "B″ at {u}: {ball_accel:?} against {want:?}"
            );
            // The motion of the point of the fit: M′, X′, Y′ and the rates of the contact points.
            let rate = Build::of_surface(&b).section_rate(&s).expect("regular");
            let (p0, p1) = (
                Build::of_surface(&b).fit_point(&lo).expect("a section"),
                Build::of_surface(&b).fit_point(&hi).expect("a section"),
            );
            let want = (p1 - p0) * d;
            let off = rate - want;
            assert!(
                off.dot(off) <= DIFFERENCE_MATCH * DIFFERENCE_MATCH * (1.0 + want.dot(want)),
                "the rate of the section at {u}: {rate:?} against {want:?}"
            );
        }
    }
}

#[test]
fn the_fit_is_the_exact_surface_and_carries_the_exact_contact_points() {
    // At many places of every span, between the nodes as well: the fit against the exact cross sections, the
    // circles by their bound over v and the contact points it carries, all within the accuracy of the fit and the
    // underestimation of a maximum measured at the middle of each span.
    for (b, _) in built_moving_blends() {
        let (t0, t1) = b.range();
        let knots = b.knots(t0, t1);
        let mut worst = (0.0_f64, 0.0_f64);
        for w in knots.windows(2) {
            for k in 0..=8 {
                let u = w[0] + (w[1] - w[0]) * f64::from(k) / 8.0;
                let s = solution_at(&b, u);
                let fitted = b.fitted_point(u);
                let deviation = Build::deviation(fitted, Build::of_surface(&b).fit_point(&s).expect("a section"));
                let [left, right] = Build::of_surface(&b).contact_deviation(&fitted, &s);
                worst = (worst.0.max(deviation), worst.1.max(left.max(right)));
            }
        }
        assert!(
            worst.0 <= FIT_MATCH && worst.1 <= FIT_MATCH,
            "{worst:?} over [{t0}, {t1}]"
        );
    }
}

#[test]
fn a_ball_rolls_along_a_curve_as_the_tube_about_it_says() {
    // A plane z = 0 and a line along x at height 1 above y = 0: a ball of radius 3 on the plane with the line on
    // its surface has its centre at z = 3, at the distance 3 from the line, so y = √(9 − 4) = √5.
    let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame")));
    let at = Vec3::new(0.0, 0.0, 1.0);
    let line = Curve::Line(Line::new(at, Vec3::X));
    let on_surface = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::X));
    let cliff = CurveSupport::new(line.clone(), plane.clone(), on_surface, 0.0..10.0);
    let centre = Vec3::new(0.0, sqrt(5.0), 3.0);
    let seeds = [Vec2::new(0.0, centre.y), cliff.place(0.0, centre)];
    let edge = Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.5), Vec3::X));
    let blend = BlendSurface::new(
        BlendSupport::Surface(plane, NormalSide::Positive),
        BlendSupport::Curve(Arc::new(cliff)),
        Arc::new(BlendSection::circular(Law::Constant(3.0))),
        edge,
        0.0,
        10.0,
        BlendStart::Section(0.0, seeds),
    )
    .expect("a blend");
    for u in [0.0, 2.5, 7.0, 10.0] {
        let c = blend.section_at(u).expect("a cross section");
        assert!(
            (c.ball - Vec3::new(u, centre.y, 3.0)).length() < 1e-9,
            "at {u}: {:?}",
            c.ball
        );
        assert!((c.contacts[1].position - Vec3::new(u, 0.0, 1.0)).length() < 1e-9);
        assert!((c.contacts[0].position - Vec3::new(u, centre.y, 0.0)).length() < 1e-9);
    }
    let (_, on_support, deviation) = blend
        .contact_pcurves(SupportSide::Right, 0.0, 10.0)
        .expect("the contact");
    assert!(deviation < CARRIED_CONTACT_ACCURACY * 2.0, "{deviation}");
    assert!((on_support.eval(4.0) - Vec2::new(4.0, 0.0)).length() < 1e-6);
}

#[test]
fn a_fit_that_carries_a_place_beyond_the_window_of_a_cliff_deviates_without_bound() {
    // The ball of radius 3 on the plane z = 0 along the line at height 1 above y = 0, given as data over [0, 10]
    // and continued in pieces of a stride (10) as far as the continuation reaches, 35: the last piece is [20, 30]. At
    // u = 5 the exact contact point on the line is at s = 5, and a search from it reaches a stride farther, to
    // [−10, 20]. A fitted point that carries s = 18 deviates by the distance of its point on the line (the general
    // case); one that carries s = 31, beyond where the curve ends, has no point there and deviates without bound, as
    // does s = 23, which the curve reaches but no search from s = 5.
    let floor = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("frame")));
    let at = Vec3::new(0.0, 0.0, 1.0);
    let top = plane(at, Vec3::Z);
    let wall = plane(at, -Vec3::Y);
    let continuation = Arc::new(pm_geometry::test_support::StraightContinuation::new(
        at,
        Vec3::X,
        [&top, &wall],
        (0.0, 10.0),
        (-100.0, 35.0),
    ));
    let data = pm_geometry::test_support::straight_data(at, Vec3::X, (0.0, 10.0), [DomainLimit::EndOfData; 2]);
    let cliff = Arc::new(CurveSupport::continued(
        Curve::Nurbs(Arc::new(data)),
        top,
        PCurve::Nurbs2(Arc::new(continuation.image(0, (0.0, 10.0)))),
        0.0..10.0,
        continuation,
        0,
    ));
    assert_eq!(cliff.window(23.0).holds(23.0), Placement::Within);
    assert_eq!(cliff.window(31.0).holds(31.0), Placement::Beyond);
    let centre = Vec3::new(0.0, sqrt(5.0), 3.0);
    let seeds = [Vec2::new(0.0, centre.y), cliff.place(0.0, centre)];
    let blend = BlendSurface::new(
        BlendSupport::Surface(floor, NormalSide::Positive),
        BlendSupport::Curve(cliff),
        Arc::new(BlendSection::circular(Law::Constant(3.0))),
        Curve::Line(Line::new(Vec3::new(0.0, 1.0, 0.5), Vec3::X)),
        0.0,
        10.0,
        BlendStart::Section(0.0, seeds),
    )
    .expect("a blend");
    let build = Build::of_surface(&blend);
    let s = solution_at(&blend, 5.0);
    assert!((s.x[2] - 5.0).abs() < 1e-9, "{:?}", s.x);
    let exact = build.fit_point(&s).expect("a section");
    let carrying = |place: f64| SectionPoint {
        right: Vec2::new(place, exact.right.y),
        ..exact
    };
    let [floor_deviation, cliff_deviation] = build.contact_deviation(&exact, &s);
    assert!(
        floor_deviation < 1e-9 && cliff_deviation < 1e-9,
        "{floor_deviation} {cliff_deviation}"
    );
    let [_, within] = build.contact_deviation(&carrying(18.0), &s);
    assert!((within - 13.0).abs() < 1e-6, "{within}");
    for beyond in [23.0, 31.0] {
        let [floor_deviation, cliff_deviation] = build.contact_deviation(&carrying(beyond), &s);
        assert!(floor_deviation < 1e-9, "{floor_deviation}");
        assert_eq!(cliff_deviation, f64::INFINITY, "at {beyond}");
    }
}

/// The amplification of the system of the cross section `s` of `b`: how many times the residual of Newton its points
/// may move ([`Build::conditioned_target`]).
fn amplification_of(b: &BlendSurface, s: &SectionSolution) -> f64 {
    let build = Build::of_surface(b);
    let (_, jacobian, _, _) = build
        .system(s.u, &s.x, [s.radius, s.radius_rate, s.radius_accel])
        .expect("a regular point of both supports");
    let left = build.support_point(0, s.x[0], s.x[1]).expect("a regular point");
    let right = build.support_point(1, s.x[2], s.x[3]).expect("a regular point");
    CORRECTOR_TARGET / Build::conditioned_target(&jacobian, &left, &right).expect("a regular Jacobian")
}

#[test]
fn a_well_conditioned_cross_section_keeps_the_solution_of_the_plain_target() {
    // The round of the edge of a box between two planes at a right angle: a residual moves the centre and the contact
    // points by at most twice itself, and Newton stopped far below half the target on its quadratic last step, so the
    // solve keeps the solution of the plain one: the same parameters of the contact points.
    let b = box_round();
    let build = Build::of_surface(&b);
    let u = 5.0;
    let f = b.fitted_point(u);
    let start = [f.left.x, f.left.y, f.right.x, f.right.y];
    let s = build.solve(u, start).expect("a cross section");
    let amplification = amplification_of(&b, &s);
    assert!((amplification - 2.0).abs() < 1e-12, "{amplification}");
    let (lower, upper) = build.bounds(&start);
    let r = [s.radius, s.radius_rate, s.radius_accel];
    let plain = Newton::solve(
        |x: &[f64; 4]| {
            let (value, jacobian, _, _) = build.system(u, x, r).expect("a regular point");
            (value, jacobian)
        },
        start,
        lower,
        upper,
        CORRECTOR_TARGET,
    )
    .expect("converges");
    assert!(
        s.x.iter().zip(plain).all(|(a, b)| same_parameter(*a, b)),
        "{:?} against {plain:?}",
        s.x
    );
}

#[test]
fn a_cross_section_beside_a_fold_is_corrected_until_its_points_hold_the_target() {
    // Towards the fold of the round between a cylinder and a floor at u = 4 the ball speeds up against the edge, and
    // a residual moves its points ever more: 2 times at u = 1, about 40 times at 3.998. Solved from two starts, the
    // points agree within the target all the same.
    let b = folding().extended(0.0, 3.5);
    let build = Build::of_surface(&b);
    let from = solution_at(&b, 1.0);
    assert!(amplification_of(&b, &from) < 2.0 + 1e-12);
    let near = build.march(&from, 3.998).expect("a cross section before the fold");
    let amplification = amplification_of(&b, &near);
    assert!(amplification > 30.0, "{amplification}");
    let elsewhere = build
        .solve(near.u, near.x.map(|v| v + 1e-3))
        .expect("the same cross section");
    for side in 0..2 {
        let apart = near.contacts[side].dist(elsewhere.contacts[side]);
        assert!(apart <= CORRECTOR_TARGET, "{side}: {apart}");
    }
    assert!(near.ball.dist(elsewhere.ball) <= CORRECTOR_TARGET);
}

#[test]
fn beside_a_run_out_the_amplification_is_the_inverse_of_the_opening() {
    // Two tubes that touch where the blend runs out: the system is conditioned like the inverse of the opening of
    // their normals, the special case the general measure covers: at least half the inverse, and at most the inverse
    // and the 2 of a well conditioned section.
    let b = tubes_in_a_t(7.25, 20.0);
    let build = Build::of_surface(&b);
    let start = solution_at(&b, 0.0);
    for u in [1.4, 1.5, 1.55, 1.565] {
        let s = build.march(&start, u).expect("a cross section");
        let left = build.support_point(0, s.x[0], s.x[1]).expect("a regular point");
        let right = build.support_point(1, s.x[2], s.x[3]).expect("a regular point");
        let inverse = 1.0 / left.normal.cross(right.normal).length();
        let amplification = amplification_of(&b, &s);
        assert!(
            amplification <= inverse + 2.0 && amplification >= inverse / 2.0,
            "at {u}: {amplification} against {inverse}"
        );
    }
}

/// Compare two fitted bands across an end. The longitudinal parameters may
/// differ across a periodic seam. The transverse parameter is shared.
pub(super) fn tangent_sections(
    (left, from): (&Surface, Range),
    (right, to): (&Surface, Range),
    intervals: impl Iterator<Item = Range>,
) -> Result<usize, crate::UnverifiedContact> {
    use crate::GeometricAlgorithmsSurfaceCurve;
    let at = |s: &Surface, u: f64| SurfaceCurve::new(s.clone(), PCurve::Line2(Line2::new(Vec2::X * u, Vec2::Y)));
    let (before, after) = (at(left, from.hi()), at(right, to.lo()));
    let mut spans = 0;
    for span in intervals {
        let steps = |along: Range| [along.reach_from(along.lo()), UpperBound::new(1.0)];
        let start = before.tangent_lengths(span, steps(from)).unwrap();
        let end = after.tangent_lengths(span, steps(to)).unwrap();
        let lengths = std::array::from_fn(|i| start[i].larger(end[i]));
        let budget = ContactBudget::over(lengths, LINEAR_RESOLUTION).unwrap().first_order();
        spans += before.verified_contact(&after, NormalSide::Positive, span, budget)?;
    }
    Ok(spans)
}

/// A rolling band between two cylinders with skew axes. Changing the ball radius leaves
/// the spine fixed and moves the contacts along the cylinders.
pub(super) fn eccentric_tubes(radius: f64) -> BlendSurface {
    // The spine has x² + y² = 6² and (y − 1.95)² + z² = 8². It comes closest to the
    // equator of the second cylinder at y = −6, z = √(8² − 7.95²). There the radius of
    // curvature is 6z/8, below one, and symmetry pairs stations on opposite sides of x = 0.
    let (a, b, shift) = (6.0, 8.0, 1.95);
    let z = sqrt((b + radius) * (b + radius) - (a - radius - shift) * (a - radius - shift));
    let up = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::Y).expect("orthogonal");
    let across = Frame::new(Vec3::Y * shift, Vec3::X, Vec3::Y).expect("orthogonal");
    let n = 128;
    let times: Vec<_> = (0..=n).map(|i| i as f64 * TAU / (n as f64)).collect();
    let points: Vec<_> = times[..n]
        .iter()
        .map(|&t| {
            let ring = a - radius;
            let top = b + radius;
            let (sin, cos) = sin_cos(t);
            let y = ring * cos;
            Vec3::new(ring * sin, y, sqrt(top * top - (y - shift) * (y - shift)))
        })
        .collect();
    let guide = Curve::Nurbs(Arc::new(
        Nurbs::interpolating(&times, &points, CubicEnds::Closed).unwrap(),
    ));
    let wall = Surface::Cylinder(Cylinder::new(up, a - radius));
    let roof = Surface::Cylinder(Cylinder::new(across, b + radius));
    BlendSurface::new(
        BlendSupport::Surface(wall, NormalSide::Positive),
        BlendSupport::Surface(roof, NormalSide::Negative),
        Arc::new(BlendSection::circular(Law::Constant(radius))),
        guide,
        0.0,
        TAU,
        BlendStart::Edge([Vec2::new(0.0, z), Vec2::new(atan2(z, a - radius - shift), 0.0)]),
    )
    .unwrap()
}

#[test]
fn the_nearest_fold_of_a_band_is_sought_from_either_end() {
    let b = eccentric_tubes(1.0);
    let folds: Vec<f64> = b
        .knots(0.0, TAU)
        .into_iter()
        .filter(|&u| b.band_folds(u, u).is_some())
        .collect();
    assert!(folds.len() > 1, "the band folds over a stretch: {folds:?}");
    assert_eq!(b.band_folds(0.0, TAU), folds.first().copied());
    assert_eq!(b.band_folds(TAU, 0.0), folds.last().copied());
}

/// The half axes of the section of the rod of [`chamfered_rod`]. Its rim is curved with the radius b² / a = 8.33 at the
/// ends of the long axis and a² / b = 14.4 at those of the short one.
const ROD: [f64; 2] = [12.0, 10.0];

/// The chamfer around the rim of an elliptic rod whose top is the plane z = 0, 1 down its wall and `on_top` on its top.
/// Along the rim the wall lies on the left and the top on the right.
pub(super) fn chamfered_rod(on_top: f64) -> BlendSurface {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let rim = Curve::Ellipse(Ellipse::new(frame, ROD[0], ROD[1]));
    let wall = Surface::Extrusion(Arc::new(ExtrusionSurface::new(rim.clone(), Vec3::Z)));
    BlendSurface::new(
        BlendSupport::Surface(wall, NormalSide::Negative),
        BlendSupport::Surface(plane(Vec3::ZERO, Vec3::Z), NormalSide::Negative),
        Arc::new(BlendSection::EdgeChord(EdgeChord::Lengths([1.0, on_top]))),
        rim.clone(),
        0.0,
        TAU,
        BlendStart::Edge([Vec2::ZERO, Vec2::new(ROD[0], 0.0)]),
    )
    .expect("a cross section everywhere")
}

#[test]
fn a_contact_point_runs_back_throughout_only_where_it_goes_forward_nowhere() {
    // The point at the distance d from the rim on the top runs back where the radius of curvature is less than d.
    let radius = |t: f64| {
        let (sin, cos) = sin_cos(t);
        let tangent = Vec2::new(ROD[0] * sin, ROD[1] * cos).length();
        tangent * tangent * tangent / (ROD[0] * ROD[1])
    };
    let on_top = 9.0;
    let b = chamfered_rod(on_top);
    let knots = b.knots(0.0, FRAC_PI_2);
    let back = |i: usize| radius(knots[i]) < on_top;
    let last = (0..knots.len()).take_while(|&i| back(i)).last().expect("at the tip");
    assert!(
        0 < last && last + 1 < knots.len(),
        "to the knot {last} of {}",
        knots.len()
    );
    let throughout = |side, to: usize| b.contact_runs_back_throughout(side, 0.0, knots[to]);
    assert!(throughout(SupportSide::Right, last));
    for to in [last + 1, knots.len() - 1] {
        assert!(!throughout(SupportSide::Right, to), "up to the knot {to}");
    }
    // The contact point on the wall goes around the rod below the rim, forward everywhere.
    assert!(!throughout(SupportSide::Left, last));
    // Beyond the largest radius of curvature the point runs back all around, just before it nowhere but at the ends of
    // the short axis forward, between the knots as well.
    for (on_top, all_around) in [(14.41, true), (20.0, true), (14.39, false), (7.0, false)] {
        let b = chamfered_rod(on_top);
        let throughout = b.contact_runs_back_throughout(SupportSide::Right, 0.0, TAU);
        assert_eq!(throughout, all_around, "{on_top}");
    }
    // A band that folds inside only: both contact points go forward.
    let b = eccentric_tubes(1.0);
    let folded = b.band_folds(0.0, TAU).expect("around the station at the front");
    let next = b.knots(folded, TAU)[1];
    for side in [SupportSide::Left, SupportSide::Right] {
        assert!(!b.contact_runs_back_throughout(side, folded, next), "{side:?}");
    }
}

#[test]
fn two_runs_have_room_where_one_has_and_none_only_where_both_are_told() {
    use Room::{Nowhere, Somewhere, Untold};
    for (one, other, both) in [
        (Somewhere, Somewhere, Somewhere),
        (Somewhere, Nowhere, Somewhere),
        (Somewhere, Untold, Somewhere),
        (Nowhere, Nowhere, Nowhere),
        (Nowhere, Untold, Untold),
        (Untold, Untold, Untold),
    ] {
        assert_eq!(
            (one.with(other), other.with(one)),
            (both, both),
            "{one:?} with {other:?}"
        );
    }
}

#[test]
fn the_hidden_belt_of_a_closed_round_ends_on_the_symmetry_plane() {
    assert!(box_round().inner_ridge().is_none());
    let regular = eccentric_tubes(0.5);
    assert!(regular.band_folds(0.0, TAU).is_none());
    assert!(regular.inner_ridge().is_none());
    let b = eccentric_tubes(1.0);
    assert!(b.band_folds(0.0, TAU).is_some());
    let ridge = b.inner_ridge().unwrap();
    let n = 200;
    for i in 0..=n {
        let t = PI * i as f64 / n as f64;
        let x = ridge.curve.eval(t);
        assert!(x.x.abs() < LINEAR_RESOLUTION, "{x:?}");
        let d = b.tube_distance(x, Range::new(0.0, TAU)).0;
        assert!(d.abs() < LINEAR_RESOLUTION, "{d} at {t}");
        let [a, c] = ridge.sides.each_ref().map(|s| s.eval(t));
        if i == 0 || i == n {
            assert!(a.coincides(c, LINEAR_RESOLUTION));
        } else {
            assert!(a.x < c.x);
        }
        for p in [a, c] {
            let [l, r] = b.section_at(p.x).unwrap().contacts.map(|c| c.v);
            assert!(l < p.y && p.y < r);
            assert!(b.eval(p.x, p.y).coincides(x, LINEAR_RESOLUTION));
        }
    }
}

/// A scaled band folds where the band folds, and what hides there and what a plane opens are the images of what hides
/// and opens on the band.
#[test]
fn a_scaled_band_folds_where_its_band_does() {
    let b = eccentric_tubes(1.0);
    let span = {
        let [a, c] = b.section_at(PI).unwrap().contacts.map(|p| p.v);
        Range::new(a, c)
    };
    let wall = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap());
    for s in [0.5, 2.0] {
        let Some(Surface::Blend(scaled)) = b.similar(&Transform::from_scale(s)) else {
            panic!("the image of a blend surface");
        };
        assert_eq!(scaled.band_folds(0.0, TAU), b.band_folds(0.0, TAU));
        assert_eq!(scaled.band_folds(TAU, 0.0), b.band_folds(TAU, 0.0));
        for u in b.knots(0.0, TAU) {
            match (scaled.fold_places(u), b.fold_places(u)) {
                (WaveZeros::None, WaveZeros::None) => {}
                (WaveZeros::Two(a, c), WaveZeros::Two(d, e)) => assert!((a - d).abs() < 1e-6 && (c - e).abs() < 1e-6),
                (found, expected) => panic!("{found:?} against {expected:?} at {u}"),
            }
        }
        let ridge = scaled.inner_ridge().expect("the hidden belt of the band");
        for i in 0..=40 {
            let t = part_bound(0.0, PI, 40, i);
            let x = ridge.curve.eval(t);
            assert!(x.x.abs() < LINEAR_RESOLUTION, "{x:?}");
            for p in ridge.sides.each_ref().map(|side| side.eval(t)) {
                assert!(scaled.eval(p.x, p.y).coincides(x, LINEAR_RESOLUTION));
            }
        }
        let cut = scaled
            .exposed_section(&wall, span, PI, TAU)
            .expect("the opening of the band");
        let (a, c) = crate::ExposedSection::RANGE;
        for (t, v) in [(a, span.lo()), (c, span.hi())] {
            assert!(cut.curve.eval(t).coincides(b.eval(PI, v) * s, LINEAR_RESOLUTION));
        }
        for i in 0..=40 {
            let t = part_bound(a, c, 40, i);
            let (x, p) = (cut.curve.eval(t), cut.on_band.eval(t));
            assert!(x.x.abs() < LINEAR_RESOLUTION && x.coincides(scaled.eval(p.x, p.y), LINEAR_RESOLUTION));
        }
    }
}

/// Cutting a symmetric band through its greatest curvature leaves either half
/// bounded by the same trace in the symmetry plane.
#[test]
fn the_planar_opening_of_a_folded_band_follows_the_two_exposed_arcs() {
    let wall = Plane::new(Frame::new(Vec3::ZERO, Vec3::X, Vec3::Y).unwrap());
    let arc = |b: &BlendSurface| {
        let [a, c] = b.section_at(PI).unwrap().contacts.map(|p| p.v);
        Range::new(a, c)
    };
    let regular = eccentric_tubes(0.5);
    assert!(regular.exposed_section(&wall, arc(&regular), PI, TAU).is_none());
    let b = eccentric_tubes(1.0);
    let span = arc(&b);
    let parallel = Plane::new(Frame::new(Vec3::X, Vec3::X, Vec3::Y).unwrap());
    assert!(b.exposed_section(&parallel, span, PI, TAU).is_none());
    assert!(b.exposed_section(&wall, span, PI, PI).is_none());
    assert!(b.exposed_section(&wall, Range::new(span.lo(), 0.0), PI, TAU).is_none());
    let (a, c) = crate::ExposedSection::RANGE;
    for far in [0.0, TAU] {
        let cut = b.exposed_section(&wall, span, PI, far).unwrap();
        for (t, v) in [(a, span.lo()), (c, span.hi())] {
            assert!(cut.curve.eval(t).coincides(b.eval(PI, v), LINEAR_RESOLUTION));
        }
        let middle = cut.on_band.eval((a + c) / 2.0);
        assert!((middle.x - PI) * (far - PI) > 0.0);
        let n = 200;
        for i in 0..=n {
            let t = part_bound(a, c, n, i);
            let x = cut.curve.eval(t);
            assert!(x.x.abs() < LINEAR_RESOLUTION);
            let p = cut.on_band.eval(t);
            let q = cut.on_plane.eval(t);
            assert!(x.coincides(b.eval(p.x, p.y), LINEAR_RESOLUTION));
            assert!(x.coincides(wall.eval(q.x, q.y), LINEAR_RESOLUTION));
            assert!(b.tube_distance(x, Range::spanning(PI, far)).0.abs() < LINEAR_RESOLUTION);
        }
    }
}
