use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::hash::Hasher;

use pm_numerics::StableHasher;

use super::*;
use crate::circle::Circle;
use crate::curve_chain::ChainPiece;
use crate::eval::CurveEval;
use crate::frame::Frame;
use crate::line::Line;
use crate::loft_surface::{LoftSection, SectionMap};
use crate::test_support::*;

/// The guide along the whole `curve` with its parameters at the sections, a chain of one piece over their hull.
fn guide(curve: Curve, parameters: Vec<f64>) -> LoftGuide {
    let (lo, hi) = parameters
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &t| {
            (lo.min(t), hi.max(t))
        });
    LoftGuide {
        chain: CurveChain::single(curve, lo, hi),
        parameters,
    }
}

/// The frame at `origin` with the normal `z` and the axis `x`.
fn frame(origin: Vec3, z: Vec3, x: Vec3) -> Frame {
    Frame::new(origin, z, x).expect("not parallel")
}

/// The segment from (0, 0, z) to (2, 0, z), u along it.
fn segment(z: f64) -> LoftSection {
    LoftSection::new(
        Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)),
        SectionMap::Affine {
            t_start: 0.0,
            t_end: 2.0,
        },
    )
}

/// The half circle in the plane y = 0 from (0, 0, 0) at π to (0, 0, 2) at 2π, bulging to x = −1 at z = 1.
fn bulge() -> Curve {
    Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, Vec3::Z), 1.0))
}

/// The segment at z = 0 and at z = 2, its start guided along [`bulge`].
fn bulged() -> GuidedLoftSurface {
    let loft = LoftSurface::new(vec![segment(0.0), segment(2.0)], LoftBlend::new(&[0.0, 2.0]));
    let start = guide(bulge(), vec![PI, TAU]);
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Ends {
            start: Some(start),
            end: None,
        },
    )
}

/// The circle of radius 3 about the z axis at height z, from the angle `from` over `turn`.
fn circle_piece(z: f64, from: f64, turn: f64) -> LoftSection {
    let circle = Curve::Circle(Circle::new(frame(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X), 3.0));
    LoftSection::new(
        circle,
        SectionMap::Affine {
            t_start: from,
            t_end: from + turn,
        },
    )
}

/// The meridian arc of the torus about the z axis with the radii 3 and 1 about the height 1, in the plane y = 0 on
/// the side of +x: from (3, 0, 0) at π/2 to (3, 0, 2) at −π/2, through (4, 0, 1).
fn meridian() -> LoftGuide {
    guide(
        Curve::Circle(Circle::new(frame(Vec3::new(3.0, 0.0, 1.0), Vec3::Y, Vec3::X), 1.0)),
        vec![FRAC_PI_2, -FRAC_PI_2],
    )
}

/// The meridian arc opposite [`meridian`], on the side of −x: from (−3, 0, 0) at −π/2 to (−3, 0, 2) at π/2.
fn opposite_meridian() -> LoftGuide {
    guide(
        Curve::Circle(Circle::new(frame(Vec3::new(-3.0, 0.0, 1.0), Vec3::Y, -Vec3::X), 1.0)),
        vec![-FRAC_PI_2, FRAC_PI_2],
    )
}

/// The half of the loft between two circles of radius 3 at z = 0 and z = 2 from the angle 0 to π, both ends on
/// meridians of one torus.
fn torus_half() -> GuidedLoftSurface {
    let loft = LoftSurface::new(
        vec![circle_piece(0.0, 0.0, PI), circle_piece(2.0, 0.0, PI)],
        LoftBlend::new(&[0.0, 2.0]),
    );
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Ends {
            start: Some(meridian()),
            end: Some(opposite_meridian()),
        },
    )
}

/// The whole rings of radius 3 at z = 0 and z = 2 from the angle 0, guided once along [`meridian`].
fn torus_ring() -> GuidedLoftSurface {
    let loft = LoftSurface::new(
        vec![circle_piece(0.0, 0.0, TAU), circle_piece(2.0, 0.0, TAU)],
        LoftBlend::new(&[0.0, 2.0]),
    );
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Ring {
            guide: meridian(),
            centres: vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)],
            normals: vec![Vec3::Z, Vec3::Z],
        },
    )
}

/// The segments at z = 0, 1.5 and 4 (the middle one shifted), the end at u = 1 guided along a circle through the
/// three ends.
fn three() -> GuidedLoftSurface {
    let middle = LoftSection::new(
        Curve::Line(Line::new(Vec3::new(0.3, 0.2, 1.5), Vec3::X)),
        SectionMap::Affine {
            t_start: 0.0,
            t_end: 2.0,
        },
    );
    let loft = LoftSurface::new(
        vec![segment(0.0), middle, segment(4.0)],
        LoftBlend::new(&[0.0, 1.6, 4.0]),
    );
    // The circle in the plane y = 0 through (2, 0, 0) and (2, 0, 4) with its centre at (−1, 0, 2): radius √13.
    let r = sqrt(13.0);
    let circle = Circle::new(frame(Vec3::new(-1.0, 0.0, 2.0), Vec3::Y, Vec3::X), r);
    let at = |p: Vec3| {
        let d = p - Vec3::new(-1.0, 0.0, 2.0);
        pm_numerics::atan2(-d.z, d.x)
    };
    let ends = [
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.3, 0.2, 1.5),
        Vec3::new(2.0, 0.0, 4.0),
    ];
    // The middle end lies off the circle; the guide passes the point of the circle at that height, a miss of the
    // guide that the surface takes out at the node.
    let middle_t = pm_numerics::asin(0.5 / r);
    let end = guide(Curve::Circle(circle), vec![at(ends[0]), middle_t, at(ends[2])]);
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Ends {
            start: None,
            end: Some(end),
        },
    )
}

/// The distance of `p` from the torus about the z axis with the radii 3 and 1 about the height 1.
fn off_torus(p: Vec3) -> f64 {
    let radial = sqrt(p.x * p.x + p.y * p.y) - 3.0;
    (sqrt(radial * radial + (p.z - 1.0) * (p.z - 1.0)) - 1.0).abs()
}

fn grid(s: &GuidedLoftSurface) -> impl Iterator<Item = (f64, f64)> {
    let r = s.defined_range();
    (0..=8).flat_map(move |i| {
        (0..=8).map(move |j| {
            (
                r.min.x + (r.max.x - r.min.x) * f64::from(i) / 8.0,
                r.min.y + (r.max.y - r.min.y) * f64::from(j) / 8.0,
            )
        })
    })
}

/// The guide of [`chained`]: up the z axis from the origin to height 1, on along the circle of radius 3 about
/// (−3, 0, 1) in the plane y = 0 over 60°, and on along its tangent there up to height 4; tangent at both joints.
fn chain_of_three() -> CurveChain {
    let up = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 1.0, false);
    let circle = Circle::new(frame(Vec3::new(-3.0, 0.0, 1.0), -Vec3::Y, Vec3::X), 3.0);
    let turn = FRAC_PI_2 * 2.0 / 3.0;
    let arc = ChainPiece::new(Curve::Circle(circle), 0.0, turn, false);
    let from = arc.end();
    let along = arc.tangent_at(turn).normalized().expect("regular");
    let length = (4.0 - from.z) / along.z;
    let out = ChainPiece::new(Curve::Line(Line::new(from, along)), 0.0, length, false);
    CurveChain::new(vec![up, arc, out], false)
}

/// The segment at z = 0 and the one at z = 4 from the end of [`chain_of_three`] to (2, 0, 4), its start guided along
/// that chain.
fn chained() -> GuidedLoftSurface {
    let chain = chain_of_three();
    let (start, end) = chain.range();
    let top = chain.eval(end);
    let width = 2.0 - top.x;
    let last = LoftSection::new(
        Curve::Line(Line::new(top, Vec3::X)),
        SectionMap::Affine {
            t_start: 0.0,
            t_end: width,
        },
    );
    let loft = LoftSurface::new(vec![segment(0.0), last], LoftBlend::new(&[0.0, 4.0]));
    let guide = LoftGuide {
        chain,
        parameters: vec![start, end],
    };
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Ends {
            start: Some(guide),
            end: None,
        },
    )
}

fn surfaces() -> Vec<GuidedLoftSurface> {
    vec![bulged(), torus_half(), torus_ring(), three(), chained()]
}

#[test]
fn a_guide_of_tangent_pieces_moves_the_surface_smoothly_across_its_joints() {
    let s = chained();
    let chain = chain_of_three();
    let (start, end) = chain.range();
    let v_of = |t: f64| 4.0 * (t - start) / (end - start);
    for k in 0..=16 {
        let v = 4.0 * f64::from(k) / 16.0;
        let on = chain.eval(start + (end - start) * v / 4.0);
        assert!(
            s.eval(0.0, v).dist(on) < 1e-12,
            "the guided end on the chain at v = {v}"
        );
    }
    let joints = [1.0, 1.0 + 3.0 * FRAC_PI_2 * 2.0 / 3.0];
    for joint in joints.map(v_of) {
        for u in [0.0, 0.5, 1.0] {
            let before = s.derivatives(u, joint - 1e-7, 1);
            let after = s.derivatives(u, joint, 1);
            assert!(
                (before.at(0, 1) - after.at(0, 1)).length() < 1e-5,
                "S_v continuous at u = {u} across the joint at v = {joint}"
            );
        }
    }
    let (_, vs) = s.spans(s.defined_range());
    for joint in joints.map(v_of) {
        assert!(
            vs.iter().any(|&v| (v - joint).abs() < 1e-9),
            "a span ends at the joint {joint}: {vs:?}"
        );
    }
}

#[test]
fn the_guided_end_follows_its_guide_and_the_other_stays_on_its_rail() {
    let s = bulged();
    for k in 0..=8 {
        let v = 2.0 * f64::from(k) / 8.0;
        let guide = bulge().eval(PI + PI * v / 2.0);
        assert!(s.eval(0.0, v).dist(guide) < 1e-12, "the guided end at v = {v}");
        assert!(
            s.eval(1.0, v).dist(Vec3::new(2.0, 0.0, v)) < 1e-12,
            "the kept end at v = {v}"
        );
        // A segment stays a segment: the middle lies halfway between the ends.
        let middle = (s.eval(0.0, v) + s.eval(1.0, v)) * 0.5;
        assert!(s.eval(0.5, v).dist(middle) < 1e-12, "the middle at v = {v}");
    }
}

#[test]
fn two_meridians_opposite_each_other_make_a_torus() {
    let s = torus_half();
    for (u, v) in grid(&s) {
        let p = s.eval(u, v);
        assert!(
            off_torus(p) < 1e-12,
            "({u}, {v}) at {p:?} lies {} off the torus",
            off_torus(p)
        );
    }
}

#[test]
fn a_ring_guided_once_along_a_meridian_makes_a_torus_and_closes() {
    let s = torus_ring();
    assert_eq!(s.periods(), (Some(1.0), None));
    for (u, v) in grid(&s) {
        let p = s.eval(u, v);
        assert!(
            off_torus(p) < 1e-12,
            "({u}, {v}) at {p:?} lies {} off the torus",
            off_torus(p)
        );
        assert!(p.dist(s.eval(u + 1.0, v)) < 1e-12, "closes at ({u}, {v})");
    }
}

#[test]
fn a_guide_along_the_rail_of_the_loft_is_the_loft() {
    // The straight guide from the start of the segment below to that above is the rail of the ruled loft, with the
    // same speed: the similarity is the identity.
    let loft = LoftSurface::new(vec![segment(0.0), segment(2.0)], LoftBlend::new(&[0.0, 2.0]));
    let straight = guide(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), vec![0.0, 2.0]);
    let s = GuidedLoftSurface::new(
        loft.clone(),
        LoftGuidance::Ends {
            start: Some(straight),
            end: None,
        },
    );
    for (u, v) in grid(&s) {
        let (a, b) = (s.derivatives(u, v, 3), loft.derivatives(u, v, 3));
        for i in 0..=3 {
            for j in 0..=3 - i {
                assert!(a.at(i, j).dist(b.at(i, j)) < 1e-12, "({i}, {j}) at ({u}, {v})");
            }
        }
    }
}

#[test]
fn the_surface_is_each_section_at_its_node_bit_for_bit() {
    for s in surfaces() {
        for (j, (&v, section)) in s.loft().blend().nodes().iter().zip(s.loft().sections()).enumerate() {
            for k in 0..=8 {
                let u = f64::from(k) / 8.0;
                assert_eq!(s.eval(u, v), section.point(u), "{s} section {j} at u = {u}");
                assert_eq!(s.derivatives(u, v, 2).at(1, 0), section.derivatives(u, 2)[1]);
            }
        }
    }
}

#[test]
fn a_guide_that_misses_a_section_is_taken_out_at_the_node() {
    // The guide of `three` misses the end of the middle section; the end of the pieces passes it all the same, and
    // halfway between the nodes it lies near the guide.
    let s = three();
    let end = s.loft().sections()[1].point(1.0);
    assert!(s.eval(1.0, 1.6 + 1e-9).dist(end) < 1e-7);
}

#[test]
fn derivatives_match_differences() {
    for s in surfaces() {
        for (u, v) in [(0.3, 0.7), (0.8, 1.3), (0.5, 0.2), (0.1, 2.9)] {
            check_surface_derivatives(&s, u, v);
        }
    }
}

#[test]
fn boxes_and_cones_hold_the_samples_and_shrink_with_the_region() {
    for s in surfaces() {
        let whole = s.defined_range();
        check_surface_bounds(&s, whole);
        let (lo, hi) = (whole.min, whole.max);
        let small = Box2::new(lo + (hi - lo) * 0.4, lo + (hi - lo) * 0.45);
        check_surface_bounds(&s, small);
        check_surface_box_is_tight(&s, small, 0.05 * (hi - lo).length());
        assert!(!s.normal_cone(small).is_all(), "{s} has a cone over a small region");
    }
}

#[test]
fn the_derivative_bounds_hold() {
    for s in surfaces() {
        let whole = s.defined_range();
        let (lo, hi) = (whole.min, whole.max);
        let small = Box2::new(lo + (hi - lo) * 0.2, lo + (hi - lo) * 0.3);
        check_surface_derivative_bounds(&s, small, Vec2::new(3.0, 3.0));
    }
}

#[test]
fn the_slope_in_v_along_a_direction_holds_the_samples() {
    let s = three();
    let region = Box2::new(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0));
    let range = s.v_slope_range(region, Vec3::Z);
    for k in 0..=8 {
        let slope = s.derivatives(f64::from(k) / 8.0, 0.0, 1).at(0, 1).z;
        assert!(range.lo() <= slope && slope <= range.hi(), "{slope} in {range:?}");
    }
    assert!(range.lo() > 0.0);
}

#[test]
fn transformed_keeps_the_parametrization_also_in_a_mirror() {
    for s in surfaces() {
        check_surface_transform(&s, &motion(), 0.3, 0.6);
        check_surface_transform(&s, &reflection(), 0.7, 1.1);
    }
}

#[test]
fn the_spans_in_v_end_where_a_guide_crosses_a_span_of_its_curve() {
    // The meridian runs from π/2 down to −π/2 and crosses the boundary of the quarters of its circle at 0, halfway:
    // at v = 1.
    let s = torus_half();
    let (_, vs) = s.spans(s.defined_range());
    assert_eq!(vs.len(), 3);
    assert!((vs[1] - 1.0).abs() < 1e-9, "{vs:?}");
    let widths = s.span_widths(0.5, 0.4);
    assert!((widths.y - vs[1]).abs() < 1e-9, "{widths:?}");
    let widths = s.span_widths(0.5, 1.4);
    assert!((widths.y - (2.0 - vs[1])).abs() < 1e-9, "{widths:?}");
    // A region of no width in v is one span there.
    let (_, at) = s.spans(Box2::new(Vec2::new(0.0, 0.5), Vec2::new(1.0, 0.5)));
    assert_eq!(at, vec![0.5]);
}

#[test]
fn a_guide_runs_monotone_unless_it_turns_back_between_sections() {
    let blend = LoftBlend::new(&[0.0, 1.6, 4.0]);
    let along = |middle: f64| guide(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), vec![0.0, middle, 4.0]);
    assert!(along(1.6).runs_monotone(&blend));
    assert!(!along(4.5).runs_monotone(&blend));
}

#[test]
fn the_parameter_lines_are_the_curves_of_the_lines_on_the_surface() {
    let s = torus_ring();
    let u_line = s.parameter_line(ParameterAxis::U, 0.7).expect("a line");
    let v_line = s.parameter_line(ParameterAxis::V, 0.3).expect("a line");
    for k in 0..=4 {
        let x = f64::from(k) / 4.0;
        assert!(u_line.eval(x).dist(s.eval(x, 0.7)) < 1e-12);
        assert!(v_line.eval(2.0 * x).dist(s.eval(0.3, 2.0 * x)) < 1e-12);
    }
    assert_eq!(u_line.period(), Some(1.0));
}

#[test]
fn the_description_names_sections_and_guides_and_the_hash_tells_guides_apart() {
    assert_eq!(torus_half().to_string(), "guided loft sections=2 guides=2");
    assert_eq!(torus_ring().to_string(), "guided loft sections=2 guides=1");
    let hash = |s: &GuidedLoftSurface| {
        let mut h = StableHasher::new();
        s.bit_hash(&mut h);
        h.finish()
    };
    let loft = torus_half().loft().clone();
    let one = GuidedLoftSurface::new(
        loft,
        LoftGuidance::Ends {
            start: Some(meridian()),
            end: None,
        },
    );
    assert_ne!(hash(&one), hash(&torus_half()));
    assert_eq!(hash(&torus_half()), hash(&torus_half()));
}

#[test]
#[should_panic(expected = "a guide at one end")]
fn a_guidance_without_a_guide_is_refused() {
    let loft = LoftSurface::new(vec![segment(0.0), segment(2.0)], LoftBlend::new(&[0.0, 2.0]));
    GuidedLoftSurface::new(loft, LoftGuidance::Ends { start: None, end: None });
}

#[test]
#[should_panic(expected = "a loft of whole rings")]
fn a_ring_guidance_on_pieces_that_are_no_rings_is_refused() {
    let loft = LoftSurface::new(
        vec![circle_piece(0.0, 0.0, PI), circle_piece(2.0, 0.0, PI)],
        LoftBlend::new(&[0.0, 2.0]),
    );
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Ring {
            guide: meridian(),
            centres: vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)],
            normals: vec![Vec3::Z, Vec3::Z],
        },
    );
}
