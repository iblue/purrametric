use std::f64::consts::{FRAC_PI_2, PI, TAU};

use pm_numerics::sqrt;

use super::*;
use crate::circle::Circle;
use crate::curve_chain::ChainPiece;
use crate::domain::DomainLimit;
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
        alone: None,
    }
}

/// The guidance of a piece between the first and the last of `anchors`, over the whole way, the sections horizontal.
fn span(anchors: Vec<LoftAnchor>, sections: usize) -> LoftGuidance {
    let last = anchors.len() - 1;
    LoftGuidance::Span {
        anchors,
        normals: vec![Vec3::Z; sections],
        between: [0, last],
        fractions: [0.0, 1.0],
        map: StretchMap::Affine,
    }
}

/// The end of the segments of [`segment`] at u = 1, kept: (2, 0, z) for every height.
fn kept_end(heights: &[f64]) -> LoftAnchor {
    LoftAnchor::Kept(heights.iter().map(|&z| Vec3::new(2.0, 0.0, z)).collect())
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

/// The segment at z = 0 and at z = 2, its start guided along [`bulge`], its end kept.
fn bulged() -> GuidedLoftSurface {
    let loft = LoftSurface::new(vec![segment(0.0), segment(2.0)], LoftBlend::new(&[0.0, 2.0]));
    let start = guide(bulge(), vec![PI, TAU]);
    GuidedLoftSurface::new(loft, span(vec![LoftAnchor::Guide(start), kept_end(&[0.0, 2.0])], 2))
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

/// The half of the loft between two circles of radius 3 at z = 0 and z = 2 from the angle 0 to π, its ends on two
/// meridians of a torus opposite each other.
fn torus_half() -> GuidedLoftSurface {
    let loft = LoftSurface::new(
        vec![circle_piece(0.0, 0.0, PI), circle_piece(2.0, 0.0, PI)],
        LoftBlend::new(&[0.0, 2.0]),
    );
    GuidedLoftSurface::new(
        loft,
        span(
            vec![LoftAnchor::Guide(meridian()), LoftAnchor::Guide(opposite_meridian())],
            2,
        ),
    )
}

/// The quarter of the loft between the circles of radius 3 at z = 0 and 2 from the angle 0 to π/2, in a stretch with
/// guides at the angles of `angles`, bulging out by `bulges`: the piece lies between the first two.
fn quarter_among(angles: &[f64], bulges: &[f64]) -> GuidedLoftSurface {
    let loft = LoftSurface::new(
        vec![circle_piece(0.0, 0.0, FRAC_PI_2), circle_piece(2.0, 0.0, FRAC_PI_2)],
        LoftBlend::new(&[0.0, 2.0]),
    );
    let anchors = angles
        .iter()
        .zip(bulges)
        .map(|(&a, &bulge)| {
            let (c, s) = (pm_numerics::cos(a), pm_numerics::sin(a));
            let out = Vec3::new(c, s, 0.0);
            let normal = Vec3::new(-s, c, 0.0);
            // The arc through (3, 0) at both heights and 3 + bulge halfway in the plane of the angle: radius ρ about
            // the point 3 + bulge − ρ out at the height 1, ρ = (1 + bulge²) / (2 bulge).
            let rho = (1.0 + bulge * bulge) / (2.0 * bulge);
            let at = pm_numerics::asin(1.0 / rho);
            LoftAnchor::Guide(guide(
                Curve::Circle(Circle::new(
                    frame(out * (3.0 + bulge - rho) + Vec3::new(0.0, 0.0, 1.0), normal, out),
                    rho,
                )),
                vec![at, -at],
            ))
        })
        .collect();
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Span {
            anchors,
            normals: vec![Vec3::Z; 2],
            between: [0, 1],
            fractions: [0.0, 1.0],
            map: StretchMap::Affine,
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
    let start = LoftAnchor::Kept(vec![Vec3::ZERO, Vec3::new(0.3, 0.2, 1.5), Vec3::new(0.0, 0.0, 4.0)]);
    GuidedLoftSurface::new(loft, span(vec![start, LoftAnchor::Guide(end)], 3))
}

/// The distance of `p` from the torus about the z axis with the radii 3 and 1 about the height 1.
fn off_torus(p: Vec3) -> f64 {
    let radial = sqrt(p.x * p.x + p.y * p.y) - 3.0;
    (sqrt(radial * radial + (p.z - 1.0) * (p.z - 1.0)) - 1.0).abs()
}

/// The point of [`meridian`] at v, where its parameter has run in proportion to v from π/2 to −π/2.
fn on_meridian(v: f64) -> Vec3 {
    meridian().chain.eval(FRAC_PI_2 - PI * v / 2.0)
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
        alone: None,
    };
    let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 4.0)]);
    GuidedLoftSurface::new(loft, span(vec![LoftAnchor::Guide(guide), kept], 2))
}

/// The guidance of `s` with every guide alone on the piece it runs on at v.
fn alone_at(s: &GuidedLoftSurface, v: f64) -> GuidedLoftSurface {
    GuidedLoftSurface::new(s.loft().clone(), s.guidance().alone_at(s.loft().blend(), v))
}

fn surfaces() -> Vec<GuidedLoftSurface> {
    vec![
        bulged(),
        torus_half(),
        torus_ring(),
        three(),
        chained(),
        quarter_among(&[0.0, FRAC_PI_2, PI, 1.5 * PI], &[1.0, 0.5, 0.8, 0.3]),
        doubled(&bulged()),
    ]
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
fn a_guide_tilts_a_segment_about_its_kept_end() {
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
fn two_meridians_opposite_each_other_stretch_the_circle_along_them_and_keep_it_across() {
    // As CADFS: at the height of the guides the half circle becomes half an ellipse, its half axis along
    // x out to the guides, across them the radius 3 of the sections.
    let s = torus_half();
    for (u, v) in grid(&s) {
        let (p, guide) = (s.eval(u, v), on_meridian(v));
        assert!((p.z - guide.z).abs() < 1e-12, "({u}, {v}) at the height of the guides");
        let (a, b) = (guide.x, 3.0);
        let off = (p.x / a) * (p.x / a) + (p.y / b) * (p.y / b) - 1.0;
        assert!(off.abs() < 1e-12, "({u}, {v}) at {p:?} lies off the ellipse by {off}");
    }
    assert!(
        s.eval(1.0, 1.0).dist(Vec3::new(-4.0, 0.0, 1.0)) < 1e-12,
        "the end on the opposite guide"
    );
}

#[test]
fn four_meridians_around_keep_the_circle_round() {
    // As CADFS: four guides that bulge alike carry the quarter between two of them onto the circle
    // through them.
    let s = quarter_among(&[0.0, FRAC_PI_2, PI, 1.5 * PI], &[1.0; 4]);
    for (u, v) in grid(&s) {
        let (p, guide) = (s.eval(u, v), on_meridian(v));
        assert!((p.z - guide.z).abs() < 1e-12, "({u}, {v}) at the height of the guides");
        let r = sqrt(p.x * p.x + p.y * p.y);
        assert!(
            (r - guide.x).abs() < 1e-12,
            "({u}, {v}) at the radius {r} of the guides, {}",
            guide.x
        );
    }
}

#[test]
fn guides_no_affine_map_reaches_lie_on_the_surface_all_the_same() {
    // Four guides that bulge each by its own amount: the least squares miss them, and the rest added between the two
    // of the piece brings both ends onto them.
    let (angles, bulges) = ([0.0, FRAC_PI_2, PI, 1.5 * PI], [1.0, 0.5, 0.8, 0.3]);
    let s = quarter_among(&angles, &bulges);
    let LoftGuidance::Span { anchors, .. } = s.guidance() else {
        panic!("a stretch");
    };
    let on = |k: usize, v: f64| {
        let LoftAnchor::Guide(g) = &anchors[k] else {
            panic!("a guide");
        };
        let (t0, t1) = (g.parameters[0], g.parameters[1]);
        g.chain.eval(t0 + (t1 - t0) * v / 2.0)
    };
    for k in 0..=8 {
        let v = 2.0 * f64::from(k) / 8.0;
        assert!(s.eval(0.0, v).dist(on(0, v)) < 1e-12, "on the guide at u = 0, v = {v}");
        assert!(s.eval(1.0, v).dist(on(1, v)) < 1e-12, "on the guide at u = 1, v = {v}");
    }
}

#[test]
fn a_guide_in_line_with_its_kept_vertices_is_reached_by_the_rest() {
    // The segment between two kept ends, cut at its middle where a guide bulges out of it: the chords lie on one line,
    // the map stretches along the longest, and the rest moves the middle onto the guide.
    let half = |z: f64| {
        LoftSection::new(
            Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)),
            SectionMap::Affine {
                t_start: 0.0,
                t_end: 1.0,
            },
        )
    };
    let loft = LoftSurface::new(vec![half(0.0), half(2.0)], LoftBlend::new(&[0.0, 2.0]));
    let start = LoftAnchor::Kept(vec![Vec3::ZERO, Vec3::new(0.0, 0.0, 2.0)]);
    let middle = guide(
        Curve::Circle(Circle::new(frame(Vec3::new(1.0, 0.0, 1.0), Vec3::X, Vec3::Z), 1.0)),
        vec![PI, TAU],
    );
    let s = GuidedLoftSurface::new(
        loft,
        LoftGuidance::Span {
            anchors: vec![start, LoftAnchor::Guide(middle.clone()), kept_end(&[0.0, 2.0])],
            normals: vec![Vec3::Z; 2],
            between: [0, 1],
            fractions: [0.0, 1.0],
            map: StretchMap::Affine,
        },
    );
    for k in 0..=8 {
        let v = 2.0 * f64::from(k) / 8.0;
        assert!(
            s.eval(0.0, v).dist(Vec3::new(0.0, 0.0, v)) < 1e-12,
            "the kept start at v = {v}"
        );
        let target = middle.chain.eval(PI + PI * v / 2.0);
        assert!(
            s.eval(1.0, v).dist(target) < 1e-12,
            "the middle on its guide at v = {v}"
        );
    }
    check_surface_derivatives(&s, 0.4, 0.7);
}

/// The surface `s` with its last anchor twice: the map fits one more anchor than it carries exactly, by least squares,
/// and must give the same, as the doubled anchor lies where the exact map puts it.
fn doubled(s: &GuidedLoftSurface) -> GuidedLoftSurface {
    let LoftGuidance::Span {
        anchors,
        normals,
        between,
        fractions,
        map,
    } = s.guidance().clone()
    else {
        panic!("a stretch");
    };
    let mut anchors = anchors;
    anchors.push(anchors[anchors.len() - 1].clone());
    GuidedLoftSurface::new(
        s.loft().clone(),
        LoftGuidance::Span {
            anchors,
            normals,
            between,
            fractions,
            map,
        },
    )
}

/// The surface `s` without a map: every anchor moves its neighbourhood by the blend of the moves alone.
fn unmapped(s: &GuidedLoftSurface) -> GuidedLoftSurface {
    let LoftGuidance::Span {
        anchors,
        normals,
        between,
        fractions,
        ..
    } = s.guidance().clone()
    else {
        panic!("a stretch");
    };
    GuidedLoftSurface::new(
        s.loft().clone(),
        LoftGuidance::Span {
            anchors,
            normals,
            between,
            fractions,
            map: StretchMap::Identity,
        },
    )
}

#[test]
fn without_a_map_every_point_moves_by_the_blend_of_the_moves_of_its_two_anchors() {
    // Four guides that bulge each by its own amount: the piece between the first two moves by (1 − u) δ₀ + u δ₁,
    // whatever the other two do, where δₖ is the move of guide k from the loft onto it.
    let s = unmapped(&quarter_among(&[0.0, FRAC_PI_2, PI, 1.5 * PI], &[1.0, 0.5, 0.8, 0.3]));
    let LoftGuidance::Span { anchors, .. } = s.guidance() else {
        panic!("a stretch");
    };
    let on = |k: usize, v: f64| {
        let LoftAnchor::Guide(g) = &anchors[k] else {
            panic!("a guide");
        };
        let (t0, t1) = (g.parameters[0], g.parameters[1]);
        g.chain.eval(t0 + (t1 - t0) * v / 2.0)
    };
    for (u, v) in grid(&s) {
        let loft = |u: f64| s.loft().eval(u, v);
        let (first, second) = (on(0, v) - loft(0.0), on(1, v) - loft(1.0));
        let blended = loft(u) + first * (1.0 - u) + second * u;
        assert!(s.eval(u, v).dist(blended) < 1e-12, "({u}, {v})");
    }
}

#[test]
fn without_a_map_a_segment_between_two_anchors_moves_as_the_affine_map_moves_it() {
    // The affine map of two anchors on a line carries every point of the segment between them to the same fraction
    // of the way between their targets, as the blend of their moves does.
    let (general, special) = (bulged(), unmapped(&bulged()));
    for (u, v) in grid(&general) {
        let (a, b) = (general.derivatives(u, v, 3), special.derivatives(u, v, 3));
        for i in 0..=3 {
            for j in 0..=3 - i {
                assert!(a.at(i, j).dist(b.at(i, j)) < 1e-10, "({i}, {j}) at ({u}, {v})");
            }
        }
    }
}

#[test]
fn the_exact_maps_of_two_and_three_anchors_are_the_least_squares_of_more() {
    // Two anchors on a line, a guide and a kept end, and three across the plane.
    let three_around = quarter_among(&[0.0, FRAC_PI_2, PI], &[1.0, 0.5, 0.8]);
    for s in [bulged(), torus_half(), three_around] {
        let general = doubled(&s);
        for (u, v) in grid(&s) {
            let (p, q) = (s.eval(u, v), general.eval(u, v));
            assert!(p.dist(q) < 1e-12, "{s} at ({u}, {v}): {p:?} against {q:?}");
        }
        check_surface_derivatives(&general, 0.3, 0.6);
    }
}

#[test]
fn a_ring_guided_once_scales_about_its_centre_into_a_torus_and_closes() {
    // As CADFS: two coaxial circles with one meridian as their guide give the surface of revolution of
    // the meridian.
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
    // A piece of the ring, the far half, moves alike.
    let loft = LoftSurface::new(
        vec![circle_piece(0.0, PI, PI), circle_piece(2.0, PI, PI)],
        LoftBlend::new(&[0.0, 2.0]),
    );
    let half = GuidedLoftSurface::new(loft, s.guidance().clone());
    for (u, v) in grid(&half) {
        let p = half.eval(u, v);
        assert!(
            off_torus(p) < 1e-12,
            "the half at ({u}, {v}) lies {} off the torus",
            off_torus(p)
        );
    }
}

#[test]
fn a_stretch_carries_every_anchor_up_to_three_across_the_plane_and_two_on_a_line() {
    assert!(torus_ring().guidance().carries_every_anchor(), "a ring");
    assert!(bulged().guidance().carries_every_anchor(), "two anchors");
    assert!(
        quarter_among(&[0.0, FRAC_PI_2, PI], &[1.0; 3])
            .guidance()
            .carries_every_anchor(),
        "three"
    );
    let four = quarter_among(&[0.0, FRAC_PI_2, PI, 1.5 * PI], &[1.0; 4]);
    assert!(!four.guidance().carries_every_anchor(), "four, though these fit");
    assert!(!doubled(&bulged()).guidance().carries_every_anchor(), "three on a line");
    assert!(
        !unmapped(&bulged()).guidance().carries_every_anchor(),
        "two without a map"
    );
}

#[test]
fn a_guide_along_the_rail_of_the_loft_is_the_loft() {
    // The straight guide from the start of the segment below to that above is the rail of the ruled loft, with the
    // same speed: it moves nothing.
    let loft = LoftSurface::new(vec![segment(0.0), segment(2.0)], LoftBlend::new(&[0.0, 2.0]));
    let straight = guide(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), vec![0.0, 2.0]);
    let s = GuidedLoftSurface::new(
        loft.clone(),
        span(vec![LoftAnchor::Guide(straight), kept_end(&[0.0, 2.0])], 2),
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
fn the_surface_is_each_section_at_its_node() {
    // The point and the derivative along u, within the accuracy of a measurement.
    for s in surfaces() {
        for (j, (&v, section)) in s.loft().blend().nodes().iter().zip(s.loft().sections()).enumerate() {
            for k in 0..=8 {
                let u = f64::from(k) / 8.0;
                assert!(
                    same_vector(s.eval(u, v), section.point(u)),
                    "{s} section {j} at u = {u}"
                );
                assert!(
                    same_vector(s.derivatives(u, v, 2).at(1, 0), section.derivatives(u, 2)[1]),
                    "{s} section {j} along u at u = {u}"
                );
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
fn the_fourth_partials_follow_the_motion_and_keep_the_sections_at_the_nodes() {
    for s in surfaces() {
        assert!(s.has_fourth_derivatives());
        for (u, v) in [(0.3, 0.7), (0.8, 1.3), (0.5, 0.2), (0.1, 2.9)] {
            check_fourth_derivatives(&s, u, v);
        }
        for (&v, section) in s.loft().blend().nodes().iter().zip(s.loft().sections()) {
            let fourth = s.fourth_derivatives(0.37, v).expect("closed forms");
            assert_eq!(Some(fourth[NEXT_DERIVATIVE_ORDER]), section.fourth_derivative(0.37));
        }
    }
}

#[test]
fn the_offset_has_the_third_derivatives_of_the_points_moved_along_the_normal() {
    // A quarter of the unit radius of the meridian, clear of the centres of curvature.
    const DISTANCE: f64 = 0.25;
    for s in [torus_half(), torus_ring()] {
        let base = Surface::GuidedLoft(Arc::new(s));
        let offset = crate::OffsetSurface::on(base.clone(), DISTANCE).expect("the guides have fourth derivatives");
        for (u, v) in [(0.3, 0.7), (0.8, 1.3)] {
            check_surface_derivatives(&offset, u, v);
            assert!(same_vector(
                offset.eval(u, v),
                base.eval(u, v) + base.normal(u, v) * DISTANCE
            ));
        }
    }
}

#[test]
fn a_guide_without_a_fourth_derivative_keeps_the_loft_on_the_fit_path() {
    // A straight guide as a generator of an offset, which has no fourth partials.
    let line = PCurve::Line2(Line2::new(Vec2::ZERO, Vec2::Y));
    let on = Curve::Surface(Arc::new(SurfaceCurve::new(offset_cylinder(), line)));
    let loft = LoftSurface::new(vec![segment(0.0), segment(2.0)], LoftBlend::new(&[0.0, 2.0]));
    let start = LoftAnchor::Guide(guide(on, vec![0.0, 2.0]));
    let s = GuidedLoftSurface::new(loft, span(vec![start, kept_end(&[0.0, 2.0])], 2));
    check_surface_derivatives(&s, 0.3, 0.7);
    assert!(!s.has_fourth_derivatives());
    assert_eq!(s.fourth_derivatives(0.3, 0.7), None);
    assert!(!Surface::GuidedLoft(Arc::new(s)).carries_offset());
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
fn the_span_widths_in_v_are_those_of_the_spans_of_the_surface_and_the_same_from_the_cache() {
    // The width at v is the span of the spans over a region that contains it, in the span of the weights and in their
    // extensions beyond the nodes alike. The bounds of the guides mapped to v are kept per span of the weights: the
    // second answer, from the cache, and the answer of a surface built anew are the same values as the first, within
    // the accuracy of a measurement.
    for s in [torus_half(), quarter_among(&[0.0, 0.6], &[0.5, 0.2])] {
        // The finite spans of the weights, the nodes and their extensions.
        let weight = &s.loft().blend().weights()[0];
        let (from, to) = (weight.span_at(f64::NEG_INFINITY).1, weight.span_at(f64::INFINITY).0);
        let region = Box2::new(Vec2::new(0.0, from), Vec2::new(1.0, to));
        let (_, vs) = s.spans(region);
        assert!(vs.len() > 4, "{vs:?}");
        let fresh = || GuidedLoftSurface::new(s.loft().clone(), s.guidance().clone());
        for k in 0..80 {
            // Off the bounds: on a bound of a guide within the parameter resolution of a node the spans of the surface
            // hold one of the two, the span widths the other.
            let v = from + (to - from) * (f64::from(k) + 0.5) / 80.0;
            let at = vs.partition_point(|&b| b <= v);
            let (lo, hi) = (vs[at - 1], vs[at]);
            let width = s.span_widths(0.5, v).y;
            assert!(
                (width - (hi - lo)).abs() < 1e-9,
                "at {v}: {width} against [{lo}, {hi}] of {vs:?}"
            );
            assert!(same_value(s.span_widths(0.5, v).y, width), "at {v}, from the cache");
            assert!(same_value(fresh().span_widths(0.5, v).y, width), "at {v}, built anew");
        }
    }
}

#[test]
fn a_guide_runs_monotone_unless_it_turns_back_between_sections() {
    let blend = LoftBlend::new(&[0.0, 1.6, 4.0]);
    let along = |middle: f64| guide(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), vec![0.0, middle, 4.0]);
    assert_eq!(along(1.6).turns_back(&blend), None);
    assert!(along(4.5).turns_back(&blend).is_some());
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
fn the_description_names_sections_and_guides() {
    assert_eq!(torus_half().to_string(), "guided loft sections=2 guides=2");
    assert_eq!(torus_ring().to_string(), "guided loft sections=2 guides=1");
}

#[test]
fn a_quarter_turn_along_two_guides_is_the_quarter_of_the_ring_and_its_box_stays_close() {
    // The map stretches the chord of the sections, shortened where the loft cuts the corner, back out to the guides:
    // every point lies on the radial segment at the angle of the guides, and the box over the whole face, from pieces
    // of every span, stays near the box of the samples though the map turns by a quarter.
    let s = quarter_turn();
    let mut sampled = Box3::empty();
    for (u, v) in grid(&s) {
        let p = s.eval(u, v);
        let r = sqrt(p.x * p.x + p.y * p.y);
        let angle = pm_numerics::atan2(p.y, p.x);
        assert!(p.z.abs() < 1e-12, "({u}, {v}) in the plane");
        assert!((r - (1.0 + 2.0 * u)).abs() < 1e-12, "({u}, {v}) at the radius {r}");
        assert!(
            (angle - FRAC_PI_2 * v / 2.0).abs() < 1e-12,
            "({u}, {v}) at the angle {angle}"
        );
        sampled = sampled.union(&Box3::from_points([p]));
    }
    let b = s.bounding_box(s.defined_range());
    assert!(
        b.contains(sampled.min) && b.contains(sampled.max),
        "{b:?} holds {sampled:?}"
    );
    let ratio = (b.max - b.min).length() / (sampled.max - sampled.min).length();
    assert!(ratio < 2.0, "the box is {ratio} times the samples");
}

#[test]
fn the_joints_of_a_guide_lie_where_its_parameter_reaches_them() {
    // The chain runs from 0 to its length L over v in [0, 4], in proportion: its joints at 1 and 1 + π lie at
    // v = 4 s / L.
    let s = chained();
    let chain = chain_of_three();
    let (_, length) = chain.range();
    let joints = s.guidance().joints(s.loft().blend(), &[LINEAR_RESOLUTION]);
    assert_eq!(joints.len(), 2);
    for (v, at) in joints.iter().zip([1.0, 1.0 + PI]) {
        // Found by halving down to the parameter resolution.
        assert!((v - 4.0 * at / length).abs() < 1e-10, "{v} for the joint at {at}");
    }
    let guide = s.guidance().guides()[0];
    assert_eq!(guide.piece_at(s.loft().blend(), 0.5 * joints[0]), 0);
    assert_eq!(
        guide.piece_at(s.loft().blend(), joints[0]),
        1,
        "at a joint the piece that begins there"
    );
    assert_eq!(guide.piece_at(s.loft().blend(), 3.9), 2);
    // A guide of one piece, or one whose joints lie at the sections, has none.
    assert!(
        bulged()
            .guidance()
            .joints(bulged().loft().blend(), &[LINEAR_RESOLUTION])
            .is_empty()
    );
}

#[test]
fn the_surface_is_c1_at_a_joint_and_the_guides_alone_make_it_smooth_and_the_same_between() {
    let s = chained();
    let blend = s.loft().blend();
    let joints = s.guidance().joints(blend, &[LINEAR_RESOLUTION]);
    let bounds = [0.0, joints[0], joints[1], 4.0];
    for w in bounds.windows(2) {
        let alone = alone_at(&s, (w[0] + w[1]) / 2.0);
        for k in 0..=8 {
            let v = w[0] + (w[1] - w[0]) * f64::from(k) / 8.0;
            for u in [0.0, 0.4, 1.0] {
                assert!(
                    alone.eval(u, v).dist(s.eval(u, v)) < 1e-12,
                    "the same surface at ({u}, {v}) in [{}, {}]",
                    w[0],
                    w[1]
                );
            }
        }
        // Across the bounds of its part the surface of the piece alone is smooth.
        for &v in w {
            check_surface_derivatives(&alone, 0.3, v);
        }
    }
    // The surface with the whole chain: S_vv jumps at the joint of the line and the arc, from 0 to the curvature.
    let v = joints[0];
    let before = s.derivatives(0.0, v - 1e-9, 2).at(0, 2);
    let after = s.derivatives(0.0, v + 1e-9, 2).at(0, 2);
    assert!(before.dist(after) > 1e-2, "S_vv {before:?} against {after:?}");
}

#[test]
fn the_whole_guidance_of_a_part_is_that_of_the_loft_and_holds_the_sections_the_part_misses() {
    let s = chained();
    let blend = s.loft().blend();
    let joints = s.guidance().joints(blend, &[LINEAR_RESOLUTION]);
    let first = alone_at(&s, joints[0] / 2.0);
    let whole = GuidedLoftSurface::new(s.loft().clone(), first.guidance().whole());
    assert_eq!(first.guidance().whole(), *s.guidance(), "alone on a piece and back");
    assert_eq!(s.guidance().whole(), *s.guidance(), "a whole guidance stays as it is");
    // The part along the first line misses the last section, which the piece alone continued runs past; the whole
    // guidance holds it, as the loft without guides has it. Beside the node: the surface is the section at it exactly.
    let top = s.loft().sections()[1].point(0.0);
    let beside = 4.0 - 1e-6;
    assert!(first.eval(0.0, beside).dist(top) > 1.0, "the part beyond its range");
    assert!(
        whole.eval(0.0, beside).dist(top) < 1e-5,
        "the whole beside the last section"
    );
    for k in 0..=8 {
        let v = joints[0] * f64::from(k) / 8.0;
        assert!(
            whole.eval(0.4, v).dist(first.eval(0.4, v)) < 1e-12,
            "the same over the part at {v}"
        );
    }
}

#[test]
fn a_piece_alone_whose_map_has_a_pole_ends_the_domain_there() {
    // A line up the z axis to height 1, a quarter of the ellipse about (−3, 0, 1) with the half axes 3 along x and 1
    // along z, and a line along −x: the ellipse runs at different speeds at its ends, so its map has a pole, and its
    // surface alone ends in v before it.
    let up = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, 1.0, false);
    let ellipse = crate::ellipse::Ellipse::new(frame(Vec3::new(-3.0, 0.0, 1.0), -Vec3::Y, Vec3::X), 3.0, 1.0);
    let quarter = ChainPiece::new(Curve::Ellipse(ellipse), 0.0, FRAC_PI_2, false);
    let back = ChainPiece::new(
        Curve::Line(Line::new(Vec3::new(-3.0, 0.0, 2.0), -Vec3::X)),
        0.0,
        2.0,
        false,
    );
    let chain = CurveChain::new(vec![up, quarter, back], false);
    let (start, end) = chain.range();
    let top = chain.eval(end);
    let last = LoftSection::new(
        Curve::Line(Line::new(top, Vec3::X)),
        SectionMap::Affine {
            t_start: 0.0,
            t_end: 2.0 - top.x,
        },
    );
    let loft = LoftSurface::new(vec![segment(0.0), last], LoftBlend::new(&[0.0, 4.0]));
    let guide = LoftGuide {
        chain,
        parameters: vec![start, end],
        alone: None,
    };
    let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 4.0)]);
    let whole = GuidedLoftSurface::new(loft, span(vec![LoftAnchor::Guide(guide), kept], 2));
    let unbounded = Box2::new(Vec2::new(0.0, -1e6), Vec2::new(1.0, 1e6));
    let d = whole.domain(unbounded);
    assert_eq!(
        (d.range.min.y, d.range.max.y),
        (-1e6, 1e6),
        "the whole chain is regular everywhere"
    );
    let joints = whole.guidance().joints(whole.loft().blend(), &[LINEAR_RESOLUTION]);
    let alone = alone_at(&whole, (joints[0] + joints[1]) / 2.0);
    let d = alone.domain(unbounded);
    let (lo, hi) = (d.range.min.y, d.range.max.y);
    let cut = if lo > -1e6 {
        (lo, SurfaceSide::VMin)
    } else {
        (hi, SurfaceSide::VMax)
    };
    assert!((lo > -1e6) != (hi < 1e6), "one side cut: [{lo}, {hi}]");
    assert_eq!(d.limit(cut.1), Some(DomainLimit::Singular));
    assert!(
        !(joints[0]..=joints[1]).contains(&cut.0),
        "the pole lies beyond the piece: {}",
        cut.0
    );
    // Up to it the surface is finite.
    let inside = if cut.1 == SurfaceSide::VMin {
        cut.0 + 1e-3
    } else {
        cut.0 - 1e-3
    };
    assert!(alone.eval(0.5, inside).length().is_finite());
}

#[test]
fn a_guide_alone_on_a_line_or_an_arc_runs_along_that_curve() {
    let s = chained();
    let blend = s.loft().blend();
    let whole = s.guidance().guides()[0].clone();
    assert!(whole.curve().is_none(), "a chain of three pieces is no curve");
    let joints = whole.joints(blend, LINEAR_RESOLUTION);
    for (k, v) in [(0, joints[0] / 2.0), (1, (joints[0] + joints[1]) / 2.0), (2, 3.9)] {
        let alone = whole.alone_at(blend, v);
        assert_eq!(alone.alone, Some(k));
        let (curve, t0, t1) = alone.curve().expect("a line or an arc maps affinely");
        // The curve at its parameters at the sections is the piece continued to the sections, and in between where
        // the guide runs on it the curve is the guide.
        let followed = alone.followed();
        assert!(curve.eval(t0).dist(followed.eval(alone.parameters[0])) < 1e-12);
        assert!(curve.eval(t1).dist(followed.eval(alone.parameters[1])) < 1e-12);
        let t = whole.parameters[0] + (whole.parameters[1] - whole.parameters[0]) * v / 4.0;
        let along = t0 + (t1 - t0) * v / 4.0;
        assert!(
            curve.eval(along).dist(whole.chain.eval(t)) < 1e-12,
            "on piece {k} at v = {v}"
        );
    }
    // A chain of one curve along it is that curve.
    let bulge = bulged().guidance().guides()[0].clone();
    assert!(bulge.curve().is_some());
}

/// The guided lofts whose higher derivatives are bounded, each with a region within one span: two guides with a chord
/// that turns by a quarter, a ring guided once, a chain guide alone on its arc, a guide that misses a section, a guide
/// beside a kept end, four guides around a quarter and more anchors than the map carries.
fn bounded() -> Vec<(GuidedLoftSurface, Box2)> {
    let chained = chained();
    let joints = chained.guidance().joints(chained.loft().blend(), &[LINEAR_RESOLUTION]);
    let on_arc = (joints[0] + joints[1]) / 2.0;
    let near = |u: f64, v: f64, du: f64, dv: f64| Box2::new(Vec2::new(u, v), Vec2::new(u + du, v + dv));
    vec![
        (quarter_turn(), near(0.3, 0.4, 0.2, 0.3)),
        (torus_ring(), near(0.1, 0.5, 0.05, 0.3)),
        (alone_at(&chained, on_arc), near(0.2, on_arc - 0.1, 0.2, 0.2)),
        (three(), near(0.3, 0.4, 0.2, 0.3)),
        (bulged(), near(0.3, 0.4, 0.2, 0.3)),
        (
            quarter_among(&[0.0, FRAC_PI_2, PI, 1.5 * PI], &[1.0, 0.5, 0.8, 0.3]),
            near(0.3, 0.4, 0.2, 0.3),
        ),
        (doubled(&bulged()), near(0.3, 0.4, 0.2, 0.3)),
    ]
}

#[test]
fn the_bounds_of_the_higher_derivatives_hold_over_small_regions_and_whole_faces() {
    for (s, small) in bounded() {
        check_higher_derivative_bounds(&s, small);
        let b = s.higher_derivative_bounds(small).expect("bounds");
        assert!(b.fourth.iter().all(|x| x.is_finite()), "{s}: {b:?} within one span");
        // Over the whole face, across the nodes of the weights where they are cubic: coarse, but certified.
        check_higher_derivative_bounds(&s, s.defined_range());
    }
}

#[test]
fn the_enclosures_of_the_derivatives_hold_them_by_sign_and_shrink_with_the_region() {
    // Shrinkage through third order holds even for guides with no signed fourth derivative.
    for (s, small) in bounded() {
        check_enclosures_shrink(&s, small, 3);
    }
}

#[test]
fn a_turning_guide_preserves_the_sign_of_the_fourth_derivative() {
    // At fixed u this is the circle of radius 1 + 2u, with angle π v / 4.
    let s = quarter_turn();
    let centre = Vec2::new(0.5, 1.0);
    let half = Vec2::new(1.0, 1.0) * (1.0 / 1024.0);
    let region = Box2::new(centre - half, centre + half);
    let enclosure = s.derivative_enclosures(region).unwrap().at(0, 4);
    let rate = FRAC_PI_2 / 2.0;
    let factor = (rate * rate) * (rate * rate);
    for u in [region.min.x, centre.x, region.max.x] {
        for v in [region.min.y, centre.y, region.max.y] {
            let (sin, cos) = pm_numerics::sin_cos(rate * v);
            let fourth = Vec3::new(cos, sin, 0.0) * (factor * (1.0 + 2.0 * u));
            for (i, bound) in enclosure.iter().enumerate() {
                assert!(bound.lo() <= fourth.component(i) && fourth.component(i) <= bound.hi());
            }
        }
    }
    assert!(enclosure[0].lo() > 0.0 && enclosure[1].lo() > 0.0);
}

#[test]
fn a_guide_across_a_joint_of_its_chain_has_no_bounds_and_alone_on_a_piece_it_has() {
    // At the joint of the line and the arc the second derivatives of the surface jump.
    let s = chained();
    let joints = s.guidance().joints(s.loft().blend(), &[LINEAR_RESOLUTION]);
    let across = Box2::new(Vec2::new(0.2, joints[0] - 0.1), Vec2::new(0.4, joints[0] + 0.1));
    assert!(s.higher_derivative_bounds(across).is_none());
    let before = Box2::new(Vec2::new(0.2, joints[0] - 0.3), Vec2::new(0.4, joints[0] - 0.1));
    check_higher_derivative_bounds(&s, before);
}

/// How far the regions across a node of the weights or a joint of a guide reach to either side of it.
const ACROSS_A_JOINT: f64 = 0.05;

#[test]
fn the_spring_image_uses_one_signed_expansion_through_linear_weight_nodes() {
    use crate::{Line2, PCurve, SurfaceCurve};
    let loft = Surface::GuidedLoft(Arc::new(quarter_turn()));
    let line = PCurve::Line2(Line2::new(Vec2::X * 0.5, Vec2::Y));
    let image = Curve::Surface(Arc::new(SurfaceCurve::new(loft, line)));
    // A circular trace of radius two at angle πv/4 crosses both end nodes.
    let rate = FRAC_PI_2 / 2.0;
    for v in [0.0, 2.0] {
        let (a, b) = (v - ACROSS_A_JOINT, v + ACROSS_A_JOINT);
        let enclosure = image.derivative_enclosures(a, b).unwrap();
        for t in [a, v, b] {
            let (sin, cos) = pm_numerics::sin_cos(rate * t);
            let mut d = Vec3::new(cos, sin, 0.0) * 2.0;
            for box_d in &enclosure[..4] {
                d = Vec3::Z.cross(d) * rate;
                for (i, c) in box_d.iter().enumerate() {
                    assert!(c.lo() <= d.component(i) && d.component(i) <= c.hi());
                }
            }
        }
        assert!(enclosure[3].iter().all(|r| r.lo().is_finite() && r.hi().is_finite()));
    }
}

#[test]
fn both_end_sections_of_a_radial_loft_admit_one_expansion() {
    let loft = quarter_turn();
    for &v in loft.loft().blend().nodes() {
        let across = Box2::new(Vec2::new(0.25, v - ACROSS_A_JOINT), Vec2::new(0.75, v + ACROSS_A_JOINT));
        let separate = loft.higher_derivative_bounds(across).unwrap();
        assert!(separate.fourth.iter().all(|b| !b.is_finite()));
        let together = loft.tight_higher_derivative_bounds(across).unwrap();
        assert!(together.fourth.iter().all(|b| b.is_finite()));
        check_derivative_enclosures(&loft, across, 4);
    }
}

#[test]
fn a_guided_loft_has_no_enclosures_across_an_inner_node_or_a_joint_of_a_guide() {
    // Where a third derivative of the weights or of a guide may jump, the enclosures are empty (the contract of
    // `derivative_enclosures`); beside a joint of a guide they hold the derivatives.
    let mut nodes = 0;
    for (s, small) in bounded() {
        let inner = s.loft().blend().nodes();
        for &node in &inner[1..inner.len() - 1] {
            let across = Box2::new(
                Vec2::new(small.min.x, node - ACROSS_A_JOINT),
                Vec2::new(small.max.x, node + ACROSS_A_JOINT),
            );
            assert_eq!(s.derivative_enclosures(across), None, "{s} across the node {node}");
            nodes += 1;
        }
    }
    assert!(nodes > 0, "a guided loft of the tests with an inner node");
    let s = chained();
    let joints = s.guidance().joints(s.loft().blend(), &[LINEAR_RESOLUTION]);
    let across = Box2::new(Vec2::new(0.2, joints[0] - 0.1), Vec2::new(0.4, joints[0] + 0.1));
    assert_eq!(s.derivative_enclosures(across), None);
    let before = Box2::new(Vec2::new(0.2, joints[0] - 0.3), Vec2::new(0.4, joints[0] - 0.1));
    check_derivative_enclosures(&s, before, 4);
}

#[test]
fn a_guided_loft_is_approximated_with_the_fourth_order() {
    for (s, small) in bounded() {
        let name = s.to_string();
        let surface = Surface::GuidedLoft(Arc::new(s));
        let ratios = shrinking(&surface, small, 3, 4);
        // The surfaces of the tests are a few millimetres wide: a region of 1 mm is a good part of one.
        let millimetre = millimetre_region(&surface, small.center());
        let tenth = scaled(millimetre, 0.1);
        let (a, b) = (
            check_approximation(&surface, millimetre),
            check_approximation(&surface, tenth),
        );
        println!(
            "{name}: over 1 mm × 1 mm the position within {:.2e} mm (sampled {:.2e} mm), over 0.1 mm × 0.1 mm {:.2e} \
             mm (sampled {:.2e} mm), the normal there within {:.2e}; per halving {ratios:.1?}",
            a.deviation.position.value(),
            sampled_deviation(&surface, &a),
            b.deviation.position.value(),
            sampled_deviation(&surface, &b),
            b.deviation.normal_angle.value()
        );
        assert!(
            b.deviation.position.value() < a.deviation.position.value() / 1e3,
            "{name}: {:?}",
            b.deviation
        );
    }
}

/// The time of the bounds and of an approximation of guided lofts, for the report of their cost; run with
/// `--nocapture` to see it. Nothing is asserted about the time, which depends on the machine.
#[test]
fn the_cost_of_the_bounds_of_a_guided_loft() {
    for (s, small) in bounded() {
        let name = s.to_string();
        let count = 200;
        let start = std::time::Instant::now();
        for k in 0..count {
            let shift = Vec2::new(0.0, 0.1 * f64::from(k) / f64::from(count));
            let r = Box2::new(small.min + shift, small.max + shift);
            assert!(s.higher_derivative_bounds(r).is_some());
        }
        let bounds = start.elapsed().as_secs_f64() / f64::from(count);
        let surface = Surface::GuidedLoft(Arc::new(s));
        let start = std::time::Instant::now();
        for k in 0..count {
            let shift = Vec2::new(0.0, 0.1 * f64::from(k) / f64::from(count));
            let r = Box2::new(small.min + shift, small.max + shift);
            assert!(surface.approximate(r).is_some());
        }
        let approximation = start.elapsed().as_secs_f64() / f64::from(count);
        println!(
            "{name}: bounds {:.1} µs, approximation {:.1} µs",
            bounds * 1e6,
            approximation * 1e6
        );
    }
}

#[test]
fn the_derivatives_of_each_order_are_those_of_the_highest() {
    // The jets of a lower order are the special case; the places they compute are those of the jets of the highest,
    // within the accuracy of a measurement.
    for s in surfaces() {
        for (u, v) in grid(&s) {
            let all = s.derivatives(u, v, MAX_DERIVATIVE_ORDER);
            for order in 0..MAX_DERIVATIVE_ORDER {
                let d = s.derivatives(u, v, order);
                for i in 0..=order {
                    for j in 0..=order - i {
                        assert!(
                            same_vector(d.at(i, j), all.at(i, j)),
                            "{s} ({i}, {j}) of order {order} at ({u}, {v}): {:?} against {:?}",
                            d.at(i, j),
                            all.at(i, j)
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn the_enclosures_of_the_first_order_together_are_each_as_its_own_method_gives() {
    for s in surfaces() {
        let whole = s.defined_range();
        let (lo, hi) = (whole.min, whole.max);
        let level = lo.y + (hi.y - lo.y) * 0.3;
        let regions = [
            whole,
            Box2::new(lo + (hi - lo) * 0.4, lo + (hi - lo) * 0.45),
            Box2::new(lo, lo + (hi - lo) * 0.5),
            Box2::new(Vec2::new(lo.x, level), Vec2::new(hi.x, level)),
        ];
        for region in regions {
            let together = s.first_order_enclosures(region);
            // The same values within the accuracy of a measurement.
            assert!(
                same_box3(&together.space, &s.bounding_box(region)),
                "{s} over {region:?}"
            );
            assert!(
                same_oriented_box(&together.oriented, &s.oriented_box(region)),
                "{s} over {region:?}"
            );
            assert!(same_cone(&together.cone, &s.normal_cone(region)), "{s} over {region:?}");
            assert!(
                same_derivative_bounds(together.derivatives, s.derivative_bounds(region)),
                "{s} over {region:?}"
            );
        }
    }
}

#[test]
fn the_rows_and_columns_kept_per_range_give_the_bounds_of_a_surface_that_kept_none() {
    // The nodes of a subdivision share their ranges of v along u and of u along v: asked across a grid of regions, the
    // kept motion, enclosures, turns and ranges of the sections are those a fresh surface computes for each region
    // alone, within the accuracy of a measurement.
    for s in surfaces() {
        let whole = s.defined_range();
        let (lo, hi) = (whole.min, whole.max);
        let at = |i: usize, j: usize, n: usize| {
            let x = |k: usize| lo.x + (hi.x - lo.x) * k as f64 / n as f64;
            let y = |k: usize| lo.y + (hi.y - lo.y) * k as f64 / n as f64;
            Box2::new(Vec2::new(x(i), y(j)), Vec2::new(x(i + 1), y(j + 1)))
        };
        let kept = s.clone();
        for n in [2, 5] {
            for j in 0..n {
                for i in 0..n {
                    let region = at(i, j, n);
                    let fresh = GuidedLoftSurface::new(s.loft().clone(), s.guidance().clone());
                    let (a, b) = (
                        kept.higher_derivative_bounds(region),
                        fresh.higher_derivative_bounds(region),
                    );
                    assert!(
                        same_higher_derivative_bounds(a, b),
                        "{s} over {region:?}: {a:?} against {b:?}"
                    );
                    // Each axis has its own key. Combining the stored terms must reproduce every entry of
                    // the bounds computed directly from the loft, including across interpolation nodes.
                    let sections = kept
                        .columns
                        .terms
                        .get((total_order_key(region.min.x), total_order_key(region.max.x)))
                        .expect("column visited")
                        .expect("bounded sections");
                    let weights = kept
                        .rows
                        .weights
                        .get((total_order_key(region.min.y), total_order_key(region.max.y)))
                        .expect("row visited");
                    let direct = s
                        .loft()
                        .relative_derivative_bounds(region, |j| s.anchor[j])
                        .expect("bounded loft");
                    let values = |row: [UpperBound; 5]| row.map(|b| b.value());
                    assert_eq!(weights.relative_bounds(&sections).map(values), direct.map(values));
                    let fresh = GuidedLoftSurface::new(s.loft().clone(), s.guidance().clone());
                    let (a, b) = (
                        kept.first_order_enclosures(region),
                        fresh.first_order_enclosures(region),
                    );
                    assert!(
                        same_first_order_enclosures(&a, &b),
                        "{s} over {region:?}: {a:?} against {b:?}"
                    );
                }
            }
        }
    }
}

/// The heights of the sections of [`guided_by_data_beyond_its_anchors`] and the parameters of its guide there: unevenly
/// spaced against the nodes of the loft, so that the run of the guide over v is curved and so is its extension.
const UNEVEN_HEIGHTS: [f64; 3] = [0.0, 0.5, 2.0];

/// How far the data of the guide of [`guided_by_data_beyond_its_anchors`] reach beyond its anchors at each end.
const DATA_BEYOND_ANCHORS: f64 = 0.5;

/// How far beyond the held side the test evaluates: far beyond the parameter resolution.
const BEYOND_THE_HELD_SIDE: f64 = 1e-6;

/// The data of the vertical line through the origin over z in [−0.5, 2.5], bounded where they end for the reason
/// `limit`, its parameter (z + 0.5) · `speed`.
fn data_line(speed: f64, limit: DomainLimit) -> Curve {
    let length = UNEVEN_HEIGHTS[2] - UNEVEN_HEIGHTS[0] + 2.0 * DATA_BEYOND_ANCHORS;
    let origin = Vec3::new(0.0, 0.0, UNEVEN_HEIGHTS[0] - DATA_BEYOND_ANCHORS);
    let points: [Vec3; 6] = std::array::from_fn(|k| origin + Vec3::Z * (length * k as f64 / 5.0));
    let data = crate::NurbsCurve::from_c2_quintics(&[0.0, length * speed], &[points], None)
        .expect("regular")
        .bounded([limit; 2]);
    Curve::Nurbs(std::sync::Arc::new(data))
}

/// The guide along [`data_line`], whose data end with [`DomainLimit::EndOfData`].
fn guide_on_data(speed: f64) -> LoftAnchor {
    let parameters = UNEVEN_HEIGHTS
        .iter()
        .map(|&z| (z + DATA_BEYOND_ANCHORS) * speed)
        .collect();
    LoftAnchor::Guide(guide(data_line(speed, DomainLimit::EndOfData), parameters))
}

/// The guide along the vertical line through (`x`, 0, 0), which goes on without end.
fn guide_on_line(x: f64) -> LoftAnchor {
    let line = Curve::Line(Line::new(Vec3::new(x, 0.0, 0.0), Vec3::Z));
    LoftAnchor::Guide(guide(line, UNEVEN_HEIGHTS.to_vec()))
}

/// The segments at the heights of [`UNEVEN_HEIGHTS`] on the nodes 0, 1, 2 with `start` and `end` at their ends.
fn between_anchors(start: LoftAnchor, end: LoftAnchor) -> GuidedLoftSurface {
    let loft = LoftSurface::new(
        UNEVEN_HEIGHTS.iter().map(|&z| segment(z)).collect(),
        LoftBlend::new(&[0.0, 1.0, 2.0]),
    );
    GuidedLoftSurface::new(loft, span(vec![start, end], 3))
}

/// The loft of [`between_anchors`] with its start guided along data ([`guide_on_data`]), its end kept: the guide is
/// evaluated beyond its anchors as far as its data reach.
fn guided_by_data_beyond_its_anchors() -> GuidedLoftSurface {
    between_anchors(guide_on_data(1.0), kept_end(&UNEVEN_HEIGHTS))
}

#[test]
fn a_guided_loft_is_held_where_its_guide_ends_beyond_its_anchors() {
    // The general case: the surface just within the held side evaluates, just beyond it the guide is evaluated beyond
    // its data. The run of the guide is curved over the nodes, uneven against the heights, and runs on beyond them
    // along its tangent, the extension of weights with natural ends: the side lies where it reaches the end of the
    // data there.
    let s = guided_by_data_beyond_its_anchors();
    let held = s.held_at_ends(Box2::unbounded());
    assert!(held.min.y.is_finite() && held.max.y.is_finite(), "{held:?}");
    for v in [held.min.y, held.max.y] {
        let _ = s.derivatives(0.5, v, 2);
    }
}

#[test]
fn the_domain_of_a_guided_loft_ends_where_the_data_of_its_guide_do() {
    let s = guided_by_data_beyond_its_anchors();
    let held = s.held_at_ends(Box2::unbounded());
    let (lo, hi) = (held.min.y, held.max.y);
    let over = |from: f64, to: f64| s.domain(Box2::new(Vec2::new(0.0, from), Vec2::new(1.0, to)));
    let limits = |d: &crate::Domain| [d.limit(SurfaceSide::VMin), d.limit(SurfaceSide::VMax)];
    // Beyond both ends: the domain is what the surface is evaluated over, and the data are the reason.
    let wide = over(lo - 1.0, hi + 1.0);
    assert_eq!((wide.range.min.y, wide.range.max.y), (lo, hi));
    assert_eq!(limits(&wide), [Some(DomainLimit::EndOfData); 2]);
    // Up to the ends the request is whole, also where it passes one within the parameter resolution.
    for (from, to) in [(0.0, 2.0), (lo, hi), (lo.next_down(), hi.next_up())] {
        let d = over(from, to);
        assert_eq!((d.range.min.y, d.range.max.y), (from, to));
        assert_eq!(limits(&d), [None, None]);
    }
    // Wholly beyond an end nothing is left, for the same reason.
    let beyond = over(hi + 1.0, hi + 2.0);
    assert!(beyond.range.is_empty(), "{beyond:?}");
    assert_eq!(beyond.limit(SurfaceSide::VMax), Some(DomainLimit::EndOfData));
    // A path that leaves across the end stops there instead of asking for a point beyond it.
    let surface = Surface::GuidedLoft(std::sync::Arc::new(s));
    let up = surface.derivatives(0.5, 2.0, 1).at(0, 1).normalized().expect("regular");
    assert_eq!(
        surface.geodesic(Vec2::new(0.5, 2.0), up, 5.0),
        Err(DomainLimit::EndOfData)
    );
}

#[test]
fn the_domain_of_a_guided_loft_has_the_ends_and_the_reasons_of_that_of_its_guide() {
    let wide = Box2::new(Vec2::new(0.0, -1e3), Vec2::new(1.0, 1e3));
    // Data that end where their curve folds: the loft ends there as well, and for that reason.
    let parameters = UNEVEN_HEIGHTS.iter().map(|&z| z + DATA_BEYOND_ANCHORS).collect();
    let folds = LoftAnchor::Guide(guide(data_line(1.0, DomainLimit::Folds), parameters));
    let d = between_anchors(folds, kept_end(&UNEVEN_HEIGHTS)).domain(wide);
    let at_data = guided_by_data_beyond_its_anchors().domain(wide);
    assert_eq!(d.range, at_data.range);
    assert_eq!(d.limit(SurfaceSide::VMin), Some(DomainLimit::Folds));
    assert_eq!(d.limit(SurfaceSide::VMax), Some(DomainLimit::Folds));

    // A curve on an extrusion of the same data, in its parameter plane one quintic piece over t in [0, 1] whose second
    // control point lies at the end of the data already and which reaches that end at t = 1: at t it lies at the share
    // 1 − (1 − t)⁵ of the data, and it goes on along that end by t to the side. The held range of the curve, proven over boxes of these control points, stops short of
    // t = 1. The domain does not, and the loft is evaluated up to it.
    const LAST_NODE: f64 = 0.4;
    let data = data_line(1.0, DomainLimit::EndOfData);
    let length = data.domain(-1e3, 1e3).range.expect("the data").hi();
    let extrusion = Surface::Extrusion(std::sync::Arc::new(crate::ExtrusionSurface::new(data, Vec3::Y)));
    let along = [0.0, length, length, length, length, length];
    let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(along[k], k as f64 / 5.0));
    let slowing = crate::NurbsCurve2::from_c2_quintics(&[0.0, 1.0], &[points], None)
        .expect("regular")
        .bounded([DomainLimit::EndOfData; 2]);
    let pcurve = crate::PCurve::Nurbs2(std::sync::Arc::new(slowing));
    let slowing = Curve::Surface(std::sync::Arc::new(crate::SurfaceCurve::new(extrusion, pcurve)));
    let parameters = vec![0.0, LAST_NODE / 2.0, LAST_NODE];
    let heights: Vec<f64> = parameters.iter().map(|&t| slowing.eval(t).z).collect();
    let loft = LoftSurface::new(
        heights.iter().map(|&z| segment(z)).collect(),
        LoftBlend::new(&[0.0, 1.0, 2.0]),
    );
    let guided = guide(slowing, parameters);
    let run = guided.run(loft.blend());
    let s = GuidedLoftSurface::new(loft, span(vec![LoftAnchor::Guide(guided), kept_end(&heights)], 3));
    let d = s.domain(wide);
    let end = d.range.max.y;
    assert!(
        pm_numerics::same_parameter(run.eval(end), 1.0),
        "{end}: {}",
        run.eval(end)
    );
    assert_eq!(d.limit(SurfaceSide::VMax), Some(DomainLimit::EndOfData));
    let held = s.held_at_ends(Box2::unbounded()).max.y;
    assert!(
        held < end - BEYOND_THE_HELD_SIDE,
        "held up to {held}, defined up to {end}"
    );
    // Up to its end the loft is evaluated, beyond the held range too.
    for v in [held, (held + end) / 2.0, end] {
        let _ = s.derivatives(0.5, v, 2);
    }
}

/// The parameter of the guide of [`guide_on_data`] per millimetre in the test of the ends of a steep run: a hundred
/// times that of z, so that the parameter resolution in v is a hundred times that of the guide at its start.
const STEEP: f64 = 100.0;

#[test]
fn a_guided_loft_is_evaluated_within_the_parameter_resolution_of_the_end_of_a_guide_with_a_steep_run() {
    for speed in [1.0, STEEP] {
        let s = between_anchors(guide_on_data(speed), kept_end(&UNEVEN_HEIGHTS));
        let held = s.held_at_ends(Box2::unbounded());
        let (lo, hi) = (held.min.y, held.max.y);
        // At the ends and beyond them by nine tenths of the resolution of v, the last place that counts as the end.
        let beyond = |v: f64| 0.9 * pm_numerics::parameter_resolution_at(v);
        for (end, v) in [(lo, lo), (lo, lo - beyond(lo)), (hi, hi), (hi, hi + beyond(hi))] {
            let at = s.derivatives(0.5, v, 2);
            assert!(at.at(0, 0).dist(s.eval(0.5, end)) <= LINEAR_RESOLUTION, "v = {v}");
            let place = Box2::from_point(Vec2::new(0.5, v));
            assert!(s.domain(place).is_whole(place), "v = {v} is the end of the domain");
        }
    }
}

#[test]
fn the_defined_region_of_a_piece_alone_is_the_part_of_the_loft_its_data_reach_over() {
    // The z axis from 0 to 2, its lower half a line, its upper half data that end at both sides of it.
    let half = 1.0;
    let points: [Vec3; 6] = std::array::from_fn(|k| Vec3::Z * (half + half * k as f64 / 5.0));
    let data = crate::NurbsCurve::from_c2_quintics(&[0.0, half], &[points], None)
        .expect("regular")
        .bounded([DomainLimit::EndOfData; 2]);
    let lower = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::Z)), 0.0, half, false);
    let upper = ChainPiece::new(Curve::Nurbs(std::sync::Arc::new(data)), 0.0, half, false);
    let guide = LoftGuide {
        chain: CurveChain::new(vec![lower, upper], false),
        parameters: UNEVEN_HEIGHTS.to_vec(),
        alone: None,
    };
    let whole = between_anchors(LoftAnchor::Guide(guide.clone()), kept_end(&UNEVEN_HEIGHTS));
    let range = whole.defined_range();
    // Where the guide passes from the line to the data: the joint is smooth, so none of the loft.
    let joint = parameter_of(&guide.run(whole.loft().blend()), half, range.min.y, range.max.y);
    // The line alone goes on without end: nothing is cut.
    let line = alone_at(&whole, joint / 2.0);
    assert_eq!(line.defined_region(), Some(range));
    // The data alone: from the joint to the end of the loft, and every search over that region is evaluated.
    let data = alone_at(&whole, (joint + range.max.y) / 2.0);
    let region = data.defined_region().expect("a loft has one");
    assert!((region.min.y - joint).abs() < 1e-9, "{region:?}, joint {joint}");
    assert_eq!((region.min.x, region.max), (range.min.x, range.max));
    assert_eq!(data.domain(range).range, region);
    let boxes = data.span_boxes(region);
    for uv in [region.min, region.center(), region.max] {
        let p = data.eval(uv.x, uv.y);
        assert!(
            boxes.iter().any(|b| b.expanded(LINEAR_RESOLUTION).contains(p)),
            "{uv:?}"
        );
    }
}

#[test]
fn the_domain_of_a_guided_loft_is_that_of_the_guide_that_ends_first_and_unbounded_without_one() {
    let wide = Box2::new(Vec2::new(0.0, -1e6), Vec2::new(1.0, 1e6));
    // The segments run from x = 0 to x = 2.
    let end = 2.0;
    // Two guides that go on without end, and one beside a kept vertex: nothing cuts the request.
    for open in [
        between_anchors(guide_on_line(0.0), guide_on_line(end)),
        between_anchors(guide_on_line(0.0), kept_end(&UNEVEN_HEIGHTS)),
    ] {
        let d = open.domain(wide);
        assert_eq!(d.range, wide, "{open}");
        assert!(
            SurfaceSide::ALL.into_iter().all(|side| d.limit(side).is_none()),
            "{d:?}"
        );
        let _ = open.derivatives(0.5, 10.0, 2);
    }
    // One of the two on data that end: the domain is theirs, whichever of the two ends of the segments they guide.
    let alone = guided_by_data_beyond_its_anchors().domain(wide);
    let beside = between_anchors(guide_on_data(1.0), guide_on_line(end)).domain(wide);
    assert_eq!(beside, alone);
    assert!(
        beside.range.min.y > wide.min.y && beside.range.max.y < wide.max.y,
        "{beside:?}"
    );
    assert_eq!(beside.limit(SurfaceSide::VMin), Some(DomainLimit::EndOfData));
    assert_eq!(beside.limit(SurfaceSide::VMax), Some(DomainLimit::EndOfData));
}

#[test]
#[should_panic(expected = "beyond an end it is not continued at")]
fn a_guided_loft_beyond_where_its_guide_ends_is_a_violated_precondition() {
    let s = guided_by_data_beyond_its_anchors();
    let held = s.held_at_ends(Box2::unbounded());
    let _ = s.eval(0.5, held.max.y + BEYOND_THE_HELD_SIDE);
}
