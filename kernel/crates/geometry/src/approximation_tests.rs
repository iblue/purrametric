//! The approximation of surfaces by polynomial patches with certified bounds ([`Surface::approximate`]) and the bounds
//! of the higher derivatives it rests on, per type: the bounds hold at dense samples, they shrink with the region with
//! the order the certificate promises, exact cases are exact, and nothing is given where nothing can be certified.

use std::f64::consts::{PI, TAU};
use std::hash::Hasher;
use std::sync::Arc;
use std::time::Instant;

use pm_numerics::{Box2, StableHasher, UpperBound, Vec2, Vec3, parameter_resolution_at};

use crate::approximation::{HigherDerivativeBounds, TaylorTerm, finite_order, summed_taylor};
use crate::derivatives::SurfaceDerivatives;
use crate::test_support::{
    check_approximation, check_approximation_at, check_curve_bounds_to_fourth, check_derivative_enclosures,
    check_enclosures_shrink, check_higher_derivative_bounds, check_partial_bounds, falling_by, same_value, shrinking,
};
use crate::{
    Approximation, BlendSurface, ChainPiece, Circle, Circle2, Curve, CurveChain, CurveEval, Cylinder, Ellipse,
    ExtrusionSurface, Frame, Frame2, GuidedLoftSurface, KnotVector, Line, Line2, LoftAnchor, LoftBlend, LoftGuidance,
    LoftGuide, LoftSection, LoftSurface, NurbsCurve, NurbsSurface, PCurve, Plane, SectionMap, Sphere, StretchMap,
    Surface, SurfaceCurve, SurfaceEval, SweepSurface, Torus, Twist,
};

fn region(u0: f64, u1: f64, v0: f64, v1: f64) -> Box2 {
    Box2::new(Vec2::new(u0, v0), Vec2::new(u1, v1))
}

/// A clamped knot vector of `degree` over [0, 1] with the inner knots `inner`.
pub(crate) fn clamped(degree: usize, inner: &[f64]) -> Arc<KnotVector> {
    let mut k = vec![0.0; degree + 1];
    k.extend_from_slice(inner);
    k.extend(std::iter::repeat_n(1.0, degree + 1));
    Arc::new(KnotVector::new(degree, k, false).expect("valid knots"))
}

pub(crate) fn circle(z: f64, radius: f64) -> Curve {
    Curve::Circle(Circle::new(
        Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, Vec3::X).expect("a frame"),
        radius,
    ))
}

/// A cubic curve in the plane z = 0 with two knot intervals, not rational.
pub(crate) fn cubic_profile() -> NurbsCurve {
    let points = vec![
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(1.0, 2.0, 0.0),
        Vec3::new(3.0, 2.5, 0.0),
        Vec3::new(4.0, 0.5, 0.0),
        Vec3::new(6.0, 1.0, 0.0),
    ];
    NurbsCurve::new(clamped(3, &[0.5]), points, Vec::new()).expect("a regular cubic")
}

/// A loft through a circle, an ellipse and a circle under a cubic map: 30 mm high, about 10 mm wide.
pub(crate) fn loft() -> LoftSurface {
    let whole = SectionMap::Affine {
        t_start: 0.0,
        t_end: TAU,
    };
    let ellipse = Curve::Ellipse(Ellipse::new(
        Frame::new(Vec3::new(0.5, 0.0, 12.0), Vec3::Z, Vec3::X).expect("a frame"),
        6.0,
        4.0,
    ));
    let bent = SectionMap::Hermite {
        t_start: 0.0,
        t_end: TAU,
        slope_start: 1.5 * TAU,
        slope_end: 0.75 * TAU,
    };
    LoftSurface::new(
        vec![
            LoftSection::new(circle(0.0, 5.0), whole),
            LoftSection::new(ellipse, whole),
            LoftSection::new(circle(30.0, 4.5), bent),
        ],
        LoftBlend::new(&[0.0, 1.0, 2.0]),
    )
}

/// A bicubic wave over [0, 1]² with two knot intervals in u and one in v.
pub(crate) fn wave() -> NurbsSurface {
    let mut points = Vec::new();
    for i in 0..5 {
        for j in 0..4 {
            points.push(Vec3::new(
                i as f64 * 2.0,
                j as f64 * 3.0,
                ((i * 7 + j * 3) % 5) as f64 - 2.0,
            ));
        }
    }
    NurbsSurface::new(clamped(3, &[0.5]), clamped(3, &[]), points, Vec::new()).expect("a regular wave")
}

/// A quarter of the cylinder of radius 2 about z with two knot intervals in v, rational in u.
pub(crate) fn rational_quarter() -> NurbsSurface {
    let arc = [
        Vec3::new(2.0, 0.0, 0.0),
        Vec3::new(2.0, 2.0, 0.0),
        Vec3::new(0.0, 2.0, 0.0),
    ];
    let (mut points, mut weights) = (Vec::new(), Vec::new());
    for (i, p) in arc.iter().enumerate() {
        for z in [0.0, 1.0, 2.0, 3.0, 4.0] {
            points.push(*p + Vec3::new(0.0, 0.0, z));
            weights.push(if i == 1 { std::f64::consts::FRAC_1_SQRT_2 } else { 1.0 });
        }
    }
    NurbsSurface::new(clamped(2, &[]), clamped(3, &[0.5]), points, weights).expect("a regular cylinder")
}

/// The round of radius 1 of the rim of radius 5 of a cylinder (about z, its top at z = 3) over the first two radians: a
/// blend surface fitted over its range, as data ([`crate::test_support::blend_fixtures`]).
pub(crate) fn rim_round() -> BlendSurface {
    crate::test_support::blend_fixtures::rim_round()
}

/// A ring: the circle of radius 1 in the plane y = 0 about (5, 0, 0), swept around the circle of radius 5 about z
/// and twisted by 0.3 per unit of length.
pub(crate) fn twisted_ring() -> SweepSurface {
    let profile = Curve::Circle(Circle::new(
        Frame::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Y, Vec3::X).expect("a frame"),
        1.0,
    ));
    SweepSurface::new(profile, circle(0.0, 5.0), Vec3::Z, 0.0, Twist::Rate(0.3))
}

/// The segment from (0, 0, 0) to (2, 0, 0) and the same 2 above, its start guided along the half circle that bulges
/// out to x = −1 halfway, its end kept: the segment tilts.
pub(crate) fn tilted_segment() -> GuidedLoftSurface {
    let frame = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, Vec3::Z).expect("a frame");
    segment_guided_along(Curve::Circle(Circle::new(frame, 1.0)))
}

/// [`tilted_segment`] with its start guided along `arc` over [π, 2π], which runs from (0, 0, 0) to (0, 0, 2).
fn segment_guided_along(arc: Curve) -> GuidedLoftSurface {
    segment_guided_by(CurveChain::single(arc, PI, TAU), vec![PI, TAU])
}

/// The segments of [`tilted_segment`] with their start guided along `chain`, which meets them at `parameters`.
fn segment_guided_by(chain: CurveChain, parameters: Vec<f64>) -> GuidedLoftSurface {
    let map = SectionMap::Affine {
        t_start: 0.0,
        t_end: 2.0,
    };
    let piece = |z: f64| LoftSection::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::X)), map);
    let loft = LoftSurface::new(vec![piece(0.0), piece(2.0)], LoftBlend::new(&[0.0, 2.0]));
    let guide = LoftGuide {
        chain,
        parameters,
        alone: None,
    };
    let kept = LoftAnchor::Kept(vec![Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 0.0, 2.0)]);
    GuidedLoftSurface::new(
        loft,
        LoftGuidance::Span {
            anchors: vec![LoftAnchor::Guide(guide), kept],
            normals: vec![Vec3::Z, Vec3::Z],
            between: [0, 1],
            fractions: [0.0, 1.0],
            map: StretchMap::Affine,
        },
    )
}

/// One surface of every type that has approximations, with the range over which its regions are drawn and whether it
/// has bounds of its higher derivatives there: a bicubic NURBS surface (across its knots), a rational one (across its
/// knot, by the rule of Leibniz on its weights), extrusions of a conic and of a cubic, a blend, a sweep, a loft and a guided loft.
fn every_type() -> Vec<(&'static str, Surface, Box2, bool)> {
    vec![
        (
            "bicubic NURBS",
            Surface::Nurbs(Arc::new(wave())),
            region(0.0, 1.0, 0.0, 1.0),
            true,
        ),
        (
            "rational NURBS",
            Surface::Nurbs(Arc::new(rational_quarter())),
            region(0.0, 1.0, 0.0, 1.0),
            true,
        ),
        (
            "extrusion of a circle",
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle(0.0, 5.0), Vec3::Z))),
            region(0.0, 6.0, -2.0, 3.0),
            true,
        ),
        (
            "extrusion of a cubic",
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(
                Curve::Nurbs(Arc::new(cubic_profile())),
                Vec3::new(0.0, 0.6, 0.8),
            ))),
            region(0.0, 1.0, -2.0, 3.0),
            true,
        ),
        (
            "blend",
            Surface::Blend(Arc::new(rim_round())),
            region(0.0, 2.0, -1.0, 1.0),
            true,
        ),
        (
            "sweep",
            Surface::Sweep(Arc::new(twisted_ring())),
            region(0.0, TAU, 0.0, TAU),
            true,
        ),
        (
            "loft",
            Surface::Loft(Arc::new(loft())),
            region(0.0, 1.0, 0.0, 2.0),
            true,
        ),
        (
            "guided loft",
            Surface::GuidedLoft(Arc::new(tilted_segment())),
            region(0.0, 1.0, 0.0, 2.0),
            true,
        ),
    ]
}

/// The seed of the regions the tests of the bounds draw: any fixed number, fixed so that every run checks the same
/// regions, the hexadecimal digits of the year the tests were written.
const REGION_SEED: u64 = 0x2026;

/// The regions drawn per surface: enough sizes and places that a bound that fails somewhere fails in one of them.
const REGIONS: u64 = 64;

/// The halvings from the half of the range of a surface down to the smallest region drawn, 1/64 of it.
const REGION_HALVINGS: u64 = 5;

/// The samples per direction at which an approximation over a drawn region is checked, 64² = 4,096 in all: dense
/// enough to find the largest deviation of a bicubic remainder between its extremes.
const DENSE_SAMPLES: usize = 64;

/// The region `k` drawn from `seed` within `range`: per direction a width of 1/2 to 1/64 of the range (halved 0 to
/// [`REGION_HALVINGS`] times), at a place drawn evenly where it fits. Deterministic: the draws are hashes of the seed,
/// the region and the coordinate ([`StableHasher`]).
fn drawn_region(range: Box2, seed: u64, k: u64) -> Box2 {
    let draw = |coordinate: u64| {
        let mut h = StableHasher::new();
        for word in [seed, k, coordinate] {
            h.write_u64(word);
        }
        h.finish()
    };
    // The 53 high bits of a hash as a fraction in [0, 1), exact in a double.
    let fraction = |bits: u64| (bits >> 11) as f64 / (1_u64 << 53) as f64;
    let size = range.max - range.min;
    let side = |axis: u64| {
        let halvings = draw(axis) % (REGION_HALVINGS + 1);
        let width = size.component(axis as usize) * 0.5 / (1_u64 << halvings) as f64;
        let lo =
            range.min.component(axis as usize) + (size.component(axis as usize) - width) * fraction(draw(2 + axis));
        (lo, lo + width)
    };
    let ((u0, u1), (v0, v1)) = (side(0), side(1));
    region(u0, u1, v0, v1)
}

/// K1: over [`REGIONS`] regions drawn per type, the approximation holds its bounds at 4,096 points each (position,
/// first derivatives, normal, second derivatives, least normal and cone of the normals), and the bounds of the third
/// and fourth derivatives hold where the type has them.
#[test]
fn bounds_hold_on_dense_samples() {
    for (name, s, range, higher) in every_type() {
        for k in 0..REGIONS {
            let r = drawn_region(range, REGION_SEED, k);
            assert!(s.approximate(r).is_some(), "{name}: no approximation over {r:?}");
            check_approximation_at(&s, r, DENSE_SAMPLES - 1);
            assert_eq!(s.higher_derivative_bounds(r).is_some(), higher, "{name} over {r:?}");
        }
    }
}

#[test]
fn the_higher_bounds_of_every_type_hold_their_derivatives() {
    let l = loft();
    check_higher_derivative_bounds(&l, region(0.1, 0.3, 0.2, 0.7));
    check_higher_derivative_bounds(&l, region(0.0, 1.0, 0.0, 2.0));
    check_higher_derivative_bounds(&l, region(0.6, 0.9, 1.2, 1.9));
    let extrusion = ExtrusionSurface::new(Curve::Nurbs(Arc::new(cubic_profile())), Vec3::Z);
    check_higher_derivative_bounds(&extrusion, region(0.1, 0.4, -2.0, 3.0));
    check_higher_derivative_bounds(&extrusion, region(0.1, 0.9, -2.0, 3.0));
    let w = wave();
    check_higher_derivative_bounds(&w, region(0.1, 0.4, 0.2, 0.9));
    check_higher_derivative_bounds(&w, region(0.1, 0.9, 0.2, 0.9));
    // The default composition of the bounds of every order, within one span and across several.
    check_partial_bounds(&l, region(0.1, 0.3, 0.2, 0.7));
    check_partial_bounds(&extrusion, region(0.1, 0.9, -2.0, 3.0));
    check_partial_bounds(&w, region(0.1, 0.9, 0.2, 0.9));
}

#[test]
fn the_bounds_of_a_nurbs_surface_over_a_strip_beside_a_knot_hold_no_rounding_of_the_cut() {
    // A region that ends a rounding beyond the knot 0.5 of u, as the box of a face whose edge lies on it: the bounds
    // are those up to the knot and of the whole piece beyond it, not the rounding of a strip 5e−11 wide over its cube.
    let w = wave();
    let before = w.higher_derivative_bounds(region(0.1, 0.5, 0.2, 0.9)).expect("bounds");
    let beyond = w.higher_derivative_bounds(region(0.5, 1.0, 0.0, 1.0)).expect("bounds");
    let across = w
        .higher_derivative_bounds(region(0.1, 0.5 + 5e-11, 0.2, 0.9))
        .expect("bounds");
    for i in 0..4 {
        let most = before.third[i].larger(beyond.third[i]).value();
        assert!(
            across.third[i].value() <= most * (1.0 + 1e-6),
            "{i}: {:?} against {most}",
            across.third[i]
        );
        assert!(across.third[i].value() >= before.third[i].value() * (1.0 - 1e-6), "{i}");
    }
}

/// The inner node of the weights of [`loft`], where their third derivatives jump.
const LOFT_NODE: f64 = 1.0;

/// The range of u of the regions about the node of [`loft`]: inside its sections.
const ALONG_THE_SECTIONS: (f64, f64) = (0.1, 0.3);

/// How far the regions beside the node of [`loft`] reach from it, and how far they end before it or start after it.
const ABOUT_THE_NODE: (f64, f64) = (0.3, 0.01);

#[test]
fn the_ends_of_linear_loft_weights_divide_the_search_without_a_loss_of_smoothness() {
    let sections = loft().sections()[..2].to_vec();
    let surface = Surface::Loft(Arc::new(LoftSurface::new(sections, LoftBlend::new(&[0.0, 1.0]))));
    let (a, b) = ALONG_THE_SECTIONS;
    let (reach, _) = ABOUT_THE_NODE;
    for node in [0.0, 1.0] {
        let over = region(a, b, node - reach, node + reach);
        let lines = surface.singularities(over);
        assert!(lines.iter().any(|line| line.limits_patches() && line.at == node));
        check_derivative_enclosures(&surface, over, 4);
        let separate = surface.higher_derivative_bounds(over).unwrap();
        assert!(!separate.fourth[0].is_finite());
        let tight = surface.tight_higher_derivative_bounds(over).unwrap();
        assert!(tight.fourth.iter().all(|d| d.is_finite()));
        let crossing = surface.approximate(over).unwrap();
        assert!(crossing.deviation.position.is_finite());
    }
}

#[test]
fn a_loft_has_no_enclosures_across_a_node_of_its_weights_and_has_them_beside_it() {
    // Across the node the third derivatives of the weights and with them ∂v³ S may jump: no enclosures (the contract
    // of `derivative_enclosures`); on either side they hold the derivatives.
    let l = loft();
    let (u0, u1) = ALONG_THE_SECTIONS;
    let (reach, beside) = ABOUT_THE_NODE;
    assert_eq!(
        l.derivative_enclosures(region(u0, u1, LOFT_NODE - reach, LOFT_NODE + reach)),
        None
    );
    for (v0, v1) in [
        (LOFT_NODE - reach, LOFT_NODE - beside),
        (LOFT_NODE + beside, LOFT_NODE + reach),
    ] {
        check_derivative_enclosures(&l, region(u0, u1, v0, v1), 4);
    }
}

/// The step from the node of [`loft`] at which ∂v³ S is evaluated on either side of it.
const ONE_SIDE_STEP: f64 = 1e-9;

/// How far a value of ∂v³ S one step beside the node may lie outside its enclosure: the step times a bound of ∂v⁴ S
/// of the loft (some 10²), with room.
const ONE_SIDE_SLACK: f64 = 1e-6;

/// How many parameter resolutions beyond the node of [`loft`] a region ends that reaches across it by a hair.
const A_HAIR_BEYOND: f64 = 4.0;

#[test]
fn a_loft_has_enclosures_up_to_its_node_and_none_a_hair_beyond_it() {
    // A region that ends on the node lies on one piece of the weights; one that ends beyond the parameter resolution
    // past it reaches across it; within the resolution the piece beyond is a sliver and no span. On the node the
    // enclosures hold ∂v³ S from inside the region: the region before it its value from before, the one after it
    // its value from after, which differ there (the difference quotients of the general check would straddle it).
    let l = loft();
    let (u0, u1) = ALONG_THE_SECTIONS;
    let (reach, _) = ABOUT_THE_NODE;
    let third = |v: f64| l.derivatives(u0, v, 3).at(0, 3);
    let (before, after) = (third(LOFT_NODE - ONE_SIDE_STEP), third(LOFT_NODE + ONE_SIDE_STEP));
    for (v0, v1, value, other) in [
        (LOFT_NODE - reach, LOFT_NODE, before, after),
        (LOFT_NODE, LOFT_NODE + reach, after, before),
    ] {
        let e = l
            .derivative_enclosures(region(u0, u1, v0, v1))
            .expect("one piece of the weights");
        let holds = |x: Vec3| (0..3).all(|k| e.at(0, 3)[k].distance_to(x.component(k)) <= ONE_SIDE_SLACK);
        assert!(
            holds(value) && !holds(other),
            "[{v0}, {v1}]: {:?} for {value:?}, not {other:?}",
            e.at(0, 3)
        );
    }
    let hair = A_HAIR_BEYOND * parameter_resolution_at(LOFT_NODE);
    assert_eq!(
        l.derivative_enclosures(region(u0, u1, LOFT_NODE - reach, LOFT_NODE + hair)),
        None
    );
    assert_eq!(
        l.derivative_enclosures(region(u0, u1, LOFT_NODE - hair, LOFT_NODE + reach)),
        None
    );
    let within = parameter_resolution_at(LOFT_NODE) / A_HAIR_BEYOND;
    assert!(
        l.derivative_enclosures(region(u0, u1, LOFT_NODE - reach, LOFT_NODE + within))
            .is_some()
    );
}

#[test]
fn the_enclosures_of_the_derivatives_of_a_loft_hold_them_by_sign_and_shrink_with_the_region() {
    // Those up to the third order shrink with the region; those of the fourth keep the width of the bounds of the
    // highest orders of the sections and the blend, which nothing centres.
    check_enclosures_shrink(&loft(), region(0.1, 0.3, 0.2, 0.7), 3);
}

/// The bounds of the third and fourth derivatives over the regions of [`bounds_hold_on_dense_samples`], per type that
/// has them.
#[test]
fn the_higher_bounds_hold_on_dense_samples() {
    let mut failed = Vec::new();
    for (name, s, range, higher) in every_type() {
        if !higher {
            continue;
        }
        for k in 0..REGIONS {
            let r = drawn_region(range, REGION_SEED, k);
            if std::panic::catch_unwind(|| check_higher_derivative_bounds(&s, r)).is_err() {
                failed.push(format!("{name} over {r:?}"));
            }
        }
    }
    assert!(
        failed.is_empty(),
        "the bounds fail over {} regions: {failed:#?}",
        failed.len()
    );
}

#[test]
fn the_bounds_of_the_curves_hold_their_derivatives_and_mark_a_join() {
    check_curve_bounds_to_fourth(&circle(1.0, 3.0), 0.2, 2.5);
    let ellipse = Ellipse::new(Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"), 5.0, 2.0);
    check_curve_bounds_to_fourth(&ellipse, -1.0, 4.0);
    let line = Line::new(Vec3::ZERO, Vec3::X);
    assert_eq!(
        line.derivative_bounds_to_fourth(0.0, 5.0),
        Some([1.0, 0.0, 0.0, 0.0].map(UpperBound::new))
    );
    let cubic = cubic_profile();
    check_curve_bounds_to_fourth(&cubic, 0.05, 0.45);
    check_curve_bounds_to_fourth(&cubic, 0.1, 0.9);
    // Within one knot interval a cubic has no fourth derivative; across the knot its third may jump.
    assert_eq!(
        cubic.derivative_bounds_to_fourth(0.05, 0.45).expect("bounds")[3],
        UpperBound::ZERO
    );
    assert_eq!(
        cubic.derivative_bounds_to_fourth(0.1, 0.9).expect("bounds")[3],
        UpperBound::INFINITY
    );
    // The extension, a transition and a ray, is bounded as well.
    check_curve_bounds_to_fourth(&cubic, 1.1, 3.0);
    // A rational cubic by the rule of Leibniz on its weights, within a piece, across the knot and up to its extension;
    // a circle of radius 2 as a rational quadratic, whose bounds hold its derivatives by the parameter.
    let points = cubic_profile().points().to_vec();
    let rational =
        NurbsCurve::new(clamped(3, &[0.5]), points, vec![1.0, 0.5, 2.0, 0.7, 1.0]).expect("a regular rational cubic");
    check_curve_bounds_to_fourth(&rational, 0.05, 0.45);
    check_curve_bounds_to_fourth(&rational, 0.1, 0.9);
    check_curve_bounds_to_fourth(&rational, 0.6, 1.4);
    assert_eq!(
        rational.derivative_bounds_to_fourth(0.1, 0.9).expect("bounds")[3],
        UpperBound::INFINITY
    );
    let arc = NurbsCurve::new(
        clamped(2, &[]),
        vec![
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(2.0, 2.0, 0.0),
            Vec3::new(0.0, 2.0, 0.0),
        ],
        vec![1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
    )
    .expect("a quarter circle");
    check_curve_bounds_to_fourth(&arc, 0.0, 1.0);
    check_curve_bounds_to_fourth(&arc, 0.4, 0.45);
}

#[test]
fn the_bounds_of_a_map_and_of_a_piece_hold_their_derivatives() {
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 2.0,
        slope_start: 1.0,
        slope_end: 5.0,
    };
    for (u0, u1) in [(0.1, 0.8), (-0.6, -0.1), (1.2, 2.5), (0.5, 1.5)] {
        let b = map.derivative_bounds_to_fourth(u0, u1).map(UpperBound::value);
        for k in 0..=40 {
            let u = u0 + (u1 - u0) * k as f64 / 40.0;
            let d = map.derivatives(u);
            for order in 1..=3 {
                assert!(d[order].abs() <= b[order - 1] * (1.0 + 1e-12), "φ^({order}) at {u}");
            }
        }
    }
    assert_eq!(map.derivative_bounds_to_fourth(0.1, 0.8)[3], UpperBound::ZERO);
    assert_eq!(map.derivative_bounds_to_fourth(0.5, 1.5)[3], UpperBound::INFINITY);
    let piece = LoftSection::new(circle(0.0, 3.0), map);
    let b = piece
        .derivative_bounds_to_fourth(0.1, 0.8)
        .expect("bounds")
        .map(UpperBound::value);
    for k in 0..=40 {
        let u = 0.1 + 0.7 * k as f64 / 40.0;
        let d = piece.derivatives(u, 3);
        for order in 1..=3 {
            assert!(d[order].length() <= b[order - 1] * (1.0 + 1e-12), "P^({order}) at {u}");
        }
    }
}

/// The least factor by which the bound of the position of a Taylor patch of degree 3 falls per halving of its region:
/// twelve. Its remainder falls with the fourth power, sixteen, less what the interval bounds of the higher derivatives
/// of procedural types lose to their wider box at the larger region.
const QUARTIC_FALL: f64 = 12.0;

/// [`QUARTIC_FALL`] for a patch of degree 2 over a node where a third derivative may jump: six, of the eight of the
/// third power.
const CUBIC_FALL: f64 = 6.0;

/// The halvings over which the fall of a bound is checked: three, from a region of a few millimetres down to a tenth
/// of a millimetre, above the rounding of the bounds.
const FALL_HALVINGS: usize = 3;

/// K2: per type the bound of the position falls by at least [`QUARTIC_FALL`] per halving of a region within one span,
/// and by [`CUBIC_FALL`] over a node of a loft or a knot of a NURBS surface, where the patch has the degree 2.
#[test]
fn bounds_fall_with_the_fourth_power() {
    let loft = Surface::Loft(Arc::new(loft()));
    let within = [
        (loft.clone(), region(0.05, 0.2, 0.2, 0.8)),
        (
            Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle(0.0, 5.0), Vec3::Z))),
            region(0.2, 0.6, -1.0, 3.0),
        ),
        // Within one span of the fit of the round, [π/4, 5π/16] (about 0.785 to 0.982).
        (Surface::Blend(Arc::new(rim_round())), region(0.89, 0.97, -0.6, 0.6)),
        (Surface::Sweep(Arc::new(twisted_ring())), region(0.5, 1.0, 1.0, 1.5)),
        (
            Surface::GuidedLoft(Arc::new(tilted_segment())),
            region(0.3, 0.5, 0.4, 0.7),
        ),
    ];
    for (s, r) in within {
        falling_by(&s, r, FALL_HALVINGS, QUARTIC_FALL);
    }
    let across = [
        (loft.clone(), region(0.05, 0.2, 0.8, 1.2)),
        (Surface::Nurbs(Arc::new(wave())), region(0.3, 0.7, 0.2, 0.9)),
    ];
    for (s, r) in across {
        falling_by(&s, r, FALL_HALVINGS, CUBIC_FALL);
    }
    // Over the whole loft, across both nodes and the quarters of the circles: bounds of the third order, coarse.
    let whole = check_approximation(&loft, region(0.0, 1.0, 0.0, 2.0));
    assert!(whole.deviation.position.is_finite());
    // A region of 0.3 mm by 0.6 mm: within a few micrometres, and the normals within a hundredth of a degree.
    let small = check_approximation(&loft, region(0.1, 0.11, 0.3, 0.32));
    assert!(small.deviation.position.value() < 1e-5, "{:?}", small.deviation);
    assert!(small.deviation.normal_angle.value() < 1e-4, "{:?}", small.deviation);
    assert!(small.least_normal > 0.0);
}

#[test]
fn an_extrusion_of_a_conic_is_approximated_and_one_of_a_piece_of_a_nurbs_is_exact() {
    let s = Surface::Extrusion(Arc::new(ExtrusionSurface::new(circle(0.0, 5.0), Vec3::Z)));
    shrinking(&s, region(0.2, 0.6, -1.0, 3.0), 3, 4);
    // In v the extrusion is linear: the bounds do not depend on the length of the region in v.
    let short = s
        .approximate(region(0.2, 0.6, 0.0, 1.0))
        .expect("an approximation")
        .deviation;
    let long = s
        .approximate(region(0.2, 0.6, -50.0, 50.0))
        .expect("an approximation")
        .deviation;
    // The remainder is the same; the rounding of the coefficients into the Bernstein form grows with their size.
    let (short, long) = (short.position.value(), long.position.value());
    assert!(long >= short && long - short < 1e-11, "{short} against {long}");
    let line = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)),
        Vec3::Z,
    )));
    // A plane: no remainder, only the rounding of its coefficients into the Bernstein form.
    let plane = check_approximation(&line, region(-1.0, 2.0, 0.0, 1.0))
        .deviation
        .position
        .value();
    assert!(plane < 1e-13, "{plane}");
    let nurbs = Surface::Extrusion(Arc::new(ExtrusionSurface::new(
        Curve::Nurbs(Arc::new(cubic_profile())),
        Vec3::new(0.0, 0.6, 0.8),
    )));
    let exact = check_approximation(&nurbs, region(0.1, 0.4, -2.0, 3.0));
    assert_eq!(exact.deviation, crate::DeviationBounds::EXACT);
    assert_eq!(exact.patch.degrees(), (3, 1));
    // Across the knot the cubic is no single polynomial: a Taylor patch of the third order.
    let across = check_approximation(&nurbs, region(0.3, 0.7, -2.0, 3.0));
    assert!(across.deviation.position.value() > 0.0);
}

#[test]
fn a_nurbs_surface_is_its_own_piece_within_one_and_approximated_across() {
    let w = wave();
    let s = Surface::Nurbs(Arc::new(w.clone()));
    let r = region(0.1, 0.4, 0.2, 0.9);
    let piece = check_approximation(&s, r);
    assert_eq!(piece.deviation, crate::DeviationBounds::EXACT);
    for (u, v) in [(0.1, 0.2), (0.25, 0.5), (0.4, 0.9)] {
        let (p, ..) = piece.patch.derivatives_at(u, v);
        assert!(p.dist(w.eval(u, v)) < 1e-14);
    }
    shrinking(&s, region(0.3, 0.7, 0.2, 0.9), 3, 3);
    // Rational: exact within one piece; across pieces a Taylor patch with the bounds of the rule of Leibniz on the
    // weights, which hold on the samples and fall with the region.
    let q = Surface::Nurbs(Arc::new(rational_quarter()));
    let exact = check_approximation(&q, region(0.2, 0.7, 0.1, 0.4));
    assert!(exact.patch.is_rational());
    assert_eq!(exact.second_derivatives, [f64::INFINITY; 3]);
    let across = check_approximation(&q, region(0.2, 0.7, 0.3, 0.7));
    assert!(!across.patch.is_rational() && across.deviation.position.value() > 0.0);
    shrinking(&q, region(0.2, 0.7, 0.3, 0.7), 3, 3);
}

#[test]
fn nothing_is_given_where_nothing_can_be_certified() {
    let sphere = Surface::Sphere(Sphere::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        2.0,
    ));
    assert!(sphere.approximate(region(0.1, 0.5, 0.1, 0.5)).is_none());
    // A sweep along a cubic across the join of its pieces, where its third derivative jumps.
    let spine = Curve::Nurbs(Arc::new(cubic_profile()));
    let profile = Curve::Circle(Circle::new(
        Frame::new(Vec3::ZERO, Vec3::new(1.0, 2.0, 0.0), Vec3::Z).expect("a frame"),
        0.2,
    ));
    let sweep = Surface::Sweep(Arc::new(SweepSurface::new(
        profile,
        spine,
        Vec3::Z,
        0.0,
        Twist::Rate(0.0),
    )));
    assert!(sweep.approximate(region(0.1, 0.5, 0.4, 0.6)).is_none());
    assert!(sweep.approximate(region(0.1, 0.5, 0.1, 0.3)).is_some());
    let s = Surface::Loft(Arc::new(loft()));
    assert!(s.approximate(region(0.2, 0.2, 0.1, 0.5)).is_none());
    assert!(s.approximate(region(0.2, f64::INFINITY, 0.1, 0.5)).is_none());
    // Beyond the fold of the extension of the cubic map at its end, outside the domain.
    let map = SectionMap::Hermite {
        t_start: 0.0,
        t_end: 1.0,
        slope_start: 0.1,
        slope_end: 0.1,
    };
    let fold = map.regular_range().hi();
    assert!(fold.is_finite());
    let folding = Surface::Loft(Arc::new(LoftSurface::new(
        vec![
            LoftSection::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), map),
            LoftSection::new(Curve::Line(Line::new(Vec3::Z, Vec3::X)), map),
        ],
        LoftBlend::new(&[0.0, 1.0]),
    )));
    assert!(folding.approximate(region(0.5, fold + 1.0, 0.0, 1.0)).is_none());
    assert!(folding.approximate(region(0.2, 0.8, 0.0, 1.0)).is_some());
}

/// A surface built on a curve that the searches take by no Taylor pieces ([`Curve::has_taylor_pieces`]) takes no
/// patches ([`Surface::has_taylor_patches`]), nor does a curve on it take pieces, but its bounds and enclosures are
/// there for the proofs and hold its derivatives: an extrusion of a helix on a cylinder, against that of the same line
/// on a torus; a guided loft along the half circle of [`tilted_segment`] as a curve on a plane, against the circle
/// itself, the same surface.
#[test]
fn a_surface_on_a_curve_without_taylor_pieces_has_no_patches_but_its_bounds() {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let helix = PCurve::Line2(Line2::new(Vec2::new(0.0, 0.0), Vec2::new(0.6, 0.8)));
    let on = |s: Surface, c: PCurve| Curve::Surface(Arc::new(SurfaceCurve::new(s, c)));
    let extrusion = |profile: Curve| Surface::Extrusion(Arc::new(ExtrusionSurface::new(profile, Vec3::X)));
    let r = region(0.1, 0.9, 0.0, 1.0);
    let without = extrusion(on(Surface::Cylinder(Cylinder::new(frame, 2.0)), helix.clone()));
    let with = extrusion(on(Surface::Torus(Torus::new(frame, 5.0, 1.0)), helix));
    let diagonal = PCurve::Line2(Line2::new(Vec2::new(0.1, 0.0), Vec2::new(0.8, 1.0)));
    for (surface, takes) in [(&without, false), (&with, true)] {
        assert_eq!(surface.has_taylor_patches(r), takes);
        assert_eq!(surface.approximate(r).is_some(), takes);
        check_higher_derivative_bounds(surface, r);
        check_derivative_enclosures(surface, r, 4);
        // A curve on the extrusion takes pieces as the extrusion takes patches.
        let curve = on(surface.clone(), diagonal.clone());
        assert_eq!(curve.has_taylor_pieces(0.0, 0.8), takes);
        assert_eq!(curve.approximate(0.0, 0.8).is_some(), takes);
        assert!(curve.derivative_bounds_to_fourth(0.0, 0.8).is_some());
    }

    // The half circle of the guide as a curve on the plane y = 0 through its centre: the same points at the same
    // parameters.
    let centre = Frame::new(Vec3::new(0.0, 0.0, 1.0), Vec3::Y, Vec3::Z).expect("a frame");
    let unit = PCurve::Circle2(Circle2::new(Frame2::new(Vec2::ZERO, Vec2::X, Vec2::Y), 1.0));
    let without = Surface::GuidedLoft(Arc::new(segment_guided_along(on(
        Surface::Plane(Plane::new(centre)),
        unit,
    ))));
    let with = Surface::GuidedLoft(Arc::new(tilted_segment()));
    let r = region(0.2, 0.8, 0.5, 1.0);
    for (u, v) in [(0.3, 0.6), (0.7, 0.9)] {
        assert!(
            without.eval(u, v).dist(with.eval(u, v)) < 1e-12,
            "the same surface at ({u}, {v})"
        );
    }
    for (surface, takes) in [(&without, false), (&with, true)] {
        assert_eq!(surface.has_taylor_patches(r), takes);
        assert_eq!(surface.approximate(r).is_some(), takes);
        check_higher_derivative_bounds(surface, r);
        check_derivative_enclosures(surface, r, 4);
    }
}

/// A line along u on a guided loft at the joint of the chain of its guide, or a rounding before it: whether it takes a
/// Taylor piece follows the piece of the chain over which its bounds are taken, the one beyond the joint (its region
/// is widened to the side of rising v), not the one the line touches. The guide runs straight up the axis z, half of
/// it a line, half the same segment as a curve on the plane y = 0, which takes no Taylor pieces, in both orders; the
/// parameter of the chain is v.
#[test]
fn a_line_at_a_joint_of_a_guide_takes_a_piece_as_the_piece_of_the_guide_beyond_it() {
    let joint: f64 = 1.0;
    for (plane_first, beyond) in [(true, true), (false, false)] {
        let loft = Surface::GuidedLoft(Arc::new(segment_guided_by(
            line_and_plane_curve(plane_first),
            vec![0.0, 2.0],
        )));
        for v in [joint, f64::from_bits(joint.to_bits() - 1)] {
            let along_u = PCurve::Line2(Line2::new(Vec2::new(0.2, v), Vec2::new(1.0, 0.0)));
            let curve = Curve::Surface(Arc::new(SurfaceCurve::new(loft.clone(), along_u)));
            assert_eq!(curve.has_taylor_pieces(0.0, 0.6), beyond, "at {v}");
            assert_eq!(curve.approximate(0.0, 0.6).is_some(), beyond, "at {v}");
        }
    }
}

/// A guide straight up the axis z from 0 to 2 with its joint at 1, by the parameter: one half a line, the other the
/// same segment as a curve on the plane y = 0, which takes no Taylor pieces; that half first where `plane_first`.
fn line_and_plane_curve(plane_first: bool) -> CurveChain {
    let plane = Surface::Plane(Plane::new(Frame::new(Vec3::ZERO, Vec3::Y, Vec3::Z).expect("a frame")));
    let on_plane = |z: f64| {
        let along = PCurve::Line2(Line2::new(Vec2::new(z, 0.0), Vec2::new(1.0, 0.0)));
        ChainPiece::new(
            Curve::Surface(Arc::new(SurfaceCurve::new(plane.clone(), along))),
            0.0,
            1.0,
            false,
        )
    };
    let line = |z: f64| ChainPiece::new(Curve::Line(Line::new(Vec3::new(0.0, 0.0, z), Vec3::Z)), 0.0, 1.0, false);
    let pieces = if plane_first {
        vec![on_plane(0.0), line(1.0)]
    } else {
        vec![line(0.0), on_plane(1.0)]
    };
    CurveChain::new(pieces, false)
}

#[test]
fn whether_a_surface_takes_patches_is_answered_also_beyond_its_domain() {
    // The question comes before the domain in the approximation: it answers over any bounded region.
    let guided = Surface::GuidedLoft(Arc::new(tilted_segment()));
    assert!(guided.has_taylor_patches(region(0.2, 0.8, 30.0, 40.0)));
    // A guide with a curve on a surface takes the general way of its chain, by its parts beyond its range: the chain
    // goes on beyond each end along its end piece, the curve on the plane below, the line above.
    let guided = Surface::GuidedLoft(Arc::new(segment_guided_by(line_and_plane_curve(true), vec![0.0, 2.0])));
    assert!(!guided.has_taylor_patches(region(0.2, 0.8, -40.0, -30.0)));
    assert!(guided.has_taylor_patches(region(0.2, 0.8, 30.0, 40.0)));
    // A curve on that loft beyond the domain asks its region as well.
    let beyond = PCurve::Line2(Line2::new(Vec2::new(0.2, -35.0), Vec2::new(1.0, 0.0)));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(guided, beyond)));
    assert!(!curve.has_taylor_pieces(0.0, 0.6));
}

#[test]
fn a_torus_is_approximated_with_the_cone_of_its_normals_in_closed_form() {
    let frame = Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame");
    let ring = Surface::Torus(Torus::new(frame, 10.0, 2.0));
    check_higher_derivative_bounds(&ring, region(0.2, 0.9, -1.0, 0.5));
    let a = check_approximation(&ring, region(0.2, 0.5, -1.0, -0.7));
    assert_eq!(a.normal_cone, ring.normal_cone(region(0.2, 0.5, -1.0, -0.7)));
    shrinking(&ring, region(0.2, 0.6, 0.3, 0.9), 4, 4);
    // A lemon up to its pole: the patch holds the surface, and the cone of the torus its normals there.
    let lemon = Torus::new(frame, 1.0, 2.0);
    let end = lemon.spindle_end();
    let lemon = Surface::Torus(lemon);
    check_higher_derivative_bounds(&lemon, region(0.0, 1.0, end - 0.5, end));
    let pole = check_approximation(&lemon, region(0.0, 0.3, end - 0.2, end - 0.1));
    assert!(pole.deviation.position.value() < 1e-3, "{:?}", pole.deviation);
}

/// The numbers of an approximation: the coefficients and weights of its patch, its bounds and its cone.
fn numbers(a: &Approximation) -> Vec<f64> {
    let (du, dv) = a.patch.degrees();
    let mut numbers = Vec::new();
    for i in 0..=du {
        for j in 0..=dv {
            let p = a.patch.point(i, j);
            numbers.extend([p.x, p.y, p.z, a.patch.weight(i, j)]);
        }
    }
    let d = a.deviation;
    let axis = a.normal_cone.axis();
    numbers.extend([
        d.position.value(),
        d.u_derivative.value(),
        d.v_derivative.value(),
        d.normal_angle.value(),
        a.second_derivatives[0],
        a.second_derivatives[1],
        a.second_derivatives[2],
        a.least_normal,
        axis.x,
        axis.y,
        axis.z,
        a.normal_cone.half_angle(),
    ]);
    numbers
}

/// Checks that two lists of the [`numbers`] of approximations hold the same numbers ([`same_value`]); `what` names
/// the case in the message.
fn check_same_numbers(a: &[Vec<f64>], b: &[Vec<f64>], what: &str) {
    assert_eq!(a.len(), b.len(), "{what}: the regions");
    for (k, (x, y)) in a.iter().zip(b).enumerate() {
        assert_eq!(x.len(), y.len(), "{what}: the numbers of region {k}");
        for (i, (p, q)) in x.iter().zip(y).enumerate() {
            assert!(same_value(*p, *q), "{what}: region {k}, number {i} is {p} against {q}");
        }
    }
}

/// The regions drawn per surface for the check that an approximation is the same when asked again: a few, each asked
/// before, after other questions and on another thread.
const REPEATED_REGIONS: u64 = 8;

/// K3: per type the approximation over a region has the same numbers ([`same_value`]) when asked again, after
/// questions for other regions (which fill what a surface keeps, such as the fit of a blend beyond its range) and on
/// another thread.
#[test]
fn the_same_region_gives_the_same_approximation() {
    for (name, s, range, _) in every_type() {
        let regions: Vec<Box2> = (0..REPEATED_REGIONS)
            .map(|k| drawn_region(range, REGION_SEED, k))
            .collect();
        let first: Vec<Vec<f64>> = regions
            .iter()
            .map(|&r| numbers(&s.approximate(r).expect("an approximation")))
            .collect();
        // Other questions in between: the whole range, and larger regions than drawn.
        let _ = s.approximate(range);
        for &r in &regions {
            let _ = s.approximate(Box2::new(r.min - (r.max - r.min), r.max).intersection(&range));
        }
        for (r, before) in regions.iter().zip(&first) {
            check_same_numbers(
                &[numbers(&s.approximate(*r).expect("an approximation"))],
                std::slice::from_ref(before),
                &format!("{name} over {r:?}"),
            );
        }
        // The same surface asked on another thread.
        let shared = s.clone();
        let regions_there = regions.clone();
        let there = std::thread::spawn(move || {
            regions_there
                .iter()
                .map(|&r| numbers(&shared.approximate(r).expect("an approximation")))
                .collect::<Vec<_>>()
        })
        .join()
        .expect("the other thread ends");
        check_same_numbers(&there, &first, &format!("{name} on another thread"));
    }
}

/// The time of an approximation of a loft of three sections and of a NURBS surface, for the report of its cost; run
/// with `--nocapture` to see it. Nothing is asserted about the time, which depends on the machine.
#[test]
fn the_cost_of_an_approximation_is_a_few_evaluations() {
    let s = Surface::Loft(Arc::new(loft()));
    let w = Surface::Nurbs(Arc::new(wave()));
    let count = 2000;
    let start = Instant::now();
    for k in 0..count {
        let u = 0.4 * k as f64 / count as f64;
        assert!(s.approximate(region(u, u + 0.05, 0.3, 0.4)).is_some());
    }
    let loft_time = start.elapsed().as_secs_f64() / count as f64;
    let start = Instant::now();
    for k in 0..count {
        let u = 0.4 * k as f64 / count as f64;
        assert!(w.approximate(region(u, u + 0.05, 0.3, 0.4)).is_some());
    }
    let nurbs_time = start.elapsed().as_secs_f64() / count as f64;
    println!(
        "approximation of a loft of three sections: {:.1} µs, of a bicubic NURBS: {:.1} µs",
        loft_time * 1e6,
        nurbs_time * 1e6
    );
}

#[test]
fn the_fifth_derivative_bound_holds_the_differences_of_the_fourth() {
    let ellipse = Curve::Ellipse(Ellipse::new(
        Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("a frame"),
        5.0,
        2.0,
    ));
    let points: Vec<Vec3> = (0..7)
        .map(|k| Vec3::new(k as f64, ((k * 5) % 3) as f64, ((k * 2) % 5) as f64 * 0.5))
        .collect();
    let quintic = Curve::Nurbs(Arc::new(
        NurbsCurve::new(clamped(5, &[0.5]), points, Vec::new()).expect("a regular quintic"),
    ));
    let step = 1e-5;
    for (c, t0, t1) in [
        (circle(1.0, 3.0), 0.2, 2.5),
        (ellipse, 0.3, 2.0),
        (quintic.clone(), 0.1, 0.4),
        (quintic.clone(), 0.6, 0.9),
        // The simple knot has continuous fourth derivatives. The
        // fifth derivative bounds differences across it as well.
        (quintic.clone(), 0.3, 0.7),
    ] {
        let bound = c.fifth_derivative_bound(t0, t1).expect("a bound");
        assert!(bound.is_finite());
        for k in 0..=40 {
            let t = t0 + step + (t1 - t0 - 2.0 * step) * k as f64 / 40.0;
            let fourth = |t: f64| c.fourth_derivative(t).expect("a closed form");
            let fifth = ((fourth(t + step) - fourth(t - step)) * (0.5 / step)).length();
            assert!(
                fifth <= bound * (1.0 + 1e-6) + 1e-6,
                "|C⁽⁵⁾| ≈ {fifth} exceeds {bound} at {t}"
            );
        }
    }
    assert_eq!(
        Curve::Line(Line::new(Vec3::ZERO, Vec3::X)).fifth_derivative_bound(0.0, 1.0),
        Some(0.0)
    );
    // With a double knot the fourth derivative itself jumps.
    let points = (0..8)
        .map(|k| Vec3::new(k as f64, if k == 1 { 1.0 } else { 0.0 }, 0.0))
        .collect();
    let joined = Curve::Nurbs(Arc::new(
        NurbsCurve::new(clamped(5, &[0.5, 0.5]), points, Vec::new()).expect("a regular quintic"),
    ));
    let fourth = |t| joined.fourth_derivative(t).unwrap();
    assert!(fourth(0.5 - step).dist(fourth(0.5 + step)) > 1.0);
    assert_eq!(joined.fifth_derivative_bound(0.3, 0.7), Some(f64::INFINITY));
}

#[test]
fn the_ranges_of_a_function_hold_its_derivatives_and_mark_a_join() {
    let f = crate::Nurbs::function(clamped(3, &[0.4]), vec![0.0, 2.0, -1.0, 3.0, 1.0]).expect("five coefficients");
    for (t0, t1) in [(0.05, 0.35), (0.1, 0.9), (0.5, 0.7)] {
        let r = f.derivative_ranges::<5>(t0, t1).expect("not rational");
        for k in 0..=40 {
            let t = t0 + (t1 - t0) * k as f64 / 40.0;
            let d = f.derivatives_at(t, 3);
            for (order, x) in d.iter().enumerate() {
                assert!(
                    r[order].distance_to(*x) <= 1e-12 * (1.0 + x.abs()),
                    "f^({order}) = {x} outside {:?} at {t}",
                    r[order]
                );
            }
        }
        // A cubic has no fourth derivative within a piece; across the knot the third jumps.
        let across = t0 < 0.4 && t1 > 0.4;
        assert_eq!(r[4].hi().is_finite(), !across, "[{t0}, {t1}]");
    }
}

#[test]
fn the_relative_bounds_of_a_loft_hold_its_derivatives_less_the_carried_points() {
    let l = loft();
    let about = |j: usize| Vec3::new(1.0 + j as f64, -2.0, 4.0 * j as f64);
    for r in [region(0.1, 0.3, 0.2, 0.7), region(0.0, 1.0, 0.0, 2.0)] {
        let b = l
            .relative_derivative_bounds(r, about)
            .expect("bounds")
            .map(|row| row.map(UpperBound::value));
        for i in 0..=24 {
            for j in 0..=24 {
                let u = r.min.x + (r.max.x - r.min.x) * i as f64 / 24.0;
                let v = r.min.y + (r.max.y - r.min.y) * j as f64 / 24.0;
                let d = l.derivatives(u, v, 3);
                let carried: [Vec3; 4] = l
                    .blend()
                    .weights()
                    .iter()
                    .enumerate()
                    .fold([Vec3::ZERO; 4], |sum, (k, w)| {
                        let dw = w.derivatives_at(v, 3);
                        std::array::from_fn(|m| sum[m] + about(k) * dw[m])
                    });
                for (a, row) in b.iter().enumerate().take(4) {
                    for (m, bound) in row.iter().enumerate().take(4 - a) {
                        let x = if a == 0 { d.at(0, m) - carried[m] } else { d.at(a, m) };
                        assert!(
                            x.length() <= bound * (1.0 + 1e-12) + 1e-12,
                            "|∂u^{a} ∂v^{m} (L − A)| = {} exceeds {bound} at ({u}, {v})",
                            x.length(),
                        );
                    }
                }
            }
        }
    }
}

/// The derivatives up to the third order at (mu, mv) of f(u, v) = (u³, v³, u²v), whose fourth ones vanish.
fn cubic_at(mu: f64, mv: f64) -> SurfaceDerivatives {
    let mut d = SurfaceDerivatives::new(3);
    let entries = [
        ((0, 0), Vec3::new(mu * mu * mu, mv * mv * mv, mu * mu * mv)),
        ((1, 0), Vec3::new(3.0 * mu * mu, 0.0, 2.0 * mu * mv)),
        ((0, 1), Vec3::new(0.0, 3.0 * mv * mv, mu * mu)),
        ((2, 0), Vec3::new(6.0 * mu, 0.0, 2.0 * mv)),
        ((1, 1), Vec3::new(0.0, 0.0, 2.0 * mu)),
        ((0, 2), Vec3::new(0.0, 6.0 * mv, 0.0)),
        ((3, 0), Vec3::new(6.0, 0.0, 0.0)),
        ((2, 1), Vec3::new(0.0, 0.0, 2.0)),
        ((1, 2), Vec3::ZERO),
        ((0, 3), Vec3::new(0.0, 6.0, 0.0)),
    ];
    for ((i, j), value) in entries {
        d.set(i, j, value);
    }
    d
}

/// The derivatives up to the second order at (mu, mv) of g(u, v) = (v², uv, u²), whose third ones vanish.
fn quadratic_at(mu: f64, mv: f64) -> SurfaceDerivatives {
    let mut d = SurfaceDerivatives::new(2);
    let entries = [
        ((0, 0), Vec3::new(mv * mv, mu * mv, mu * mu)),
        ((1, 0), Vec3::new(0.0, mv, 2.0 * mu)),
        ((0, 1), Vec3::new(2.0 * mv, mu, 0.0)),
        ((2, 0), Vec3::new(0.0, 0.0, 2.0)),
        ((1, 1), Vec3::new(0.0, 1.0, 0.0)),
        ((0, 2), Vec3::new(2.0, 0.0, 0.0)),
    ];
    for ((i, j), value) in entries {
        d.set(i, j, value);
    }
    d
}

/// The factor of the quadratic in the sums of the tests of [`summed_taylor`].
const SUMMAND_FACTOR: f64 = -0.7;

/// How far the patch of an exact sum and its derivatives may lie from it in the tests of [`summed_taylor`]: the
/// rounding of the Bernstein form of coefficients about 1 (some 10⁻¹³), and of its derivatives 6 / 0.7 times that,
/// with room.
const SUM_ROUNDING: f64 = 1e-12;

#[test]
fn a_taylor_patch_of_a_sum_takes_each_term_to_its_own_degree() {
    // f cubic, g quadratic: each Taylor polynomial is its function, with bounds 0 of the fourth and of the third
    // order; the patch of f − 0.7 g is f − 0.7 g, though a Taylor polynomial of the sum to one degree would stop at
    // the second (the third derivatives of g are 0, not its bounds of the fourth order).
    let r = region(0.2, 0.9, -0.4, 0.3);
    let middle = r.center();
    let (f, g) = (cubic_at(middle.x, middle.y), quadratic_at(middle.x, middle.y));
    let (zero_fourth, zero_third) = ([UpperBound::ZERO; 5], [UpperBound::ZERO; 4]);
    let terms = [
        TaylorTerm::new(&f, &zero_fourth, 1.0),
        TaylorTerm::new(&g, &zero_third, SUMMAND_FACTOR),
    ];
    let (patch, deviation, first) = summed_taylor(&terms, r);
    assert!(deviation.iter().all(|d| d.value() < SUM_ROUNDING), "{deviation:?}");
    assert_eq!(
        first,
        [
            f.at(1, 0) + g.at(1, 0) * SUMMAND_FACTOR,
            f.at(0, 1) + g.at(0, 1) * SUMMAND_FACTOR
        ]
    );
    for (u, v) in [(0.2, -0.4), (0.9, 0.3), (0.37, 0.11), (0.81, -0.29)] {
        let exact = Vec3::new(u * u * u, v * v * v, u * u * v) + Vec3::new(v * v, u * v, u * u) * SUMMAND_FACTOR;
        let (point, _, _) = patch.derivatives_at(u, v);
        assert!(
            point.dist(exact) < SUM_ROUNDING,
            "{point:?} against {exact:?} at ({u}, {v})"
        );
    }
}

#[test]
fn the_remainders_of_the_terms_of_a_sum_add_by_the_magnitudes_of_their_factors() {
    // Bounds 1 of the fourth order of f and 2 of the third of g: the deviation in position is the remainder of the
    // fourth order of f plus 0.7 times that of the third of g, Σ Mᵢ aⁱ bᵏ⁻ⁱ / (i! (k − i)!), and one order lower
    // along u and along v.
    let r = region(0.2, 0.9, -0.4, 0.3);
    let middle = r.center();
    let (f, g) = (cubic_at(middle.x, middle.y), quadratic_at(middle.x, middle.y));
    let (fourth, third) = ([UpperBound::new(1.0); 5], [UpperBound::new(2.0); 4]);
    let terms = [
        TaylorTerm::new(&f, &fourth, 1.0),
        TaylorTerm::new(&g, &third, SUMMAND_FACTOR),
    ];
    let (_, deviation, _) = summed_taylor(&terms, r);
    // With equal bounds M of the order k, Σ M aⁱ bᵏ⁻ⁱ / (i! (k − i)!) = M (a + b)ᵏ / k! by the binomial theorem; along
    // u and along v the remainder is that of the order k − 1. The half widths are 0.35 in both directions.
    let widths: f64 = 0.7;
    let rest = |m: f64, k: i32| (1..=k).fold(m, |x, n| x * widths / f64::from(n));
    let along = rest(1.0, 3) + SUMMAND_FACTOR.abs() * rest(2.0, 2);
    let expected = [rest(1.0, 4) + SUMMAND_FACTOR.abs() * rest(2.0, 3), along, along];
    for (bound, expected) in deviation.iter().zip(expected) {
        assert!(
            bound.value() >= expected && bound.value() < expected * (1.0 + 1e-12) + SUM_ROUNDING,
            "{bound:?} against {expected}"
        );
    }
}

#[test]
#[should_panic(expected = "a Taylor term has finite bounds of an order from 2 to 4")]
fn a_taylor_term_of_the_first_order_is_refused() {
    let d = quadratic_at(0.0, 0.0);
    let _ = TaylorTerm::new(&d, &[UpperBound::ZERO; 2], 1.0);
}

#[test]
#[should_panic(expected = "a Taylor term has finite bounds of an order from 2 to 4")]
fn a_taylor_term_with_an_infinite_bound_is_refused() {
    let d = quadratic_at(0.0, 0.0);
    let _ = TaylorTerm::new(
        &d,
        &[
            UpperBound::ZERO,
            UpperBound::INFINITY,
            UpperBound::ZERO,
            UpperBound::ZERO,
        ],
        1.0,
    );
}

#[test]
#[should_panic(expected = "a Taylor term has its derivatives up to the order 3")]
fn a_taylor_term_without_its_derivatives_is_refused() {
    let d = quadratic_at(0.0, 0.0);
    let _ = TaylorTerm::new(&d, &[UpperBound::ZERO; 5], 1.0);
}

#[test]
fn the_remainder_is_taken_from_the_highest_order_whose_bounds_are_all_finite() {
    let (one, none) = (UpperBound::new(1.0), UpperBound::INFINITY);
    let both = HigherDerivativeBounds {
        third: [one; 4],
        fourth: [one; 5],
    };
    assert_eq!(both.remainder_order().map(<[UpperBound]>::len), Some(5));
    let third = HigherDerivativeBounds {
        third: [one; 4],
        fourth: [one, one, none, one, one],
    };
    assert_eq!(third.remainder_order().map(<[UpperBound]>::len), Some(4));
    let neither = HigherDerivativeBounds {
        third: [one, none, one, one],
        fourth: [none; 5],
    };
    assert_eq!(neither.remainder_order(), None);
    // The general rule over any two orders, as the unit normal of an offset surface takes it.
    assert_eq!(finite_order(&[one; 4], &[one; 3]).map(<[UpperBound]>::len), Some(4));
    assert_eq!(finite_order(&[none; 4], &[one; 3]).map(<[UpperBound]>::len), Some(3));
    assert_eq!(finite_order(&[none; 4], &[none; 3]), None);
}
