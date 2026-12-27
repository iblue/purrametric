//! Tests of the continuation of a contact curve ([`ContactContinuation`]): against the contact points blends have in
//! closed form, beyond the range their contact curves were fitted over.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_geometry::*;
use pm_numerics::*;

use super::contact::ContactContinuation;
use super::tests::{growing, rim_round, tubes_in_a_t};
use crate::prelude::*;

/// How close a fitted contact curve comes to the exact one: the accuracy of the fit of the cross sections and that of
/// the fit of the curve.
const FIT_MATCH: f64 = 2.0 * FIT_ACCURACY;

/// The places per range at which a curve is compared with the closed form.
const PLACES: usize = 8;

/// The exact contact point of a blend with its support of a side at u.
type ExactContact = fn(SupportSide, f64) -> Vec3;

/// The contact curve of `blend` with its support `side` over [u0, u1] as an edge between the two has it: the curve in
/// space, and the two surfaces with its curves there, the blend first.
fn contact_edge(blend: &BlendSurface, side: SupportSide, u0: f64, u1: f64) -> (Curve, [(Surface, PCurve); 2]) {
    let (on_blend, on_support, _) = blend.contact_pcurves(side, u0, u1).expect("fits");
    let surface = Surface::Blend(Arc::new(blend.clone()));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), on_blend.clone())));
    let support = blend.support(side).surface().clone();
    (curve, [(surface, on_blend), (support, on_support)])
}

/// The contact point of the round of the box edge whose radius grows as 1 + u / 5, with the front y = 0 (left) or the
/// top z = 10 (right): where the ball about (u, r, 10 − r) touches that plane.
fn growing_contact(side: SupportSide, u: f64) -> Vec3 {
    let r = 1.0 + u / 5.0;
    match side {
        SupportSide::Left => Vec3::new(u, 0.0, 10.0 - r),
        SupportSide::Right => Vec3::new(u, r, 10.0),
    }
}

/// The contact point of the round of radius 1 of the rim of radius 5 at the height 3, with the mantle (left) or the
/// top (right): on the circle of radius 5 at the height 2, or of radius 4 at the height 3.
fn rim_contact(side: SupportSide, u: f64) -> Vec3 {
    match side {
        SupportSide::Left => Vec3::new(5.0 * cos(u), 5.0 * sin(u), 2.0),
        SupportSide::Right => Vec3::new(4.0 * cos(u), 4.0 * sin(u), 3.0),
    }
}

/// The range of the data of a curve.
fn data(curve: &Curve) -> (f64, f64) {
    let range = curve
        .domain(f64::NEG_INFINITY, f64::INFINITY)
        .range
        .expect("a curve with data");
    (range.lo(), range.hi())
}

/// Checks that `found` is the contact curve `exact` over [lo, hi]: its data span that range, and at every place the
/// curve in space, the curve on the blend it lies on and the curve on the support give the exact contact point.
fn check_contact(found: &CurveContinuation, support: &Surface, (lo, hi): (f64, f64), exact: impl Fn(f64) -> Vec3) {
    let (d0, d1) = data(&found.curve);
    assert!(
        same_parameter(d0, lo) && same_parameter(d1, hi),
        "[{d0}, {d1}] against [{lo}, {hi}]"
    );
    let Curve::Surface(on) = &found.curve else {
        panic!("a contact curve is a curve on its blend");
    };
    for k in 0..=PLACES {
        let u = part_bound(lo, hi, PLACES, k);
        let at = exact(u);
        let d = found.curve.eval(u).dist(at);
        assert!(d < FIT_MATCH, "the curve leaves the contact by {d:e} at {u}");
        let p = found.pcurves[0].eval(u);
        let d = on.surface().eval(p.x, p.y).dist(at);
        assert!(
            d < FIT_MATCH,
            "the curve on the blend leaves the contact by {d:e} at {u}"
        );
        let q = found.pcurves[1].eval(u);
        let d = support.eval(q.x, q.y).dist(at);
        assert!(
            d < FIT_MATCH,
            "the curve on the support leaves the contact by {d:e} at {u}"
        );
    }
}

#[test]
fn the_contact_curve_of_a_blend_has_a_continuation_and_other_curves_have_none() {
    let b = growing();
    for (side, other) in [
        (SupportSide::Left, SupportSide::Right),
        (SupportSide::Right, SupportSide::Left),
    ] {
        let (curve, carriers) = contact_edge(&b, side, 0.0, 10.0);
        assert!(ContactContinuation::of(&curve, carriers.clone(), LINEAR_RESOLUTION).is_some());
        // In either order of the two surfaces.
        let [on_blend, on_support] = carriers.clone();
        assert!(ContactContinuation::of(&curve, [on_support, on_blend.clone()], LINEAR_RESOLUTION).is_some());
        // The other support is not the one the curve touches.
        let (_, [_, on_other]) = contact_edge(&b, other, 0.0, 10.0);
        assert!(ContactContinuation::of(&curve, [on_blend, on_other], LINEAR_RESOLUTION).is_none());
    }
    // A line of the blend through the middle of its band ends with its data, but touches no support.
    let (_, [(blend, _), on_support]) = contact_edge(&b, SupportSide::Left, 0.0, 10.0);
    let points: [Vec2; 6] = std::array::from_fn(|k| Vec2::new(2.0 * k as f64, 0.0));
    let middle = NurbsCurve2::from_c2_quintics(&[0.0, 10.0], &[points], None)
        .expect("regular")
        .bounded([DomainLimit::EndOfData; 2]);
    let middle = PCurve::Nurbs2(Arc::new(middle));
    let curve = Curve::Surface(Arc::new(SurfaceCurve::new(blend.clone(), middle.clone())));
    assert!(
        ContactContinuation::of(&curve, [(blend.clone(), middle), on_support.clone()], LINEAR_RESOLUTION).is_none()
    );
    // A curve that goes on as it is has no end of data to continue beyond.
    let line = Curve::Line(Line::new(growing_contact(SupportSide::Left, 0.0), Vec3::X));
    let (_, carriers) = contact_edge(&b, SupportSide::Left, 0.0, 10.0);
    assert!(ContactContinuation::of(&line, carriers, LINEAR_RESOLUTION).is_none());
}

#[test]
fn the_end_of_a_contact_pcurve_can_lie_outside_the_surface_of_the_space_curve() {
    let band = growing();
    let (lo, hi) = band.data_range();
    let past = hi + (hi - lo) / 2.0;
    let longer = band.extended(lo, past);
    let (whole, carriers) = contact_edge(&longer, SupportSide::Left, lo, past);
    assert!(ContactContinuation::of(&whole, carriers.clone(), LINEAR_RESOLUTION).is_some());
    let short = Curve::Surface(Arc::new(SurfaceCurve::new(
        Surface::Blend(Arc::new(band)),
        carriers[0].1.clone(),
    )));
    assert!(short.evaluated_at(hi));
    assert!(!short.evaluated_at(past));
    assert!(ContactContinuation::of(&short, carriers, LINEAR_RESOLUTION).is_none());
}

#[test]
fn beyond_the_end_of_its_data_a_contact_curve_goes_on_as_the_blend_defines_it() {
    let b = growing();
    for side in [SupportSide::Left, SupportSide::Right] {
        let (curve, carriers) = contact_edge(&b, side, 0.0, 10.0);
        let support = carriers[1].0.clone();
        let continuation = ContactContinuation::of(&curve, carriers, LINEAR_RESOLUTION).expect("a contact curve");
        let exact = |u: f64| growing_contact(side, u);
        let ahead = continuation.beyond(None, 1, 12.0).expect("the blend goes on");
        check_contact(&ahead, &support, (10.0, 12.0), exact);
        let before = continuation.beyond(None, 0, -2.0).expect("the blend goes on");
        check_contact(&before, &support, (-2.0, 0.0), exact);
        // From the far end of an answer given before.
        let further = continuation.beyond(Some(&ahead), 1, 13.5).expect("the blend goes on");
        check_contact(&further, &support, (12.0, 13.5), exact);
    }
}

#[test]
fn a_scaled_blend_touches_the_images_of_its_supports() {
    // On a plane, both parameters of which are lengths, and on a cylinder, one of which is an angle: the places are
    // those of the image of the support, which lies beside the scaled blend, and the contact curve goes on there.
    for t in [
        Transform::from_scale(0.1),
        Transform::from_reflection(Vec3::X, Vec3::X).then(&Transform::from_scale(2.5)),
    ] {
        let blends: [(BlendSurface, ExactContact, [f64; 2], f64); 2] = [
            (growing(), growing_contact, [0.0, 10.0], 12.0),
            (rim_round(), rim_contact, [0.5, 1.5], 0.0),
        ];
        for (blend, exact, [u0, u1], beyond) in blends {
            let Some(Surface::Blend(scaled)) = blend.similar(&t) else {
                panic!("the image of a blend surface");
            };
            let match_there = FIT_MATCH * t.length_factor().max(1.0);
            for side in [SupportSide::Left, SupportSide::Right] {
                let support = blend
                    .support(side)
                    .surface()
                    .similar(&t)
                    .expect("the image of a support");
                let (on_blend, on_support, deviation) = scaled.contact_pcurves(side, u0, u1).expect("fits");
                assert!(deviation < match_there, "{deviation:e}");
                for k in 0..=PLACES {
                    let u = part_bound(u0, u1, PLACES, k);
                    let at = t.apply_point(exact(side, u));
                    let contact = scaled.contact(u, side).expect("a cross section");
                    assert!(contact.position.dist(at) < match_there);
                    assert!(support.eval(contact.uv.x, contact.uv.y).dist(at) < match_there);
                    let (p, q) = (on_blend.eval(u), on_support.eval(u));
                    assert!(
                        scaled.eval(p.x, p.y).dist(at) < match_there && support.eval(q.x, q.y).dist(at) < match_there
                    );
                }
                let surface = Surface::Blend(scaled.clone());
                let curve = Curve::Surface(Arc::new(SurfaceCurve::new(surface.clone(), on_blend.clone())));
                let carriers = [(surface, on_blend), (support.clone(), on_support)];
                let continuation =
                    ContactContinuation::of(&curve, carriers, LINEAR_RESOLUTION).expect("a contact curve");
                let ahead = usize::from(beyond > u1);
                let found = continuation.beyond(None, ahead, beyond).expect("the blend goes on");
                let from = if ahead == 1 { u1 } else { u0 };
                for k in 0..=PLACES {
                    let u = part_bound(from, beyond, PLACES, k);
                    let (at, q) = (t.apply_point(exact(side, u)), found.pcurves[1].eval(u));
                    assert!(
                        found.curve.eval(u).dist(at) < match_there && support.eval(q.x, q.y).dist(at) < match_there
                    );
                }
            }
        }
    }
}

#[test]
fn a_contact_curve_extended_across_its_data_is_one_curve_over_the_longer_range() {
    let b = growing();
    for side in [SupportSide::Left, SupportSide::Right] {
        let (curve, carriers) = contact_edge(&b, side, 0.0, 10.0);
        let support = carriers[1].0.clone();
        let own = CurveContinuation {
            curve: curve.clone(),
            pcurves: [carriers[0].1.clone(), carriers[1].1.clone()],
        };
        let continuation = ContactContinuation::of(&curve, carriers, LINEAR_RESOLUTION).expect("a contact curve");
        let exact = |u: f64| growing_contact(side, u);
        let longer = continuation.extended(&own, 1, 13.0).expect("the blend goes on");
        check_contact(&longer, &support, (0.0, 13.0), exact);
        // Across the other end as well, from the curve extended at the first: one curve beyond both.
        let both = continuation.extended(&longer, 0, -2.0).expect("the blend goes on");
        check_contact(&both, &support, (-2.0, 13.0), exact);
    }
}

#[test]
fn the_order_of_the_curves_of_a_continuation_is_that_of_its_surfaces() {
    // The support first: the curves of every answer come in that order.
    let b = growing();
    let (curve, [on_blend, on_support]) = contact_edge(&b, SupportSide::Right, 0.0, 10.0);
    let support = on_support.0.clone();
    let continuation =
        ContactContinuation::of(&curve, [on_support, on_blend], LINEAR_RESOLUTION).expect("a contact curve");
    let ahead = continuation.beyond(None, 1, 12.0).expect("the blend goes on");
    let swapped = CurveContinuation {
        curve: ahead.curve.clone(),
        pcurves: [ahead.pcurves[1].clone(), ahead.pcurves[0].clone()],
    };
    check_contact(&swapped, &support, (10.0, 12.0), |u| {
        growing_contact(SupportSide::Right, u)
    });
}

#[test]
fn an_extended_contact_curve_lies_where_the_curves_it_extends_lie_on_periodic_surfaces() {
    // The round of a rim: the mantle repeats around its axis and the blend around its cross section. Curves moved by
    // a period on either are the same curves on the surfaces, and the extension is laid where they lie.
    let b = rim_round();
    let side = SupportSide::Left;
    let (curve, carriers) = contact_edge(&b, side, 0.0, 2.0);
    let support = carriers[1].0.clone();
    let moved = [
        carriers[0].1.shifted(Vec2::new(0.0, TAU)),
        carriers[1].1.shifted(Vec2::new(-TAU, 0.0)),
    ];
    let own = CurveContinuation {
        curve: curve.clone(),
        pcurves: moved.clone(),
    };
    let continuation = ContactContinuation::of(&curve, carriers, LINEAR_RESOLUTION).expect("a contact curve");
    let longer = continuation.extended(&own, 1, 2.5).expect("the blend goes on");
    check_contact(&longer, &support, (0.0, 2.5), |u| rim_contact(side, u));
    for (laid, was) in longer.pcurves.iter().zip(&moved) {
        for u in [0.0, 1.0, 2.0] {
            let (p, q) = (laid.eval(u), was.eval(u));
            assert!(
                same_parameter(p.x, q.x) || (p.x - q.x).abs() < FIT_MATCH,
                "{p:?} against {q:?} at {u}"
            );
            assert!(
                same_parameter(p.y, q.y) || (p.y - q.y).abs() < FIT_MATCH,
                "{p:?} against {q:?} at {u}"
            );
        }
    }
}

#[test]
fn a_contact_curve_ends_where_its_blend_has_no_cross_section() {
    // Two tubes in a T, whose round runs out at both ends of its edge: within the edge the contact curve goes on,
    // beyond an end the blend has no cross section, and the continuation fails with that reason.
    let b = tubes_in_a_t(7.25, 10.0);
    let (curve, carriers) = contact_edge(&b, SupportSide::Left, -1.0, 1.0);
    let continuation = ContactContinuation::of(&curve, carriers, LINEAR_RESOLUTION).expect("a contact curve");
    let ahead = continuation.beyond(None, 1, 1.25).expect("the blend goes on");
    assert_eq!(data(&ahead.curve), (1.0, 1.25));
    assert_eq!(
        continuation.beyond(None, 1, PI / 2.0 + 0.25).err(),
        Some(DomainLimit::NoSection)
    );
    assert_eq!(
        continuation.beyond(None, 0, -PI / 2.0 - 0.25).err(),
        Some(DomainLimit::NoSection)
    );
}
