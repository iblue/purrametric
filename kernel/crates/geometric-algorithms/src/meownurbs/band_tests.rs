//! Tests of the band of a ring: the chains by length, their correspondence by anchors or by the least twist, and the
//! band's size and places.

use std::f64::consts::TAU;

use pm_geometry::{Circle, Continuity, Curve, Frame, Line};

use super::super::{MeowEdge, MeowEdgeKind};
use super::*;

/// A circle of `radius` about the z axis at the height `z`, as an edge without a face beside, its parameter starting
/// at the angle `start` from x.
fn circle(radius: f64, z: f64, start: f64) -> MeowEdge {
    let x = Vec3::new(pm_numerics::cos(start), pm_numerics::sin(start), 0.0);
    let frame = Frame::new(Vec3::new(0.0, 0.0, z), Vec3::Z, x).expect("not parallel");
    MeowEdge {
        curve: Curve::Circle(Circle::new(frame, radius)),
        t0: 0.0,
        t1: TAU,
        kind: MeowEdgeKind::Chosen { beside: None },
    }
}

/// The square of side `side` about the z axis at the height `z`, counterclockwise about z from its corner at
/// (−side / 2, −side / 2), as four edges.
fn square(side: f64, z: f64) -> Vec<MeowEdge> {
    let h = 0.5 * side;
    let corners = [
        Vec3::new(-h, -h, z),
        Vec3::new(h, -h, z),
        Vec3::new(h, h, z),
        Vec3::new(-h, h, z),
    ];
    (0..4)
        .map(|k| {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            MeowEdge {
                curve: Curve::Line(Line::new(a, (b - a).normalize())),
                t0: 0.0,
                t1: side,
                kind: MeowEdgeKind::Chosen { beside: None },
            }
        })
        .collect()
}

/// The pieces of the edges `edges` in order, along their curves or against them.
fn pieces(edges: std::ops::Range<usize>, forward: bool) -> Vec<FillEdge> {
    let mut out: Vec<FillEdge> = edges
        .map(|edge| FillEdge {
            edge,
            forward,
            continuity: Continuity::G0,
            joins: true,
            joint_tolerance: LINEAR_RESOLUTION,
        })
        .collect();
    if !forward {
        out.reverse();
    }
    out
}

/// The ring between the chain of the edges `a` along their curves and the chain of the edges after them against
/// theirs: the source and the pieces in a row, chain a's first.
fn ring(a: Vec<MeowEdge>, b: Vec<MeowEdge>) -> (MeowSource, Vec<FillEdge>, usize) {
    let (na, nb) = (a.len(), b.len());
    let mut chain = pieces(0..na, true);
    chain.extend(pieces(na..na + nb, false));
    let mut edges = a;
    edges.extend(b);
    (MeowSource { edges }, chain, na)
}

#[test]
fn a_circle_by_length_has_its_points_at_their_share_of_the_turn() {
    let (src, chain, _) = ring(vec![circle(10.0, 0.0, 0.0)], vec![circle(5.0, 0.0, 0.0)]);
    let a = ByLength::new(&src, &chain, 0..1);
    // (by chords, a share of the square of the angle of one chord short of the arc)
    assert!(
        (a.length - TAU * 10.0).abs() < 1e-4 * TAU * 10.0,
        "the length {}",
        a.length
    );
    for x in [0.0, 0.125, 0.5, 0.9] {
        let p = a.point(&src, &chain, x);
        let angle = pm_numerics::atan2(p.y, p.x).rem_euclid(TAU);
        assert!((angle - TAU * x).abs() < 1e-9, "at {x}: the angle {angle}");
    }
    // (the share is taken modulo one)
    assert!(a.point(&src, &chain, 1.25).dist3(a.point(&src, &chain, 0.25)) < 1e-9);
}

#[test]
fn a_correspondence_by_anchors_moves_each_anchor_onto_its_partner_and_is_linear_between() {
    let anchors = vec![(0.0, 0.1), (0.25, 0.4), (0.5, 0.6)];
    let c = Correspondence::Anchored(anchors.clone());
    for &(x, y) in &anchors {
        assert!((c.to_b(x).rem_euclid(1.0) - y).abs() < 1e-12, "{x} to {}", c.to_b(x));
        assert!((c.to_a(y).rem_euclid(1.0) - x).abs() < 1e-12, "{y} to {}", c.to_a(y));
    }
    // halfway between the second and the third anchor, and between the last and the first round the ring
    assert!((c.to_b(0.375) - 0.5).abs() < 1e-12);
    assert!((c.to_b(0.75).rem_euclid(1.0) - 0.85).abs() < 1e-12);
    for x in [0.05, 0.3, 0.7, 0.99] {
        assert!(
            (c.to_a(c.to_b(x)).rem_euclid(1.0) - x).abs() < 1e-12,
            "{x} there and back"
        );
    }
}

#[test]
fn a_turned_correspondence_is_the_general_one_with_a_single_anchor() {
    let turn = 0.3;
    let (turned, anchored) = (
        Correspondence::Turned(turn),
        Correspondence::Anchored(vec![(0.0, turn)]),
    );
    for x in [0.0, 0.2, 0.65, 0.95] {
        let (a, b) = (turned.to_b(x).rem_euclid(1.0), anchored.to_b(x).rem_euclid(1.0));
        assert!((a - b).abs() < 1e-12, "at {x}: {a} and {b}");
    }
}

#[test]
fn the_squares_of_a_prism_are_anchored_at_their_corners() {
    // The upper square runs against its curves: from its corner (−5, −5) clockwise seen from above, the way of the
    // ring; each corner is the nearest point of the other square to the corner below or above it.
    let (src, chain, first) = ring(square(10.0, 0.0), square(10.0, 10.0));
    let a = ByLength::new(&src, &chain, 0..first);
    let b = ByLength::new(&src, &chain, first..chain.len());
    let found = anchors(&src, &chain, &a, &b).expect("the corners are each other's nearest points");
    assert_eq!(found.len(), 4, "{found:?}");
    for &(x, y) in &found {
        let (pa, pb) = (a.point(&src, &chain, x), b.point(&src, &chain, 1.0 - y));
        assert!(
            (pa.x - pb.x).abs() < 1e-9 && (pa.y - pb.y).abs() < 1e-9,
            "{pa:?} below {pb:?}"
        );
    }
}

#[test]
fn the_least_twist_turns_a_circle_onto_the_one_beside_it() {
    // Chain b starts a quarter turn on and runs the other way: at the same place the two lie radially apart.
    let (src, chain, first) = ring(vec![circle(10.0, 0.0, 0.0)], vec![circle(10.0, 5.0, 0.25 * TAU)]);
    let a = ByLength::new(&src, &chain, 0..first);
    let b = ByLength::new(&src, &chain, first..chain.len());
    let turn = least_twist(&src, &chain, &a, &b);
    let c = Correspondence::Turned(turn);
    // (the twist is flat at its least: the sum tells turns apart down to a few billionths of a turn)
    for x in [0.0, 0.3, 0.8] {
        let (pa, pb) = (a.point(&src, &chain, x), b.point(&src, &chain, 1.0 - c.to_b(x)));
        assert!(
            (pa.x - pb.x).abs() < 1e-6 && (pa.y - pb.y).abs() < 1e-6,
            "at {x}: {pa:?} and {pb:?}"
        );
    }
}

#[test]
fn the_band_of_a_tube_is_as_long_as_its_rims_and_as_wide_as_their_distance() {
    let (src, chain, first) = ring(vec![circle(10.0, 0.0, 0.0)], vec![circle(10.0, 20.0, 0.0)]);
    let band = Band::new(&src, &chain, first).expect("a band");
    assert!((band.l - TAU * 10.0).abs() < 1e-4 * TAU * 10.0, "round {}", band.l);
    assert!((band.w - 20.0).abs() < 1e-9, "across {}", band.w);
    // chain a along +u at v = 0 from its start, chain b along −u at v = w, above the point of chain a at the same u
    let (ta, tb) = (0.3, 1.1);
    // (u by the share of the length: of a circle, by the share of the turn)
    let qa = band.uv(0, ta);
    assert!(qa.y == 0.0 && (qa.x - band.l * ta / TAU).abs() < 1e-9, "{qa:?}");
    let qb = band.uv(1, tb);
    assert!(qb.y == band.w, "{qb:?}");
    let pa_at = |u: f64| src.curve(0).eval((u / band.l * TAU).rem_euclid(TAU));
    let pb = src.curve(1).eval(tb);
    let below = pa_at(qb.x);
    assert!(
        (pb.x - below.x).abs() < 1e-6 && (pb.y - below.y).abs() < 1e-6,
        "{pb:?} above {below:?}"
    );
    // (u falls along chain b, which runs against its curve)
    assert!(band.uv(1, tb - 0.1).x < qb.x);
}

#[test]
fn chains_on_each_other_bound_no_band() {
    let (src, chain, first) = ring(vec![circle(10.0, 0.0, 0.0)], vec![circle(10.0, 0.0, 0.0)]);
    assert_eq!(Band::new(&src, &chain, first).err(), Some(MeowFailure::NoDomain));
}
