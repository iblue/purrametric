//! Conics drawn at random, cut and put together. What a cut leaves lies on the conic that was cut, and nothing else
//! moves by it; a merge of two points leaves every conic as full as it was that nothing asks for another fullness; and
//! a conic runs on from an arc or another conic in its curvature and in the change of that, without going far; and a
//! corner of a conic with a line, an arc or another conic is rounded without moving any of them.
//! The conic a piece is measured against is that of the corners and the fullness alone ([`Implicit`]). A case depends
//! on its number only, so that one that fails is found again.

use std::f64::consts::TAU;

use pm_geometry::{Curve, CurveEval};
use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec2, sin_cos};

use crate::conic_fillet_tests::kink;
use crate::conic_tests::{
    Implicit, OFF, again, apart_in_curvature, by_name, conic, continues, curve_of, fullness, points, solved,
};
use crate::constraint::{Constraint, GeometricConstraint as G};
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::{ConicEntity, EntityGeometry};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject, SketchPointId};
use crate::sketch::Sketch;
use crate::test_support::{arc, empty, entity, line, named, point};

/// How many conics are cut, and how many sketches of three conics are put together: a second of a build together.
const CASES: u64 = 300;

/// The radius of the disc the conics are drawn in, in mm.
const PAPER: f64 = 60.0;

/// The least height of a triangle over its chord as a share of the chord: a flatter one is as good as straight.
const FLAT: f64 = 0.1;

/// How many places of a piece are measured, besides its start.
const PLACES: u32 = 16;

/// Numbers drawn at random.
struct Hand(SplitMix64);

impl Hand {
    fn new(case: u64) -> Hand {
        Hand(SplitMix64::new(case))
    }

    /// A number from `from` to `to`.
    fn between(&mut self, from: f64, to: f64) -> f64 {
        from + (to - from) * (self.0.next_u64() as f64 / u64::MAX as f64)
    }

    /// A place on the paper.
    fn place(&mut self) -> Vec2 {
        let (sin, cos) = sin_cos(self.between(0.0, TAU));
        Vec2::new(cos, sin) * self.between(0.0, PAPER)
    }

    /// The corners of a triangle that is not flat: the start, the end and the apex of a conic.
    fn triangle(&mut self) -> [Vec2; 3] {
        loop {
            let [start, end, apex] = [self.place(), self.place(), self.place()];
            let chord = end - start;
            if chord.cross(apex - start).abs() > FLAT * chord.dot(chord) && chord.length() > 1.0 {
                return [start, end, apex];
            }
        }
    }
}

/// How far the point that moved farthest between the two sketches moved, of those both have.
fn farthest_move(before: &Sketch, after: &Sketch) -> f64 {
    let moved = before.points().filter_map(|(_, p)| match after.object(&p.name) {
        Ok(SketchObject::Point(now)) => Some(after.point(now).position.dist(p.position)),
        _ => None,
    });
    moved.fold(0.0, f64::max)
}

/// How far the part of the curve between two parameters leaves its chord.
fn bulge(curve: &Curve, [from, to]: [f64; 2]) -> f64 {
    let [start, end] = [from, to].map(|t| curve.eval(t));
    let along = (end - start).normalized().expect("a part has a length");
    let places = (0..=PLACES).map(|k| from + (to - from) * f64::from(k) / f64::from(PLACES));
    places
        .map(|t| along.cross(curve.eval(t) - start).length())
        .fold(0.0, f64::max)
}

/// The conics of a sketch.
fn conics(s: &Sketch) -> Vec<EntityId> {
    let all = s.entities();
    all.filter(|(_, e)| matches!(e.geometry, EntityGeometry::Conic(_)))
        .map(|(id, _)| id)
        .collect()
}

/// A conic with something on it, by the number of the case: a point held on it, and a line from its end, an arc or
/// another conic between its ends that is tangent to it, named first or second in the relation.
fn with_company(case: u64, hand: &mut Hand) -> Option<(Sketch, EntityId)> {
    let mut s = empty();
    let [start, end, apex] = hand.triangle();
    let id = conic(&mut s, start, end, apex, hand.between(0.05, 0.95));
    let c = points(&s, id);
    let place = curve_of(&s, id).eval(hand.between(0.02, 0.98));
    let held = point(&mut s, place.x, place.y);
    let mut relations = vec![G::PointOnCurve { point: held, curve: id }];
    let beyond = start + end - apex;
    let partner = match case % 4 {
        0 => None,
        1 => {
            let far = point(&mut s, beyond.x, beyond.y);
            Some(line(&mut s, c.end, far))
        }
        2 => {
            let (sagitta, chord) = (hand.between(0.2, 0.8), end - start);
            let up = Vec2::new(-chord.y, chord.x) * (0.5 * sagitta);
            let (middle, half) = ((start + end) * 0.5, 0.5 * chord.length());
            let radius = half * (1.0 + sagitta * sagitta) / (2.0 * sagitta);
            let through = middle + up;
            let center = through - up * (radius / up.length());
            let [center, through] = [center, through].map(|p| point(&mut s, p.x, p.y));
            Some(arc(&mut s, center, c.end, through, c.start))
        }
        _ => {
            let shoulder = (start + end) * 0.5 + (beyond - (start + end) * 0.5) * 0.5;
            let [apex, shoulder] = [beyond, shoulder].map(|p| point(&mut s, p.x, p.y));
            let other = ConicEntity {
                start: c.end,
                end: c.start,
                apex,
                shoulder,
            };
            Some(entity(&mut s, EntityGeometry::Conic(other)))
        }
    };
    if let Some(partner) = partner {
        let (curve_a, curve_b) = if case % 8 < 4 { (id, partner) } else { (partner, id) };
        relations.push(G::Tangent { curve_a, curve_b });
    }
    let edits: Vec<SketchEdit> = relations
        .into_iter()
        .map(|relation| by_name(&s, Constraint::Geometric(relation)))
        .collect();
    Some((s.edit(&edits).ok()?.0, id))
}

#[test]
fn a_cut_leaves_pieces_of_the_conic_and_moves_nothing() {
    let mut cut = 0;
    for case in 0..CASES {
        let mut hand = Hand::new(case);
        let Some((before, id)) = with_company(case, &mut hand) else {
            continue;
        };
        let whole = Implicit::of(&before, id);
        // A cut as near to an end as one can be made by hand, or anywhere.
        let t = match case % 3 {
            0 => hand.between(0.0005, 0.01),
            1 => hand.between(0.99, 0.9995),
            _ => hand.between(0.05, 0.95),
        };
        let split = SketchEdit::Split {
            entity: named(&before.entity(id).name),
            at: SplitPlace::Nearest(curve_of(&before, id).eval(t)),
        };
        let after = match before.edit(&[split]) {
            Ok((after, _)) => after,
            // A piece that is straight within the resolution is none.
            Err(refusal) => {
                let part = if t < 0.5 { [0.0, t] } else { [t, 1.0] };
                let bulge = bulge(&curve_of(&before, id), part);
                assert!(
                    bulge < LINEAR_RESOLUTION,
                    "case {case}, cut at {t}: {refusal:?}, bulging by {bulge}"
                );
                continue;
            }
        };
        cut += 1;
        let moved = farthest_move(&before, &after);
        assert!(moved < OFF, "case {case}, cut at {t}: a point moved by {moved}");
        let pieces: Vec<EntityId> = conics(&after)
            .into_iter()
            .filter(|&piece| before.entity_id(&after.entity(piece).name).is_err())
            .collect();
        assert_eq!(pieces.len(), 2, "case {case}");
        for piece in pieces {
            let curve = curve_of(&after, piece);
            for k in 0..=PLACES {
                let off = whole.distance(curve.eval(f64::from(k) / f64::from(PLACES)).xy());
                assert!(
                    off < OFF,
                    "case {case}, cut at {t}: a piece lies {off} beside the conic"
                );
            }
        }
    }
    assert!(cut > CASES * 9 / 10, "only {cut} of {CASES} were cut");
}

/// Whether nothing asks the conic for another fullness: no other entity and no relation has its shoulder.
fn is_as_full_as_it_likes(s: &Sketch, conic: EntityId) -> bool {
    let shoulder = points(s, conic).shoulder;
    let others = s.entities().filter(|&(id, _)| id != conic);
    let is_used = others.flat_map(|(_, e)| e.geometry.points()).any(|p| p == shoulder);
    !is_used && shoulder != s.origin()
}

#[test]
fn a_merge_of_two_points_leaves_a_conic_as_full_as_it_was() {
    let mut merged = 0;
    for case in 0..CASES {
        let mut hand = Hand::new(case);
        let mut s = empty();
        // The second and the third start on a point of the sketch, at times on the origin.
        for k in 0..3 {
            let [start, end, apex] = hand.triangle();
            let id = conic(&mut s, start, end, apex, hand.between(0.05, 0.95));
            let on: Vec<SketchPointId> = s.points().map(|(p, _)| p).collect();
            let own = points(&s, id).to_array();
            let free: Vec<SketchPointId> = on.into_iter().filter(|p| !own.contains(p)).collect();
            if k > 0 {
                let keep = free[hand.0.below(free.len() as u64) as usize];
                let merge = SketchEdit::MergePoints {
                    keep: named(&s.point(keep).name),
                    remove: named(&s.point(own[0]).name),
                };
                s = match s.edit(&[merge]) {
                    Ok((s, _)) => s,
                    Err(_) => s,
                };
            }
        }
        let all: Vec<SketchPointId> = s.points().map(|(p, _)| p).collect();
        let [keep, remove] = [(); 2].map(|()| all[hand.0.below(all.len() as u64) as usize]);
        let merge = SketchEdit::MergePoints {
            keep: named(&s.point(keep).name),
            remove: named(&s.point(remove).name),
        };
        let Ok((after, _)) = s.edit(&[merge]) else {
            continue;
        };
        merged += 1;
        for id in conics(&s) {
            let Ok(now) = after.entity_id(&s.entity(id).name) else {
                continue;
            };
            if is_as_full_as_it_likes(&s, id) && is_as_full_as_it_likes(&after, now) {
                let (was, is) = (fullness(&s, id), fullness(&after, now));
                assert!(
                    (is - was).abs() < 1e-5,
                    "case {case}: {id:?} was {was} full and is {is}"
                );
            }
        }
    }
    assert!(merged > CASES / 3, "only {merged} of {CASES} merges are possible");
}

/// How far a corner of a conic or an end of an arc may move at most where a conic is to go on from it, as a share of the
/// size of the paper, but in one case of [`RARE`].
const NEAR: f64 = 0.5;

/// One case in this many may move farther, or have no solution: a conic goes on from an arc in the change of its
/// curvature only at a vertex of its own, which can lie far from the end it has.
const RARE: u64 = 12;

/// A conic from the origin along a direction near +x, and an arc or another conic that comes from the left and ends
/// there along +x, both bending to the left.
fn bending_alike(case: u64, hand: &mut Hand) -> (Sketch, EntityId, EntityId) {
    let mut s = empty();
    let (sin, cos) = sin_cos(hand.between(-0.4, 0.4));
    let turned = |x: f64, y: f64| Vec2::new(x * cos - y * sin, x * sin + y * cos);
    let apex = turned(hand.between(5.0, 30.0), 0.0);
    let end = turned(hand.between(5.0, 50.0), hand.between(12.0, 40.0));
    let id = conic(&mut s, Vec2::ZERO, end, apex, hand.between(0.1, 0.9));
    let joint = points(&s, id).start;
    let other = if case.is_multiple_of(2) {
        let (radius, sweep) = (hand.between(10.0, 60.0), hand.between(0.3, 2.5));
        let at = |angle: f64| {
            let (sin, cos) = sin_cos(angle);
            Vec2::new(-sin, 1.0 - cos) * radius
        };
        let [center, start, middle] =
            [Vec2::new(0.0, radius), at(sweep), at(sweep / 2.0)].map(|p| point(&mut s, p.x, p.y));
        arc(&mut s, center, start, middle, joint)
    } else {
        let start = Vec2::new(-hand.between(5.0, 50.0), hand.between(12.0, 40.0));
        let apex = Vec2::new(-hand.between(5.0, 30.0), 0.0);
        let shoulder = start * 0.5 + (apex - start * 0.5) * hand.between(0.1, 0.9);
        let [start, apex, shoulder] = [start, apex, shoulder].map(|p| point(&mut s, p.x, p.y));
        let other = ConicEntity {
            start,
            end: joint,
            apex,
            shoulder,
        };
        entity(&mut s, EntityGeometry::Conic(other))
    };
    (solved(&s), id, other)
}

#[test]
fn a_conic_runs_on_in_its_curvature_and_in_the_change_of_it() {
    let mut rare = [0, 0];
    for case in 0..CASES {
        let (before, id, other) = bending_alike(case, &mut Hand::new(case));
        for (changes, rare) in [false, true].into_iter().zip(&mut rare) {
            let edit = continues(&before, id, other, changes);
            let Ok((after, _)) = before.edit(&[edit]) else {
                *rare += 1;
                continue;
            };
            let off = apart_in_curvature(&after, [id, other], changes).expect("they meet");
            assert!(off < OFF, "case {case}, {changes}: apart by {off}");
            let shoulders: Vec<SketchPointId> = conics(&before).iter().map(|&e| points(&before, e).shoulder).collect();
            let corners = before.points().filter(|(p, _)| !shoulders.contains(p));
            let moved = corners.map(|(p, was)| after.point(p).position.dist(was.position));
            if moved.fold(0.0, f64::max) > NEAR * PAPER {
                *rare += 1;
            }
        }
    }
    assert_eq!(rare[0], 0, "a curvature is a matter of the fullness");
    assert!(rare[1] <= CASES / RARE, "{} of {CASES} go far or not at all", rare[1]);
}

/// The least share of the corners in ten that a round of [`ROUND`] fits into: the curves are longer than it needs, but
/// for sharp corners and conics that bend into the corner.
const ROUNDED_IN_TEN: u64 = 7;

/// The largest radius of the rounds, in mm: a twentieth of the paper.
const ROUND: f64 = PAPER / 20.0;

#[test]
fn a_round_at_a_corner_with_a_conic_moves_nothing_and_leaves_the_sketch_as_free() {
    let mut rounded = 0;
    for case in 0..CASES {
        let mut hand = Hand::new(case);
        let mut s = empty();
        let [start, end, apex] = hand.triangle();
        let id = conic(&mut s, start, end, apex, hand.between(0.1, 0.9));
        let c = points(&s, id);
        let (corner, at) = if case.is_multiple_of(2) {
            (c.start, start)
        } else {
            (c.end, end)
        };
        match case % 3 {
            0 => {
                let far = hand.place();
                let far = point(&mut s, far.x, far.y);
                line(&mut s, corner, far);
            }
            1 => {
                let (radius, turn) = (hand.between(10.0, 40.0), hand.between(0.0, TAU));
                let on = |angle: f64| {
                    let (sin, cos) = sin_cos(turn + angle);
                    Vec2::new(cos, sin) * radius
                };
                let center = at - on(0.0);
                let [center, mid, far] = [center, center + on(0.6), center + on(1.2)].map(|p| point(&mut s, p.x, p.y));
                arc(&mut s, center, corner, mid, far);
            }
            _ => {
                let [_, far, second] = hand.triangle();
                let other = conic(&mut s, at, far, second, hand.between(0.1, 0.9));
                let own = points(&s, other).start;
                s.merge(corner, own).expect("they lie on each other");
            }
        }
        let Ok((before, _)) = s.edit(&[]) else { continue };
        let radius = hand.between(0.2, ROUND);
        let edit = SketchEdit::Fillet {
            corner: named(&before.point(corner).name),
            radius,
        };
        let (after, created) = match before.edit(&[edit]) {
            Ok(done) => done,
            Err(SketchError::Degenerate(_)) => continue,
            Err(other) => panic!("case {case}: {other:?}"),
        };
        rounded += 1;
        // The middle of an arc goes to the middle of what is left of it; the ends of all curves and the corner stay.
        for (a, b) in before.entities().filter_map(|(_, e)| e.geometry.ends()) {
            for p in [a, b].map(|p| before.point(p)) {
                if let Ok(SketchObject::Point(now)) = after.object(&p.name) {
                    let moved = after.point(now).position.dist(p.position);
                    assert!(moved < OFF, "case {case}: {:?} moved by {moved}", p.name);
                }
            }
        }
        let free = |s: &Sketch| s.analysis().degrees_of_freedom;
        assert_eq!(free(&after), free(&before), "case {case}");
        let round = after.entity_id(&created[0][0]).expect("the round");
        for id in conics(&before) {
            let now = again(&before, id, &after);
            let whole = Implicit::of(&before, id);
            let part = curve_of(&after, now);
            let off = (0..=PLACES).map(|k| whole.distance(part.eval(f64::from(k) / f64::from(PLACES)).xy()).abs());
            let off = off.fold(0.0, f64::max);
            assert!(off < OFF, "case {case}: the rest of a conic lies {off} beside it");
            let kink = kink(&after, now, round);
            assert!(kink * ROUND < OFF, "case {case}: a kink of {kink}");
        }
    }
    assert!(rounded > CASES * ROUNDED_IN_TEN / 10, "{rounded} of {CASES} rounded");
}
