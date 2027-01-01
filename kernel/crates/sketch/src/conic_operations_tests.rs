//! Tests of what the operations of the sketch make of a conic: regions and their areas, its mirror image, its instances
//! in a pattern, its ends and its other points on geometry of the model, and what can be snapped to.

use pm_geometric_algorithms::Turns;
use pm_geometry::CurveEval;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3, sqrt};

use crate::conic_tests::{
    Implicit, again, by_name, conic, curve_of, fullness, geometric, placed, points, slanted, solved, triangles,
};
use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
use crate::derivation::{DerivationKind, Derived, DerivedKey};
use crate::edit::{SketchEdit, SplitPlace};
use crate::entity::{ConicEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject, SketchPointId};
use crate::pattern::{
    LinearStep, PatternAxis, PatternDirection, PatternExpressions, PatternSpec, Spacing, StepSpec, Steps,
};
use crate::shape::Shape;
use crate::sketch::Sketch;
use crate::snap_points::{SnapKind, snap_points};
use crate::test_support::{
    Nowhere, SOLVED, arc, circle, constrain, created, empty, entities, entity, fix, line, model, named, point,
    projected, with_model,
};

/// The area between the conic and its chord by the trapezoids of many points of its rational quadratic, extrapolated
/// from two numbers of them; positive.
fn segment_area(conic: &Implicit) -> f64 {
    let by = |count: u32| {
        let at: Vec<Vec2> = (0..=count).map(|k| conic.at(f64::from(k) / f64::from(count))).collect();
        at.windows(2)
            .map(|w| (w[0] - at[0]).cross(w[1] - at[0]) * 0.5)
            .sum::<f64>()
            .abs()
    };
    let (coarse, fine) = (by(2000), by(4000));
    fine + (fine - coarse) / 3.0
}

/// The area of a region.
fn area(region: &crate::regions::Region) -> f64 {
    region
        .loops
        .iter()
        .map(|l| l.signed_area().expect("converges"))
        .sum::<f64>()
        .abs()
}

/// The dimension of the fullness as an edit names it.
fn rho(s: &Sketch, conic: EntityId, value: f64) -> SketchEdit {
    by_name(s, Constraint::Value(V::Rho { conic, value }))
}

fn freedom(s: &Sketch) -> usize {
    s.analysis().degrees_of_freedom
}

#[test]
fn a_conic_and_its_chord_bound_a_region_of_the_area_between_them() {
    for (what, [start, end, apex]) in triangles() {
        // The flat one and the tiny one bound less than the regions tell from nothing.
        if ["flat", "tiny"].contains(&what) {
            continue;
        }
        for fullness in [0.02, 0.2, 0.5, 0.8, 0.98] {
            let mut s = empty();
            let id = conic(&mut s, start, end, apex, fullness);
            let c = points(&s, id);
            line(&mut s, c.start, c.end);
            let s = solved(&s);
            let expected = segment_area(&Implicit::of(&s, id));
            let regions = s.regions().unwrap_or_else(|e| panic!("{what}, {fullness}: {e:?}"));
            assert_eq!(regions.len(), 1, "{what}, {fullness}: the legs are construction lines");
            let found = area(&regions[0]);
            assert!(
                (found - expected).abs() < 1e-6 * expected + 1e-6,
                "{what}, {fullness}: {found} against {expected}"
            );
        }
    }
}

#[test]
fn a_line_across_a_conic_parts_its_region_and_two_conics_cross_in_theirs() {
    let at = Vec2::new;
    for fullness in [0.1, 0.5, 0.9] {
        let mut s = empty();
        let id = conic(&mut s, at(0.0, 0.0), at(10.0, 0.0), at(5.0, 8.0), fullness);
        let c = points(&s, id);
        line(&mut s, c.start, c.end);
        let across = [(4.0, -3.0), (4.0, 12.0)].map(|(x, y)| point(&mut s, x, y));
        line(&mut s, across[0], across[1]);
        let whole = segment_area(&Implicit::of(&s, id));
        let regions = s.regions().expect("regions");
        assert_eq!(regions.len(), 2, "{fullness}");
        assert!((regions.iter().map(area).sum::<f64>() - whole).abs() < 1e-6);
        // The same arc from the other side of the chord, moved up into the first: a lens and the rest of each.
        let mut s = empty();
        for (y, apex) in [(0.0, 8.0), (3.0 * fullness, -8.0)] {
            let id = conic(&mut s, at(0.0, y), at(10.0, y), at(5.0, y + apex), fullness);
            let c = points(&s, id);
            line(&mut s, c.start, c.end);
        }
        let regions = s.regions().expect("regions");
        assert!(regions.len() >= 3, "{fullness}: {}", regions.len());
        let first = regions.iter().map(area).sum::<f64>();
        assert!(first < 2.0 * whole && first > whole, "{fullness}: they overlap");
    }
}

/// A construction line held on x = 0.
fn upright(s: &mut Sketch) -> EntityId {
    let [start, end] = [-60.0, 60.0].map(|y| point(s, 0.0, y));
    fix(s, start);
    fix(s, end);
    let name = s.new_entity_name(Token::Line);
    s.insert_entity(name, EntityGeometry::Line(LineEntity { start, end }), true)
}

fn mirror(s: &Sketch, sources: &[EntityId], line: EntityId) -> SketchEdit {
    SketchEdit::Mirror {
        entities: sources.iter().map(|&e| named(&s.entity(e).name)).collect(),
        line: named(&s.entity(line).name),
    }
}

/// Checks that the conic `image` is the conic `source` mirrored at x = 0, by its points and its fullness.
fn assert_mirrored(s: &Sketch, source: EntityId, image: EntityId) {
    let (a, b) = (placed(s, source), placed(s, image));
    for (p, q) in [
        (a.start, b.start),
        (a.end, b.end),
        (a.apex, b.apex),
        (a.shoulder, b.shoulder),
    ] {
        assert!(q.dist(Vec3::new(-p.x, p.y, 0.0)) < SOLVED, "{p:?} {q:?}");
    }
    assert!((fullness(s, source) - fullness(s, image)).abs() < SOLVED);
}

#[test]
fn the_image_of_a_conic_is_a_conic_with_its_legs_that_follows_it() {
    let mut s = empty();
    let axis = upright(&mut s);
    let source = slanted(&mut s, 0.3);
    let s = solved(&s);
    let legs: Vec<EntityId> = s
        .own_entities()
        .filter(|&(id, e)| e.construction && id != axis)
        .map(|(id, _)| id)
        .collect();
    assert_eq!(legs.len(), 2);
    // With its legs selected or without them: a conic and two legs.
    for sources in [vec![source], vec![source, legs[0], legs[1]], vec![legs[1], source]] {
        let (after, made) = s.edit(&[mirror(&s, &sources, axis)]).expect("mirrored");
        let made = entities(&after, &made[0]);
        assert_eq!(made.len(), 3, "{sources:?}");
        let image = *made
            .iter()
            .find(|&&e| after.entity(e).geometry.token() == Token::Conic)
            .expect("a conic");
        assert_mirrored(&after, source, image);
        assert_eq!(freedom(&after), freedom(&s), "the image adds none");
        // The fullness of either is that of both.
        let (held, dimension) = after.edit(&[rho(&after, image, 0.7)]).expect("it holds");
        assert!((fullness(&held, source) - 0.7).abs() < SOLVED);
        assert_mirrored(&held, source, image);
        assert_eq!(freedom(&held), freedom(&after) - 1);
        let changed = held.set_value(&dimension[0][0], 0.2).expect("it follows");
        assert_mirrored(&changed, source, image);
        // Dragged at the image the source follows.
        let shoulder = points(&after, image).shoulder;
        let target = placed(&after, image).at_fullness(0.85);
        let dragged = after.drag(&after.point(shoulder).name, target).expect("drags");
        assert!((fullness(&dragged, source) - 0.85).abs() < 1e-3);
        assert_mirrored(&dragged, source, image);
        // With the fullness of either held, the shoulder of either takes its triangle along, and that of the other.
        for (dimensioned, dragged) in [(source, image), (image, source), (source, source), (image, image)] {
            let (held, _) = after.edit(&[rho(&after, dimensioned, 0.3)]).expect("it holds");
            for id in [source, image] {
                let name = &held.entity(id).name;
                assert!(held.analysis().is_fullness_held(name) && !after.analysis().is_fullness_held(name));
            }
            let shoulder = points(&held, dragged).shoulder;
            let to = placed(&held, dragged).shoulder + Vec3::new(3.0, 2.0, 0.0);
            let moved = held.drag(&held.point(shoulder).name, to).expect("drags");
            assert!(
                placed(&moved, dragged).shoulder.dist(to) < 1e-2,
                "{dimensioned:?}, {dragged:?}"
            );
            assert!((fullness(&moved, source) - 0.3).abs() < SOLVED);
            assert_mirrored(&moved, source, image);
        }
        // Mirrored again nothing is made.
        let nothing = SketchError::AlreadyMirrored(after.entity(axis).name.clone());
        for sources in [vec![source], vec![source, image], vec![image, legs[0]]] {
            assert_eq!(
                after.edit(&[mirror(&after, &sources, axis)]).err(),
                Some(nothing.clone())
            );
        }
        // Deleted the image leaves nothing.
        let (without, _) = after
            .edit(&[SketchEdit::RemoveEntity {
                entity: named(&after.entity(image).name),
            }])
            .expect("deleted");
        assert_eq!(
            (
                without.points().count(),
                without.entities().count(),
                without.constraints().count()
            ),
            (s.points().count(), s.entities().count(), s.constraints().count())
        );
    }
}

#[test]
fn a_conic_symmetric_about_the_axis_is_its_own_image_and_half_of_one_closes_with_its_other_half() {
    let at = Vec2::new;
    let mut s = empty();
    let axis = upright(&mut s);
    let whole = conic(&mut s, at(-6.0, 1.0), at(6.0, 1.0), at(0.0, 9.0), 0.4);
    let s = solved(&s);
    let (after, made) = s.edit(&[mirror(&s, &[whole], axis)]).expect("related");
    assert_eq!(entities(&after, &made[0]), Vec::new());
    assert_eq!(after.points().count(), s.points().count());
    let c = points(&after, whole);
    let dragged = after
        .drag(&after.point(c.start).name, Vec3::new(-9.0, 3.0, 0.0))
        .expect("drags");
    let p = placed(&dragged, whole);
    assert!(p.end.dist(Vec3::new(-p.start.x, p.start.y, 0.0)) < SOLVED);
    assert!(p.apex.x.abs() < SOLVED && p.shoulder.x.abs() < SOLVED);
    assert!((fullness(&dragged, whole) - 0.4).abs() < 1e-6);

    // From the top of the axis with a level tangent to the bottom of it.
    let mut s = empty();
    let axis = upright(&mut s);
    let half = conic(&mut s, at(0.0, 10.0), at(0.0, -4.0), at(9.0, 10.0), 0.6);
    let s = solved(&s);
    let (after, made) = s.edit(&[mirror(&s, &[half], axis)]).expect("mirrored");
    assert_eq!(entities(&after, &made[0]).len(), 3, "the other half and its legs");
    let regions = after.regions().expect("regions");
    assert_eq!(regions.len(), 1);
    let expected = 2.0 * segment_area(&Implicit::of(&after, half));
    assert!((area(&regions[0]) - expected).abs() < 1e-6 * expected);
}

/// A row of `count` instances every `distance` to the right.
fn row(distance: f64, count: u32) -> PatternSpec<crate::edit::SketchRef, crate::edit::SketchRef> {
    PatternSpec::Linear {
        first: PatternDirection {
            step: StepSpec::New(LinearStep {
                along: None,
                reverse: false,
                distance,
            }),
            spacing: Spacing::Step,
            count,
        },
        second: None,
    }
}

/// The entity that repeats `seed` `k` − 1 steps on.
pub(crate) fn instance(s: &Sketch, seed: EntityId, k: u32) -> Option<EntityId> {
    let steps = Steps::to((k, 1));
    s.entities()
        .find(|(_, e)| e.instance.is_some_and(|i| i.of == seed && i.steps == steps))
        .map(|(id, _)| id)
}

/// Checks that the conic `copy` is the conic `seed` moved by `by` to the right.
fn assert_moved(s: &Sketch, seed: EntityId, copy: EntityId, by: f64) {
    let (a, b) = (placed(s, seed), placed(s, copy));
    for (p, q) in [
        (a.start, b.start),
        (a.end, b.end),
        (a.apex, b.apex),
        (a.shoulder, b.shoulder),
    ] {
        assert!(q.dist(p + Vec3::X * by) < SOLVED, "{p:?} {q:?}");
    }
    assert!((fullness(s, seed) - fullness(s, copy)).abs() < SOLVED);
}

/// A row of four of the slanted conic with its legs, 20 apart, its first instance the seed; the seed.
fn repeated(fullness: f64) -> (Sketch, EntityId) {
    let mut s = empty();
    let seed = slanted(&mut s, fullness);
    let s = solved(&s);
    let seeds = s.own_entities().map(|(_, e)| named(&e.name)).collect();
    let (after, _) = s
        .edit(&[SketchEdit::AddPattern {
            seeds,
            layout: row(20.0, 4),
            expressions: Default::default(),
            skipped: Vec::new(),
        }])
        .expect("repeated");
    (after, seed)
}

#[test]
fn the_instances_of_a_conic_have_its_fullness_wherever_it_is_dimensioned_or_dragged() {
    let (s, seed) = repeated(0.3);
    let all = |s: &Sketch| {
        for k in 2..=4 {
            let copy = instance(s, seed, k).expect("the instance");
            assert_moved(s, seed, copy, 20.0 * f64::from(k - 1));
        }
        assert_eq!(
            s.own_entities().filter(|(_, e)| e.instance.is_some()).count(),
            9,
            "a conic and two legs in each"
        );
    };
    all(&s);
    let third = instance(&s, seed, 3).expect("the third");
    for dimensioned in [seed, third] {
        let (held, names) = s.edit(&[rho(&s, dimensioned, 0.75)]).expect("it holds");
        assert!((fullness(&held, seed) - 0.75).abs() < SOLVED);
        all(&held);
        assert_eq!(freedom(&held), freedom(&s) - 1);
        let changed = held.set_value(&names[0][0], 0.1).expect("it follows");
        assert!((fullness(&changed, seed) - 0.1).abs() < SOLVED);
        all(&changed);
        // Held once, the fullness of another of them says it again.
        let other = if dimensioned == seed { third } else { seed };
        match held.edit(&[rho(&held, other, 0.5)]) {
            Err(SketchError::Overconstrained(names)) => {
                let sketch = held.name().clone();
                // The step of the pattern has two, the first fullness is the third.
                assert_eq!(
                    names,
                    [4, 3].map(|k| Name::numbered(Some(sketch.clone()), Token::Constraint, k))
                );
            }
            refused => panic!("two fullnesses at once: {refused:?}"),
        }
    }
    // A drag of the shoulder of an instance leaves every triangle.
    let shoulder = points(&s, third).shoulder;
    let target = placed(&s, third).at_fullness(0.6);
    let dragged = s.drag(&s.point(shoulder).name, target).expect("drags");
    assert!(
        (fullness(&dragged, seed) - 0.6).abs() < 1e-3,
        "{}",
        fullness(&dragged, seed)
    );
    assert!(placed(&dragged, seed).apex.dist(placed(&s, seed).apex) < 1e-2);
    all(&dragged);
    // With a dimension on it the triangle goes along, also where that of the seed is dimensioned.
    let (held, _) = s.edit(&[rho(&s, seed, 0.3)]).expect("it holds");
    let to = placed(&held, third).shoulder + Vec3::new(1.0, 2.0, 0.0);
    let dragged = held.drag(&held.point(shoulder).name, to).expect("drags");
    assert!(placed(&dragged, third).shoulder.dist(to) < 1e-2);
    assert!((fullness(&dragged, seed) - 0.3).abs() < SOLVED);
    all(&dragged);
}

#[test]
fn a_cut_conic_takes_a_pattern_of_its_leg_along_with_the_points_only_that_one_had() {
    let mut s = empty();
    let seed = slanted(&mut s, 0.4);
    let s = solved(&s);
    let c = points(&s, seed);
    let is_first_leg = |e: &EntityGeometry<SketchPointId>| match e {
        EntityGeometry::Line(l) => [l.start, l.end].iter().all(|p| [c.start, c.apex].contains(p)),
        _ => false,
    };
    let leg = s
        .own_entities()
        .find(|(_, e)| is_first_leg(&e.geometry))
        .expect("a leg")
        .1;
    let (s, _) = s
        .edit(&[SketchEdit::AddPattern {
            seeds: vec![named(&leg.name)],
            layout: row(20.0, 3),
            expressions: Default::default(),
            skipped: Vec::new(),
        }])
        .expect("repeated");
    // Cut across its middle, and the half towards the start of the leg taken away: the step of the row begins there.
    let mut s = s;
    let half = Vec3::new(0.0, 30.0, 0.0);
    let middle = placed(&s, seed).shoulder;
    let (low, high) = (
        point(&mut s, middle.x, middle.y - half.y),
        point(&mut s, middle.x, middle.y + half.y),
    );
    line(&mut s, low, high);
    let s = solved(&s);
    let start = placed(&s, seed).start;
    let trimmed = SketchEdit::Trim {
        entity: named(&s.entity(seed).name),
        pick: start,
    };
    let (after, made) = s.edit(&[trimmed]).expect("trimmed");
    assert_eq!(after.patterns().count(), 0, "its only seed was a leg of the conic");
    assert_eq!(after.own_entities().filter(|(_, e)| e.instance.is_some()).count(), 0);
    let piece = after.entity_id(&made[0][0]).expect("the other half");
    assert!(placed(&after, piece).end.dist(placed(&s, seed).end) < SOLVED);
}

#[test]
fn a_conic_is_cut_in_one_instance_alone_and_at_the_seed_in_all() {
    let (s, seed) = repeated(0.4);
    let third = instance(&s, seed, 3).expect("the third");
    let name = s.entity(third).name.clone();
    let cut = curve_of(&s, third).eval(0.3);
    let (after, names) = s.split(&name, SplitPlace::Nearest(cut)).expect("split");
    assert_eq!(instance(&after, seed, 3), None, "it is the user's");
    assert_moved(&after, seed, instance(&after, seed, 2).expect("the second"), 20.0);
    let truth = Implicit::of(&s, third);
    let pieces = [0, 1].map(|k| after.entity_id(&names[k]).expect("a piece"));
    for piece in pieces {
        assert_eq!(after.entity(piece).geometry.token(), Token::Conic);
        for k in 0..=10 {
            let at = curve_of(&after, piece).eval(f64::from(k) / 10.0).xy();
            assert!(truth.distance(at) < 1e-6, "on the conic it was");
        }
    }
    // The seed: two seeds, whose instances meet as they do, tangent.
    let at = curve_of(&s, seed).eval(0.6);
    let seed_name = s.entity(seed).name.clone();
    let (after, names) = s.split(&seed_name, SplitPlace::Nearest(at)).expect("split");
    let pieces = [0, 1].map(|k| after.entity_id(&names[k]).expect("a piece"));
    let (_, pattern) = after.patterns().next().expect("the pattern");
    assert!(pieces.iter().all(|piece| pattern.seeds.contains(piece)));
    for k in 2..=4 {
        let copies = pieces.map(|piece| instance(&after, piece, k).expect("the piece there"));
        for (piece, copy) in pieces.into_iter().zip(copies) {
            assert_moved(&after, piece, copy, 20.0 * f64::from(k - 1));
        }
        assert_eq!(points(&after, copies[0]).end, points(&after, copies[1]).start);
    }
    // Trimmed at a line, the seed takes every instance along.
    let mut crossed = s.clone();
    let ends = [(9.0, -30.0), (9.0, 30.0)].map(|(x, y)| point(&mut crossed, x, y));
    ends.iter().for_each(|&p| fix(&mut crossed, p));
    line(&mut crossed, ends[0], ends[1]);
    let crossed = solved(&crossed);
    let trimmed = crossed
        .trim(&seed_name, curve_of(&crossed, seed).eval(0.95))
        .expect("trims");
    let (_, pattern) = trimmed.patterns().next().expect("the pattern");
    let piece = *pattern
        .seeds
        .iter()
        .find(|&&e| trimmed.entity(e).geometry.token() == Token::Conic)
        .expect("the piece is a seed");
    assert!((placed(&trimmed, piece).end.x - 9.0).abs() < SOLVED);
    for k in 2..=4 {
        let copy = instance(&trimmed, piece, k).expect("the piece there");
        assert_moved(&trimmed, piece, copy, 20.0 * f64::from(k - 1));
    }
}

/// Checks that every conic has two legs of its own, and that nothing else is there but the steps of the patterns: no leg
/// twice and none of a conic that is gone.
pub(crate) fn assert_each_has_its_legs(s: &Sketch, conics: usize) {
    let is_conic = |e: &EntityGeometry<SketchPointId>| e.token() == Token::Conic;
    let all: Vec<EntityId> = s
        .own_entities()
        .filter(|(_, e)| is_conic(&e.geometry))
        .map(|(id, _)| id)
        .collect();
    assert_eq!(all.len(), conics);
    let mut legs: Vec<EntityId> = all.iter().flat_map(|&conic| s.legs_of(conic)).collect();
    legs.sort_unstable();
    legs.dedup();
    assert_eq!(legs.len(), 2 * conics, "two legs for each");
    let steps = s.own_entities().filter(|&(e, _)| s.is_step(e)).count();
    let drawn = s.own_entities().filter(|(_, e)| e.construction).count();
    assert_eq!(drawn, legs.len() + steps, "no other construction line");
}

/// The sketch with a row of `count` of `seeds`, 20 apart.
pub(crate) fn with_row(s: &Sketch, seeds: &[EntityId], distance: f64, count: u32) -> Sketch {
    let seeds = seeds.iter().map(|&e| named(&s.entity(e).name)).collect();
    let pattern = SketchEdit::AddPattern {
        seeds,
        layout: row(distance, count),
        expressions: Default::default(),
        skipped: Vec::new(),
    };
    s.edit(&[pattern]).expect("repeated").0
}

/// The change of the only pattern to `count` instances of `seeds` without those `skipped`; its step stays.
fn changed_row(s: &Sketch, seeds: &[EntityId], count: u32, skipped: &[(u32, u32)]) -> SketchEdit {
    SketchEdit::SetPattern {
        pattern: named(&s.patterns().next().expect("a pattern").1.name),
        seeds: seeds.iter().map(|&e| named(&s.entity(e).name)).collect(),
        layout: PatternSpec::Linear {
            first: PatternDirection {
                step: StepSpec::Kept,
                spacing: Spacing::Step,
                count,
            },
            second: None,
        },
        expressions: Default::default(),
        skipped: skipped.to_vec(),
    }
}

#[test]
fn the_instances_of_a_conic_have_legs_whether_its_own_were_selected_or_not() {
    let mut s = empty();
    let seed = slanted(&mut s, 0.4);
    let s = solved(&s);
    let legs = s.legs_of(seed);
    assert_eq!(legs.len(), 2);
    for seeds in [vec![seed], vec![seed, legs[0], legs[1]], vec![legs[1], seed]] {
        let after = with_row(&s, &seeds, 20.0, 4);
        assert_each_has_its_legs(&after, 4);
        assert_eq!(after.patterns().next().expect("the pattern").1.seeds.len(), 3);
        // They are images of those of the seed.
        for k in 2..=4 {
            let copy = instance(&after, seed, k).expect("the instance");
            let there: Vec<Option<EntityId>> = legs.iter().map(|&leg| instance(&after, leg, k)).collect();
            assert_eq!(after.legs_of(copy).into_iter().map(Some).collect::<Vec<_>>(), there);
        }
    }
}

#[test]
fn a_pattern_without_the_legs_of_its_conic_stays_without_them_and_a_conic_it_gets_brings_its_own() {
    let mut s = empty();
    let seed = slanted(&mut s, 0.4);
    let s = solved(&s);
    let whole = with_row(&s, &[seed], 20.0, 3);
    // Left out on purpose, or stored without them.
    let (without, _) = whole.edit(&[changed_row(&whole, &[seed], 3, &[])]).expect("changes");
    let mut content = whole.content();
    let of_seed = whole.entity(seed).name.clone();
    content.patterns[0].seeds.retain(|name| *name == of_seed);
    content
        .entities
        .retain(|e| e.instance.as_ref().is_none_or(|i| i.of == of_seed));
    let stored = Sketch::from_content(whole.name().clone(), *whole.frame(), content).expect("restores");
    for s in [without, stored] {
        let seed = s.entity_id(&of_seed).expect("the conic");
        let only_the_conic = |s: &Sketch, count: usize| {
            assert_eq!(s.own_entities().filter(|(_, e)| e.instance.is_some()).count(), count);
        };
        only_the_conic(&s, 2);
        let (longer, _) = s.edit(&[changed_row(&s, &[seed], 5, &[])]).expect("changes");
        only_the_conic(&longer, 4);
        let at = curve_of(&s, seed).eval(0.6);
        let (cut, _) = s.split(&of_seed, SplitPlace::Nearest(at)).expect("split");
        only_the_conic(&cut, 4);
        // Another conic that is added to it.
        let mut two = s.clone();
        let second = slanted(&mut two, 0.7);
        let two = solved(&two);
        let (both, _) = two
            .edit(&[changed_row(&two, &[seed, second], 3, &[])])
            .expect("changes");
        only_the_conic(&both, 2 + 2 * 3);
    }
}

#[test]
fn a_conic_cut_in_one_instance_takes_its_legs_there_along_and_comes_back_whole() {
    let mut s = empty();
    let seed = slanted(&mut s, 0.4);
    let s = with_row(&solved(&s), &[seed], 20.0, 4);
    let third = instance(&s, seed, 3).expect("the third");
    let name = s.entity(third).name.clone();
    let at = curve_of(&s, third).eval(0.3);
    let (cut, _) = s.split(&name, SplitPlace::Nearest(at)).expect("split");
    assert_each_has_its_legs(&cut, 5);
    // The seed cut as well: the third stays as the user has it.
    let of_seed = s.entity(seed).name.clone();
    let at = curve_of(&cut, seed).eval(0.6);
    let (both, _) = cut.split(&of_seed, SplitPlace::Nearest(at)).expect("split");
    assert_each_has_its_legs(&both, 8);
    let third = Steps::to((3, 1));
    let there = both
        .own_entities()
        .filter(|(_, e)| e.instance.is_some_and(|i| i.steps == third));
    assert_eq!(there.count(), 0, "all of the third is the user's");
    // Skipped, what the user made of it stays; brought back, it is whole.
    let seeds = cut.patterns().next().expect("the pattern").1.seeds.clone();
    let (skipped, _) = cut.edit(&[changed_row(&cut, &seeds, 4, &[(3, 1)])]).expect("changes");
    let (back, _) = skipped.edit(&[changed_row(&skipped, &seeds, 4, &[])]).expect("changes");
    assert_each_has_its_legs(&back, 6);
}

#[test]
fn the_pieces_of_a_conic_have_their_legs_in_every_instance_also_of_a_later_pattern() {
    let mut s = empty();
    let seed = slanted(&mut s, 0.4);
    let s = with_row(&solved(&s), &[seed], 20.0, 3);
    let second = instance(&s, seed, 2).expect("the second");
    let s = with_row(&s, &[second], 100.0, 3);
    assert_each_has_its_legs(&s, 5);
    let of_seed = s.entity(seed).name.clone();
    let at = curve_of(&s, seed).eval(0.6);
    let (cut, names) = s.split(&of_seed, SplitPlace::Nearest(at)).expect("split");
    assert_each_has_its_legs(&cut, 10);
    let stored = Sketch::from_content(cut.name().clone(), *cut.frame(), cut.content()).expect("restores");
    assert_each_has_its_legs(&stored, 10);
    // One piece deleted takes its legs in every instance along.
    let (one, _) = cut
        .edit(&[SketchEdit::RemoveEntity {
            entity: named(&names[0]),
        }])
        .expect("deleted");
    assert_each_has_its_legs(&one, 5);
}

/// The conic drawn on three points of the sketch as the tool draws it, its shoulder aimed at the fullness `rho`.
fn drawn(s: &Sketch, [start, end, apex]: [SketchPointId; 3], rho: f64) -> (Sketch, EntityId) {
    let of = |p: SketchPointId| s.point(p).position;
    let middle = (of(start) + of(end)) * 0.5;
    let shape = Shape::Conic {
        start: named(&s.point(start).name),
        end: named(&s.point(end).name),
        apex: named(&s.point(apex).name),
        shoulder: middle + (of(apex) - middle) * rho,
    };
    let (after, names) = s.add_shape(shape, false).expect("drawn");
    let id = after.entity_id(&names[0]).expect("the conic");
    (after, id)
}

#[test]
fn a_conic_on_points_of_the_model_goes_along_and_does_not_turn_over() {
    let edge = |by: Vec3| [(1, by, by + Vec3::X * 10.0)];
    let (mut s, taken) = with_model(&edge(Vec3::ZERO));
    let base = s.entity(taken[0]).geometry.line().clone();
    let apex = point(&mut s, 4.0, 8.0);
    let (s, id) = drawn(&s, [base.start, base.end, apex], 0.35);
    assert_eq!(freedom(&s), 3, "the apex and the fullness");
    let side = |s: &Sketch| {
        let p = placed(s, id);
        (p.end - p.start).xy().cross((p.apex - p.start).xy())
    };
    for by in [
        Vec3::new(0.0, 2.0, 0.0),
        Vec3::new(3.0, 30.0, 0.0),
        Vec3::new(-400.0, 90.0, 0.0),
    ] {
        let moved = s
            .with_derived(&[projected(&edge(by))], &Nowhere)
            .expect("the sketch follows");
        let p = placed(&moved, id);
        assert!(p.start.dist(by) < SOLVED && p.end.dist(by + Vec3::X * 10.0) < SOLVED);
        assert!(side(&moved) > 0.0, "{by:?}: the apex stays above its chord");
        assert!(
            (fullness(&moved, id) - 0.35).abs() < 1e-6,
            "{by:?}: {}",
            fullness(&moved, id)
        );
        assert!(curve_of(&moved, id).eval(0.5).dist(p.shoulder) < SOLVED);
    }
}

/// What the outline of a face from (−7, −4) to `corner` yields: its four corners, `corner` the third of them, and the
/// lines between them.
fn outline(corner: Vec2) -> Derived {
    let mut derived = Derived::default();
    let from = Vec2::new(-7.0, -4.0);
    let corners = [from, Vec2::new(corner.x, from.y), corner, Vec2::new(from.x, corner.y)];
    let points: Vec<usize> = (1..)
        .zip(corners)
        .map(|(k, at)| derived.point(DerivedKey::new(Token::Projected, vec![model(k)]), at.with_z(0.0)))
        .collect();
    for k in 0..4 {
        let (start, end) = (points[k], points[(k + 1) % 4]);
        let key = DerivedKey::new(Token::Projected, vec![model(10 + k as u32)]);
        derived.entity(key, EntityGeometry::Line(LineEntity { start, end }));
    }
    derived
}

#[test]
fn a_conic_at_a_corner_of_a_face_goes_along_with_it_wherever_the_other_corners_go() {
    // The corner passes the apex, so that the conic has to follow it as a whole. Its other end is free.
    let corner = Vec2::new(13.0, 6.0);
    let (mut s, names) = empty()
        .edit(&[SketchEdit::AddDerivation {
            kind: DerivationKind::Convert,
            sources: vec![Reference::restore(EntityKind::Face, model(20))],
            construction: false,
            derived: outline(corner),
        }])
        .expect("the face is taken in");
    let lines = entities(&s, &names[0]);
    let start = s.entity(lines[1]).geometry.line().end;
    let [end, apex] = [(28.0, 8.0), (18.0, 19.0)].map(|(x, y)| point(&mut s, x, y));
    let (s, id) = drawn(&s, [start, end, apex], 0.6);
    let chord = |s: &Sketch| {
        let p = placed(s, id);
        p.start.dist(p.end)
    };
    for by in [Vec2::new(40.0, 20.0), Vec2::new(0.0, 70.0)] {
        let there = corner + by;
        let moved = s.with_derived(&[outline(there)], &Nowhere).expect("the sketch follows");
        assert!(placed(&moved, id).start.dist(there.with_z(0.0)) < SOLVED);
        let (full, length) = (fullness(&moved, id), chord(&moved));
        assert!((full - 0.6).abs() < 1e-6, "{by:?}: {full}");
        assert!((length - chord(&s)).abs() < 1e-2, "{by:?}: {length}");
    }
}

#[test]
fn an_apex_and_a_shoulder_on_points_of_the_model_take_the_conic_along() {
    // The edge ends in the point under test; the ends of the conic are free.
    let edge = |to: Vec3| [(1, Vec3::new(50.0, 50.0, 0.0), to)];
    for (what, to, target) in [
        ("apex", Vec3::new(5.0, 9.0, 0.0), Vec3::new(5.0, -20.0, 0.0)),
        ("apex", Vec3::new(5.0, 9.0, 0.0), Vec3::new(35.0, 12.0, 0.0)),
        ("shoulder", Vec3::new(5.0, 4.0, 0.0), Vec3::new(5.0, -30.0, 0.0)),
        ("shoulder", Vec3::new(5.0, 4.0, 0.0), Vec3::new(8.0, 60.0, 0.0)),
    ] {
        let (mut s, taken) = with_model(&edge(to));
        let held = s.entity(taken[0]).geometry.line().end;
        let [start, end] = [(0.0, 0.0), (10.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
        let id = if what == "apex" {
            let (drawn, id) = drawn(&s, [start, end, held], 0.5);
            s = drawn;
            id
        } else {
            let apex = point(&mut s, 5.0, 10.0);
            let conic = ConicEntity {
                start,
                end,
                apex,
                shoulder: held,
            };
            let id = entity(&mut s, EntityGeometry::Conic(conic));
            s.add_legs(id);
            s = solved(&s);
            id
        };
        assert_eq!(freedom(&s), 5, "{what}");
        let before = fullness(&s, id);
        let moved = s
            .with_derived(&[projected(&edge(target))], &Nowhere)
            .expect("the sketch follows");
        let p = placed(&moved, id);
        let at = if what == "apex" { p.apex } else { p.shoulder };
        assert!(at.dist(target) < SOLVED, "{what}");
        assert!(p.has_shoulder_between());
        assert!(
            (p.end - p.start).xy().cross((p.apex - p.start).xy()) > 0.0,
            "{what}, {target:?}: not turned over, {p:?}"
        );
        assert!(
            (fullness(&moved, id) - before).abs() < 0.2,
            "{what}: {}",
            fullness(&moved, id)
        );
    }
}

#[test]
fn four_points_of_the_model_that_give_no_conic_are_refused_and_reported_when_the_model_leaves_it() {
    // Two edges: the chord, and the median from the shoulder to the apex.
    let edges = |shoulder: Vec3| {
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        [(1, at(0.0, 0.0), at(10.0, 0.0)), (2, shoulder, at(5.0, 8.0))]
    };
    let on = Vec3::new(5.0, 3.0, 0.0);
    let (s, taken) = with_model(&edges(on));
    let [chord, median] = [0, 1].map(|k| s.entity(taken[k]).geometry.line().clone());
    let add = |s: &Sketch| {
        let of = |p: SketchPointId| named(&s.point(p).name);
        s.edit(&[SketchEdit::AddEntity {
            geometry: EntityGeometry::Conic(ConicEntity {
                start: of(chord.start),
                end: of(chord.end),
                apex: of(median.end),
                shoulder: of(median.start),
            }),
            construction: false,
        }])
    };
    let (fixed, names) = add(&s).expect("it lies on the median");
    assert_eq!(freedom(&fixed), 0);
    let id = fixed.entity_id(&names[0][0]).expect("the conic");
    assert!((fullness(&fixed, id) - 3.0 / 8.0).abs() < SOLVED);
    let beside = projected(&edges(Vec3::new(6.0, 3.0, 0.0)));
    assert!(
        fixed.with_derived(&[beside], &Nowhere).is_err(),
        "its shoulder leaves the median"
    );
    let (s, _) = with_model(&edges(Vec3::new(6.0, 3.0, 0.0)));
    assert!(add(&s).is_err());
    assert_eq!(
        model(1),
        s.derivations().next().expect("one").1.sources[0].name().clone()
    );
}

#[test]
fn what_can_be_snapped_to_on_a_conic_is_taken_by_the_relations_it_stands_for() {
    for fullness in [0.1, 0.5, 0.95] {
        let mut s = empty();
        let id = slanted(&mut s, fullness);
        let other = conic(
            &mut s,
            Vec2::new(4.0, 7.0),
            Vec2::new(12.0, 1.0),
            Vec2::new(3.0, 0.0),
            0.6,
        );
        let ends = [(8.0, -2.0), (7.0, 12.0)].map(|(x, y)| point(&mut s, x, y));
        let across = line(&mut s, ends[0], ends[1]);
        let s = solved(&s);
        let offered = snap_points(
            &s.snap_curves(),
            &[],
            Some(Vec3::new(-3.0, 2.0, 0.0)),
            Turns::None,
            0..=0,
        )
        .expect("the curves meet");
        let name = |e: EntityId| s.entity(e).name.clone();
        let of_conics: Vec<_> = offered
            .iter()
            .filter(|p| match &p.kind {
                SnapKind::Intersection { curve_a, curve_b, .. } => [curve_a, curve_b]
                    .into_iter()
                    .any(|c| *c == name(id) || *c == name(other)),
                // A foot, a tangent point, a quadrant, a middle, a centre, an outermost point or a piercing is none a
                // conic takes.
                SnapKind::Quadrant { curve, .. }
                | SnapKind::Tangent { curve }
                | SnapKind::Foot { curve, .. }
                | SnapKind::Midpoint { curve }
                | SnapKind::ArcMiddle { curve }
                | SnapKind::Center { curve }
                | SnapKind::Outermost { curve, .. }
                | SnapKind::Pierce { curve } => {
                    assert!(*curve != name(id) && *curve != name(other), "{:?}", p.kind);
                    false
                }
            })
            .collect();
        assert!(!of_conics.is_empty(), "{fullness}");
        let on_line = of_conics
            .iter()
            .filter(|p| matches!(&p.kind, SnapKind::Intersection { curve_b, .. } if *curve_b == name(across)))
            .count();
        assert!(on_line >= 2, "{fullness}: the line crosses both");
        for snap in of_conics {
            let SnapKind::Intersection { curve_a, curve_b, .. } = &snap.kind else {
                unreachable!("only crossings are left")
            };
            let mut with = s.clone();
            let p = point(&mut with, snap.position.x, snap.position.y);
            let edits = [curve_a, curve_b].map(|curve| {
                let curve = with.entity_id(curve).expect("a curve");
                by_name(&with, geometric(G::PointOnCurve { point: p, curve }))
            });
            let (held, _) = with.edit(&edits).expect("what is offered is accepted");
            assert!(
                held.point(p).position.dist(snap.position) < 1e-6,
                "{fullness}: it lies there"
            );
            let moved = again(&s, id, &held);
            assert_eq!(placed(&held, moved), placed(&s, id), "{fullness}: and nothing moves");
        }
    }
}

#[test]
fn a_conic_and_a_line_that_passes_both_its_ends_part_with_the_ends_of_neither() {
    // Trimmed between two crossings of one line, a conic leaves its two ends as conics of the same curve.
    for rho in [0.2, 0.5, 0.9] {
        let at = Vec2::new;
        let mut s = empty();
        let id = conic(&mut s, at(0.0, 0.0), at(10.0, 0.0), at(5.0, 8.0), rho);
        let height = 0.5 * 8.0 * rho;
        let ends = [(-5.0, height), (15.0, height)].map(|(x, y)| point(&mut s, x, y));
        ends.iter().for_each(|&p| fix(&mut s, p));
        line(&mut s, ends[0], ends[1]);
        let s = solved(&s);
        let truth = Implicit::of(&s, id);
        let trimmed = s
            .trim(&s.entity(id).name, curve_of(&s, id).eval(0.5))
            .expect("the middle goes");
        let left: Vec<EntityId> = trimmed
            .own_entities()
            .filter(|(_, e)| e.geometry.token() == Token::Conic)
            .map(|(id, _)| id)
            .collect();
        assert_eq!(left.len(), 2);
        for piece in left {
            let c = curve_of(&trimmed, piece);
            for k in 0..=8 {
                assert!(truth.distance(c.eval(f64::from(k) / 8.0).xy()) < 1e-6);
            }
        }
        let mut constrained = trimmed.clone();
        constrain(
            &mut constrained,
            geometric(G::Fix {
                point: points(&s, id).start,
            }),
        );
        assert!(constrained.edit(&[]).is_ok());
    }
}

#[test]
fn a_point_of_a_conic_put_onto_a_point_of_the_model_takes_the_conic_along_and_keeps_it_there() {
    // The vertex under test is the end of an edge at the origin, away from the conic, below its chord.
    let edge = |to: Vec3| [(1, Vec3::new(50.0, 50.0, 0.0), to)];
    let ways = [
        (10.0, 0.0),
        (-10.0, 0.0),
        (0.0, 12.0),
        (0.0, -12.0),
        (-20.0, 15.0),
        (20.0, 30.0),
    ];
    for role in 0..4 {
        let (mut s, taken) = with_model(&edge(Vec3::ZERO));
        let held = s.entity(taken[0]).geometry.line().end;
        let corners = [(3.0, 2.0), (18.0, 4.0), (8.0, 15.0)].map(|(x, y)| point(&mut s, x, y));
        let (s, id) = drawn(&s, corners, 0.6);
        let side = placed(&s, id).height();
        let put = SketchEdit::MergePoints {
            keep: named(&s.point(held).name),
            remove: named(&s.point(points(&s, id).to_array()[role]).name),
        };
        let (merged, _) = s.edit(&[put]).expect("put onto the vertex");
        let check = |s: &Sketch, at: Vec3, what: &str| {
            let c = placed(s, id);
            assert!(c.to_array()[role].dist(at) < SOLVED, "point {role}, {what}: {c:?}");
            assert!(c.has_shoulder_between(), "point {role}, {what}: {c:?}");
            assert!(c.height() * side > 0.0, "point {role}, {what}: turned over, {c:?}");
        };
        check(&merged, Vec3::ZERO, "merged");
        for (x, y) in ways {
            let to = Vec3::new(x, y, 0.0);
            let moved = merged.with_derived(&[projected(&edge(to))], &Nowhere);
            check(&moved.expect("follows the vertex"), to, &format!("moved to {to:?}"));
        }
    }
}

#[test]
fn a_shoulder_put_into_the_origin_leaves_a_line_from_there_where_it_is() {
    let mut s = empty();
    let [start, end, apex] = [Vec2::new(10.0, 50.0), Vec2::new(-30.0, -20.0), Vec2::new(-0.6, 43.2)];
    let id = conic(&mut s, start, end, apex, 0.6);
    let far = point(&mut s, 29.0, 14.0);
    let origin = s.origin();
    line(&mut s, origin, far);
    let s = solved(&s);
    let put = SketchEdit::MergePoints {
        keep: named(&s.point(origin).name),
        remove: named(&s.point(points(&s, id).shoulder).name),
    };
    let (after, _) = s.edit(&[put]).expect("the conic goes to the origin");
    let now = placed(&after, id);
    assert!(now.shoulder.length() < SOLVED && now.has_shoulder_between(), "{now:?}");
    assert!((fullness(&after, id) - 0.6).abs() < 1e-3, "{now:?}");
    let went = after.point(far).position.dist(s.point(far).position);
    assert!(went < SOLVED, "the end of the line went by {went}");
}

#[test]
fn a_start_in_the_origin_that_is_cut_off_stays_on_the_conic_where_the_piece_still_gives_it() {
    // The conic starts in the origin and ends beyond the circle by a length: where that is a tenth of a millimetre, its
    // points do not say well enough how it runs to the origin, which is four hundred times as far.
    for (beyond, stays) in [(10.0, true), (1.0, true), (0.1, false)] {
        let mut s = empty();
        let origin = s.origin();
        let corners = [(40.0, 0.0), (15.0, 30.0)].map(|(x, y)| point(&mut s, x, y));
        let (drawn, id) = drawn(&s, [origin, corners[0], corners[1]], 0.6);
        s = drawn;
        // A circle about the end, which leaves a piece of that length.
        circle(&mut s, corners[0], beyond);
        let whole = placed(&s, id);
        let trim = SketchEdit::Trim {
            entity: named(&s.entity(id).name),
            pick: curve_of(&s, id).eval(0.3),
        };
        let (after, _) = s.edit(&[trim]).expect("it is trimmed");
        let (piece, is) = after
            .own_entities()
            .find_map(|(id, e)| match &e.geometry {
                EntityGeometry::Conic(_) => Some((id, placed(&after, id))),
                _ => None,
            })
            .expect("a piece is left");
        assert!(is.end.dist(whole.end) < SOLVED, "{beyond}: {is:?}");
        assert!((is.start.dist(is.end) - beyond).abs() < SOLVED, "{beyond}: {is:?}");
        assert!(is.has_shoulder_between(), "{beyond}: {is:?}");
        let on = Constraint::Geometric(G::PointOnCurve {
            point: origin,
            curve: piece,
        });
        assert_eq!(after.constraints().any(|(_, c)| c.constraint == on), stays, "{beyond}");
    }
}

#[test]
fn a_cut_that_leaves_a_piece_without_a_curve_is_refused() {
    // A piece of a micrometre is straight within the resolution, whether it is one of an arc or of a conic.
    for (is_conic, pick) in [(true, 0.3), (false, 1.5)] {
        let mut s = empty();
        let [start, end, apex] = [(0.0, 0.0), (40.0, 0.0), (15.0, 30.0)].map(|(x, y)| point(&mut s, x, y));
        let id = match is_conic {
            true => {
                let (drawn, id) = drawn(&s, [start, end, apex], 0.6);
                s = drawn;
                id
            }
            false => {
                let center = point(&mut s, 20.0, -10.0);
                let mid = point(&mut s, 20.0, sqrt(500.0) - 10.0);
                arc(&mut s, center, end, mid, start)
            }
        };
        circle(&mut s, end, 1e-3);
        let s = solved(&s);
        let name = s.entity(id).name.clone();
        let at = curve_of(&s, id).eval(pick);
        let near = curve_of(&s, id).eval(if is_conic { 1.0 - 1e-6 } else { 1e-6 });
        for cut in [
            SketchEdit::Trim {
                entity: named(&name),
                pick: at,
            },
            SketchEdit::Split {
                entity: named(&name),
                at: SplitPlace::Nearest(near),
            },
        ] {
            assert_eq!(
                s.edit(&[cut]).err(),
                Some(SketchError::Degenerate(name.clone())),
                "{is_conic}"
            );
        }
    }
}

#[test]
fn a_conic_that_comes_out_as_none_in_the_edit_that_draws_it_is_refused() {
    // Its shoulder is put onto a fixed point beyond the chord in the same edit, on the straight line of the median, so
    // that every equation holds.
    let mut s = empty();
    let corners = [(3.0, 2.0), (18.0, 4.0), (8.0, 15.0)].map(|(x, y)| point(&mut s, x, y));
    for corner in corners {
        fix(&mut s, corner);
    }
    let far = point(&mut s, 13.0, -9.0);
    fix(&mut s, far);
    let s = solved(&s);
    let [start, end, apex] = corners.map(|p| named(&s.point(p).name));
    let draw = SketchEdit::AddShape {
        shape: Shape::Conic {
            start,
            end,
            apex,
            shoulder: Vec3::new(9.0, 9.0, 0.0),
        },
        construction: false,
    };
    let put = SketchEdit::MergePoints {
        keep: named(&s.point(far).name),
        remove: created(0, 1),
    };
    let (_, names) = s.edit(std::slice::from_ref(&draw)).expect("it is drawn");
    let refused = s.edit(&[draw, put]).err();
    assert_eq!(refused, Some(SketchError::Degenerate(names[0][0].clone())));
}

#[test]
fn a_conic_that_only_as_full_as_its_triangle_meets_its_leg_is_refused() {
    // The conic touches its leg at the end and nowhere else, unless it runs along both legs: its distance from a point
    // of the leg falls with the square of what is left between the shoulder and the apex, so that the solver comes to
    // a solution by the root of its target before that.
    let mut s = empty();
    let [start, end, apex] = [(0.0, 0.0), (40.0, 0.0), (15.0, 30.0)].map(|(x, y)| point(&mut s, x, y));
    for corner in [start, end, apex] {
        fix(&mut s, corner);
    }
    let (mut s, id) = drawn(&s, [start, end, apex], 0.6);
    let leg = line(&mut s, end, apex);
    let on_leg = point(&mut s, 27.0, 16.0);
    constrain(
        &mut s,
        Constraint::Geometric(G::Midpoint {
            point: on_leg,
            curve: leg,
        }),
    );
    let beside_leg = point(&mut s, 27.0, 15.0);
    fix(&mut s, beside_leg);
    let s = solved(&s);
    let through = |point| {
        let point = named(&s.point(point).name);
        let curve = named(&s.entity(id).name);
        s.edit(&[SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(G::PointOnCurve { point, curve }),
        }])
    };
    let refused = through(on_leg).map(|(s, _)| 1.0 - fullness(&s, id));
    assert_eq!(refused, Err(SketchError::Degenerate(s.entity(id).name.clone())));
    // A conic that is nearly as full is one, by a point it passes as well as by the dimension.
    let (passed, _) = through(beside_leg).expect("a conic passes beside its leg");
    assert!(fullness(&passed, id) < 0.999, "{}", fullness(&passed, id));
    let (full, _) = s.edit(&[rho(&s, id, 0.9999)]).expect("a fullness that is asked for");
    assert!((fullness(&full, id) - 0.9999).abs() < 1e-6, "{}", fullness(&full, id));
    // And it goes on so: what the sketch has already is not refused with the next edit.
    let next = full.edit(&[SketchEdit::AddPoint {
        position: Vec3::X * 90.0,
    }]);
    assert!(next.is_ok(), "{:?}", next.err());
}

#[test]
fn a_tangency_of_a_cut_conic_with_a_curve_between_its_ends_stays_at_the_end_it_is_at() {
    let ends = [Vec2::ZERO, Vec2::new(60.0, 0.0)];
    for (is_first, held) in [(true, ends[0]), (false, ends[1])] {
        let mut s = empty();
        let bow = conic(&mut s, ends[0], ends[1], Vec2::new(20.0, 50.0), 0.5);
        let c = points(&s, bow);
        // The arc runs back from the end of the conic to its start; the tangency is at the end that comes first in it.
        let (through, center) = (point(&mut s, 30.0, -20.0), point(&mut s, 30.0, 12.5));
        let back = arc(&mut s, center, c.end, through, c.start);
        for corner in [c.start, c.end, c.apex] {
            fix(&mut s, corner);
        }
        let (curve_a, curve_b) = if is_first { (bow, back) } else { (back, bow) };
        let tangent = by_name(&s, Constraint::Geometric(G::Tangent { curve_a, curve_b }));
        let before = s.edit(&[tangent]).expect("the arc turns").0;
        let at = placed(&before, bow).shoulder;
        let split = SketchEdit::Split {
            entity: named(&before.entity(bow).name),
            at: SplitPlace::Nearest(at),
        };
        let after = before.edit(&[split]).expect("the shoulder is no end").0;
        let (_, relation) = after
            .constraints()
            .find(|(_, r)| {
                matches!(r.constraint, Constraint::Geometric(G::Tangent { curve_a, curve_b })
                    if [curve_a, curve_b].contains(&again(&before, back, &after)))
            })
            .expect("the tangency of the arc stays");
        let Constraint::Geometric(G::Tangent { curve_a, curve_b }) = relation.constraint else {
            unreachable!("found as a tangency")
        };
        let piece = if is_first { curve_a } else { curve_b };
        let piece = placed(&after, piece);
        assert!(
            [piece.start, piece.end]
                .iter()
                .any(|p| (p.xy() - held).length() < SOLVED),
            "the piece at {held:?}, not {piece:?}"
        );
        for (_, p) in before.points() {
            if let Ok(SketchObject::Point(now)) = after.object(&p.name) {
                assert!(
                    after.point(now).position.dist(p.position) < 1e-6,
                    "{} moved",
                    p.name.to_text()
                );
            }
        }
    }
}

#[test]
fn a_point_on_a_conic_stays_on_a_piece_that_tells_where_the_conic_runs_at_it() {
    // The first piece is a fifth of a millimetre of a conic of more than a hundred: 60 mm away its points, rounded, put
    // the conic some micrometres beside.
    let mut s = empty();
    let [start, end, apex] = [(0.0, 0.0), (-71.5, -117.2), (0.0, -137.9)].map(|(x, y)| Vec2::new(x, y));
    let id = conic(&mut s, start, end, apex, 0.6);
    let curve = curve_of(&s, id);
    let [at, near] = [0.4, 0.001].map(|t| curve.eval(t));
    let held = point(&mut s, at.x, at.y);
    let on = by_name(&s, Constraint::Geometric(G::PointOnCurve { point: held, curve: id }));
    let before = s.edit(&[on]).expect("it lies there").0;
    let split = SketchEdit::Split {
        entity: named(&before.entity(id).name),
        at: SplitPlace::Nearest(near),
    };
    let after = before.edit(&[split]).expect("both pieces are conics").0;
    for (_, p) in before.points() {
        if let Ok(SketchObject::Point(now)) = after.object(&p.name) {
            let moved = after.point(now).position.dist(p.position);
            assert!(moved < LINEAR_RESOLUTION, "{} moved by {moved}", p.name.to_text());
        }
    }
    let (_, curve) = after
        .constraints()
        .find_map(|(_, c)| c.constraint.held_on_curve())
        .expect("the point stays on the conic");
    let long = placed(&after, curve);
    assert!(long.start.dist(long.end) > 100.0, "on the short piece {long:?}");
}

/// A relation of an instance asks for the centre of the pattern, and a move of a shoulder counts for nothing against
/// one of any other point: the conic gets fuller or flatter, all instances alike.
#[test]
fn a_shoulder_that_is_the_centre_of_a_pattern_goes_where_an_instance_asks_for_it_unless_the_fullness_is_held() {
    let mut s = empty();
    let [start, end, apex] = [(31.0, 40.0), (-7.0, 42.0), (35.0, -4.0)].map(|(x, y)| Vec2::new(x, y));
    let seed = conic(&mut s, start, end, apex, 0.66);
    let of = points(&s, seed);
    let (s, _) = s
        .edit(&[SketchEdit::AddPattern {
            seeds: vec![named(&s.entity(seed).name)],
            layout: PatternSpec::Circular {
                axis: PatternAxis::Center(named(&s.point(of.shoulder).name)),
                count: 3,
                turn: None,
            },
            expressions: PatternExpressions::default(),
            skipped: Vec::new(),
        }])
        .expect("repeated");
    let instances = |s: &Sketch, what: fn(&EntityGeometry<SketchPointId>) -> bool| -> Vec<EntityId> {
        let instances = s.entities().filter(|(_, e)| e.instance.is_some() && what(&e.geometry));
        instances.map(|(id, _)| id).collect()
    };
    for leg in instances(&s, |g| matches!(g, EntityGeometry::Line(_))) {
        for (x, y) in [(40.0, 9.0), (10.0, 0.0), (20.0, 15.0)] {
            let mut asked = s.clone();
            let on = point(&mut asked, x, y);
            fix(&mut asked, on);
            constrain(&mut asked, geometric(G::PointOnCurve { point: on, curve: leg }));
            let after = solved(&asked);
            for instance in instances(&after, |g| matches!(g, EntityGeometry::Conic(_))) {
                let [is, seeds] = [instance, seed].map(|id| fullness(&after, id));
                assert!((is - seeds).abs() < SOLVED, "{leg:?}, ({x}, {y}): {is} and {seeds}");
            }
            // Where its fullness is held, the conic goes along as a whole.
            constrain(
                &mut asked,
                Constraint::Value(V::Rho {
                    conic: seed,
                    value: 0.66,
                }),
            );
            assert!((fullness(&solved(&asked), seed) - 0.66).abs() < SOLVED);
        }
    }
}
