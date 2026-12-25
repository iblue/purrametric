//! What a sketch takes from two faces of the block at once, which have an edge and its corners in common.

use std::collections::BTreeMap;

use pm_api::file::write_part;
use pm_features::prelude::*;
use pm_features::{BasePlane, Located, Need, PlaneChoice};
use pm_naming::{Name, Token};
use pm_numerics::{Vec2, Vec3};
use pm_protocol::sketch::{ConstraintSpec as C, DerivationKindSpec, SketchOp, SketchRef as R};
use pm_sketch::{EntityGeometry, SketchContent};

use crate::bench::{Bench, FOUND, con, created, derive, edge, face, line, pt};
use crate::event::EVENTS;
use crate::is_same;
use crate::scene::{Model, block};

#[test]
fn an_edge_that_two_converted_faces_share_is_one_line_however_often_the_part_regenerates() {
    let scene = block();
    for on_front in [true, false] {
        let mut model = (scene.build)(scene.start);
        let plane = if on_front { BasePlane::Front } else { BasePlane::Right };
        let sketch = model.bench.sketch_on(PlaneChoice::Base(plane));
        let input = model.bench.input(&sketch).clone();
        // The upright edge at (40, 0), which something uses, and both faces at it.
        let edge = model.bench.id(&edge(&input, Vec3::new(40.0, 0.0, 5.0)));
        let faces = [0, 1].map(|k| model.bench.id(&face(&input, Token::Side, k)));
        let start = pt(Vec2::new(-10.0, -10.0));
        let line = |at: u32| line(created(at), created(at + 1));
        let along = con(C::Parallel {
            line_a: created(2),
            line_b: R::Name { name: edge },
        });
        model
            .bench
            .edited(&sketch, &[start, pt(Vec2::new(-10.0, 5.0)), line(0), along]);
        model
            .bench
            .edited(&sketch, &[derive(DerivationKindSpec::Convert, &faces, false)]);
        let first = model.bench.solved(&sketch).content();
        // The line that is drawn, and the seven edges of the two faces.
        assert_eq!(first.entities.len(), 1 + 7, "{plane:?}");
        for step in scene.steps.iter().take(3).copied().chain([scene.start]) {
            model.set(step).expect("regenerates");
            let now = model.bench.solved(&sketch).content();
            let counts = |c: &SketchContent| (c.points.len(), c.entities.len());
            assert_eq!(counts(&now), counts(&first), "{plane:?} at {step:?}");
        }
        assert!(is_same(&model.bench.solved(&sketch).content(), &first), "{plane:?}");
    }
}

/// How far the outline of the two faces is moved, in mm.
const MOVED: f64 = 2.5;

/// The offset of the yield of a request.
fn offset(distance: f64) -> DerivationKindSpec {
    DerivationKindSpec::Offset { distance }
}

/// The faces of the block, which the tests take two by two.
const FACES: [(Token, usize); 6] = [
    (Token::Side, 0),
    (Token::Side, 1),
    (Token::Side, 2),
    (Token::Side, 3),
    (Token::Start, 0),
    (Token::End, 0),
];

/// The block with a sketch that has the edges of two of its faces and their offset outward by [`MOVED`], in a plane
/// from which every edge of the block is seen on its own; its name and the corners of the two faces in it.
fn outline(taken: [usize; 2]) -> (Model, Name, [Vec<Vec3>; 2]) {
    let scene = block();
    let mut model = (scene.build)(scene.start);
    let (_, plane) = model.bench.plane(Vec3::Z * 30.0, Vec3::new(0.3, -0.5, 1.0));
    let sketch = model.bench.sketch_on(plane);
    let input = model.bench.input(&sketch).clone();
    let names = taken.map(|k| face(&input, FACES[k].0, FACES[k].1));
    let ids = names.each_ref().map(|f| model.bench.id(f));
    model.bench.edited(
        &sketch,
        &[
            derive(offset(MOVED), &ids, false),
            derive(DerivationKindSpec::Convert, &ids, true),
        ],
    );
    let frame = *model.bench.solved(&sketch).frame();
    let corners = names.map(|name| {
        let faces = input.world().faces();
        let (id, _) = faces.iter().find(|(_, f)| *f.name() == name).expect("the face");
        let lanes = input.world().face(id).loops().flat_map(|lp| lp.lanes());
        let points = lanes.map(|lane| lane.start_vertex().expect("a corner").point());
        points.map(|p| frame.local(p).xy().with_z(0.0)).collect()
    });
    (model, sketch, corners)
}

/// An edge taken twice: as it is, by its ends, and moved, by the way from it to its offset across it.
struct Moved {
    /// What the edge is called under both derivations.
    name: String,
    ends: [Vec3; 2],
    way: Vec3,
}

/// The lines of `Offset 1` with the lines of `Convert 1` they come from.
///
/// # Panics
/// If one does not run beside its edge at the distance `distance`.
fn moved(s: &SketchContent, distance: f64) -> Vec<Moved> {
    let place = |name: &Name| s.points.iter().find(|p| p.name == *name).expect("a point").position;
    let lines = |by: &str| -> Vec<(String, [Vec3; 2])> {
        let of = s.entities.iter().filter_map(|e| match &e.geometry {
            EntityGeometry::Line(l) => Some((e.name.to_text(), [place(&l.start), place(&l.end)])),
            _ => None,
        });
        of.filter_map(|(name, ends)| Some((name.split_once(by)?.1.to_string(), ends)))
            .collect()
    };
    let taken = lines("Convert 1 · ");
    let beside = |(name, [a, b]): (String, [Vec3; 2])| {
        let (_, ends) = taken.iter().find(|(n, ..)| *n == name).expect("the edge itself");
        let along = (ends[1] - ends[0]).normalized().expect("an edge has a length");
        let across = |end: Vec3| (end - ends[0]) - along * along.dot(end - ends[0]);
        let (way, other) = (across(a), across(b));
        assert!(
            (way - other).length() < FOUND,
            "{name} runs askew: {way:?} and {other:?}"
        );
        assert!((way.length() - distance).abs() < FOUND, "{name} lies {way:?} away");
        Moved { name, ends: *ends, way }
    };
    lines("Offset 1 · ").into_iter().map(beside).collect()
}

/// The names of the lines of `now` that lie on the other side of their edge than in `first`; an edge that is new or
/// gone has no other side.
fn turned_over(first: &[Moved], now: &[Moved]) -> Vec<String> {
    let turned = now.iter().filter(|m| {
        let had = first.iter().find(|f| f.name == m.name);
        had.is_some_and(|had| had.way.dot(m.way) < 0.0)
    });
    turned.map(|m| m.name.clone()).collect()
}

/// Per edge of the faces the offset of `sketch` is taken from now, which of them it bounds, by the order in which they
/// were taken.
fn bounds(bench: &Bench, sketch: &Name) -> BTreeMap<String, Vec<usize>> {
    let input = bench.input(sketch);
    let derivations = bench.solved(sketch).derivations();
    let mut of_kind = derivations.filter(|(_, d)| d.kind.token() == Token::Offset);
    let (_, taken) = of_kind.next().expect("the offset");
    let mut bounds: BTreeMap<String, Vec<usize>> = BTreeMap::new();
    for (k, reference) in taken.sources.iter().enumerate() {
        for hit in reference.resolve(input, Need::Many).expect("the face is there").hits {
            let Located::Face(face) = hit else { panic!("a face") };
            for edge in input.world().edges_and_vertices(&[face]).0 {
                let name = input.name_of(Located::Edge(edge)).to_text();
                bounds.entry(format!("Projected({name})")).or_default().push(k);
            }
        }
    }
    bounds
}

/// Every two faces of the block, the first the one taken first.
fn pairs() -> impl Iterator<Item = [usize; 2]> {
    let all = 0..FACES.len();
    all.clone()
        .flat_map(move |a| all.clone().map(move |b| [a, b]))
        .filter(|[a, b]| a != b)
}

#[test]
fn the_offset_of_two_faces_goes_away_from_the_face_of_each_edge() {
    for taken in pairs() {
        let (model, sketch, corners) = outline(taken);
        let found = moved(&model.bench.solved(&sketch).content(), MOVED);
        let shared = corners[0].iter().any(|p| corners[1].iter().any(|q| p.dist(*q) < FOUND));
        assert_eq!(found.len(), if shared { 7 } else { 8 }, "{taken:?}");
        for m in &found {
            let is_of = |face: &&Vec<Vec3>| m.ends.iter().all(|end| face.iter().any(|p| p.dist(*end) < FOUND));
            let face = corners.iter().find(is_of).expect("an edge of a face taken");
            let middle = face.iter().fold(Vec3::ZERO, |sum, p| sum + *p) * (1.0 / face.len() as f64);
            let from_the_face = (m.ends[0] - middle).dot(m.way);
            assert!(from_the_face > 0.0, "{taken:?}: {} goes into its face", m.name);
        }
    }
}

#[test]
fn the_offset_of_two_faces_keeps_its_side_whatever_happens_to_the_block() {
    let (mut count, mut turned) = (0, Vec::new());
    for taken in pairs().filter(|[a, b]| a < b) {
        let (model, sketch, _) = outline(taken);
        let first = moved(&model.bench.solved(&sketch).content(), MOVED);
        let bounded = bounds(&model.bench, &sketch);
        for event in EVENTS {
            let mut model = model.clone();
            // An event may leave the two faces with edges whose offsets do not meet, which is no matter of the sides.
            if (event.run)(&mut model).is_err() {
                continue;
            }
            // Of a face that is cut in two only the piece that keeps its name is taken from then on: an edge between
            // the other piece and the second face bounds that one alone now, and goes away from it.
            let now = bounds(&model.bench, &sketch);
            let mut kept = moved(&model.bench.solved(&sketch).content(), MOVED);
            kept.retain(|m| now[&m.name] == *bounded.get(&m.name).unwrap_or(&Vec::new()));
            count += kept.len();
            let over = turned_over(&first, &kept);
            turned.extend(over.iter().map(|name| format!("{taken:?} | {} | {name}", event.name)));
        }
    }
    assert!(count > 1000, "{count} lines compared");
    assert!(
        turned.is_empty(),
        "{} turned over:\n{}",
        turned.len(),
        turned.join("\n")
    );
}

#[test]
fn the_offset_of_faces_seen_edge_on_keeps_its_side_while_the_block_changes() {
    // In a base plane the walls of the block are seen edge-on, but for the rounding their corners are solved with.
    let one = (0..FACES.len()).map(|k| vec![k]);
    for taken in one.chain(pairs().map(|pair| pair.to_vec())) {
        for plane in [BasePlane::Front, BasePlane::Right, BasePlane::Top] {
            let scene = block();
            let mut model = (scene.build)(scene.start);
            let sketch = model.bench.sketch_on(PlaneChoice::Base(plane));
            let input = model.bench.input(&sketch).clone();
            let names: Vec<Name> = (taken.iter()).map(|&k| face(&input, FACES[k].0, FACES[k].1)).collect();
            let ids: Vec<_> = names.iter().map(|f| model.bench.id(f)).collect();
            let edits = [
                derive(offset(MOVED), &ids, false),
                derive(DerivationKindSpec::Convert, &ids, true),
            ];
            model.bench.edited(&sketch, &edits);
            let first = moved(&model.bench.solved(&sketch).content(), MOVED);
            for depth in [36.7, 20.0, 51.3, 23.1, 20.0] {
                let mut sizes = scene.start.to_vec();
                sizes[1] = depth;
                model.set(&sizes).expect("regenerates");
                let now = moved(&model.bench.solved(&sketch).content(), MOVED);
                let over = turned_over(&first, &now);
                assert_eq!(over, Vec::<String>::new(), "{taken:?} on {plane:?}, {depth} deep");
            }
        }
    }
}

#[test]
fn an_offset_of_a_file_from_before_the_rule_keeps_the_side_it_had() {
    const RULE: &str = ",\"awayFromAreas\":true";
    const NEARER: f64 = MOVED - 1.0;
    let mut apart = 0;
    for taken in pairs() {
        let (model, sketch, _) = outline(taken);
        let new = write_part(&model.bench.part);
        assert_eq!(
            new.matches(RULE).count(),
            1,
            "the file says which rule the offset follows"
        );
        let mut opened = Bench::opened(&new.replace(RULE, ""));
        // To the left of its order the outline can go into a face that is too narrow for it: no part has such an
        // offset.
        if opened.update().is_err() {
            continue;
        }
        let first = moved(&opened.solved(&sketch).content(), MOVED);
        let away = moved(&model.bench.solved(&sketch).content(), MOVED);
        apart += usize::from(!turned_over(&away, &first).is_empty());
        // Another distance and another file change nothing about the rule.
        let derivation = opened
            .solved(&sketch)
            .derivations()
            .find(|(_, d)| d.kind.token() == Token::Offset);
        let derivation = derivation.expect("the offset").1.name.clone();
        let set = SketchOp::SetDerivationKind {
            derivation: opened.n(&derivation),
            kind: offset(NEARER),
        };
        opened.edited(&sketch, &[set]);
        assert!(!write_part(&opened.part).contains(RULE), "{taken:?}");
        let mut again = opened.reopened();
        again.update().expect("regenerates");
        for part in [&opened, &again] {
            let now = moved(&part.solved(&sketch).content(), NEARER);
            assert_eq!(turned_over(&first, &now), Vec::<String>::new(), "{taken:?}");
        }
    }
    assert!(apart > 0, "the rules differ for some faces");
}

#[test]
fn the_offset_of_two_faces_keeps_its_side_while_the_block_changes() {
    let scene = block();
    let (mut model, sketch, _) = outline([2, 4]);
    let first = moved(&model.bench.solved(&sketch).content(), MOVED);
    assert_eq!(first.len(), 7, "the edges of the two faces");
    for step in 0..40 {
        let mut sizes = scene.start.to_vec();
        sizes[0] = 25.0 + 1.7 * f64::from(step);
        model.set(&sizes).expect("regenerates");
        let now = moved(&model.bench.solved(&sketch).content(), MOVED);
        assert_eq!(
            turned_over(&first, &now),
            Vec::<String>::new(),
            "at a width of {}",
            sizes[0]
        );
    }
}
