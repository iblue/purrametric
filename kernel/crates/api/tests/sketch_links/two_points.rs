//! Files with two points for one vertex, each of a derivation of its own, as a sketch has them that took the vertex
//! once for itself and once with an edge that ends there: the block with a sketch on its end face, a line from the
//! point of the vertex and a point on the edge at the back; in the second file with a line and a dimension on either
//! point. They open to the geometry they were saved with, both points follow the vertex, and the file they are saved to
//! next is read as what was saved.

use pm_features::Feature;
use pm_naming::Name;
use pm_numerics::Vec3;
use pm_protocol::sketch::DerivationKindSpec;
use pm_sketch::{Constraint, Sketch, SketchContent, ValueConstraint};

use crate::bench::{Bench, FOUND, derive, edge, said};
use crate::event::EVENTS;
use crate::is_same;
use crate::scene::Model;

const FILES: [&str; 2] = [
    include_str!("old/two-points-for-one-vertex.part.json"),
    include_str!("old/two-points-with-relations.part.json"),
];

/// The vertex both points are of.
const CORNER: Vec3 = Vec3 {
    x: 40.0,
    y: 20.0,
    z: 10.0,
};

/// The part of a file, regenerated, with the names of what the events change, and the linked sketch.
fn opened(file: &str) -> (Model, Name) {
    let bench = Bench::opened(file);
    let [sketch, extrude, linked] = [0, 1, 2].map(|i| bench.part.features()[i].name().clone());
    let mut model = Model {
        bench,
        sketch,
        dimensions: Vec::new(),
        extrude: Some(extrude),
        turning: None,
        last: None,
    };
    model.bench.update().expect("the part of the file regenerates");
    let dimensions = model.bench.solved(&model.sketch).constraints();
    let dimensions = dimensions.filter(|(_, c)| matches!(c.constraint, Constraint::Value(_)));
    model.dimensions = dimensions.map(|(_, c)| c.name.clone()).collect();
    (model, linked)
}

/// The linked sketch as the part stores it, before anything is regenerated.
fn stored(bench: &Bench) -> SketchContent {
    match &bench.part.features()[2] {
        Feature::Sketch(feature) => feature.sketch().content(),
        other => panic!("{} is no sketch", other.name().to_text()),
    }
}

/// The points of the sketch at a place of the world.
fn points_at(sketch: &Sketch, place: Vec3) -> Vec<Name> {
    let local = sketch.frame().local(place);
    let there = sketch.points().filter(|(_, p)| p.position.dist(local) < FOUND);
    there.map(|(_, p)| p.name.clone()).collect()
}

/// Every dimension of the sketch between two points measured against its value.
fn dimensions_hold(sketch: &Sketch) -> Result<(), String> {
    for (_, c) in sketch.constraints() {
        if let Constraint::Value(ValueConstraint::PointPointDistance { a, b, value }) = c.constraint {
            let is = sketch.point(a).position.dist(sketch.point(b).position);
            if (is - value).abs() > FOUND {
                return Err(format!("{} is {is} instead of {value}", c.name.to_text()));
            }
        }
    }
    Ok(())
}

#[test]
fn a_file_with_two_points_for_one_vertex_opens_as_it_was_and_keeps_both() {
    for file in FILES {
        let stored = stored(&Bench::opened(file));
        let (model, linked) = opened(file);
        let solved = model.bench.solved(&linked);
        assert_eq!(points_at(solved, CORNER).len(), 2);
        let now = solved.content();
        assert_eq!(stored.points.len(), now.points.len());
        for (was, is) in stored.points.iter().zip(&now.points) {
            assert_eq!(was.name, is.name);
            assert!(was.position.dist(is.position) < FOUND, "{}", was.name.to_text());
        }
        assert!(
            solved.points().all(|(_, p)| p.derivations.len() <= 1),
            "no point is shared"
        );
        dimensions_hold(solved).expect("the dimensions hold");
        // What the first regeneration left is saved and read again.
        let mut again = model.bench.reopened();
        assert!(is_same(&self::stored(&again), &now));
        again.update().expect("regenerates");
        assert!(is_same(&again.solved(&linked).content(), &now));
    }
}

#[test]
fn what_is_taken_at_such_a_vertex_from_then_on_shares_a_point_of_it() {
    for file in FILES {
        let (mut model, linked) = opened(file);
        let input = model.bench.input(&linked).clone();
        let right = edge(&input, Vec3::new(40.0, 10.0, 10.0));
        let id = model.bench.id(&right);
        let before = model.bench.solved(&linked).points().count();
        model
            .bench
            .edited(&linked, &[derive(DerivationKindSpec::Convert, &[id], false)]);
        model.bench.update().expect("regenerates");
        let solved = model.bench.solved(&linked);
        assert_eq!(points_at(solved, CORNER).len(), 2);
        assert_eq!(solved.points().count(), before + 1, "the other end of the edge");
    }
}

#[test]
fn both_points_of_a_vertex_follow_it_through_every_change_before_the_sketch() {
    let mut wrong = Vec::new();
    for (k, file) in FILES.into_iter().enumerate() {
        for event in EVENTS {
            let (mut model, linked) = opened(file);
            let result = (event.run)(&mut model);
            let input = model.bench.input(&linked);
            let corners = input.world().vertices();
            let is_left = corners.iter().any(|(_, v)| v.point().dist(CORNER) < FOUND);
            let found = match result {
                // The line hangs on the point of the vertex itself, which is lost with it.
                Err(_) if !is_left => Ok(()),
                Err(e) => Err(said(&e.error)),
                Ok(()) if !is_left => Err("holds at a vertex that is gone".to_string()),
                Ok(()) => {
                    let solved = model.bench.solved(&linked);
                    let mut again = model.bench.reopened();
                    let read = again.update().map_err(|e| said(&e.error));
                    dimensions_hold(solved).and(read).and_then(|()| {
                        let is_read = is_same(&again.solved(&linked).content(), &solved.content());
                        match (points_at(solved, CORNER).len(), is_read) {
                            (2, true) => Ok(()),
                            (count, is_read) => Err(format!("{count} points at the vertex, read as saved: {is_read}")),
                        }
                    })
                }
            };
            wrong.extend(found.err().map(|e| format!("file {k}, {}: {e}", event.name)));
        }
        // The vertex moves.
        let (mut model, linked) = opened(file);
        model.set(&[55.0, 26.0, 12.0]).expect("regenerates");
        let solved = model.bench.solved(&linked);
        assert_eq!(points_at(solved, Vec3::new(55.0, 26.0, 12.0)).len(), 2);
        dimensions_hold(solved).expect("the dimensions hold");
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}
