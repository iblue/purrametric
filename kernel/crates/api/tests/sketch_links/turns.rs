//! What lies on another turn of a Surface Sketch stays on it while the turn becomes wider and narrower: on a cylinder
//! whose radius changes, and on a cone whose turn is wider than half a revolution of its flat at times. A file that
//! keeps the way around by its motion alone opens to the same sketch. What a sketch has taken from the model stays
//! where it has it as well when the model moves it past an end of the turn, in the session and from its file alike.

use std::f64::consts::{PI, TAU};

use pm_api::file::write_part;
use pm_features::Draft;
use pm_naming::{Name, Reference};
use pm_numerics::{Vec2, atan2, cos, sin};
use pm_protocol::sketch::{DerivationKindSpec as K, SketchOp as O, SketchRef as R, TurnedRef};
use pm_sketch::{ContentPoint, SketchContent};
use serde_json::{Value, json};

use crate::bench::{Bench, Ground, created, derive, line, position, pt};
use crate::on_faces::{COLUMN, cone, drafted, face_at, on_column, slotted_column};
use crate::scene::Model;

/// The numbers of the column: the two coordinates of the axis, the radius below and the height.
const SIZES: [f64; 4] = [30.0, 12.0, 8.0, 5.0];

/// The angle about the axis at which the sketch has its origin.
const ORIGIN: f64 = 2.0;

/// How far up the side the origin of the sketch lies, in mm.
const UP: f64 = 2.0;

/// The points that are drawn, each by its angle about the axis from the origin of the sketch and how far up the side it
/// lies: on the main turn, and just beyond the two ends of it.
const POINTS: [(f64, f64); 3] = [(0.3, 1.0), (PI + 0.2, 1.5), (-PI - 0.4, 3.0)];

/// How exactly an angle about the axis is met, in rad.
const SAME_ANGLE: f64 = 1e-7;

/// How exactly a place is met, in mm.
const SAME_PLACE: f64 = 1e-7;

/// The part with the side of the column leaning outwards by `lean` from its axis, and the radius `radius` below.
fn set(model: &mut Model, lean: f64, radius: f64) {
    let extrude = model.extrude.clone().expect("an extrusion");
    let draft = (lean > 0.0).then_some(Draft {
        angle: lean,
        outward: true,
    });
    drafted(&mut model.bench, &extrude, draft);
    let [x, y, _, height] = SIZES;
    model
        .set(&[x, y, radius, height])
        .unwrap_or_else(|e| panic!("lean {lean}, radius {radius}: {:?}", e.error));
}

/// The place of the side rolled off onto the tangent plane at the origin of the sketch, x around and y up: at `angle`
/// about the axis from the origin, and `up` the side.
fn rolled(lean: f64, radius: f64, (angle, up): (f64, f64)) -> Vec2 {
    if lean == 0.0 {
        return Vec2::new(radius * angle, up - UP);
    }
    let (turned, tip) = (angle * sin(lean), radius / sin(lean));
    Vec2::new((tip + up) * sin(turned), (tip + up) * cos(turned) - tip - UP)
}

/// The angle about the axis, from the origin of the sketch, at which a place of the flat lies on its turn.
fn angle_of(lean: f64, radius: f64, at: Vec2) -> f64 {
    match lean == 0.0 {
        true => at.x / radius,
        false => atan2(at.x, at.y + radius / sin(lean) + UP) / sin(lean),
    }
}

/// The column with its side at `lean` and a sketch on it: the [`POINTS`], a line from the first to the second, and one
/// from the first to the copy of the third two turns on. With the sketch and the names of the points.
fn drawn(lean: f64) -> (Model, Name, Vec<Name>) {
    let radius = SIZES[2];
    let mut model = (cone().build)(&SIZES);
    set(&mut model, lean, radius);
    let [x, y, ..] = SIZES;
    let at = on_column(&[x, y, radius + UP * sin(lean)], ORIGIN, UP * cos(lean));
    let side: Reference = face_at(model.bench.part.current(), at);
    let sketch = model.bench.sketch_at(Ground::Faces(vec![side], at));
    let mut ops: Vec<_> = POINTS.iter().map(|&place| pt(rolled(lean, radius, place))).collect();
    ops.push(line(created(0), created(1)));
    let copy = R::OnTurn {
        of: TurnedRef::Created { op: 2, index: 0 },
        turn: 1,
    };
    ops.push(line(created(0), copy));
    let made = model.bench.edited(&sketch, &ops);
    let points = made[..3].iter().map(|names| names[0].clone()).collect();
    (model, sketch, points)
}

/// That every point of the sketch, and the copy, lies at its angle on its turn.
fn is_on_its_turn(bench: &Bench, sketch: &Name, points: &[Name], (lean, radius): (f64, f64)) -> Result<(), String> {
    let solved = bench.solved(sketch);
    let near = |what: &str, at: Vec2, angle: f64| match angle_of(lean, radius, at) {
        now if (now - angle).abs() < SAME_ANGLE => Ok(()),
        now => Err(format!("{what} came from {angle:.4} to {now:.4}")),
    };
    for (name, (angle, _)) in points.iter().zip(POINTS) {
        near(&format!("{name:?}"), position(solved, name).xy(), angle)?;
    }
    let mut copies = solved.points().filter(|(_, p)| p.copy.is_some());
    let (_, copy) = copies.next().ok_or("no copy")?;
    near("the copy", copy.position.xy(), POINTS[2].0 + TAU)
}

#[test]
fn what_lies_on_another_turn_stays_there_while_the_turn_changes_its_width() {
    // The turn of a cone that leans by more than 0.5236 is wider than half a revolution of its flat.
    let widths = [
        (0.3, 8.0),
        (0.5, 9.0),
        (0.56, 8.0),
        (0.7, 3.0),
        (0.0, 1.5),
        (0.7, 14.0),
        (0.0, 14.0),
    ];
    let mut wrong = Vec::new();
    for from in [0.0, 0.3, 0.5, 0.56, 0.7] {
        let (mut model, sketch, points) = drawn(from);
        for (lean, radius) in widths.into_iter().chain([(from, SIZES[2])]) {
            set(&mut model, lean, radius);
            let is = is_on_its_turn(&model.bench, &sketch, &points, (lean, radius));
            wrong.extend(
                is.err()
                    .map(|e| format!("drawn at {from}, now {lean} and {radius} mm: {e}")),
            );
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// The file `content` with the way around kept by its motion alone, whose angle is the shorter way round.
fn by_its_motion_alone(content: &str) -> String {
    /// Counts every turn the other way.
    fn counted_the_other_way(value: &mut Value) {
        match value {
            Value::Object(fields) => {
                if let Some(turn) = fields.get_mut("turn").filter(|turn| turn.is_i64()) {
                    *turn = json!(-turn.as_i64().expect("a number of turns"));
                }
                fields.values_mut().for_each(counted_the_other_way);
            }
            Value::Array(items) => items.iter_mut().for_each(counted_the_other_way),
            _ => {}
        }
    }
    /// Every sketch in the file.
    fn sketches(value: &mut Value) {
        match value {
            Value::Object(fields) => {
                if let Some(turns) = fields.remove("turns") {
                    let (kind, motion) = turns.as_object().and_then(|t| t.iter().next()).expect("one kind");
                    let angle = motion["angle"].as_f64().expect("an angle");
                    let shift = [0, 1].map(|k| motion["shift"][k].as_f64().expect("a length"));
                    let is_wide = kind == "about" && angle.abs() > PI;
                    let old = match is_wide {
                        // The shorter way round is the other way: p ↦ Rot⁻¹ · (p − shift).
                        true => {
                            let (s, c) = (sin(angle), cos(angle));
                            let back = [-(c * shift[0] + s * shift[1]), s * shift[0] - c * shift[1]];
                            json!({ "angle": TAU * angle.signum() - angle, "shift": back })
                        }
                        false => json!({ "angle": angle, "shift": shift }),
                    };
                    if is_wide {
                        fields.values_mut().for_each(counted_the_other_way);
                    }
                    fields.insert("turnMotion".to_string(), old);
                }
                fields.values_mut().for_each(sketches);
            }
            Value::Array(items) => items.iter_mut().for_each(sketches),
            _ => {}
        }
    }
    let mut file: Value = serde_json::from_str(content).expect("a file is JSON");
    sketches(&mut file);
    file.to_string()
}

#[test]
fn a_file_that_keeps_the_way_around_by_its_motion_alone_opens_to_the_same_sketch() {
    for lean in [0.0, 0.3, 0.56, 0.7] {
        let (model, sketch, points) = drawn(lean);
        let old = by_its_motion_alone(&write_part(&model.bench.part));
        assert!(old.contains("turnMotion") && !old.contains("\"turns\""), "{lean}");
        let mut opened = Bench::opened(&old);
        opened.update().expect("regenerates");
        is_on_its_turn(&opened, &sketch, &points, (lean, SIZES[2])).unwrap_or_else(|e| panic!("{lean}: {e}"));
        let (was, is) = (model.bench.solved(&sketch).content(), opened.solved(&sketch).content());
        assert_eq!(was.points.len(), is.points.len());
        for (was, is) in was.points.iter().zip(&is.points) {
            let away = (was.position - is.position).length();
            assert!(
                was.name == is.name && away < SAME_PLACE,
                "{lean}: {:?} moved by {away}",
                was.name
            );
            assert_eq!(was.copy, is.copy, "{lean}");
        }
        // Saved without an edit, it says the same again.
        let saved = write_part(&opened.part);
        assert_eq!(write_part(&Bench::opened(&saved).part), saved, "{lean}");
    }
}

/// The heights of the axis of the slotted column on the y axis, one after the other: the edge of the slot at the seam
/// passes an end of the turn of the sketch back and forth.
const PASSING: [f64; 7] = [12.5, 13.2, 12.2, 11.0, 10.6, 13.4, 12.0];

/// Further than this nothing on the mantle moves from one of [`PASSING`] to another, in mm; around it are 50.
const MOVES: f64 = 4.0;

/// The point that moved the farthest from `was` to `is`, two states of a sketch with the same points, and how far.
fn farthest(was: &SketchContent, is: &SketchContent) -> (Name, f64) {
    let at = |name: &Name| is.points.iter().find(|p| p.name == *name).map(|p| p.position);
    let moved = |p: &ContentPoint| {
        let now = at(&p.name).unwrap_or_else(|| panic!("{:?} is gone", p.name));
        (p.name.clone(), p.position.dist(now))
    };
    let farther = |a: (Name, f64), b: (Name, f64)| if b.1 > a.1 { b } else { a };
    was.points.iter().map(moved).reduce(farther).expect("a point")
}

/// Takes the axis of the slotted column through [`PASSING`]: nothing in the sketch jumps, and the file says the same.
fn passes_the_end(model: &mut Model, sketch: &Name) {
    let mut was = model.bench.solved(sketch).content();
    for y in PASSING {
        model
            .set(&[COLUMN[0], y, COLUMN[2], COLUMN[3]])
            .unwrap_or_else(|e| panic!("{y}: {:?}", e.error));
        let is = model.bench.solved(sketch).content();
        let (point, moved) = farthest(&was, &is);
        assert!(moved < MOVES, "at {y} {point:?} moved by {moved}");
        let mut opened = model.bench.reopened();
        opened.update().unwrap_or_else(|e| panic!("{y}, opened: {:?}", e.error));
        let (point, moved) = farthest(&is, &opened.solved(sketch).content());
        assert!(moved < SAME_PLACE, "at {y} {point:?} of the file lies {moved} away");
        was = is;
    }
}

#[test]
fn what_is_taken_near_an_end_of_the_turn_stays_where_the_sketch_has_it() {
    let scene = slotted_column::<0>();
    let mut model = (scene.build)(scene.start);
    let ground = (scene.places[0].lay)(&mut model, scene.start);
    let sketch = model.bench.sketch_at(ground);
    let source = |name: &str| scene.sources.iter().find(|s| s.name == name).expect("a source");
    let input = model.bench.input(&sketch).clone();
    let (edge, end) = (source("bottom of the slot at the seam").find)(&input, scene.start);
    let [edge, end] = [edge, end.expect("an edge with ends")].map(|name| model.bench.id(&name));
    let offset = |distance: f64| K::Offset { distance };
    let made = model.bench.edited(
        &sketch,
        &[
            derive(K::Convert, &[edge], false),
            derive(offset(0.5), &[edge], true),
            derive(K::Convert, &[end], true),
        ],
    );
    let parallel = made[1][0].clone();
    model.bench.update().expect("regenerates");
    passes_the_end(&mut model, &sketch);

    // What is taken or set while the edge lies beyond the end lies where the edge is.
    model
        .set(&[COLUMN[0], PASSING[1], COLUMN[2], COLUMN[3]])
        .expect("the edge beyond the end");
    let was = model.bench.solved(&sketch).content();
    let derivation = model.bench.n(&parallel);
    let set = O::SetDerivationKind {
        derivation,
        kind: offset(1.5),
    };
    let made = model.bench.edited(&sketch, &[set, derive(offset(-1.0), &[edge], true)]);
    model.bench.update().expect("regenerates");
    let is = model.bench.solved(&sketch);
    let (point, moved) = farthest(&was, &is.content());
    assert!(moved < MOVES, "{point:?} moved by {moved}");
    let line = |derivation: &Name| {
        let of = |d: &pm_sketch::DerivationId| is.derivation(*d).name == *derivation;
        let taken = is.entities().find(|(_, e)| e.derivations.iter().any(of));
        let (start, _) = taken.expect("a line").1.geometry.ends().expect("open");
        is.point(start).position
    };
    let apart = line(&parallel).dist(line(&made[1][0]));
    assert!(apart < MOVES, "the two offsets lie {apart} from each other");
    passes_the_end(&mut model, &sketch);
}
