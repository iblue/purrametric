//! What the user takes over from the offset of a face stays where they left it while the rest of the offset goes with
//! the model, also when the part is saved and opened again.

use pm_api::file::write_part;
use pm_naming::{Name, Token};
use pm_numerics::Vec2;
use pm_protocol::sketch::{DerivationKindSpec, SketchOp};
use pm_sketch::{EntityGeometry, Sketch};

use crate::bench::{Bench, created, derive, face, line, position, pt};
use crate::scene::{Model, Scene, curved_block};

/// The distance of the offset, in mm: inwards, less than half of every side of the scene.
const OFFSET: f64 = -1.5;

/// How far an end may lie from where it is expected, in mm: what a solve leaves.
const SOLVED: f64 = 1e-6;

/// The curved block with the offset of its top, of which the user has taken over the freeform back, as a spline, and
/// the front, trimmed at a line across it; the sketch.
fn taken_over(scene: &Scene) -> (Model, Name) {
    let mut model = (scene.build)(scene.start);
    let place = model.bench.face_plane(Token::End, 0);
    let sketch = model.bench.sketch_on(place);
    let top = face(model.bench.input(&sketch), Token::End, 0);
    let id = model.bench.id(&top);
    model.bench.edited(
        &sketch,
        &[derive(DerivationKindSpec::Offset { distance: OFFSET }, &[id], false)],
    );
    let solved = model.bench.solved(&sketch).clone();
    let is_back = |g: &EntityGeometry<_>| matches!(g, EntityGeometry::FixedCurve(_));
    let back = solved
        .entities()
        .find(|(_, e)| is_back(&e.geometry))
        .expect("the back")
        .1;
    // The front is the side that lies along x.
    let ends = |g: &EntityGeometry<_>| {
        let (start, end) = g.ends().expect("open");
        [start, end].map(|p| solved.point(p).position)
    };
    let is_front = |g: &EntityGeometry<_>| !is_back(g) && (ends(g)[0].y - ends(g)[1].y).abs() < SOLVED;
    let front = solved
        .entities()
        .find(|(_, e)| is_front(&e.geometry))
        .expect("the front")
        .1;
    let [start, end] = ends(&front.geometry);
    let middle = (start.xy() + end.xy()) * 0.5;
    let ops = [
        pt(middle - Vec2::Y),
        pt(middle + Vec2::Y),
        line(created(0), created(1)),
        SketchOp::Trim {
            entity: model.bench.n(&front.name),
            pick: (start * 0.25 + end * 0.75).into(),
        },
        SketchOp::ConvertSpline {
            entity: model.bench.n(&back.name),
        },
    ];
    model.bench.edited(&sketch, &ops);
    (model, sketch)
}

/// How many entities are the user's, how many of the offset, and how many of those it leaves out.
fn counts(sketch: &Sketch) -> [usize; 3] {
    let (own, taken): (Vec<_>, Vec<_>) = sketch.entities().partition(|(_, e)| !e.is_taken());
    let (_, offset) = sketch.derivations().next().expect("the offset");
    [own.len(), taken.len(), offset.released.len()]
}

#[test]
fn what_the_user_took_over_from_an_offset_stays_while_the_model_changes() {
    let scene = curved_block();
    let (mut model, sketch) = taken_over(&scene);
    let first = counts(model.bench.solved(&sketch));
    assert_eq!(
        first[1..],
        [2, 2],
        "the two sides follow, the front and the back do not"
    );
    for step in scene.steps.iter().chain([&scene.start]) {
        model.set(step).unwrap_or_else(|e| panic!("at {step:?}: {:?}", e.error));
        let solved = model.bench.solved(&sketch);
        assert_eq!(counts(solved), first, "at {step:?}");
        // The back is a spline that ends where the sides end, wherever those go.
        let spline = solved
            .entities()
            .find(|(_, e)| e.geometry.is_spline())
            .expect("the back")
            .1;
        let (start, end) = spline.geometry.ends().expect("open");
        for point in [start, end] {
            let on = solved
                .entities()
                .filter(|(_, e)| e.is_taken() && e.geometry.ends().is_some_and(|(a, b)| a == point || b == point));
            assert_eq!(on.count(), 1, "at {step:?}");
            let x = solved.frame().global(position(solved, &solved.point(point).name)).x;
            let off = (x + OFFSET).abs().min((x - step[0] - OFFSET).abs());
            assert!(off < SOLVED, "at {step:?}: a side at {x}");
        }
    }
}

#[test]
fn what_the_user_took_over_from_an_offset_survives_the_file() {
    let scene = curved_block();
    let (model, sketch) = taken_over(&scene);
    let mut opened = model.bench.reopened();
    opened.update().expect("regenerates");
    let (before, after) = (model.bench.solved(&sketch), opened.solved(&sketch));
    assert_eq!(counts(after), counts(before));
    let released = |s: &Sketch| s.derivations().next().expect("the offset").1.released.clone();
    assert_eq!(released(after), released(before));

    // Only an offset has such entities.
    let file = write_part(&model.bench.part);
    let offset = "\"kind\":{\"type\":\"offset\",\"distance\":-1.5,\"awayFromAreas\":true}";
    assert_eq!(file.matches(offset).count(), 1);
    let other = file.replace(offset, "\"kind\":{\"type\":\"convert\"}");
    assert!(Bench::open(&other).is_err());
}
