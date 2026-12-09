//! Tests of the names the Subd feature gives: that an Insert Loop inside one component keeps them, and that a reference
//! from a Fillet to an Edge of a crease survives edits of the cage elsewhere.

use pm_analysis::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_subd::{Cage, CageBuilder, CageEdgeId, CageOp, InsertLoopParameters, LoopSpacing, NoGeometry, Sharpness};

use crate::prelude::*;
use crate::subd_tests::{box_cage, edit, last, names, new_part, subd};
use crate::{Feature, FilletFeature, FilletSet, Part};

/// The faces per direction of the box of the cases: five, so that levels far from the middle one exist.
const BOX_FACES: u32 = 5;

/// The edge length of the box, in mm.
const BOX_SIZE: f64 = 10.0;

/// The distance between two levels of the cage of the box, in mm.
const STEP: f64 = BOX_SIZE / BOX_FACES as f64;

/// The level of the box (counted from the bottom, in steps) at which the ridge runs.
const RIDGE_LEVEL: f64 = 2.0;

/// How far the vertices of the ridge are pushed from the axis of the box, as a factor of their distance from it.
const RIDGE_FACTOR: f64 = 1.18;

/// The radius of the fillet of the crease, in mm.
const CREASE_RADIUS: f64 = 0.4;

/// The edge of the cage between the places `a` and `b`, whichever way it runs.
///
/// # Preconditions
/// The cage has such an edge.
fn edge_between(cage: &Cage, a: Vec3, b: Vec3) -> CageEdgeId {
    cage.edges()
        .find(|(_, edge)| {
            let [x, y] = edge.vertices();
            let (p, q) = (cage.vertex(x).position(), cage.vertex(y).position());
            (p.coincides(a, LINEAR_RESOLUTION) && q.coincides(b, LINEAR_RESOLUTION))
                || (p.coincides(b, LINEAR_RESOLUTION) && q.coincides(a, LINEAR_RESOLUTION))
        })
        .map(|(id, _)| id)
        .expect("an edge between the places")
}

/// The cage with one loop inserted across the ring of `edge`, halfway along its edges.
fn with_loop(cage: &Cage, edge: CageEdgeId) -> Cage {
    let op = CageOp::InsertLoop(InsertLoopParameters {
        edge,
        count: 1,
        spacing: LoopSpacing::Equal,
    });
    cage.apply(&op, &NoGeometry).expect("a loop").cage
}

#[test]
fn a_loop_inserted_into_a_cage_far_from_a_face_keeps_the_names_of_every_face_edge_and_vertex() {
    // The Faces of a smooth box are rectangles and the caps of its corners, each named by the cage face and the cage vertex
    // of its smallest cell. An Insert Loop splits the faces of the ring of its edge and moves no vertex of the box, so no
    // cell that is the smallest of a Face changes and the names keep (the names of the Faces of the conversion). The loop
    // runs once round the sides (across an edge that goes up the front) and once round the front, the lid, the back and
    // the bottom (across an edge that goes along the front): the rectangles of the sides and of the lid have cells in it.
    let cage = box_cage(Vec3::ZERO, BOX_SIZE, BOX_FACES);
    let up_the_front = edge_between(
        &cage,
        Vec3::new(2.0 * STEP, 0.0, 3.0 * STEP),
        Vec3::new(2.0 * STEP, 0.0, 4.0 * STEP),
    );
    let along_the_front = edge_between(
        &cage,
        Vec3::new(2.0 * STEP, 0.0, 2.0 * STEP),
        Vec3::new(3.0 * STEP, 0.0, 2.0 * STEP),
    );
    for (what, edge) in [("up the front", up_the_front), ("along the front", along_the_front)] {
        let mut part = new_part();
        let at = subd(&mut part, cage.clone()).expect("regenerates");
        let before = names(part.state_after(at).expect("computed"));
        let edited = with_loop(&cage, edge);
        // The ring is a band of faces round the box: BOX_FACES per side, four sides, each split in two.
        assert_eq!(
            edited.face_count(),
            cage.face_count() + 4 * BOX_FACES as usize,
            "{what}"
        );
        edit(&mut part, at, edited).expect("regenerates");
        assert_eq!(names(last(&part)), before, "{what}");
    }
}

/// The cage of the box whose ring of vertices at the ridge level is pushed out and creased, so that the crease has an
/// angle: a closed loop of sharp edges round the box, far from its two ends.
fn ridged_cage() -> Cage {
    let cage = box_cage(Vec3::ZERO, BOX_SIZE, BOX_FACES);
    let (middle, ridge) = (0.5 * BOX_SIZE, RIDGE_LEVEL * STEP);
    let on_ridge = |p: Vec3| (p.z - ridge).abs() < LINEAR_RESOLUTION;
    let mut builder = CageBuilder::new(&cage);
    for (id, vertex) in cage.vertices() {
        let p = vertex.position();
        if on_ridge(p) {
            builder.set_position(
                id,
                Vec3::new(
                    middle + (p.x - middle) * RIDGE_FACTOR,
                    middle + (p.y - middle) * RIDGE_FACTOR,
                    p.z,
                ),
            );
        }
    }
    for (id, edge) in cage.edges() {
        let [a, b] = edge.vertices();
        if on_ridge(cage.vertex(a).position()) && on_ridge(cage.vertex(b).position()) {
            builder.set_sharpness(id, Sharpness::Crease);
        }
    }
    builder.finish().cage
}

/// The volume of the only Body of the state after the feature at `at`.
fn volume(part: &Part, at: usize) -> f64 {
    let state = part.state_after(at).expect("computed");
    assert_eq!(state.bodies().len(), 1);
    state
        .world()
        .body(state.bodies()[0])
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .volume
}

/// The blends the fillet after the Subd feature at `subd_at` made, by name, and the volume it removed: the volume of the
/// Body of the Subd feature less that after the fillet.
fn rounded(part: &Part, subd_at: usize) -> (Vec<Name>, f64) {
    let state = part.state_after(subd_at + 1).expect("computed");
    let mut blends: Vec<Name> = state
        .world()
        .faces()
        .iter()
        .map(|(_, face)| face.name().clone())
        .filter(|name| matches!(name.body(), NameBody::Created { role: Token::Blend, .. }))
        .collect();
    blends.sort();
    (blends, volume(part, subd_at) - volume(part, subd_at + 1))
}

#[test]
fn a_fillet_of_a_crease_edge_of_the_cage_still_rounds_it_after_edits_of_the_cage_far_from_it() {
    let cage = ridged_cage();
    let mut part = new_part();
    let at = subd(&mut part, cage.clone()).expect("regenerates");
    // The Edge the fillet names: of the sharp Edges between two Faces, the one nearest to the middle of a side of the ridge.
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let place = Vec3::new(
        0.5 * BOX_SIZE * (1.0 + RIDGE_FACTOR),
        0.5 * BOX_SIZE,
        RIDGE_LEVEL * STEP,
    );
    let (edge, nearest) = world
        .edges()
        .iter()
        .map(|(id, _)| id)
        .filter(|&id| world.edge(id).lanes().count() == 2 && !world.edge(id).is_smooth())
        .map(|id| {
            let edge = world.edge(id);
            (id, edge.curve().eval(0.5 * (edge.t0() + edge.t1())).dist(place))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .expect("the ridge has sharp Edges");
    assert!(
        nearest < STEP,
        "an Edge of the ridge, {nearest} from the middle of its side"
    );
    let reference = Reference::new(state, world.edge(edge).name().expect("named").clone()).expect("the Edge exists");
    let fillet = part.new_feature_name(pm_naming::Token::Fillet);
    let fillet_at = part.insert(Feature::Fillet(FilletFeature::new(
        fillet,
        vec![FilletSet {
            targets: vec![reference],
            radius: CREASE_RADIUS,
            controls: Vec::new(),
        }],
        true,
    )));
    assert_eq!(fillet_at, at + 1);
    part.regenerate(at).map_err(|f| f.error).expect("the fillet builds");
    let (blends, removed) = rounded(&part, at);
    let whole = volume(&part, at);
    assert!(
        !blends.is_empty() && removed > 0.0,
        "the fillet rounds: {} blends, {removed} mm³",
        blends.len()
    );
    // The volume of a Body is found to within the linear resolution, and the removed volume is the difference of two of
    // them: an edit that changes nothing near the crease changes the removed volume by at most the errors of four volumes.
    let tolerance = 4.0 * LINEAR_RESOLUTION;

    // The vertices of the lid, 3 levels of the cage above the ridge, move.
    let mut builder = CageBuilder::new(&cage);
    for (id, vertex) in cage.vertices() {
        let p = vertex.position();
        if (p.z - BOX_SIZE).abs() < LINEAR_RESOLUTION {
            builder.set_position(id, p + Vec3::new(0.7, -0.4, 1.0));
        }
    }
    edit(&mut part, at, builder.finish().cage)
        .map_err(|e| format!("{e:?}"))
        .expect("the fillet still builds");
    // The edit changed the Body, though not near the crease.
    assert!((volume(&part, at) - whole).abs() > tolerance);
    let (moved_blends, moved_removed) = rounded(&part, at);
    assert_eq!(moved_blends, blends, "the same Faces are the blends of the fillet");
    assert!(
        (moved_removed - removed).abs() < tolerance,
        "the removed volume {removed} became {moved_removed} mm³"
    );

    // A loop across the band of faces at the top of the box, 2 levels above the ridge.
    let top_band = edge_between(
        &cage,
        Vec3::new(2.0 * STEP, 0.0, 4.0 * STEP),
        Vec3::new(2.0 * STEP, 0.0, 5.0 * STEP),
    );
    edit(&mut part, at, with_loop(&cage, top_band))
        .map_err(|e| format!("{e:?}"))
        .expect("the fillet still builds");
    let (looped_blends, looped_removed) = rounded(&part, at);
    assert!((volume(&part, at) - whole).abs() > tolerance);
    assert_eq!(looped_blends, blends, "the same Faces are the blends of the fillet");
    assert!(
        (looped_removed - removed).abs() < tolerance,
        "the removed volume {removed} became {looped_removed} mm³"
    );
}
