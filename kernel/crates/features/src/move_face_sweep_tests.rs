//! Move Face as a user gets it, on the ball and the column of the reports: the ball turned from a half disc, the column
//! extruded from a circle and united with it, rounds of a Fillet feature on sets of its edges, and a Move Face feature
//! on the sphere, the side, the start or the end. Each case is checked against the local operation on the solid the
//! features before the move leave: the feature gives the solids the operation gives (volume, area, counts), or fails
//! with the failure the operation gives. Then the names after the move: features after it that refer to its result,
//! regenerated again and with another distance.

use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_geometry::Surface;
use pm_naming::{Name, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::prelude::*;
use pm_operations::{FaceImage, SkinCell};
use pm_oriented_geometry::prelude::*;
use pm_sketch::{ArcEntity, EntityGeometry, LineEntity, SketchEdit};
use pm_topology::{BodyId, EdgeId, FaceId, World};

use crate::local_face::local_failure;
use crate::reference::FeaturesReference;
use crate::tests::{Collect, circle, created, extrude_into, sketch_on};
use crate::tool_tests::reference;
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, FeatureError, FilletFeature, FilletSet, MoveFaceFeature, Part,
    PlaneChoice, PlaneDefinition, PlaneFeature, ProfileResult, RevolveExtent, RevolveFeature, ToolOperation,
};

/// The parts of the ball and the column a Move Face moves, and between which the rounds lie.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Piece {
    Sphere,
    Side,
    Start,
    End,
}

/// The centre of the ball on the x axis and its radius, with its poles on z.
const BALL_CENTRE: f64 = -30.0;
const BALL_RADIUS: f64 = 30.0;

/// The length of a column, which runs down from its start.
const COLUMN_LENGTH: f64 = 60.0;

/// A column: its name, the centre of its start (x, y, z) and its radius. The layouts of the sweep of the operation
/// with the column along −z: the start through the centre of the ball and the side partly in it ("report"), the
/// column wider than the ball ("wide"), the start inside the ball ("start-inside").
const COLUMNS: [(&str, [f64; 3], f64); 3] = [
    ("report", [3.0, 0.0, 0.0], 18.0),
    ("wide", [3.0, 0.0, 0.0], 56.0),
    ("start-inside", [-24.0, 3.0, 8.0], 12.0),
];

/// The radius of the rounds, as in the sweep of the operation.
const ROUND_RADIUS: f64 = 3.0;

/// The sets of rounds: per set the pairs of pieces whose edges are rounded.
const ROUNDS: [(&str, &[[Piece; 2]]); 4] = [
    ("sharp", &[]),
    ("sphere-side", &[[Piece::Sphere, Piece::Side]]),
    ("side-start", &[[Piece::Side, Piece::Start]]),
    (
        "all",
        &[
            [Piece::Sphere, Piece::Side],
            [Piece::Sphere, Piece::Start],
            [Piece::Sphere, Piece::End],
            [Piece::Side, Piece::Start],
            [Piece::Side, Piece::End],
        ],
    ),
];

/// The distances the faces move, out of the material where positive.
const DISTANCES: [f64; 5] = [-23.0, -12.0, -1.0, 1.0, 12.0];

/// The relative difference up to which two volumes or areas are the same.
const SAME: f64 = 1e-6;

/// The ball and the column united, the column starting at `start` with the radius `width`: the part and the index of
/// the union.
fn ball_and_column(start: [f64; 3], width: f64) -> (Part, usize) {
    ball_and_column_of(start, width, COLUMN_LENGTH)
}

/// [`ball_and_column`] with the column of the length `length`.
fn ball_and_column_of(start: [f64; 3], width: f64, length: f64) -> (Part, usize) {
    let mut part = Part::new(Arc::new(Collect::default()));
    let (c, r) = (BALL_CENTRE, BALL_RADIUS);
    let mut edits: Vec<SketchEdit> = [(c, 0.0), (c, -r), (c + r, 0.0), (c, r)]
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(3),
            end: created(1),
        }),
        construction: false,
    });
    let half = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &edits);
    let axis = Name::numbered(Some(part.features()[half].name().clone()), Token::Line, 1);
    let axis = Reference::new(part.state_after(half).expect("computed"), axis).expect("the line on the axis");
    let name = part.new_feature_name(Token::Revolve);
    let ball = part.insert(Feature::Revolve(RevolveFeature::new(
        name,
        vec![crate::tests::region_reference(&part, half, 0)],
        axis,
        RevolveExtent::OneSide(std::f64::consts::TAU),
        false,
        ProfileResult::Solid(ToolOperation::NewBody),
    )));
    part.regenerate(ball).expect("the ball regenerates");
    let scope = vec![crate::tests::body_reference(&part, ball)];
    let plane = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: start[2].abs(),
        reverse: start[2] < 0.0,
    };
    let at = part.insert(Feature::Plane(PlaneFeature::new(plane.clone(), definition, false)));
    part.regenerate(at).expect("the plane regenerates");
    let on = Reference::new(part.state_after(at).expect("computed"), plane).expect("the plane");
    let disc = sketch_on(&mut part, PlaneChoice::On(on), &circle(start[0], start[1], width));
    let down = ExtrudeExtent::OneSide(EndCondition::Blind(length));
    let at = extrude_into(&mut part, disc, &[0], down, true, ToolOperation::Add(scope)).expect("the column unites");
    (part, at)
}

/// The piece of the face `face` of the ball and the column.
fn piece_of(world: &World, face: FaceId) -> Piece {
    let face = world.face(face);
    match face.surface() {
        Surface::Sphere(_) => Piece::Sphere,
        Surface::Cylinder(_) => Piece::Side,
        _ if face.normal(face.inner_point()).z > 0.0 => Piece::Start,
        _ => Piece::End,
    }
}

/// The faces of the piece `piece` of the only solid of the state after `at`, and that solid.
fn faces_of(part: &Part, at: usize, piece: Piece) -> (BodyId, Vec<FaceId>) {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let body = state.bodies()[0];
    let faces = world
        .body(body)
        .faces()
        .filter(|f| f.blend().is_none() && piece_of(world, f.id()) == piece)
        .map(|f| f.id())
        .collect();
    (body, faces)
}

/// The edges of the solid after `at` between the pieces of a pair of `pairs`, by their names.
fn edges_between(part: &Part, at: usize, pairs: &[[Piece; 2]]) -> Vec<Name> {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let pieces = |edge: EdgeId| {
        let mut p: Vec<Piece> = world.edge(edge).faces().map(|f| piece_of(world, f.id())).collect();
        p.sort_by_key(|piece| *piece as u8);
        p
    };
    world
        .body(state.bodies()[0])
        .edges()
        .filter(|e| {
            let p = pieces(e.id());
            pairs.iter().any(|pair| {
                let mut pair = pair.to_vec();
                pair.sort_by_key(|piece| *piece as u8);
                p == pair
            })
        })
        .map(|e| e.name().expect("named at the end of a feature").clone())
        .collect()
}

/// Adds a Fillet feature of the radius of the rounds on the edges between `pairs`, without propagation; the index of
/// the last feature, the union where nothing is rounded. None where the rounds do not build.
fn rounded(part: &mut Part, at: usize, pairs: &[[Piece; 2]]) -> Option<usize> {
    if pairs.is_empty() {
        return Some(at);
    }
    let edges = edges_between(part, at, pairs);
    if edges.is_empty() {
        return None;
    }
    let targets = edges.iter().map(|name| reference(part, name)).collect();
    let name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets,
        size: ROUND_RADIUS,
        controls: Vec::new(),
    };
    let fillet = part.insert(Feature::Fillet(FilletFeature::new(name, vec![set], false)));
    part.regenerate(fillet).ok().map(|()| fillet)
}

/// What is compared of a result: per solid, by the volume, its volume, its area and its counts of faces, edges and
/// vertices.
type Measures = Vec<(f64, f64, (usize, usize, usize))>;

/// The measures of the solids `bodies` of `world`.
fn measures(world: &World, bodies: &[BodyId]) -> Measures {
    let mut all: Measures = bodies
        .iter()
        .map(|&b| {
            let body = world.body(b);
            let volume = body.mass_properties(1e-6).expect("converges").volume;
            let area = body.area(1e-6).expect("converges");
            (
                volume,
                area,
                (body.faces().count(), body.edges().count(), body.vertices().count()),
            )
        })
        .collect();
    all.sort_by(|a, b| a.0.total_cmp(&b.0));
    all
}

/// Whether two measures are the same within [`SAME`].
fn same(a: &Measures, b: &Measures) -> bool {
    let near = |x: f64, y: f64| (x - y).abs() <= SAME * x.abs().max(y.abs());
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(x, y)| near(x.0, y.0) && near(x.1, y.1) && x.2 == y.2)
}

/// The text of a failure without the IDs of the objects inside the operation, which it numbers in a working copy of
/// the world: what a failure says are its kinds and the names of its objects.
fn without_ids(failure: &str) -> String {
    failure
        .split("Id(")
        .enumerate()
        .map(|(k, piece)| {
            if k == 0 {
                piece
            } else {
                piece.trim_start_matches(|c: char| c.is_ascii_digit())
            }
        })
        .collect::<Vec<_>>()
        .join("Id(")
}

/// The local operation on the solid the features up to `at` leave, the faces of `piece` moved by `distance`: the
/// measures of the solids, or the failure as the feature reports it.
fn operated(part: &Part, at: usize, piece: Piece, distance: f64) -> Result<Measures, String> {
    let (body, faces) = faces_of(part, at, piece);
    let mut world = part.state_after(at).expect("computed").world().clone();
    let body_name = world.body(body).name().clone();
    let step = Name::numbered(None, Token::Face, 1);
    let name = |cell: SkinCell<'_>| match cell {
        SkinCell::Body => body_name.clone(),
        SkinCell::Face(_, source) => source.clone(),
        SkinCell::Step(..) => step.clone(),
    };
    let before = world.clone();
    match world.local_operation(body, &faces, |_| FaceImage::offset(distance), name) {
        Ok(bodies) => Ok(measures(&world, &bodies)),
        Err(error) => Err(format!("{:?}", local_failure(&before, error, &faces))),
    }
}

/// The Move Face feature on the faces of `piece` after `at`, by `distance`: the measures of the solids of the part
/// after it, or its failure. The feature is the last of the part.
fn moved(part: &mut Part, at: usize, piece: Piece, distance: f64) -> Result<Measures, FeatureError> {
    let (_, faces) = faces_of(part, at, piece);
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let faces: Vec<Reference> = faces
        .iter()
        .map(|&f| Reference::new(state, world.face(f).name().clone()).expect("the face exists"))
        .collect();
    let name = part.new_feature_name(Token::MoveFace);
    let feature = MoveFaceFeature::new(name, faces, distance.abs(), distance < 0.0);
    let at = part.insert(Feature::MoveFace(feature));
    part.regenerate(at).map_err(|failure| failure.error)?;
    let state = part.state_after(at).expect("computed");
    Ok(measures(state.world(), state.bodies()))
}

#[test]
fn a_move_face_feature_gives_what_the_local_operation_gives_on_the_ball_and_the_column() {
    // Per column, set of rounds, piece and distance: the feature after the Fillet against the local operation on the
    // solid the Fillet leaves. Both build the same solids, or both fail, the feature with the failure of the
    // operation as `local_failure` gives it.
    let mut cases = 0;
    for (column, start, width) in COLUMNS {
        for (rounds, pairs) in ROUNDS {
            let (mut base, union) = ball_and_column(start, width);
            let Some(at) = rounded(&mut base, union, pairs) else {
                continue;
            };
            for piece in [Piece::Sphere, Piece::Side, Piece::Start, Piece::End] {
                if faces_of(&base, at, piece).1.is_empty() {
                    continue;
                }
                for distance in DISTANCES {
                    let expected = operated(&base, at, piece, distance);
                    let mut part = base.clone();
                    let got = moved(&mut part, at, piece, distance);
                    // A failure of the operation says where: it names an object of the solid, the round a sharp
                    // edge lies under where the solid has no such edge.
                    if let Err(FeatureError::Operation(failure)) = &got {
                        assert!(
                            !failure.objects.is_empty(),
                            "{column} {rounds} {piece:?} {distance}: a failure without an object, {failure:?}"
                        );
                    }
                    let got = got.map_err(|error| format!("{error:?}"));
                    let agree = match (&expected, &got) {
                        (Ok(a), Ok(b)) => same(a, b),
                        (Err(a), Err(b)) => without_ids(a) == without_ids(b),
                        _ => false,
                    };
                    assert!(
                        agree,
                        "{column} {rounds} {piece:?} {distance}: the operation {expected:?}, the feature {got:?}"
                    );
                    cases += 1;
                }
            }
        }
    }
    assert!(cases > 0);
}

/// The name of the only edge of the solids of the state after `at` between a face of `a` and one of `b`; none where
/// there is none.
fn edge_between(part: &Part, at: usize, a: Piece, b: Piece) -> Option<Name> {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let mut pair = vec![a, b];
    pair.sort_by_key(|piece| *piece as u8);
    let found: Vec<Name> = state
        .bodies()
        .iter()
        .flat_map(|&body| world.body(body).edges().collect::<Vec<_>>())
        .filter(|e| {
            let mut p: Vec<Piece> = e.faces().map(|f| piece_of(world, f.id())).collect();
            p.sort_by_key(|piece| *piece as u8);
            p == pair
        })
        .map(|e| e.name().expect("named").clone())
        .collect();
    assert!(found.len() <= 1, "one edge between {a:?} and {b:?}: {found:?}");
    found.into_iter().next()
}

/// The measures of every solid of the state after `at`.
fn measures_after(part: &Part, at: usize) -> Measures {
    let state = part.state_after(at).expect("computed");
    measures(state.world(), state.bodies())
}

#[test]
fn features_after_a_move_face_find_what_it_kept_and_made_and_lose_cleanly_what_it_took() {
    // The ball and the column of the reports; Move Face 1 moves the side out by 1. After it a Fillet rounds the edge
    // the moved side makes with the sphere and the edge it keeps with the end, and Move Face 2 moves the end out by 2:
    // each finds its objects by their names in the result. Regenerated again, the part is the same. With the side
    // moved in by 17 instead, the column of radius 1 stands apart from the ball: the solid is two, and the end and
    // its edge with the side are still there, but the edge between the side and the sphere is gone, and the Fillet
    // fails with a lost reference.
    let (mut part, union) = ball_and_column(COLUMNS[0].1, COLUMNS[0].2);
    moved(&mut part, union, Piece::Side, 1.0).expect("the side moves out");
    let first = part.features().len() - 1;
    let made = edge_between(&part, first, Piece::Sphere, Piece::Side).expect("the side meets the sphere");
    let kept = edge_between(&part, first, Piece::Side, Piece::End).expect("the side meets the end");
    let fillet_name = part.new_feature_name(Token::Fillet);
    let set = FilletSet {
        targets: vec![reference(&part, &made), reference(&part, &kept)],
        size: ROUND_RADIUS,
        controls: Vec::new(),
    };
    let fillet = part.insert(Feature::Fillet(FilletFeature::new(fillet_name, vec![set], false)));
    part.regenerate(fillet)
        .expect("the fillet finds both edges after the move");
    moved(&mut part, fillet, Piece::End, 2.0).expect("the end of the result moves");
    let last = part.features().len() - 1;
    let once = measures_after(&part, last);
    part.regenerate(0).expect("the part regenerates again");
    assert!(
        same(&once, &measures_after(&part, last)),
        "regenerated again, the same solid"
    );

    let Feature::MoveFace(feature) = &part.features()[first] else {
        panic!("Move Face 1");
    };
    let apart = MoveFaceFeature::new(feature.header().name().clone(), feature.faces().to_vec(), 17.0, true);
    part.replace(first, Feature::MoveFace(apart));
    let failure = part
        .regenerate(first)
        .expect_err("the edge between the side and the sphere is gone");
    assert_eq!(failure.feature, fillet, "{failure:?}");
    assert!(
        matches!(failure.error, FeatureError::Reference(..)),
        "a lost reference, not an internal error: {failure:?}"
    );
    assert_eq!(
        part.state_after(first).expect("computed").bodies().len(),
        2,
        "the column stands apart"
    );
    assert!(edge_between(&part, first, Piece::Side, Piece::End).is_some());
}

#[test]
fn a_move_face_feature_on_the_ball_and_the_column_builds_its_general_case() {
    // The cases of the part tests: the ball and the column rounded, a face of the column moved, against the ball and
    // the column built with that face where it moves to and rounded the same way: the side out by 1 is a column of
    // radius 19; the start in by 8 starts 8 lower and is 8 shorter; the end in by 12 is 12 shorter.
    let (report, wide) = (COLUMNS[0], COLUMNS[1]);
    let all = ROUNDS[3].1;
    let sphere_side: &[[Piece; 2]] = &[[Piece::Sphere, Piece::Side]];
    let cases = [
        (
            report.1,
            report.2,
            sphere_side,
            Piece::Side,
            1.0,
            report.1,
            report.2 + 1.0,
            COLUMN_LENGTH,
        ),
        (
            wide.1,
            wide.2,
            sphere_side,
            Piece::Start,
            -8.0,
            [wide.1[0], wide.1[1], wide.1[2] - 8.0],
            wide.2,
            COLUMN_LENGTH - 8.0,
        ),
        (
            report.1,
            report.2,
            all,
            Piece::End,
            -12.0,
            report.1,
            report.2,
            COLUMN_LENGTH - 12.0,
        ),
    ];
    for (start, width, pairs, piece, distance, moved_start, moved_width, moved_length) in cases {
        let (mut part, union) = ball_and_column(start, width);
        let at = rounded(&mut part, union, pairs).expect("rounded");
        let got = moved(&mut part, at, piece, distance).expect("moved");
        let (mut general, union) = ball_and_column_of(moved_start, moved_width, moved_length);
        let at = rounded(&mut general, union, pairs).expect("rounded");
        let expected = measures_after(&general, at);
        assert!(
            same(&got, &expected),
            "{piece:?} {distance}: {got:?} against {expected:?}"
        );
    }
}
