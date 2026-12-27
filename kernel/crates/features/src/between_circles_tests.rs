//! Tests of the pieces a boundary takes where curves of several features meet: two circles above each other and two
//! splines from one to the other, drawn in three sketches. The circles are cut where the splines end on them, as edges
//! of the sheets extruded from the curves and as the curves themselves; the splines and the halves of the circles bound
//! a fill, the whole circles do not, and a circle beside which a spline ends is not cut and the failure says how far.

use pm_analysis::prelude::*;
use pm_geometry::{Continuity, CubicEnds, CurveEval};
use pm_naming::{EntityKind, LinkKind, Name, Reference, Relation, Token};
use pm_numerics::{Range, Vec3, sqrt};
use pm_operations::{BesideEnd, MeowError};
use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, SketchEdit};
use pm_topology::{BodyKind, EdgeId};

use crate::edge_piece_tests::another_block;
use crate::piece_tests::{hash, lines, middles};
use crate::planar_tests::new_part;
use crate::prelude::*;
use crate::reference::{Located, Need};
use crate::tests::{circle, created, sketch_on, solved_sketch};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, MeowBoundary, MeowNurbsFeature,
    OperationError, OperationFailure, Part, PlaneChoice, PlaneDefinition, PlaneFeature, ProfileResult, State,
};

/// The radius of both circles.
const RADIUS: f64 = 3.0;

/// How high the upper circle lies above the lower one, which lies in z = 0.
const HEIGHT: f64 = 8.0;

/// How far the sheets are extruded from the curves.
const DEPTH: f64 = 5.0;

/// The sketches of the lower circle, of the upper circle and of the two splines.
struct Drawn {
    lower: usize,
    upper: usize,
    splines: usize,
}

/// Two circles about the z axis, the upper one moved by `beside` along y, and in the plane y = 0 two splines from (±3,
/// 0) to (±3, 8) bulging outward: they end on the lower circle, and on the upper one if it is not moved.
fn drawn(part: &mut Part, beside: f64) -> Drawn {
    let lower = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, RADIUS));
    let above = plane_above(part);
    let upper = sketch_on(part, above, &circle(0.0, beside, RADIUS));
    let mut edits = Vec::new();
    for side in [-1.0, 1.0] {
        let first = edits.len();
        edits.extend(
            [(RADIUS, 0.0), (RADIUS + 1.0, HEIGHT / 2.0), (RADIUS, HEIGHT)].map(|(x, z)| SketchEdit::AddPoint {
                position: Vec3::new(side * x, z, 0.0),
            }),
        );
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: (first..first + 3).map(created).collect(),
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            }),
            construction: false,
        });
    }
    let splines = sketch_on(part, PlaneChoice::Base(BasePlane::Front), &edits);
    Drawn { lower, upper, splines }
}

/// A new plane parallel to Top, [`HEIGHT`] above it.
fn plane_above(part: &mut Part) -> PlaneChoice {
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::Offset {
        base: PlaneChoice::Base(BasePlane::Top),
        distance: HEIGHT,
        reverse: false,
    };
    let plane = part.insert(Feature::Plane(PlaneFeature::new(name.clone(), definition, false)));
    part.regenerate(plane).expect("a plane");
    PlaneChoice::On(reference(part, plane, name))
}

/// The reference to the object named `name` in the state after `at`.
fn reference(part: &Part, at: usize, name: Name) -> Reference {
    Reference::new(part.state_after(at).expect("computed"), name).expect("the object exists")
}

/// The references to the entities of the sketch at `at`, in their order.
fn entities(part: &Part, at: usize) -> Vec<Reference> {
    let names: Vec<Name> = solved_sketch(part, at)
        .entities()
        .map(|(_, e)| e.name.clone())
        .collect();
    names.into_iter().map(|name| reference(part, at, name)).collect()
}

/// The sheet extruded by [`DEPTH`] from the curves of the sketch at `at`; its index.
fn sheet(part: &mut Part, at: usize, flip: bool) -> usize {
    let profile = entities(part, at);
    let name = part.new_feature_name(Token::Extrude);
    let extent = ExtrudeExtent::OneSide(EndCondition::Blind(DEPTH));
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name,
        profile,
        extent,
        flip,
        ProfileResult::Surface,
    )));
    part.regenerate(at).expect("extrudes");
    at
}

/// The edge whose middle lies at `middle`.
fn edge_with_middle(state: &State, middle: Vec3) -> Option<EdgeId> {
    let world = state.world();
    world
        .edges()
        .iter()
        .map(|(id, _)| world.edge(id))
        .find(|e| e.middle().coincides(middle, 1e-6))
        .map(|e| e.id())
}

/// The rim of a sheet of a circle at the height `z`: the edge every point of which lies there.
fn rim(state: &State, z: f64) -> EdgeId {
    let world = state.world();
    world
        .edges()
        .iter()
        .map(|(id, _)| world.edge(id))
        .find(|e| {
            let samples = Range::new(e.t0(), e.t1());
            e.is_ring()
                && [samples.lo(), samples.middle()]
                    .iter()
                    .all(|&t| (e.curve().eval(t).z - z).abs() < 1e-9)
        })
        .map(|e| e.id())
        .expect("a rim there")
}

/// Inserts a fill over the boundary `boundary`, G0 all around, and regenerates it; its index or its failure.
fn fill(part: &mut Part, boundary: Vec<Reference>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::MeowNurbs);
    let boundary = boundary
        .into_iter()
        .map(|piece| MeowBoundary {
            piece,
            continuity: Continuity::G0,
        })
        .collect();
    let at = part.insert(Feature::MeowNurbs(MeowNurbsFeature::new(
        name,
        boundary,
        Vec::new(),
        0.5,
    )));
    let done = part.regenerate(at).map(|()| at).map_err(|f| f.error);
    if done.is_err() {
        part.remove(at);
    }
    done
}

/// Checks that the newest Body after `at` is a sheet of one valid Face with four edges.
fn assert_is_sheet_of_four_sides(part: &Part, at: usize) {
    let state = part.state_after(at).expect("computed");
    let world = state.world();
    let body = *state.bodies().last().expect("the fill");
    assert_eq!(world.body(body).kind(), BodyKind::Sheet);
    assert_eq!(world.body(body).faces().count(), 1);
    assert_eq!(world.body(body).edges().count(), 4);
    assert_eq!(world.deep_check(Some(body)), vec![]);
}

/// The open end a failed fill reports, with the failure.
fn open_end(failed: Result<usize, FeatureError>) -> (pm_operations::OpenEnd, OperationFailure) {
    let Err(FeatureError::Operation(failure)) = failed else {
        panic!("a failure of the operation, not {failed:?}")
    };
    let OperationError::Meow(MeowError::NotClosed(open)) = &failure.error else {
        panic!("a boundary that stays open, not {failure:?}")
    };
    ((**open).clone(), failure)
}

/// The names of the features whose links `Piece` name `piece`, in their order.
fn cut_by(piece: &Name) -> Vec<Name> {
    piece
        .links()
        .iter()
        .filter(|l| l.kind() == LinkKind::Piece)
        .map(|l| l.feature().clone())
        .collect()
}

/// The piece of the edge `edge` whose middle has the sign `side` in y.
fn half_of_edge(state: &State, edge: EdgeId, side: f64) -> Name {
    let curve = state.world().edge(edge).curve();
    state
        .edge_pieces(edge)
        .iter()
        .find(|p| curve.eval((p.t0 + p.t1) / 2.0).y * side > 0.0)
        .map(|p| p.name.clone())
        .expect("a half on that side")
}

#[test]
fn the_rims_of_two_sheets_are_cut_where_the_corners_of_a_third_lie_and_their_halves_and_its_sides_bound_a_fill() {
    let mut part = new_part();
    let Drawn { lower, upper, splines } = drawn(&mut part, 0.0);
    let between = sheet(&mut part, splines, false);
    let below = sheet(&mut part, lower, true);
    let above = sheet(&mut part, upper, false);
    let state = part.state_after(above).expect("computed");
    let rims = [rim(state, 0.0), rim(state, HEIGHT)];
    let by = part.features()[between].name().clone();
    for rim in rims {
        let pieces = state.edge_pieces(rim);
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        assert!(pieces.iter().all(|p| cut_by(&p.name) == vec![by.clone()]));
    }
    // The other rims of the sheets, away from the splines, have no pieces.
    assert_eq!(state.cut_edges().len(), 2);
    assert!(state.edge_pieces(rim(state, -DEPTH)).is_empty());
    // The rims were cut as soon as both sheets were there.
    assert_eq!(part.state_after(below).expect("computed").cut_edges().len(), 1);
    let sides = [-1.0, 1.0].map(|side| {
        let middle = Vec3::new(side * (RADIUS + 1.0), 0.0, HEIGHT / 2.0);
        state.name_of(Located::Edge(
            edge_with_middle(state, middle).expect("the side of the sheet"),
        ))
    });
    let halves = rims.map(|rim| half_of_edge(state, rim, 1.0));
    let boundary =
        |names: &[Name]| -> Vec<Reference> { names.iter().map(|name| reference(&part, above, name.clone())).collect() };
    let (halves, sides) = (boundary(&halves), boundary(&sides));
    let wholes = boundary(&rims.map(|rim| state.name_of(Located::Edge(rim))));
    let at = fill(&mut part, [halves, sides.clone()].concat()).expect("the boundary closes");
    assert_is_sheet_of_four_sides(&part, at);
    // The whole rims close by themselves: the failure names one, the side that ends on it and where.
    let (open, failure) = open_end(fill(&mut part, [wholes, sides].concat()));
    assert!(matches!(open.beside, BesideEnd::On { closes: true, .. }), "{open:?}");
    assert_eq!(failure.position, Some(open.at));
    assert_eq!(failure.objects.len(), 2);
}

#[test]
fn a_rim_beside_which_a_corner_lies_is_not_cut_and_the_failure_names_the_gap() {
    // The upper circle moved by 0.32 along y: the ends of the splines at (±3, 0, 8) lie √(9 + 0.32²) − 3 beside it.
    const BESIDE: f64 = 0.32;
    let mut part = new_part();
    let Drawn { lower, upper, splines } = drawn(&mut part, BESIDE);
    sheet(&mut part, splines, false);
    sheet(&mut part, lower, true);
    let above = sheet(&mut part, upper, false);
    let state = part.state_after(above).expect("computed");
    let (lower_rim, upper_rim) = (rim(state, 0.0), rim(state, HEIGHT));
    assert_eq!(state.cut_edges(), vec![lower_rim]);
    let upper_name = state.name_of(Located::Edge(upper_rim));
    let mut names = vec![half_of_edge(state, lower_rim, 1.0), upper_name.clone()];
    names.extend([-1.0, 1.0].map(|side| {
        let middle = Vec3::new(side * (RADIUS + 1.0), 0.0, HEIGHT / 2.0);
        state.name_of(Located::Edge(
            edge_with_middle(state, middle).expect("the side of the sheet"),
        ))
    }));
    let boundary = names.iter().map(|name| reference(&part, above, name.clone())).collect();
    let (open, failure) = open_end(fill(&mut part, boundary));
    let BesideEnd::Apart { source, distance } = &open.beside else {
        panic!("a gap, not {open:?}")
    };
    let gap = sqrt(RADIUS * RADIUS + BESIDE * BESIDE) - RADIUS;
    assert!((distance - gap).abs() < 1e-9, "{distance}, not {gap}");
    assert_eq!(*source, upper_name);
    assert_eq!(failure.objects, vec![open.source.clone(), upper_name]);
    assert!((open.at.z - HEIGHT).abs() < 1e-9 && (open.at.x.abs() - RADIUS).abs() < 1e-9);
    assert_eq!(failure.position, Some(open.at));
}

#[test]
fn circles_of_sketches_are_cut_where_the_splines_of_another_end_and_bound_a_fill_without_a_body() {
    let mut part = new_part();
    let Drawn { lower, upper, splines } = drawn(&mut part, 0.0);
    let state = part.state_after(splines).expect("computed");
    let by = part.features()[splines].name().clone();
    let mut boundary = Vec::new();
    for (index, sketch) in [(0, lower), (1, upper)] {
        assert_eq!(state.sketch_at(index).name, *part.features()[sketch].name());
        // The sketch itself does not cut its circle; the ends of the splines of the third do, each piece ending at two.
        assert!(state.sketch_at(index).pieces().is_ok_and(|own| own.is_empty()));
        let pieces = state.sketch_pieces(index).expect("pieces");
        assert_eq!(pieces.len(), 2, "{pieces:?}");
        assert_eq!(pieces[0].t1, pieces[1].t0);
        for piece in pieces {
            assert_eq!(cut_by(&piece.name), vec![by.clone()]);
            assert!(piece.ends.iter().all(|names| names.len() == 1));
            let found = reference(&part, splines, piece.name.clone());
            assert_eq!(found.kind(), EntityKind::SketchPiece);
            let resolved = found.resolve(state, Need::One).expect("resolves");
            assert_eq!(resolved.relations, vec![Relation::Same]);
            assert_eq!(state.name_of(resolved.hits[0]), piece.name);
        }
        let half = pieces.iter().find(|p| p.middle().y > 0.0).expect("the half at y > 0");
        boundary.push(reference(&part, splines, half.name.clone()));
        // Before the splines were there, the circle was whole.
        let before = part.state_after(upper).expect("computed");
        assert!(before.sketch_pieces(index).is_ok_and(<[_]>::is_empty));
    }
    boundary.extend(entities(&part, splines));
    let at = fill(&mut part, boundary).expect("the boundary closes");
    assert_is_sheet_of_four_sides(&part, at);
}

#[test]
fn the_vertices_of_a_body_and_the_points_another_sketch_puts_on_it_cut_a_curve_of_a_sketch() {
    // The circle lies in the plane of the top of the block that comes later, away from the sketch of that block.
    let mut part = new_part();
    let above = plane_above(&mut part);
    let sketch = sketch_on(&mut part, above, &circle(0.0, 0.0, RADIUS));
    let curve = entities(&part, sketch);
    // A sketch on Right with the points where the circle pierces it, (0, ±3, 8).
    let pierced = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Right),
        &[SketchEdit::AddDerivation {
            kind: pm_sketch::DerivationKind::Intersection,
            sources: curve,
            derived: pm_sketch::Derived::default(),
            construction: true,
        }],
    );
    let state = part.state_after(pierced).expect("computed");
    let (by_sketch, pieces) = (
        part.features()[pierced].name().clone(),
        state.sketch_pieces(0).expect("pieces"),
    );
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    assert!(pieces.iter().all(|p| cut_by(&p.name) == vec![by_sketch.clone()]));
    let right = pieces.iter().find(|p| p.middle().x > 0.0).expect("the half at x > 0");
    let (left, right) = (
        pieces
            .iter()
            .find(|p| p.middle().x < 0.0)
            .expect("the other")
            .name
            .clone(),
        reference(&part, pierced, right.name.clone()),
    );
    // A block with a corner of its top on the circle at (3, 0, 8): it cuts the half there, whose reference reaches both
    // quarters; the other half stays as it is.
    let block = another_block(&mut part, [RADIUS, 0.0], [2.0, 2.0], HEIGHT);
    let state = part.state_after(block).expect("computed");
    let pieces = state.sketch_pieces(0).expect("pieces");
    assert_eq!(pieces.len(), 3, "{pieces:?}");
    assert!(pieces.iter().any(|p| p.name == left));
    let by_block = part.features()[block].name().clone();
    let resolved = right.resolve(state, Need::Many).expect("resolves");
    assert_eq!(resolved.relations, vec![Relation::Inside; 2]);
    for hit in resolved.hits {
        assert_eq!(cut_by(&state.name_of(hit)), vec![by_sketch.clone(), by_block.clone()]);
    }
}

#[test]
fn what_a_sketch_cuts_itself_keeps_its_pieces_and_only_ends_of_curves_drawn_elsewhere_cut_them() {
    // Four lines that cross at the corners of a rectangle of 20 by 10 (each side in three pieces). A second sketch in
    // the same plane: a line that ends at (8, 0) on the bottom side, one that crosses it at x = 12, a construction line
    // that ends at (15, 0), and one that ends at the corner (20, 0), where the side is cut already.
    let mut part = new_part();
    let first = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &hash());
    let own = middles(&part);
    let middle = reference(&part, first, own[0].clone());
    let mut edits = lines(&[
        [8.0, 0.0, 8.0, 3.0],
        [12.0, -2.0, 12.0, 3.0],
        [20.0, 0.0, 17.0, 4.0],
        [15.0, 0.0, 15.0, 3.0],
    ]);
    if let Some(SketchEdit::AddEntity { construction, .. }) = edits.last_mut() {
        *construction = true;
    }
    let second = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Top), &edits);
    let state = part.state_after(second).expect("computed");
    let pieces = state.sketch_pieces(0).expect("pieces");
    let before = state.sketch_at(0).pieces().expect("pieces");
    assert_eq!((before.len(), pieces.len()), (12, 13));
    let kept = before
        .iter()
        .filter(|p| pieces.iter().any(|now| now.name == p.name))
        .count();
    assert_eq!(kept, 11, "all but the middle of the bottom side");
    let resolved = middle.resolve(state, Need::Many).expect("resolves");
    assert_eq!(resolved.relations, vec![Relation::Inside; 2]);
    let mut ranges: Vec<(f64, f64)> = resolved
        .hits
        .iter()
        .map(|&hit| {
            let (curve, t0, t1) = state.curve_of(hit).expect("a curve").expect("a piece has one");
            let (a, b) = (curve.eval(t0).x, curve.eval(t1).x);
            (a.min(b), a.max(b))
        })
        .collect();
    ranges.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (range, expected) in ranges.iter().zip([(0.0, 8.0), (8.0, 20.0)]) {
        assert!(
            (range.0 - expected.0).abs() < 1e-9 && (range.1 - expected.1).abs() < 1e-9,
            "{ranges:?}"
        );
    }
    // The line that ends on the side is not cut there; the one that crosses it neither, as nothing ends on it.
    assert!(state.sketch_pieces(1).is_ok_and(<[_]>::is_empty));
}

#[test]
fn a_reference_to_a_piece_of_a_curve_reaches_it_where_a_sketch_made_before_cuts_the_curve_as_well() {
    // A circle; a line that ends at (0, 3) on it or beside it; two lines of a third sketch that end at (±3, 0) on it.
    // The upper half of the circle, named after the ends of the two, is two quarters where the first line cuts as well.
    let on_top = PlaneChoice::Base(BasePlane::Top);
    let built = |end: f64| -> (Part, usize) {
        let mut part = new_part();
        sketch_on(&mut part, on_top.clone(), &circle(0.0, 0.0, RADIUS));
        sketch_on(&mut part, on_top.clone(), &lines(&[[0.0, end, 0.0, 9.0]]));
        let across = [[RADIUS, 0.0, 9.0, 0.0], [-RADIUS, 0.0, -9.0, 0.0]];
        let last = sketch_on(&mut part, on_top.clone(), &lines(&across));
        (part, last)
    };
    let (beside, last) = built(RADIUS + 1.0);
    let halves = beside
        .state_after(last)
        .expect("computed")
        .sketch_pieces(0)
        .expect("pieces");
    assert_eq!(halves.len(), 2);
    let upper = halves.iter().find(|p| p.middle().y > 0.0).expect("the upper half");
    let upper = reference(&beside, last, upper.name.clone());
    let (touching, last) = built(RADIUS);
    let state = touching.state_after(last).expect("computed");
    assert_eq!(state.sketch_pieces(0).expect("pieces").len(), 3);
    let resolved = upper.resolve(state, Need::Many).expect("resolves");
    assert_eq!(resolved.relations, vec![Relation::Inside; 2]);
    for hit in resolved.hits {
        let (curve, t0, t1) = state.curve_of(hit).expect("a curve").expect("a piece has one");
        assert!(curve.eval((t0 + t1) / 2.0).y > 0.0);
        assert!((t1 - t0 - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }
}
