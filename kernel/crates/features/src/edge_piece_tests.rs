//! Tests of the pieces of edges in a state: the cuts a sketch makes where it pierces an edge or holds a point on a
//! converted edge, the cases that cut nothing, finding pieces by name, the names after several sketches, and a fill
//! and a planar surface bounded by pieces.

use pm_geometry::{Continuity, Curve, CurveEval};
use pm_naming::{EntityKind, LinkKind, Name, NameBody, Reference, Relation, Token};
use pm_numerics::Vec3;
use pm_sketch::{Constraint, DerivationKind, Derived, GeometricConstraint, SketchEdit, SketchRef};
use pm_topology::EdgeId;

use pm_analysis::prelude::*;
use pm_face_algorithms::prelude::*;
use pm_oriented_geometry::prelude::*;

use crate::piece_tests::lines;
use crate::planar_tests::{new_part, planar};
use crate::prelude::*;
use crate::reference::{Located, Need};
use crate::tests::{
    Block, block, body_reference, circle, convert, created, extrude_into, extrude_with, face_reference, rectangle,
    sketch_on, solved_sketch,
};
use crate::{
    BasePlane, EndCondition, ExtrudeExtent, Feature, MeowBoundary, MeowNurbsFeature, Part, PlaneChoice, SketchFeature,
    State, ToolOperation,
};

/// The radius of the cylinder of [`cylinder`].
const RADIUS: f64 = 3.0;

/// The height of the cylinder of [`cylinder`].
const HEIGHT: f64 = 4.0;

/// A cylinder of radius [`RADIUS`] about the z axis from z = 0 to [`HEIGHT`], extruded from a circle on Top; its rims
/// are ring edges on periodic circles, without a vertex. Returns the index of the extrusion.
fn cylinder(part: &mut Part) -> usize {
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, RADIUS));
    extrude_with(part, sketch, ExtrudeExtent::OneSide(EndCondition::Blind(HEIGHT)), false).expect("extrudes")
}

/// A sketch on `plane` with the points where the rims of the faces `faces` pierce it; its index.
fn pierce(part: &mut Part, plane: BasePlane, faces: Vec<Reference>) -> usize {
    sketch_on(
        part,
        PlaneChoice::Base(plane),
        &[SketchEdit::AddDerivation {
            kind: DerivationKind::Intersection,
            sources: faces,
            construction: true,
            derived: Derived::default(),
        }],
    )
}

/// The edge of the state whose curve passes through the middle `middle`.
fn edge_at(state: &State, middle: Vec3) -> EdgeId {
    state
        .world()
        .edges()
        .iter()
        .map(|(id, _)| state.world().edge(id))
        .find(|e| e.middle().coincides(middle, 1e-9))
        .map(|e| e.id())
        .expect("an edge there")
}

/// The rim of the cylinder at the height `z`.
fn rim(state: &State, z: f64) -> EdgeId {
    state
        .world()
        .edges()
        .iter()
        .map(|(id, _)| state.world().edge(id))
        .find(|e| matches!(e.curve(), Curve::Circle(_)) && (e.middle().z - z).abs() < 1e-9)
        .map(|e| e.id())
        .expect("a rim there")
}

/// The point of the edge's curve at `t`.
fn at(state: &State, edge: EdgeId, t: f64) -> Vec3 {
    state.world().edge(edge).curve().eval(t)
}

/// The sketch features whose links `Piece` name `piece`, oldest first.
fn cut_by(piece: &Name) -> Vec<Name> {
    piece
        .links()
        .iter()
        .filter(|l| l.kind() == LinkKind::Piece)
        .map(|l| l.feature().clone())
        .collect()
}

/// The sketch at `at` edited further by `edits` on its solved state, which holds what its derivations yielded, and
/// regenerated on `placement`.
fn edit_sketch(part: &mut Part, at: usize, placement: PlaneChoice, edits: &[SketchEdit]) {
    let (edited, _) = solved_sketch(part, at).edit(edits).expect("solves");
    let name = part.features()[at].name().clone();
    part.replace(at, Feature::Sketch(SketchFeature::new(name, placement, false, edited)));
    part.regenerate(at).expect("regenerates");
}

/// The edits of a point at `position` held on the curve `curve`, the point made by edit `edit` of the batch.
fn held(position: Vec3, curve: SketchRef, edit: usize) -> [SketchEdit; 2] {
    [
        SketchEdit::AddPoint { position },
        SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: SketchRef::Created { edit, index: 0 },
                curve,
            }),
        },
    ]
}

/// The entity of the sketch at `at` that its derivations yielded from the edge named `edge` alone.
fn converted(part: &Part, at: usize, edge: &Name) -> SketchRef {
    solved_sketch(part, at)
        .entities()
        .find(|(_, e)| {
            matches!(e.name.stem().body(), NameBody::Created { sources, .. } if sources.as_slice() == [edge.clone()])
        })
        .map(|(_, e)| SketchRef::Name(e.name.clone()))
        .expect("the edge converted")
}

#[test]
fn a_point_where_an_edge_pierces_a_sketch_cuts_it() {
    // Front (y = 0) meets each rim, a ring, at (±3, 0): two halves each, the second across the start of the range.
    let mut part = new_part();
    let solid = cylinder(&mut part);
    let faces = vec![
        face_reference(&part, solid, Token::End),
        face_reference(&part, solid, Token::Start),
    ];
    let front = pierce(&mut part, BasePlane::Front, faces);
    let state = part.state_after(front).expect("computed");
    let (top, bottom) = (rim(state, HEIGHT), rim(state, 0.0));
    let mut cut = vec![top, bottom];
    cut.sort();
    assert_eq!(state.cut_edges(), cut);
    let pieces = state.edge_pieces(top);
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    let e = state.world().edge(top);
    let period = e.t1() - e.t0();
    assert_eq!(pieces[0].t1, pieces[1].t0);
    assert_eq!(pieces[1].t1, pieces[0].t0 + period);
    let mut places = [at(state, top, pieces[0].t0), at(state, top, pieces[0].t1)];
    places.sort_by(|a, b| a.x.total_cmp(&b.x));
    assert!(places[0].coincides(Vec3::new(-RADIUS, 0.0, HEIGHT), 1e-9), "{places:?}");
    assert!(places[1].coincides(Vec3::new(RADIUS, 0.0, HEIGHT), 1e-9), "{places:?}");
    let sketch = part.features()[front].name().clone();
    for piece in pieces {
        assert_eq!(piece.edge, top);
        assert_eq!(cut_by(&piece.name), vec![sketch.clone()]);
        assert_eq!(piece.name.stem(), state.name_of(Located::Edge(top)));
        assert!(
            e.t0() <= piece.t0 && piece.t0 < e.t1() && piece.t0 < piece.t1,
            "{piece:?}"
        );
    }
    assert_ne!(pieces[0].name, pieces[1].name);
}

#[test]
fn a_point_held_on_a_converted_edge_at_its_vertex_cuts_nothing_and_one_inside_cuts_it() {
    // The front bottom edge of the block, from (0, 0, 0) to (20, 0, 0), converted into a sketch on Top; points held on
    // it at its vertex at (0, 0) and at (5, 0): one cut, at (5, 0, 0), two pieces.
    let mut block = block();
    let part = &mut block.part;
    let state = part.state_after(1).expect("computed");
    let edge = state.name_of(Located::Edge(edge_at(state, Vec3::new(10.0, 0.0, 0.0))));
    let source = Reference::new(state, edge.clone()).expect("the edge exists");
    let on_top = PlaneChoice::Base(BasePlane::Top);
    let sketch = sketch_on(part, on_top.clone(), &[convert(vec![source], true)]);
    let line = converted(part, sketch, &edge);
    let mut edits = held(Vec3::ZERO, line.clone(), 0).to_vec();
    edits.extend(held(Vec3::new(5.0, 0.0, 0.0), line, 2));
    edit_sketch(part, sketch, on_top, &edits);
    let state = part.state_after(sketch).expect("computed");
    let front = edge_at(state, Vec3::new(10.0, 0.0, 0.0));
    let pieces = state.edge_pieces(front);
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    let e = state.world().edge(front);
    assert_eq!((pieces[0].t0, pieces[1].t1), (e.t0(), e.t1()));
    assert!(at(state, front, pieces[0].t1).coincides(Vec3::new(5.0, 0.0, 0.0), 1e-9));
    assert_eq!(state.cut_edges(), vec![front]);
}

#[test]
fn the_middle_of_a_converted_edge_cuts_it_in_two_pieces_of_equal_length() {
    // The front bottom edge of the block, from (0, 0, 0) to (20, 0, 0), converted into a sketch on Top, and a point held
    // at the middle of the converted line: not by `PointOnCurve`, but it lies on the edge all the same.
    let mut block = block();
    let part = &mut block.part;
    let state = part.state_after(1).expect("computed");
    let edge = state.name_of(Located::Edge(edge_at(state, Vec3::new(10.0, 0.0, 0.0))));
    let source = Reference::new(state, edge.clone()).expect("the edge exists");
    let on_top = PlaneChoice::Base(BasePlane::Top);
    let sketch = sketch_on(part, on_top.clone(), &[convert(vec![source], true)]);
    let line = converted(part, sketch, &edge);
    let edits = [
        SketchEdit::AddPoint {
            position: Vec3::new(6.0, 0.0, 0.0),
        },
        SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(GeometricConstraint::Midpoint {
                point: SketchRef::Created { edit: 0, index: 0 },
                curve: line,
            }),
        },
    ];
    edit_sketch(part, sketch, on_top, &edits);
    let state = part.state_after(sketch).expect("computed");
    let front = edge_at(state, Vec3::new(10.0, 0.0, 0.0));
    let pieces = state.edge_pieces(front);
    assert_eq!(pieces.len(), 2, "{pieces:?}");
    assert!(at(state, front, pieces[0].t1).coincides(Vec3::new(10.0, 0.0, 0.0), 1e-6));
    assert_eq!(state.cut_edges(), vec![front]);
}

#[test]
fn a_piece_of_an_edge_is_found_by_its_name_with_its_curve_box_and_candidates() {
    let mut part = new_part();
    let solid = cylinder(&mut part);
    let top_face = face_reference(&part, solid, Token::End);
    let front = pierce(&mut part, BasePlane::Front, vec![top_face]);
    let state = part.state_after(front).expect("computed");
    let top = rim(state, HEIGHT);
    let pieces = state.edge_pieces(top);
    let name = pieces[1].name.clone();
    let located = state.locate(&name).expect("the piece is in the state");
    assert_eq!(located, Located::EdgePiece(top, 1));
    assert_eq!(located.kind(), EntityKind::EdgePiece);
    assert_eq!(state.name_of(located), name);
    let (curve, t0, t1) = state.curve_of(located).expect("a curve").expect("a piece has one");
    assert_eq!(&curve, state.world().edge(top).curve());
    assert_eq!((t0, t1), (pieces[1].t0, pieces[1].t1));
    // A half of the rim from (−3, 0) to (3, 0) on one side of Front.
    let bounds = state.bounding_box(&name, &name).expect("a box");
    assert!(
        (bounds.max.x - RADIUS).abs() < 1e-6 && (bounds.min.x + RADIUS).abs() < 1e-6,
        "{bounds:?}"
    );
    assert!(bounds.max.y.abs() < 1e-6 || bounds.min.y.abs() < 1e-6, "{bounds:?}");
    // The candidates of a piece: the pieces of the edge, not the edge, which has pieces; an edge without a cut (the
    // bottom rim, which Front pierces but no sketch here) is its own only piece.
    assert_eq!(
        state.candidates(&name, EntityKind::EdgePiece),
        vec![Located::EdgePiece(top, 0), Located::EdgePiece(top, 1)]
    );
    let bottom = rim(state, 0.0);
    let bottom_name = state.name_of(Located::Edge(bottom));
    assert_eq!(
        state.candidates(&bottom_name, EntityKind::EdgePiece),
        vec![Located::Edge(bottom)]
    );
    // A reference to the piece resolves to it, one to the edge to the whole edge.
    let piece = Reference::new(state, name).expect("the piece exists");
    assert_eq!(piece.kind(), EntityKind::EdgePiece);
    let resolved = piece.resolve(state, Need::One).expect("resolves");
    assert_eq!(
        (resolved.hits, resolved.relations),
        (vec![located], vec![Relation::Same])
    );
    let edge = Reference::new(state, state.name_of(Located::Edge(top))).expect("the edge exists");
    assert_eq!(edge.kind(), EntityKind::Edge);
    assert_eq!(
        edge.resolve(state, Need::One).expect("resolves").hits,
        vec![Located::Edge(top)]
    );
}

#[test]
fn a_point_held_on_a_converted_edge_cuts_it_only_where_it_lies_on_it_in_space() {
    // Both rims converted into a sketch on Top, where both project onto one circle; a point held on each projection.
    // The point on the bottom rim's lies on that rim and cuts it, a ring cut once into one piece around from the cut;
    // the one on the top rim's lies 4 below it and cuts nothing.
    let mut part = new_part();
    let solid = cylinder(&mut part);
    let state = part.state_after(solid).expect("computed");
    let rims = [rim(state, HEIGHT), rim(state, 0.0)].map(|e| state.name_of(Located::Edge(e)));
    let sources = rims
        .iter()
        .map(|n| Reference::new(state, n.clone()).expect("the rim exists"))
        .collect();
    let on_top = PlaneChoice::Base(BasePlane::Top);
    let at = sketch_on(&mut part, on_top.clone(), &[convert(sources, true)]);
    let mut edits = held(Vec3::new(0.0, 3.2, 0.0), converted(&part, at, &rims[1]), 0).to_vec();
    edits.extend(held(Vec3::new(0.0, -3.2, 0.0), converted(&part, at, &rims[0]), 2));
    edit_sketch(&mut part, at, on_top, &edits);
    let state = part.state_after(at).expect("computed");
    let (top, bottom) = (rim(state, HEIGHT), rim(state, 0.0));
    let pieces = state.edge_pieces(bottom);
    assert_eq!(pieces.len(), 1, "{pieces:?}");
    let period = state.world().edge(bottom).t1() - state.world().edge(bottom).t0();
    assert_eq!(pieces[0].t1, pieces[0].t0 + period);
    assert!(state.edge_pieces(top).is_empty());
    assert_eq!(state.cut_edges(), vec![bottom]);
}

#[test]
fn a_later_sketch_cuts_the_pieces_of_an_earlier_one_and_a_reference_to_one_reaches_its_new_pieces() {
    // Front cuts the top rim at (−3, 0); Right (x = 0) then at (0, ±3): four quarters, those cut by Right named after
    // the halves of Front with a second link. A reference to a half made after Front reaches its two quarters.
    let mut part = new_part();
    let solid = cylinder(&mut part);
    let top_face = face_reference(&part, solid, Token::End);
    let front = pierce(&mut part, BasePlane::Front, vec![top_face.clone()]);
    let half = {
        let state = part.state_after(front).expect("computed");
        let top = rim(state, HEIGHT);
        Reference::new(state, state.edge_pieces(top)[0].name.clone()).expect("the half exists")
    };
    let right = pierce(&mut part, BasePlane::Right, vec![top_face]);
    let state = part.state_after(right).expect("computed");
    let top = rim(state, HEIGHT);
    let pieces = state.edge_pieces(top);
    assert_eq!(pieces.len(), 4, "{pieces:?}");
    let (by_front, by_right) = (
        part.features()[front].name().clone(),
        part.features()[right].name().clone(),
    );
    for piece in pieces {
        assert_eq!(cut_by(&piece.name), vec![by_front.clone(), by_right.clone()]);
    }
    for k in 1..4 {
        assert_eq!(pieces[k - 1].t1, pieces[k].t0);
    }
    let resolved = half.resolve(state, Need::Many).expect("resolves");
    assert_eq!(resolved.hits.len(), 2, "{resolved:?}");
    assert!(
        resolved.relations.iter().all(|&r| r == Relation::Inside),
        "{resolved:?}"
    );
    assert!(
        resolved
            .hits
            .iter()
            .all(|h| matches!(h, Located::EdgePiece(e, _) if *e == top))
    );
}

#[test]
fn a_fill_bounded_by_the_pieces_of_a_rim_is_the_fill_of_the_whole_rim() {
    // The general case is the disc bounded by the whole top rim; its two halves, cut by Front, bound the same disc.
    let mut part = new_part();
    let solid = cylinder(&mut part);
    let top_face = face_reference(&part, solid, Token::End);
    let front = pierce(&mut part, BasePlane::Front, vec![top_face]);
    let (whole, halves) = {
        let state = part.state_after(front).expect("computed");
        let top = rim(state, HEIGHT);
        let reference = |name: Name| Reference::new(state, name).expect("exists");
        let halves: Vec<Reference> = state
            .edge_pieces(top)
            .iter()
            .map(|p| reference(p.name.clone()))
            .collect();
        (vec![reference(state.name_of(Located::Edge(top)))], halves)
    };
    let mut area = |boundary: Vec<Reference>| {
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
        part.regenerate(at).expect("fills");
        let state = part.state_after(at).expect("computed");
        let body = *state.bodies().last().expect("the fill");
        let face = state.world().body(body).faces().next().expect("a face");
        face.area().expect("an area")
    };
    let (of_whole, of_halves) = (area(whole), area(halves));
    assert!(
        (of_whole - std::f64::consts::PI * RADIUS * RADIUS).abs() < 1e-6,
        "{of_whole}"
    );
    assert!((of_halves - of_whole).abs() < 1e-9, "{of_halves} against {of_whole}");
}

/// The area and the outer normal of the one face of the last body of the state after the feature `at`.
fn area_and_normal(part: &Part, at: usize) -> (f64, Vec3) {
    let state = part.state_after(at).expect("computed");
    let body = *state.bodies().last().expect("a body");
    let face = state.world().body(body).faces().next().expect("a face");
    (face.area().expect("an area"), face.normal(face.inner_point()))
}

#[test]
fn a_planar_surface_bounded_by_the_pieces_of_a_rim_is_that_of_the_whole_rim() {
    // The second half of the rim runs across the start of the range of the ring.
    let mut part = new_part();
    let solid = cylinder(&mut part);
    let top_face = face_reference(&part, solid, Token::End);
    let front = pierce(&mut part, BasePlane::Front, vec![top_face]);
    let state = part.state_after(front).expect("computed");
    let top = rim(state, HEIGHT);
    let reference = |name: Name| Reference::new(state, name).expect("exists");
    let halves: Vec<Name> = state.edge_pieces(top).iter().map(|p| p.name.clone()).collect();
    let of_halves = halves.iter().cloned().map(reference).collect();
    let of_whole = vec![reference(state.name_of(Located::Edge(top)))];
    let whole = planar(&mut part, of_whole).expect("the rim closes");
    let pieces = planar(&mut part, of_halves).expect("its halves close");
    let ((area, normal), (area_of_pieces, normal_of_pieces)) =
        (area_and_normal(&part, whole), area_and_normal(&part, pieces));
    assert!((area - std::f64::consts::PI * RADIUS * RADIUS).abs() < 1e-6, "{area}");
    assert!((area_of_pieces - area).abs() < 1e-9, "{area_of_pieces} against {area}");
    // Without a sketch the face runs against the lane of the first edge, here the edge the first piece belongs to.
    assert!(normal_of_pieces.coincides(normal, 1e-9));
    // An edge per piece, named after it.
    let state = part.state_after(pieces).expect("computed");
    let feature = part.features()[pieces].name();
    let body = state.world().body(*state.bodies().last().expect("a body"));
    let mut names: Vec<Name> = body.edges().map(|e| e.name().expect("named").clone()).collect();
    let mut expected: Vec<Name> = halves
        .into_iter()
        .map(|half| Name::created(feature.clone(), Token::Copy, vec![half]))
        .collect();
    names.sort();
    expected.sort();
    assert_eq!(names, expected);
}

#[test]
fn a_line_drawn_on_a_face_and_the_pieces_of_its_edges_bound_the_half_of_the_face_beside_it() {
    // The top of the block, 20 by 10, with a line across it at x = 6 between two of its edges, converted: the part of
    // the top left of the line is bounded by the line, the edge at x = 0 and the pieces of the two edges it ends on.
    const ACROSS: f64 = 6.0;
    let Block { mut part, .. } = block();
    let top = face_reference(&part, 1, Token::End);
    let state = part.state_after(1).expect("computed");
    let (near, far) = (
        edge_at(state, Vec3::new(10.0, 0.0, 5.0)),
        edge_at(state, Vec3::new(10.0, 10.0, 5.0)),
    );
    let left = Reference::new(
        state,
        state.name_of(Located::Edge(edge_at(state, Vec3::new(0.0, 5.0, 5.0)))),
    )
    .expect("the edge exists");
    let sides = [near, far].map(|edge| state.name_of(Located::Edge(edge)));
    let sources = sides
        .iter()
        .map(|name| Reference::new(state, name.clone()).expect("exists"))
        .collect();
    let on_top = PlaneChoice::On(top);
    let sketch = sketch_on(&mut part, on_top.clone(), &[convert(sources, true)]);
    // The points of the line are the edits 0 and 1.
    let mut edits = lines(&[[ACROSS, 0.0, ACROSS, 10.0]]);
    for (end, side) in sides.iter().enumerate() {
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: created(end),
                curve: converted(&part, sketch, side),
            }),
        });
    }
    edit_sketch(&mut part, sketch, on_top, &edits);
    let state = part.state_after(sketch).expect("computed");
    let line = solved_sketch(&part, sketch)
        .entities()
        .find(|(_, e)| !e.construction)
        .map(|(_, e)| e.name.clone())
        .expect("the line");
    let mut boundary = vec![Reference::new(state, line).expect("the line exists"), left];
    for side in [near, far] {
        let piece = state
            .edge_pieces(side)
            .iter()
            .find(|p| at(state, side, (p.t0 + p.t1) / 2.0).x < ACROSS)
            .expect("the piece left of the line");
        boundary.push(Reference::new(state, piece.name.clone()).expect("the piece exists"));
    }
    let at = planar(&mut part, boundary).expect("closes");
    let (area, normal) = area_and_normal(&part, at);
    assert!((area - ACROSS * 10.0).abs() < 1e-9, "{area}");
    assert!(normal.coincides(Vec3::Z, 1e-9), "as the sketch on the top faces");
}

/// A block over the rectangle of `width` by `depth` with its lower left corner at (x, y), from z = 0 to `height`, as a
/// Body of its own; the index of its extrusion.
pub(crate) fn another_block(part: &mut Part, [x, y]: [f64; 2], [width, depth]: [f64; 2], height: f64) -> usize {
    let sketch = sketch_on(part, PlaneChoice::Base(BasePlane::Top), &rectangle(x, y, width, depth));
    extrude_with(part, sketch, ExtrudeExtent::OneSide(EndCondition::Blind(height)), false).expect("extrudes")
}

/// The x coordinates of the ends of the pieces of `edge`, along it.
fn ends_in_x(state: &State, edge: EdgeId) -> Vec<(f64, f64)> {
    let x = |t: f64| (at(state, edge, t).x * 1e6).round() / 1e6;
    state.edge_pieces(edge).iter().map(|p| (x(p.t0), x(p.t1))).collect()
}

/// The front bottom edge of [`block`], from (0, 0, 0) to (20, 0, 0).
fn front_bottom(state: &State) -> EdgeId {
    edge_at(state, Vec3::new(10.0, 0.0, 0.0))
}

#[test]
fn the_vertices_of_another_body_on_an_edge_cut_it_in_the_name_of_the_feature_that_made_them() {
    // A block 4 wide whose front lies in the front of the block 20 wide: its corners at x = 5 and x = 9 lie on the
    // front edges of the wide one, which have three pieces each; the edges behind and beside have none, nor have those
    // of the narrow one.
    let mut part = block().part;
    assert!(part.state_after(1).expect("computed").cut_edges().is_empty());
    let narrow = another_block(&mut part, [5.0, 0.0], [4.0, 3.0], 5.0);
    let state = part.state_after(narrow).expect("computed");
    let (bottom, top) = (front_bottom(state), edge_at(state, Vec3::new(10.0, 0.0, 5.0)));
    let mut cut = vec![bottom, top];
    cut.sort();
    assert_eq!(state.cut_edges(), cut);
    let feature = part.features()[narrow].name().clone();
    for edge in cut {
        let mut ends = ends_in_x(state, edge);
        ends.iter_mut().for_each(|e| *e = (e.0.min(e.1), e.0.max(e.1)));
        ends.sort_by(|a, b| a.0.total_cmp(&b.0));
        assert_eq!(ends, vec![(0.0, 5.0), (5.0, 9.0), (9.0, 20.0)]);
        for piece in state.edge_pieces(edge) {
            assert_eq!(cut_by(&piece.name), vec![feature.clone()]);
            assert_eq!(piece.name.stem(), state.name_of(Located::Edge(edge)));
            // The piece is found again by its name, as itself.
            let reference = Reference::new(state, piece.name.clone()).expect("the piece exists");
            let found = reference.resolve(state, Need::One).expect("resolves");
            assert_eq!(found.relations, vec![Relation::Same]);
            assert_eq!(state.name_of(found.hits[0]), piece.name);
        }
    }
}

#[test]
fn a_vertex_of_another_body_at_an_end_of_an_edge_or_beside_it_cuts_nothing() {
    // The second block continues the first beyond x = 20, corner on corner; the third stands a hundredth behind the
    // front, so that its corners lie beside the front edges.
    const BESIDE: f64 = 0.01;
    let mut part = block().part;
    let next = another_block(&mut part, [20.0, 0.0], [5.0, 10.0], 5.0);
    assert!(part.state_after(next).expect("computed").cut_edges().is_empty());
    let behind = another_block(&mut part, [5.0, BESIDE], [4.0, 3.0], 5.0);
    assert!(part.state_after(behind).expect("computed").cut_edges().is_empty());
}

#[test]
fn a_ring_edge_with_one_vertex_of_another_body_on_it_is_one_piece_from_there_around() {
    let mut part = new_part();
    cylinder(&mut part);
    let beside = another_block(&mut part, [RADIUS, 0.0], [2.0, 2.0], HEIGHT);
    let state = part.state_after(beside).expect("computed");
    for z in [0.0, HEIGHT] {
        let ring = rim(state, z);
        let e = state.world().edge(ring);
        let pieces = state.edge_pieces(ring);
        assert_eq!(pieces.len(), 1, "{pieces:?}");
        assert!((pieces[0].t1 - pieces[0].t0 - (e.t1() - e.t0())).abs() < 1e-12);
        assert!(at(state, ring, pieces[0].t0).coincides(Vec3::new(RADIUS, 0.0, z), 1e-9));
    }
}

#[test]
fn a_reference_to_a_piece_reaches_the_pieces_a_later_body_cuts_from_it() {
    // The first narrow block cuts the front bottom edge at 5 and 9, a later one at 12 and 14: the piece from 9 to 20
    // becomes three, and the piece from 0 to 5 stays as it is.
    let mut part = block().part;
    let first = another_block(&mut part, [5.0, 0.0], [4.0, 3.0], 5.0);
    let (long, short) = {
        let state = part.state_after(first).expect("computed");
        let edge = front_bottom(state);
        let reference = |x: f64| {
            let piece = state
                .edge_pieces(edge)
                .iter()
                .find(|p| (at(state, edge, p.t0).x - x) * (at(state, edge, p.t1).x - x) < 0.0)
                .expect("a piece over x");
            Reference::new(state, piece.name.clone()).expect("the piece exists")
        };
        (reference(15.0), reference(2.0))
    };
    let second = another_block(&mut part, [12.0, 0.0], [2.0, 3.0], 5.0);
    let state = part.state_after(second).expect("computed");
    let edge = front_bottom(state);
    assert_eq!(state.edge_pieces(edge).len(), 5);
    let resolved = long.resolve(state, Need::Many).expect("resolves");
    assert_eq!(resolved.relations, vec![Relation::Inside; 3]);
    let mut middles: Vec<f64> = resolved
        .hits
        .iter()
        .map(|&hit| {
            let Located::EdgePiece(e, index) = hit else {
                panic!("a piece, not {hit:?}")
            };
            assert_eq!(e, edge);
            let piece = &state.edge_pieces(e)[index as usize];
            at(state, e, (piece.t0 + piece.t1) / 2.0).x
        })
        .collect();
    middles.sort_by(f64::total_cmp);
    for (middle, expected) in middles.iter().zip([10.5, 13.0, 17.0]) {
        assert!((middle - expected).abs() < 1e-9, "{middles:?}");
    }
    let resolved = short.resolve(state, Need::One).expect("resolves");
    assert_eq!(resolved.relations, vec![Relation::Same]);
}

#[test]
fn where_a_sketch_and_a_body_cut_at_one_place_the_earlier_feature_does() {
    // A point held on the converted front bottom edge at x = 5, and the corner of a narrow block there; in both orders.
    let on_top = PlaneChoice::Base(BasePlane::Top);
    let point_at = |part: &mut Part, before: usize| {
        let state = part.state_after(before).expect("computed");
        let edge = state.name_of(Located::Edge(front_bottom(state)));
        let source = Reference::new(state, edge.clone()).expect("the edge exists");
        let sketch = sketch_on(part, on_top.clone(), &[convert(vec![source], true)]);
        let line = converted(part, sketch, &edge);
        edit_sketch(part, sketch, on_top.clone(), &held(Vec3::new(5.0, 0.0, 0.0), line, 0));
        sketch
    };
    let links = |part: &Part, at: usize| -> Vec<Vec<Name>> {
        let state = part.state_after(at).expect("computed");
        let mut links: Vec<Vec<Name>> = state
            .edge_pieces(front_bottom(state))
            .iter()
            .map(|p| cut_by(&p.name))
            .collect();
        links.sort();
        links.dedup();
        links
    };
    // The sketch first: the pieces it left keep their names, and the block cuts the one beyond x = 5 at x = 9 only.
    let mut part = block().part;
    let sketch = point_at(&mut part, 1);
    let before: Vec<Name> = {
        let state = part.state_after(sketch).expect("computed");
        let edge = front_bottom(state);
        state.edge_pieces(edge).iter().map(|p| p.name.clone()).collect()
    };
    assert_eq!(before.len(), 2);
    let narrow = another_block(&mut part, [5.0, 0.0], [4.0, 3.0], 5.0);
    let (by_sketch, by_block) = (
        part.features()[sketch].name().clone(),
        part.features()[narrow].name().clone(),
    );
    let mut expected = vec![vec![by_sketch.clone()], vec![by_sketch, by_block]];
    expected.sort();
    assert_eq!(links(&part, narrow), expected);
    let state = part.state_after(narrow).expect("computed");
    let now: Vec<&Name> = state.edge_pieces(front_bottom(state)).iter().map(|p| &p.name).collect();
    assert_eq!(now.len(), 3);
    assert_eq!(before.iter().filter(|name| now.contains(name)).count(), 1);
    // The block first: the point of the sketch finds the edge cut there and adds nothing.
    let mut part = block().part;
    let narrow = another_block(&mut part, [5.0, 0.0], [4.0, 3.0], 5.0);
    let of_block = links(&part, narrow);
    let sketch = point_at(&mut part, narrow);
    assert_eq!(links(&part, sketch), of_block);
    let state = part.state_after(sketch).expect("computed");
    assert_eq!(state.edge_pieces(front_bottom(state)).len(), 3);
}

#[test]
fn a_reference_to_a_piece_two_sketches_cut_reaches_it_where_a_body_between_them_cuts_as_well() {
    // Points held on the converted front bottom edge at x = 4 and, by a later sketch, at x = 16; a narrow block made
    // between the two sketches stands away from the edge, or with corners on it at x = 8 and x = 12.
    let on_top = PlaneChoice::Base(BasePlane::Top);
    let built = |depth: f64| -> (Part, usize) {
        let mut part = block().part;
        let point_at = |part: &mut Part, x: f64| {
            let state = part.state_after(part.features().len() - 1).expect("computed");
            let edge = state.name_of(Located::Edge(front_bottom(state)));
            let source = Reference::new(state, edge.clone()).expect("the edge exists");
            let sketch = sketch_on(part, on_top.clone(), &[convert(vec![source], true)]);
            let line = converted(part, sketch, &edge);
            edit_sketch(part, sketch, on_top.clone(), &held(Vec3::new(x, 0.0, 0.0), line, 0));
            sketch
        };
        point_at(&mut part, 4.0);
        another_block(&mut part, [8.0, depth], [4.0, 3.0], 5.0);
        let last = point_at(&mut part, 16.0);
        (part, last)
    };
    let (apart, last) = built(30.0);
    let then = apart.state_after(last).expect("computed");
    let edge = front_bottom(then);
    let reference = |x: f64| {
        let piece = then
            .edge_pieces(edge)
            .iter()
            .find(|p| (at(then, edge, p.t0).x - x) * (at(then, edge, p.t1).x - x) < 0.0)
            .expect("a piece over x");
        Reference::new(then, piece.name.clone()).expect("the piece exists")
    };
    let (middle, end) = (reference(10.0), reference(18.0));
    let (touching, last) = built(0.0);
    let now = touching.state_after(last).expect("computed");
    let edge = front_bottom(now);
    assert_eq!(now.edge_pieces(edge).len(), 5);
    let reached = |reference: &Reference| -> Vec<(f64, f64)> {
        let resolved = reference.resolve(now, Need::Many).expect("resolves");
        let mut ranges: Vec<(f64, f64)> = resolved
            .hits
            .iter()
            .map(|&hit| {
                let (curve, t0, t1) = now.curve_of(hit).expect("a curve").expect("a piece has one");
                let (a, b) = (curve.eval(t0).x, curve.eval(t1).x);
                (a.min(b), a.max(b))
            })
            .collect();
        ranges.sort_by(|a, b| a.0.total_cmp(&b.0));
        ranges
    };
    assert_eq!(reached(&end), vec![(16.0, 20.0)]);
    assert_eq!(reached(&middle), vec![(4.0, 8.0), (8.0, 12.0), (12.0, 16.0)]);
}

#[test]
fn a_piece_of_an_edge_that_a_feature_split_is_found_by_its_name() {
    // A slot from x = 8 to x = 10 through the front of the block splits its front bottom edge into two edges between
    // the same faces, named by links `Piece` of the cut; a narrow block then cuts the longer one at 14 and 16.
    let mut part = block().part;
    let slot = sketch_on(
        &mut part,
        PlaneChoice::Base(BasePlane::Top),
        &rectangle(8.0, -1.0, 2.0, 3.0),
    );
    let scope = vec![body_reference(&part, 1)];
    let through = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    extrude_into(&mut part, slot, &[0], through, false, ToolOperation::Remove(scope)).expect("cuts");
    let narrow = another_block(&mut part, [14.0, 0.0], [2.0, 3.0], 5.0);
    let state = part.state_after(narrow).expect("computed");
    let longer = edge_at(state, Vec3::new(15.0, 0.0, 0.0));
    let pieces = state.edge_pieces(longer);
    assert_eq!(pieces.len(), 3, "{pieces:?}");
    for (index, piece) in pieces.iter().enumerate() {
        assert_eq!(
            state.locate(&piece.name),
            Some(Located::EdgePiece(longer, index as u32))
        );
    }
    assert_eq!(
        state.locate(&state.name_of(Located::Edge(longer))),
        Some(Located::Edge(longer))
    );
}
