//! Tests of Extrude, Revolve and Sweep as surfaces over the part: the sheets of the contours of regions against the
//! solids of the same regions (the same side faces by name), open chains of curves with the edges of their boundary,
//! the ends of an extrusion that are lengths and those that would cut the sheet, the profile at the axis of a
//! revolution, a sheet along a path, and the failures a user can cause.

use std::f64::consts::{PI, TAU};
use std::sync::Arc;

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::SweepError;
use pm_sketch::{EntityGeometry, LineEntity, SketchEdit};
use pm_topology::{BodyId, BodyKind, Closedness};

use crate::prelude::*;
use crate::tests::{Collect, circle, created, face_reference, failure, locations_at, near, rectangle, slanted_prism};
use crate::tool_tests::{
    circle_through_square, path, path_into_itself, rectangle_and_axis, reference, region, sketch_on,
};
use crate::{
    BasePlane, EndCondition, EndObject, ExtrudeExtent, ExtrudeFeature, Feature, FeatureError, FeatureParameter,
    OperationError, ParameterError, Part, PlaneChoice, ProfileResult, RevolveExtent, RevolveFeature, SketchFeature,
    State, SweepFeature, ToolOperation,
};

fn new_part() -> Part {
    Part::new(Arc::new(Collect::default()))
}

/// The edits of the open polyline through `corners`: its points (edits 0 to n − 1) and its lines (edits n to 2 n − 2).
pub(crate) fn polyline(corners: &[(f64, f64)]) -> Vec<SketchEdit> {
    let n = corners.len();
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..n - 1 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created(i + 1),
            }),
            construction: false,
        });
    }
    edits
}

/// Inserts an extrusion of `profile` by `extent` that builds `result` and regenerates it; returns its index or the
/// error of the feature.
fn extruded(
    part: &mut Part,
    profile: Vec<Reference>,
    extent: ExtrudeExtent,
    result: ProfileResult,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Extrude);
    let at = part.insert(Feature::Extrude(ExtrudeFeature::new(
        name, profile, extent, false, result,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

fn blind(length: f64) -> ExtrudeExtent {
    ExtrudeExtent::OneSide(EndCondition::Blind(length))
}

/// The sheets of `state`, in its order of the bodies.
pub(crate) fn sheets(state: &State) -> Vec<BodyId> {
    let world = state.world();
    state
        .bodies()
        .iter()
        .copied()
        .filter(|&b| world.body(b).kind() == BodyKind::Sheet)
        .collect()
}

/// The names of the faces of `body` in `state`, sorted.
fn faces_of(state: &State, body: BodyId) -> Vec<Name> {
    let mut names: Vec<Name> = state.world().body(body).faces().map(|f| f.name().clone()).collect();
    names.sort();
    names
}

/// The names of the edges of `body` in `state` created in the role `role`, sorted.
fn edges_with_role(state: &State, body: BodyId, role: Token) -> Vec<Name> {
    let mut names: Vec<Name> = state
        .world()
        .body(body)
        .edges()
        .map(|e| e.name().expect("named at the end of the feature").clone())
        .filter(|n| matches!(n.body(), NameBody::Created { role: r, .. } if *r == role))
        .collect();
    names.sort();
    names
}

/// The names `feature` creates in the role `role` from each of `sources` alone, sorted.
fn created_from(feature: &Name, role: Token, sources: &[Name]) -> Vec<Name> {
    let mut names: Vec<Name> = sources
        .iter()
        .map(|source| Name::created(feature.clone(), role, vec![source.clone()]))
        .collect();
    names.sort();
    names
}

/// The lowest and the highest z of the vertices of `body` in `state`.
fn heights(state: &State, body: BodyId) -> (f64, f64) {
    state
        .world()
        .body(body)
        .vertices()
        .map(|v| v.point().z)
        .fold((f64::MAX, f64::MIN), |(lo, hi), z| (lo.min(z), hi.max(z)))
}

/// The area of `body` in `state`.
pub(crate) fn area(state: &State, body: BodyId) -> f64 {
    state.world().body(body).area(1e-9).expect("converges")
}

#[test]
fn a_region_extrudes_into_a_sheet_of_the_side_faces_of_its_solid_with_a_named_boundary() {
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let lines: Vec<Name> = (4..8).map(|i| names[i][0].clone()).collect();
    let profile = region(&part, 0);
    let at = extruded(&mut part, vec![profile.clone()], blind(5.0), ProfileResult::Surface).expect("a surface");
    let state = part.state_after(at).expect("computed");
    let extrude = Name::numbered(None, Token::Extrude, 1);
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet, got {:?}", state.bodies());
    };
    assert_eq!(state.bodies().len(), 1, "nothing but the sheet");
    let body = state.world().body(sheet);
    assert_eq!(*body.name(), Name::created(extrude.clone(), Token::Body, vec![]));
    assert_eq!(
        body.outer_shell().expect("a shell").closedness(),
        Closedness::Open,
        "no caps"
    );
    assert_eq!(faces_of(state, sheet), created_from(&extrude, Token::Side, &lines));
    assert_eq!(
        edges_with_role(state, sheet, Token::StartEdge),
        created_from(&extrude, Token::StartEdge, &lines)
    );
    assert_eq!(
        edges_with_role(state, sheet, Token::EndEdge),
        created_from(&extrude, Token::EndEdge, &lines)
    );
    assert_eq!(
        (
            body.edges().count(),
            edges_with_role(state, sheet, Token::SideEdge).len()
        ),
        (12, 0),
        "the side edges of a closed contour lie between two faces"
    );
    assert!((area(state, sheet) - 60.0 * 5.0).abs() < 1e-8);
    assert!(near(heights(state, sheet).0, 0.0) && near(heights(state, sheet).1, 5.0));

    // The solid of the same region: its side faces carry the same names, so a reference to one survives the switch.
    let mut solid = new_part();
    sketch_on(&mut solid, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let profile = region(&solid, 0);
    let at = extruded(
        &mut solid,
        vec![profile],
        blind(5.0),
        ProfileResult::Solid(ToolOperation::NewBody),
    )
    .expect("a solid");
    let of_solid = solid.state_after(at).expect("computed");
    let sides: Vec<Name> = faces_of(of_solid, of_solid.bodies()[0])
        .into_iter()
        .filter(|n| matches!(n.body(), NameBody::Created { role: Token::Side, .. }))
        .collect();
    assert_eq!(sides, faces_of(state, sheet));
}

#[test]
fn open_curves_extrude_into_a_sheet_per_chain_with_side_edges_named_after_their_points() {
    // An L of two lines that share a point, and a line apart from it.
    let mut part = new_part();
    let names = sketch_on(
        &mut part,
        BasePlane::Top,
        &polyline(&[(0.0, 0.0), (10.0, 0.0), (10.0, 5.0)]),
    );
    let (corner_start, corner_end) = (names[0][0].clone(), names[2][0].clone());
    let l: Vec<Name> = vec![names[3][0].clone(), names[4][0].clone()];
    let apart = sketch_on(&mut part, BasePlane::Top, &polyline(&[(20.0, 0.0), (20.0, 8.0)]));
    let _ = apart;
    let curves: Vec<Reference> = l.iter().map(|name| reference(&part, name)).collect();
    let at = extruded(&mut part, curves, blind(4.0), ProfileResult::Surface).expect("a surface of curves alone");
    let state = part.state_after(at).expect("computed");
    let extrude = Name::numbered(None, Token::Extrude, 1);
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet, got {:?}", state.bodies());
    };
    assert_eq!(faces_of(state, sheet), created_from(&extrude, Token::Side, &l));
    assert_eq!(
        edges_with_role(state, sheet, Token::SideEdge),
        created_from(&extrude, Token::SideEdge, &[corner_start, corner_end]),
        "the ends of the chain by the points of the sketch there"
    );
    assert_eq!(
        edges_with_role(state, sheet, Token::StartEdge),
        created_from(&extrude, Token::StartEdge, &l)
    );
    assert_eq!(state.world().body(sheet).edges().count(), 7, "one edge at the corner");
    assert!((area(state, sheet) - 15.0 * 4.0).abs() < 1e-8);
}

#[test]
fn two_chains_of_one_sketch_are_two_sheets_told_apart() {
    // Two lines of one sketch that do not meet.
    let mut part = new_part();
    let mut edits = polyline(&[(0.0, 0.0), (10.0, 0.0)]);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(0.0, 5.0, 0.0),
    });
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(8.0, 5.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(3),
            end: created(4),
        }),
        construction: false,
    });
    let names = sketch_on(&mut part, BasePlane::Top, &edits);
    let curves = vec![reference(&part, &names[2][0]), reference(&part, &names[5][0])];
    let at = extruded(&mut part, curves, blind(3.0), ProfileResult::Surface).expect("two sheets");
    let state = part.state_after(at).expect("computed");
    let both = sheets(state);
    assert_eq!(both.len(), 2);
    let world = state.world();
    assert_ne!(world.body(both[0]).name(), world.body(both[1]).name(), "told apart");
    let mut areas: Vec<f64> = both.iter().map(|&b| area(state, b)).collect();
    areas.sort_by(f64::total_cmp);
    assert!((areas[0] - 24.0).abs() < 1e-8 && (areas[1] - 30.0).abs() < 1e-8);
}

/// A part with a block of 20 × 10 × 5 on Top and, beside it, a sketch on Top with one line from (30, 0) to (30, 10);
/// the reference to the line.
fn block_and_line() -> (Part, Reference) {
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &rectangle(0.0, 0.0, 20.0, 10.0));
    let profile = region(&part, 0);
    extruded(
        &mut part,
        vec![profile],
        blind(5.0),
        ProfileResult::Solid(ToolOperation::NewBody),
    )
    .expect("a block");
    let names = sketch_on(&mut part, BasePlane::Top, &polyline(&[(30.0, 0.0), (30.0, 10.0)]));
    let line = reference(&part, &names[2][0]);
    (part, line)
}

#[test]
fn a_surface_ends_at_every_length_an_extent_gives() {
    fn top_vertex(part: &Part) -> Reference {
        let state = part.current();
        let name = state
            .world()
            .vertices()
            .iter()
            .find(|(_, v)| near(v.point().z, 5.0))
            .and_then(|(_, v)| v.name().cloned())
            .expect("a vertex of the top of the block");
        Reference::new(state, name).expect("the vertex exists")
    }
    fn top_face(part: &Part) -> Reference {
        face_reference(part, part.features().len() - 2, Token::End)
    }
    type Extent = Box<dyn Fn(&Part) -> ExtrudeExtent>;
    let cases: Vec<(Extent, (f64, f64))> = vec![
        (Box::new(|_| blind(7.0)), (0.0, 7.0)),
        (Box::new(|_| ExtrudeExtent::Symmetric(6.0)), (-3.0, 3.0)),
        (
            Box::new(|_| ExtrudeExtent::TwoSides {
                first: EndCondition::Blind(2.0),
                second: EndCondition::Blind(1.0),
            }),
            (-1.0, 2.0),
        ),
        (
            Box::new(|part| ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Vertex(top_vertex(part))))),
            (0.0, 5.0),
        ),
        (
            Box::new(|part| {
                ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Face(PlaneChoice::On(top_face(part)))))
            }),
            (0.0, 5.0),
        ),
    ];
    for (extent, (low, high)) in cases {
        let (mut part, line) = block_and_line();
        let extent = extent(&part);
        let at = extruded(&mut part, vec![line], extent.clone(), ProfileResult::Surface).expect("a length");
        let state = part.state_after(at).expect("computed");
        let [sheet] = sheets(state)[..] else {
            panic!("one sheet beside the block, got {:?}", state.bodies());
        };
        let (lo, hi) = heights(state, sheet);
        assert!(near(lo, low) && near(hi, high), "{extent:?}: from {lo} to {hi}");
    }
    // Through all: beyond the far side of the block, whose height it takes its length from.
    let (mut part, line) = block_and_line();
    let through = ExtrudeExtent::OneSide(EndCondition::ThroughAll);
    let at = extruded(&mut part, vec![line], through, ProfileResult::Surface).expect("through all");
    let state = part.state_after(at).expect("computed");
    assert!(heights(state, sheets(state)[0]).1 > 5.0);
}

#[test]
fn an_end_that_would_cut_the_sheet_fails() {
    let trims = |result: Result<usize, FeatureError>| {
        matches!(result, Err(FeatureError::Parameter(ParameterError::EndTrimsSurface)))
    };
    let (mut part, line) = block_and_line();
    let next = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Next));
    assert!(trims(extruded(&mut part, vec![line], next, ProfileResult::Surface)));

    let (mut part, line) = block_and_line();
    let state = part.current();
    let block = Reference::new(state, state.world().body(state.bodies()[0]).name().clone()).expect("the block");
    let body = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Body(block)));
    assert!(trims(extruded(&mut part, vec![line], body, ProfileResult::Surface)));

    // A plane tilted against the sketch: the slanted side of a prism, seen from a line on Right below it.
    let mut part = new_part();
    let slanted = slanted_prism(&mut part);
    let names = sketch_on(&mut part, BasePlane::Front, &polyline(&[(1.0, 1.0), (3.0, 1.0)]));
    let line = reference(&part, &names[2][0]);
    let tilted = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Face(PlaneChoice::On(slanted))));
    let feature = ExtrudeFeature::new(
        part.new_feature_name(Token::Extrude),
        vec![line],
        tilted,
        true,
        ProfileResult::Surface,
    );
    let at = part.insert(Feature::Extrude(feature));
    let (failed, error) = failure(&mut part, at);
    assert_eq!(failed, at);
    assert!(trims(Err(error)));

    // A curved face: the wall of a cylinder beside the line.
    let mut part = new_part();
    sketch_on(&mut part, BasePlane::Top, &circle(0.0, 0.0, 5.0));
    let disc = region(&part, 0);
    let cylinder = extruded(
        &mut part,
        vec![disc],
        blind(10.0),
        ProfileResult::Solid(ToolOperation::NewBody),
    )
    .expect("a cylinder");
    let wall = face_reference(&part, cylinder, Token::Side);
    let names = sketch_on(&mut part, BasePlane::Front, &polyline(&[(-1.0, 2.0), (1.0, 2.0)]));
    let line = reference(&part, &names[2][0]);
    let curved = ExtrudeExtent::OneSide(EndCondition::up_to(EndObject::Face(PlaneChoice::On(wall))));
    assert!(trims(extruded(&mut part, vec![line], curved, ProfileResult::Surface)));
}

#[test]
fn the_profile_of_a_surface_lies_in_one_sketch_and_its_handle_at_the_middle_of_its_curves() {
    let mut part = new_part();
    let first = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (10.0, 0.0)]));
    let one = reference(&part, &first[2][0]);
    let second = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 4.0), (6.0, 4.0)]));
    let other = reference(&part, &second[2][0]);
    let feature = ExtrudeFeature::new(
        part.new_feature_name(Token::Extrude),
        vec![one.clone(), other.clone()],
        blind(3.0),
        false,
        ProfileResult::Surface,
    );
    assert_eq!(feature.references(), vec![&one, &other], "the profile as chosen");
    let at = part.insert(Feature::Extrude(feature));
    let (_, error) = failure(&mut part, at);
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::ProfileFromDifferentSketches(sketches)) if sketches.len() == 2),
        "{error:?}"
    );
    // With the curve of one sketch alone the length is dragged from the middle of the line.
    let mut alone = ExtrudeFeature::new(
        part.features()[at].name().clone(),
        vec![other.clone()],
        blind(3.0),
        false,
        ProfileResult::Surface,
    );
    alone.set_reference(0, one);
    part.replace(at, Feature::Extrude(alone));
    part.regenerate(at).expect("a surface of one line");
    let locations = locations_at(&part, at);
    assert_eq!(locations.len(), 1);
    assert_eq!(locations[0].parameter, FeatureParameter::Extent);
    assert!(locations[0].geometry.point(3.0).dist(Vec3::new(5.0, 0.0, 3.0)) < 1e-9);
}

#[test]
fn the_curves_of_a_spatial_sketch_in_a_plane_are_a_profile_of_a_surface_and_no_profile_of_a_solid() {
    // A line along z and one along x, the first along the normal the frame of the spatial sketch has. They lie in the
    // plane y = 0, and the L closed by its chord turns about +y: the sheet goes along +y.
    let mut part = new_part();
    let mut edits: Vec<SketchEdit> = [(0.0, 0.0, 0.0), (0.0, 0.0, 5.0), (4.0, 0.0, 5.0)]
        .iter()
        .map(|&(x, y, z)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, z),
        })
        .collect();
    for i in 0..2 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created(i + 1),
            }),
            construction: false,
        });
    }
    let name = part.new_feature_name(Token::SpatialSketch);
    let world = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (sketch, names) = pm_sketch::Sketch::new_spatial(name.clone(), world)
        .edit(&edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name.clone(), sketch)));
    part.regenerate(at).expect("the spatial sketch regenerates");
    let profile = vec![reference(&part, &names[3][0]), reference(&part, &names[4][0])];
    let mut solid = part.clone();
    let thin = ProfileResult::Thin {
        operation: ToolOperation::NewBody,
        wall: crate::ThinWall::Front(1.0),
    };
    let error = extruded(&mut solid, profile.clone(), blind(3.0), thin).expect_err("no profile");
    assert!(
        matches!(&error, FeatureError::Parameter(ParameterError::ProfileInSpace(sketch)) if *sketch == name),
        "{error:?}"
    );
    let at = extruded(&mut part, profile, blind(3.0), ProfileResult::Surface).expect("a sheet");
    let state = part.state_after(at).expect("computed");
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet");
    };
    assert!((area(state, sheet) - 9.0 * 3.0).abs() < 1e-8, "{}", area(state, sheet));
    let bounds = state
        .world()
        .body(sheet)
        .bounding_box(&pm_numerics::Transform::IDENTITY);
    assert!(
        bounds.min.y.abs() < 1e-9 && (bounds.max.y - 3.0).abs() < 1e-9,
        "{bounds:?}"
    );
}

/// Inserts a revolution of `profile` about `axis` by `extent` that builds `result` and regenerates it.
fn revolved(
    part: &mut Part,
    profile: Vec<Reference>,
    axis: Reference,
    extent: RevolveExtent,
    result: ProfileResult,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Revolve);
    let at = part.insert(Feature::Revolve(RevolveFeature::new(
        name, profile, axis, extent, false, result,
    )));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

#[test]
fn a_region_revolves_into_a_closed_sheet_and_a_line_on_the_axis_leaves_nothing() {
    let revolve = Name::numbered(None, Token::Revolve, 1);
    // Off the axis: the four side faces of the tube, a closed sheet.
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle_and_axis(5.0, 0.0, 10.0, 10.0));
    let lines: Vec<Name> = (4..8).map(|i| names[i][0].clone()).collect();
    let (profile, axis) = (region(&part, 0), reference(&part, &names[17][0]));
    let full = RevolveExtent::OneSide(TAU);
    let at = revolved(&mut part, vec![profile], axis, full, ProfileResult::Surface).expect("a tube");
    let state = part.state_after(at).expect("computed");
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet, got {:?}", state.bodies());
    };
    assert_eq!(faces_of(state, sheet), created_from(&revolve, Token::Side, &lines));
    let shell = state.world().body(sheet).outer_shell().expect("a shell");
    assert_eq!(shell.closedness(), Closedness::Closed);
    // The outer and the inner cylinder and the two rings: 2 π (15 + 5) · 10 + 2 π (15² − 5²).
    assert!((area(state, sheet) - TAU * (200.0 + 200.0)).abs() < 1e-6);

    // On the axis, a quarter turn: the left line sweeps nothing, the three others sweep a sheet open at both ends.
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle_and_axis(0.0, 0.0, 10.0, 10.0));
    let off_axis: Vec<Name> = (4..7).map(|i| names[i][0].clone()).collect();
    let (profile, axis) = (region(&part, 0), reference(&part, &names[17][0]));
    let quarter = RevolveExtent::OneSide(PI / 2.0);
    let at = revolved(&mut part, vec![profile], axis, quarter, ProfileResult::Surface).expect("a quarter of a can");
    let state = part.state_after(at).expect("computed");
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet, got {:?}", state.bodies());
    };
    assert_eq!(faces_of(state, sheet), created_from(&revolve, Token::Side, &off_axis));
    assert_eq!(
        edges_with_role(state, sheet, Token::StartEdge),
        created_from(&revolve, Token::StartEdge, &off_axis)
    );
    assert_eq!(
        edges_with_role(state, sheet, Token::EndEdge),
        created_from(&revolve, Token::EndEdge, &off_axis)
    );
    // A quarter of the floor, the wall and the lid: π 10² / 4 twice and 2 π 10 · 10 / 4.
    assert!((area(state, sheet) - (50.0 * PI + 50.0 * PI)).abs() < 1e-6);
}

#[test]
fn open_curves_revolve_into_a_sheet_between_the_circles_of_their_ends() {
    // The bottom, the right and the top line of the rectangle off the axis: a U open towards the axis.
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &rectangle_and_axis(5.0, 0.0, 10.0, 10.0));
    let u: Vec<Name> = (4..7).map(|i| names[i][0].clone()).collect();
    let ends = [names[0][0].clone(), names[3][0].clone()];
    let curves = u.iter().map(|name| reference(&part, name)).collect();
    let axis = reference(&part, &names[17][0]);
    let full = RevolveExtent::OneSide(TAU);
    let at = revolved(&mut part, curves, axis, full, ProfileResult::Surface).expect("a groove");
    let state = part.state_after(at).expect("computed");
    let revolve = Name::numbered(None, Token::Revolve, 1);
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet, got {:?}", state.bodies());
    };
    assert_eq!(faces_of(state, sheet), created_from(&revolve, Token::Side, &u));
    assert_eq!(
        edges_with_role(state, sheet, Token::SideEdge),
        created_from(&revolve, Token::SideEdge, &ends),
        "the circles of the two ends"
    );
    assert!(
        edges_with_role(state, sheet, Token::StartEdge).is_empty(),
        "a full turn has no ends"
    );
    let shell = state.world().body(sheet).outer_shell().expect("a shell");
    assert_eq!(shell.closedness(), Closedness::Open);
}

#[test]
fn a_chain_through_the_axis_between_two_curves_off_it_names_them() {
    // A V whose tip lies on the axis, the y axis of the sketch.
    let mut part = new_part();
    let mut edits = polyline(&[(5.0, 0.0), (0.0, 5.0), (5.0, 10.0)]);
    edits.push(SketchEdit::AddPoint {
        position: Vec3::new(0.0, 20.0, 0.0),
    });
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(1),
            end: created(5),
        }),
        construction: true,
    });
    let names = sketch_on(&mut part, BasePlane::Top, &edits);
    let v = [names[3][0].clone(), names[4][0].clone()];
    let curves = v.iter().map(|name| reference(&part, name)).collect();
    let axis = reference(&part, &names[6][0]);
    let error = revolved(
        &mut part,
        curves,
        axis,
        RevolveExtent::OneSide(TAU),
        ProfileResult::Surface,
    )
    .expect_err("the sheets would touch in the tip");
    let FeatureError::Operation(failure) = &error else {
        panic!("a failure of the revolution, got {error:?}");
    };
    assert!(
        matches!(failure.error, OperationError::Sweep(SweepError::TouchesAxis(..))),
        "{failure:?}"
    );
    let mut objects = failure.objects.clone();
    objects.sort();
    assert_eq!(objects, v.to_vec());
}

/// Inserts a sweep of `profile` along the entities `path` that builds `result`, twisted by `twist`, and regenerates
/// it.
pub(crate) fn swept(
    part: &mut Part,
    profile: Vec<Reference>,
    path: Vec<Reference>,
    twist: f64,
    result: ProfileResult,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Sweep);
    let at = part.insert(Feature::Sweep(SweepFeature::new(name, profile, path, twist, result)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A part with the square [−1, 1]² on Front and a path on Top from `path_edits`; the names of the edits of the square
/// and of the path.
fn square_and_path(path_edits: &[SketchEdit]) -> (Part, Vec<Vec<Name>>, Vec<Vec<Name>>) {
    let mut part = new_part();
    let square = sketch_on(&mut part, BasePlane::Front, &rectangle(-1.0, -1.0, 2.0, 2.0));
    let path = sketch_on(&mut part, BasePlane::Top, path_edits);
    (part, square, path)
}

#[test]
fn a_region_sweeps_into_the_side_faces_of_its_solid_per_segment_of_the_path() {
    let sides_of = |result: ProfileResult| {
        let (mut part, square, on_path) = square_and_path(&path(Vec3::ZERO, true));
        let profile = {
            let state = part.state_after(0).expect("computed");
            let name = state.sketches().next().expect("the square").regions[0].name.clone();
            Reference::new(state, name).expect("the region exists")
        };
        let along = [5, 6].map(|i| reference(&part, &on_path[i][0])).to_vec();
        let at = swept(&mut part, vec![profile], along, 0.0, result).expect("a sweep");
        let state = part.state_after(at).expect("computed");
        let body = *state.bodies().last().expect("a body");
        let sides: Vec<Name> = faces_of(state, body)
            .into_iter()
            .filter(|n| {
                !matches!(
                    n.body(),
                    NameBody::Created {
                        role: Token::Start | Token::End,
                        ..
                    }
                )
            })
            .collect();
        let kind = state.world().body(body).kind();
        let ends = (
            edges_with_role(state, body, Token::StartEdge),
            edges_with_role(state, body, Token::EndEdge),
        );
        let lines: Vec<Name> = (4..8).map(|i| square[i][0].clone()).collect();
        (kind, sides, ends, lines)
    };
    let (kind, sides, (start, end), lines) = sides_of(ProfileResult::Surface);
    let (solid_kind, solid_sides, ..) = sides_of(ProfileResult::Solid(ToolOperation::NewBody));
    assert_eq!((kind, solid_kind), (BodyKind::Sheet, BodyKind::Solid));
    assert_eq!(
        sides.len(),
        6,
        "two walls per segment of the path, the floor and the roof each one plane along both"
    );
    assert_eq!(sides, solid_sides, "named as the side faces of the solid");
    let sweep = Name::numbered(None, Token::Sweep, 1);
    assert_eq!(start, created_from(&sweep, Token::StartEdge, &lines));
    assert_eq!(end, created_from(&sweep, Token::EndEdge, &lines));
}

#[test]
fn an_open_curve_sweeps_a_band_whose_side_edges_carry_the_segment_of_the_path() {
    let mut part = new_part();
    // A line of length 2 across the plane of the path, through its start.
    let line = sketch_on(&mut part, BasePlane::Front, &polyline(&[(0.0, -1.0), (0.0, 1.0)]));
    let on_path = sketch_on(&mut part, BasePlane::Top, &path(Vec3::ZERO, true));
    let curve = reference(&part, &line[2][0]);
    let along: Vec<Name> = vec![on_path[5][0].clone(), on_path[6][0].clone()];
    let path_references = along.iter().map(|name| reference(&part, name)).collect();
    let at = swept(&mut part, vec![curve], path_references, 0.0, ProfileResult::Surface).expect("a band");
    let state = part.state_after(at).expect("computed");
    let [sheet] = sheets(state)[..] else {
        panic!("one sheet, got {:?}", state.bodies());
    };
    let sweep = Name::numbered(None, Token::Sweep, 1);
    let mut expected: Vec<Name> = [&line[0][0], &line[1][0]]
        .into_iter()
        .flat_map(|point| {
            along
                .iter()
                .map(|segment| Name::created(sweep.clone(), Token::SideEdge, vec![point.clone(), segment.clone()]))
        })
        .collect();
    expected.sort();
    assert_eq!(edges_with_role(state, sheet, Token::SideEdge), expected);
    assert_eq!(
        state.world().body(sheet).faces().count(),
        2,
        "a plane along the line, a cylinder along the arc"
    );
    // The band of width 2 along the line of 10 and a quarter of the circle of radius 5.
    assert!((area(state, sheet) - 2.0 * (10.0 + 2.5 * PI)).abs() < 1e-6);
}

#[test]
fn a_sheet_that_runs_through_itself_and_a_twist_that_does_not_close_fail() {
    let region_of_square = |part: &Part| {
        let state = part.state_after(0).expect("computed");
        let name = state.sketches().next().expect("the square").regions[0].name.clone();
        Reference::new(state, name).expect("the region exists")
    };
    let (mut part, _, on_path) = square_and_path(&path_into_itself());
    let profile = region_of_square(&part);
    let along = [5, 6].map(|i| reference(&part, &on_path[i][0])).to_vec();
    let crossing = swept(&mut part, vec![profile], along, 0.0, ProfileResult::Surface);
    assert!(
        matches!(
            &crossing,
            Err(FeatureError::Operation(failure))
                if failure.error == OperationError::Sweep(SweepError::MeetsItself(0, 1))
                    && failure.objects == [5, 6].map(|i| on_path[i][0].clone())
        ),
        "a solid would be the union of its pieces, which sheets cannot be: {crossing:?}"
    );

    let (mut part, _, on_path) = square_and_path(&circle_through_square(10.0));
    let profile = region_of_square(&part);
    let around = vec![reference(&part, &on_path[1][0])];
    let error = swept(&mut part, vec![profile], around, 1.0, ProfileResult::Surface).expect_err("no whole turn");
    assert!(
        matches!(
            &error,
            FeatureError::Operation(failure) if failure.error == OperationError::Sweep(SweepError::TwistDoesNotClose)
        ),
        "{error:?}"
    );
}

/// Adds a spatial sketch of the lines through `corners` in order, closed back to the first for `closed`; its name and
/// those of the lines.
fn spatial_lines(part: &mut Part, corners: &[Vec3], closed: bool) -> (Name, Vec<Name>) {
    let n = corners.len();
    let mut edits: Vec<SketchEdit> = corners
        .iter()
        .map(|&position| SketchEdit::AddPoint { position })
        .collect();
    let lines = if closed { n } else { n - 1 };
    for i in 0..lines {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created((i + 1) % n),
            }),
            construction: false,
        });
    }
    let name = part.new_feature_name(Token::SpatialSketch);
    let world = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (sketch, names) = pm_sketch::Sketch::new_spatial(name.clone(), world)
        .edit(&edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name.clone(), sketch)));
    part.regenerate(at).expect("the spatial sketch regenerates");
    (name, (n..n + lines).map(|i| names[i][0].clone()).collect())
}

/// Inserts a sweep of the curves `profile` into sheets along `path` and regenerates it; its index or the error.
fn swept_curves(part: &mut Part, profile: Vec<Reference>, path: Vec<Reference>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Sweep);
    let feature = SweepFeature::new(name, profile, path, 0.0, ProfileResult::Surface);
    let at = part.insert(Feature::Sweep(feature));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// A part with a straight path of length 10 along y, from the origin on Top; and the name of its line.
fn path_along_y() -> (Part, Name) {
    let mut part = new_part();
    let names = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (0.0, 10.0)]));
    (part, names[2][0].clone())
}

#[test]
fn curves_of_a_spatial_sketch_on_a_line_or_in_a_plane_sweep_into_sheets() {
    // Along y by 10, each chain sweeps its length across y times 10.
    let x = Vec3::new(3.0, 0.0, 0.0);
    let up = Vec3::new(0.0, 0.0, 4.0);
    let cases = [
        // One straight line, oblique to the path: its part across the path counts.
        (vec![Vec3::ZERO, Vec3::new(3.0, 3.0, 0.0)], false, 3.0 * 10.0),
        // A chain in a plane, open and closed.
        (vec![Vec3::ZERO, x, x + up], false, 7.0 * 10.0),
        (vec![Vec3::ZERO, x, x + up], true, 12.0 * 10.0),
    ];
    for (corners, closed, expected) in cases {
        let (mut part, line) = path_along_y();
        let (_, lines) = spatial_lines(&mut part, &corners, closed);
        let profile = lines.iter().map(|name| reference(&part, name)).collect();
        let path = vec![reference(&part, &line)];
        let at = swept_curves(&mut part, profile, path).expect("a sheet");
        let state = part.state_after(at).expect("computed");
        let [sheet] = sheets(state)[..] else {
            panic!("one sheet: {corners:?}");
        };
        let got = area(state, sheet);
        assert!(
            (got - expected).abs() < 1e-8,
            "{corners:?}: {got} instead of {expected}"
        );
        assert_eq!(state.world().body(sheet).faces().count(), lines.len());
    }
}

#[test]
fn a_straight_profile_without_a_plane_that_runs_along_the_path_is_refused() {
    let (mut part, line) = path_along_y();
    let (_, lines) = spatial_lines(&mut part, &[Vec3::ZERO, Vec3::new(0.0, 4.0, 0.0)], false);
    let profile = vec![reference(&part, &lines[0])];
    let path = vec![reference(&part, &line)];
    assert!(matches!(
        swept_curves(&mut part, profile, path).expect_err("nothing across the path"),
        FeatureError::Parameter(ParameterError::ProfileAlongPath)
    ));
}

#[test]
fn an_arc_of_a_spatial_sketch_sweeps_into_a_sheet() {
    // A half circle of radius 3 in the xz plane, across the path along y of length 10.
    let (mut part, line) = path_along_y();
    let mut edits: Vec<SketchEdit> = [(0.0, 0.0), (3.0, 0.0), (0.0, 3.0), (-3.0, 0.0)]
        .map(|(x, z)| SketchEdit::AddPoint {
            position: Vec3::new(x, 0.0, z),
        })
        .to_vec();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::Arc(pm_sketch::ArcEntity {
            center: created(0),
            start: created(1),
            mid: created(2),
            end: created(3),
        }),
        construction: false,
    });
    let name = part.new_feature_name(Token::SpatialSketch);
    let world = pm_geometry::Frame::new(Vec3::ZERO, Vec3::Z, Vec3::X).expect("the axes of the world");
    let (sketch, names) = pm_sketch::Sketch::new_spatial(name.clone(), world)
        .edit(&edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::spatial(name, sketch)));
    part.regenerate(at).expect("the spatial sketch regenerates");
    let profile = vec![reference(&part, &names[4][0])];
    let path = vec![reference(&part, &line)];
    let at = swept_curves(&mut part, profile, path).expect("a sheet");
    let state = part.state_after(at).expect("computed");
    let got = area(state, sheets(state)[0]);
    assert!((got - 3.0 * PI * 10.0).abs() < 1e-8, "{got}");
}

#[test]
fn a_profile_in_no_plane_is_refused() {
    let (mut part, line) = path_along_y();
    let x = Vec3::new(3.0, 0.0, 0.0);
    let up = Vec3::new(0.0, 0.0, 4.0);
    let (_, lines) = spatial_lines(
        &mut part,
        &[Vec3::ZERO, x, x + up, x + up + Vec3::new(0.0, 2.0, 0.0)],
        false,
    );
    let profile = lines.iter().map(|name| reference(&part, name)).collect();
    let path = vec![reference(&part, &line)];
    assert!(matches!(
        swept_curves(&mut part, profile, path).expect_err("no plane"),
        FeatureError::Parameter(ParameterError::ProfileInNoPlane)
    ));
}

#[test]
fn a_sweep_follows_the_start_edge_of_a_sheet_and_preserves_the_sheet() {
    let mut part = new_part();
    let line = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (0.0, 10.0)]));
    let source = reference(&part, &line[2][0]);
    let at = extruded(&mut part, vec![source], blind(2.0), ProfileResult::Surface).expect("a sheet");
    let state = part.state_after(at).expect("computed");
    let wall = sheets(state)[0];
    let edge = reference(&part, &edges_with_role(state, wall, Token::StartEdge)[0]);
    sketch_on(&mut part, BasePlane::Front, &rectangle(-1.0, -1.0, 2.0, 2.0));
    let profile = region(&part, 0);
    let result = ProfileResult::Solid(ToolOperation::NewBody);
    swept(&mut part, vec![profile], vec![edge], 0.0, result).expect("the square follows the Edge");
    let state = part.current();
    assert_eq!(sheets(state), [wall]);
    let solid = state.world().body(state.bodies()[1]);
    let volume = solid.mass_properties(1e-9).expect("a prism").volume;
    assert!(near(volume, 40.0), "{volume}");
}

#[test]
fn edges_of_a_body_sweep_into_sheets_and_stay() {
    // A sheet extruded from an L on Front; its two edges at the start, swept along y.
    let mut part = new_part();
    let names = sketch_on(
        &mut part,
        BasePlane::Front,
        &polyline(&[(1.0, 1.0), (4.0, 1.0), (4.0, 5.0)]),
    );
    let curves = vec![reference(&part, &names[3][0]), reference(&part, &names[4][0])];
    let at = extruded(&mut part, curves, blind(2.0), ProfileResult::Surface).expect("a sheet");
    let state = part.state_after(at).expect("computed");
    let wall = sheets(state)[0];
    let edges = edges_with_role(state, wall, Token::StartEdge);
    // The side edge at the corner of the L: the one at the vertex its two start edges share.
    let vertices_of = |name: &Name| {
        let edge = state.world().body(wall).edges().find(|e| e.name() == Some(name));
        let vertices: Vec<_> = edge.expect("an edge of the wall").vertices().map(|v| v.id()).collect();
        vertices
    };
    let shared = vertices_of(&edges[0])
        .into_iter()
        .find(|v| vertices_of(&edges[1]).contains(v))
        .expect("the L has a corner");
    let corner = state
        .world()
        .body(wall)
        .edges()
        .find(|e| e.vertices().any(|v| v.id() == shared) && !edges.iter().any(|name| e.name() == Some(name)))
        .and_then(|e| e.name().cloned())
        .expect("a side edge starts at the corner");
    let line = sketch_on(&mut part, BasePlane::Top, &polyline(&[(0.0, 0.0), (0.0, 10.0)]))[2][0].clone();

    let profile: Vec<Reference> = edges.iter().map(|name| reference(&part, name)).collect();
    let path = vec![reference(&part, &line)];
    let at = swept_curves(&mut part, profile.clone(), path.clone()).expect("a sheet of the edges");
    let state = part.state_after(at).expect("computed");
    let [first, second] = sheets(state)[..] else {
        panic!("the wall and the sweep: {:?}", state.bodies());
    };
    assert!((area(state, first) - 14.0).abs() < 1e-8, "the wall is as it was");
    assert!((area(state, second) - 70.0).abs() < 1e-8, "{}", area(state, second));
    let locations = locations_at(&part, at);
    assert_eq!(locations.len(), 1, "the twist has its mark at the end of the path");

    // Edges beside curves of a sketch are no profile, and three edges at a vertex no chain.
    let mut mixed = profile.clone();
    mixed.push(reference(&part, &line));
    let branch: Vec<Reference> = edges
        .iter()
        .chain([&corner])
        .map(|name| reference(&part, name))
        .collect();
    assert!(matches!(
        swept_curves(&mut part, mixed, path.clone()).expect_err("two kinds"),
        FeatureError::Parameter(ParameterError::ProfileOfSketchAndEdges)
    ));
    part.remove(part.features().len() - 1);
    assert!(matches!(
        swept_curves(&mut part, branch, path).expect_err("a branch"),
        FeatureError::Parameter(ParameterError::ProfileBranches(_))
    ));
}
