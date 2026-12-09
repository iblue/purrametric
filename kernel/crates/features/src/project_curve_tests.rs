//! Tests of Project Curve: the curve it puts into the state for lines of a sketch over a block, the Faces and the
//! senses it takes, its failures, the names of its pieces and points, and its curve as the input of the features that
//! take curves and points.

use pm_geometry::JointKind;
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::Vec3;
use pm_sketch::{EntityGeometry, LineEntity, Sketch, SketchEdit};

use crate::prelude::*;
use crate::tests::{Block, block, created, face_reference};
use crate::{
    BasePlane, CurveFailure, CurveReport, FaceScope, Feature, FeatureError, Located, ParameterError, Part, PlaneChoice,
    PlaneDefinition, PlaneFeature, PointChoice, ProjectCurveFeature, ProjectionSense, SketchFeature,
};

/// The sketch on Top of the polyline through `points`, inserted into `part` and regenerated: references to its lines in
/// order.
fn polyline_sketch(part: &mut Part, points: &[(f64, f64)]) -> Vec<Reference> {
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    for i in 0..points.len() - 1 {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(i),
                end: created(i + 1),
            }),
            construction: false,
        });
    }
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&edits)
        .expect("the sketch solves");
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    let at = part.insert(Feature::Sketch(feature));
    part.regenerate(at).expect("the sketch regenerates");
    let state = part.state_after(at).expect("computed");
    (points.len()..edits.len())
        .map(|e| Reference::new(state, names[e][0].clone()).expect("the line exists"))
        .collect()
}

/// The block (20 × 10, from z = 0 to 5) and a polyline through `points` on Top beneath it.
fn block_with(points: &[(f64, f64)]) -> (Part, Vec<Reference>) {
    let Block { mut part, .. } = block();
    let lines = polyline_sketch(&mut part, points);
    (part, lines)
}

/// The reference to the top of the block, the end of its extrusion.
fn top(part: &Part) -> Reference {
    face_reference(part, 1, Token::End)
}

/// Inserts the projection of `source` onto `faces` in `sense` along the normal of Top and regenerates it: its index, or
/// the failure of its feature (which is then removed).
fn projected(
    part: &mut Part,
    source: Vec<Reference>,
    faces: FaceScope,
    sense: ProjectionSense,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::ProjectCurve);
    let feature = ProjectCurveFeature::new(name, source, None, faces, sense);
    let at = part.insert(Feature::ProjectCurve(feature));
    if let Err(failure) = part.regenerate(at) {
        part.remove(at);
        return Err(failure.error);
    }
    Ok(at)
}

/// The curve of the projection at `at`: its report, its piece names and its point names with their places.
fn curve_of(part: &Part, at: usize) -> (CurveReport, Vec<Name>, Vec<(Name, Vec3)>) {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Curve(c)) = state.locate(part.features()[at].name()) else {
        panic!("the curve is in the state");
    };
    let entry = state.curve_at(c);
    let points = (0..entry.point_names().len())
        .map(|k| (entry.point_names()[k].clone(), entry.point(k)))
        .collect();
    (CurveReport::of(entry), entry.piece_names().to_vec(), points)
}

#[test]
fn a_line_over_the_top_projects_onto_it_as_the_same_line() {
    let (mut part, lines) = block_with(&[(2.0, 5.0), (18.0, 5.0)]);
    let top = top(&part);
    let at = projected(&mut part, lines, FaceScope::Chosen(vec![top]), ProjectionSense::Both).expect("a curve");
    let (report, pieces, points) = curve_of(&part, at);
    assert_eq!((report.pieces, report.corners, report.closed), (1, 0, false));
    assert!((report.length.expect("a length") - 16.0).abs() < 1e-9);
    // One piece is named as the curve; its points are its start and its end.
    let name = part.features()[at].name().clone();
    assert_eq!(pieces, vec![name.clone()]);
    assert_eq!(points[0].0, Name::created(name.clone(), Token::Start, vec![]));
    assert_eq!(points[1].0, Name::created(name, Token::End, vec![]));
    assert!(points[0].1.dist(Vec3::new(2.0, 5.0, 5.0)) < 1e-9 && points[1].1.dist(Vec3::new(18.0, 5.0, 5.0)) < 1e-9);
}

#[test]
fn every_face_both_ways_meets_the_top_and_the_bottom_apart() {
    let (mut part, lines) = block_with(&[(2.0, 5.0), (18.0, 5.0)]);
    let result = projected(&mut part, lines, FaceScope::Every, ProjectionSense::Both);
    assert!(
        matches!(
            result,
            Err(FeatureError::Curve(CurveFailure::ProjectionSeveral { count: 2, .. }))
        ),
        "{result:?}"
    );
}

#[test]
fn against_the_normal_every_face_lies_behind_and_the_projection_misses() {
    // The block stands on Top, along its normal: against it there is nothing.
    let (mut part, lines) = block_with(&[(2.0, 5.0), (18.0, 5.0)]);
    let result = projected(&mut part, lines, FaceScope::Every, ProjectionSense::Against);
    assert!(
        matches!(result, Err(FeatureError::Curve(CurveFailure::ProjectionMisses))),
        "{result:?}"
    );
}

#[test]
fn a_line_beside_the_block_misses() {
    let (mut part, lines) = block_with(&[(2.0, 15.0), (18.0, 15.0)]);
    let result = projected(&mut part, lines, FaceScope::Every, ProjectionSense::Both);
    assert!(
        matches!(result, Err(FeatureError::Curve(CurveFailure::ProjectionMisses))),
        "{result:?}"
    );
}

#[test]
fn a_line_across_the_block_onto_every_face_is_a_closed_curve_of_four_corners() {
    let (mut part, lines) = block_with(&[(-5.0, 5.0), (25.0, 5.0)]);
    let at = projected(&mut part, lines, FaceScope::Every, ProjectionSense::Both).expect("a curve");
    let (report, pieces, points) = curve_of(&part, at);
    assert_eq!((report.pieces, report.corners, report.closed), (4, 4, true));
    assert!((report.length.expect("a length") - 50.0).abs() < 1e-9);
    // It starts at the first joint in (s, h), at the bottom over the start of the line, and runs along the bottom.
    assert!(points[0].1.dist(Vec3::new(0.0, 5.0, 0.0)) < 1e-9, "{:?}", points[0].1);
    assert!(points[1].1.dist(Vec3::new(20.0, 5.0, 0.0)) < 1e-9, "{:?}", points[1].1);
    // Four pieces, four joints, every name its own.
    let mut names: Vec<&Name> = pieces.iter().chain(points.iter().map(|(n, _)| n)).collect();
    names.sort();
    names.dedup();
    assert_eq!(names.len(), 8);
    let state = part.state_after(at).expect("computed");
    let Some(Located::Curve(c)) = state.locate(part.features()[at].name()) else {
        panic!("the curve is in the state");
    };
    assert!((0..4).all(|k| state.curve_at(c).joint(k) == Some(JointKind::Corner)));
}

#[test]
fn the_names_of_pieces_and_points_stay_while_the_line_moves_within_the_faces() {
    let names = |y: f64| {
        let (mut part, lines) = block_with(&[(-5.0, y), (25.0, y)]);
        let at = projected(&mut part, lines, FaceScope::Every, ProjectionSense::Both).expect("a curve");
        let (_, pieces, points) = curve_of(&part, at);
        (pieces, points.into_iter().map(|(n, _)| n).collect::<Vec<Name>>())
    };
    assert_eq!(names(5.0), names(6.0));
}

#[test]
fn a_projection_consumes_the_sketch_of_its_source_and_is_hidden_alone() {
    let (mut part, lines) = block_with(&[(2.0, 5.0), (18.0, 5.0)]);
    let sketch = lines[0].name().owning_feature().expect("a line of a sketch");
    let top = top(&part);
    let at = projected(&mut part, lines, FaceScope::Chosen(vec![top]), ProjectionSense::Both).expect("a curve");
    let feature = &part.features()[at];
    assert_eq!(feature.consumes(), vec![sketch]);
    assert!(feature.is_hideable());
    let mut hidden = feature.clone();
    hidden.set_hidden(true);
    assert!(hidden.is_hidden() && !feature.is_hidden());
    assert_eq!(feature.kind(), Token::ProjectCurve);
}

/// The plane normal to the curve of the projection at `at` through its point `point`, inserted and regenerated.
fn normal_plane(part: &mut Part, at: usize, point: &Name) -> Result<pm_geometry::Frame, FeatureError> {
    let state = part.state_after(at).expect("computed");
    let curve = Reference::new(state, part.features()[at].name().clone()).expect("the curve exists");
    let point = Reference::new(state, point.clone()).expect("the point exists");
    assert_eq!(
        (curve.kind(), point.kind()),
        (EntityKind::Curve, EntityKind::CurvePoint)
    );
    let name = part.new_feature_name(Token::Plane);
    let definition = PlaneDefinition::NormalToCurve {
        curve,
        point: PointChoice::On(point),
    };
    let plane = part.insert(Feature::Plane(PlaneFeature::new(name, definition, false)));
    if let Err(failure) = part.regenerate(plane) {
        part.remove(plane);
        return Err(failure.error);
    }
    let state = part.state_after(plane).expect("computed");
    Ok(state.plane(part.features()[plane].name()).expect("the plane").frame)
}

#[test]
fn a_plane_normal_to_the_curve_at_its_start_lies_across_its_first_piece() {
    let (mut part, lines) = block_with(&[(2.0, 5.0), (18.0, 5.0)]);
    let top = top(&part);
    let at = projected(&mut part, lines, FaceScope::Chosen(vec![top]), ProjectionSense::Both).expect("a curve");
    let (_, _, points) = curve_of(&part, at);
    let frame = normal_plane(&mut part, at, &points[0].0).expect("a plane");
    assert!((Vec3::new(2.0, 5.0, 5.0) - frame.origin()).dot(frame.z()).abs() < 1e-9);
    assert!(frame.z().cross(Vec3::X).length() < 1e-9, "{:?}", frame.z());
}

#[test]
fn a_plane_normal_to_the_curve_at_a_corner_is_undetermined() {
    let (mut part, lines) = block_with(&[(-5.0, 5.0), (25.0, 5.0)]);
    let at = projected(&mut part, lines, FaceScope::Every, ProjectionSense::Both).expect("a curve");
    let (_, _, points) = curve_of(&part, at);
    let result = normal_plane(&mut part, at, &points[1].0);
    assert!(
        matches!(result, Err(FeatureError::Parameter(ParameterError::PlaneUndetermined))),
        "{result:?}"
    );
}

#[test]
fn a_projection_of_a_polyline_over_the_top_keeps_its_corner_and_names_it_by_its_pieces() {
    let (mut part, lines) = block_with(&[(2.0, 2.0), (10.0, 8.0), (18.0, 2.0)]);
    let top = top(&part);
    let at = projected(&mut part, lines, FaceScope::Chosen(vec![top]), ProjectionSense::Both).expect("a curve");
    let (report, pieces, points) = curve_of(&part, at);
    assert_eq!((report.pieces, report.corners, report.closed), (2, 1, false));
    assert!(points[1].1.dist(Vec3::new(10.0, 8.0, 5.0)) < 1e-9);
    assert_eq!(points[1].0, Name::vertex(pieces.clone()));
    assert!(matches!(pieces[0].body(), NameBody::Linked { .. }), "{:?}", pieces[0]);
}
