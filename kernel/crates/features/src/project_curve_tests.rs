//! Tests of Project Curve: the curve it puts into the state for lines of a sketch over a block, the Faces and the
//! senses it takes, its failures, the names of its pieces and points, and its curve as the input of the features that
//! take curves and points.

use pm_geometric_algorithms::Rebuild;
use pm_geometry::{CubicEnds, Curve, JointKind, Surface};
use pm_naming::{EntityKind, Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};
use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, LineEntity, Sketch, SketchEdit};

use crate::prelude::*;
use crate::split_line_tests::{ring_edits, split_line};
use crate::surface_sketch_tests::{cylinder, line_edits, middle_of, surface_sketch};
use crate::tests::{Block, block, created, extrude_with, face_reference, sketch_on};
use crate::{
    BasePlane, CurveEntry, CurveFailure, CurveFit, CurveReport, EndCondition, ExtrudeExtent, FaceScope, Feature,
    FeatureError, Located, ParameterError, Part, PlaneChoice, PlaneDefinition, PlaneFeature, PointChoice,
    ProjectCurveFeature, ProjectionSense, SketchFeature,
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
pub(crate) fn projected(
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
pub(crate) fn curve_of(part: &Part, at: usize) -> (CurveReport, Vec<Name>, Vec<(Name, Vec3)>) {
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
fn every_face_both_ways_meets_the_bottom_the_line_lies_on_and_not_the_top_behind_it() {
    let (mut part, lines) = block_with(&[(2.0, 5.0), (18.0, 5.0)]);
    let at = projected(&mut part, lines, FaceScope::Every, ProjectionSense::Both).expect("a curve");
    let (report, _, points) = curve_of(&part, at);
    assert_eq!((report.pieces, report.corners, report.closed), (1, 0, false));
    assert!(points[0].1.dist(Vec3::new(2.0, 5.0, 0.0)) < 1e-9 && points[1].1.dist(Vec3::new(18.0, 5.0, 0.0)) < 1e-9);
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

/// A rebuild of a projection of degree 3 within `tolerance`.
fn rebuild_within(tolerance: f64) -> Rebuild {
    ProjectCurveFeature::rebuild_within(3, tolerance)
}

/// Inserts the projection of `source` onto `faces` along the normal of Top, both ways, rebuilt by `rebuild`, and
/// regenerates it: its index, or the failure of its feature (which is then removed).
fn projected_rebuilt(
    part: &mut Part,
    source: Vec<Reference>,
    faces: FaceScope,
    rebuild: Rebuild,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::ProjectCurve);
    let feature =
        ProjectCurveFeature::new(name, source, None, faces, ProjectionSense::Both).with_rebuild(Some(rebuild));
    let at = part.insert(Feature::ProjectCurve(feature));
    if let Err(failure) = part.regenerate(at) {
        part.remove(at);
        return Err(failure.error);
    }
    Ok(at)
}

/// The curve of the projection at `at`.
fn entry_of(part: &Part, at: usize) -> &CurveEntry {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Curve(c)) = state.locate(part.features()[at].name()) else {
        panic!("the curve is in the state");
    };
    state.curve_at(c)
}

#[test]
fn rebuilt_a_polyline_over_the_top_stays_its_two_lines_with_the_corner_between_them() {
    let polyline = || {
        let (part, lines) = block_with(&[(2.0, 2.0), (10.0, 8.0), (18.0, 2.0)]);
        let top = FaceScope::Chosen(vec![top(&part)]);
        (part, lines, top)
    };
    let (mut part, lines, top) = polyline();
    let exact = projected(&mut part, lines, top, ProjectionSense::Both).expect("a curve");
    let exact_names = entry_of(&part, exact).piece_names().to_vec();
    let (mut part, lines, top) = polyline();
    let at = projected_rebuilt(&mut part, lines, top, rebuild_within(0.001)).expect("a curve");
    let entry = entry_of(&part, at);
    assert!(entry.chain().pieces().iter().all(|p| matches!(p.curve, Curve::Line(_))));
    assert_eq!(entry.joint(1), Some(JointKind::Corner));
    assert_eq!(
        entry.fit(),
        Some(CurveFit {
            count: 0,
            deviation: 0.0
        })
    );
    // A run of one piece that stays is named and lies on its Face as it did exact.
    assert_eq!(entry.piece_names(), exact_names.as_slice());
    assert!(entry.on(0).is_some() && entry.on(1).is_some());
    let report = CurveReport::of(entry);
    assert_eq!(
        (report.pieces, report.corners, report.fit.map(|f| f.count)),
        (2, 1, Some(0))
    );
}

#[test]
fn rebuilt_the_four_lines_round_the_block_stay_four_lines_from_its_first_corner() {
    let (mut part, lines) = block_with(&[(-5.0, 5.0), (25.0, 5.0)]);
    let at = projected_rebuilt(&mut part, lines, FaceScope::Every, rebuild_within(0.001)).expect("a curve");
    let entry = entry_of(&part, at);
    assert_eq!(entry.chain().pieces().len(), 4);
    assert!(entry.chain().is_closed());
    assert!(
        entry.point(0).dist(Vec3::new(0.0, 5.0, 0.0)) < 1e-9,
        "{:?}",
        entry.point(0)
    );
    assert!((0..4).all(|k| entry.joint(k) == Some(JointKind::Corner)));
}

#[test]
fn rebuilt_a_spline_over_the_top_is_one_b_spline_in_space_within_the_tolerance() {
    let mut part = crate::tests::block().part;
    let edits = vec![
        SketchEdit::AddPoint {
            position: Vec3::new(2.0, 2.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(8.0, 8.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(14.0, 3.0, 0.0),
        },
        SketchEdit::AddPoint {
            position: Vec3::new(18.0, 7.0, 0.0),
        },
        SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: (0..4).map(created).collect(),
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            }),
            construction: false,
        },
    ];
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&edits)
        .expect("the sketch solves");
    let sketch_at = part.insert(Feature::Sketch(SketchFeature::new(
        name,
        PlaneChoice::Base(BasePlane::Top),
        false,
        sketch,
    )));
    part.regenerate(sketch_at).expect("the sketch regenerates");
    let state = part.state_after(sketch_at).expect("computed");
    let spline = Reference::new(state, names[4][0].clone()).expect("the spline exists");
    let top = top(&part);
    let tolerance = 0.001;
    let at = projected_rebuilt(
        &mut part,
        vec![spline],
        FaceScope::Chosen(vec![top]),
        rebuild_within(tolerance),
    )
    .expect("a curve");
    let entry = entry_of(&part, at);
    assert_eq!(entry.chain().pieces().len(), 1);
    assert!(matches!(entry.chain().pieces()[0].curve, Curve::Nurbs(_)));
    assert!(entry.on(0).is_none(), "a rebuilt run is a curve in space");
    let fit = entry.fit().expect("rebuilt");
    assert!(
        fit.count >= 4 && fit.deviation <= tolerance + LINEAR_RESOLUTION,
        "{fit:?}"
    );
    assert!(part.warnings(at).is_empty());
    // Held at its ends: the ends of the spline on the top.
    assert!(entry.point(0).dist(Vec3::new(2.0, 2.0, 5.0)) < 1e-9);
    assert!(entry.point(1).dist(Vec3::new(18.0, 7.0, 5.0)) < 1e-9);
}

#[test]
fn a_rebuild_of_a_projection_out_of_range_fails_before_the_projection() {
    let (mut part, lines) = block_with(&[(2.0, 5.0), (18.0, 5.0)]);
    let top = top(&part);
    let flat = Rebuild {
        degree: 1,
        ..rebuild_within(0.001)
    };
    let result = projected_rebuilt(&mut part, lines, FaceScope::Chosen(vec![top]), flat);
    assert!(
        matches!(
            result,
            Err(FeatureError::Curve(CurveFailure::DegreeOutOfRange { degree: 1, .. }))
        ),
        "{result:?}"
    );
}

#[test]
fn pieces_on_one_line_or_one_circle_are_that_curve_over_the_run_and_others_are_not() {
    use pm_geometry::{ChainPiece, Circle, CurveChain, Frame, Line};
    let entry = |pieces: Vec<ChainPiece>, closed: bool| {
        let n = pieces.len();
        let name = Name::numbered(None, Token::ProjectCurve, 1);
        let names = (0..n)
            .map(|k| Name::numbered(Some(name.clone()), Token::ProjectCurve, k as u32 + 1))
            .collect();
        let points = if closed { n } else { n + 1 };
        CurveEntry::new(
            name,
            CurveChain::new(pieces, closed),
            names,
            vec![LINEAR_RESOLUTION; points],
            vec![None; n],
        )
        .expect("no joint turns back")
    };
    // Two pieces of the x axis on lines from other origins: one line from 0 to 10.
    let first = ChainPiece::new(Curve::Line(Line::new(Vec3::ZERO, Vec3::X)), 0.0, 5.0, false);
    let second = ChainPiece::new(
        Curve::Line(Line::new(Vec3::new(3.0, 0.0, 0.0), Vec3::X)),
        2.0,
        7.0,
        false,
    );
    let line = crate::project_curve::one_curve(&entry(vec![first.clone(), second], false), &[0, 1]).expect("one line");
    assert!(line.end().dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-12 && line.start() == Vec3::ZERO);
    // Two halves of a circle, the second on the circle from the opposite point: once round from the start.
    let from = |x: Vec3| Frame::new(Vec3::ZERO, Vec3::Z, x).expect("not parallel");
    let halves = vec![
        ChainPiece::new(
            Curve::Circle(Circle::new(from(Vec3::X), 2.0)),
            0.0,
            std::f64::consts::PI,
            false,
        ),
        ChainPiece::new(
            Curve::Circle(Circle::new(from(-Vec3::X), 2.0)),
            0.0,
            std::f64::consts::PI,
            false,
        ),
    ];
    let circle = crate::project_curve::one_curve(&entry(halves, true), &[0, 1]).expect("one circle");
    assert!((circle.t1 - circle.t0 - std::f64::consts::TAU).abs() < 1e-12);
    // A line and the next piece on another line are not one.
    let bent = ChainPiece::new(
        Curve::Line(Line::new(Vec3::new(5.0, 0.0, 0.0), Vec3::Y)),
        0.0,
        1.0,
        false,
    );
    assert!(crate::project_curve::one_curve(&entry(vec![first, bent], false), &[0, 1]).is_none());
}

/// The prism of the closed profile on Front through `profile`, a line from each point to the next and from the last
/// back to the first, extruded 10 along the normal of Front (to y = −10), with the polyline on Top through `source`:
/// the part and the lines.
pub(crate) fn prism(profile: &[(f64, f64)], source: &[(f64, f64)]) -> (Part, Vec<Reference>) {
    let mut part = crate::planar_tests::new_part();
    let n = profile.len();
    let mut edits: Vec<SketchEdit> = profile
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.extend((0..n).map(|i| SketchEdit::AddEntity {
        geometry: EntityGeometry::Line(LineEntity {
            start: created(i),
            end: created((i + 1) % n),
        }),
        construction: false,
    }));
    let sketch = sketch_on(&mut part, PlaneChoice::Base(BasePlane::Front), &edits);
    extrude_with(
        &mut part,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
    )
    .expect("the prism extrudes");
    let lines = polyline_sketch(&mut part, source);
    (part, lines)
}

/// The block with its top split in two by a Split Line across its middle, with the polyline on Top through `source`:
/// the part and the lines.
fn split_block(source: &[(f64, f64)]) -> (Part, Vec<Reference>) {
    let Block { mut part, .. } = block();
    let top = top(&part);
    let origin = middle_of(&part, 1, &top, 0);
    // Across the middle of the top, longer than the top whichever way the flat lies.
    let across = line_edits(Vec2::new(0.0, -12.0), Vec2::new(0.0, 12.0));
    let (sketch, _) = surface_sketch(&mut part, vec![top], origin, &across).expect("flat");
    split_line(&mut part, sketch).expect("splits");
    let lines = polyline_sketch(&mut part, source);
    (part, lines)
}

/// The cylinder of the Surface Sketch tests with its mantle split by a ring around it into two bands, with the spline
/// on Front through `source`: the part and the spline.
fn banded_cylinder(source: &[(f64, f64)]) -> (Part, Vec<Reference>) {
    let (mut part, at) = cylinder();
    let mantle = face_reference(&part, at, Token::Side);
    let origin = middle_of(&part, at, &mantle, 0);
    let ring = ring_edits(&part, at, &mantle, &origin);
    let (sketch, _) = surface_sketch(&mut part, vec![mantle], origin, &ring).expect("flat");
    split_line(&mut part, sketch).expect("splits");
    let spline = source_spline(&mut part, BasePlane::Front, source);
    (part, spline)
}

/// The sketch on `plane` of one spline with natural ends through `points`, inserted into `part` and regenerated: a
/// reference to the spline.
pub(crate) fn source_spline(part: &mut Part, plane: BasePlane, points: &[(f64, f64)]) -> Vec<Reference> {
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    edits.push(SketchEdit::AddEntity {
        geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: (0..points.len()).map(created).collect(),
            ends: CubicEnds::Open([None, None]),
            nodes: None,
        }),
        construction: false,
    });
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), plane.frame(false))
        .edit(&edits)
        .expect("the sketch solves");
    let at = part.insert(Feature::Sketch(SketchFeature::new(
        name,
        PlaneChoice::Base(plane),
        false,
        sketch,
    )));
    part.regenerate(at).expect("the sketch regenerates");
    let state = part.state_after(at).expect("computed");
    vec![Reference::new(state, names[points.len()][0].clone()).expect("the spline exists")]
}

/// The Faces of the last state of `part` whose Surface passes `keep`.
pub(crate) fn faces_where(part: &Part, keep: impl Fn(&Surface) -> bool) -> FaceScope {
    let state = crate::planar_tests::last(part);
    let faces = state
        .world()
        .faces()
        .iter()
        .filter(|(_, f)| keep(f.surface()))
        .map(|(_, f)| Reference::new(state, f.name().clone()).expect("the Face exists"))
        .collect();
    FaceScope::Chosen(faces)
}

/// What a test looks at in the curve of a projection: the number of its pieces, whether they are all lines, its inner
/// joints and its fit.
type Shape = (usize, bool, Vec<Option<JointKind>>, Option<CurveFit>);

/// The exact and the rebuilt curve of the source of the part that `make` builds, projected in `sense` onto its Faces
/// that pass `faces`.
fn exact_and_rebuilt(
    make: impl Fn() -> (Part, Vec<Reference>),
    sense: ProjectionSense,
    faces: impl Fn(&Surface) -> bool,
) -> [Shape; 2] {
    [None, Some(rebuild_within(0.001))].map(|rebuild| {
        let (mut part, source) = make();
        let scope = faces_where(&part, &faces);
        let name = part.new_feature_name(Token::ProjectCurve);
        let feature = ProjectCurveFeature::new(name, source, None, scope, sense).with_rebuild(rebuild);
        let at = part.insert(Feature::ProjectCurve(feature));
        part.regenerate(at).expect("a curve");
        let entry = entry_of(&part, at);
        let pieces = entry.chain().pieces();
        (
            pieces.len(),
            pieces.iter().all(|p| matches!(p.curve, Curve::Line(_))),
            (1..pieces.len()).map(|k| entry.joint(k)).collect(),
            entry.fit(),
        )
    })
}

/// The fit of a curve that nothing was rebuilt in.
const NOTHING_REBUILT: CurveFit = CurveFit {
    count: 0,
    deviation: 0.0,
};

#[test]
fn rebuilt_a_line_over_a_ridge_stays_two_lines_with_a_corner_at_the_ridge() {
    let roof = [(0.0, 0.0), (20.0, 0.0), (20.0, 5.0), (10.0, 10.0), (0.0, 5.0)];
    let make = || prism(&roof, &[(2.0, -5.0), (18.0, -5.0)]);
    let sloped = |s: &Surface| matches!(s, Surface::Plane(p) if p.frame().z().x.abs() > 0.1);
    let [exact, rebuilt] = exact_and_rebuilt(make, ProjectionSense::Both, sloped);
    assert_eq!(exact, (2, true, vec![Some(JointKind::Corner)], None));
    assert_eq!(rebuilt, (2, true, vec![Some(JointKind::Corner)], Some(NOTHING_REBUILT)));
}

#[test]
fn rebuilt_a_line_over_two_coplanar_faces_is_one_line() {
    let make = || split_block(&[(2.0, 2.0), (18.0, 8.0)]);
    let top = |s: &Surface| matches!(s, Surface::Plane(p) if p.frame().z().z.abs() > 0.9 && p.frame().origin().z > 1.0);
    let [exact, rebuilt] = exact_and_rebuilt(make, ProjectionSense::Both, top);
    assert_eq!((exact.0, exact.1), (2, true));
    assert_ne!(exact.2, vec![Some(JointKind::Corner)]);
    assert_eq!(rebuilt, (1, true, vec![], Some(NOTHING_REBUILT)));
}

#[test]
fn rebuilt_a_spline_over_two_faces_of_a_cylinder_is_one_b_spline_within_the_tolerance() {
    // Across the ring on the front of the mantle (y < 0, ahead along the normal of Front).
    let make = || banded_cylinder(&[(-2.0, 1.0), (-0.7, 1.8), (0.6, 3.0), (2.0, 3.5)]);
    let round = |s: &Surface| matches!(s, Surface::Cylinder(_));
    let [exact, rebuilt] = exact_and_rebuilt(make, ProjectionSense::Along, round);
    assert_eq!(exact.0, 2);
    assert_ne!(exact.2, vec![Some(JointKind::Corner)]);
    let (count, lines, joints, fit) = rebuilt;
    assert_eq!((count, lines, joints), (1, false, vec![]));
    let fit = fit.expect("rebuilt");
    assert!(fit.count >= 4 && fit.deviation <= 0.001 + LINEAR_RESOLUTION, "{fit:?}");
}
