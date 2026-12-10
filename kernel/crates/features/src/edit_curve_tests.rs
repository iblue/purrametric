//! Tests of Edit Curve: the base rebuilt from curves of a sketch, the moves by index and by place, in the world and in
//! the frame of the curve, with reference points and weights, the flattening, the kept corners and their names, and
//! the failures of the checks.

use std::sync::{Arc, Mutex};

use pm_geometric_algorithms::{Rebuild, RebuildMethod};
use pm_geometry::{CubicEnds, Curve, CurveEval, JointKind, MAX_NURBS_DEGREE};
use pm_naming::{NameBody, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3};
use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, LineEntity, Sketch, SketchEdit};
use pm_trace::{Counter, TraceLevel, TraceRecord, TraceSink, monotonic_clock};

use super::*;
use crate::planar_tests::new_part;
use crate::prelude::*;
use crate::tests::created;
use crate::{BasePlane, Feature, FeatureError, Part, SketchFeature};

/// The fit points of a wave in Top.
const WAVE: [(f64, f64); 5] = [(0.0, 0.0), (10.0, 6.0), (20.0, -2.0), (30.0, 5.0), (40.0, 0.0)];

/// The wave with its middle raised.
const HIGHER: [(f64, f64); 5] = [(0.0, 0.0), (10.0, 6.0), (20.0, 4.0), (30.0, 5.0), (40.0, 0.0)];

/// The sketch on Top through `points`: one spline with natural ends through all of them, or the lines between them,
/// inserted into `part` and regenerated. References to its curves and to its points.
fn sketch(part: &mut Part, points: &[(f64, f64)], spline: bool) -> (Vec<Reference>, Vec<Reference>) {
    let n = points.len();
    let mut edits: Vec<SketchEdit> = points
        .iter()
        .map(|&(x, y)| SketchEdit::AddPoint {
            position: Vec3::new(x, y, 0.0),
        })
        .collect();
    if spline {
        edits.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: (0..n).map(created).collect(),
                ends: CubicEnds::Open([None, None]),
                nodes: None,
            }),
            construction: false,
        });
    } else {
        for i in 0..n - 1 {
            edits.push(SketchEdit::AddEntity {
                geometry: EntityGeometry::Line(LineEntity {
                    start: created(i),
                    end: created(i + 1),
                }),
                construction: false,
            });
        }
    }
    let name = part.new_feature_name(Token::Sketch);
    let (sketch, names) = Sketch::new(name.clone(), BasePlane::Top.frame(false))
        .edit(&edits)
        .expect("the sketch solves");
    let feature = SketchFeature::new(name, PlaneChoice::Base(BasePlane::Top), false, sketch);
    let at = part.insert(Feature::Sketch(feature));
    part.regenerate(at).expect("the sketch regenerates");
    let state = part.state_after(at).expect("computed");
    let refer = |e: usize| Reference::new(state, names[e][0].clone()).expect("the object exists");
    ((n..edits.len()).map(refer).collect(), (0..n).map(refer).collect())
}

/// A rebuild of `degree` with `count` control points, its ends held.
fn by_count(degree: u32, count: u32) -> Rebuild {
    Rebuild {
        degree,
        method: RebuildMethod::Count(count),
        hold_ends: true,
        hold_tangents: false,
        keep_corners: false,
    }
}

/// Inserts an Edit Curve and regenerates it: its index, or the failure of its feature (which is then removed).
fn edited(
    part: &mut Part,
    inputs: Vec<Reference>,
    rebuild: Rebuild,
    moves: Vec<ControlMove>,
    flatten_onto: Option<PlaneChoice>,
) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::EditCurve);
    let at = part.insert(Feature::EditCurve(EditCurveFeature::new(
        name,
        inputs,
        rebuild,
        moves,
        flatten_onto,
    )));
    if let Err(failure) = part.regenerate(at) {
        part.remove(at);
        return Err(failure.error);
    }
    Ok(at)
}

/// The curve of the Edit Curve at `at`.
fn curve(part: &Part, at: usize) -> &CurveEntry {
    let state = part.state_after(at).expect("computed");
    let Some(Located::Curve(c)) = state.locate(part.features()[at].name()) else {
        panic!("the curve is in the state");
    };
    state.curve_at(c)
}

/// The report of the Edit Curve at `at`, handed out with its curve.
fn report(part: &Part, at: usize) -> EditCurveReport {
    curve(part, at)
        .edit()
        .expect("an Edit Curve hands out its report")
        .clone()
}

/// The wave of a new part as the input of an Edit Curve of `rebuild` with `moves`: the part and the index.
fn wave_edited(rebuild: Rebuild, moves: Vec<ControlMove>) -> (Part, usize) {
    let mut part = new_part();
    let (inputs, _) = sketch(&mut part, &WAVE, true);
    let at = edited(&mut part, inputs, rebuild, moves, None).expect("a curve");
    (part, at)
}

/// The smallest distance of `point` from the curve, at 2000 places along each piece.
fn distance_to(entry: &CurveEntry, point: Vec3) -> f64 {
    entry
        .chain()
        .pieces()
        .iter()
        .flat_map(|p| (0..=2000).map(move |i| p.curve.eval(p.t0 + (p.t1 - p.t0) * i as f64 / 2000.0)))
        .map(|q| q.dist(point))
        .fold(f64::INFINITY, f64::min)
}

#[test]
fn a_spline_rebuilt_by_a_count_is_one_piece_named_as_the_feature_its_ends_held() {
    let (part, at) = wave_edited(by_count(3, 6), Vec::new());
    let entry = curve(&part, at);
    let name = part.features()[at].name().clone();
    assert_eq!(entry.piece_names(), std::slice::from_ref(&name));
    assert_eq!(
        entry.point_names()[0],
        Name::created(name.clone(), Token::Start, vec![])
    );
    assert_eq!(entry.point_names()[1], Name::created(name, Token::End, vec![]));
    assert!(entry.point(0).dist(Vec3::ZERO) < 1e-12);
    assert!(entry.point(1).dist(Vec3::new(40.0, 0.0, 0.0)) < 1e-12);
    let fit = entry.fit().expect("rebuilt");
    let report = report(&part, at);
    assert_eq!((fit.count, report.points.len(), report.degree), (6, 6, 3));
    assert_eq!(fit.deviation, report.base_deviation);
    // Without moves the edited curve is the base, and its deviation at the places is at most that of the base.
    assert_eq!(report.base, report.points);
    assert!(report.edited_deviation <= report.base_deviation);
    assert!(report.reached && report.corners.is_empty());
    assert!(part.warnings(at).is_empty());
}

/// The rebuilds the recorded features counted, summed.
#[derive(Default)]
struct Rebuilds(u64);

impl TraceSink for Rebuilds {
    fn write(&mut self, record: TraceRecord) {
        self.0 += record.counters.get(Counter::Rebuilds);
    }
}

#[test]
fn the_regeneration_rebuilds_the_base_once_and_hands_out_the_report_with_the_curve() {
    let mut part = new_part();
    let (inputs, _) = sketch(&mut part, &WAVE, true);
    let rebuilds = Arc::new(Mutex::new(Rebuilds::default()));
    part.set_trace(TraceLevel::Spans, Some(rebuilds.clone()), monotonic_clock);
    let up = ControlMove::new(2, 6, 0.4).with_offset(MoveFrame::World, Vec3::new(0.0, 0.0, 7.0));
    let at = edited(&mut part, inputs, by_count(3, 6), vec![up], None).expect("a curve");
    assert_eq!(rebuilds.lock().expect("not poisoned").0, 1, "one rebuild of the base");
    let entry = curve(&part, at);
    let report = entry.edit().expect("an Edit Curve hands out its report");
    assert_eq!((report.points.len(), report.moves[0].point), (6, 2));
    assert_eq!(entry.fit().map(|fit| fit.deviation), Some(report.base_deviation));
}

#[test]
fn an_edit_curve_extrudes_into_a_sheet_named_after_its_piece_and_its_start() {
    // The wave lies in Top; closed by its chord it encloses an area, which gives the side.
    let (mut part, at) = wave_edited(by_count(3, 6), Vec::new());
    let curve_name = part.features()[at].name().clone();
    let profile = vec![Reference::new(part.state_after(at).expect("computed"), curve_name.clone()).expect("the curve")];
    let name = part.new_feature_name(Token::Extrude);
    let extent = crate::ExtrudeExtent::OneSide(crate::EndCondition::Blind(2.0));
    let extrude = crate::ExtrudeFeature::new(name.clone(), profile, extent, false, crate::ProfileResult::Surface);
    let sheet = part.insert(Feature::Extrude(extrude));
    part.regenerate(sheet).expect("a sheet");
    let state = part.state_after(sheet).expect("computed");
    let side = Name::created(name.clone(), Token::Side, vec![curve_name.clone()]);
    let start = Name::created(curve_name, Token::Start, vec![]);
    let side_edge = Name::created(name, Token::SideEdge, vec![start]);
    let world = state.world();
    assert!(
        world.faces().iter().any(|(_, f)| *f.name() == side),
        "the face Side(piece)"
    );
    let edges = state.bodies().iter().flat_map(|&b| world.body(b).edges());
    assert!(
        edges.filter_map(|e| e.name()).any(|n| *n == side_edge),
        "the edge SideEdge(Start(curve))"
    );
}

#[test]
fn a_move_acts_on_its_control_point_whatever_the_input_and_the_degree_while_the_count_stays() {
    let offset = Vec3::new(0.0, 0.0, 7.0);
    let up = ControlMove::new(2, 6, 0.4).with_offset(MoveFrame::World, offset);
    for (points, degree) in [(WAVE, 3), (HIGHER, 3), (WAVE, 5)] {
        let mut part = new_part();
        let (inputs, _) = sketch(&mut part, &points, true);
        let at = edited(&mut part, inputs, by_count(degree, 6), vec![up.clone()], None).expect("a curve");
        let report = report(&part, at);
        assert_eq!(
            report.moves,
            vec![MoveTarget {
                point: 2,
                by_place: false
            }]
        );
        for i in 0..6 {
            let expected = if i == 2 {
                report.base[i] + offset
            } else {
                report.base[i]
            };
            assert_eq!(report.points[i], expected, "{i}");
        }
        assert!(part.warnings(at).is_empty());
    }
}

#[test]
fn a_move_made_on_another_count_acts_on_the_point_nearest_by_share_and_warns() {
    let (part, at) = wave_edited(by_count(3, 9), Vec::new());
    let shares = report(&part, at).shares;
    // Made on point 3 of 8, at the share 0.43: of the 9 points the nearest by share takes it.
    let up = ControlMove::new(3, 8, 0.43).with_offset(MoveFrame::World, Vec3::new(0.0, 0.0, 2.0));
    let nearest = (0..9)
        .min_by(|&a, &b| (shares[a] - 0.43).abs().total_cmp(&(shares[b] - 0.43).abs()))
        .expect("points");
    let (part, at) = wave_edited(by_count(3, 9), vec![up]);
    let report = report(&part, at);
    assert_eq!(
        report.moves,
        vec![MoveTarget {
            point: nearest,
            by_place: true
        }]
    );
    assert_eq!(report.points[nearest], report.base[nearest] + Vec3::new(0.0, 0.0, 2.0));
    assert_eq!(
        part.warnings(at),
        &[FeatureWarning::MovesMatchedByPlace {
            moves: vec![0],
            count: 9
        }]
    );
}

#[test]
fn of_two_points_equally_near_by_share_the_lower_index_is_taken_and_a_closed_base_is_measured_around() {
    let open = [0.0, 0.25, 0.5, 0.75, 1.0];
    assert_eq!(target(&ControlMove::new(0, 4, 0.375), &open, false).point, 1);
    assert_eq!(target(&ControlMove::new(0, 4, 0.95), &open, false).point, 4);
    let closed = [0.0, 0.25, 0.5, 0.75];
    assert_eq!(target(&ControlMove::new(0, 3, 0.95), &closed, true).point, 0);
    // The count as when it was made decides by the index alone.
    assert_eq!(
        target(&ControlMove::new(2, 5, 0.95), &open, false),
        MoveTarget {
            point: 2,
            by_place: false
        }
    );
}

#[test]
fn two_moves_on_one_point_both_act_in_order_and_an_inactive_move_does_nothing() {
    let first = ControlMove::new(2, 6, 0.4).with_offset(MoveFrame::World, Vec3::new(1.0, 0.0, 0.0));
    let second = ControlMove::new(2, 6, 0.4).with_offset(MoveFrame::World, Vec3::new(0.0, 2.0, 0.0));
    let idle = ControlMove::new(3, 6, 0.6)
        .with_offset(MoveFrame::World, Vec3::new(0.0, 0.0, 9.0))
        .with_active(false);
    let (part, at) = wave_edited(by_count(3, 6), vec![first, second, idle]);
    let report = report(&part, at);
    assert_eq!(report.points[2], report.base[2] + Vec3::new(1.0, 2.0, 0.0));
    assert_eq!(report.points[3], report.base[3]);
}

#[test]
fn a_reference_point_places_its_control_point_and_the_control_point_follows_it() {
    for points in [WAVE, HIGHER] {
        let mut part = new_part();
        let (inputs, fit) = sketch(&mut part, &points, true);
        let to = ControlMove::new(2, 6, 0.4)
            .with_offset(MoveFrame::World, Vec3::new(0.0, 0.0, 1.0))
            .with_to(Some(fit[2].clone()));
        let at = edited(&mut part, inputs, by_count(3, 6), vec![to], None).expect("a curve");
        let (x, y) = points[2];
        assert_eq!(report(&part, at).points[2], Vec3::new(x, y, 1.0));
        assert_eq!(part.features()[at].references().len(), 2);
    }
}

#[test]
fn on_a_planar_base_the_binormal_is_the_normal_of_its_plane_and_a_move_along_it_leaves_the_plane() {
    let lift = ControlMove::new(2, 6, 0.4).with_offset(MoveFrame::Curve, Vec3::new(0.0, 0.0, 3.0));
    let (part, at) = wave_edited(by_count(3, 6), vec![lift]);
    let report = report(&part, at);
    for (i, [t, n, b]) in report.frames.iter().enumerate() {
        assert!(b.cross(Vec3::Z).length() < 1e-9, "{i}: {b:?}");
        assert!((t.length() - 1.0).abs() < 1e-12 && t.dot(*n).abs() < 1e-12 && t.cross(*n).dist(*b) < 1e-12);
    }
    let b = report.frames[2][2];
    assert!(report.points[2].dist(report.base[2] + b * 3.0) < 1e-12);
    assert!((report.points[2].z.abs() - 3.0).abs() < 1e-12);
}

#[test]
fn the_frames_follow_the_carriage_of_the_base_in_space_and_are_defined_on_a_straight_base() {
    // A straight base: its control points span no plane, and the binormal is any perpendicular of the line.
    let mut part = new_part();
    let (inputs, _) = sketch(&mut part, &[(0.0, 0.0), (10.0, 0.0)], false);
    let at = edited(&mut part, inputs, by_count(3, 4), Vec::new(), None).expect("a curve");
    for [t, n, b] in report(&part, at).frames {
        assert!(t.dist(Vec3::X) < 1e-12 && n.dot(t).abs() < 1e-12 && b.dot(t).abs() < 1e-12);
        assert!((n.length() - 1.0).abs() < 1e-12 && t.cross(n).dist(b) < 1e-12);
    }
    // A base in space, an Edit Curve of the wave with a point raised: its frames are those of the carriage that turns
    // at corners, carried from the frame at its start.
    let lift = ControlMove::new(2, 6, 0.4).with_offset(MoveFrame::World, Vec3::new(0.0, 0.0, 6.0));
    let (mut part, raised) = wave_edited(by_count(3, 6), vec![lift]);
    let state = part.state_after(raised).expect("computed");
    let input = vec![Reference::new(state, part.features()[raised].name().clone()).expect("the curve exists")];
    let at = edited(&mut part, input, by_count(4, 7), Vec::new(), None).expect("a curve");
    let report = self::report(&part, at);
    let rebuilt = curve(&part, raised)
        .chain()
        .rebuilt(&[], &by_count(4, 7))
        .expect("the same rebuild");
    assert_eq!(rebuilt.data().points(), report.base.as_slice());
    let pieces = rebuilt.data().chain().expect("regular");
    let carriage = ChainCarriage::turning_at_corners(&pieces).expect("a B-spline is carried");
    let start = report.frames[0];
    for (frame, &share) in report.frames.iter().zip(&report.shares) {
        let (k, t) = place_of(pieces.pieces(), share);
        let motion = carriage.at(k, t);
        for axis in 0..3 {
            assert!(motion.apply_vector(start[axis]).dist(frame[axis]) < 1e-12);
        }
        let tangent = pieces.pieces()[k].tangent_at(t).normalized().expect("regular");
        assert!(tangent.dist(frame[0]) < 1e-9, "{tangent:?} against {:?}", frame[0]);
    }
}

#[test]
fn a_weight_of_two_pulls_the_curve_to_its_point_and_a_weight_of_zero_fails() {
    let distance = |weight: Option<f64>| {
        let heavy = ControlMove::new(2, 6, 0.4).with_weight(weight);
        let (part, at) = wave_edited(by_count(3, 6), vec![heavy]);
        let report = report(&part, at);
        let entry = curve(&part, at);
        let rational = matches!(&entry.chain().pieces()[0].curve, Curve::Nurbs(n) if n.is_rational());
        (distance_to(entry, report.points[2]), rational, report.weights[2])
    };
    let (plain, rational, weight) = distance(None);
    assert!(!rational && weight == 1.0);
    let (pulled, rational, weight) = distance(Some(2.0));
    assert!(rational && weight == 2.0);
    assert!(pulled < plain, "{pulled} against {plain}");
    let mut part = new_part();
    let (inputs, _) = sketch(&mut part, &WAVE, true);
    let zero = ControlMove::new(2, 6, 0.4).with_weight(Some(0.0));
    let result = edited(
        &mut part,
        inputs,
        by_count(3, 6),
        vec![ControlMove::new(1, 6, 0.2), zero],
        None,
    );
    assert!(
        matches!(
            result,
            Err(FeatureError::Curve(CurveFailure::WeightNotPositive { index: 1 }))
        ),
        "{result:?}"
    );
}

#[test]
fn flattening_lays_every_control_point_and_the_curve_into_the_plane() {
    let mut part = new_part();
    let (inputs, _) = sketch(&mut part, &WAVE, true);
    let up = ControlMove::new(2, 6, 0.4).with_offset(MoveFrame::World, Vec3::new(3.0, 1.0, 5.0));
    let top = Some(PlaneChoice::Base(BasePlane::Top));
    let at = edited(&mut part, inputs, by_count(3, 6), vec![up], top).expect("a curve");
    let report = report(&part, at);
    assert!(report.points.iter().all(|p| p.z == 0.0), "{:?}", report.points);
    assert_eq!(report.points[2], report.base[2] + Vec3::new(3.0, 1.0, 0.0));
    let piece = &curve(&part, at).chain().pieces()[0];
    assert!((0..=100).all(|i| piece.curve.eval(i as f64 / 100.0).z.abs() < LINEAR_RESOLUTION));
}

#[test]
fn flattening_a_curve_along_the_normal_of_the_plane_folds_it_and_fails() {
    let mut part = new_part();
    let (inputs, _) = sketch(&mut part, &[(0.0, 0.0), (10.0, 0.0)], false);
    let right = Some(PlaneChoice::Base(BasePlane::Right));
    let result = edited(&mut part, inputs, by_count(3, 4), Vec::new(), right);
    assert!(
        matches!(
            result,
            Err(FeatureError::Curve(CurveFailure::EditedCurveSingular { .. }))
        ),
        "{result:?}"
    );
}

#[test]
fn a_kept_corner_cuts_the_curve_into_two_pieces_named_by_the_lines_at_it_whatever_the_count() {
    let names = |count: u32, keep_corners: bool| {
        let mut part = new_part();
        let (inputs, _) = sketch(&mut part, &[(0.0, 0.0), (10.0, 0.0), (10.0, 8.0)], false);
        let rebuild = Rebuild {
            keep_corners,
            ..by_count(3, count)
        };
        let at = edited(&mut part, inputs, rebuild, Vec::new(), None).expect("a curve");
        let entry = curve(&part, at);
        let fit = entry.fit().expect("rebuilt");
        (
            entry.piece_names().to_vec(),
            entry.point_names().to_vec(),
            entry.joint(1),
            entry.point(1),
            fit.deviation,
        )
    };
    let (pieces, points, joint, corner, kept) = names(7, true);
    assert_eq!(pieces.len(), 2);
    assert!(pieces.iter().all(|p| matches!(p.body(), NameBody::Linked { .. })));
    assert_ne!(pieces[0], pieces[1]);
    assert_eq!(joint, Some(JointKind::Corner));
    assert!(corner.dist(Vec3::new(10.0, 0.0, 0.0)) < 1e-12);
    assert!(kept < 1e-9, "two straight stretches: {kept}");
    let (more_pieces, more_points, ..) = names(9, true);
    assert_eq!((more_pieces, more_points), (pieces, points));
    // Not kept: one smooth piece, and the deviation says how far it passes the corner.
    let (smooth, _, _, _, deviation) = names(7, false);
    assert_eq!(smooth.len(), 1);
    assert!(deviation > 0.1, "{deviation}");
}

#[test]
fn a_rebuild_out_of_range_fails_with_its_bounds() {
    let failure = |inputs: bool, rebuild: Rebuild| {
        let mut part = new_part();
        let (curves, _) = sketch(&mut part, &WAVE, true);
        let inputs = if inputs { curves } else { Vec::new() };
        edited(&mut part, inputs, rebuild, Vec::new(), None).expect_err("a failure")
    };
    let curve_failure = |error: FeatureError| match error {
        FeatureError::Curve(failure) => failure,
        other => panic!("a failure of the curve, got {other:?}"),
    };
    assert_eq!(curve_failure(failure(false, by_count(3, 6))), CurveFailure::NoInput);
    let highest = MAX_NURBS_DEGREE as u32;
    assert_eq!(
        curve_failure(failure(true, by_count(1, 6))),
        CurveFailure::DegreeOutOfRange {
            degree: 1,
            lowest: 2,
            highest
        }
    );
    let most = by_count(3, 3).most();
    assert_eq!(
        curve_failure(failure(true, by_count(3, 3))),
        CurveFailure::CountOutOfRange {
            count: 3,
            fewest: 4,
            most
        }
    );
    let tight = Rebuild {
        method: RebuildMethod::Tolerance(LINEAR_RESOLUTION),
        ..by_count(3, 6)
    };
    assert_eq!(
        curve_failure(failure(true, tight)),
        CurveFailure::ToleranceBelowResolution {
            tolerance: LINEAR_RESOLUTION
        }
    );
}

#[test]
fn a_tolerance_finds_the_fewest_control_points_within_it() {
    let rebuild = Rebuild {
        method: RebuildMethod::Tolerance(0.05),
        ..by_count(3, 6)
    };
    let (part, at) = wave_edited(rebuild, Vec::new());
    let fit = curve(&part, at).fit().expect("rebuilt");
    assert!(fit.deviation <= 0.05 + LINEAR_RESOLUTION, "{}", fit.deviation);
    let (fewer, at_fewer) = wave_edited(by_count(3, fit.count as u32 - 1), Vec::new());
    let below = curve(&fewer, at_fewer).fit().expect("rebuilt");
    assert!(below.deviation > 0.05 + LINEAR_RESOLUTION, "{}", below.deviation);
}

#[test]
fn the_numbers_are_the_degree_the_count_or_tolerance_the_offsets_and_the_weights() {
    let heavy = ControlMove::new(2, 6, 0.4).with_weight(Some(1.5));
    let name = Name::numbered(None, Token::EditCurve, 1);
    let mut feature = EditCurveFeature::new(
        name,
        Vec::new(),
        by_count(3, 6),
        vec![ControlMove::new(1, 6, 0.2), heavy],
        None,
    );
    let parameters: Vec<FeatureParameter> = feature.numbers().into_iter().map(|(p, _)| p).collect();
    let offsets = |k: usize| [Coordinate::X, Coordinate::Y, Coordinate::Z].map(|c| FeatureParameter::MoveOffset(k, c));
    let mut expected = vec![FeatureParameter::Degree, FeatureParameter::ControlPoints];
    expected.extend(offsets(0));
    expected.extend(offsets(1));
    expected.push(FeatureParameter::MoveWeight(1));
    assert_eq!(parameters, expected);
    let mut sorted = parameters.clone();
    sorted.sort();
    assert_eq!(sorted, parameters, "in the order of the parameters");
}
