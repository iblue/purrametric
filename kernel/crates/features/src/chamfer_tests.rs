//! Tests of the chamfer feature on the block of the part tests: the measures and their conversion to offsets, the
//! failures of the parameters and where the numbers lie.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, FRAC_PI_4, FRAC_PI_6, PI};

use pm_analysis::prelude::*;
use pm_naming::{Name, NameBody, Reference, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, sin, tan};

use pm_oriented_geometry::prelude::*;

use crate::chamfer::support_directions;
use crate::prelude::*;
use crate::tests::{block, face_reference};
use crate::{
    ChamferCorner, ChamferFeature, ChamferMeasure, ChamferSet, Feature, FeatureError, FeatureParameter, ParameterError,
    Part, ReferenceError,
};

const EPS: f64 = 1e-12;

/// Inserts a chamfer with `sets` at the marker and regenerates it; returns its index.
fn chamfer(part: &mut Part, sets: Vec<ChamferSet>) -> Result<usize, FeatureError> {
    let name = part.new_feature_name(Token::Chamfer);
    let at = part.insert(Feature::Chamfer(ChamferFeature::new(name, sets, true)));
    part.regenerate(at).map(|()| at).map_err(|f| f.error)
}

/// The volume of the only body of the state after `at`.
fn volume(part: &Part, at: usize) -> f64 {
    let state = part.state_after(at).expect("computed");
    let body = state.bodies()[0];
    state
        .world()
        .body(body)
        .mass_properties(LINEAR_RESOLUTION)
        .expect("converges")
        .volume
}

/// The references to the edges of the current state of `part`, first of all those between the faces with the roles
/// `End` and `Side`, by name.
fn top_edge(part: &Part) -> Reference {
    let state = part.current();
    let role = |n: &Name| match n.body() {
        NameBody::Created { role, .. } => Some(*role),
        _ => None,
    };
    let mut edges: Vec<Name> = state
        .world()
        .edges()
        .iter()
        .filter(|&(id, _)| {
            state
                .world()
                .edge(id)
                .lanes()
                .any(|l| role(l.face().name()) == Some(Token::End))
        })
        .map(|(_, e)| e.name().expect("named").clone())
        .collect();
    edges.sort();
    Reference::new(state, edges[0].clone()).expect("the edge exists")
}

fn equal(width: f64) -> ChamferMeasure {
    ChamferMeasure::Equal { width }
}

#[test]
fn every_length_of_a_measure_has_to_be_positive() {
    for bad in [0.0, -1.0, f64::NAN] {
        for measure in [
            equal(bad),
            ChamferMeasure::TwoOffsets {
                first: bad,
                second: 1.0,
                flip: false,
            },
            ChamferMeasure::TwoOffsets {
                first: 1.0,
                second: bad,
                flip: false,
            },
            ChamferMeasure::OffsetAngle {
                width: bad,
                angle: FRAC_PI_4,
                flip: false,
            },
        ] {
            assert!(
                matches!(measure.check(), Err(ParameterError::LengthNotPositive { .. })),
                "{measure:?}"
            );
        }
    }
    assert_eq!(equal(1.0).check(), Ok(()));
}

#[test]
fn an_angle_lies_strictly_between_zero_and_a_right_angle() {
    for angle in [0.0, -0.1, FRAC_PI_2, 2.0, f64::NAN] {
        let measure = ChamferMeasure::OffsetAngle {
            width: 1.0,
            angle,
            flip: false,
        };
        assert!(
            matches!(measure.check(), Err(ParameterError::ChamferAngleOutOfRange { .. })),
            "{angle}"
        );
    }
    let fine = ChamferMeasure::OffsetAngle {
        width: 1.0,
        angle: 0.1,
        flip: false,
    };
    assert_eq!(fine.check(), Ok(()));
}

#[test]
fn flip_swaps_the_offsets_of_every_measure_that_has_a_side() {
    let two = |flip| ChamferMeasure::TwoOffsets {
        first: 1.0,
        second: 3.0,
        flip,
    };
    let [a, b] = two(false).offsets(FRAC_PI_2).expect("fits");
    assert!((a - 1.0).abs() < EPS && (b - 3.0).abs() < EPS);
    assert_eq!(two(true).offsets(FRAC_PI_2), Some([b, a]));
    let angled = |flip| ChamferMeasure::OffsetAngle {
        width: 2.0,
        angle: FRAC_PI_6,
        flip,
    };
    let [a, b] = angled(false).offsets(FRAC_PI_2).expect("fits");
    let [c, d] = angled(true).offsets(FRAC_PI_2).expect("fits");
    assert_eq!([a, b], [d, c]);
}

#[test]
fn an_equal_measure_does_not_depend_on_the_opening() {
    for opening in [0.1, FRAC_PI_2, 3.0] {
        assert_eq!(equal(2.0).offsets(opening), Some([2.0, 2.0]));
    }
}

#[test]
fn at_a_right_angled_edge_an_angle_is_the_tangent_of_the_offsets() {
    let measure = ChamferMeasure::OffsetAngle {
        width: 2.0,
        angle: FRAC_PI_6,
        flip: false,
    };
    let [left, right] = measure.offsets(FRAC_PI_2).expect("fits");
    assert_eq!(left, 2.0);
    assert!((right - 2.0 * tan(FRAC_PI_6)).abs() < EPS);
}

#[test]
fn half_the_opening_is_the_limit_of_equal_offsets_at_every_opening() {
    // The special case against the general one: the chord that makes equal angles with both supports has equal offsets.
    for opening in [0.5, 1.0, FRAC_PI_2, 2.0, 2.8] {
        let measure = ChamferMeasure::OffsetAngle {
            width: 1.5,
            angle: opening / 2.0,
            flip: false,
        };
        let [left, right] = measure.offsets(opening).expect("fits");
        assert!((left - right).abs() < EPS, "{opening}");
    }
}

#[test]
fn the_chord_of_an_angle_makes_that_angle_with_the_right_support_at_every_opening() {
    // Worked out in the plane of the cross section: the left support along x with its normal along y, the right support
    // leaving the edge at the angle π − a to it, with C at the two offsets.
    for (opening, angle) in [(FRAC_PI_2, 0.4), (1.2, 0.9), (2.2, 1.0), (0.8, 0.5)] {
        let measure = ChamferMeasure::OffsetAngle {
            width: 1.0,
            angle,
            flip: false,
        };
        let [left, right] = measure.offsets(opening).expect("fits");
        let wedge = PI - opening;
        let (c, s) = (pm_numerics::cos(wedge), pm_numerics::sin(wedge));
        let on_left = (right + left * c) / s;
        let on_right = (left + right * c) / s;
        assert!(
            (on_right - 1.0).abs() < EPS,
            "the width lies on the right support: {opening} {angle}"
        );
        let foot_left = Vec3::new(on_left, 0.0, 0.0);
        let foot_right = Vec3::new(on_right * c, on_right * s, 0.0);
        let chord = (foot_left - foot_right).normalized().expect("a chord");
        let along = (-Vec3::new(c, s, 0.0)).normalized().expect("a direction");
        assert!((chord.angle(along) - angle).abs() < 1e-10, "{opening} {angle}");
    }
}

#[test]
fn two_lengths_lie_along_the_supports_at_every_opening() {
    // The feet of the centre at the returned offsets, worked out in the plane of the cross section as above.
    for opening in [0.8, 1.2, FRAC_PI_2, 1.9, 2.0 * FRAC_PI_3] {
        let measure = ChamferMeasure::TwoOffsets {
            first: 2.0,
            second: 3.0,
            flip: false,
        };
        let [left, right] = measure.offsets(opening).expect("fits");
        let wedge = PI - opening;
        let (c, s) = (pm_numerics::cos(wedge), pm_numerics::sin(wedge));
        assert!(((left + right * c) / s - 2.0).abs() < EPS, "{opening}");
        assert!(((right + left * c) / s - 3.0).abs() < EPS, "{opening}");
    }
    // By hand at a wedge of 60 degrees: (2 − 3/2) / sin 60 and (3 − 2/2) / sin 60.
    let measure = ChamferMeasure::TwoOffsets {
        first: 2.0,
        second: 3.0,
        flip: true,
    };
    let [left, right] = measure.offsets(2.0 * FRAC_PI_3).expect("fits");
    assert!((left - 2.0 / sin(FRAC_PI_3)).abs() < EPS, "flipped");
    assert!((right - 0.5 / sin(FRAC_PI_3)).abs() < EPS, "flipped");
}

#[test]
fn equal_lengths_are_the_equal_offsets_whose_contacts_lie_there() {
    // The special case against the general one: a width w has its contacts at w · tan(a/2).
    for opening in [0.5, 1.0, FRAC_PI_2, 2.0, 2.8] {
        let width = 1.5;
        let on_support = width * tan(opening / 2.0);
        let measure = ChamferMeasure::TwoOffsets {
            first: on_support,
            second: on_support,
            flip: false,
        };
        let [left, right] = measure.offsets(opening).expect("fits");
        assert!((left - width).abs() < EPS, "{opening}");
        assert!((right - width).abs() < EPS, "{opening}");
    }
}

#[test]
fn lengths_whose_centre_leaves_the_wedge_have_an_offset_below_zero() {
    let of = |first, second| ChamferMeasure::TwoOffsets {
        first,
        second,
        flip: false,
    };
    // At a wedge of 60 degrees the left offset is (first − second / 2) / sin 60, below 0 from second > 2 · first on.
    let opening = 2.0 * FRAC_PI_3;
    let [left, right] = of(1.0, 5.0).offsets(opening).expect("two lengths fit every opening");
    assert!((left - (1.0 - 2.5) / sin(FRAC_PI_3)).abs() < EPS);
    assert!((right - (5.0 - 0.5) / sin(FRAC_PI_3)).abs() < EPS);
    let [left, right] = of(5.0, 1.0).offsets(opening).expect("two lengths fit every opening");
    assert!(left > 0.0 && right < 0.0, "the other side");
    let [left, right] = of(1.0, 50.0).offsets(1.0).expect("two lengths fit every opening");
    assert!(
        left > 0.0 && right > 0.0,
        "a wedge wider than a right angle keeps every centre"
    );
}

#[test]
fn only_a_measure_with_two_different_sides_has_a_side() {
    assert!(!equal(1.0).has_side());
    let two = |first, second| ChamferMeasure::TwoOffsets {
        first,
        second,
        flip: false,
    };
    assert!(!two(1.0, 1.0).has_side());
    assert!(two(1.0, 1.1).has_side());
    let angle = ChamferMeasure::OffsetAngle {
        width: 1.0,
        angle: FRAC_PI_4,
        flip: false,
    };
    assert!(
        angle.has_side(),
        "at 45 degrees the sides differ wherever the edge is not right-angled"
    );
}

#[test]
fn an_angle_at_or_above_the_opening_has_no_offsets() {
    let of = |angle| ChamferMeasure::OffsetAngle {
        width: 1.0,
        angle,
        flip: false,
    };
    // At and above the opening the chord misses the left support; below a − π/2 the centre only leaves the wedge.
    assert_eq!(of(0.6).offsets(0.5), None);
    let [_, right] = of(0.2).offsets(2.0).expect("reaches the left support");
    assert!(right < 0.0, "the centre beyond the right support");
    assert_eq!(of(0.5).offsets(0.5), None, "on the limit");
    assert!(of(0.45).offsets(0.5).is_some());
}

#[test]
fn a_set_of_a_failed_measure_fails_the_feature_before_any_reference() {
    let mut block = block();
    let error = chamfer(
        &mut block.part,
        vec![ChamferSet {
            targets: Vec::new(),
            measure: equal(-1.0),
        }],
    )
    .expect_err("a negative width");
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::LengthNotPositive { length }) if length == -1.0
    ));
}

#[test]
fn a_reference_to_neither_edge_nor_face_fails() {
    let mut block = block();
    let state = block.part.current();
    let body = state.world().body(state.bodies()[0]).name().clone();
    let targets = vec![Reference::new(state, body).expect("the body exists")];
    let error = chamfer(
        &mut block.part,
        vec![ChamferSet {
            targets,
            measure: equal(1.0),
        }],
    )
    .expect_err("a body");
    assert!(matches!(error, FeatureError::Reference(0, ReferenceError::WrongKind)));
}

#[test]
fn an_edge_in_two_sets_with_different_measures_fails() {
    let mut block = block();
    let edge = top_edge(&block.part);
    let sets = vec![
        ChamferSet {
            targets: vec![edge.clone()],
            measure: equal(1.0),
        },
        ChamferSet {
            targets: vec![edge],
            measure: equal(2.0),
        },
    ];
    let error = chamfer(&mut block.part, sets).expect_err("two widths");
    assert!(matches!(
        error,
        FeatureError::Parameter(ParameterError::EdgeInTwoSets { ref sets, .. }) if *sets == vec![0, 1]
    ));
}

#[test]
fn a_right_angled_edge_loses_the_triangle_of_its_offsets() {
    // The block is 20 × 10 × 5. An edge of the lid of length 10 or 20 loses the triangle l·r/2 along its length.
    let cases = [
        equal(1.0),
        ChamferMeasure::TwoOffsets {
            first: 1.0,
            second: 2.0,
            flip: false,
        },
        ChamferMeasure::TwoOffsets {
            first: 1.0,
            second: 2.0,
            flip: true,
        },
        ChamferMeasure::OffsetAngle {
            width: 2.0,
            angle: FRAC_PI_6,
            flip: false,
        },
    ];
    for measure in cases {
        let mut block = block();
        let edge = top_edge(&block.part);
        let at = chamfer(
            &mut block.part,
            vec![ChamferSet {
                targets: vec![edge.clone()],
                measure,
            }],
        )
        .unwrap_or_else(|error| panic!("{measure:?}: {error:?}"));
        let state = block.part.state_after(at).expect("computed");
        let located = state.world().edges().iter().count();
        assert!(located > 0);
        let [left, right] = measure.offsets(FRAC_PI_2).expect("fits");
        let before = block.part.state_before(at).expect("computed");
        let length = before
            .world()
            .edges()
            .iter()
            .find(|(_, e)| e.name() == Some(edge.name()))
            .map(|(id, _)| {
                let e = before.world().edge(id);
                let (a, b) = (e.start().expect("a start"), e.end().expect("an end"));
                (a.point() - b.point()).length()
            })
            .expect("the edge");
        let exact = 1000.0 - length * left * right / 2.0;
        assert!(
            (volume(&block.part, at) - exact).abs() < 1e-6,
            "{measure:?}: {}",
            volume(&block.part, at)
        );
    }
}

#[test]
fn the_first_offset_belongs_to_the_left_support_and_flip_swaps_the_sides() {
    // At a right-angled edge the contact on a support lies at the offset of the other: the offset from the left support
    // shows on the right one. Left of the edge, seen along it from outside the material.
    for (flip, on_left, on_right) in [(false, 2.0, 1.0), (true, 1.0, 2.0)] {
        let mut block = block();
        let edge = top_edge(&block.part);
        let measure = ChamferMeasure::TwoOffsets {
            first: 1.0,
            second: 2.0,
            flip,
        };
        let at = chamfer(
            &mut block.part,
            vec![ChamferSet {
                targets: vec![edge.clone()],
                measure,
            }],
        )
        .expect("the chamfer regenerates");
        let before = block.part.state_before(at).expect("computed").world();
        let (id, _) = before
            .edges()
            .iter()
            .find(|(_, e)| e.name() == Some(edge.name()))
            .expect("the edge");
        let e = before.edge(id);
        let t = (e.t0() + e.t1()) / 2.0;
        let [into_left, into_right] = support_directions(e, t).expect("a right-angled edge has sides");
        let origin = e.point(t);
        let after = block.part.state_after(at).expect("computed").world();
        let (band, _) = after
            .faces()
            .iter()
            .find(|(_, f)| matches!(f.name().body(), NameBody::Created { role: Token::Blend, .. }))
            .expect("the band");
        let points: Vec<Vec3> = after
            .face(band)
            .lanes()
            .flat_map(|l| l.edge().vertices().map(|v| v.point()).collect::<Vec<_>>())
            .collect();
        let reach = |direction: Vec3| {
            points
                .iter()
                .map(|p| (*p - origin).dot(direction))
                .fold(f64::NEG_INFINITY, f64::max)
        };
        assert!(
            (reach(into_left) - on_left).abs() < 1e-9,
            "{flip}: {}",
            reach(into_left)
        );
        assert!(
            (reach(into_right) - on_right).abs() < 1e-9,
            "{flip}: {}",
            reach(into_right)
        );
    }
}

#[test]
fn the_faces_of_a_chamfer_are_named_after_its_edges_with_the_feature_as_creator() {
    let mut block = block();
    let edge = top_edge(&block.part);
    let at = chamfer(
        &mut block.part,
        vec![ChamferSet {
            targets: vec![edge],
            measure: equal(1.0),
        }],
    )
    .expect("the chamfer regenerates");
    let state = block.part.state_after(at).expect("computed");
    let feature = Name::numbered(None, Token::Chamfer, 1);
    let blends = state
        .world()
        .faces()
        .iter()
        .filter(|(_, f)| matches!(f.name().body(), NameBody::Created { role: Token::Blend, .. }))
        .filter(|(_, f)| f.name().features().contains(&feature))
        .count();
    assert_eq!(blends, 1);
}

/// The block with every edge cut by `width` with `corner`, by one set of all its edges: the volume after the chamfer
/// and the number of its faces.
fn every_edge_cut(width: f64, corner: ChamferCorner) -> (f64, u32) {
    let mut block = block();
    let state = block.part.current();
    let targets = state
        .world()
        .edges()
        .iter()
        .map(|(_, e)| Reference::new(state, e.name().expect("named").clone()).expect("the edge exists"))
        .collect();
    let name = block.part.new_feature_name(Token::Chamfer);
    let feature = ChamferFeature::new(
        name,
        vec![ChamferSet {
            targets,
            measure: equal(width),
        }],
        true,
    )
    .with_corner(corner);
    let at = block.part.insert(Feature::Chamfer(feature));
    block.part.regenerate(at).expect("the chamfer regenerates");
    let faces = block.part.state_after(at).expect("computed").world().faces().live();
    (volume(&block.part, at), faces)
}

#[test]
fn a_chamfer_closes_a_corner_of_three_with_a_flat_face_unless_it_asks_for_the_mitre() {
    // The block 20 × 10 × 5 with every edge cut by w. Each edge loses the triangle w²/2 over its length less the boxes
    // of side w at its two corners, 140 − 24w together; of each of the eight boxes the flat face a + b + c = 2w leaves
    // the tetrahedron w³/6, the mitre the solid a + b ≥ w, b + c ≥ w, a + c ≥ w, w³/4.
    let w = 1.0;
    let edges = w * w / 2.0 * (140.0 - 24.0 * w);
    let (face, faces) = every_edge_cut(w, ChamferCorner::Face);
    assert_eq!(
        faces,
        6 + 12 + 8,
        "the sides, a band per edge and a triangle per corner"
    );
    assert!(
        (face - (1000.0 - edges - 8.0 * w * w * w * 5.0 / 6.0)).abs() < 1e-6,
        "{face}"
    );
    let (mitre, faces) = every_edge_cut(w, ChamferCorner::Mitre);
    assert_eq!(faces, 6 + 12, "no face at a corner");
    assert!(
        (mitre - (1000.0 - edges - 8.0 * w * w * w * 3.0 / 4.0)).abs() < 1e-6,
        "{mitre}"
    );
}

#[test]
fn where_only_two_chamfers_meet_the_corner_changes_nothing() {
    // The four edges of the lid: their chamfers meet in mitres at the corners of the lid, whose third edges stay sharp.
    let built = |corner: ChamferCorner| {
        let mut block = block();
        let lid = face_reference(&block.part, 1, Token::End);
        let name = block.part.new_feature_name(Token::Chamfer);
        let feature = ChamferFeature::new(
            name,
            vec![ChamferSet {
                targets: vec![lid],
                measure: equal(1.0),
            }],
            true,
        )
        .with_corner(corner);
        let at = block.part.insert(Feature::Chamfer(feature));
        block.part.regenerate(at).expect("the chamfer regenerates");
        (
            volume(&block.part, at),
            block.part.state_after(at).expect("computed").world().faces().live(),
        )
    };
    let (face, mitre) = (built(ChamferCorner::Face), built(ChamferCorner::Mitre));
    assert_eq!(face.1, mitre.1);
    assert!((face.0 - mitre.0).abs() < 1e-9, "{face:?} {mitre:?}");
}

/// The references to the edges of the only body of the current state of `part` that run between the given points.
pub(crate) fn edges_between(part: &Part, ends: &[(Vec3, Vec3)]) -> Vec<Reference> {
    use pm_geometry::CurveEval;

    let state = part.current();
    let body = state.world().body(state.bodies()[0]);
    ends.iter()
        .map(|&(a, b)| {
            body.edges()
                .find(|e| {
                    let (p, q) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
                    (p.dist(a) < EPS && q.dist(b) < EPS) || (p.dist(b) < EPS && q.dist(a) < EPS)
                })
                .map(|e| Reference::new(state, e.name().expect("named").clone()).expect("the edge exists"))
                .unwrap_or_else(|| panic!("an edge from {a:?} to {b:?}"))
        })
        .collect()
}

/// `part` with the chamfer of `width` on `edges` with `corner`, regenerated: the volume after it and its faces.
fn cut_with(mut part: Part, edges: Vec<Reference>, width: f64, corner: ChamferCorner) -> (f64, usize) {
    let name = part.new_feature_name(Token::Chamfer);
    let feature = ChamferFeature::new(
        name,
        vec![ChamferSet {
            targets: edges,
            measure: equal(width),
        }],
        true,
    )
    .with_corner(corner);
    let at = part.insert(Feature::Chamfer(feature));
    part.regenerate(at).expect("the chamfer regenerates");
    let state = part.state_after(at).expect("computed");
    (volume(&part, at), state.world().body(state.bodies()[0]).faces().count())
}

/// An L of 20 · 20 with the notch of 10 · 10 cut from its corner at (20, 20), on Top, extruded by 5; the edges at the
/// corner of the lid in the notch: the concave edge up the notch and the two convex edges of the lid beside it.
pub(crate) fn notched_block() -> (Part, Vec<Reference>) {
    use crate::tests::{extrude_into, sketch_on};
    use crate::thin_tests::polygon;
    use crate::{EndCondition, ExtrudeExtent, PlaneChoice, ToolOperation};

    let mut part = Part::new(std::sync::Arc::new(crate::tests::Collect::default()));
    let corners = [
        (0.0, 0.0),
        (20.0, 0.0),
        (20.0, 10.0),
        (10.0, 10.0),
        (10.0, 20.0),
        (0.0, 20.0),
    ];
    let sketch = sketch_on(&mut part, PlaneChoice::Base(crate::BasePlane::Top), &polygon(&corners));
    extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(5.0)),
        false,
        ToolOperation::NewBody,
    )
    .expect("the L extrudes");
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let edges = edges_between(
        &part,
        &[
            (at(10.0, 10.0, 0.0), at(10.0, 10.0, 5.0)),
            (at(10.0, 10.0, 5.0), at(20.0, 10.0, 5.0)),
            (at(10.0, 10.0, 5.0), at(10.0, 20.0, 5.0)),
        ],
    );
    (part, edges)
}

/// A plate of 40 · 30 · 3 with a block of 10 · 10 standing on it from (15, 10) to (25, 20) up to 10; the edges at the
/// foot of the block at (25, 20): the convex edge up the block and the two concave edges around its foot beside it.
pub(crate) fn block_on_a_plate() -> (Part, Vec<Reference>) {
    use crate::tests::{extrude, extrude_into, rectangle, region_reference, sketch_feature, sketch_on};
    use crate::{EndCondition, ExtrudeExtent, PlaneChoice, ToolOperation};

    let mut part = Part::new(std::sync::Arc::new(crate::tests::Collect::default()));
    let (feature, _, _) = sketch_feature(&mut part, &rectangle(0.0, 0.0, 40.0, 30.0));
    part.insert(feature);
    part.regenerate(0).expect("the sketch regenerates");
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name, vec![region], 3.0));
    part.regenerate(1).expect("the plate regenerates");
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(crate::BasePlane::Top),
        &rectangle(15.0, 10.0, 10.0, 10.0),
    );
    let scope = vec![crate::tests::body_reference(&part, 1)];
    extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
        ToolOperation::Add(scope),
    )
    .expect("the block stands on the plate");
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let edges = edges_between(
        &part,
        &[
            (at(25.0, 20.0, 3.0), at(25.0, 20.0, 10.0)),
            (at(25.0, 10.0, 3.0), at(25.0, 20.0, 3.0)),
            (at(15.0, 20.0, 3.0), at(25.0, 20.0, 3.0)),
        ],
    );
    (part, edges)
}

#[test]
fn a_corner_of_one_concave_and_two_convex_chamfers_loses_the_pyramid_under_its_flat_face() {
    // The band of the concave chamfer runs through to the lid between the two convex bands under the mitre. The flat
    // face through the meetings of the contact lines takes away the pyramid over the end of that band, with its apex
    // at the meeting on the lid: the end is the trapezoid w·√2 and 3w·√2 wide and w long, of area 2√2·w², and the
    // apex lies 3w/√2 above it, 2w³.
    let w = 1.0;
    let (part, edges) = notched_block();
    let (mitre, mitre_faces) = cut_with(part, edges, w, ChamferCorner::Mitre);
    let (part, edges) = notched_block();
    let (face, faces) = cut_with(part, edges, w, ChamferCorner::Face);
    assert_eq!(faces, mitre_faces + 1, "the flat face at the corner");
    assert!((mitre - face - 2.0 * w * w * w).abs() < 1e-6, "{mitre} {face}");
}

#[test]
fn a_corner_of_two_concave_and_one_convex_chamfer_keeps_the_pyramid_under_its_flat_face() {
    // The corner of the test above with the solid and the room around it trading places: the flat face fills the
    // pyramid that the mitre leaves empty.
    let w = 1.0;
    let (part, edges) = block_on_a_plate();
    let (mitre, mitre_faces) = cut_with(part, edges, w, ChamferCorner::Mitre);
    let (part, edges) = block_on_a_plate();
    let (face, faces) = cut_with(part, edges, w, ChamferCorner::Face);
    assert_eq!(faces, mitre_faces + 1, "the flat face at the corner");
    assert!((face - mitre - 2.0 * w * w * w).abs() < 1e-6, "{mitre} {face}");
}

#[test]
fn a_new_chamfer_has_a_flat_corner_and_keeps_the_corner_it_is_given() {
    let name = Name::numbered(None, Token::Chamfer, 1);
    let sets = vec![ChamferSet {
        targets: Vec::new(),
        measure: equal(1.0),
    }];
    let feature = ChamferFeature::new(name, sets, true);
    assert_eq!(feature.corner(), ChamferCorner::Face);
    assert_eq!(ChamferCorner::default(), ChamferCorner::Face);
    let mitred = feature.clone().with_corner(ChamferCorner::Mitre);
    assert_eq!(mitred.corner(), ChamferCorner::Mitre);
    assert_eq!(mitred.with_corner(ChamferCorner::Face), feature);
    assert_eq!(
        feature
            .clone()
            .with_corner(ChamferCorner::Mitre)
            .with_size(2.0)
            .corner(),
        ChamferCorner::Mitre,
        "scaled to a size, the corner stays"
    );
}

#[test]
fn a_face_as_target_cuts_its_edges() {
    let mut block = block();
    let lid = face_reference(&block.part, 1, Token::End);
    let at = chamfer(
        &mut block.part,
        vec![ChamferSet {
            targets: vec![lid],
            measure: equal(1.0),
        }],
    )
    .expect("the chamfer regenerates");
    // Every edge of the lid: four bands with mitres at the corners, around the smaller lid and four shortened sides.
    assert_eq!(block.part.state_after(at).expect("computed").world().faces().live(), 10);
}

#[test]
fn the_numbers_of_a_measure_lie_where_they_act() {
    use crate::tests::{Collect, circle, extrude_with, sketch_on};
    use crate::{BasePlane, EndCondition, ExtrudeExtent, PlaneChoice};
    use std::sync::Arc;

    let mut cylinder = Part::new(Arc::new(Collect::default()));
    let sketch = sketch_on(&mut cylinder, PlaneChoice::Base(BasePlane::Top), &circle(0.0, 0.0, 6.0));
    extrude_with(
        &mut cylinder,
        sketch,
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
    )
    .expect("a cylinder");
    // The line runs at unit speed. The circle runs at its radius per radian.
    for part in [&block().part, &cylinder] {
        check_measure_locations(part);
    }
}

/// Check offset and angle marks on the right-angled rim of the top Face.
fn check_measure_locations(part: &Part) {
    let edge = top_edge(part);
    let locate = |measure| {
        let name = Name::numbered(None, Token::Chamfer, 1);
        let targets = vec![edge.clone()];
        Feature::Chamfer(ChamferFeature::new(name, vec![ChamferSet { targets, measure }], true))
            .parameter_locations(part.current())
            .expect("the edge resolves")
    };
    let of = |locations: &[crate::ParameterLocation]| -> Vec<FeatureParameter> {
        locations.iter().map(|l| l.parameter).collect()
    };
    let equal_at = locate(equal(1.0));
    assert_eq!(of(&equal_at), [FeatureParameter::ChamferFirst(0)]);
    let two = |flip| ChamferMeasure::TwoOffsets {
        first: 1.0,
        second: 2.0,
        flip,
    };
    let plain = locate(two(false));
    assert_eq!(
        of(&plain),
        [FeatureParameter::ChamferFirst(0), FeatureParameter::ChamferSecond(0)]
    );
    for location in &plain {
        let mark = &location.geometry;
        assert!((mark.point(2.0).dist(mark.point(0.0)) - 2.0).abs() < EPS);
    }
    // Flipping moves the marks to the other support.
    let flipped = locate(two(true));
    assert!((plain[0].geometry.point(1.0) - flipped[1].geometry.point(1.0)).length() < EPS);
    assert!((plain[1].geometry.point(1.0) - flipped[0].geometry.point(1.0)).length() < EPS);
    // The angle goes round the contact on the support: at 0 it lies at the edge, at a right angle above its contact.
    let measure = ChamferMeasure::OffsetAngle {
        width: 2.0,
        angle: FRAC_PI_6,
        flip: false,
    };
    let angled = locate(measure);
    assert_eq!(
        of(&angled),
        [FeatureParameter::ChamferFirst(0), FeatureParameter::ChamferAngle(0)]
    );
    let contact = angled[0].geometry.point(2.0);
    let edge_point = angled[0].geometry.point(0.0);
    assert!((angled[1].geometry.point(0.0) - edge_point).length() < 1e-9);
    let up = angled[1].geometry.point(FRAC_PI_2);
    assert!(((up - contact).length() - 2.0).abs() < 1e-9);
}

#[test]
fn a_rib_exactly_twice_as_wide_as_the_chamfer_comes_to_a_ridge() {
    use pm_geometry::CurveEval;

    use crate::tests::{extrude, rectangle, region_reference, sketch_feature};

    let mut part = Part::new(std::sync::Arc::new(crate::tests::Collect::default()));
    let (feature, _, _) = sketch_feature(&mut part, &rectangle(0.0, 0.0, 20.0, 10.0));
    part.insert(feature);
    part.regenerate(0).expect("the sketch regenerates");
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name, vec![region], 12.0));
    part.regenerate(1).expect("the extrusion regenerates");
    let state = part.current();
    let long_edges_of_the_lid: Vec<Reference> = state
        .world()
        .body(state.bodies()[0])
        .edges()
        .filter(|e| {
            let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
            (a.z - 12.0).abs() < EPS && (b.z - 12.0).abs() < EPS && (a.dist(b) - 20.0).abs() < EPS
        })
        .map(|e| Reference::new(state, e.name().expect("named").clone()).expect("the edge exists"))
        .collect();
    assert_eq!(long_edges_of_the_lid.len(), 2);
    let at = chamfer(
        &mut part,
        vec![ChamferSet {
            targets: long_edges_of_the_lid,
            measure: equal(5.0),
        }],
    )
    .expect("the chords meet on the middle of the lid");
    // Two triangles of 5 · 5 / 2 over a length of 20 off a block of 20 · 10 · 12.
    assert!((volume(&part, at) - 1900.0).abs() < 1e-6);
    let state = part.state_after(at).expect("computed");
    assert_eq!(
        state.world().body(state.bodies()[0]).faces().count(),
        7,
        "no lid is left: two chords, two sides, two ends and the bottom"
    );
}

/// A plate of 40 · 30 · 3 with a block of 10 · 30 · 10 standing on it from x = 15 to 25 and reaching 10 beyond its
/// front at y = 0; the part and the edge along the top of the front of the plate left of the block, which ends at the
/// side of the block.
fn plate_with_a_block() -> (Part, Reference) {
    use pm_geometry::CurveEval;

    use crate::tests::{extrude, extrude_into, rectangle, region_reference, sketch_feature, sketch_on};
    use crate::{EndCondition, ExtrudeExtent, PlaneChoice, ToolOperation};

    let mut part = Part::new(std::sync::Arc::new(crate::tests::Collect::default()));
    let (feature, _, _) = sketch_feature(&mut part, &rectangle(0.0, 0.0, 40.0, 30.0));
    part.insert(feature);
    part.regenerate(0).expect("the sketch regenerates");
    let region = region_reference(&part, 0, 0);
    let name = part.new_feature_name(Token::Extrude);
    part.insert(extrude(name, vec![region], 3.0));
    part.regenerate(1).expect("the plate regenerates");
    let sketch = sketch_on(
        &mut part,
        PlaneChoice::Base(crate::BasePlane::Top),
        &rectangle(15.0, -10.0, 10.0, 30.0),
    );
    let scope = vec![crate::tests::body_reference(&part, 1)];
    extrude_into(
        &mut part,
        sketch,
        &[0],
        ExtrudeExtent::OneSide(EndCondition::Blind(10.0)),
        false,
        ToolOperation::Add(scope),
    )
    .expect("the block stands on the plate");
    let state = part.current();
    let edge = state
        .world()
        .body(state.bodies()[0])
        .edges()
        .find(|e| {
            let (a, b) = (e.curve().eval(e.t0()), e.curve().eval(e.t1()));
            [a, b].iter().all(|p| p.y.abs() < EPS && (p.z - 3.0).abs() < EPS) && a.x.min(b.x) < 1.0
        })
        .map(|e| Reference::new(state, e.name().expect("named").clone()).expect("the edge exists"))
        .expect("the top edge of the front left of the block");
    (part, edge)
}

#[test]
fn a_chamfer_wider_than_its_plate_is_thick_lets_the_wall_it_ends_at_grow_down_to_the_bottom() {
    // The cross section of the plate loses the trapezoid between the front, the top up to 5 behind the front, the
    // chord down to 2 behind the front on the bottom, and the bottom: (2 + 5) / 2 · 3 = 10.5, over the 15 of the edge.
    // The plate holds 40 · 30 · 3 = 3600 and the block 10 · 30 · 10 = 3000 less the 10 · 20 · 3 = 600 inside the plate.
    let (mut part, edge) = plate_with_a_block();
    let at = chamfer(
        &mut part,
        vec![ChamferSet {
            targets: vec![edge],
            measure: equal(5.0),
        }],
    )
    .expect("the side of the block grows down into the notch");
    assert!((volume(&part, at) - (3600.0 + 2400.0 - 10.5 * 15.0)).abs() < 1e-6);
}

#[test]
fn a_chamfer_narrower_than_its_plate_is_thick_ends_at_the_wall_as_the_wider_one() {
    // The special case of the test above without the notch: the chord of 2 runs from the top down the front, a
    // triangle of 2 · 2 / 2 over the 15 of the edge, against the same rule of the wall that grows.
    let (mut part, edge) = plate_with_a_block();
    let at = chamfer(
        &mut part,
        vec![ChamferSet {
            targets: vec![edge],
            measure: equal(2.0),
        }],
    )
    .expect("the side of the block grows into the triangle");
    assert!((volume(&part, at) - (3600.0 + 2400.0 - 2.0 * 15.0)).abs() < 1e-6);
}

#[test]
fn a_measure_scaled_to_a_size_keeps_its_kind_its_ratio_its_angle_and_its_side() {
    assert_eq!(equal(1.0).with_size(2.5), equal(2.5));
    let offsets = ChamferMeasure::TwoOffsets {
        first: 2.0,
        second: 3.0,
        flip: true,
    };
    assert_eq!(
        offsets.with_size(4.0),
        ChamferMeasure::TwoOffsets {
            first: 4.0,
            second: 6.0,
            flip: true,
        }
    );
    let angle = ChamferMeasure::OffsetAngle {
        width: 1.0,
        angle: FRAC_PI_6,
        flip: true,
    };
    assert_eq!(
        angle.with_size(2.0),
        ChamferMeasure::OffsetAngle {
            width: 2.0,
            angle: FRAC_PI_6,
            flip: true,
        }
    );
    // Scaled offsets are the offsets of the scaled measure: the conversion is linear in the lengths.
    let [l, r] = offsets.offsets(FRAC_PI_2).expect("a right angle fits");
    let [l2, r2] = offsets.with_size(4.0).offsets(FRAC_PI_2).expect("a right angle fits");
    assert!((l2 - 2.0 * l).abs() < EPS && (r2 - 2.0 * r).abs() < EPS);
}

#[test]
fn a_chamfer_scaled_to_a_size_changes_every_set_and_keeps_the_rest() {
    let set_of = |w: f64| ChamferSet {
        targets: Vec::new(),
        measure: equal(w),
    };
    let name = Name::numbered(None, Token::Chamfer, 1);
    let feature = ChamferFeature::new(name.clone(), vec![set_of(1.0), set_of(2.0)], false);
    let scaled = feature.with_size(3.0);
    assert!(scaled.sets().iter().all(|s| s.measure == equal(3.0)));
    assert!(!scaled.propagate());
    assert_eq!(scaled.header().name(), &name);
}
