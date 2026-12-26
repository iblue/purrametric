//! Tests of the operations on the shape: Transform with soft selection, Slide, Smooth, Flatten, Straighten, Circularize
//! and Set Position.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};
use std::sync::Arc;

use pm_geometry::{Frame, Line};
use pm_numerics::{Vec3, atan2, cos, sin, sqrt};

use crate::ops_test_support::{apply, counts, edge_between, fails, numbers_of, plane_through, snapshot};
use crate::test_support::{grid, grid_with};
use crate::{
    Cage, CageError, CageOp, CageVertexId, CircularizeParameters, Coordinate, CreaseParameters, Element, Elements,
    Falloff, FlattenParameters, FreezeParameters, Motion, Parameter, Reach, SMOOTH_STEPS_MAX, SetPositionParameters,
    SlideParameters, SlideTarget, SmoothParameters, SoftSelection, StraightenParameters, TransformParameters,
    TransformSpace,
};

fn vertex(cage: &Cage, number: u32) -> CageVertexId {
    cage.vertex_by_number(number).expect("a vertex with this number")
}

fn position(cage: &Cage, number: u32) -> Vec3 {
    cage.vertex(vertex(cage, number)).position()
}

fn near(a: Vec3, b: Vec3) -> bool {
    a.dist(b) < 1e-12
}

fn select(cage: &Cage, numbers: &[u32]) -> Elements {
    Elements {
        vertices: numbers.iter().map(|&n| vertex(cage, n)).collect(),
        ..Elements::default()
    }
}

fn shift(by: Vec3) -> Motion {
    Motion::Translation { offset: by }
}

fn transform(elements: Elements, motion: Motion, soft: Option<SoftSelection>) -> CageOp {
    CageOp::Transform(TransformParameters {
        elements,
        motion,
        soft,
        space: TransformSpace::World,
    })
}

fn soft(reach: Reach, falloff: Falloff) -> Option<SoftSelection> {
    Some(SoftSelection { reach, falloff })
}

/// A strip of four quads along x, one wide: the bottom row has the vertices 1 to 5 at x = 0 to 4, the top row 6 to 10.
fn strip() -> Cage {
    grid(4, 1, |_, _| 0.0)
}

// ---------------------------------------------------------------------------------------------------------------------
// Transform

#[test]
fn a_transform_moves_the_vertices_of_the_selection_and_nothing_else() {
    let cage = grid(2, 2, |_, _| 0.0);
    let before = Arc::clone(cage.topology());
    let face = Elements {
        faces: vec![cage.face_by_number(1).expect("a face")],
        ..Elements::default()
    };
    let applied = apply(&cage, transform(face.clone(), shift(Vec3::new(0.0, 0.0, 2.0)), None));
    for number in 1..=9 {
        let expected = if [1, 2, 4, 5].contains(&number) { 2.0 } else { 0.0 };
        assert_eq!(position(&applied.cage, number).z, expected, "{number}");
    }
    assert_eq!(applied.selection, face);
    assert!(
        Arc::ptr_eq(&before, applied.cage.topology()),
        "the index of the topology is kept"
    );
    assert_eq!(counts(&applied.cage), counts(&cage));
}

#[test]
fn a_transform_takes_the_ends_of_edges_and_a_rotation_turns_about_its_axis() {
    let cage = grid(2, 2, |_, _| 0.0);
    let edge = edge_between(&cage, vertex(&cage, 2), vertex(&cage, 3));
    let turn = Motion::Rotation {
        pivot: Vec3::new(1.0, 0.0, 0.0),
        axis: Vec3::Z,
        angle: FRAC_PI_2,
    };
    let elements = Elements {
        edges: vec![edge],
        ..Elements::default()
    };
    let applied = apply(&cage, transform(elements, turn, None));
    assert!(
        near(position(&applied.cage, 2), Vec3::new(1.0, 0.0, 0.0)),
        "the pivot stays"
    );
    assert!(near(position(&applied.cage, 3), Vec3::new(1.0, 1.0, 0.0)));
    assert!(near(position(&applied.cage, 1), Vec3::ZERO));
}

#[test]
fn a_scaling_stretches_along_the_axes_of_its_frame_about_its_origin() {
    let cage = grid(2, 1, |_, _| 0.0);
    let frame = Frame::new(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::X).expect("a frame");
    let stretch = Motion::Scaling {
        frame,
        factors: [3.0, 2.0, 1.0],
    };
    let everything = Elements {
        vertices: cage.vertices().map(|(id, _)| id).collect(),
        ..Elements::default()
    };
    let applied = apply(&cage, transform(everything, stretch, None));
    assert!(near(position(&applied.cage, 1), Vec3::new(-2.0, 0.0, 0.0)));
    assert!(near(position(&applied.cage, 2), Vec3::new(1.0, 0.0, 0.0)));
    assert!(near(position(&applied.cage, 6), Vec3::new(4.0, 2.0, 0.0)));
}

#[test]
fn a_soft_selection_moves_the_neighbours_by_the_weight_along_the_edges_of_the_cage() {
    let cage = strip();
    let up = shift(Vec3::new(0.0, 0.0, 1.0));
    // Reach of two lengths, linear: the vertices one edge away follow by a half; two edges away is the end of the reach,
    // also for the vertex above the second one, whose distance along the edges is 2 and not the √2 of the diagonal.
    let applied = apply(
        &cage,
        transform(select(&cage, &[1]), up, soft(Reach::Length(2.0), Falloff::Linear)),
    );
    let z: Vec<f64> = (1..=10).map(|n| position(&applied.cage, n).z).collect();
    assert_eq!(z, vec![1.0, 0.5, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0]);
}

#[test]
fn the_three_falloffs_have_their_weights_at_half_the_reach() {
    let cage = strip();
    let up = shift(Vec3::new(0.0, 0.0, 1.0));
    for (falloff, weight) in [
        (Falloff::Linear, 0.5),
        (Falloff::Smooth, 1.0 - 3.0 * 0.25 + 2.0 * 0.125),
        (Falloff::Bulge, sqrt(0.75)),
    ] {
        let applied = apply(
            &cage,
            transform(select(&cage, &[1]), up, soft(Reach::Length(2.0), falloff)),
        );
        assert!((position(&applied.cage, 2).z - weight).abs() < 1e-12, "{falloff:?}");
    }
}

#[test]
fn a_soft_selection_by_rings_reaches_that_many_edges() {
    let cage = strip();
    let up = shift(Vec3::new(0.0, 0.0, 1.0));
    let applied = apply(
        &cage,
        transform(select(&cage, &[1]), up, soft(Reach::Rings(2), Falloff::Linear)),
    );
    let z: Vec<f64> = (1..=10).map(|n| position(&applied.cage, n).z).collect();
    // Two rings follow; the ring after them has the weight 0. The weights are those of the fractions 1/3 and 2/3.
    let (first, second) = (2.0 / 3.0, 1.0 / 3.0);
    for (got, expected) in z
        .iter()
        .zip([1.0, first, second, 0.0, 0.0, first, second, 0.0, 0.0, 0.0])
    {
        assert!((got - expected).abs() < 1e-12, "{z:?}");
    }
}

#[test]
fn a_soft_selection_weights_a_rotation_by_the_angle_and_a_scaling_by_the_factor() {
    let cage = strip();
    let half = soft(Reach::Length(2.0), Falloff::Linear);
    let turn = Motion::Rotation {
        pivot: Vec3::ZERO,
        axis: Vec3::Z,
        angle: FRAC_PI_2,
    };
    let applied = apply(&cage, transform(select(&cage, &[1]), turn, half));
    // The vertex at (1, 0) has the weight 1/2: it turns by an eighth of a turn.
    assert!(near(
        position(&applied.cage, 2),
        Vec3::new(cos(FRAC_PI_4), sin(FRAC_PI_4), 0.0)
    ));
    let stretch = Motion::Scaling {
        frame: Frame::WORLD,
        factors: [3.0, 1.0, 1.0],
    };
    let applied = apply(&cage, transform(select(&cage, &[1]), stretch, half));
    // The factor of the neighbour is 1 + 1/2 · (3 − 1) = 2; the selected vertex at the pivot does not move.
    assert!(near(position(&applied.cage, 2), Vec3::new(2.0, 0.0, 0.0)));
    assert!(near(position(&applied.cage, 1), Vec3::ZERO));
}

#[test]
fn a_transform_refuses_an_empty_selection_a_wrong_motion_a_wrong_reach_and_a_vertex_out_of_the_model() {
    let cage = strip();
    let up = shift(Vec3::Z);
    assert_eq!(
        fails(&cage, transform(Elements::default(), up, None)),
        CageError::TooFewElements { needed: 1 }
    );
    let bad = shift(Vec3::new(f64::NAN, 0.0, 0.0));
    assert_eq!(
        fails(&cage, transform(select(&cage, &[1]), bad, None)),
        CageError::ValueOutOfRange(Parameter::Motion)
    );
    for reach in [0.0, -1.0, f64::NAN, 1e-9] {
        assert_eq!(
            fails(
                &cage,
                transform(select(&cage, &[1]), up, soft(Reach::Length(reach), Falloff::Smooth))
            ),
            CageError::SizeNotPositive(Parameter::Reach),
            "{reach}"
        );
    }
    assert_eq!(
        fails(
            &cage,
            transform(select(&cage, &[1]), up, soft(Reach::Rings(0), Falloff::Smooth))
        ),
        CageError::CountOutOfRange(Parameter::Reach)
    );
    let far = shift(Vec3::new(1e30, 0.0, 0.0));
    assert!(matches!(
        fails(&cage, transform(select(&cage, &[1]), far, None)),
        CageError::PositionOutsideModel(_)
    ));
}

#[test]
fn a_frozen_vertex_does_not_move_when_it_follows_a_soft_selection() {
    let cage = strip();
    let frozen = apply(
        &cage,
        CageOp::Freeze(FreezeParameters {
            vertices: vec![vertex(&cage, 2)],
        }),
    )
    .cage;
    let up = shift(Vec3::Z);
    let with = apply(
        &frozen,
        transform(select(&cage, &[1]), up, soft(Reach::Length(2.0), Falloff::Linear)),
    );
    let without = apply(
        &cage,
        transform(select(&cage, &[1]), up, soft(Reach::Length(2.0), Falloff::Linear)),
    );
    assert_eq!(position(&with.cage, 2), Vec3::X);
    for number in [1, 3, 4, 5, 6, 7, 8, 9, 10] {
        assert_eq!(
            position(&with.cage, number),
            position(&without.cage, number),
            "{number}"
        );
    }
}

#[test]
fn the_falloffs_are_one_at_the_selection_zero_at_the_reach_and_fall_in_between() {
    for falloff in [Falloff::Linear, Falloff::Smooth, Falloff::Bulge] {
        assert_eq!(falloff.weight(0.0), 1.0);
        assert!(falloff.weight(1.0).abs() < 1e-15);
        let mut last = 1.0;
        for k in 1..=10 {
            let weight = falloff.weight(f64::from(k) / 10.0);
            assert!(weight < last, "{falloff:?} {k}");
            last = weight;
        }
    }
}

#[test]
fn the_weights_of_a_soft_selection_list_the_selected_vertices_and_those_within_the_reach() {
    let cage = strip();
    let weights = cage
        .soft_weights(
            &[vertex(&cage, 3)],
            &SoftSelection {
                reach: Reach::Length(1.5),
                falloff: Falloff::Linear,
            },
        )
        .expect("a reach");
    let numbers: Vec<u32> = weights.iter().map(|(v, _)| cage.vertex(*v).number()).collect();
    assert_eq!(numbers, vec![2, 3, 4, 8]);
    assert!(weights.iter().all(|&(v, w)| if cage.vertex(v).number() == 3 {
        w == 1.0
    } else {
        (w - 1.0 / 3.0).abs() < 1e-12
    }));
}

#[test]
fn the_shares_of_a_transform_are_those_by_which_it_moves_the_vertices() {
    let cage = strip();
    let frozen = apply(
        &cage,
        CageOp::Freeze(FreezeParameters {
            vertices: vec![vertex(&cage, 2)],
        }),
    )
    .cage;
    let chosen = select(&frozen, &[1]);
    let falling = soft(Reach::Length(3.0), Falloff::Smooth);
    for soft in [falling, None] {
        let shares = frozen
            .transform_weights(&chosen, &[], soft.as_ref())
            .expect("a selection");
        let moved = apply(&frozen, transform(chosen.clone(), shift(Vec3::Z), soft)).cage;
        for (id, after) in moved.vertices() {
            let share = shares.iter().find(|&&(v, _)| v == id).map_or(0.0, |&(_, w)| w);
            assert!((after.position().z - share).abs() < 1e-12, "{}", after.number());
        }
        assert!(shares.iter().all(|&(v, _)| v != vertex(&frozen, 2)), "frozen");
        assert!(shares.is_sorted_by_key(|&(v, _)| v));
    }
}

#[test]
fn the_shares_of_a_transform_refuse_what_the_transform_refuses() {
    let cage = strip();
    assert_eq!(
        cage.transform_weights(&Elements::default(), &[], None),
        Err(CageError::TooFewElements { needed: 1 })
    );
    assert_eq!(
        cage.transform_weights(
            &select(&cage, &[1]),
            &[],
            soft(Reach::Rings(0), Falloff::Smooth).as_ref()
        ),
        Err(CageError::CountOutOfRange(Parameter::Reach))
    );
    assert_eq!(
        cage.transform_weights(&select(&cage, &[1]), &[1], None),
        Err(CageError::NoSuchImage(Element::Vertex(vertex(&cage, 1))))
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Slide

fn slide(target: SlideTarget, ratio: f64) -> CageOp {
    CageOp::Slide(SlideParameters { target, ratio })
}

fn chain(cage: &Cage, numbers: &[u32]) -> SlideTarget {
    SlideTarget::Chain(numbers.iter().map(|&n| vertex(cage, n)).collect())
}

#[test]
fn a_chain_slides_to_its_left_for_a_positive_ratio_and_to_its_right_for_a_negative_one() {
    // Row 1 of a grid of 3 by 3 faces: the vertices 5 to 8, at y = 1, with the faces on both sides.
    let cage = grid(3, 3, |_, _| 0.0);
    let up = apply(&cage, slide(chain(&cage, &[5, 6, 7, 8]), 0.5));
    let down = apply(&cage, slide(chain(&cage, &[5, 6, 7, 8]), -0.5));
    for (k, number) in [5, 6, 7, 8].into_iter().enumerate() {
        let x = k as f64;
        assert!(near(position(&up.cage, number), Vec3::new(x, 1.5, 0.0)), "{number}");
        assert!(near(position(&down.cage, number), Vec3::new(x, 0.5, 0.0)), "{number}");
    }
    // The chain the other way round has the other sides.
    let reversed = apply(&cage, slide(chain(&cage, &[8, 7, 6, 5]), 0.5));
    assert!(near(position(&reversed.cage, 6), Vec3::new(1.0, 0.5, 0.0)));
    assert_eq!(up.selection.vertices.len(), 4);
    assert_untouched_positions(&cage, &up.cage, &[5, 6, 7, 8]);
}

fn assert_untouched_positions(before: &Cage, after: &Cage, moved: &[u32]) {
    for (id, v) in before.vertices() {
        if !moved.contains(&v.number()) {
            assert_eq!(after.vertex(id).position(), v.position(), "{}", v.number());
        }
    }
}

#[test]
fn a_chain_on_the_boundary_slides_inward_and_not_outward() {
    let cage = grid(3, 3, |_, _| 0.0);
    let bottom = chain(&cage, &[1, 2, 3, 4]);
    let inward = apply(&cage, slide(bottom.clone(), 1.0));
    assert!(near(position(&inward.cage, 2), Vec3::new(1.0, 1.0, 0.0)));
    // There is no face below the chain.
    assert_eq!(
        fails(&cage, slide(bottom, -0.5)),
        CageError::NoCrossingEdge(vertex(&cage, 1))
    );
}

#[test]
fn a_vertex_slides_along_its_edge_by_the_ratio_and_a_negative_ratio_goes_away_from_the_other_end() {
    let cage = grid(3, 3, |_, _| 0.0);
    let (v, e) = (
        vertex(&cage, 6),
        edge_between(&cage, vertex(&cage, 6), vertex(&cage, 7)),
    );
    let toward = apply(&cage, slide(SlideTarget::Vertex { vertex: v, edge: e }, 0.25));
    assert!(near(position(&toward.cage, 6), Vec3::new(1.25, 1.0, 0.0)));
    let away = apply(&cage, slide(SlideTarget::Vertex { vertex: v, edge: e }, -0.5));
    assert!(near(position(&away.cage, 6), Vec3::new(0.5, 1.0, 0.0)));
    assert_eq!(toward.selection.vertices, vec![v]);
}

#[test]
fn a_slide_by_nothing_changes_nothing_and_a_wrong_slide_is_refused() {
    let cage = grid(3, 3, |_, _| 0.0);
    let v = |n: u32| vertex(&cage, n);
    assert_eq!(
        snapshot(&apply(&cage, slide(chain(&cage, &[5, 6]), 0.0)).cage),
        snapshot(&cage)
    );
    assert_eq!(
        fails(&cage, slide(chain(&cage, &[5, 6]), 1.5)),
        CageError::ValueOutOfRange(Parameter::Ratio)
    );
    assert_eq!(
        fails(&cage, slide(chain(&cage, &[5, 6]), f64::NAN)),
        CageError::ValueOutOfRange(Parameter::Ratio)
    );
    assert_eq!(
        fails(&cage, slide(chain(&cage, &[5]), 0.5)),
        CageError::TooFewElements { needed: 2 }
    );
    assert_eq!(
        fails(&cage, slide(chain(&cage, &[5, 7]), 0.5)),
        CageError::NotAChain { from: v(5), to: v(7) }
    );
    assert_eq!(
        fails(&cage, slide(chain(&cage, &[5, 6, 5]), 0.5)),
        CageError::RepeatedVertex(v(5))
    );
    let e = edge_between(&cage, v(6), v(7));
    assert_eq!(
        fails(&cage, slide(SlideTarget::Vertex { vertex: v(5), edge: e }, 0.5)),
        CageError::VertexNotOnEdge { vertex: v(5), edge: e }
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Smooth

fn smooth(numbers: &[u32], cage: &Cage, strength: f64, steps: u32) -> CageOp {
    CageOp::Smooth(SmoothParameters {
        vertices: numbers.iter().map(|&n| vertex(cage, n)).collect(),
        strength,
        steps,
    })
}

/// A grid of 4 by 4 faces whose vertices have the heights given in `heights` for the vertices by number.
fn bumpy(heights: &[(u32, f64)]) -> Cage {
    grid_with(4, 4, |i, j| {
        let number = (j * 5 + i + 1) as u32;
        let z = heights.iter().find(|(n, _)| *n == number).map_or(0.0, |(_, z)| *z);
        Vec3::new(i as f64, j as f64, z)
    })
}

#[test]
fn a_smoothing_step_moves_a_vertex_by_the_strength_toward_the_average_of_its_neighbours() {
    // The middle vertex (number 13) is lifted by 1.
    let cage = bumpy(&[(13, 1.0)]);
    assert_eq!(position(&apply(&cage, smooth(&[13], &cage, 1.0, 1)).cage, 13).z, 0.0);
    assert_eq!(position(&apply(&cage, smooth(&[13], &cage, 0.5, 1)).cage, 13).z, 0.5);
    // Two steps of a half: the neighbours are not selected and stay, so the height is halved twice.
    assert_eq!(position(&apply(&cage, smooth(&[13], &cage, 0.5, 2)).cage, 13).z, 0.25);
    let applied = apply(&cage, smooth(&[13], &cage, 1.0, 1));
    assert_untouched_positions(&cage, &applied.cage, &[13]);
}

#[test]
fn the_steps_of_a_smoothing_average_the_positions_the_neighbours_had_at_the_start_of_the_step() {
    let cage = bumpy(&[(12, 1.0), (13, 1.0), (14, 1.0)]);
    let all: Vec<u32> = (1..=25).collect();
    let forward = apply(&cage, smooth(&all, &cage, 1.0, 1));
    let mut backwards = all.clone();
    backwards.reverse();
    let reversed = apply(&cage, smooth(&backwards, &cage, 1.0, 1));
    // Independent of the order of the list: every vertex looks at the cage as it was.
    assert_eq!(snapshot(&forward.cage), snapshot(&reversed.cage));
    // The vertex 13 has the neighbours 8 and 18 (at 0) and 12 and 14 (at 1): the average is a half.
    assert_eq!(position(&forward.cage, 13).z, 0.5);
}

#[test]
fn a_vertex_on_the_boundary_or_a_crease_uses_its_two_neighbours_on_it_and_a_corner_stays() {
    // The vertex 3 is on the bottom side with the neighbours 2 and 4 along it, and 8 inward: only the first two count.
    let cage = bumpy(&[(3, 1.0), (1, 1.0), (13, 1.0), (8, 5.0), (18, 5.0)]);
    let smoothed = apply(&cage, smooth(&[1, 3, 13], &cage, 1.0, 1)).cage;
    assert_eq!(position(&smoothed, 3).z, 0.0);
    assert_eq!(position(&smoothed, 1), position(&cage, 1), "a corner stays");
    // The vertex 13 is no crease yet: its four neighbours are 8, 18 (at 5) and 12, 14 (at 0).
    assert_eq!(position(&smoothed, 13).z, 2.5);
    // With the horizontal edges at it creased it slides along the crease and looks at 12 and 14 only.
    let e12 = edge_between(&cage, vertex(&cage, 12), vertex(&cage, 13));
    let e14 = edge_between(&cage, vertex(&cage, 13), vertex(&cage, 14));
    let creased = apply(
        &cage,
        CageOp::Crease(CreaseParameters {
            edges: vec![e12, e14],
            vertices: vec![],
        }),
    )
    .cage;
    let along = apply(&creased, smooth(&[13], &creased, 1.0, 1)).cage;
    assert_eq!(position(&along, 13).z, 0.0);
}

#[test]
fn a_dart_is_smoothed_with_all_its_neighbours_and_a_tagged_corner_stays() {
    let cage = bumpy(&[(13, 1.0), (8, 5.0), (18, 5.0)]);
    // One creased edge ends at the vertex 13: a dart, which is no crease and has no two neighbours to keep to.
    let e12 = edge_between(&cage, vertex(&cage, 12), vertex(&cage, 13));
    let dart = apply(
        &cage,
        CageOp::Crease(CreaseParameters {
            edges: vec![e12],
            vertices: vec![],
        }),
    )
    .cage;
    assert_eq!(position(&apply(&dart, smooth(&[13], &dart, 1.0, 1)).cage, 13).z, 2.5);
    // A corner tag keeps the vertex where it is.
    let corner = apply(
        &cage,
        CageOp::Crease(CreaseParameters {
            edges: vec![],
            vertices: vec![vertex(&cage, 13)],
        }),
    )
    .cage;
    assert_eq!(
        position(&apply(&corner, smooth(&[13], &corner, 1.0, 3)).cage, 13).z,
        1.0
    );
}

#[test]
fn a_smoothing_with_a_wrong_strength_or_number_of_steps_or_without_vertices_is_refused() {
    let cage = bumpy(&[]);
    for strength in [0.0, -0.5, 1.5, f64::NAN] {
        assert_eq!(
            fails(&cage, smooth(&[13], &cage, strength, 1)),
            CageError::ValueOutOfRange(Parameter::Strength),
            "{strength}"
        );
    }
    for steps in [0, SMOOTH_STEPS_MAX + 1] {
        assert_eq!(
            fails(&cage, smooth(&[13], &cage, 1.0, steps)),
            CageError::CountOutOfRange(Parameter::Steps)
        );
    }
    assert_eq!(
        fails(&cage, smooth(&[], &cage, 1.0, 1)),
        CageError::TooFewElements { needed: 1 }
    );
    assert!(
        apply(&cage, smooth(&[13], &cage, 1.0, SMOOTH_STEPS_MAX))
            .cage
            .check()
            .is_ok()
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Flatten and Straighten

fn flatten(numbers: &[u32], cage: &Cage, plane: Option<pm_geometry::Plane>) -> CageOp {
    CageOp::Flatten(FlattenParameters {
        vertices: numbers.iter().map(|&n| vertex(cage, n)).collect(),
        plane,
    })
}

fn straighten(numbers: &[u32], cage: &Cage, line: Option<Line>) -> CageOp {
    CageOp::Straighten(StraightenParameters {
        vertices: numbers.iter().map(|&n| vertex(cage, n)).collect(),
        line,
    })
}

/// The distance of a point from the plane through three points.
fn off_plane(a: Vec3, b: Vec3, c: Vec3, p: Vec3) -> f64 {
    let normal = (b - a).cross(c - a).normalized().expect("three points off a line");
    (p - a).dot(normal).abs()
}

#[test]
fn flattening_onto_a_given_plane_projects_along_its_normal() {
    let cage = bumpy(&[(13, 2.0), (7, -1.0)]);
    let plane = plane_through(Vec3::new(0.0, 0.0, 5.0), Vec3::Z);
    let all: Vec<u32> = (1..=25).collect();
    let flat = apply(&cage, flatten(&all, &cage, Some(plane))).cage;
    for number in 1..=25 {
        let (before, after) = (position(&cage, number), position(&flat, number));
        assert_eq!((after.x, after.y, after.z), (before.x, before.y, 5.0), "{number}");
    }
    // A vertex on its own is projected onto a given plane too.
    let one = apply(&cage, flatten(&[13], &cage, Some(plane))).cage;
    assert_eq!(position(&one, 13), Vec3::new(2.0, 2.0, 5.0));
}

#[test]
fn flattening_by_the_best_fit_leaves_a_plane_alone_and_makes_other_points_coplanar_about_their_centroid() {
    let tilted = grid(3, 3, |i, j| 0.1 * i as f64 + 0.2 * j as f64);
    let all: Vec<u32> = (1..=16).collect();
    let same = apply(&tilted, flatten(&all, &tilted, None)).cage;
    for number in 1..=16 {
        assert!(near(position(&same, number), position(&tilted, number)), "{number}");
    }
    let lifted = grid(3, 3, |i, j| {
        0.1 * i as f64 + 0.2 * j as f64 + if (i, j) == (1, 2) { 0.9 } else { 0.0 }
    });
    let flat = apply(&lifted, flatten(&all, &lifted, None)).cage;
    let [a, b, c] = [1, 4, 13].map(|n| position(&flat, n));
    for number in 1..=16 {
        assert!(off_plane(a, b, c, position(&flat, number)) < 1e-12, "{number}");
    }
    let centroid = |cage: &Cage| Vec3::centroid((1..=16).map(|n| position(cage, n)));
    assert!(near(centroid(&flat), centroid(&lifted)));
}

#[test]
fn a_best_fit_plane_needs_points_that_decide_it() {
    let cage = bumpy(&[]);
    for numbers in [vec![13], vec![13, 14], vec![1, 2, 3], vec![13, 13]] {
        assert_eq!(
            fails(&cage, flatten(&numbers, &cage, None)),
            CageError::DegenerateFit,
            "{numbers:?}"
        );
    }
    assert_eq!(
        fails(&cage, flatten(&[], &cage, None)),
        CageError::TooFewElements { needed: 1 }
    );
}

#[test]
fn straightening_projects_onto_a_given_line_and_best_fit_gives_the_line_through_the_centroid() {
    let wobbly = grid(3, 1, |i, _| [0.0, 0.1, -0.1, 0.0][i]);
    let row = [1, 2, 3, 4];
    let line = Line::new(Vec3::new(0.0, 0.0, 0.5), Vec3::X);
    let onto = apply(&wobbly, straighten(&row, &wobbly, Some(line))).cage;
    for number in row {
        assert_eq!(position(&onto, number).z, 0.5);
        assert_eq!(position(&onto, number).x, position(&wobbly, number).x);
    }
    let fitted = apply(&wobbly, straighten(&row, &wobbly, None)).cage;
    let [a, b] = [position(&fitted, 1), position(&fitted, 4)];
    let direction = (b - a).normalized().expect("two points");
    for number in row {
        let p = position(&fitted, number);
        assert!((p - a).cross(direction).length() < 1e-12, "{number}");
    }
    assert!(direction.cross(Vec3::X).length() < 0.1);
    let centroid = |cage: &Cage| Vec3::centroid(row.map(|n| position(cage, n)));
    assert!(near(centroid(&fitted), centroid(&wobbly)));
    assert_untouched_positions(&wobbly, &fitted, &row);
}

#[test]
fn a_best_fit_line_needs_points_that_decide_it() {
    let cage = grid(1, 1, |_, _| 0.0);
    // The corners of a square spread equally in two directions; a vertex alone spreads in none.
    assert_eq!(
        fails(&cage, straighten(&[1, 2, 3, 4], &cage, None)),
        CageError::DegenerateFit
    );
    assert_eq!(fails(&cage, straighten(&[1], &cage, None)), CageError::DegenerateFit);
    assert_eq!(
        fails(&cage, straighten(&[], &cage, None)),
        CageError::TooFewElements { needed: 1 }
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Circularize

fn circularize(cage: &Cage, numbers: &[u32], radius: Option<f64>) -> CageOp {
    CageOp::Circularize(CircularizeParameters {
        loop_vertices: numbers.iter().map(|&n| vertex(cage, n)).collect(),
        radius,
    })
}

/// The angle about the z axis of a point seen from `centre`.
fn angle(p: Vec3, centre: Vec3) -> f64 {
    let d = p - centre;
    atan2(d.y, d.x)
}

/// The boundary of a grid of 2 by 2 faces counter-clockwise from its corner (0, 0).
const RING: [u32; 8] = [1, 2, 3, 6, 9, 8, 7, 4];

#[test]
fn a_loop_is_placed_on_the_circle_of_the_mean_radius_at_equal_angles_from_the_angle_of_the_first() {
    let cage = grid(2, 2, |_, _| 0.0);
    let centre = Vec3::new(1.0, 1.0, 0.0);
    let applied = apply(&cage, circularize(&cage, &RING, None));
    let mean = (4.0 * sqrt(2.0) + 4.0) / 8.0;
    let first = angle(position(&cage, 1), centre);
    for (k, number) in RING.into_iter().enumerate() {
        let p = position(&applied.cage, number);
        assert!((p.dist(centre) - mean).abs() < 1e-12, "{number}");
        assert!(p.z.abs() < 1e-15);
        // The angles from the first one grow by an eighth of a turn each, counter-clockwise.
        let step = angle(p, centre) - first;
        let expected = k as f64 * FRAC_PI_4;
        let difference = (step - expected + 3.0 * PI).rem_euclid(2.0 * PI) - PI;
        assert!(difference.abs() < 1e-12, "{number} {step} {expected}");
    }
    assert_eq!(applied.selection.vertices.len(), 8);
    // The centre and the vertex 5 inside the loop are not part of it.
    assert_eq!(position(&applied.cage, 5), centre);
}

#[test]
fn a_loop_in_the_other_sense_keeps_the_angle_of_its_first_vertex_and_runs_the_other_way() {
    let cage = grid(2, 2, |_, _| 0.0);
    let centre = Vec3::new(1.0, 1.0, 0.0);
    let mut backwards = RING;
    backwards[1..].reverse();
    let applied = apply(&cage, circularize(&cage, &backwards, Some(2.0)));
    let first = angle(position(&applied.cage, 1), centre);
    assert!((first - angle(position(&cage, 1), centre)).abs() < 1e-12);
    let second = angle(position(&applied.cage, backwards[1]), centre);
    let difference = (second - first + 3.0 * PI).rem_euclid(2.0 * PI) - PI;
    assert!(
        (difference + FRAC_PI_4).abs() < 1e-12,
        "the second vertex is an eighth of a turn clockwise"
    );
    for number in backwards {
        assert!((position(&applied.cage, number).dist(centre) - 2.0).abs() < 1e-12);
    }
}

#[test]
fn circularizing_a_circle_again_leaves_it_where_it_is_and_a_loop_needs_no_edges() {
    let cage = grid(2, 2, |_, _| 0.0);
    let once = apply(&cage, circularize(&cage, &RING, None)).cage;
    let twice = apply(&once, circularize(&once, &RING, None)).cage;
    for number in RING {
        assert!(near(position(&once, number), position(&twice, number)), "{number}");
    }
    // The four corners are no loop of edges, and still lie on a circle of radius √2 about the centre.
    let corners = apply(&cage, circularize(&cage, &[1, 3, 9, 7], None)).cage;
    for number in [1, 3, 9, 7] {
        assert!((position(&corners, number).dist(Vec3::new(1.0, 1.0, 0.0)) - sqrt(2.0)).abs() < 1e-12);
    }
}

#[test]
fn a_loop_without_a_circle_is_refused() {
    let cage = grid(2, 2, |_, _| 0.0);
    assert_eq!(
        fails(&cage, circularize(&cage, &[1, 2], None)),
        CageError::TooFewElements { needed: 3 }
    );
    assert_eq!(
        fails(&cage, circularize(&cage, &[1, 3, 9, 1], None)),
        CageError::RepeatedVertex(vertex(&cage, 1))
    );
    // Three points on a line have no plane; a figure of eight has no sense of rotation.
    assert_eq!(
        fails(&cage, circularize(&cage, &[1, 2, 3], None)),
        CageError::DegenerateFit
    );
    assert_eq!(
        fails(&cage, circularize(&cage, &[1, 3, 7, 9], None)),
        CageError::DegenerateFit
    );
    for radius in [0.0, -1.0, f64::NAN] {
        assert_eq!(
            fails(&cage, circularize(&cage, &RING, Some(radius))),
            CageError::SizeNotPositive(Parameter::Radius)
        );
    }
}

#[test]
fn a_loop_whose_first_vertex_is_the_centre_has_no_angle_to_start_from() {
    let mut builder = crate::CageBuilder::new(&Cage::new());
    let points = [
        Vec3::ZERO,
        Vec3::X,
        Vec3::new(-1.0, 1.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
    ];
    let ids = points.map(|p| builder.add_vertex(p));
    builder.add_face(&ids);
    let cage = builder.finish().cage;
    let op = circularize(&cage, &[1, 2, 3, 4], None);
    assert_eq!(fails(&cage, op), CageError::DegenerateFit);
}

// ---------------------------------------------------------------------------------------------------------------------
// Set Position

fn set_position(cage: &Cage, numbers: &[u32], coordinates: [Option<Coordinate>; 3]) -> CageOp {
    CageOp::SetPosition(SetPositionParameters {
        vertices: numbers.iter().map(|&n| vertex(cage, n)).collect(),
        coordinates,
    })
}

#[test]
fn chosen_coordinates_are_set_to_a_value_or_to_the_mean_of_the_selection() {
    let cage = bumpy(&[(1, 1.0), (2, 2.0), (3, 6.0)]);
    let value = apply(
        &cage,
        set_position(&cage, &[1, 2, 3], [None, None, Some(Coordinate::Value(5.0))]),
    );
    for number in [1, 2, 3] {
        let (before, after) = (position(&cage, number), position(&value.cage, number));
        assert_eq!((after.x, after.y, after.z), (before.x, before.y, 5.0));
    }
    let mean = apply(
        &cage,
        set_position(
            &cage,
            &[1, 2, 3],
            [
                Some(Coordinate::Mean),
                Some(Coordinate::Value(-1.0)),
                Some(Coordinate::Mean),
            ],
        ),
    );
    for number in [1, 2, 3] {
        assert_eq!(position(&mean.cage, number), Vec3::new(1.0, -1.0, 3.0), "{number}");
    }
    assert_untouched_positions(&cage, &mean.cage, &[1, 2, 3]);
    assert_eq!(mean.selection.vertices.len(), 3);
}

#[test]
fn setting_no_coordinate_changes_nothing_and_a_wrong_value_is_refused() {
    let cage = bumpy(&[]);
    assert_eq!(
        snapshot(&apply(&cage, set_position(&cage, &[1], [None, None, None])).cage),
        snapshot(&cage)
    );
    assert_eq!(
        fails(
            &cage,
            set_position(&cage, &[1], [Some(Coordinate::Value(f64::NAN)), None, None])
        ),
        CageError::ValueOutOfRange(Parameter::Coordinate)
    );
    assert!(matches!(
        fails(
            &cage,
            set_position(&cage, &[1], [None, None, Some(Coordinate::Value(1e30))])
        ),
        CageError::PositionOutsideModel(_)
    ));
    assert_eq!(
        fails(&cage, set_position(&cage, &[], [None, None, Some(Coordinate::Mean)])),
        CageError::TooFewElements { needed: 1 }
    );
}

// ---------------------------------------------------------------------------------------------------------------------
// Every operation

#[test]
fn a_frozen_vertex_keeps_its_position_under_every_shape_operation_and_the_others_move_as_without() {
    let cage = bumpy(&[(12, 1.0), (13, 2.0), (14, 1.0), (8, 1.0)]);
    let frozen = apply(
        &cage,
        CageOp::Freeze(FreezeParameters {
            vertices: vec![vertex(&cage, 13)],
        }),
    )
    .cage;
    let all: Vec<u32> = (1..=25).collect();
    let ops = |cage: &Cage| {
        vec![
            transform(
                select(cage, &[13, 14]),
                shift(Vec3::new(0.0, 0.0, 1.0)),
                soft(Reach::Rings(1), Falloff::Smooth),
            ),
            slide(chain(cage, &[11, 12, 13, 14, 15]), 0.5),
            smooth(&all, cage, 0.5, 2),
            flatten(&[12, 13, 14, 8, 18], cage, None),
            straighten(&[11, 12, 13, 14, 15], cage, None),
            circularize(cage, &RING_IN_BUMPY, None),
            set_position(cage, &[12, 13, 14], [None, None, Some(Coordinate::Mean)]),
        ]
    };
    for (with, without) in ops(&frozen).into_iter().zip(ops(&cage)) {
        let kept = apply(&frozen, with.clone());
        let free = apply(&cage, without);
        assert_eq!(position(&kept.cage, 13), position(&cage, 13), "{with:?}");
        for number in (1..=25).filter(|&n| n != 13) {
            assert_eq!(
                position(&kept.cage, number),
                position(&free.cage, number),
                "{with:?} {number}"
            );
        }
    }
}

/// A loop of the grid of 4 by 4 faces around its middle vertex 13, through the vertex 13 itself among others.
const RING_IN_BUMPY: [u32; 8] = [7, 8, 9, 14, 19, 18, 17, 12];

#[test]
fn every_shape_operation_gives_the_same_cage_when_it_is_run_again() {
    let cage = bumpy(&[(12, 1.0), (13, 2.0), (14, 1.0), (8, 1.0)]);
    let ops = vec![
        transform(
            select(&cage, &[13]),
            shift(Vec3::Z),
            soft(Reach::Length(2.5), Falloff::Bulge),
        ),
        slide(chain(&cage, &[11, 12, 13]), 0.3),
        smooth(&[12, 13, 14], &cage, 0.7, 3),
        flatten(&[12, 13, 14, 8, 18], &cage, None),
        straighten(&[11, 12, 13, 14, 15], &cage, None),
        circularize(&cage, &RING_IN_BUMPY, None),
        set_position(&cage, &[12, 13, 14], [None, None, Some(Coordinate::Mean)]),
    ];
    for op in ops {
        let (first, second) = (apply(&cage, op.clone()), apply(&cage, op.clone()));
        assert_eq!(snapshot(&first.cage), snapshot(&second.cage), "{op:?}");
        assert_eq!(
            numbers_of(&first.cage, &first.selection),
            numbers_of(&second.cage, &second.selection)
        );
        assert_eq!(counts(&first.cage), counts(&cage));
    }
}
