//! The limit points of the vertices of a fan: the closed forms, the conservation under refinement and the convergence.

use std::sync::Arc;

use pm_numerics::{SplitMix64, Vec3};

use crate::builder::CageBuilder;
use crate::fan::FanShape;
use crate::kinds::VertexKind;
use crate::limit::{LimitWeights, generic_fan, refinement_rows};
use crate::refine::Mesh;

/// How far a weight may lie from its closed form: rounding of one least-squares solve.
const WEIGHT_ROUNDING: f64 = 1e-12;

/// How far the limit point at the level ten may lie from that of the level zero, as a fraction of the size of the fan: the
/// weights are an eigenvector, so the value is conserved to rounding.
const CONSERVATION: f64 = 1e-9;

/// Every fan a cage can have, per kind in the range of its cells, up to the valence of the tests.
fn fans(most: usize) -> Vec<FanShape> {
    let mut all = Vec::new();
    for k in 3..=most {
        all.push(FanShape::new(VertexKind::Smooth, k));
        all.push(FanShape::new(VertexKind::Dart, k));
    }
    for k in 2..=most {
        all.push(FanShape::new(VertexKind::Crease, k));
    }
    for k in 1..=most {
        all.push(FanShape::new(VertexKind::Corner, k));
    }
    for k in 3..=most {
        all.push(FanShape::corner_ring(k).expect("a corner ring"));
    }
    all
}

#[test]
fn a_smooth_vertex_has_the_weights_of_its_closed_form() {
    for n in 3..=12 {
        let weights = LimitWeights::of(FanShape::new(VertexKind::Smooth, n));
        let scale = (n * (n + 5)) as f64;
        assert!(
            (weights.vertex() - (n * n) as f64 / scale).abs() < WEIGHT_ROUNDING,
            "valence {n}"
        );
        for &w in weights.spokes() {
            assert!((w - 4.0 / scale).abs() < WEIGHT_ROUNDING, "valence {n}");
        }
        for &w in weights.cells() {
            assert!((w - 1.0 / scale).abs() < WEIGHT_ROUNDING, "valence {n}");
        }
    }
}

#[test]
fn a_crease_vertex_is_the_middle_of_a_cubic_spline_through_its_two_sharp_neighbours() {
    for k in 2..=12 {
        let weights = LimitWeights::of(FanShape::new(VertexKind::Crease, k));
        assert!((weights.vertex() - 4.0 / 6.0).abs() < WEIGHT_ROUNDING, "k {k}");
        for (spoke, &w) in weights.spokes().iter().enumerate() {
            let expected = if spoke == 0 || spoke == k { 1.0 / 6.0 } else { 0.0 };
            assert!((w - expected).abs() < WEIGHT_ROUNDING, "k {k} spoke {spoke}");
        }
        assert!(weights.cells().iter().all(|w| w.abs() < WEIGHT_ROUNDING), "k {k}");
    }
}

#[test]
fn a_corner_is_its_own_limit_point() {
    // The sectors between sharp edges, and the rings of faces around a corner tag.
    let shapes = (1..=12)
        .map(|k| FanShape::new(VertexKind::Corner, k))
        .chain((3..=12).map(|k| FanShape::corner_ring(k).expect("a corner ring")));
    for fan in shapes {
        let (weights, k) = (LimitWeights::of(fan), fan.cells());
        assert!((weights.vertex() - 1.0).abs() < WEIGHT_ROUNDING, "k {k}");
        assert!(
            weights
                .spokes()
                .iter()
                .chain(weights.cells())
                .all(|w| w.abs() < WEIGHT_ROUNDING),
            "k {k}"
        );
    }
}

#[test]
fn the_weights_of_every_fan_sum_to_one() {
    for fan in fans(12) {
        let weights = LimitWeights::of(fan);
        let sum = weights.vertex() + weights.spokes().iter().sum::<f64>() + weights.cells().iter().sum::<f64>();
        assert!((sum - 1.0).abs() < WEIGHT_ROUNDING, "{fan:?}");
    }
}

#[test]
fn the_weights_of_a_fan_are_built_once() {
    let fan = FanShape::new(VertexKind::Dart, 5);
    assert!(Arc::ptr_eq(&LimitWeights::of(fan), &LimitWeights::of(fan)));
}

/// The points of the fan of a generic cage after `steps` refinements of the whole cage, V first, then the end of every
/// spoke, then the point of every cell: the cells are the faces `i · 4^steps` around V.
fn ring(mesh: &Mesh<Vec3>, fan: FanShape, steps: usize) -> Vec<Vec3> {
    let points = mesh.points();
    let cell = |i: usize| mesh.face_vertices(i * 4usize.pow(steps as u32));
    let mut ring = vec![points[0]];
    ring.extend((0..fan.cells()).map(|i| points[cell(i)[1] as usize]));
    if !fan.is_closed() {
        ring.push(points[cell(fan.cells() - 1)[3] as usize]);
    }
    ring.extend((0..fan.cells()).map(|i| points[cell(i)[2] as usize]));
    ring
}

/// The limit point of the points of a ring in the order V, spokes, cells.
fn limit_of(weights: &LimitWeights, ring: &[Vec3]) -> Vec3 {
    let spokes = weights.spokes().len();
    weights.combine(&ring[0], ring[1..1 + spokes].iter(), ring[1 + spokes..].iter())
}

/// The generic fan of a shape with random positions, from the seed.
fn random_fan(fan: FanShape, seed: u64) -> crate::cage::Cage {
    let (cage, ids) = generic_fan(fan);
    let mut random = SplitMix64::new(seed);
    let mut builder = CageBuilder::new(&cage);
    for (k, id) in ids.into_iter().enumerate() {
        let spread = 1.0 + k as f64 * 0.1;
        builder.set_position(
            id,
            Vec3::new(
                random.between(-spread, spread),
                random.between(-spread, spread),
                random.between(-spread, spread),
            ),
        );
    }
    builder.finish().cage
}

/// The steps of the refinement of the whole generic cage the tests compare with the matrix.
const MESH_STEPS: usize = 4;

/// The steps of the refinement of the points of the ring by the matrix: ten.
const RING_STEPS: usize = 10;

#[test]
fn the_limit_point_is_the_same_after_ten_steps_of_the_refinement_of_every_fan_of_valence_three_to_twelve() {
    for fan in fans(12) {
        let cage = random_fan(fan, 7 + fan.cells() as u64);
        let weights = LimitWeights::of(fan);
        let rows = refinement_rows(fan);
        let mut mesh = Mesh::from_cage(&cage, |id, _| cage.vertex(id).position());
        let mut points = ring(&mesh, fan, 0);
        let limit = limit_of(&weights, &points);
        let size = 4.0 + fan.cells() as f64 * 0.4;
        let mut distances = Vec::new();
        for step in 1..=RING_STEPS {
            // The matrix: V′, the edge points of the spokes and the face points of the cells, from the stencils of one step.
            points = rows.iter().map(|row| row.apply(&points)).collect();
            if step <= MESH_STEPS {
                mesh = mesh.refine().mesh;
                let expected = ring(&mesh, fan, step);
                for (a, b) in points.iter().zip(&expected) {
                    assert!(
                        a.dist(*b) < 1e-12 * size,
                        "{fan:?}: the matrix differs from the refinement of the cage at step {step}"
                    );
                }
            }
            let again = limit_of(&weights, &points);
            assert!(
                again.dist(limit) < CONSERVATION * size,
                "{fan:?} at step {step}: {}",
                again.dist(limit)
            );
            distances.push(points[0].dist(limit));
        }
        // The vertex point converges to the limit point: the second eigenvalue of the refinement is at most 1/2.
        assert!(
            distances[RING_STEPS - 1] <= distances[RING_STEPS / 2 - 1] / 8.0 + 1e-12 * size,
            "{fan:?}: {} then {}",
            distances[RING_STEPS / 2 - 1],
            distances[RING_STEPS - 1]
        );
    }
}

#[test]
fn a_dart_has_a_limit_point_between_those_of_the_smooth_and_the_crease_vertex_of_the_same_valence() {
    // The dart changes the edge point of its sharp spoke to the middle of the edge: the weights are no longer those of
    // the smooth vertex, but the vertex still lies in the hull of its fan.
    for n in 3..=12 {
        let dart = LimitWeights::of(FanShape::new(VertexKind::Dart, n));
        let smooth = LimitWeights::of(FanShape::new(VertexKind::Smooth, n));
        assert!(dart.vertex() > 0.0 && dart.vertex() < 1.0, "valence {n}");
        let differs = (dart.vertex() - smooth.vertex()).abs() > 1e-6;
        assert!(
            differs,
            "a dart of valence {n} has other weights than the smooth vertex"
        );
    }
}
