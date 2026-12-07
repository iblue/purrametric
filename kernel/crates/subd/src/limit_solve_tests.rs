//! The limit map as stencils and the solve that inverts it.

use pm_numerics::{LINEAR_RESOLUTION, SplitMix64, Vec3, sqrt};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::error::CageError;
use crate::ids::VertexIndex;
use crate::layout::Layout;
use crate::limit_solve::PULL_STEPS_MAX;
use crate::sharpness::Sharpness;
use crate::subd_error::SubdError;
use crate::surface_support::{jittered, prism, sphere, torus, tube};
use crate::test_support::{cube, grid};

/// How far the limit point of a stencil may lie from the point of the surface: rounding of both sums.
const AGREEMENT: f64 = 1e-10;

fn all_vertices(cage: &Cage) -> Vec<VertexIndex> {
    (0..cage.topology().vertex_count()).map(VertexIndex::from_at).collect()
}

/// Random offsets of at most `amount` on every coordinate.
fn offsets(count: usize, amount: f64, seed: u64) -> Vec<Vec3> {
    let mut random = SplitMix64::new(seed);
    (0..count)
        .map(|_| {
            Vec3::new(
                random.between(-amount, amount),
                random.between(-amount, amount),
                random.between(-amount, amount),
            )
        })
        .collect()
}

#[test]
fn the_stencil_of_a_vertex_gives_the_limit_point_of_the_surface_for_every_kind_of_cage_and_tag() {
    let sources = [
        ("sphere", sphere(6, 4, 1.0)),
        ("prism", prism(5, 1.0, 1.0)),
        ("cube", cube()),
        ("tube", tube(5, 3, 1.0, 2.0)),
        ("torus", torus(5, 4, 3.0, 1.0)),
        ("grid", grid(5, 4, |i, j| 0.1 * ((i + j) % 3) as f64)),
    ];
    let mut compared = 0;
    for (name, source) in &sources {
        for seed in 0..12u64 {
            let mut random = SplitMix64::new(100 + seed);
            let cage = jittered(source, 0.03, seed);
            let mut builder = CageBuilder::new(&cage);
            let edges: Vec<_> = cage.edges().map(|(id, _)| id).collect();
            for id in edges {
                match random.below(6) {
                    0 => builder.set_sharpness(id, Sharpness::Crease),
                    1 => builder.set_sharpness(id, Sharpness::Semi(0.25 + random.below(15) as f32 * 0.25)),
                    _ => {}
                }
            }
            let vertices: Vec<_> = cage.vertices().map(|(id, _)| id).collect();
            for id in vertices {
                if random.below(8) == 0 {
                    builder.set_corner(id, true);
                }
            }
            let tagged = builder.finish().cage;
            let Ok(layout) = tagged.layout(SubdFaces::Merged) else {
                continue;
            };
            let positions = tagged.positions();
            let complex = match layout.surface(&positions) {
                Ok(complex) => complex,
                Err(SubdError::Fold { .. }) => continue,
                Err(other) => panic!("{name} {seed}: {other:?}"),
            };
            for vertex in all_vertices(&tagged) {
                let stencil = layout.limit_position(vertex, &positions);
                let surface = layout.limit_point(&complex, vertex);
                assert!(
                    stencil.dist(surface) < AGREEMENT,
                    "{name} {seed}: vertex {vertex:?}: stencil {stencil:?}, surface {surface:?}"
                );
                let weights = layout.limit_stencil(vertex);
                assert!((weights.weight_sum() - 1.0).abs() < AGREEMENT, "{name} {seed}: affine");
                assert!(
                    weights.apply(&positions).dist(surface) < AGREEMENT,
                    "{name} {seed}: the stencil"
                );
                compared += 1;
            }
        }
    }
    assert!(
        compared > 500,
        "the cages of the survey were compared at {compared} vertices"
    );
}

#[test]
fn the_limit_point_of_a_vertex_of_an_octahedron_comes_from_triangles_only() {
    // Every vertex has four triangles around it: regular vertices whose cells are cap cells of the face points.
    let mut builder = CageBuilder::new(&Cage::new());
    let points = [Vec3::X, -Vec3::X, Vec3::Y, -Vec3::Y, Vec3::Z, -Vec3::Z];
    let v: Vec<_> = points.iter().map(|&p| builder.add_vertex(p)).collect();
    for (a, b, c) in [
        (0, 2, 4),
        (2, 1, 4),
        (1, 3, 4),
        (3, 0, 4),
        (2, 0, 5),
        (1, 2, 5),
        (3, 1, 5),
        (0, 3, 5),
    ] {
        builder.add_face(&[v[a], v[b], v[c]]);
    }
    let cage = jittered(&builder.finish().cage, 0.02, 4);
    assert_eq!(cage.check(), Ok(()));
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let positions = cage.positions();
    let complex = layout.surface(&positions).expect("a surface");
    for vertex in all_vertices(&cage) {
        assert!(
            layout
                .limit_position(vertex, &positions)
                .dist(layout.limit_point(&complex, vertex))
                < AGREEMENT
        );
    }
}

fn layout_of(cage: &Cage) -> std::sync::Arc<Layout> {
    cage.layout(SubdFaces::Merged).expect("a layout")
}

#[test]
fn a_solve_places_the_limit_points_of_the_chosen_vertices_and_leaves_the_others() {
    let cage = jittered(&grid(5, 5, |i, j| 0.1 * ((i * j) % 3) as f64), 0.02, 9);
    let layout = layout_of(&cage);
    let positions = cage.positions();
    let chosen: Vec<VertexIndex> = [7, 8, 12, 13].map(VertexIndex::from_at).to_vec();
    let targets: Vec<Vec3> = chosen
        .iter()
        .zip(offsets(4, 0.2, 5))
        .map(|(&v, offset)| layout.limit_position(v, &positions) + offset)
        .collect();
    let solution = layout
        .solve_limit_points(&positions, &chosen, |k, _| Some(targets[k]))
        .expect("the iteration contracts");
    for (k, &v) in chosen.iter().enumerate() {
        let limit = layout.limit_position(v, &solution.positions);
        assert!(limit.coincides(targets[k], LINEAR_RESOLUTION), "vertex {v:?}");
    }
    for (k, (before, after)) in positions.iter().zip(&solution.positions).enumerate() {
        if !chosen.contains(&VertexIndex::from_at(k)) {
            assert_eq!(before, after, "the vertex {k} was not asked for");
        }
    }
    assert!(solution.rounds > 0);
}

#[test]
fn a_solve_whose_targets_are_reached_already_takes_no_round() {
    let cage = jittered(&cube(), 0.05, 2);
    let layout = layout_of(&cage);
    let positions = cage.positions();
    let all = all_vertices(&cage);
    let solution = layout
        .solve_limit_points(&positions, &all, |k, _| Some(layout.limit_position(all[k], &positions)))
        .expect("nothing to do");
    assert_eq!(solution.rounds, 0);
    assert_eq!(solution.positions, positions);
}

#[test]
fn a_solve_without_an_answer_names_the_vertex() {
    let cage = grid(3, 3, |_, _| 0.0);
    let layout = layout_of(&cage);
    let positions = cage.positions();
    let chosen = [VertexIndex::from_at(5), VertexIndex::from_at(6)];
    let error = layout
        .solve_limit_points(&positions, &chosen, |k, limit| (k == 0).then_some(limit))
        .expect_err("the second vertex has no target");
    assert_eq!(error, CageError::NoTarget(cage.topology().vertex_id(chosen[1])));
}

#[test]
fn a_target_that_runs_away_is_reported_as_a_divergence_after_the_bound() {
    let cage = grid(3, 3, |_, _| 0.0);
    let layout = layout_of(&cage);
    let positions = cage.positions();
    let chosen = [VertexIndex::from_at(5)];
    let mut asked = 0;
    let error = layout
        .solve_limit_points(&positions, &chosen, |_, limit| {
            asked += 1;
            Some(limit + Vec3::X)
        })
        .expect_err("a target a unit away from wherever the limit point is is never reached");
    assert_eq!(error, CageError::PullDiverged(cage.topology().vertex_id(chosen[0])));
    assert_eq!(
        asked,
        PULL_STEPS_MAX + 1,
        "every round asks once, and the last asks before it gives up"
    );
}

/// The rounds a solve of all vertices takes to bring every limit point from a reachable target to the resolution: the
/// limit points of the cage whose vertices are moved by random offsets of `size`, and the worst ratio of the sizes of the gaps (their Euclidean norms over all vertices) of consecutive
/// rounds over the rounds where the gap is above a thousandth of its start.
fn rounds_and_rate(cage: &Cage, size: f64, seed: u64) -> (usize, f64) {
    let layout = layout_of(cage);
    let positions = cage.positions();
    let all = all_vertices(cage);
    let moved: Vec<Vec3> = positions
        .iter()
        .zip(offsets(all.len(), size, seed))
        .map(|(&p, offset)| p + offset)
        .collect();
    let wanted: Vec<Vec3> = all.iter().map(|&v| layout.limit_position(v, &moved)).collect();
    let mut norms = vec![0.0_f64; 1];
    let mut asked = 0;
    let solution = layout
        .solve_limit_points(&positions, &all, |k, limit| {
            let gap = wanted[k] - limit;
            *norms.last_mut().expect("a round") += gap.dot(gap);
            asked += 1;
            if asked % all.len() == 0 {
                norms.push(0.0);
            }
            Some(wanted[k])
        })
        .expect("the iteration contracts");
    let sizes: Vec<f64> = norms.iter().map(|&sum| sqrt(sum)).collect();
    let start = sizes[0];
    let mut worst = 0.0_f64;
    for pair in sizes.windows(2) {
        if pair[1] > start * 1e-3 && pair[0] > 0.0 {
            worst = worst.max(pair[1] / pair[0]);
        }
    }
    (solution.rounds, worst)
}

/// The cages whose solve is measured, with the number of rounds the solve of all their vertices took from the start the
/// bound is derived for ([`START_GAP`]) with the random reachable targets of [`rounds_and_rate`]: deterministic, since
/// the offsets come from a seeded generator.
fn measured_cases() -> Vec<(&'static str, Cage, usize)> {
    vec![
        ("regular, closed", torus(8, 8, 3.0, 1.0), 116),
        ("regular, open", grid(9, 9, |_, _| 0.0), 109),
        ("regular, a tube", tube(8, 4, 1.0, 2.0), 96),
        ("valence 3", jittered(&cube(), 0.05, 1), 91),
        ("valence 12 at the poles", jittered(&sphere(12, 6, 1.0), 0.02, 2), 110),
        ("valence 3 at the poles", jittered(&sphere(3, 4, 1.0), 0.02, 3), 68),
        (
            "a face of 4 sides, valence 3",
            jittered(&prism(4, 1.0, 1.0), 0.02, 4),
            91,
        ),
        (
            "a face of 6 sides, valence 3",
            jittered(&prism(6, 1.0, 1.0), 0.02, 4),
            176,
        ),
    ]
}

/// The distance from its target a solve of the tests starts at: the largest model the bound is derived for, 10^3
/// millimetres.
const START_GAP: f64 = 1.0e3;

#[test]
fn the_rounds_of_the_solve_on_regular_grids_and_around_irregular_vertices_are_below_the_bound() {
    for (name, cage, pinned) in measured_cases() {
        let (rounds, _) = rounds_and_rate(&cage, START_GAP, 11);
        assert!(rounds <= pinned, "{name}: {rounds} rounds, measured {pinned}");
        assert!(rounds < PULL_STEPS_MAX, "{name}: {rounds} rounds");
    }
}

#[test]
fn a_face_with_many_sides_slows_the_solve_until_it_fails_cleanly() {
    // The limit masks around a face point of many sides have eigenvalues near 0 in the alternating modes: the iteration
    // contracts there at a rate of 0.97 and above, so a start 10^3 away is not settled within the bound. The failure is
    // the clean one, and the same cage with a start close by settles.
    let cage = jittered(&prism(12, 1.0, 1.0), 0.02, 4);
    let layout = layout_of(&cage);
    let positions = cage.positions();
    let all = all_vertices(&cage);
    let target_after = |size: f64| -> Vec<Vec3> {
        let moved: Vec<Vec3> = positions
            .iter()
            .zip(offsets(all.len(), size, 11))
            .map(|(&p, o)| p + o)
            .collect();
        all.iter().map(|&v| layout.limit_position(v, &moved)).collect()
    };
    let far = target_after(START_GAP);
    let error = layout
        .solve_limit_points(&positions, &all, |k, _| Some(far[k]))
        .expect_err("a start 10^3 away is not settled within the bound");
    assert!(matches!(error, CageError::PullDiverged(_)));
    let near = target_after(1.0e-3);
    let solution = layout
        .solve_limit_points(&positions, &all, |k, _| Some(near[k]))
        .expect("a start close by settles");
    assert!(solution.rounds > 0);
}

#[test]
fn a_closed_regular_grid_contracts_at_the_rate_of_its_mask() {
    // On a torus of even sizes the matrix of the limit weights is symmetric with the eigenvalues of the tensor product
    // of the mask (4 + 2 cos θ) / 6, at least 1/9: the Euclidean norm of the gaps falls by 8/9 per round at worst.
    let (_, rate) = rounds_and_rate(&torus(8, 8, 3.0, 1.0), 1.0, 3);
    assert!(rate <= 8.0 / 9.0 + 1e-6, "the worst ratio of two rounds is {rate}");
    assert!(rate > 0.8, "a random start excites the slowest mode: {rate}");
}
