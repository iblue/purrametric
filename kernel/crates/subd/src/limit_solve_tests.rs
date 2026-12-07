//! The limit map as stencils and the solve that inverts it.

use pm_numerics::{ConjugateGradient, LINEAR_RESOLUTION, Matrix, SplitMix64, Vec3};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::error::CageError;
use crate::ids::VertexIndex;
use crate::layout::Layout;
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

/// The limit matrix of all vertices of a cage: row i has the weights of the limit point of the vertex i.
pub(crate) fn limit_matrix(layout: &Layout, vertices: usize) -> Matrix {
    let mut matrix = Matrix::zeros(vertices, vertices);
    for row in 0..vertices {
        for &(column, weight) in layout.limit_stencil(VertexIndex::from_at(row)).terms() {
            matrix[(row, column as usize)] = weight;
        }
    }
    matrix
}

/// The positions moved by random offsets of at most `size`, and the limit points of the moved cage: targets that can be
/// reached.
fn reachable_targets(layout: &Layout, positions: &[Vec3], size: f64, seed: u64) -> Vec<Vec3> {
    let moved: Vec<Vec3> = positions
        .iter()
        .zip(offsets(positions.len(), size, seed))
        .map(|(&p, offset)| p + offset)
        .collect();
    (0..positions.len())
        .map(|v| layout.limit_position(VertexIndex::from_at(v), &moved))
        .collect()
}

/// The part of a list of points along the null vector (the only column) of a matrix, per coordinate.
fn along(null: &Matrix, points: &[Vec3]) -> Vec3 {
    let mut sum = Vec3::ZERO;
    for (k, p) in points.iter().enumerate() {
        sum = sum + *p * null[(k, 0)];
    }
    sum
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
        .solve_limit_points(&positions, &chosen, &targets)
        .expect("the targets can be reached");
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
    let targets: Vec<Vec3> = all.iter().map(|&v| layout.limit_position(v, &positions)).collect();
    let solution = layout
        .solve_limit_points(&positions, &all, &targets)
        .expect("nothing to do");
    assert_eq!(solution.rounds, 0);
    assert_eq!(solution.positions, positions);
}

#[test]
fn a_solve_is_deterministic() {
    let cage = jittered(&sphere(8, 4, 1.0), 0.03, 6);
    let layout = layout_of(&cage);
    let positions = cage.positions();
    let all = all_vertices(&cage);
    let targets = reachable_targets(&layout, &positions, 0.5, 3);
    let first = layout
        .solve_limit_points(&positions, &all, &targets)
        .expect("reachable");
    let second = layout
        .solve_limit_points(&positions, &all, &targets)
        .expect("reachable");
    assert_eq!(first, second);
}

#[test]
fn the_corners_of_a_cube_have_a_limit_map_with_a_null_space_and_only_targets_without_a_part_in_it_are_reached() {
    let cage = cube();
    let layout = layout_of(&cage);
    let n = cage.vertex_count();
    let all = all_vertices(&cage);
    let null = limit_matrix(&layout, n).orthonormal_null_space();
    assert_eq!(null.columns(), 1, "the alternating mode of the corners");
    let base = cage.positions();
    let jitter: Vec<Vec3> = base.iter().zip(offsets(n, 0.2, 7)).map(|(&p, o)| p + o).collect();
    // The jitter without its part along the null vector can be reached: the limit points become the targets.
    let part = along(&null, &jitter);
    let reachable: Vec<Vec3> = jitter
        .iter()
        .enumerate()
        .map(|(k, &p)| p - part * null[(k, 0)])
        .collect();
    assert!(along(&null, &reachable).length() < 1e-12);
    let solution = layout
        .solve_limit_points(&base, &all, &reachable)
        .expect("a target in the range of the limit map is reached");
    for (k, &v) in all.iter().enumerate() {
        assert!(
            layout
                .limit_position(v, &solution.positions)
                .coincides(reachable[k], LINEAR_RESOLUTION)
        );
    }
    // The same with a part along the null vector cannot be: the rest is reached, that part is not, and the error names a
    // vertex.
    let unreachable: Vec<Vec3> = reachable
        .iter()
        .enumerate()
        .map(|(k, &p)| p + Vec3::new(0.05, 0.0, 0.0) * null[(k, 0)])
        .collect();
    let error = layout
        .solve_limit_points(&base, &all, &unreachable)
        .expect_err("a target with a part in the null space is not reached");
    assert!(matches!(error, CageError::Unreachable(_)), "{error:?}");
}

#[test]
fn a_vertex_set_with_a_null_direction_keeps_its_component_along_it() {
    // The start has a part along the null vector of the limit map; the solve changes the limit points and nothing along it.
    let cage = cube();
    let layout = layout_of(&cage);
    let n = cage.vertex_count();
    let all = all_vertices(&cage);
    let null = limit_matrix(&layout, n).orthonormal_null_space();
    let start: Vec<Vec3> = cage
        .positions()
        .iter()
        .enumerate()
        .map(|(k, &p)| p + Vec3::new(0.3, -0.2, 0.1) * null[(k, 0)])
        .collect();
    let targets = reachable_targets(&layout, &start, 0.3, 11);
    let solution = layout.solve_limit_points(&start, &all, &targets).expect("reachable");
    assert!(solution.rounds > 0);
    assert!(
        along(&null, &solution.positions).dist(along(&null, &start)) < 1e-9,
        "the part along the null vector is kept"
    );
    for (k, &v) in all.iter().enumerate() {
        assert!(
            layout
                .limit_position(v, &solution.positions)
                .coincides(targets[k], LINEAR_RESOLUTION)
        );
    }
}

/// The rounds the least-squares solve of all vertices of a cage takes to bring every limit point to a reachable target
/// from a start `size` away.
fn rounds(cage: &Cage, size: f64, seed: u64) -> usize {
    let layout = layout_of(cage);
    let positions = cage.positions();
    let all = all_vertices(cage);
    let targets = reachable_targets(&layout, &positions, size, seed);
    let solution = layout
        .solve_limit_points(&positions, &all, &targets)
        .expect("the targets are the limit points of a moved cage");
    for (k, &v) in all.iter().enumerate() {
        assert!(
            layout
                .limit_position(v, &solution.positions)
                .coincides(targets[k], LINEAR_RESOLUTION)
        );
    }
    solution.rounds
}

/// The distance from its target a solve of the tests starts at: the largest model, 10³ millimetres.
const START_GAP: f64 = 1.0e3;

/// The cages whose solve is measured, with the most rounds it took from [`START_GAP`]: deterministic, since the offsets
/// come from a seeded generator. The cages are regular, of valences 3 and 12, and with faces of 4 to 12 sides.
fn measured_cases() -> Vec<(&'static str, Cage, usize)> {
    vec![
        ("regular, closed", torus(8, 8, 3.0, 1.0), 19),
        ("regular, open", grid(9, 9, |_, _| 0.0), 61),
        ("regular, a tube", tube(8, 4, 1.0, 2.0), 29),
        ("valence 3", jittered(&cube(), 0.05, 1), 3),
        ("valence 12 at the poles", jittered(&sphere(12, 6, 1.0), 0.02, 2), 46),
        ("valence 3 at the poles", jittered(&sphere(3, 4, 1.0), 0.02, 3), 9),
        (
            "a face of 4 sides, valence 3",
            jittered(&prism(4, 1.0, 1.0), 0.02, 4),
            3,
        ),
        (
            "a face of 5 sides, valence 3",
            jittered(&prism(5, 1.0, 1.0), 0.02, 4),
            7,
        ),
        (
            "a face of 6 sides, valence 3",
            jittered(&prism(6, 1.0, 1.0), 0.02, 4),
            9,
        ),
        (
            "a face of 8 sides, valence 3",
            jittered(&prism(8, 1.0, 1.0), 0.02, 4),
            9,
        ),
        (
            "a face of 12 sides, valence 3",
            jittered(&prism(12, 1.0, 1.0), 0.02, 4),
            15,
        ),
    ]
}

#[test]
fn the_rounds_of_the_solve_are_few_and_below_its_bound_for_every_kind_of_cage() {
    for (name, cage, pinned) in measured_cases() {
        let taken = rounds(&cage, START_GAP, 11);
        println!("{name}: {taken} rounds for {} unknowns", cage.vertex_count());
        assert!(taken <= pinned, "{name}: {taken} rounds, measured {pinned}");
        assert!(taken <= ConjugateGradient::rounds_max(cage.vertex_count()), "{name}");
    }
}
