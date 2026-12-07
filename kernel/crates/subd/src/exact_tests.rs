//! The surface against the limit surface: a regular grid is the uniform bicubic B-spline of the cage, and the regular cells
//! of every cage are exact pieces of the limit surface, which the refinement of the whole cage converges to.

use pm_geometry::SurfaceEval;
use pm_numerics::{SplitMix64, Vec3};

use crate::cage::Cage;
use crate::complex::{Complex, FaceKind, SubdFaces};
use crate::fans::{Fans, cell_levels};
use crate::local::level_stack;
use crate::refine::Mesh;
use crate::sharpness::Sharpness;
use crate::surface_support::{deep_limit_points, jittered, nearest_within, prism, sphere, torus, tube, two_cubes};
use crate::test_support::{box_parameters, grid, tagged};
use crate::{CageOp, NoGeometry};

/// How far a point of a regular face may lie from the exact limit point, as a fraction of the size of the cage: rounding of
/// the refinements and of the evaluation.
const EXACT: f64 = 1e-9;

/// The values of the four uniform cubic B-spline functions at r from 0 to 1, for the control points one before the cell
/// to two after it.
fn basis(r: f64) -> [f64; 4] {
    let (square, cube) = (r * r, r * r * r);
    let one_minus = 1.0 - r;
    [
        one_minus * one_minus * one_minus / 6.0,
        (3.0 * cube - 6.0 * square + 4.0) / 6.0,
        (-3.0 * cube + 3.0 * square + 3.0 * r + 1.0) / 6.0,
        cube / 6.0,
    ]
}

#[test]
fn the_surface_of_a_regular_grid_is_the_uniform_bicubic_b_spline_of_the_cage() {
    let (nx, ny) = (5usize, 4usize);
    let cage = jittered(&grid(nx, ny, |i, j| 0.3 * ((i * 3 + j * 5) % 4) as f64), 0.2, 11);
    let complex = cage
        .layout(SubdFaces::Merged)
        .expect("a grid has a layout")
        .surface(&cage.positions())
        .expect("a grid has a surface");
    assert_eq!(complex.faces().len(), 1);
    let at = |i: usize, j: usize| {
        cage.vertex(crate::test_support::grid_vertex(&cage, nx, i, j))
            .position()
    };
    // The net extended by the phantom row 2 P₀ − P₁ beyond every side: indices from −1 to n + 1.
    let extended = |i: i32, j: i32| -> Vec3 {
        let (cx, cy) = (nx as i32, ny as i32);
        let place = |k: i32, last: i32| -> (i32, i32, f64) {
            // (the index of the point on the grid, the index of the point next to it, the factor beyond): the
            // reflection 2 P_edge − P_next for k beyond an edge, the point itself inside.
            if k < 0 {
                (0, 1, 1.0)
            } else if k > last {
                (last, last - 1, 1.0)
            } else {
                (k, k, 0.0)
            }
        };
        let (a, a_next, a_out) = place(i, cx);
        let (b, b_next, b_out) = place(j, cy);
        let p = |i: i32, j: i32| at(i as usize, j as usize);
        match (a_out > 0.0, b_out > 0.0) {
            (false, false) => p(a, b),
            (true, false) => p(a, b) * 2.0 - p(a_next, b),
            (false, true) => p(a, b) * 2.0 - p(a, b_next),
            (true, true) => p(a, b) * 4.0 - p(a_next, b) * 2.0 - p(a, b_next) * 2.0 + p(a_next, b_next),
        }
    };
    let surface = &complex.faces()[0].surface;
    let mut worst: f64 = 0.0;
    for i in 0..nx as i32 {
        for j in 0..ny as i32 {
            for (r, q) in [(0.0, 0.0), (0.25, 0.5), (0.5, 0.5), (0.9, 0.1), (1.0, 1.0)] {
                let (wr, wq) = (basis(r), basis(q));
                let mut expected = Vec3::ZERO;
                for (a, wa) in wr.iter().enumerate() {
                    for (b, wb) in wq.iter().enumerate() {
                        expected = expected + extended(i + a as i32 - 1, j + b as i32 - 1) * (wa * wb);
                    }
                }
                // Two cells of the surface per face of the cage.
                let got = surface.eval(2.0 * (f64::from(i) + r), 2.0 * (f64::from(j) + q));
                worst = worst.max(got.dist(expected));
            }
        }
    }
    assert!(
        worst < EXACT,
        "the surface of the grid differs from its B-spline by {worst:e}"
    );
}

/// How far every point of a face of the complex, at the places of the grid of an eighth of a cell, lies from the nearest
/// limit point of the cage refined `steps` times: the faces that are rectangles are exact pieces of the limit surface, so
/// their points at those places are limit points of the refined mesh.
fn worst_rectangle_gap(cage: &Cage, complex: &Complex, levels: usize) -> f64 {
    let limits = deep_limit_points(cage, levels + 3);
    let mut worst: f64 = 0.0;
    let mut checked = 0;
    for face in complex.faces() {
        if !matches!(face.kind, FaceKind::Rectangle) {
            continue;
        }
        let surface = &face.surface;
        let range = surface.knot_range();
        let steps = |lo: f64, hi: f64| ((hi - lo) * 8.0).round() as usize;
        for i in 0..=steps(range.min.x, range.max.x) {
            for j in 0..=steps(range.min.y, range.max.y) {
                let p = surface.eval(range.min.x + i as f64 / 8.0, range.min.y + j as f64 / 8.0);
                worst = worst.max(nearest_within(&limits, p, 1e-6));
                checked += 1;
            }
        }
    }
    let _ = checked;
    worst
}

/// The highest level any cell of the cage needs.
fn top_level(cage: &Cage) -> usize {
    let fans = Fans::new(cage).expect("fans");
    cell_levels(cage, &fans).iter().copied().max().expect("a cell") as usize
}

pub(crate) fn exact_on(name: &str, cage: &Cage) {
    for option in [SubdFaces::Merged, SubdFaces::PerCageFace] {
        let complex = cage
            .layout(option)
            .unwrap_or_else(|e| panic!("{name}: {e:?}"))
            .surface(&cage.positions())
            .unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let gap = worst_rectangle_gap(cage, &complex, top_level(cage));
        assert!(
            gap < EXACT,
            "{name} {option:?}: a regular face is {gap:e} from the limit surface"
        );
        println!("{name} {option:?}: regular faces within {gap:e} of the limit surface");
    }
}

#[test]
fn the_regular_cells_of_a_smooth_grid_are_exact_pieces_of_the_limit_surface() {
    exact_on(
        "grid",
        &jittered(&grid(4, 3, |i, j| 0.2 * ((i + 2 * j) % 3) as f64), 0.1, 3),
    );
}

#[test]
fn the_regular_cells_beside_creases_and_corners_are_exact_pieces_of_the_limit_surface() {
    let flat = jittered(&grid(5, 5, |i, j| 0.2 * ((i + 2 * j) % 3) as f64), 0.1, 5);
    let edges: Vec<((usize, usize), (usize, usize))> = (0..4).map(|i| ((i, 2), (i + 1, 2))).collect();
    exact_on("creased line", &tagged(&flat, 5, &edges, Sharpness::Crease));
    // A creased rectangle: automatic corners at its turns, caps of three cells outside.
    let mut ring: Vec<((usize, usize), (usize, usize))> = Vec::new();
    for i in 1..3 {
        ring.push(((i, 1), (i + 1, 1)));
        ring.push(((i, 3), (i + 1, 3)));
        ring.push(((1, i), (1, i + 1)));
        ring.push(((3, i), (3, i + 1)));
    }
    exact_on("creased rectangle", &tagged(&flat, 5, &ring, Sharpness::Crease));
}

#[test]
fn the_regular_cells_beside_semi_sharp_edges_are_exact_pieces_of_the_limit_surface() {
    // The cells beside an edge of a sharpness that is not a whole number need the level above it, and exact pieces
    // there prove that the level is high enough.
    let flat = jittered(&grid(5, 5, |i, j| 0.2 * ((i + 2 * j) % 3) as f64), 0.1, 6);
    for sharpness in [0.5_f32, 1.0, 1.5, 2.0, 2.5, 3.25, 4.0] {
        let edges: Vec<((usize, usize), (usize, usize))> = (0..4).map(|i| ((i, 2), (i + 1, 2))).collect();
        exact_on(
            &format!("semi-sharp {sharpness}"),
            &tagged(&flat, 5, &edges, Sharpness::Semi(sharpness)),
        );
    }
}

#[test]
fn the_regular_cells_of_cages_with_irregular_vertices_are_exact_pieces_of_the_limit_surface() {
    exact_on("sphere", &jittered(&sphere(6, 4, 2.0), 0.05, 2));
    exact_on("prism", &jittered(&prism(5, 1.0, 1.5), 0.05, 4));
    exact_on("two cubes", &jittered(&two_cubes(2.5), 0.05, 8));
    let op = CageOp::Box(box_parameters([2.0, 2.0, 2.0], [3, 3, 3]));
    exact_on(
        "box",
        &jittered(&Cage::new().apply(&op, &NoGeometry).expect("a box").cage, 0.05, 9),
    );
}

#[test]
fn the_cells_of_a_tube_and_of_a_torus_are_exact_pieces_of_the_limit_surface() {
    exact_on("tube", &jittered(&tube(6, 2, 1.0, 2.0), 0.05, 12));
    // The periodic faces are skipped by the comparison above; per cage face every face of a torus is a rectangle.
    exact_on("torus", &jittered(&torus(5, 4, 3.0, 1.0), 0.03, 13));
}

#[test]
fn the_regular_cells_beside_a_dart_and_the_end_of_a_semi_sharp_line_are_exact_pieces_of_the_limit_surface() {
    let flat = jittered(&grid(6, 6, |i, j| 0.2 * ((i + 2 * j) % 3) as f64), 0.1, 14);
    let dart = tagged(
        &flat,
        6,
        &[((0, 3), (1, 3)), ((1, 3), (2, 3)), ((2, 3), (3, 3))],
        Sharpness::Crease,
    );
    let semi = tagged(&dart, 6, &[((3, 0), (3, 1)), ((3, 1), (3, 2))], Sharpness::Semi(2.5));
    exact_on("dart and semi-sharp", &semi);
}

/// The points of the local meshes of the levels that are exact are the points of the whole refinement of the cage.
fn local_levels_agree_with_the_whole_refinement(name: &str, cage: &Cage) {
    let fans = Fans::new(cage).expect("fans");
    let levels = cell_levels(cage, &fans);
    let (stack, _) = level_stack(cage, &levels);
    let positions = cage.positions();
    let mut whole = Mesh::from_cage(cage, |id, _| cage.vertex(id).position());
    for (index, level) in stack.iter().enumerate() {
        whole = whole.refine().mesh;
        let mut expected: Vec<Vec3> = whole.points().to_vec();
        expected.sort_by(|a, b| a.x.total_cmp(&b.x));
        let mut exact = 0;
        for (p, stencil) in level.mesh.points().iter().enumerate() {
            if !level.exact[p] {
                continue;
            }
            exact += 1;
            let got = stencil.apply(&positions);
            let gap = nearest_within(&expected, got, 1e-9);
            assert!(
                gap < 1e-9,
                "{name}: an exact point of level {} is {gap:e} from every point of the whole refinement",
                index + 1
            );
        }
        assert!(exact > 0, "{name}: level {} has exact points", index + 1);
    }
}

#[test]
fn the_exact_points_of_the_local_levels_are_those_of_the_whole_refinement() {
    let flat = jittered(&grid(5, 5, |i, j| 0.2 * ((i + 2 * j) % 3) as f64), 0.2, 21);
    let edges: Vec<((usize, usize), (usize, usize))> = (0..4).map(|i| ((i, 2), (i + 1, 2))).collect();
    local_levels_agree_with_the_whole_refinement("semi-sharp line", &tagged(&flat, 5, &edges, Sharpness::Semi(3.5)));
    local_levels_agree_with_the_whole_refinement("sphere", &jittered(&sphere(7, 5, 1.0), 0.05, 22));
    local_levels_agree_with_the_whole_refinement("prism", &jittered(&prism(6, 1.0, 1.0), 0.05, 23));
    // A random set of semi-sharp edges of mixed sharpness on a closed cage with irregular vertices.
    let cube = jittered(&crate::test_support::cube(), 0.1, 24);
    let mut random = SplitMix64::new(25);
    let mut tags = crate::builder::CageBuilder::new(&cube);
    let edge_ids: Vec<_> = cube.edges().map(|(id, _)| id).collect();
    for id in edge_ids {
        if random.below(2) == 0 {
            tags.set_sharpness(id, Sharpness::Semi(0.5 + random.below(7) as f32 * 0.5));
        }
    }
    local_levels_agree_with_the_whole_refinement("cube with semi-sharp edges", &tags.finish().cage);
}

#[test]
fn a_semi_sharp_cube_has_a_surface_whose_regular_faces_are_exact() {
    let cube = jittered(&crate::test_support::cube(), 0.1, 31);
    let mut tags = crate::builder::CageBuilder::new(&cube);
    let edge_ids: Vec<_> = cube.edges().map(|(id, _)| id).collect();
    for (k, id) in edge_ids.into_iter().enumerate() {
        tags.set_sharpness(id, Sharpness::Semi(1.0 + (k % 3) as f32));
    }
    exact_on("semi-sharp cube", &tags.finish().cage);
}
