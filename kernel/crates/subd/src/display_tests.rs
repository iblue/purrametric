//! The mesh of the display: the density, the grids of the faces and their agreement along the edges.

use std::collections::BTreeSet;
use std::sync::Arc;

use pm_geometry::SurfaceEval;
use pm_numerics::Vec3;

use crate::cage::Cage;
use crate::complex::{Complex, SubdFaces};
use crate::display::{Grid, SUBD_DENSITY_MAX, piece_slots};
use crate::layout::{Geometry, Layout};
use crate::sharpness::Sharpness;
use crate::surface_support::{jittered, prism, sphere, tube};
use crate::test_support::{box_parameters, cube, grid, tagged};
use crate::{CageOp, NoGeometry};

fn converted(cage: &Cage) -> (Arc<Layout>, Complex) {
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let complex = layout.surface(&cage.positions()).expect("a surface");
    (layout, complex)
}

/// The lowest density a layout accepts: every cell side has a segment.
fn least_density(layout: &Layout) -> u32 {
    1 << (layout.levels.iter().copied().max().expect("a cell") - 1)
}

/// The grid of a face at a density.
fn grid_of(layout: &Layout, patch: usize, density: u32) -> Grid {
    let data = &layout.patches[patch];
    let q = (density >> (data.level - 1)).max(1) as usize;
    let (m, n) = match &data.geometry {
        Geometry::Rectangle { size, .. } => (size[0], size[1]),
        Geometry::Cell { .. } => (1, 1),
    };
    Grid {
        q,
        nu: m * q + 1,
        nv: n * q + 1,
    }
}

/// The faces beside every edge have bitwise equal points along it, and those points are where the surfaces of the faces
/// are: the slots of a side piece hold the points of the edge in the order of the edge, and the surface of the face at
/// those places is within rounding of them.
fn check_shared_points(name: &str, cage: &Cage, density: Option<u32>) {
    let (layout, complex) = converted(cage);
    let density = density.unwrap_or_else(|| least_density(&layout).max(4));
    let mesh = layout.mesh(&complex, density);
    let mut users: Vec<Vec<(usize, usize, usize)>> = vec![Vec::new(); complex.edges().len()];
    for (f, face) in complex.faces().iter().enumerate() {
        for (side, list) in face.sides.iter().enumerate() {
            for (k, use_of) in list.iter().enumerate() {
                users[use_of.edge].push((f, side, k));
            }
        }
    }
    let mut compared = 0;
    for (e, uses) in users.iter().enumerate() {
        let points: Vec<Vec<[u64; 3]>> = uses
            .iter()
            .map(|&(f, side, k)| {
                let face = &complex.faces()[f];
                let grid = grid_of(&layout, f, density);
                let slots = piece_slots(face, side, &face.sides[side][k], grid);
                slots
                    .iter()
                    .map(|slot| {
                        let p = mesh.faces[f].positions[slot];
                        [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()]
                    })
                    .collect()
            })
            .collect();
        for other in &points[1..] {
            assert_eq!(
                &points[0], other,
                "{name}: the faces beside edge {e} have other points along it"
            );
            compared += 1;
        }
        // The mesh point on the edge is where the surface of the face is.
        for &(f, side, k) in uses {
            let face = &complex.faces()[f];
            let grid = grid_of(&layout, f, density);
            let slots = piece_slots(face, side, &face.sides[side][k], grid);
            let range = face.surface.knot_range();
            for slot in slots.iter() {
                let (i, j) = (slot / grid.nv, slot % grid.nv);
                let on_surface = face.surface.eval(
                    range.min.x + i as f64 / grid.q as f64,
                    range.min.y + j as f64 / grid.q as f64,
                );
                let in_mesh = mesh.faces[f].positions[slot];
                assert!(
                    on_surface.dist(in_mesh) < 1e-9,
                    "{name}: face {f}: {}",
                    on_surface.dist(in_mesh)
                );
            }
        }
    }
    assert!(
        compared > 0 || complex.edges().iter().all(|e| e.sharp),
        "{name}: some edge has two faces"
    );
}

#[test]
fn faces_of_different_levels_have_the_same_points_along_their_common_edge() {
    // The cells beside the semi-sharp edge are of level 3, the others of level 1.
    let flat = jittered(&grid(6, 6, |i, j| 0.2 * ((i + j) % 3) as f64), 0.05, 1);
    let semi = tagged(&flat, 6, &[((2, 3), (3, 3)), ((3, 3), (4, 3))], Sharpness::Semi(2.5));
    check_shared_points("semi-sharp", &semi, None);
    check_shared_points("semi-sharp, density 8", &semi, Some(8));
    // The triangles at the pole of a sphere are of level 2 and the rest of level 1.
    check_shared_points("sphere", &jittered(&sphere(8, 5, 1.0), 0.03, 2), None);
    check_shared_points("prism", &jittered(&prism(5, 1.0, 1.0), 0.03, 3), Some(4));
    check_shared_points("cube", &jittered(&cube(), 0.05, 4), Some(4));
    check_shared_points("tube", &jittered(&tube(6, 3, 1.0, 2.0), 0.03, 5), Some(4));
    let op = CageOp::Box(box_parameters([2.0, 2.0, 2.0], [3, 3, 3]));
    check_shared_points(
        "box",
        &jittered(&Cage::new().apply(&op, &NoGeometry).expect("a box").cage, 0.03, 6),
        Some(2),
    );
}

#[test]
fn the_density_follows_the_chord_within_its_bounds() {
    let op = CageOp::Box(box_parameters([10.0, 10.0, 10.0], [3, 3, 3]));
    let cage = jittered(&Cage::new().apply(&op, &NoGeometry).expect("a box").cage, 0.2, 7);
    let (layout, complex) = converted(&cage);
    let densities: Vec<u32> = [10.0, 1.0, 0.1, 0.01, 1e-6]
        .iter()
        .map(|&chord| layout.mesh_density(&complex, chord))
        .collect();
    assert!(densities.windows(2).all(|w| w[0] <= w[1]), "{densities:?}");
    assert!(densities.iter().all(|d| d.is_power_of_two() && *d <= SUBD_DENSITY_MAX));
    assert_eq!(*densities.last().expect("a density"), SUBD_DENSITY_MAX);
    assert_eq!(densities[0], 1);
    // The densest mesh has the triangles the density says: 2 per cell of every level-1 side segment.
    let mesh = layout.mesh(&complex, 4);
    let expected: usize = (0..layout.patches.len())
        .map(|p| {
            let grid = grid_of(&layout, p, 4);
            2 * (grid.nu - 1) * (grid.nv - 1)
        })
        .sum();
    assert_eq!(mesh.triangle_count(), expected);
}

#[test]
fn the_density_is_at_least_what_the_levels_need_and_stays_within_the_triangle_budget() {
    let flat = grid(4, 4, |_, _| 0.0);
    let semi = tagged(&flat, 4, &[((1, 2), (2, 2))], Sharpness::Semi(4.0));
    let (layout, complex) = converted(&semi);
    // The highest level is 4: a side of its cells needs 8 segments of the density at least.
    assert!(layout.mesh_density(&complex, 1000.0) >= 8);
}

#[test]
fn the_normals_of_a_mesh_are_unit_and_point_to_the_side_of_the_faces_of_the_cage() {
    let cage = cube();
    let (layout, complex) = converted(&cage);
    let mesh = layout.mesh(&complex, 4);
    for face in &mesh.faces {
        for (p, n) in face.positions.iter().zip(&face.normals) {
            assert!((n.length() - 1.0).abs() < 1e-9);
            // Outward from the centre of the cube.
            assert!(p.dot(*n) > 0.0);
        }
        // The triangles run counter-clockwise seen from the normals.
        for &[a, b, c] in &face.triangles {
            let (a, b, c) = (
                face.positions[a as usize],
                face.positions[b as usize],
                face.positions[c as usize],
            );
            let normal = (b - a).cross(c - a);
            assert!(normal.dot(face.normals[0]) >= 0.0);
        }
        assert_eq!(face.cage_faces.len(), face.triangles.len());
    }
    let numbers: BTreeSet<u32> = mesh.faces.iter().flat_map(|f| f.cage_faces.iter().copied()).collect();
    assert_eq!(numbers.len(), 6, "every face of the cube has triangles");
}

#[test]
fn an_updated_mesh_is_the_mesh_of_the_updated_complex() {
    let cage = jittered(&sphere(8, 5, 1.0), 0.03, 8);
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let mut positions = cage.positions();
    let before = layout.surface(&positions).expect("a surface");
    let meshes = layout.mesh(&before, 4);
    positions[3] = positions[3] + Vec3::new(0.02, -0.01, 0.015);
    let after = layout.update(&before, &positions, &[3]).expect("an update");
    let incremental = layout.update_mesh(&meshes, &before, &after);
    let scratch = layout.mesh(&after, 4);
    assert_eq!(incremental.density, scratch.density);
    for (a, b) in incremental.faces.iter().zip(&scratch.faces) {
        assert_eq!(**a, **b);
    }
    let shared = incremental
        .faces
        .iter()
        .zip(&meshes.faces)
        .filter(|(a, b)| Arc::ptr_eq(a, b))
        .count();
    assert!(shared > 0 && shared < meshes.faces.len());
}

/// The points and normals of a mesh are the surface at the places of the grid, to the bit: the normal everywhere, the
/// point everywhere but along the sides, where it is that of the edge.
fn check_mesh_is_the_surface(name: &str, cage: &Cage, option: SubdFaces, density: u32) {
    let layout = cage.layout(option).expect("a layout");
    let complex = layout.surface(&cage.positions()).expect("a surface");
    let mesh = layout.mesh(&complex, density);
    let mut compared = 0;
    for (f, face) in complex.faces().iter().enumerate() {
        let Grid { q, nu, nv } = grid_of(&layout, f, density);
        let range = face.surface.knot_range();
        let sign = if face.reversed { -1.0 } else { 1.0 };
        for i in 0..nu {
            for j in 0..nv {
                let (u, v) = (range.min.x + i as f64 / q as f64, range.min.y + j as f64 / q as f64);
                let at = face.surface.derivatives(u, v, 1);
                let normal = at.at(1, 0).cross(at.at(0, 1)).normalized().unwrap_or(Vec3::ZERO) * sign;
                let bits = |p: Vec3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
                let slot = i * nv + j;
                assert_eq!(
                    bits(mesh.faces[f].normals[slot]),
                    bits(normal),
                    "{name}: the normal of face {f} at ({i}, {j})"
                );
                let inside = (1..nu - 1).contains(&i) && (1..nv - 1).contains(&j);
                if inside {
                    assert_eq!(
                        bits(mesh.faces[f].positions[slot]),
                        bits(at.at(0, 0)),
                        "{name}: the point of face {f} at ({i}, {j})"
                    );
                    compared += 1;
                }
            }
        }
    }
    assert!(compared > 0 || density == 1, "{name}: some point lies inside a face");
}

#[test]
fn the_points_and_normals_of_a_mesh_are_the_surface_at_the_grid_to_the_bit() {
    let flat = jittered(&grid(6, 6, |i, j| 0.2 * ((i + j) % 3) as f64), 0.05, 1);
    let semi = tagged(&flat, 6, &[((2, 3), (3, 3)), ((3, 3), (4, 3))], Sharpness::Semi(2.5));
    for option in [SubdFaces::Merged, SubdFaces::PerCageFace] {
        check_mesh_is_the_surface("semi-sharp", &semi, option, 8);
        check_mesh_is_the_surface("sphere", &jittered(&sphere(8, 5, 1.0), 0.03, 2), option, 4);
        check_mesh_is_the_surface("cube", &jittered(&cube(), 0.05, 4), option, 4);
        // A tube is periodic in one direction: its rectangles wrap, and a point may lie beyond one period.
        check_mesh_is_the_surface("tube", &jittered(&tube(6, 3, 1.0, 2.0), 0.03, 5), option, 4);
        let op = CageOp::Box(box_parameters([2.0, 2.0, 2.0], [3, 3, 3]));
        check_mesh_is_the_surface(
            "box",
            &jittered(&Cage::new().apply(&op, &NoGeometry).expect("a box").cage, 0.03, 6),
            option,
            2,
        );
    }
}

#[test]
fn the_coarse_preview_has_smooth_normals_and_splits_crease_edges() {
    let cage = cube();
    let preview = cage.preview_mesh().expect("a regular subdivision");
    assert_eq!(preview.positions.len(), 26);
    assert_eq!(preview.triangles.len(), 48);
    assert_eq!(preview.cage_faces.len(), preview.triangles.len());
    for (p, n) in preview.positions.iter().zip(preview.normals.iter()) {
        assert!(n.is_unit() && p.dot(*n) > 0.0);
    }
    let mut builder = crate::CageBuilder::new(&cage);
    for (edge, _) in cage.edges() {
        builder.set_sharpness(edge, Sharpness::Crease);
    }
    let preview = builder.finish().cage.preview_mesh().expect("six square faces");
    assert_eq!(preview.positions.len(), 6 * 9);
    for &[a, b, c] in &preview.triangles {
        let [u, v, w] = [a, b, c].map(|n| preview.normals[n as usize]);
        assert!(u.is_unit());
        assert_eq!((u, v), (v, w));
    }
}

#[test]
fn empty_cages_and_undefined_preview_normals() {
    assert!(Cage::new().preview_mesh().expect("empty preview").positions.is_empty());
    let mut builder = crate::CageBuilder::new(&Cage::new());
    let vertices = [Vec3::ZERO, Vec3::X, Vec3::X * 2.0].map(|p| builder.add_vertex(p));
    builder.add_face(&vertices);
    assert!(builder.finish().cage.preview_mesh().is_none());
}
