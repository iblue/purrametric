//! Tests of the refinement: the rules against the uniform B-spline, the creases, the two levels of a fading
//! sharpness, the stencils against the positions, the limit.

use std::collections::BTreeMap;

use pm_geometry::insert_knot;
use pm_numerics::Vec3;

use super::*;
use crate::test_support::{cube, grid, grid_vertex, grid_with, tagged};
use crate::{Cage, CageBuilder, CageOp, NoGeometry, Stencil, test_support};

fn positions(cage: &Cage) -> Mesh<Vec3> {
    Mesh::from_cage(cage, |id, _| cage.vertex(id).position())
}

fn stencils(cage: &Cage) -> Mesh<Stencil> {
    Mesh::from_cage(cage, |_, rank| Stencil::unit(rank))
}

fn near(a: Vec3, b: Vec3, tol: f64) -> bool {
    (a - b).length() <= tol
}

fn assert_points_near(a: &Mesh<Vec3>, b: &Mesh<Vec3>, tol: f64) {
    assert_eq!(a.point_count(), b.point_count());
    for (k, (&p, &q)) in a.points().iter().zip(b.points()).enumerate() {
        assert!(near(p, q, tol), "point {k}: {p:?} against {q:?}");
    }
}

// The refinement as a cage.

#[test]
fn a_subdivided_cage_refines_to_the_same_points_and_keeps_its_tags() {
    let mut builder = CageBuilder::new(&cube());
    let ring = builder.cage().topology().face_ids()[0];
    let corners = builder.cage().face(ring).corners().to_vec();
    for i in 0..corners.len() {
        let edge = builder
            .edge_between(corners[i], corners[(i + 1) % corners.len()])
            .unwrap();
        builder.set_sharpness(edge, Sharpness::Crease);
    }
    builder.set_corner(corners[0], true);
    let cage = builder.finish().cage;
    let (fine, parents) = cage.subdivided();
    fine.check().unwrap();
    assert_eq!((fine.vertex_count(), fine.face_count()), (26, 24));
    assert_eq!(parents.iter().filter(|&&f| f == ring).count(), 4);
    let mesh = |cage: &Cage| Mesh::from_tagged_cage(cage, |id, _| cage.vertex(id).position());
    let expected = mesh(&cage).refine().mesh.refine().mesh;
    let found = mesh(&fine).refine().mesh;
    assert_eq!(expected.point_count(), found.point_count());
    for p in expected.points() {
        assert!(found.points().iter().any(|&q| near(*p, q, 1e-12)), "{p:?}");
    }
    let creases = |m: &Mesh<Vec3>| (0..m.edge_count()).filter(|&e| m.edge_sharpness(e).is_sharp()).count();
    assert_eq!(creases(&expected), creases(&found));
    assert_eq!((0..found.point_count()).filter(|&v| found.is_corner(v)).count(), 1);
}

// The rules against the uniform cubic B-spline.

/// The points of a net of a uniform cubic B-spline after the insertion of every midpoint knot of its range, along both
/// directions with `insert_knot` of the geometry, keyed by their position in a net of twice the density (doubled
/// coordinates); only the points whose three knots lie in the refined range, which the refined net holds exactly.
fn knot_refined(net: &[Vec<Vec3>]) -> BTreeMap<(i64, i64), Vec3> {
    fn pass(count: usize, lines: Vec<Vec<Vec3>>) -> (Vec<i64>, Vec<Vec<Vec3>>) {
        let mut knots: Vec<f64> = (0..count + 4).map(|k| k as f64).collect();
        let mut weighted: Vec<Vec<(Vec3, f64)>> = lines
            .into_iter()
            .map(|line| line.into_iter().map(|p| (p, 1.0)).collect())
            .collect();
        for k in 3..count {
            insert_knot(3, &mut knots, &mut weighted, k as f64 + 0.5);
        }
        // The point j has the knots j + 1 to j + 3; it is in the refined range if they all are.
        let doubled: Vec<i64> = (0..weighted[0].len())
            .map(|j| {
                let (a, b, c) = (knots[j + 1], knots[j + 2], knots[j + 3]);
                if a >= 3.0 && c <= count as f64 {
                    (2.0 * ((a + b + c) / 3.0 - 2.0)).round() as i64
                } else {
                    i64::MIN
                }
            })
            .collect();
        (
            doubled,
            weighted
                .into_iter()
                .map(|line| line.into_iter().map(|(p, _)| p).collect())
                .collect(),
        )
    }
    let (rows, columns) = (net.len(), net[0].len());
    let (dx, refined_rows) = pass(columns, net.to_vec());
    let transposed: Vec<Vec<Vec3>> = (0..refined_rows[0].len())
        .map(|i| refined_rows.iter().map(|row| row[i]).collect())
        .collect();
    let (dy, refined) = pass(rows, transposed);
    let mut out = BTreeMap::new();
    for (i, line) in refined.iter().enumerate() {
        for (j, &p) in line.iter().enumerate() {
            if dx[i] != i64::MIN && dy[j] != i64::MIN {
                out.insert((dx[i], dy[j]), p);
            }
        }
    }
    out
}

/// The coordinates in a net of twice the density of the points of a grid refined once, measured from the grid point
/// (`offset`, `offset`).
fn doubled_coordinates(coarse: &Mesh<Vec3>, refined: &Refined<Vec3>, nx: usize, offset: i64) -> Vec<(i64, i64)> {
    let grid_point = |v: usize| ((v % (nx + 1)) as i64, (v / (nx + 1)) as i64);
    refined
        .origins
        .iter()
        .map(|&origin| match origin {
            PointOrigin::Vertex(v) => {
                let (i, j) = grid_point(v);
                (2 * (i + offset), 2 * (j + offset))
            }
            PointOrigin::Edge(e) => {
                let [a, b] = coarse.edge_ends(e);
                let ((ia, ja), (ib, jb)) = (grid_point(a), grid_point(b));
                (ia + ib + 2 * offset, ja + jb + 2 * offset)
            }
            PointOrigin::Face(f) => {
                let corners = coarse.face_vertices(f);
                let (si, sj) = corners
                    .iter()
                    .map(|&v| grid_point(v as usize))
                    .fold((0, 0), |(si, sj), (i, j)| (si + 2 * i, sj + 2 * j));
                (si / 4 + 2 * offset, sj / 4 + 2 * offset)
            }
        })
        .collect()
}

fn wobble(i: usize, j: usize) -> Vec3 {
    Vec3::new(
        i as f64 + 0.1 * ((i * 7 + j * 3) % 5) as f64,
        j as f64 + 0.1 * ((i * 2 + j * 5) % 7) as f64,
        0.3 * ((i * i + 3 * j) % 9) as f64,
    )
}

#[test]
fn a_regular_grid_refines_as_the_knot_insertion_of_its_uniform_bicubic_spline() {
    let (nx, ny) = (8, 7);
    let cage = grid_with(nx, ny, wobble);
    let coarse = positions(&cage);
    let refined = coarse.refine();
    let net: Vec<Vec<Vec3>> = (0..=ny).map(|j| (0..=nx).map(|i| wobble(i, j)).collect()).collect();
    let expected = knot_refined(&net);
    let mut compared = 0;
    for (key, &p) in doubled_coordinates(&coarse, &refined, nx, 0)
        .iter()
        .zip(refined.mesh.points())
    {
        if let Some(&q) = expected.get(key) {
            assert!(near(p, q, 1e-12), "{key:?}: {p:?} against {q:?}");
            compared += 1;
        }
    }
    // The points two rings or more inside the boundary: vertices, edge points and face points.
    assert!(compared >= 40, "{compared}");
}

#[test]
fn a_boundary_follows_the_phantom_row_and_a_corner_the_phantom_point() {
    for (nx, ny) in [(1, 1), (2, 1), (3, 2), (4, 4)] {
        let cage = grid_with(nx, ny, wobble);
        let coarse = positions(&cage);
        let refined = coarse.refine();
        // The net with two phantom layers on every side, extrapolated linearly: the first layer is the phantom row
        // 2 P0 − P1, and in the corner 4 P00 − 2 P10 − 2 P01 + P11.
        let extend = |line: Vec<Vec3>| {
            let n = line.len();
            let left = line[0] * 2.0 - line[1];
            let right = line[n - 1] * 2.0 - line[n - 2];
            let mut out = vec![left * 2.0 - line[0], left];
            out.extend(line.iter().copied());
            out.push(right);
            out.push(right * 2.0 - line[n - 1]);
            out
        };
        let rows: Vec<Vec<Vec3>> = (0..=ny)
            .map(|j| extend((0..=nx).map(|i| wobble(i, j)).collect()))
            .collect();
        let columns = rows[0].len();
        let below = |a: &Vec<Vec3>, b: &Vec<Vec3>| (0..columns).map(|i| a[i] * 2.0 - b[i]).collect::<Vec<_>>();
        let (first, last) = (&rows[0], &rows[ny]);
        let bottom1 = below(first, &rows[1]);
        let bottom2 = below(&bottom1, first);
        let top1 = below(last, &rows[ny - 1]);
        let top2 = below(&top1, last);
        let mut net = vec![bottom2, bottom1];
        net.extend(rows);
        net.push(top1);
        net.push(top2);

        let expected = knot_refined(&net);
        let keys = doubled_coordinates(&coarse, &refined, nx, 2);
        for (key, &p) in keys.iter().zip(refined.mesh.points()) {
            let q = expected
                .get(key)
                .unwrap_or_else(|| panic!("{key:?} is in the refined range"));
            assert!(near(p, *q, 1e-12), "{nx}x{ny} {key:?}: {p:?} against {q:?}");
        }
        assert_eq!(keys.len(), refined.mesh.point_count());
    }
}

// Sharpness over the levels.

/// A box of 4 × 4 × 4 faces with the edges of its equator tagged.
fn box_with_equator(sharpness: Sharpness) -> Cage {
    let op = CageOp::Box(test_support::box_parameters([4.0; 3], [4; 3]));
    let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    let on_equator = |v: crate::CageVertexId| (cage.vertex(v).position().z - 2.0).abs() < 1e-12;
    let tagged: Vec<_> = cage
        .edges()
        .filter(|(_, e)| e.vertices().iter().all(|&v| on_equator(v)))
        .map(|(id, _)| id)
        .collect();
    assert_eq!(tagged.len(), 16);
    let mut builder = CageBuilder::new(&cage);
    for id in tagged {
        builder.set_sharpness(id, sharpness);
    }
    // The vertices are moved off the planes of the box, so that smooth and sharp rules give different points.
    let ids: Vec<_> = cage.vertices().map(|(id, _)| id).collect();
    for id in ids {
        let number = cage.vertex(id).number() as usize;
        let offset = |salt: usize| ((number * 37 + salt * 11) % 13) as f64 / 13.0 - 0.5;
        builder.set_position(
            id,
            cage.vertex(id).position() + Vec3::new(offset(1), offset(2), offset(3)) * 0.3,
        );
    }
    builder.finish().cage
}

fn clear_creases(mesh: &mut Mesh<Vec3>) {
    for s in &mut mesh.sharpness {
        if *s == Sharpness::Crease {
            *s = Sharpness::Smooth;
        }
    }
}

#[test]
fn a_sharpness_of_n_equals_n_sharp_steps_and_then_smooth() {
    for n in 1..=3 {
        let mut semi = positions(&box_with_equator(Sharpness::Semi(n as f32)));
        let mut crease = positions(&box_with_equator(Sharpness::Crease));
        for _ in 0..n {
            semi = semi.refine().mesh;
            crease = crease.refine().mesh;
        }
        assert_points_near(&semi, &crease, 1e-12);
        // The edges of the semi-sharp cage are smooth now; those of the crease are sharp for ever.
        assert!((0..semi.edge_count()).all(|e| semi.edge_sharpness(e) == Sharpness::Smooth));
        assert!((0..crease.edge_count()).any(|e| crease.edge_sharpness(e) == Sharpness::Crease));
        clear_creases(&mut crease);
        assert_eq!(semi.sharpness, crease.sharpness);
        assert_points_near(&semi.refine().mesh, &crease.refine().mesh, 1e-12);
    }
}

#[test]
fn a_fractional_sharpness_blends_the_smooth_and_the_sharp_step() {
    let smooth = positions(&box_with_equator(Sharpness::Smooth)).refine().mesh;
    let sharp = positions(&box_with_equator(Sharpness::Crease)).refine().mesh;
    for s in [0.25_f32, 0.5, 0.75] {
        let blended = positions(&box_with_equator(Sharpness::Semi(s))).refine().mesh;
        let weight = f64::from(s);
        let mut changed = 0;
        for k in 0..blended.point_count() {
            let expected = smooth.points()[k] * (1.0 - weight) + sharp.points()[k] * weight;
            assert!(near(blended.points()[k], expected, 1e-12), "{s}: point {k}");
            if !near(smooth.points()[k], sharp.points()[k], 1e-9) {
                changed += 1;
            }
        }
        assert!(changed > 0, "the crease changes the surface");
    }
}

#[test]
fn a_sharpness_between_one_and_two_is_a_sharp_step_and_then_a_blend() {
    let first = positions(&box_with_equator(Sharpness::Semi(1.5))).refine().mesh;
    // The first step is the step of a crease: a sharpness above 1 stays sharp through it.
    let crease_step = positions(&box_with_equator(Sharpness::Crease)).refine().mesh;
    assert_points_near(&first, &crease_step, 1e-12);
    // The halves of the equator edges are Semi(0.5) now; the second step blends the smooth and the sharp step of that.
    let semi_edges = (0..first.edge_count())
        .filter(|&e| first.edge_sharpness(e) == Sharpness::Semi(0.5))
        .count();
    assert_eq!(semi_edges, 32);
    let mut as_smooth = first.clone();
    let mut as_sharp = first.clone();
    for e in 0..first.edge_count() {
        if first.edge_sharpness(e) == Sharpness::Semi(0.5) {
            as_smooth.sharpness[e] = Sharpness::Smooth;
            as_sharp.sharpness[e] = Sharpness::Crease;
        }
    }
    let (smooth, sharp, blended) = (as_smooth.refine().mesh, as_sharp.refine().mesh, first.refine().mesh);
    for k in 0..blended.point_count() {
        let expected = smooth.points()[k] * 0.5 + sharp.points()[k] * 0.5;
        assert!(near(blended.points()[k], expected, 1e-12), "point {k}");
    }
}

#[test]
fn the_two_halves_of_an_edge_inherit_the_sharpness_less_one() {
    let cage = tagged(
        &grid(4, 4, |_, _| 0.0),
        4,
        &[((1, 2), (2, 2)), ((2, 2), (3, 2)), ((1, 1), (1, 2))],
        Sharpness::Semi(2.5),
    );
    let cage = tagged(&cage, 4, &[((2, 1), (2, 2))], Sharpness::Crease);
    let coarse = positions(&cage);
    let refined = coarse.refine().mesh;
    for e in 0..coarse.edge_count() {
        let inherited = coarse.edge_sharpness(e).after_step();
        assert_eq!(refined.edge_sharpness(2 * e), inherited, "edge {e}");
        assert_eq!(refined.edge_sharpness(2 * e + 1), inherited, "edge {e}");
        let [a, b] = coarse.edge_ends(e);
        let vertices = coarse.point_count();
        assert_eq!(refined.edge_ends(2 * e), [a, vertices + e]);
        assert_eq!(refined.edge_ends(2 * e + 1), [vertices + e, b]);
    }
    // The edges inside the faces are smooth.
    assert!((2 * coarse.edge_count()..refined.edge_count()).all(|e| refined.edge_sharpness(e) == Sharpness::Smooth));
    // Semi(2.5) → Semi(1.5), a boundary edge stays a crease, a crease stays a crease.
    assert!((0..refined.edge_count()).any(|e| refined.edge_sharpness(e) == Sharpness::Semi(1.5)));
    assert!((0..refined.edge_count()).any(|e| refined.edge_sharpness(e) == Sharpness::Crease));
}

#[test]
fn a_tagged_corner_stays_a_corner_and_keeps_its_place() {
    let cage = grid(2, 2, |i, j| (i + j) as f64);
    let center = grid_vertex(&cage, 2, 1, 1);
    let mut builder = CageBuilder::new(&cage);
    builder.set_corner(center, true);
    let cage = builder.finish().cage;
    let coarse = positions(&cage);
    let rank = cage.topology().vertex_index(center).expect("a vertex").at();
    assert!(coarse.is_corner(rank));
    let mut mesh = coarse.clone();
    for _ in 0..3 {
        mesh = mesh.refine().mesh;
        assert!(mesh.is_corner(rank));
        assert!(near(mesh.points()[rank], cage.vertex(center).position(), 1e-15));
    }
    // The vertex points that came from other vertices and the edge and face points are no corners.
    assert_eq!((0..mesh.point_count()).filter(|&v| mesh.is_corner(v)).count(), 1 + 4);
}

// The structure of a refined mesh.

#[test]
fn a_step_makes_quads_and_counts_as_the_rules_say() {
    let cage = grid(3, 2, |_, _| 0.0);
    let coarse = positions(&cage);
    let refined = coarse.refine();
    let (v, e, f) = (coarse.point_count(), coarse.edge_count(), coarse.face_count());
    let mesh = &refined.mesh;
    assert_eq!(mesh.point_count(), v + e + f);
    assert_eq!(mesh.face_count(), 4 * f);
    assert_eq!(mesh.edge_count(), 2 * e + 4 * f);
    // The Euler characteristic stays.
    let chi = |m: &Mesh<Vec3>| m.point_count() as i64 - m.edge_count() as i64 + m.face_count() as i64;
    assert_eq!(chi(mesh), chi(&coarse));
    assert!((0..mesh.face_count()).all(|k| mesh.face_vertices(k).len() == 4));
    // Every edge has one face on a boundary and two inside.
    for k in 0..mesh.edge_count() {
        let on_boundary = k < 2 * e && coarse.edge_faces(k / 2).1.is_none();
        assert_eq!(mesh.edge_faces(k).1.is_none(), on_boundary, "edge {k}");
    }
}

#[test]
fn a_face_of_n_sides_becomes_n_quads_with_their_parents() {
    let mut builder = CageBuilder::new(&Cage::new());
    let ring: Vec<_> = (0..5)
        .map(|k| builder.add_vertex(Vec3::new(f64::from(k), f64::from(k * k % 3), 0.0)))
        .collect();
    builder.add_face(&ring);
    let cage = builder.finish().cage;
    assert!(cage.check().is_ok());
    let coarse = positions(&cage);
    let refined = coarse.refine();
    assert_eq!(refined.mesh.face_count(), 5);
    for (k, parent) in refined.parents.iter().enumerate() {
        assert_eq!(*parent, FaceParent { face: 0, corner: k });
        // The quad at corner k: its vertex point, the point of the next edge, the face point, the point of the edge
        // before.
        let quad = refined.mesh.face_vertices(k);
        let sides = coarse.face_edges(0);
        let (here, behind) = (sides[k] as usize, sides[(k + 4) % 5] as usize);
        assert_eq!(
            quad,
            &[
                coarse.face_vertices(0)[k],
                (coarse.point_count() + here) as u32,
                (coarse.point_count() + coarse.edge_count()) as u32,
                (coarse.point_count() + behind) as u32
            ]
        );
        assert_eq!(refined.origins[quad[0] as usize], PointOrigin::Vertex(k));
        assert_eq!(refined.origins[quad[1] as usize], PointOrigin::Edge(here));
        assert_eq!(refined.origins[quad[2] as usize], PointOrigin::Face(0));
        assert_eq!(refined.origins[quad[3] as usize], PointOrigin::Edge(behind));
    }
    // The face point is the average of the corners.
    let average = ring
        .iter()
        .map(|&v| cage.vertex(v).position())
        .fold(Vec3::ZERO, |s, p| s + p)
        * 0.2;
    assert!(near(refined.mesh.points()[10], average, 1e-15));
}

#[test]
fn the_points_of_a_step_follow_the_table_of_the_rules() {
    // One quad cell of a closed cube: the face point, an edge point and a vertex point by hand.
    let cage = cube();
    let coarse = positions(&cage);
    let refined = coarse.refine();
    let v = coarse.point_count();
    let e = coarse.edge_count();
    // Face point: the average of its four corners.
    let face_point = refined.mesh.points()[v + e];
    let corners = coarse.face_vertices(0);
    let average = corners
        .iter()
        .map(|&c| coarse.points()[c as usize])
        .fold(Vec3::ZERO, |s, p| s + p)
        * 0.25;
    assert!(near(face_point, average, 1e-15));
    // Edge point, smooth: (v0 + v1 + f0 + f1) / 4.
    let [a, b] = coarse.edge_ends(0);
    let (f0, f1) = coarse.edge_faces(0);
    let f1 = f1.expect("a closed cage");
    let expected = (coarse.points()[a]
        + coarse.points()[b]
        + refined.mesh.points()[v + e + f0]
        + refined.mesh.points()[v + e + f1])
        * 0.25;
    assert!(near(refined.mesh.points()[v], expected, 1e-15));
    // Vertex point of a vertex of valence 3: ((n − 2) v + Σ neighbours / n + Σ face points / n) / n.
    let vertex = 0;
    let mut neighbours = Vec3::ZERO;
    let mut face_points = Vec3::ZERO;
    for k in 0..coarse.edge_count() {
        let [p, q] = coarse.edge_ends(k);
        if p == vertex {
            neighbours = neighbours + coarse.points()[q];
        } else if q == vertex {
            neighbours = neighbours + coarse.points()[p];
        }
    }
    for k in 0..coarse.face_count() {
        if coarse.face_vertices(k).contains(&0) {
            face_points = face_points + refined.mesh.points()[v + e + k];
        }
    }
    let n = 3.0;
    let expected = (coarse.points()[vertex] * (n - 2.0) + neighbours * (1.0 / n) + face_points * (1.0 / n)) * (1.0 / n);
    assert!(near(refined.mesh.points()[vertex], expected, 1e-15));
}

#[test]
fn a_crease_vertex_and_a_corner_follow_their_rules() {
    let cage = tagged(
        &grid(2, 2, |i, j| (i * j) as f64),
        2,
        &[((0, 1), (1, 1)), ((1, 1), (2, 1))],
        Sharpness::Crease,
    );
    let coarse = positions(&cage);
    let refined = coarse.refine().mesh;
    let rank = |i, j| {
        cage.topology()
            .vertex_index(grid_vertex(&cage, 2, i, j))
            .expect("a vertex")
            .at()
    };
    // The crease vertex (1, 1): (a + 6 v + b) / 8 with its neighbours on the crease.
    let (a, v, b) = (
        coarse.points()[rank(0, 1)],
        coarse.points()[rank(1, 1)],
        coarse.points()[rank(2, 1)],
    );
    assert!(near(refined.points()[rank(1, 1)], (a + v * 6.0 + b) * 0.125, 1e-15));
    // A corner (an automatic corner of the boundary) stays where it is.
    assert!(near(refined.points()[rank(0, 0)], coarse.points()[rank(0, 0)], 1e-15));
    // A boundary vertex with two faces is a crease vertex of the boundary.
    let (a, v, b) = (
        coarse.points()[rank(0, 0)],
        coarse.points()[rank(1, 0)],
        coarse.points()[rank(2, 0)],
    );
    assert!(near(refined.points()[rank(1, 0)], (a + v * 6.0 + b) * 0.125, 1e-15));
}

#[test]
fn a_dart_is_refined_by_the_smooth_rule() {
    let cage = tagged(&grid_with(2, 2, wobble), 2, &[((1, 1), (2, 1))], Sharpness::Crease);
    let plain = grid_with(2, 2, wobble);
    let (dart, smooth) = (positions(&cage).refine().mesh, positions(&plain).refine().mesh);
    let rank = cage
        .topology()
        .vertex_index(grid_vertex(&cage, 2, 1, 1))
        .expect("a vertex")
        .at();
    // The dart vertex is placed as a smooth vertex; the points that differ are those the sharp edge touches.
    assert!(near(dart.points()[rank], smooth.points()[rank], 1e-15));
    let differing = (0..dart.point_count())
        .filter(|&k| !near(dart.points()[k], smooth.points()[k], 1e-12))
        .count();
    assert!(differing > 0);
}

// The mesh of a cage.

#[test]
fn the_mesh_of_a_cage_has_its_tags_and_its_boundary_as_creases() {
    let cage = tagged(&grid(3, 2, |_, _| 0.0), 3, &[((0, 0), (1, 0))], Sharpness::Smooth);
    let cage = tagged(&cage, 3, &[((1, 1), (2, 1))], Sharpness::Semi(1.5));
    let mesh = Mesh::from_cage(&cage, |id, rank| (id, rank));
    let topology = cage.topology();
    for e in 0..mesh.edge_count() {
        let edge = crate::EdgeIndex::from_at(e);
        let expected = if topology.is_boundary_edge(edge) {
            Sharpness::Crease
        } else {
            cage.edge(topology.edge_id(edge)).sharpness()
        };
        assert_eq!(mesh.edge_sharpness(e), expected);
        assert_eq!(mesh.edge_faces(e).1.is_none(), topology.is_boundary_edge(edge));
    }
    // The boundary edge tagged smooth is a crease all the same.
    assert!((0..mesh.edge_count()).any(|e| mesh.edge_sharpness(e) == Sharpness::Semi(1.5)));
    // The point of a vertex is the one the closure gave, with the id and the rank.
    for (rank, &(id, given)) in mesh.points().iter().enumerate() {
        assert_eq!(rank, given);
        assert_eq!(topology.vertex_id(crate::VertexIndex::from_at(rank)), id);
    }
    // The four corners of the grid are automatic corners, the other vertices are none.
    assert_eq!((0..mesh.point_count()).filter(|&v| mesh.is_corner(v)).count(), 4);
    assert_eq!(mesh.face_count(), 6);
    assert_eq!(mesh.face_edges(0).len(), 4);
}

// The stencils.

fn prism() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let ring = |z: f64, builder: &mut CageBuilder| -> Vec<_> {
        (0..5)
            .map(|k| {
                let angle = f64::from(k) * 1.256_637;
                builder.add_vertex(Vec3::new(pm_numerics::cos(angle), pm_numerics::sin(angle), z))
            })
            .collect()
    };
    let bottom = ring(0.0, &mut builder);
    let top = ring(1.0, &mut builder);
    builder.add_face(&top);
    let reversed: Vec<_> = bottom.iter().rev().copied().collect();
    builder.add_face(&reversed);
    for k in 0..5 {
        let next = (k + 1) % 5;
        builder.add_face(&[bottom[k], bottom[next], top[next], top[k]]);
    }
    builder.finish().cage
}

fn tetrahedron() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let [a, b, c, d] = [
        Vec3::new(1.0, 1.0, 1.0),
        Vec3::new(1.0, -1.0, -1.0),
        Vec3::new(-1.0, 1.0, -1.0),
        Vec3::new(-1.0, -1.0, 1.0),
    ]
    .map(|p| builder.add_vertex(p));
    for face in [[a, c, b], [a, b, d], [a, d, c], [b, c, d]] {
        builder.add_face(&face);
    }
    builder.finish().cage
}

/// Cages that use every rule: smooth and extraordinary vertices, boundaries, corners, darts, creases, semi-sharp edges
/// of several sharpness, faces that are no quads.
fn cages_with_every_rule() -> Vec<(&'static str, Cage)> {
    let mut mixed = tagged(
        &grid_with(4, 4, wobble),
        4,
        &[((0, 2), (1, 2)), ((1, 2), (2, 2))],
        Sharpness::Crease,
    );
    mixed = tagged(&mixed, 4, &[((2, 2), (3, 2)), ((3, 2), (3, 3))], Sharpness::Semi(1.5));
    mixed = tagged(&mixed, 4, &[((2, 1), (2, 2)), ((2, 2), (2, 3))], Sharpness::Semi(0.5));
    let mut builder = CageBuilder::new(&mixed);
    builder.set_corner(grid_vertex(&mixed, 4, 3, 1), true);
    mixed = builder.finish().cage;
    vec![
        ("cube", cube()),
        ("tetrahedron", tetrahedron()),
        ("pentagonal prism", prism()),
        ("grid with every tag", mixed),
        ("box with a semi-sharp equator", box_with_equator(Sharpness::Semi(2.25))),
    ]
}

#[test]
fn stencils_times_positions_are_the_positions_refined() {
    for (name, cage) in cages_with_every_rule() {
        assert_eq!(cage.check(), Ok(()), "{name}");
        let positions_level0: Vec<Vec3> = {
            let t = cage.topology();
            (0..t.vertex_count())
                .map(|v| cage.vertex(t.vertex_id(crate::VertexIndex::from_at(v))).position())
                .collect()
        };
        let mut by_position = positions(&cage);
        let mut by_stencil = stencils(&cage);
        for step in 1..=3 {
            let (p, s) = (by_position.refine(), by_stencil.refine());
            assert_eq!(p.origins, s.origins, "{name}");
            assert_eq!(p.parents, s.parents, "{name}");
            by_position = p.mesh;
            by_stencil = s.mesh;
            assert_eq!(by_position.edge_ends, by_stencil.edge_ends, "{name}");
            assert_eq!(by_position.sharpness, by_stencil.sharpness, "{name}");
            assert_eq!(by_position.corner, by_stencil.corner, "{name}");
            assert_eq!(by_position.face_vertices, by_stencil.face_vertices, "{name}");
            assert_eq!(by_position.face_edges, by_stencil.face_edges, "{name}");
            for k in 0..by_position.point_count() {
                let stencil = &by_stencil.points()[k];
                let applied = stencil.apply(&positions_level0);
                assert!(
                    near(applied, by_position.points()[k], 1e-11),
                    "{name} step {step} point {k}"
                );
                // The weights of a point of the surface sum to one: the refinement is affine.
                assert!(
                    (stencil.weight_sum() - 1.0).abs() < 1e-12,
                    "{name} step {step} point {k}"
                );
            }
        }
    }
}

// The limit.

/// The limit position of a vertex inside a mesh of quads without sharp edges: (n² v + 4 Σ edge neighbours + Σ opposite
/// corners) / (n (n + 5)).
fn smooth_limit(mesh: &Mesh<Vec3>, vertex: usize) -> Vec3 {
    let mut edge_sum = Vec3::ZERO;
    let mut n = 0.0;
    for e in 0..mesh.edge_count() {
        let [a, b] = mesh.edge_ends(e);
        if a == vertex || b == vertex {
            edge_sum = edge_sum + mesh.points()[if a == vertex { b } else { a }];
            n += 1.0;
        }
    }
    let mut diagonal_sum = Vec3::ZERO;
    for f in 0..mesh.face_count() {
        let corners = mesh.face_vertices(f);
        assert_eq!(corners.len(), 4);
        if let Some(at) = corners.iter().position(|&c| c as usize == vertex) {
            diagonal_sum = diagonal_sum + mesh.points()[corners[(at + 2) % 4] as usize];
        }
    }
    (mesh.points()[vertex] * (n * n) + edge_sum * 4.0 + diagonal_sum) * (1.0 / (n * (n + 5.0)))
}

#[test]
fn the_limit_position_of_a_smooth_vertex_is_the_same_on_every_level() {
    // A closed cage of quads with extraordinary vertices of valence 3, and a regular interior vertex.
    let cage = cube();
    let mut mesh = positions(&cage);
    let limits: Vec<Vec3> = (0..mesh.point_count()).map(|v| smooth_limit(&mesh, v)).collect();
    // The limit of the vertices of a cube of side 2 is at half the corner coordinates.
    for (v, limit) in limits.iter().enumerate() {
        assert!(near(*limit, mesh.points()[v] * 0.5, 1e-14), "vertex {v}");
    }
    for _ in 0..4 {
        mesh = mesh.refine().mesh;
        for (v, limit) in limits.iter().enumerate() {
            assert!(near(smooth_limit(&mesh, v), *limit, 1e-12), "vertex {v}");
        }
    }
    // The regular vertex of a grid with a dent: the interior vertices.
    let grid_cage = grid_with(6, 6, wobble);
    let mut mesh = positions(&grid_cage);
    let t = grid_cage.topology();
    let interior: Vec<usize> = (0..t.vertex_count())
        .filter(|&v| !t.is_boundary_vertex(crate::VertexIndex::from_at(v)))
        .collect();
    let limits: Vec<Vec3> = interior.iter().map(|&v| smooth_limit(&mesh, v)).collect();
    for _ in 0..3 {
        mesh = mesh.refine().mesh;
        for (&v, limit) in interior.iter().zip(&limits) {
            assert!(near(smooth_limit(&mesh, v), *limit, 1e-12), "vertex {v}");
        }
    }
}

#[test]
fn the_limit_position_of_a_crease_vertex_is_the_same_on_every_level() {
    let cage = tagged(
        &grid_with(4, 4, wobble),
        4,
        &[((0, 2), (1, 2)), ((1, 2), (2, 2)), ((2, 2), (3, 2)), ((3, 2), (4, 2))],
        Sharpness::Crease,
    );
    let mut mesh = positions(&cage);
    let rank = |i, j| {
        cage.topology()
            .vertex_index(grid_vertex(&cage, 4, i, j))
            .expect("a vertex")
            .at()
    };
    // (a + 4 v + b) / 6 along the crease and along the boundary.
    let limit = |m: &Mesh<Vec3>, a: usize, v: usize, b: usize| {
        (m.points()[a] + m.points()[v] * 4.0 + m.points()[b]) * (1.0 / 6.0)
    };
    let on_crease = [
        (rank(1, 2), rank(0, 2), rank(2, 2)),
        (rank(2, 2), rank(1, 2), rank(3, 2)),
    ];
    let wanted: Vec<Vec3> = on_crease.iter().map(|&(v, a, b)| limit(&mesh, a, v, b)).collect();
    for _ in 0..4 {
        mesh = mesh.refine().mesh;
        for (&(v, _, _), want) in on_crease.iter().zip(&wanted) {
            // The vertex keeps its rank; its neighbours along the crease are the points its two sharp edges join.
            let neighbours: Vec<usize> = (0..mesh.edge_count())
                .filter(|&e| mesh.edge_sharpness(e) == Sharpness::Crease)
                .filter_map(|e| {
                    let [p, q] = mesh.edge_ends(e);
                    (p == v).then_some(q).or((q == v).then_some(p))
                })
                .collect();
            assert_eq!(neighbours.len(), 2);
            assert!(near(limit(&mesh, neighbours[0], v, neighbours[1]), *want, 1e-12));
        }
    }
}

#[test]
fn six_steps_of_a_cube_converge() {
    let mut mesh = positions(&cube());
    let mut moves = Vec::new();
    for _ in 0..6 {
        let next = mesh.refine().mesh;
        // The vertex points of the cube's corners keep their rank: how far each moved.
        let moved = (0..8)
            .map(|v| (next.points()[v] - mesh.points()[v]).length())
            .fold(0.0, |most: f64, d| if d > most { d } else { most });
        moves.push(moved);
        mesh = next;
    }
    for pair in moves.windows(2) {
        assert!(pair[1] < pair[0], "the vertices move less each time: {moves:?}");
    }
    assert!(moves[5] < moves[0] / 16.0, "{moves:?}");
    // The corners approach their limit position at half their coordinate.
    let original = cube();
    for v in 0..8 {
        let limit = original
            .vertex(original.topology().vertex_id(crate::VertexIndex::from_at(v)))
            .position()
            * 0.5;
        assert!(
            near(mesh.points()[v], limit, 0.05),
            "vertex {v}: {:?} against {limit:?}",
            mesh.points()[v]
        );
    }
}

// The part of a mesh.

/// A 4 × 4 grid with a semi-sharp edge and a crease, whose faces are indexed row by row.
fn tagged_grid() -> Cage {
    let flat = grid(4, 4, |i, j| 0.1 * ((i * j) % 3) as f64);
    let semi = tagged(&flat, 4, &[((1, 2), (2, 2))], Sharpness::Semi(1.5));
    tagged(&semi, 4, &[((2, 1), (2, 2))], Sharpness::Crease)
}

#[test]
fn the_part_of_all_faces_is_the_mesh() {
    let whole = positions(&tagged_grid());
    let all: Vec<usize> = (0..whole.face_count()).collect();
    let part = whole.restricted(&all);
    assert_eq!(part.points, (0..whole.point_count()).collect::<Vec<_>>());
    assert_eq!(part.edges, (0..whole.edge_count()).collect::<Vec<_>>());
    assert_eq!(part.faces, all);
    assert!(part.artificial.iter().all(|&lost| !lost));
    assert_points_near(&part.mesh, &whole, 0.0);
    for e in 0..whole.edge_count() {
        assert_eq!(part.mesh.edge_ends(e), whole.edge_ends(e));
        assert_eq!(part.mesh.edge_sharpness(e), whole.edge_sharpness(e));
        assert_eq!(part.mesh.edge_faces(e), whole.edge_faces(e));
    }
    for f in 0..whole.face_count() {
        assert_eq!(part.mesh.face_vertices(f), whole.face_vertices(f));
        assert_eq!(part.mesh.face_edges(f), whole.face_edges(f));
    }
}

#[test]
fn the_maps_of_a_part_lead_back_to_the_elements_of_the_mesh() {
    let whole = positions(&tagged_grid());
    // The faces 5, 6, 9 and 10: the 2 × 2 block in the middle of the grid, with the tagged edges among its inner edges.
    let kept = [5, 6, 9, 10];
    let part = whole.restricted(&kept);
    assert_eq!(part.faces, kept);
    assert_eq!(
        (part.mesh.point_count(), part.mesh.edge_count(), part.mesh.face_count()),
        (9, 12, 4)
    );
    assert!(part.points.windows(2).all(|pair| pair[0] < pair[1]));
    assert!(part.edges.windows(2).all(|pair| pair[0] < pair[1]));
    for (k, &p) in part.points.iter().enumerate() {
        assert_eq!(part.mesh.points()[k], whole.points()[p]);
    }
    for (k, &e) in part.edges.iter().enumerate() {
        let ends = part.mesh.edge_ends(k).map(|v| part.points[v]);
        assert_eq!(ends, whole.edge_ends(e));
    }
    for (k, &f) in part.faces.iter().enumerate() {
        let corners: Vec<usize> = part
            .mesh
            .face_vertices(k)
            .iter()
            .map(|&v| part.points[v as usize])
            .collect();
        let original: Vec<usize> = whole.face_vertices(f).iter().map(|&v| v as usize).collect();
        assert_eq!(corners, original);
        let sides: Vec<usize> = part
            .mesh
            .face_edges(k)
            .iter()
            .map(|&e| part.edges[e as usize])
            .collect();
        let original: Vec<usize> = whole.face_edges(f).iter().map(|&e| e as usize).collect();
        assert_eq!(sides, original);
    }
}

#[test]
fn only_the_edges_that_lost_a_face_are_artificial_and_they_are_creases() {
    let whole = positions(&tagged_grid());
    let kept = [5, 6, 9, 10];
    let part = whole.restricted(&kept);
    for (k, &e) in part.edges.iter().enumerate() {
        let (first, second) = whole.edge_faces(e);
        let inside = |f: usize| kept.contains(&f);
        let lost = second.is_some_and(|other| inside(first) != inside(other));
        assert_eq!(part.artificial[k], lost, "edge {e}");
        if lost {
            assert_eq!(part.mesh.edge_sharpness(k), Sharpness::Crease, "edge {e}");
        } else {
            // The edges inside keep what they had, the semi-sharp and the crease among them; the boundary stays a crease.
            assert_eq!(part.mesh.edge_sharpness(k), whole.edge_sharpness(e), "edge {e}");
        }
    }
    assert_eq!(part.artificial.iter().filter(|&&lost| lost).count(), 8);
    assert!(
        part.edges
            .iter()
            .any(|&e| matches!(whole.edge_sharpness(e), Sharpness::Semi(_)))
    );
}

#[test]
fn a_vertex_whose_faces_are_all_in_the_part_refines_as_in_the_mesh() {
    let whole = positions(&tagged_grid());
    let part = whole.restricted(&[5, 6, 9, 10]);
    let (refined_whole, refined_part) = (whole.refine().mesh, part.mesh.refine().mesh);
    // Only the middle vertex has all four of its faces in the part: its point is that of the refinement of the whole
    // mesh, and the points of the edges and faces around it likewise.
    let middle = part
        .points
        .iter()
        .position(|&p| near(whole.points()[p], Vec3::new(2.0, 2.0, 0.1), 0.0))
        .expect("the middle vertex is in the part");
    assert!(near(
        refined_part.points()[middle],
        refined_whole.points()[part.points[middle]],
        1e-14
    ));
}

#[test]
fn continuous_crease_rounds_untagged_turns_and_preserves_tagged_corners() {
    let square = grid(1, 1, |_, _| 0.0);
    let mut builder = CageBuilder::new(&square);
    builder.set_corner(square.topology().vertex_ids()[1], true);
    let cage = builder.finish().cage;
    let mesh = Mesh::from_tagged_cage(&cage, |id, _| cage.vertex(id).position());
    assert!(positions(&cage).is_corner(0));
    assert!(!mesh.is_corner(0));
    assert!(mesh.is_corner(1));
    let refined = mesh.refine().mesh;
    assert_eq!(refined.points()[0], Vec3::new(0.125, 0.125, 0.0));
    assert_eq!(refined.points()[1], mesh.points()[1]);
    let c = cube();
    let mut builder = CageBuilder::new(&c);
    for (id, _) in c.edges() {
        builder.set_sharpness(id, Sharpness::Crease);
    }
    let cage = builder.finish().cage;
    let mesh = Mesh::from_tagged_cage(&cage, |id, _| cage.vertex(id).position());
    assert!((0..mesh.point_count()).all(|i| mesh.is_corner(i)));
    assert_points_near(&mesh.refine().mesh, &positions(&cage).refine().mesh, 0.0);
}
