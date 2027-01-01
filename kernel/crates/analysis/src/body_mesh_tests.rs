//! Tests of what the meshes of faces record about their points ([`crate::MeshEdge::samples`],
//! [`crate::FaceMesh::copies`]) and of the closed mesh of a solid joined from them ([`BodyMesh`]), on solids built by
//! hand: a box, a box with a cavity, a cylinder, a ball and a torus.

use std::collections::BTreeSet;
use std::f64::consts::{FRAC_PI_2, TAU};

use pm_geometric_algorithms::TriangleMesh;
use pm_geometry::{CurveEval, Surface, Torus};
use pm_naming::Token;
use pm_numerics::{MEASURE_ACCURACY, Transform, Vec3};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, BodyKind, Direction, Facing, World};

use crate::body_mesh::cut_at;
use crate::prelude::*;
use crate::tests::{add_box, crescent_prism, frame, name, solid_ball, solid_box, solid_cylinder};
use crate::{BodyMesh, BodyMeshError, FaceMesh, MeshQuality, Tessellation};

/// The quality of the tests: a chord of 0.01 mm and 0.2 rad between normals.
fn quality() -> MeshQuality {
    MeshQuality::new(0.01, 0.2)
}

/// How far two copies of a point of a face may lie apart: the rounding of the evaluation of a surface of the size of
/// the tests at two parameters a period apart, or at two places on a pole.
const COPY_ROUNDING: f64 = 1e-9;

/// A solid torus about the z axis with the radii `major` and `minor`: one face on the whole torus, without loops.
fn solid_torus(world: &mut World, major: f64, minor: f64) -> BodyId {
    let body = world.add_body(BodyKind::Solid, name(9));
    let shell = world.add_shell(body);
    let torus = Surface::Torus(Torus::new(frame(0.0), major, minor));
    world.add_face(shell, torus, Facing::Outward, name(34), None, vec![]);
    body
}

/// A box of 4 mm with a cavity of 1 × 2 × 1 mm inside, the faces of the cavity named apart from those of the box.
fn box_with_a_cavity(world: &mut World) -> BodyId {
    let (body, _) = solid_box(world, Vec3::ZERO, Vec3::new(4.0, 4.0, 4.0));
    let cavity = world.add_shell(body);
    add_box(world, cavity, Vec3::new(1.0, 1.0, 1.0), Vec3::new(1.0, 2.0, 1.0), true);
    let inner: Vec<_> = world.shell(cavity).faces().map(|f| f.id()).collect();
    for (k, f) in inner.into_iter().enumerate() {
        world
            .face_mut(f)
            .set_name(pm_naming::Name::numbered(None, Token::Hole, k as u32 + 1));
    }
    body
}

/// Checks what the meshes of the faces of `world` record about their points: every point of a lane at the sample of
/// its edge its index names, in the direction of travel of the lane, every sample of the edge at least once; every
/// copy at the place of its first copy, at another (u, v), the first copy itself none.
fn check_samples_and_copies(world: &World, tessellation: &Tessellation) {
    for (f, _) in world.faces().iter() {
        let face = world.face(f);
        let mesh: &FaceMesh = tessellation.face(f).expect("every face is meshed");
        for lane in &mesh.edges {
            let edge = world.edge(lane.edge);
            let shared = tessellation.samples(lane.edge).expect("the edge is sampled");
            assert_eq!(lane.samples.len(), lane.indices.len());
            let along = face
                .lanes()
                .find(|l| l.edge().id() == lane.edge)
                .expect("a lane of the face")
                .direction()
                == Direction::Along;
            for pair in lane.samples.windows(2) {
                let rising = if along { pair[0] <= pair[1] } else { pair[0] >= pair[1] };
                assert!(rising, "the samples of a lane run as it does: {:?}", lane.samples);
            }
            let seen: BTreeSet<u32> = lane.samples.iter().copied().collect();
            assert_eq!(
                seen,
                (0..shared.len() as u32).collect(),
                "every sample of the edge once at least"
            );
            for (&point, &k) in lane.indices.iter().zip(&lane.samples) {
                let on_curve = edge.curve().eval(shared[k as usize]);
                let off = mesh.points[point as usize].dist(on_curve);
                assert!(
                    off <= edge.largest_tolerance(),
                    "a point of a lane {off} off its sample"
                );
            }
        }
        let firsts: BTreeSet<u32> = mesh.copies.iter().map(|&(_, first)| first).collect();
        for &(point, first) in &mesh.copies {
            assert!(first < point && !mesh.copies.iter().any(|&(p, _)| p == first));
            assert!(!firsts.contains(&point), "a copy is no first copy");
            let (p, q) = (mesh.points[point as usize], mesh.points[first as usize]);
            assert!(p.dist(q) <= COPY_ROUNDING, "copies {} apart", p.dist(q));
            assert_ne!(mesh.uvs[point as usize], mesh.uvs[first as usize]);
        }
        assert!(mesh.copies.windows(2).all(|w| w[0].0 < w[1].0), "the copies ascend");
    }
}

#[test]
fn the_points_of_the_lanes_of_a_mesh_name_the_samples_of_their_edges() {
    let mut world = World::new();
    solid_cylinder(&mut world, 2.0, 3.0);
    solid_box(&mut world, Vec3::new(5.0, 0.0, 0.0), Vec3::new(1.0, 2.0, 3.0));
    let tessellation = Tessellation::new(&world, quality());
    check_samples_and_copies(&world, &tessellation);
}

#[test]
fn the_copies_of_a_band_lie_one_period_on_and_a_plane_has_none() {
    let mut world = World::new();
    let body = solid_cylinder(&mut world, 2.0, 3.0);
    let tessellation = Tessellation::new(&world, quality());
    check_samples_and_copies(&world, &tessellation);
    for face in world.body(body).faces() {
        let mesh = tessellation.face(face.id()).expect("meshed");
        match face.surface() {
            Surface::Plane(_) => assert!(mesh.copies.is_empty()),
            _ => {
                // The band closes around u: the triangles that reach across the end of the period take copies of
                // their corners one period on, at the same v.
                assert!(!mesh.copies.is_empty());
                for &(point, first) in &mesh.copies {
                    let (p, q) = (mesh.uvs[point as usize], mesh.uvs[first as usize]);
                    assert!((p.x - q.x - TAU).abs() < 1e-9 && p.y == q.y, "{p:?} and {q:?}");
                }
            }
        }
    }
}

#[test]
fn the_copies_of_a_whole_sphere_are_the_points_of_each_pole_and_those_one_period_on() {
    let mut world = World::new();
    let body = solid_ball(&mut world, Vec3::new(0.5, 1.0, -1.0), 1.5);
    let tessellation = Tessellation::new(&world, quality());
    check_samples_and_copies(&world, &tessellation);
    let face = world.body(body).faces().next().expect("the sphere");
    let mesh = tessellation.face(face.id()).expect("meshed");
    let first_of = |point: u32| {
        mesh.copies
            .iter()
            .find(|&&(p, _)| p == point)
            .map_or(point, |&(_, first)| first)
    };
    for pole in [-FRAC_PI_2, FRAC_PI_2] {
        let on: Vec<u32> = (0..mesh.points.len() as u32)
            .filter(|&k| (mesh.uvs[k as usize].y - pole).abs() < 1e-12)
            .collect();
        assert!(on.len() > 2, "the pole is a ring of sides of the mesh, at least four");
        assert!(
            on.iter().all(|&k| first_of(k) == on[0]),
            "every point on the pole is one"
        );
    }
}

#[test]
fn the_copies_of_a_whole_torus_lie_one_period_apart_along_either_direction_and_along_both() {
    // A torus closes around both directions and has no line where either period begins: its triangles are those of
    // the surface as it closes, and the mesh holds a point once more, one period apart, for every triangle that
    // reaches across the end of a period. Some reach across the end of one, some of the other, and one at least of
    // both.
    let mut world = World::new();
    let body = solid_torus(&mut world, 3.0, 1.0);
    let tessellation = Tessellation::new(&world, quality());
    check_samples_and_copies(&world, &tessellation);
    let face = world.body(body).faces().next().expect("the torus");
    let mesh = tessellation.face(face.id()).expect("meshed");
    let mut kinds = BTreeSet::new();
    for &(point, first) in &mesh.copies {
        let on = mesh.uvs[point as usize] - mesh.uvs[first as usize];
        let periods = [on.x / TAU, on.y / TAU];
        for k in periods {
            assert!(
                (k - k.round()).abs() < 1e-12,
                "a copy lies whole periods on, got {on:?}"
            );
        }
        // The first copy is the one on the first sheet a triangle takes the point from, which need not be the first
        // along both directions: a further copy lies one period on or back along each.
        let periods = periods.map(|k| (k.round() as i32).abs());
        assert!(periods.iter().all(|&k| k <= 1), "one period at most, got {periods:?}");
        kinds.insert(periods);
    }
    assert_eq!(kinds, BTreeSet::from([[0, 1], [1, 0], [1, 1]]));
    // Every triangle lies in one piece of the parameter plane: none of its sides spans half a period.
    for t in mesh.triangles.chunks(3) {
        for i in 0..3 {
            let side = mesh.uvs[t[i] as usize] - mesh.uvs[t[(i + 1) % 3] as usize];
            assert!(
                side.x.abs() < TAU / 2.0 && side.y.abs() < TAU / 2.0,
                "a side across the plane: {side:?}"
            );
        }
    }
}

/// The mesh of the solid `body` at `quality`, checked against the solid: closed, every piece with the Euler
/// characteristic of its shell, its volume within the deviation times the area, the points of the vertices and the
/// samples of the edges to the bit, no triangle with two corners at one place.
fn checked_mesh(world: &World, body: BodyId, quality: MeshQuality) -> BodyMesh {
    let solid = world.body(body);
    let mesh = BodyMesh::new(solid, quality, usize::MAX).expect("meshed");
    let triangles = mesh.mesh();
    assert!(triangles.unpaired_sides().is_empty());
    for t in 0..triangles.triangles().len() {
        let [a, b, c] = triangles.corners(t);
        assert!(a != b && b != c && c != a, "triangle {t} has two corners at one place");
    }
    let mut characteristics: Vec<i64> = triangles
        .pieces()
        .iter()
        .map(TriangleMesh::euler_characteristic)
        .collect();
    let mut genera: Vec<i64> = solid
        .shells()
        .map(|s| 2 - 2 * s.genus().expect("a genus") as i64)
        .collect();
    characteristics.sort_unstable();
    genera.sort_unstable();
    assert_eq!(characteristics, genera);
    let size = solid.bounding_box(&Transform::IDENTITY).diagonal();
    let area = solid.area(MEASURE_ACCURACY * size * size).expect("an area");
    let volume = solid
        .mass_properties(MEASURE_ACCURACY * size * size * size)
        .expect("a volume")
        .volume;
    let allowed = (quality.chord() + solid.largest_tolerance()) * area;
    assert!(
        (triangles.volume() - volume).abs() <= allowed,
        "the mesh encloses {} of {volume}, more than {allowed} apart",
        triangles.volume()
    );
    let points: BTreeSet<[u64; 3]> = triangles
        .points()
        .iter()
        .map(|p| [p.x, p.y, p.z].map(f64::to_bits))
        .collect();
    let bits = |p: Vec3| [p.x, p.y, p.z].map(f64::to_bits);
    for v in solid.vertices() {
        assert!(
            points.contains(&bits(v.point())),
            "the point of a vertex is a point of the mesh to the bit"
        );
    }
    for e in solid.edges() {
        // The ends of an edge are its vertices; a ring has its first sample as a point, its last is the same.
        let samples = e.samples(quality);
        let own = if e.is_ring() {
            &samples[..samples.len() - 1]
        } else {
            &samples[1..samples.len() - 1]
        };
        for &t in own {
            assert!(
                points.contains(&bits(e.curve().eval(t))),
                "a sample is a point of the mesh to the bit"
            );
        }
    }
    mesh
}

#[test]
fn the_mesh_of_a_solid_is_closed_with_its_vertices_and_samples_as_points_and_its_volume() {
    let mut world = World::new();
    let (block, _) = solid_box(&mut world, Vec3::new(-1.0, 2.0, 0.5), Vec3::new(3.0, 1.0, 2.0));
    let cylinder = solid_cylinder(&mut world, 2.0, 3.0);
    let ball = solid_ball(&mut world, Vec3::new(0.5, 1.0, -1.0), 1.5);
    let torus = solid_torus(&mut world, 3.0, 1.0);
    let (cube, _) = solid_box(&mut world, Vec3::new(10.0, 0.0, 0.0), Vec3::new(2.0, 2.0, 2.0));
    for body in [block, cylinder, ball, torus, cube] {
        let mesh = checked_mesh(&world, body, quality());
        assert_eq!(mesh.quality(), quality());
        assert_eq!(mesh.mesh().pieces().len(), 1);
        assert!(mesh.mesh().volume() > 0.0);
    }
    // A box is its corners and two triangles per side, whatever the lengths of its sides.
    let block = BodyMesh::new(world.body(block), quality(), usize::MAX).expect("meshed");
    assert_eq!((block.mesh().points().len(), block.mesh().triangles().len()), (8, 12));
    let cube = BodyMesh::new(world.body(cube), quality(), usize::MAX).expect("meshed");
    assert_eq!((cube.mesh().points().len(), cube.mesh().triangles().len()), (8, 12));
    // The triangles of the mesh lie face by face: those of the cube two per face.
    assert_eq!(block.faces().len(), 6);
    assert_eq!(cube.faces().len(), 6);
    assert!(
        cube.faces()
            .iter()
            .enumerate()
            .all(|(k, &(_, first))| first == 2 * k as u32)
    );
}

#[test]
fn the_mesh_of_a_solid_whose_caps_turn_over_at_the_chord_is_closed() {
    // With a vertex at the middle of one arc the loops of the caps turn over at a chord of 0.05: they are sampled finer,
    // and the walls with them. Without it, at a chord below the bow of the arcs, the caps are faces as any other.
    for (split, chord) in [(true, 0.05), (false, 0.001)] {
        let mut world = World::new();
        let (body, _) = crescent_prism(&mut world, split);
        let mesh = checked_mesh(&world, body, MeshQuality::new(chord, 0.2));
        assert_eq!(mesh.faces().len(), 4, "split {split}, chord {chord}");
    }
}

#[test]
fn matching_a_narrow_cap_keeps_its_nearby_vertices_as_distinct_mesh_points() {
    use pm_geometry::Curve;
    use pm_numerics::LINEAR_RESOLUTION;

    // The two arcs leave their common end at an angle of about 0.008 radians.
    // Five thousandths of a millimeter along them the gap is four resolutions.
    // Staggering their splits by 1.5 resolutions puts each projected split
    // inside the tolerance of the opposite Vertex and its incident Edge.
    let mut world = World::new();
    let (body, cap) = crescent_prism(&mut world, true);
    let at_tip: Vec<_> = world
        .face(cap)
        .edges()
        .filter(|e| e.start().unwrap().point().x > 0.5)
        .map(|e| e.id())
        .collect();
    assert_eq!(at_tip.len(), 2);
    for edge in at_tip {
        let arc = world.edge(edge);
        let Curve::Circle(circle) = arc.curve() else {
            panic!("the cap has circular arcs");
        };
        let far = arc.end().unwrap().point().x < -0.5;
        let length = 0.005 + if far { 1.5 * LINEAR_RESOLUTION } else { 0.0 };
        let t = arc.t0() + length / circle.radius();
        let point = arc.curve().eval(t);
        let vertex = world.add_vertex(point, None, None);
        world.split_edge(edge, t, vertex).unwrap();
    }
    let mesh = checked_mesh(&world, body, MeshQuality::new(0.05, 0.2));
    assert_eq!(mesh.faces().len(), 4);
}

#[test]
fn the_chords_of_a_convex_solid_lie_inside_it() {
    let mut world = World::new();
    for body in [
        solid_cylinder(&mut world, 2.0, 3.0),
        solid_ball(&mut world, Vec3::new(0.5, 1.0, -1.0), 1.5),
    ] {
        let solid = world.body(body);
        let mesh = BodyMesh::new(solid, quality(), usize::MAX).expect("meshed");
        let size = solid.bounding_box(&Transform::IDENTITY).diagonal();
        let exact = solid
            .mass_properties(MEASURE_ACCURACY * size * size * size)
            .expect("a volume")
            .volume;
        let area = solid.area(MEASURE_ACCURACY * size * size).expect("an area");
        assert!(mesh.mesh().volume() <= exact + solid.largest_tolerance() * area);
    }
}

#[test]
fn the_mesh_of_a_cavity_is_a_second_closed_piece_that_faces_into_it() {
    let mut world = World::new();
    let body = box_with_a_cavity(&mut world);
    let mesh = checked_mesh(&world, body, quality());
    let pieces = mesh.mesh().pieces();
    assert_eq!(pieces.len(), 2);
    let mut volumes: Vec<f64> = pieces.iter().map(TriangleMesh::volume).collect();
    volumes.sort_by(f64::total_cmp);
    assert!(
        (volumes[0] + 2.0).abs() < 1e-12 && (volumes[1] - 64.0).abs() < 1e-12,
        "{volumes:?}"
    );
}

#[test]
fn a_face_that_cannot_meet_the_quality_within_the_most_points_leaves_the_mesh_incomplete() {
    // A ball of radius 1 at a chord of a micrometre needs millions of points.
    let mut world = World::new();
    let body = solid_ball(&mut world, Vec3::ZERO, 1.0);
    let face = world.body(body).faces().next().expect("the sphere").id();
    let fine = MeshQuality::new(1e-6, quality().angle());
    assert_eq!(
        BodyMesh::new(world.body(body), fine, usize::MAX),
        Err(BodyMeshError::Incomplete(face))
    );
}

#[test]
fn a_mesh_of_more_triangles_than_its_budget_is_too_large() {
    let mut world = World::new();
    let body = solid_cylinder(&mut world, 2.0, 3.0);
    let triangles = BodyMesh::new(world.body(body), quality(), usize::MAX)
        .expect("meshed")
        .mesh()
        .triangles()
        .len();
    assert!(BodyMesh::new(world.body(body), quality(), triangles).is_ok());
    assert_eq!(
        BodyMesh::new(world.body(body), quality(), triangles - 1),
        Err(BodyMeshError::TooLarge)
    );
}

#[test]
fn the_mesh_of_a_body_does_not_depend_on_its_ids_or_on_the_threads() {
    let build = |world: &mut World| {
        let body = solid_cylinder(world, 2.0, 3.0);
        let ball = solid_ball(world, Vec3::new(5.0, 1.0, -1.0), 1.5);
        (body, ball)
    };
    let mut world = World::new();
    let (cylinder, ball) = build(&mut world);
    // The same bodies after others, with other IDs.
    let mut other = World::new();
    solid_box(&mut other, Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
    solid_torus(&mut other, 3.0, 1.0);
    let (cylinder_again, ball_again) = build(&mut other);
    assert_ne!(cylinder, cylinder_again);
    for (a, b) in [(cylinder, cylinder_again), (ball, ball_again)] {
        let here = BodyMesh::new(world.body(a), quality(), usize::MAX).expect("meshed");
        let there = BodyMesh::new(other.body(b), quality(), usize::MAX).expect("meshed");
        assert_eq!(here.mesh(), there.mesh());
        // Several meshes of it at once, each on threads of its own, come out the same.
        let meshes: Vec<TriangleMesh> = std::thread::scope(|scope| {
            let threads: Vec<_> = (0..4)
                .map(|_| {
                    let world = &world;
                    scope.spawn(move || {
                        BodyMesh::new(world.body(a), quality(), usize::MAX)
                            .expect("meshed")
                            .mesh()
                            .clone()
                    })
                })
                .collect();
            threads.into_iter().map(|t| t.join().expect("no panic")).collect()
        });
        assert!(meshes.iter().all(|m| m == here.mesh()));
    }
}

#[test]
fn joining_a_body_mesh_by_a_key_that_tells_its_points_apart_keeps_it_and_its_faces() {
    let mut world = World::new();
    let body = solid_cylinder(&mut world, 2.0, 3.0);
    let mesh = BodyMesh::new(world.body(body), quality(), usize::MAX).expect("meshed");
    let joined = mesh.joined(|p| [p.x, p.y, p.z].map(f64::to_bits));
    assert_eq!(joined, mesh);
    // Joined by whole millimetres, neighbouring points of the rims fall together and their triangles drop out; every
    // face keeps its first triangle among those kept.
    let coarse = mesh.joined(|p| [p.x, p.y, p.z].map(|x| x.round() as i64));
    for &(face, first) in coarse.faces() {
        assert_eq!(coarse.face_of(first), face);
    }
    assert!(coarse.mesh().triangles().len() < mesh.mesh().triangles().len());
    for t in 0..mesh.mesh().triangles().len() as u32 {
        let face = mesh.face_of(t);
        assert!(mesh.faces().iter().any(|&(f, first)| f == face && first <= t));
    }
}

/// The directed sides of `triangles` that are not paired by one running the other way, sorted.
fn open_sides(triangles: &[[u32; 3]]) -> Vec<(u32, u32)> {
    let sides: Vec<(u32, u32)> = triangles
        .iter()
        .flat_map(|t| (0..3).map(|s| (t[s], t[(s + 1) % 3])))
        .collect();
    let mut open: Vec<_> = sides
        .iter()
        .copied()
        .filter(|&(a, b)| !sides.contains(&(b, a)))
        .collect();
    open.sort_unstable();
    open
}

#[test]
fn a_triangle_cut_at_points_on_its_sides_keeps_its_boundary_and_the_way_around() {
    let corners = [10, 20, 30];
    for held in 0..8u32 {
        let on_sides = [0, 1, 2].map(|s| (held & (1 << s) != 0).then_some(s + 1));
        let pieces = cut_at(corners, on_sides);
        assert_eq!(pieces.len(), 1 + held.count_ones() as usize, "{on_sides:?}");
        // The boundary of the pieces: every side of the triangle, over its point if it has one.
        let mut boundary: Vec<(u32, u32)> = (0..3)
            .flat_map(|s| {
                let (from, to) = (corners[s], corners[(s + 1) % 3]);
                on_sides[s].map_or(vec![(from, to)], |point| vec![(from, point), (point, to)])
            })
            .collect();
        boundary.sort_unstable();
        assert_eq!(open_sides(&pieces), boundary, "{on_sides:?}");
    }
}
