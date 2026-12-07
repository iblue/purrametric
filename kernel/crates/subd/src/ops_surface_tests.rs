//! The tools that need the surface of the cage: Interpolate and Pull.

use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use crate::cage::Cage;
use crate::complex::SubdFaces;
use crate::error::{CageError, Parameter};
use crate::ids::{CageVertexId, VertexIndex};
use crate::ops_test_support::{fails, insert_vertex_on_edge, sheet, snapshot};
use crate::source::GeometrySource;
use crate::surface_support::{jittered, sphere, torus};
use crate::test_support::{cube, grid};
use crate::{CageBuilder, CageOp, Element, InterpolateParameters, NoGeometry, PullMode, PullParameters};

/// The plane through a point with a unit normal as targets.
struct PlaneSource {
    point: Vec3,
    normal: Vec3,
}

impl GeometrySource for PlaneSource {
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        let height = (point - self.point).dot(self.normal);
        Some((point - self.normal * height, self.normal))
    }
}

/// The sphere about a centre as targets, with the normal pointing out.
struct SphereSource {
    centre: Vec3,
    radius: f64,
}

impl GeometrySource for SphereSource {
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        let normal = (point - self.centre).normalized()?;
        Some((self.centre + normal * self.radius, normal))
    }
}

/// The infinite cylinder about the z axis as targets, with the normal pointing out.
struct CylinderSource {
    radius: f64,
}

impl GeometrySource for CylinderSource {
    fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
        let normal = Vec3::new(point.x, point.y, 0.0).normalized()?;
        Some((Vec3::new(0.0, 0.0, point.z) + normal * self.radius, normal))
    }
}

fn run(cage: &Cage, op: CageOp, source: &dyn GeometrySource) -> crate::Applied {
    let applied = cage.apply(&op, source).expect("the tool runs");
    assert_eq!(applied.cage.check(), Ok(()));
    applied
}

/// An edge with two faces.
fn inner_edge(cage: &Cage) -> crate::CageEdgeId {
    let topology = cage.topology();
    (0..topology.edge_count())
        .map(crate::EdgeIndex::from_at)
        .find(|&edge| !topology.is_boundary_edge(edge))
        .map(|edge| topology.edge_id(edge))
        .expect("a cage with an inner edge")
}

fn ids(cage: &Cage, numbers: &[u32]) -> Vec<CageVertexId> {
    numbers
        .iter()
        .map(|&n| cage.vertex_by_number(n).expect("a vertex of the cage"))
        .collect()
}

/// The limit points of all vertices of a cage, from the surface.
pub(crate) fn limit_points(cage: &Cage) -> Vec<Vec3> {
    let layout = cage.layout(SubdFaces::Merged).expect("a layout");
    let positions = cage.positions();
    let complex = layout.surface(&positions).expect("a surface");
    (0..cage.vertex_count())
        .map(|v| layout.limit_point(&complex, VertexIndex::from_at(v)))
        .collect()
}

#[test]
fn interpolate_makes_the_surface_pass_through_the_present_positions_of_the_chosen_vertices() {
    let cage = jittered(&grid(6, 6, |i, j| 0.2 * ((i * j) % 4) as f64), 0.03, 5);
    let chosen = ids(&cage, &[9, 10, 16, 17, 23]);
    let applied = run(
        &cage,
        CageOp::Interpolate(InterpolateParameters {
            vertices: chosen.clone(),
        }),
        &NoGeometry,
    );
    let limits = limit_points(&applied.cage);
    for &vertex in &chosen {
        let before = cage.vertex(vertex).position();
        let index = applied.cage.topology().vertex_index(vertex).expect("a vertex").at();
        assert!(
            limits[index].coincides(before, LINEAR_RESOLUTION),
            "the surface passes through the old position of {vertex:?}"
        );
        assert!(
            applied.cage.vertex(vertex).position().dist(before) > 1e-4,
            "the cage point of {vertex:?} moved: the surface lay inside its cage"
        );
    }
    for (id, vertex) in cage.vertices() {
        if !chosen.contains(&id) {
            assert_eq!(
                applied.cage.vertex(id).position(),
                vertex.position(),
                "{id:?} was not chosen"
            );
        }
    }
    assert_eq!(applied.selection.vertices.len(), chosen.len());
    assert!(applied.created.vertices.is_empty());
    assert_eq!(
        snapshot(&applied.cage).faces,
        snapshot(&cage).faces,
        "the topology is the same"
    );
}

#[test]
fn interpolate_through_all_vertices_of_a_closed_regular_grid_reproduces_the_positions_as_limit_points() {
    let cage = jittered(&torus(8, 8, 3.0, 1.0), 0.05, 6);
    let all: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    let applied = run(
        &cage,
        CageOp::Interpolate(InterpolateParameters { vertices: all.clone() }),
        &NoGeometry,
    );
    let limits = limit_points(&applied.cage);
    for (k, &vertex) in all.iter().enumerate() {
        assert!(limits[k].coincides(cage.vertex(vertex).position(), LINEAR_RESOLUTION));
    }
}

#[test]
fn interpolate_is_deterministic() {
    let cage = jittered(&grid(5, 5, |_, _| 0.0), 0.05, 7);
    let op = CageOp::Interpolate(InterpolateParameters {
        vertices: ids(&cage, &[8, 9, 13]),
    });
    let first = run(&cage, op.clone(), &NoGeometry);
    let second = run(&cage, op, &NoGeometry);
    assert_eq!(snapshot(&first.cage), snapshot(&second.cage));
}

#[test]
fn interpolate_leaves_frozen_vertices_and_places_the_others() {
    let cage = jittered(&grid(5, 5, |_, _| 0.0), 0.05, 8);
    let chosen = ids(&cage, &[8, 9, 13]);
    let mut builder = CageBuilder::new(&cage);
    builder.set_frozen(chosen[1], true);
    let frozen = builder.finish().cage;
    let applied = run(
        &frozen,
        CageOp::Interpolate(InterpolateParameters {
            vertices: chosen.clone(),
        }),
        &NoGeometry,
    );
    assert_eq!(
        applied.cage.vertex(chosen[1]).position(),
        frozen.vertex(chosen[1]).position()
    );
    assert!(applied.cage.vertex(chosen[0]).position() != frozen.vertex(chosen[0]).position());
}

/// The corners of a cube: the limit masks of its eight vertices have a null space of one dimension (the alternating mode),
/// so positions with a part in it are not reachable as limit points, and positions without one are.
#[test]
fn interpolate_through_the_corners_of_a_cube_succeeds_if_and_only_if_the_positions_have_no_part_along_the_null_space() {
    use crate::limit_solve_tests::limit_matrix;

    let cube = cube();
    let layout = cube.layout(crate::SubdFaces::Merged).expect("a layout");
    let null = limit_matrix(&layout, 8).orthonormal_null_space();
    assert_eq!(null.columns(), 1);
    let all: Vec<CageVertexId> = cube.vertices().map(|(id, _)| id).collect();
    // Positions: the corners moved by a jitter, in the range of the limit map (without a part along the null vector) and
    // with one.
    let moved = |extra: f64| {
        let mut builder = CageBuilder::new(&cube);
        let mut positions: Vec<Vec3> = cube
            .positions()
            .iter()
            .enumerate()
            .map(|(k, &p)| p + Vec3::new(0.1 * ((k * 7) % 5) as f64, -0.2 * ((k * 3) % 4) as f64, 0.05 * k as f64))
            .collect();
        let part = positions
            .iter()
            .enumerate()
            .fold(Vec3::ZERO, |sum, (k, &p)| sum + p * null[(k, 0)]);
        for (k, p) in positions.iter_mut().enumerate() {
            *p = *p - part * null[(k, 0)] + Vec3::new(extra, 0.0, 0.0) * null[(k, 0)];
        }
        for (k, &id) in all.iter().enumerate() {
            builder.set_position(id, positions[k]);
        }
        builder.finish().cage
    };
    let reachable = moved(0.0);
    let applied = run(
        &reachable,
        CageOp::Interpolate(InterpolateParameters { vertices: all.clone() }),
        &NoGeometry,
    );
    let limits = limit_points(&applied.cage);
    for (k, &id) in all.iter().enumerate() {
        assert!(limits[k].coincides(reachable.vertex(id).position(), LINEAR_RESOLUTION));
    }
    let error = fails(
        &moved(0.05),
        CageOp::Interpolate(InterpolateParameters { vertices: all }),
    );
    assert!(matches!(error, CageError::Unreachable(_)), "{error:?}");
}

#[test]
fn interpolate_names_what_it_cannot_do() {
    let cage = sheet(3.0, 3.0, [3, 3]);
    assert_eq!(
        fails(
            &cage,
            CageOp::Interpolate(InterpolateParameters { vertices: Vec::new() })
        ),
        CageError::EmptySelection
    );
    // A vertex with two edges inside the surface has no fan: the cage has no surface there.
    let edge = inner_edge(&cage);
    let (broken, middle) = insert_vertex_on_edge(&cage, edge);
    let error = fails(
        &broken,
        CageOp::Interpolate(InterpolateParameters {
            vertices: vec![broken.vertices().next().map(|(id, _)| id).expect("a vertex")],
        }),
    );
    assert_eq!(error, CageError::NoSurface(Element::Vertex(middle)));
}

#[test]
fn pull_in_cage_mode_puts_each_vertex_at_the_nearest_point_plus_the_offset() {
    let cage = jittered(&grid(4, 4, |_, _| 0.3), 0.05, 1);
    let source = PlaneSource {
        point: Vec3::new(0.0, 0.0, 1.0),
        normal: Vec3::Z,
    };
    let chosen = ids(&cage, &[7, 8, 12]);
    let applied = run(
        &cage,
        CageOp::Pull(PullParameters {
            vertices: chosen.clone(),
            mode: PullMode::Cage,
            offset: 0.5,
        }),
        &source,
    );
    for (id, vertex) in cage.vertices() {
        let after = applied.cage.vertex(id).position();
        if chosen.contains(&id) {
            let before = vertex.position();
            assert!(after.dist(Vec3::new(before.x, before.y, 1.5)) < 1e-12, "{id:?}");
        } else {
            assert_eq!(after, vertex.position());
        }
    }
    assert_eq!(applied.selection.vertices.len(), 3);
}

#[test]
fn pull_in_limit_mode_puts_the_limit_points_on_a_plane_and_leaves_the_others() {
    let cage = jittered(&grid(6, 6, |_, _| 0.0), 0.08, 2);
    let tilted = Vec3::new(0.3, -0.2, 1.0).normalized().expect("a normal");
    let source = PlaneSource {
        point: Vec3::new(3.0, 3.0, 0.7),
        normal: tilted,
    };
    let chosen = ids(&cage, &[9, 10, 11, 16, 17, 18, 23, 24, 25]);
    let applied = run(
        &cage,
        CageOp::Pull(PullParameters {
            vertices: chosen.clone(),
            mode: PullMode::Limit,
            offset: 0.0,
        }),
        &source,
    );
    let limits = limit_points(&applied.cage);
    for &vertex in &chosen {
        let index = applied.cage.topology().vertex_index(vertex).expect("a vertex").at();
        let height = (limits[index] - source.point).dot(tilted);
        assert!(
            height.abs() < LINEAR_RESOLUTION,
            "{vertex:?} lies {height} off the plane"
        );
    }
    for (id, vertex) in cage.vertices() {
        if !chosen.contains(&id) {
            assert_eq!(applied.cage.vertex(id).position(), vertex.position());
        }
    }
}

#[test]
fn pull_in_limit_mode_puts_the_limit_points_on_a_sphere_and_on_a_cylinder() {
    // A sheet over the unit square lifted onto a sphere of radius 3 about (1, 1, -2) and onto a cylinder of radius 2.
    let cage = jittered(&grid(5, 5, |_, _| 0.0), 0.02, 4);
    let interior: Vec<u32> = (0..6u32)
        .flat_map(|j| (0..6u32).map(move |i| (i, j)))
        .filter(|&(i, j)| (1..5).contains(&i) && (1..5).contains(&j))
        .map(|(i, j)| j * 6 + i + 1)
        .collect();
    let chosen = ids(&cage, &interior);
    let sphere_source = SphereSource {
        centre: Vec3::new(2.0, 2.0, -2.0),
        radius: 3.0,
    };
    let applied = run(
        &cage,
        CageOp::Pull(PullParameters {
            vertices: chosen.clone(),
            mode: PullMode::Limit,
            offset: 0.0,
        }),
        &sphere_source,
    );
    let limits = limit_points(&applied.cage);
    for &vertex in &chosen {
        let index = applied.cage.topology().vertex_index(vertex).expect("a vertex").at();
        let off = limits[index].dist(sphere_source.centre) - sphere_source.radius;
        assert!(off.abs() < LINEAR_RESOLUTION, "{vertex:?} lies {off} off the sphere");
    }
    // The cylinder of radius 2 about the z axis, from the sheet moved to its side.
    let near = jittered(&grid(5, 5, |i, _| 1.8 + 0.1 * i as f64), 0.02, 4);
    let source = CylinderSource { radius: 2.0 };
    let applied = run(
        &near,
        CageOp::Pull(PullParameters {
            vertices: ids(&near, &interior),
            mode: PullMode::Limit,
            offset: 0.0,
        }),
        &source,
    );
    let limits = limit_points(&applied.cage);
    for &vertex in &ids(&near, &interior) {
        let index = applied.cage.topology().vertex_index(vertex).expect("a vertex").at();
        let radial = Vec3::new(limits[index].x, limits[index].y, 0.0).length();
        assert!(
            (radial - 2.0).abs() < LINEAR_RESOLUTION,
            "{vertex:?} lies at radius {radial}"
        );
    }
}

#[test]
fn pull_in_limit_mode_with_an_offset_puts_the_limit_points_at_that_distance_along_the_normal() {
    let cage = jittered(&grid(5, 5, |_, _| 0.0), 0.02, 5);
    let source = SphereSource {
        centre: Vec3::new(2.0, 2.0, -2.0),
        radius: 3.0,
    };
    let chosen = ids(&cage, &[8, 9, 10, 14, 15, 16, 20, 21, 22]);
    let applied = run(
        &cage,
        CageOp::Pull(PullParameters {
            vertices: chosen.clone(),
            mode: PullMode::Limit,
            offset: 0.25,
        }),
        &source,
    );
    let limits = limit_points(&applied.cage);
    for &vertex in &chosen {
        let index = applied.cage.topology().vertex_index(vertex).expect("a vertex").at();
        let off = limits[index].dist(source.centre) - (source.radius + 0.25);
        assert!(
            off.abs() < LINEAR_RESOLUTION,
            "{vertex:?} lies {off} off the offset sphere"
        );
    }
}

#[test]
fn pull_leaves_frozen_vertices_where_they_are_and_places_the_others() {
    let cage = jittered(&grid(5, 5, |_, _| 0.0), 0.02, 6);
    let source = PlaneSource {
        point: Vec3::new(0.0, 0.0, 1.0),
        normal: Vec3::Z,
    };
    let chosen = ids(&cage, &[8, 9, 10]);
    let mut builder = CageBuilder::new(&cage);
    builder.set_frozen(chosen[1], true);
    let frozen = builder.finish().cage;
    for mode in [PullMode::Cage, PullMode::Limit] {
        let applied = run(
            &frozen,
            CageOp::Pull(PullParameters {
                vertices: chosen.clone(),
                mode,
                offset: 0.0,
            }),
            &source,
        );
        assert_eq!(
            applied.cage.vertex(chosen[1]).position(),
            frozen.vertex(chosen[1]).position(),
            "{mode:?}"
        );
        assert!(applied.cage.vertex(chosen[0]).position().z > 0.5, "{mode:?}");
    }
}

#[test]
fn pull_names_what_it_cannot_do() {
    let cage = sheet(3.0, 3.0, [3, 3]);
    let first = cage.vertices().next().map(|(id, _)| id).expect("a vertex");
    for mode in [PullMode::Cage, PullMode::Limit] {
        let pull = |vertices: Vec<CageVertexId>, offset: f64| CageOp::Pull(PullParameters { vertices, mode, offset });
        assert_eq!(fails(&cage, pull(Vec::new(), 0.0)), CageError::EmptySelection);
        assert_eq!(
            fails(&cage, pull(vec![first], f64::NAN)),
            CageError::NotFinite(Parameter::Offset)
        );
        // No targets: nothing to pull to, and the cage is untouched.
        assert_eq!(
            fails(&cage, pull(vec![first], 0.0)),
            CageError::NoTarget(first),
            "{mode:?}"
        );
    }
    // A target that moves away as fast as the limit point approaches it is never reached.
    struct Runaway;
    impl GeometrySource for Runaway {
        fn nearest(&self, point: Vec3) -> Option<(Vec3, Vec3)> {
            Some((point + Vec3::X, Vec3::X))
        }
    }
    let error = cage
        .apply(
            &CageOp::Pull(PullParameters {
                vertices: vec![first],
                mode: PullMode::Limit,
                offset: 0.0,
            }),
            &Runaway,
        )
        .expect_err("the target runs away");
    assert_eq!(error, CageError::PullDiverged(first));
    // The cage with a vertex of two edges has no surface there.
    let edge = inner_edge(&cage);
    let (broken, middle) = insert_vertex_on_edge(&cage, edge);
    let error = broken
        .apply(
            &CageOp::Pull(PullParameters {
                vertices: vec![first],
                mode: PullMode::Limit,
                offset: 0.0,
            }),
            &PlaneSource {
                point: Vec3::ZERO,
                normal: Vec3::Z,
            },
        )
        .expect_err("no surface");
    assert_eq!(error, CageError::NoSurface(Element::Vertex(middle)));
}

#[test]
fn pull_in_both_modes_is_deterministic_and_keeps_the_topology() {
    let cage = jittered(&sphere(8, 5, 1.0), 0.02, 9);
    let source = SphereSource {
        centre: Vec3::ZERO,
        radius: 1.3,
    };
    let chosen: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    for mode in [PullMode::Cage, PullMode::Limit] {
        let op = CageOp::Pull(PullParameters {
            vertices: chosen.clone(),
            mode,
            offset: 0.0,
        });
        let first = run(&cage, op.clone(), &source);
        let second = run(&cage, op, &source);
        assert_eq!(snapshot(&first.cage), snapshot(&second.cage), "{mode:?}");
        assert_eq!(snapshot(&first.cage).faces, snapshot(&cage).faces);
    }
}

/// A tool of the surface as a function of the vertices it works on.
type Tool = fn(Vec<CageVertexId>) -> CageOp;

/// The tools that work with the surface run on the expanded cage of a symmetric component, for every image of what they
/// name: what they do on the domain, expanded, is what they do on the expanded cage with all the images named.
#[test]
fn interpolate_and_pull_on_a_symmetric_cage_are_the_tool_on_the_expanded_cage_for_every_image() {
    use crate::Element;
    use crate::symmetry_tests::{centred_box, expanded, mirrored, signature, vertex_where};

    let source = PlaneSource {
        point: Vec3::new(0.0, 0.0, 3.0),
        normal: Vec3::Z,
    };
    for planes in [1usize, 2] {
        let domain = mirrored(&centred_box([4.0, 4.0, 2.0], [4, 4, 2]), planes);
        let vertex = vertex_where(&domain, |p| p.x > 0.9 && p.y > 0.9 && (p.z - 2.0).abs() < 1e-9);
        let expansion = domain.expansion().expect("expandable");
        let whole = expansion.cage().clone();
        let images: Vec<CageVertexId> = expansion
            .orbit(Element::Vertex(vertex))
            .into_iter()
            .map(|element| match element {
                Element::Vertex(id) => id,
                other => panic!("a vertex has vertices as images, got {other:?}"),
            })
            .collect();
        assert_eq!(images.len(), 1 << planes, "one image per element of the group");
        let ops: Vec<(&str, Tool)> = vec![
            ("interpolate", |vertices| {
                CageOp::Interpolate(InterpolateParameters { vertices })
            }),
            ("pull, cage", |vertices| {
                CageOp::Pull(PullParameters {
                    vertices,
                    mode: PullMode::Cage,
                    offset: 0.0,
                })
            }),
            ("pull, limit", |vertices| {
                CageOp::Pull(PullParameters {
                    vertices,
                    mode: PullMode::Limit,
                    offset: 0.25,
                })
            }),
        ];
        for (name, op) in ops {
            let on_domain = run(&domain, op(vec![vertex]), &source).cage;
            let on_whole = run(&whole, op(images.clone()), &source).cage;
            assert_eq!(
                signature(&expanded(&on_domain)),
                signature(&on_whole),
                "{name} with {planes} planes"
            );
        }
    }
}
