//! Corner tags: on a vertex inside the surface (a closed cage, an open one), on a vertex of the boundary, and where
//! several creases meet. Each cage converts, every face is regular, the spokes of the frames of a corner are sharp edges
//! of the complex, and the surface joins its surroundings smoothly along the outer sides of the frames.

use std::collections::BTreeMap;

use pm_geometry::SurfaceEval;
use pm_numerics::{ANGULAR_RESOLUTION, LINEAR_RESOLUTION, Vec3};

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::complex::{CapVertex, Complex, ComplexFace, FaceKind, SubdFaces};
use crate::fan::FanShape;
use crate::ids::CageVertexId;
use crate::kinds::VertexKind;
use crate::sharpness::Sharpness;
use crate::surface_support::{jittered, planar_fan, sphere, torus};
use crate::surface_tests::checked;
use crate::test_support::{cube, grid, grid_vertex};

/// The radius of the spheres of the cages of the tests.
const RADIUS: f64 = 2.0;

/// The rings of a sphere between its poles.
const RINGS: usize = 4;

/// The cage with the faces `keep` accepts, by their order in the cage, and the vertices they use.
fn without(cage: &Cage, keep: impl Fn(usize) -> bool) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut made: BTreeMap<u32, CageVertexId> = BTreeMap::new();
    for (n, (_, face)) in cage.faces().enumerate() {
        if !keep(n) {
            continue;
        }
        let corners: Vec<CageVertexId> = face
            .corners()
            .iter()
            .map(|&c| {
                *made
                    .entry(cage.vertex(c).number())
                    .or_insert_with(|| builder.add_vertex(cage.vertex(c).position()))
            })
            .collect();
        builder.add_face(&corners);
    }
    builder.finish().cage
}

/// The cage without the faces that lie below the height `level`: all their corners are below it.
fn without_faces_below(cage: &Cage, level: f64) -> Cage {
    let kept: Vec<bool> = cage
        .faces()
        .map(|(_, face)| face.corners().iter().any(|&c| cage.vertex(c).position().z > level))
        .collect();
    without(cage, |n| kept[n])
}

/// The vertex of the cage that lies at `point`.
fn vertex_at(cage: &Cage, point: Vec3) -> CageVertexId {
    cage.vertices()
        .find(|(_, vertex)| vertex.position().coincides(point, LINEAR_RESOLUTION))
        .expect("a vertex at the point")
        .0
}

/// The cage with the corner tag on `vertex`.
fn cornered(cage: &Cage, vertex: CageVertexId) -> Cage {
    let mut builder = CageBuilder::new(cage);
    builder.set_corner(vertex, true);
    builder.finish().cage
}

/// The faces of the complex that are frames of the corner at the vertex of the cage with this number.
fn frames_at(complex: &Complex, number: u32) -> Vec<&ComplexFace> {
    complex
        .faces()
        .iter()
        .map(|face| &**face)
        .filter(|face| {
            face.kind
                == FaceKind::CornerFrame {
                    vertex: CapVertex::Vertex(number),
                }
        })
        .collect()
}

/// What holds of the frames of a corner whatever the cage: there are `cells` of them, the surface of each starts at the
/// vertex, is regular there with two tangents that are not parallel, and has sharp edges along its two spokes, while its
/// two outer sides, if `outer_smooth`, lie on smooth edges of the complex.
fn assert_frames(complex: &Complex, cage: &Cage, vertex: CageVertexId, cells: usize, outer_smooth: bool) {
    let number = cage.vertex(vertex).number();
    let frames = frames_at(complex, number);
    assert_eq!(frames.len(), cells, "a frame per cell of the corner");
    let at = cage.vertex(vertex).position();
    for frame in frames {
        let range = frame.surface.knot_range();
        let (u, v) = (range.min.x, range.min.y);
        assert!(
            frame.surface.eval(u, v).coincides(at, LINEAR_RESOLUTION),
            "a frame starts at the vertex of the corner"
        );
        let d = frame.surface.derivatives(u, v, 1);
        let sine = d.at(1, 0).cross(d.at(0, 1)).length() / (d.at(1, 0).length() * d.at(0, 1).length());
        assert!(
            sine > ANGULAR_RESOLUTION,
            "the tangents of a frame at V are not parallel: {sine:e}"
        );
        for (side, spoke) in [(0, true), (3, true), (1, false), (2, false)] {
            assert!(!frame.sides[side].is_empty(), "side {side} has edges");
            for use_of in &frame.sides[side] {
                let sharp = complex.edges()[use_of.edge].sharp;
                if spoke {
                    assert!(sharp, "the edge along a spoke of a frame is sharp");
                } else if outer_smooth {
                    assert!(!sharp, "an outer side of a frame lies on a smooth edge");
                }
            }
        }
    }
}

/// The complex of a cage with a corner tag on `vertex`, after the checks every complex passes, with the checks of the
/// frames of the corner.
fn converts(name: &str, cage: &Cage, vertex: CageVertexId, cells: usize, outer_smooth: bool) -> Complex {
    let complex = checked(name, cage, SubdFaces::Merged);
    assert_frames(&complex, cage, vertex, cells, outer_smooth);
    complex
}

#[test]
fn the_rectangles_around_a_corner_ring_are_exact_pieces_of_the_limit_surface() {
    // The frames are not the limit surface, but every regular cell beside them is: the rows beyond the spokes come from
    // the neighbouring cells.
    let plane = jittered(&grid(6, 6, |i, j| 0.2 * ((i + 2 * j) % 3) as f64), 0.1, 31);
    let middle = grid_vertex(&plane, 6, 3, 3);
    crate::exact_tests::exact_on("grid with a corner", &cornered(&plane, middle));
    let ring = jittered(&torus(8, 6, 3.0, 1.0), 0.03, 32);
    let vertex = ring.vertices().next().expect("a vertex").0;
    crate::exact_tests::exact_on("torus with a corner", &cornered(&ring, vertex));
    let ball = jittered(&sphere(6, RINGS, RADIUS), 0.05, 33);
    let pole = ball.vertex_by_number(1).expect("the north pole");
    crate::exact_tests::exact_on("sphere with a corner at a pole", &cornered(&ball, pole));
}

#[test]
fn a_corner_tag_on_a_vertex_of_a_cube_makes_three_frames_in_a_closed_cage() {
    let cage = cube();
    let vertex = cage.vertices().next().expect("a vertex").0;
    let cage = cornered(&cage, vertex);
    let complex = converts("cube with a corner", &cage, vertex, 3, true);
    // Seven caps of three cells and the three frames of the corner.
    assert_eq!(crate::surface_support::kinds(&complex), (0, 21, 3));
    assert!(complex.components()[0].closed);
}

#[test]
fn a_corner_tag_on_a_vertex_of_a_torus_makes_four_frames_among_rectangles() {
    let cage = torus(8, 6, 3.0, 1.0);
    let vertex = cage.vertices().next().expect("a vertex").0;
    let cage = cornered(&cage, vertex);
    let complex = converts("torus with a corner", &cage, vertex, 4, true);
    let (rectangles, caps, frames) = crate::surface_support::kinds(&complex);
    assert_eq!((caps, frames), (0, 4));
    assert!(rectangles > 0);
}

#[test]
fn a_corner_tag_on_the_pole_of_a_sphere_makes_a_frame_per_triangle_in_a_closed_cage() {
    for k in [5, 6, 7] {
        let cage = sphere(k, RINGS, RADIUS);
        let pole = cage.vertex_by_number(1).expect("the north pole");
        let cage = cornered(&cage, pole);
        converts(&format!("sphere of {k} with a corner"), &cage, pole, k, true);
    }
}

#[test]
fn a_corner_tag_on_a_vertex_inside_an_open_cage_makes_a_frame_per_face() {
    // A grid (valence 4), a box without its top (valence 3) and a dome (valences 5 and 6): the vertex is inside the
    // surface and the cage has a boundary.
    let plane = grid(5, 5, |i, j| 0.1 * ((i * j) % 3) as f64);
    let middle = grid_vertex(&plane, 5, 2, 2);
    converts("grid with a corner", &cornered(&plane, middle), middle, 4, true);

    // The cube of side 2 about the origin without the faces that lie in its bottom: the vertices of the top are inside.
    let open_box = without_faces_below(&cube(), -1.0 + LINEAR_RESOLUTION);
    let top = vertex_at(&open_box, Vec3::new(-1.0, -1.0, 1.0));
    converts("open box with a corner", &cornered(&open_box, top), top, 3, true);

    for k in [5, 6] {
        let dome = without_faces_below(&sphere(k, RINGS, RADIUS), -RADIUS / 2.0);
        let pole = vertex_at(&dome, Vec3::new(0.0, 0.0, RADIUS));
        converts(
            &format!("dome of {k} with a corner"),
            &cornered(&dome, pole),
            pole,
            k,
            true,
        );
    }
}

#[test]
fn a_corner_tag_where_one_crease_ends_has_a_frame_for_every_face_around_the_whole_turn() {
    // The sector starts and ends at the one sharp edge: an open fan whose first and last spoke are that edge.
    let plane = grid(5, 5, |i, j| 0.1 * ((i * j) % 3) as f64);
    let ends = [((0, 2), (1, 2)), ((1, 2), (2, 2))];
    let creased = crate::test_support::tagged(&plane, 5, &ends, Sharpness::Crease);
    let vertex = grid_vertex(&creased, 5, 2, 2);
    let cage = cornered(&creased, vertex);
    let index = cage.topology().vertex_index(vertex).expect("indexed");
    let sectors = cage.sectors(index);
    assert_eq!((sectors.len(), sectors[0].faces.len(), sectors[0].closed), (1, 4, true));
    converts("corner at the end of a crease", &cage, vertex, 4, false);
}

#[test]
fn a_corner_ring_is_a_fan_of_the_cage_without_a_cap() {
    for k in [3, 4, 5, 6, 9, 12, crate::sharpness::VALENCE_MAX] {
        let fan = FanShape::corner_ring(k).expect("a corner ring");
        let cage = planar_fan(fan);
        let centre = cage.vertex_by_number(1).expect("the centre");
        assert_eq!(
            cage.vertex_kind(cage.topology().vertex_index(centre).expect("indexed")),
            VertexKind::Corner
        );
        let layout = cage.layout(SubdFaces::Merged).expect("a layout");
        assert_eq!(layout.fan_count(), 1, "k {k}: the corner ring is one fan");
        converts(&format!("fan of {k}"), &cage, centre, k, false);
    }
}

#[test]
fn a_corner_tag_on_a_boundary_vertex_with_two_faces_makes_two_frames() {
    let plane = grid(4, 2, |i, j| 0.1 * ((i + 2 * j) % 3) as f64);
    let vertex = grid_vertex(&plane, 4, 2, 0);
    converts("boundary corner of two", &cornered(&plane, vertex), vertex, 2, false);
}

#[test]
fn a_corner_tag_on_a_boundary_vertex_with_three_faces_makes_a_cap_and_no_frame() {
    // Three faces at a corner are the L of three patches with a cap of c = 0: the sector has a cap, not frames.
    let cage = planar_fan(FanShape::new(VertexKind::Crease, 3));
    let centre = cage.vertex_by_number(1).expect("the centre");
    let cage = cornered(&cage, centre);
    let complex = checked("boundary corner of three", &cage, SubdFaces::Merged);
    assert!(frames_at(&complex, 1).is_empty());
    let caps = complex
        .faces()
        .iter()
        .filter(|face| {
            face.kind
                == FaceKind::Cap {
                    vertex: CapVertex::Vertex(1),
                }
        })
        .count();
    assert_eq!(caps, 3);
}

#[test]
fn a_corner_tag_on_a_boundary_vertex_with_four_faces_makes_four_frames() {
    let cage = planar_fan(FanShape::new(VertexKind::Crease, 4));
    let centre = cage.vertex_by_number(1).expect("the centre");
    converts("boundary corner of four", &cornered(&cage, centre), centre, 4, false);
}

#[test]
fn where_three_creases_meet_the_sectors_of_one_two_and_three_faces_are_a_regular_cell_frames_and_a_cap() {
    // Six faces around a vertex with creases along the edges 0, 1 and 3: the sectors have 1, 2 and 3 faces.
    let cage = planar_fan(FanShape::new(VertexKind::Smooth, 6));
    let mut builder = CageBuilder::new(&cage);
    let centre = cage.vertex_by_number(1).expect("the centre");
    for spoke in [0, 1, 3] {
        let end = cage.vertex_by_number(2 + spoke).expect("the end of a spoke");
        let edge = builder.edge_between(centre, end).expect("a spoke is an edge");
        builder.set_sharpness(edge, Sharpness::Crease);
    }
    let cage = builder.finish().cage;
    let vertex = cage.topology().vertex_index(centre).expect("indexed");
    assert_eq!(cage.vertex_kind(vertex), VertexKind::Corner);
    let sectors: Vec<usize> = cage.sectors(vertex).iter().map(|sector| sector.faces.len()).collect();
    assert_eq!(sectors, vec![1, 2, 3]);
    let complex = checked("three creases", &cage, SubdFaces::Merged);
    // The sector of two faces has frames, whose spokes are sharp; the sector of three has a cap.
    assert_frames(&complex, &cage, centre, 2, false);
    let caps = complex
        .faces()
        .iter()
        .filter(|face| {
            face.kind
                == FaceKind::Cap {
                    vertex: CapVertex::Vertex(1),
                }
        })
        .count();
    assert_eq!(caps, 3);
}
