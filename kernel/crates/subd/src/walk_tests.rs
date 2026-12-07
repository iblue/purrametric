//! Tests of the walks on the half-edge index: rings, loops, face loops, boundary chains and the boundary of a region.

use std::collections::BTreeSet;

use pm_numerics::Vec3;

use crate::test_support::{box_parameters, grid, grid_edge, grid_vertex};
use crate::{Cage, CageBuilder, CageOp, CageTopology, EdgeIndex, FaceIndex, NoGeometry, VertexIndex};

/// The dense index of the vertex of the grid point (i, j) of a grid of nx × ny faces built by `grid`.
fn grid_point(cage: &Cage, nx: usize, i: usize, j: usize) -> VertexIndex {
    cage.topology()
        .vertex_index(grid_vertex(cage, nx, i, j))
        .expect("a vertex")
}

/// The dense index of the edge between two grid points.
fn edge_between(cage: &Cage, nx: usize, a: (usize, usize), b: (usize, usize)) -> EdgeIndex {
    cage.topology().edge_index(grid_edge(cage, nx, a, b)).expect("an edge")
}

/// The dense index of the face of the grid point (i, j) of a grid of nx faces in a row: the face whose lower left
/// corner it is.
fn grid_face(cage: &Cage, nx: usize, i: usize, j: usize) -> FaceIndex {
    let id = cage.face_by_number((j * nx + i + 1) as u32).expect("a face");
    cage.topology().face_index(id).expect("a face")
}

/// The vertex of a cage at a position.
fn vertex_at(cage: &Cage, position: Vec3) -> VertexIndex {
    let (id, _) = cage
        .vertices()
        .find(|(_, vertex)| vertex.position() == position)
        .expect("a vertex at the position");
    cage.topology().vertex_index(id).expect("a vertex")
}

fn a_box(faces: [u32; 3]) -> Cage {
    Cage::new()
        .apply(&CageOp::Box(box_parameters([2.0, 2.0, 2.0], faces)), &NoGeometry)
        .expect("a box")
        .cage
}

/// The grid of 3 × 3 faces with its middle face removed: a sheet with a hole.
fn grid_with_a_hole() -> Cage {
    let cage = grid(3, 3, |_, _| 0.0);
    let middle = cage.face_by_number(5).expect("the middle face");
    let mut builder = CageBuilder::new(&cage);
    builder.remove_face(middle);
    builder.finish().cage
}

/// The positions of the vertices of a chain.
fn positions(cage: &Cage, topology: &CageTopology, vertices: &[VertexIndex]) -> Vec<Vec3> {
    vertices
        .iter()
        .map(|&v| cage.vertex(topology.vertex_id(v)).position())
        .collect()
}

#[test]
fn the_ring_through_an_edge_of_a_grid_crosses_the_grid_and_carries_one_side() {
    let cage = grid(3, 2, |_, _| 0.0);
    let topology = cage.topology();
    let edge = edge_between(&cage, 3, (1, 0), (1, 1));
    let from = grid_point(&cage, 3, 1, 0);
    let ring = topology.edge_ring(edge, from);
    // The four vertical edges of the strip, and the three quads between them; open at both ends.
    assert_eq!((ring.edges.len(), ring.quads.len(), ring.closed), (4, 3, false));
    assert_eq!(ring.edges[ring.start], edge);
    assert_eq!(ring.sides[ring.start], [from, grid_point(&cage, 3, 1, 1)]);
    let columns: BTreeSet<_> = (0..=3).map(|i| edge_between(&cage, 3, (i, 0), (i, 1))).collect();
    assert_eq!(ring.edges.iter().copied().collect::<BTreeSet<_>>(), columns);
    // Every edge of the ring has its lower end first, whichever way the edge itself runs.
    for side in &ring.sides {
        let [low, high] = positions(&cage, topology, side)[..] else {
            panic!("two ends")
        };
        assert_eq!((low.y, high.y), (0.0, 1.0));
    }
    // The edges come in order along the strip, from one end to the other, and the quads lie between them.
    let xs: Vec<f64> = ring
        .sides
        .iter()
        .map(|side| positions(&cage, topology, side)[0].x)
        .collect();
    assert!(xs == [0.0, 1.0, 2.0, 3.0] || xs == [3.0, 2.0, 1.0, 0.0], "{xs:?}");
    for (k, &quad) in ring.quads.iter().enumerate() {
        let corners: BTreeSet<_> = topology.face_vertices(quad).collect();
        for edge in [ring.edges[k], ring.edges[k + 1]] {
            assert!(topology.edge_ends(edge).iter().all(|end| corners.contains(end)));
        }
    }
}

#[test]
fn the_ring_is_the_same_whichever_end_is_carried_and_whichever_edge_of_it_is_asked() {
    let cage = grid(3, 2, |_, _| 0.0);
    let topology = cage.topology();
    let edge = edge_between(&cage, 3, (1, 0), (1, 1));
    let low = topology.edge_ring(edge, grid_point(&cage, 3, 1, 0));
    let high = topology.edge_ring(edge, grid_point(&cage, 3, 1, 1));
    assert_eq!(low.edges, high.edges);
    for (a, b) in low.sides.iter().zip(&high.sides) {
        assert_eq!(*a, [b[1], b[0]]);
    }
    // Asked at the last edge of the ring, the ring has the same edges.
    let last = *low.edges.last().expect("an edge");
    let other = topology.edge_ring(last, topology.edge_ends(last)[0]);
    assert_eq!(
        other.edges.iter().copied().collect::<BTreeSet<_>>(),
        low.edges.iter().copied().collect::<BTreeSet<_>>()
    );
}

#[test]
fn a_ring_around_a_box_closes() {
    let cage = a_box([2, 2, 2]);
    let topology = cage.topology();
    let low = vertex_at(&cage, Vec3::new(1.0, 0.0, 0.0));
    let high = vertex_at(&cage, Vec3::new(1.0, 0.0, 1.0));
    let edge = topology
        .vertex_edges(low)
        .into_iter()
        .find(|&e| topology.other_end(e, low) == high)
        .expect("the vertical edge");
    let ring = topology.edge_ring(edge, low);
    // Eight vertical edges around the lower belt of the box, and eight quads.
    assert_eq!(
        (ring.edges.len(), ring.quads.len(), ring.closed, ring.start),
        (8, 8, true, 0)
    );
    assert_eq!(ring.edges[0], edge);
    let belt: BTreeSet<_> = ring.edges.iter().copied().collect();
    assert_eq!(belt.len(), 8);
    for side in &ring.sides {
        let [a, b] = positions(&cage, topology, side)[..] else {
            panic!("two ends")
        };
        assert_eq!((a.z, b.z), (0.0, 1.0), "the carried end stays the lower one all around");
    }
}

#[test]
fn a_ring_stops_at_a_face_that_is_not_a_quad_and_at_the_boundary() {
    // A quad with a triangle across its right side.
    let mut builder = CageBuilder::new(&Cage::new());
    let v: Vec<_> = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
        .iter()
        .map(|&(x, y)| builder.add_vertex(Vec3::new(x, y, 0.0)))
        .collect();
    builder.add_face(&[v[0], v[1], v[4], v[3]]);
    builder.add_face(&[v[4], v[1], v[2]]);
    let left = builder.edge_between(v[0], v[3]).expect("an edge");
    let middle = builder.edge_between(v[1], v[4]).expect("an edge");
    let cage = builder.finish().cage;
    let topology = cage.topology();
    let ring = topology.edge_ring(
        topology.edge_index(left).expect("an edge"),
        topology.vertex_index(v[0]).expect("a vertex"),
    );
    // The edge opposite on the quad is the last of the ring: the triangle behind it is no quad.
    assert_eq!(ring.edges.len(), 2);
    assert_eq!(ring.quads.len(), 1);
    assert!(!ring.closed);
    // From the edge between quad and triangle the ring goes through the quad only.
    let ring = topology.edge_ring(
        topology.edge_index(middle).expect("an edge"),
        topology.vertex_index(v[1]).expect("a vertex"),
    );
    assert_eq!((ring.edges.len(), ring.quads.len()), (2, 1));
    assert_eq!(ring.edges[ring.start], topology.edge_index(middle).expect("an edge"));
}

#[test]
fn an_edge_without_a_quad_beside_it_is_a_ring_of_its_own() {
    let mut builder = CageBuilder::new(&Cage::new());
    let corners = [Vec3::ZERO, Vec3::X, Vec3::Y].map(|p| builder.add_vertex(p));
    builder.add_face(&corners);
    let cage = builder.finish().cage;
    let topology = cage.topology();
    let ring = topology.edge_ring(EdgeIndex::from_at(0), topology.edge_ends(EdgeIndex::from_at(0))[1]);
    assert_eq!(
        (ring.edges.len(), ring.quads.len(), ring.closed, ring.start),
        (1, 0, false, 0)
    );
    assert_eq!(ring.sides[0][0], topology.edge_ends(EdgeIndex::from_at(0))[1]);
}

#[test]
#[should_panic(expected = "is no end of the edge")]
fn a_ring_is_asked_from_an_end_of_the_edge() {
    let cage = grid(2, 2, |_, _| 0.0);
    let edge = edge_between(&cage, 2, (0, 0), (1, 0));
    cage.topology().edge_ring(edge, grid_point(&cage, 2, 2, 2));
}

#[test]
fn the_loop_through_an_edge_of_a_grid_runs_to_the_boundary() {
    let cage = grid(4, 4, |_, _| 0.0);
    let topology = cage.topology();
    let walked = topology.edge_loop(edge_between(&cage, 4, (1, 2), (2, 2)));
    assert!(!walked.closed);
    assert_eq!((walked.vertices.len(), walked.edges.len()), (5, 4));
    let xs: Vec<f64> = positions(&cage, topology, &walked.vertices)
        .iter()
        .map(|p| p.x)
        .collect();
    assert!(
        xs == [0.0, 1.0, 2.0, 3.0, 4.0] || xs == [4.0, 3.0, 2.0, 1.0, 0.0],
        "{xs:?}"
    );
    // Edge k joins vertex k and k + 1.
    for (k, &edge) in walked.edges.iter().enumerate() {
        let mut ends = topology.edge_ends(edge);
        ends.sort();
        let mut chain = [walked.vertices[k], walked.vertices[k + 1]];
        chain.sort();
        assert_eq!(ends, chain);
    }
    // The loop is the same from every edge of it.
    for &edge in &walked.edges {
        let again = topology.edge_loop(edge);
        assert_eq!(
            again.edges.iter().copied().collect::<BTreeSet<_>>(),
            walked.edges.iter().copied().collect::<BTreeSet<_>>()
        );
    }
}

#[test]
fn loops_around_a_box_close() {
    let cage = a_box([2, 2, 2]);
    let topology = cage.topology();
    let point = |x: f64, y: f64, z: f64| vertex_at(&cage, Vec3::new(x, y, z));
    let join = |a: VertexIndex, b: VertexIndex| {
        topology
            .vertex_edges(a)
            .into_iter()
            .find(|&e| topology.other_end(e, a) == b)
            .expect("an edge")
    };
    // The belt at half height.
    let belt = topology.edge_loop(join(point(0.0, 0.0, 1.0), point(1.0, 0.0, 1.0)));
    assert!(belt.closed);
    assert_eq!((belt.vertices.len(), belt.edges.len()), (8, 8));
    assert!(positions(&cage, topology, &belt.vertices).iter().all(|p| p.z == 1.0));
    // The great circle over the top.
    let circle = topology.edge_loop(join(point(1.0, 0.0, 0.0), point(1.0, 0.0, 1.0)));
    assert!(circle.closed);
    assert_eq!(circle.edges.len(), 8);
    assert!(positions(&cage, topology, &circle.vertices).iter().all(|p| p.x == 1.0));
    // A closed loop starts with the edge it was asked for.
    let asked = join(point(1.0, 0.0, 0.0), point(1.0, 0.0, 1.0));
    assert_eq!(circle.edges[0], asked);
}

#[test]
fn a_loop_stops_at_a_vertex_of_another_valence() {
    // Every vertex of a cube has three edges: the loop through an edge is the edge.
    let cage = a_box([1, 1, 1]);
    let topology = cage.topology();
    let walked = topology.edge_loop(EdgeIndex::from_at(0));
    assert_eq!(
        (walked.vertices.len(), walked.edges.len(), walked.closed),
        (2, 1, false)
    );
}

#[test]
fn a_boundary_edge_goes_on_along_the_boundary_and_an_inner_edge_stops_there() {
    let cage = grid(2, 2, |_, _| 0.0);
    let topology = cage.topology();
    let walked = topology.edge_loop(edge_between(&cage, 2, (0, 0), (1, 0)));
    assert!(walked.closed);
    assert_eq!(walked.edges.len(), 8);
    assert!(
        walked.edges.iter().all(|&e| topology.is_boundary_edge(e)),
        "the loop of a boundary edge is the boundary"
    );
    // An inner edge to the boundary: its end on the boundary has three edges, and it stops.
    let inner = topology.edge_loop(edge_between(&cage, 2, (1, 0), (1, 1)));
    assert_eq!(
        inner.edges.len(),
        2,
        "the two inner edges of the column, which stop at the boundary"
    );
    assert!(!inner.closed);
}

#[test]
fn an_inner_edge_does_not_pass_a_boundary_vertex_of_four_edges() {
    // An L of three quads: the vertex at the inner corner has four edges and lies on the boundary.
    let mut builder = CageBuilder::new(&Cage::new());
    let mut at = std::collections::BTreeMap::new();
    for (i, j) in [(0, 0), (1, 0), (2, 0), (0, 1), (1, 1), (2, 1), (0, 2), (1, 2)] {
        at.insert((i, j), builder.add_vertex(Vec3::new(f64::from(i), f64::from(j), 0.0)));
    }
    for (i, j) in [(0, 0), (1, 0), (0, 1)] {
        builder.add_face(&[at[&(i, j)], at[&(i + 1, j)], at[&(i + 1, j + 1)], at[&(i, j + 1)]]);
    }
    let corner = at[&(1, 1)];
    let inner_id = builder.edge_between(at[&(0, 1)], corner).expect("an edge");
    let boundary_id = builder.edge_between(corner, at[&(2, 1)]).expect("an edge");
    let cage = builder.finish().cage;
    let topology = cage.topology();
    let corner_index = topology.vertex_index(corner).expect("a vertex");
    assert_eq!(topology.valence(corner_index), 4);
    assert!(topology.is_boundary_vertex(corner_index));
    let inner = topology.edge_loop(topology.edge_index(inner_id).expect("an edge"));
    assert_eq!(inner.edges.len(), 1, "an inner edge stops at a vertex on the boundary");
    let along = topology.edge_loop(topology.edge_index(boundary_id).expect("an edge"));
    assert!(along.edges.iter().all(|&e| topology.is_boundary_edge(e)));
    assert!(along.closed);
    assert_eq!(along.edges.len(), 8);
}

#[test]
fn the_face_loop_of_two_neighbours_is_the_row_of_quads_through_them() {
    let cage = grid(3, 3, |_, _| 0.0);
    let topology = cage.topology();
    let lane = topology.face_loop(grid_face(&cage, 3, 0, 1), grid_face(&cage, 3, 1, 1));
    let expected: BTreeSet<_> = (0..3).map(|i| grid_face(&cage, 3, i, 1)).collect();
    assert_eq!(lane.iter().copied().collect::<BTreeSet<_>>(), expected);
    assert_eq!(lane.len(), 3);
    // Across the other pair of sides: the column.
    let column = topology.face_loop(grid_face(&cage, 3, 1, 0), grid_face(&cage, 3, 1, 1));
    let expected: BTreeSet<_> = (0..3).map(|j| grid_face(&cage, 3, 1, j)).collect();
    assert_eq!(column.iter().copied().collect::<BTreeSet<_>>(), expected);
    // Faces that share no edge have no loop.
    assert!(
        topology
            .face_loop(grid_face(&cage, 3, 0, 0), grid_face(&cage, 3, 2, 2))
            .is_empty()
    );
    assert!(
        topology
            .face_loop(grid_face(&cage, 3, 0, 0), grid_face(&cage, 3, 1, 1))
            .is_empty()
    );
}

#[test]
fn the_face_loop_around_a_box_closes_and_leaves_out_a_face_that_is_no_quad() {
    let cage = a_box([2, 1, 1]);
    let topology = cage.topology();
    let lane = topology.face_loop(FaceIndex::from_at(0), FaceIndex::from_at(1));
    // The two bottom faces, then up the side, over the top and down the other side: a closed ring of six quads.
    assert_eq!(lane.len(), 6);
    assert_eq!(lane.iter().copied().collect::<BTreeSet<_>>().len(), 6);

    // A triangle beside a quad: the loop contains the quad only.
    let mut builder = CageBuilder::new(&Cage::new());
    let v: Vec<_> = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
        .iter()
        .map(|&(x, y)| builder.add_vertex(Vec3::new(x, y, 0.0)))
        .collect();
    let quad = builder.add_face(&[v[0], v[1], v[4], v[3]]);
    let triangle = builder.add_face(&[v[4], v[1], v[2]]);
    let cage = builder.finish().cage;
    let topology = cage.topology();
    let lane = topology.face_loop(
        topology.face_index(quad).expect("a face"),
        topology.face_index(triangle).expect("a face"),
    );
    assert_eq!(lane, vec![topology.face_index(quad).expect("a face")]);
}

#[test]
fn the_boundary_chain_of_a_sheet_is_a_closed_loop_in_the_direction_of_its_faces() {
    let cage = grid(2, 2, |_, _| 0.0);
    let topology = cage.topology();
    let chain = topology
        .boundary_chain(edge_between(&cage, 2, (1, 0), (2, 0)))
        .expect("a boundary edge");
    assert!(chain.closed);
    assert_eq!((chain.vertices.len(), chain.edges.len()), (8, 8));
    assert_eq!(chain.edges[0], edge_between(&cage, 2, (1, 0), (2, 0)));
    for k in 0..8 {
        let (from, to) = (chain.vertices[k], chain.vertices[(k + 1) % 8]);
        let half = topology
            .half_edge_between(from, to)
            .expect("a face runs along the chain");
        assert_eq!(topology.edge(half), chain.edges[k]);
        assert!(topology.twin(half).is_none());
    }
    // An inner edge has no chain.
    assert_eq!(topology.boundary_chain(edge_between(&cage, 2, (1, 0), (1, 1))), None);
}

#[test]
fn the_boundary_chains_of_a_cage_are_listed_once_in_the_order_of_their_first_edge() {
    let hole = grid_with_a_hole();
    let topology = hole.topology();
    let chains = topology.boundary_chains();
    assert_eq!(chains.len(), 2);
    let sizes: BTreeSet<_> = chains.iter().map(|c| c.edges.len()).collect();
    assert_eq!(sizes, BTreeSet::from([12, 4]));
    assert!(chains[0].edges[0] < chains[1].edges[0]);
    let all: usize = chains.iter().map(|c| c.edges.len()).sum();
    let boundary = (0..topology.edge_count())
        .filter(|&e| topology.is_boundary_edge(EdgeIndex::from_at(e)))
        .count();
    assert_eq!(all, boundary);
    // The inner loop runs the other way round the hole than the outer loop runs around the sheet: the faces beside
    // them are on the same side.
    for chain in &chains {
        for k in 0..chain.edges.len() {
            let (from, to) = (chain.vertices[k], chain.vertices[(k + 1) % chain.vertices.len()]);
            assert!(topology.half_edge_between(from, to).is_some());
        }
    }
    // A closed cage has none.
    assert!(a_box([2, 2, 2]).topology().boundary_chains().is_empty());
}

#[test]
fn a_boundary_path_is_the_boundary_edges_between_consecutive_vertices() {
    let cage = grid(2, 2, |_, _| 0.0);
    let topology = cage.topology();
    let path: Vec<_> = [(0, 0), (1, 0), (2, 0), (2, 1)]
        .iter()
        .map(|&(i, j)| grid_point(&cage, 2, i, j))
        .collect();
    let edges = topology.boundary_path(&path).expect("a boundary path");
    assert_eq!(edges.len(), 3);
    assert_eq!(edges[0], edge_between(&cage, 2, (0, 0), (1, 0)));
    // The path in the other direction is the same edges the other way round.
    let reversed: Vec<_> = path.iter().rev().copied().collect();
    let back = topology.boundary_path(&reversed).expect("a boundary path");
    assert_eq!(back, edges.iter().rev().copied().collect::<Vec<_>>());
    // A step along an inner edge, over a gap, and a repeated vertex end the path: the position of the step is named.
    let inner = [grid_point(&cage, 2, 1, 0), grid_point(&cage, 2, 1, 1)];
    assert_eq!(topology.boundary_path(&inner), Err(0));
    let gap = [path[0], path[2]];
    assert_eq!(topology.boundary_path(&gap), Err(0));
    assert_eq!(topology.boundary_path(&[path[0], path[1], path[1]]), Err(1));
    // Fewer than two vertices have no edge.
    assert_eq!(topology.boundary_path(&path[..1]), Ok(Vec::new()));
}

#[test]
fn the_boundary_of_one_face_is_its_sides_in_its_order() {
    let cage = grid(3, 3, |_, _| 0.0);
    let topology = cage.topology();
    let face = grid_face(&cage, 3, 1, 1);
    let loops = topology.region_boundary(&[face]);
    assert_eq!(loops.len(), 1);
    assert_eq!(loops[0].vertices, topology.face_vertices(face).collect::<Vec<_>>());
    assert!(loops[0].closed);
    assert_eq!(loops[0].edges.len(), 4);
}

#[test]
fn the_boundary_of_a_region_joins_the_sides_of_its_faces_and_leaves_out_the_inner_edges() {
    let cage = grid(3, 3, |_, _| 0.0);
    let topology = cage.topology();
    let region = [
        grid_face(&cage, 3, 0, 0),
        grid_face(&cage, 3, 1, 0),
        grid_face(&cage, 3, 0, 1),
    ];
    let loops = topology.region_boundary(&region);
    assert_eq!(loops.len(), 1);
    // An L of three quads has eight sides on its boundary, and the same face twice in the list changes nothing.
    assert_eq!(loops[0].edges.len(), 8);
    let repeated = [region[0], region[1], region[2], region[0]];
    assert_eq!(topology.region_boundary(&repeated), loops);
    let inner = edge_between(&cage, 3, (1, 0), (1, 1));
    assert!(!loops[0].edges.contains(&inner));
}

#[test]
fn the_boundary_of_a_ring_of_faces_is_two_loops_and_of_a_whole_closed_cage_none() {
    let cage = grid(3, 3, |_, _| 0.0);
    let topology = cage.topology();
    let ring: Vec<_> = (0..9).filter(|&k| k != 4).map(FaceIndex::from_at).collect();
    let loops = topology.region_boundary(&ring);
    assert_eq!(loops.len(), 2);
    let sizes: BTreeSet<_> = loops.iter().map(|c| c.edges.len()).collect();
    assert_eq!(sizes, BTreeSet::from([12, 4]));

    let boxed = a_box([2, 2, 2]);
    let all: Vec<_> = (0..boxed.face_count()).map(FaceIndex::from_at).collect();
    assert!(boxed.topology().region_boundary(&all).is_empty());
    assert!(boxed.topology().region_boundary(&[]).is_empty());
    // The faces of one side of the box have a boundary of eight edges.
    let bottom: Vec<_> = (0..4).map(FaceIndex::from_at).collect();
    let loops = boxed.topology().region_boundary(&bottom);
    assert_eq!((loops.len(), loops[0].edges.len()), (1, 8));
}

#[test]
fn a_region_that_touches_itself_at_a_vertex_has_a_loop_for_each_touch() {
    let cage = grid(2, 2, |_, _| 0.0);
    let topology = cage.topology();
    let diagonal = [grid_face(&cage, 2, 0, 0), grid_face(&cage, 2, 1, 1)];
    let loops = topology.region_boundary(&diagonal);
    assert_eq!(loops.len(), 2);
    assert!(loops.iter().all(|c| c.edges.len() == 4));
    let shared = grid_point(&cage, 2, 1, 1);
    assert!(loops.iter().all(|c| c.vertices.contains(&shared)));
}

#[test]
fn the_vertex_helpers_list_the_edges_and_faces_around_a_vertex() {
    let cage = grid(2, 2, |_, _| 0.0);
    let topology = cage.topology();
    let centre = grid_point(&cage, 2, 1, 1);
    assert_eq!(
        (topology.vertex_edges(centre).len(), topology.vertex_faces(centre).len()),
        (4, 4)
    );
    let side = grid_point(&cage, 2, 1, 0);
    assert_eq!(
        (topology.vertex_edges(side).len(), topology.vertex_faces(side).len()),
        (3, 2)
    );
    let (a, b) = (grid_point(&cage, 2, 0, 0), grid_point(&cage, 2, 1, 0));
    assert_eq!(topology.other_end(edge_between(&cage, 2, (0, 0), (1, 0)), a), b);
    assert!(topology.half_edge_between(a, b).is_some());
    assert!(topology.half_edge_between(b, a).is_none());
    assert!(topology.half_edge_between(a, grid_point(&cage, 2, 2, 2)).is_none());
}

#[test]
#[should_panic(expected = "is no end of the edge")]
fn the_other_end_of_an_edge_is_asked_of_one_of_its_ends() {
    let cage = grid(2, 2, |_, _| 0.0);
    let edge = edge_between(&cage, 2, (0, 0), (1, 0));
    cage.topology().other_end(edge, grid_point(&cage, 2, 2, 2));
}
