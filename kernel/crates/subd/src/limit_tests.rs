//! The frames of a smooth fan against the limit surface: along its two outer sides a frame must agree with the limit
//! surface in position and in the first and second derivative across the side.
//!
//! The oracle is one step of the rules of Catmull and Clark on the local mesh of the fan (V, the points of the spokes
//! and of the cells, the four quads of the quadrant of V of every cell), written out here independently of the frames.
//! The step gives the points of the regular cells of the next level beside the outer sides of a cell; their uniform
//! bicubic B-splines are pieces of the limit surface, because their four corners have the valence four.

use std::collections::BTreeMap;

use pm_numerics::Vec3;

use crate::fan::FanShape;
use crate::fan_test_support::{bezier_of_net, evaluate, net_of, random_points};
use crate::frame::{FanPoints, Frames};
use crate::kinds::VertexKind;

/// How far a frame may lie from the limit surface in a value or a derivative across its side: rounding of the
/// frame, of one refinement step and of the derivatives of a patch of degree 3.
const LIMIT_ROUNDING: f64 = 1e-12;

/// The number of places along a side at which the frame is compared with the limit surface.
const SIDE_SAMPLES: usize = 5;

/// A vertex of the local mesh of a fan.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Id {
    Centre,
    /// The end of spoke m.
    First(usize),
    /// The point beyond the end of spoke m.
    Second(usize),
    /// The points d, e, f and g of cell i.
    D(usize),
    E(usize),
    F(usize),
    G(usize),
}

/// The local mesh of a smooth fan: the positions of its vertices and its quadrilateral faces, each as the four vertices
/// in order around it.
struct LocalMesh {
    cells: usize,
    /// Whether the centre is a corner: its vertex point is the centre itself.
    corner: bool,
    positions: BTreeMap<Id, Vec3>,
    faces: Vec<[Id; 4]>,
}

impl LocalMesh {
    fn new(points: &FanPoints<Vec3>) -> LocalMesh {
        let k = points.fan().cells();
        let mut positions = BTreeMap::new();
        positions.insert(Id::Centre, *points.vertex());
        for m in 0..k {
            positions.insert(Id::First(m), points.spoke(m).first);
            positions.insert(Id::Second(m), points.spoke(m).second);
            let cell = points.cell(m);
            positions.insert(Id::D(m), cell.p11);
            positions.insert(Id::E(m), cell.p21);
            positions.insert(Id::F(m), cell.p12);
            positions.insert(Id::G(m), cell.p22);
        }
        let mut mesh = LocalMesh {
            cells: k,
            corner: points.fan().kind().is_corner(),
            positions,
            faces: Vec::new(),
        };
        for i in 0..k {
            for (r, s) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let face = [(r, s), (r + 1, s), (r + 1, s + 1), (r, s + 1)].map(|(a, b)| mesh.vertex(i, a, b));
                mesh.faces.push(face);
            }
        }
        mesh
    }

    /// The vertex at (r, s) in the chart of cell `i`, r and s from −1 to 2 but not both −1: beyond a spoke the chart of
    /// the neighbouring cell, turned.
    fn vertex(&self, i: usize, r: i32, s: i32) -> Id {
        let i = i % self.cells;
        match (r, s) {
            (0, 0) => Id::Centre,
            (1, 0) => Id::First(i),
            (2, 0) => Id::Second(i),
            (0, 1) => Id::First((i + 1) % self.cells),
            (0, 2) => Id::Second((i + 1) % self.cells),
            (1, 1) => Id::D(i),
            (2, 1) => Id::E(i),
            (1, 2) => Id::F(i),
            (2, 2) => Id::G(i),
            (-1, s) if s >= 0 => self.vertex(i + 1, s, 1),
            (r, -1) if r >= 0 => self.vertex(i + self.cells - 1, 1, r),
            _ => panic!("the place ({r}, {s}) of the chart of a cell is not in the local mesh"),
        }
    }

    /// The faces that contain both `a` and `b` as neighbours on their boundary.
    fn faces_at_edge(&self, a: Id, b: Id) -> Vec<&[Id; 4]> {
        self.faces
            .iter()
            .filter(|face| {
                (0..4).any(|c| (face[c], face[(c + 1) % 4]) == (a, b) || (face[c], face[(c + 1) % 4]) == (b, a))
            })
            .collect()
    }

    fn face_point(&self, face: &[Id; 4]) -> Vec3 {
        face.iter().fold(Vec3::ZERO, |sum, id| sum + self.positions[id]) * 0.25
    }

    /// The point of the next level on the edge from `a` to `b`: (a + b + the two face points) / 4.
    fn edge_point(&self, a: Id, b: Id) -> Vec3 {
        let faces = self.faces_at_edge(a, b);
        assert_eq!(faces.len(), 2, "the edge has two faces in the local mesh");
        (self.positions[&a] + self.positions[&b] + self.face_point(faces[0]) + self.face_point(faces[1])) * 0.25
    }

    /// The point of the next level at the vertex `v`: ((n − 2) v + Σ neighbours / n + Σ face points / n) / n, for a
    /// vertex all of whose faces are in the local mesh; the rule Corner at a corner: the vertex itself.
    fn vertex_point(&self, v: Id) -> Vec3 {
        if self.corner && v == Id::Centre {
            return self.positions[&v];
        }
        let faces: Vec<&[Id; 4]> = self.faces.iter().filter(|face| face.contains(&v)).collect();
        let mut neighbours: Vec<Id> = Vec::new();
        for face in &faces {
            let at = face
                .iter()
                .position(|&id| id == v)
                .expect("the face contains the vertex");
            for neighbour in [face[(at + 1) % 4], face[(at + 3) % 4]] {
                if !neighbours.contains(&neighbour) {
                    neighbours.push(neighbour);
                }
            }
        }
        let n = neighbours.len();
        assert_eq!(faces.len(), n, "the star of the vertex is complete in the local mesh");
        let around = neighbours.iter().fold(Vec3::ZERO, |sum, id| sum + self.positions[id]);
        let face_points = faces.iter().fold(Vec3::ZERO, |sum, face| sum + self.face_point(face));
        (self.positions[&v] * (n as f64 - 2.0) + around * (1.0 / n as f64) + face_points * (1.0 / n as f64))
            * (1.0 / n as f64)
    }

    /// The point of the next level at (r, s) in the chart of cell `i` with the unit of half a cell: a vertex point where
    /// both are even, an edge point where one is odd, a face point where both are.
    fn refined(&self, i: usize, r: i32, s: i32) -> Vec3 {
        let (half_r, half_s) = (r.div_euclid(2), s.div_euclid(2));
        match (r.rem_euclid(2), s.rem_euclid(2)) {
            (0, 0) => self.vertex_point(self.vertex(i, half_r, half_s)),
            (1, 0) => self.edge_point(self.vertex(i, half_r, half_s), self.vertex(i, half_r + 1, half_s)),
            (0, 1) => self.edge_point(self.vertex(i, half_r, half_s), self.vertex(i, half_r, half_s + 1)),
            _ => {
                let corners = [(0, 0), (1, 0), (1, 1), (0, 1)].map(|(a, b)| self.vertex(i, half_r + a, half_s + b));
                self.face_point(&corners)
            }
        }
    }
}

#[test]
fn the_frames_of_a_smooth_fan_and_of_a_corner_ring_agree_with_the_limit_surface_along_their_outer_sides() {
    let valences = [3, 4, 5, 6, 7, 8, 12];
    let smooth = valences.map(|k| FanShape::new(VertexKind::Smooth, k));
    let rings = valences.map(|k| FanShape::corner_ring(k).expect("a corner ring"));
    for fan in smooth.into_iter().chain(rings) {
        let k = fan.cells();
        for seed in 0..3 {
            let points = random_points(fan, 40 + seed);
            let (frames, mesh) = (Frames::new(&points), LocalMesh::new(&points));
            for cell in 0..k {
                let frame = net_of(frames.cell(cell));
                // The regular cell of the next level beside the side u = 1 covers u in [1/2, 1] and v in [0, 1/2]: its
                // net is the points at r from 0 to 3 and s from −1 to 2 of the chart in half cells.
                let beside_u: [[Vec3; 4]; 4] =
                    std::array::from_fn(|a| std::array::from_fn(|b| mesh.refined(cell, a as i32, b as i32 - 1)));
                // The one beside the side v = 1 covers u in [0, 1/2] and v in [1/2, 1]: r from −1 to 2, s from 0 to 3.
                let beside_v: [[Vec3; 4]; 4] =
                    std::array::from_fn(|a| std::array::from_fn(|b| mesh.refined(cell, a as i32 - 1, b as i32)));
                let (limit_u, limit_v) = (net_of(&bezier_of_net(beside_u)), net_of(&bezier_of_net(beside_v)));
                for order in 0..=2 {
                    // A derivative across the side of the cell is that of the half cell times 2 to the order.
                    let scale = f64::from(1_u32 << order);
                    for sample in 0..SIDE_SAMPLES {
                        let t = sample as f64 / (SIDE_SAMPLES - 1) as f64;
                        let across_u = (
                            evaluate(&frame, 1.0, t / 2.0, order, 0),
                            evaluate(&limit_u, 1.0, t, order, 0) * scale,
                        );
                        let across_v = (
                            evaluate(&frame, t / 2.0, 1.0, 0, order),
                            evaluate(&limit_v, t, 1.0, 0, order) * scale,
                        );
                        for (side, (a, b)) in [("u", across_u), ("v", across_v)] {
                            assert!(
                                (a - b).length() < LIMIT_ROUNDING,
                                "k {k} seed {seed} cell {cell} side {side} = 1 at {t}, derivative {order}: {}",
                                (a - b).length()
                            );
                        }
                    }
                }
            }
        }
    }
}
