//! Helpers of the tests of the operations on the topology, the tags and the shape: running an operation and checking the
//! cage it returns, a snapshot of a whole cage by numbers, and small cages built from the tools Plane and Box and by hand.

use pm_geometry::{Frame, Plane};
use pm_numerics::Vec3;

use crate::sharpness::Sharpness;
use crate::{
    Anchor, Applied, Cage, CageBuilder, CageError, CageOp, CageVertexId, NoGeometry, Placement, PlaneParameters,
};

/// Runs an operation that must succeed and checks the invariants of the cage it returns.
pub(crate) fn apply(cage: &Cage, op: CageOp) -> Applied {
    let applied = match cage.apply(&op, &NoGeometry) {
        Ok(applied) => applied,
        Err(error) => panic!("the operation {op:?} failed: {error:?}"),
    };
    assert_eq!(applied.cage.check(), Ok(()), "{op:?}");
    applied
}

/// Runs an operation that must fail and returns the error; the input cage is checked to be untouched.
pub(crate) fn fails(cage: &Cage, op: CageOp) -> CageError {
    let before = snapshot(cage);
    let error = match cage.apply(&op, &NoGeometry) {
        Ok(_) => panic!("the operation {op:?} should have failed"),
        Err(error) => error,
    };
    assert_eq!(snapshot(cage), before, "a failed operation changed its input: {op:?}");
    error
}

/// A cage as numbers, to compare two cages by what they contain and not by their handles.
///
/// Vertices as (number, position, corner, frozen); edges as (number, the numbers of its ends in ascending order,
/// sharpness); faces as (number, the numbers of its corners in order).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Snapshot {
    pub vertices: Vec<(u32, Vec3, bool, bool)>,
    pub edges: Vec<(u32, [u32; 2], Sharpness)>,
    pub faces: Vec<(u32, Vec<u32>)>,
}

/// The snapshot of a cage.
pub(crate) fn snapshot(cage: &Cage) -> Snapshot {
    let number = |v: CageVertexId| cage.vertex(v).number();
    let mut vertices: Vec<_> = cage
        .vertices()
        .map(|(_, v)| (v.number(), v.position(), v.is_corner(), v.is_frozen()))
        .collect();
    vertices.sort_by_key(|v| v.0);
    let mut edges: Vec<_> = cage
        .edges()
        .map(|(_, e)| {
            let [a, b] = e.vertices().map(number);
            (e.number(), if a < b { [a, b] } else { [b, a] }, e.sharpness())
        })
        .collect();
    edges.sort_by_key(|e| e.0);
    let mut faces: Vec<_> = cage
        .faces()
        .map(|(_, f)| (f.number(), f.corners().iter().map(|&c| number(c)).collect()))
        .collect();
    faces.sort_by_key(|f| f.0);
    Snapshot { vertices, edges, faces }
}

/// The numbers of vertices, edges and faces.
pub(crate) fn counts(cage: &Cage) -> (usize, usize, usize) {
    (cage.vertex_count(), cage.edge_count(), cage.face_count())
}

/// The vertex that lies at `position` (within a nanometre).
pub(crate) fn vertex_at(cage: &Cage, position: Vec3) -> CageVertexId {
    let found: Vec<CageVertexId> = cage
        .vertices()
        .filter(|(_, v)| v.position().coincides(position, 1e-9))
        .map(|(id, _)| id)
        .collect();
    assert_eq!(found.len(), 1, "one vertex at {position:?}, found {found:?}");
    found[0]
}

/// The vertex of a grid built by [`crate::test_support::grid`] at the grid point (i, j), by its position, for a grid in
/// the plane z = 0 of width nx.
pub(crate) fn at(cage: &Cage, i: usize, j: usize) -> CageVertexId {
    vertex_at(cage, Vec3::new(i as f64, j as f64, 0.0))
}

/// The edge between two vertices of a cage.
pub(crate) fn edge_between(cage: &Cage, a: CageVertexId, b: CageVertexId) -> crate::CageEdgeId {
    CageBuilder::new(cage)
        .edge_between(a, b)
        .expect("the vertices are joined by an edge")
}

/// The operation that adds a plane of quads with its corner at `origin`, `length` along x, `width` along y, facing +z.
pub(crate) fn plane_op(origin: Vec3, length: f64, width: f64, faces: [u32; 2]) -> CageOp {
    CageOp::Plane(PlaneParameters {
        placement: Placement {
            frame: Frame::new(origin, Vec3::Z, Vec3::X).expect("a frame"),
            anchor: Anchor::Corner,
        },
        length,
        width,
        faces,
    })
}

/// A cage of a plane of quads.
pub(crate) fn sheet(length: f64, width: f64, faces: [u32; 2]) -> Cage {
    apply(&Cage::new(), plane_op(Vec3::ZERO, length, width, faces)).cage
}

/// The plane through `origin` with the normal `normal`.
pub(crate) fn plane_through(origin: Vec3, normal: Vec3) -> Plane {
    let hint = if normal.cross(Vec3::X).length() > 0.5 {
        Vec3::X
    } else {
        Vec3::Y
    };
    Plane::new(Frame::new(origin, normal, hint).expect("a frame"))
}

/// The tetrahedron with its faces outward: the vertices (0, 0, 0), (1, 0, 0), (0, 1, 0) and (0, 0, 1), numbered 1 to 4.
pub(crate) fn tetrahedron() -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let [o, x, y, z] = [Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z].map(|p| builder.add_vertex(p));
    builder.add_face(&[o, y, x]);
    builder.add_face(&[o, x, z]);
    builder.add_face(&[o, z, y]);
    builder.add_face(&[x, y, z]);
    let cage = builder.finish().cage;
    assert_eq!(cage.check(), Ok(()));
    cage
}

/// The cage with a vertex in the middle of an edge: the two faces of the edge get it as a corner between its ends, the
/// edge is replaced by its two halves, smooth. The vertex has two edges inside the surface.
pub(crate) fn insert_vertex_on_edge(cage: &Cage, edge: crate::CageEdgeId) -> (Cage, CageVertexId) {
    let [a, b] = cage.edge(edge).vertices();
    let mut builder = CageBuilder::new(cage);
    let middle = (cage.vertex(a).position() + cage.vertex(b).position()) * 0.5;
    let m = builder.add_vertex(middle);
    for (id, face) in cage.faces() {
        let corners = face.corners();
        for k in 0..corners.len() {
            let (from, to) = (corners[k], corners[(k + 1) % corners.len()]);
            if (from, to) == (a, b) || (from, to) == (b, a) {
                let mut with_middle = corners.to_vec();
                with_middle.insert(k + 1, m);
                builder.replace_face(id, &with_middle);
            }
        }
    }
    (builder.finish().cage, m)
}

/// The numbers of the vertices, edges and faces of a set of elements of a cage, to compare what two runs of an
/// operation created or selected: the handles of two runs differ, their numbers do not.
pub(crate) fn numbers_of(cage: &Cage, elements: &crate::Elements) -> [Vec<u32>; 3] {
    [
        elements.vertices.iter().map(|&v| cage.vertex(v).number()).collect(),
        elements.edges.iter().map(|&e| cage.edge(e).number()).collect(),
        elements.faces.iter().map(|&f| cage.face(f).number()).collect(),
    ]
}
