//! Helpers of the tests of the tools that edit the topology: applying an operation, reading a cage by numbers, and the
//! checks every operation has to pass.

use pm_numerics::Vec3;

use crate::{Applied, Cage, CageEdgeId, CageError, CageFaceId, CageOp, CageVertexId, NoGeometry, Sharpness};

/// Applies an operation without geometry from other features.
pub(crate) fn apply(cage: &Cage, op: &CageOp) -> Result<Applied, CageError> {
    cage.apply(op, &NoGeometry)
}

/// The numbers of vertices, edges and faces.
pub(crate) fn counts(cage: &Cage) -> (usize, usize, usize) {
    (cage.vertex_count(), cage.edge_count(), cage.face_count())
}

/// Everything that identifies a cage: every element with its number, its position, tags and the numbers of what it
/// joins, in the order of the numbers. Two cages with the same fingerprint are the same cage.
pub(crate) fn fingerprint(cage: &Cage) -> String {
    let mut vertices: Vec<_> = cage
        .vertices()
        .map(|(_, v)| format!("v{} {:?} {} {}", v.number(), v.position(), v.is_corner(), v.is_frozen()))
        .collect();
    let mut edges: Vec<_> = cage
        .edges()
        .map(|(_, e)| {
            let ends = e.vertices().map(|v| cage.vertex(v).number());
            format!("e{} {:?} {:?}", e.number(), ends, e.sharpness())
        })
        .collect();
    let mut faces: Vec<_> = cage
        .faces()
        .map(|(_, f)| {
            let corners: Vec<_> = f.corners().iter().map(|&v| cage.vertex(v).number()).collect();
            format!("f{} {corners:?}", f.number())
        })
        .collect();
    vertices.sort();
    edges.sort();
    faces.sort();
    format!("{vertices:?}\n{edges:?}\n{faces:?}")
}

/// The vertex with this number.
pub(crate) fn vertex(cage: &Cage, number: u32) -> CageVertexId {
    cage.vertex_by_number(number).expect("a vertex with this number")
}

/// The face with this number.
pub(crate) fn face(cage: &Cage, number: u32) -> CageFaceId {
    cage.face_by_number(number).expect("a face with this number")
}

/// The numbers of the corners of the face with this number, in order.
pub(crate) fn corners(cage: &Cage, number: u32) -> Vec<u32> {
    cage.face(face(cage, number))
        .corners()
        .iter()
        .map(|&v| cage.vertex(v).number())
        .collect()
}

/// The edge between the vertices with these numbers, if the cage has one.
pub(crate) fn edge_between(cage: &Cage, a: u32, b: u32) -> Option<CageEdgeId> {
    let (a, b) = (vertex(cage, a), vertex(cage, b));
    cage.edges()
        .find(|(_, e)| e.vertices() == [a, b] || e.vertices() == [b, a])
        .map(|(id, _)| id)
}

/// The tag of the edge between the vertices with these numbers.
pub(crate) fn tag_between(cage: &Cage, a: u32, b: u32) -> Sharpness {
    cage.edge(edge_between(cage, a, b).expect("an edge")).sharpness()
}

/// The position of the vertex with this number.
pub(crate) fn position(cage: &Cage, number: u32) -> Vec3 {
    cage.vertex(vertex(cage, number)).position()
}

/// Asserts that `after` is a valid cage in which every vertex of `before` that is not listed in `moved` (by number)
/// still has its number and its position, so that numbers are never reused or shifted.
pub(crate) fn assert_untouched_kept(before: &Cage, after: &Cage, moved: &[u32]) {
    assert_eq!(after.check(), Ok(()));
    for (id, v) in before.vertices() {
        if moved.contains(&v.number()) {
            continue;
        }
        let kept = after.vertex(id);
        assert_eq!(
            (kept.number(), kept.position()),
            (v.number(), v.position()),
            "vertex {}",
            v.number()
        );
    }
}

/// The Euler characteristic of a cage: vertices minus edges plus faces.
pub(crate) fn euler(cage: &Cage) -> i64 {
    let (v, e, f) = counts(cage);
    v as i64 - e as i64 + f as i64
}
