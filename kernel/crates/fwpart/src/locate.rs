//! The objects of this kernel that the references of an old part name by a point: the face, the edge or the body
//! nearest to the point, within a reach relative to the size of the part. Nearest wins; two objects equally near
//! (within the linear resolution, e.g. the rim of a sheet lying on the edge of a solid) are told apart by what else the
//! reference says, and otherwise the reference is ambiguous.

use pm_face_algorithms::{FaceAlgorithmsEdgeRef, FaceAlgorithmsFaceRef};
use pm_features::State;
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, larger_exact};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, FaceId};

use crate::TranslationError;

/// The reach of a point of a reference, relative to the diagonal of the box of the part: an object farther from the
/// point is not the one named. The reach of the edge references of the earlier code base, whose points lie on their
/// edges to its accuracy; the faces of a fill, which differ between the kernels by the fairing, lie within it too.
pub(super) const AT_REACH: f64 = 1e-3;

/// The smallest diagonal the reach is taken of, in mm: in a part smaller than this the reach stays a micrometre, as in
/// the earlier code base.
pub(super) const REACH_FLOOR: f64 = 1.0;

/// The reach of the points of references in `state`: [`AT_REACH`] times the diagonal of the box of its bodies, at least
/// of [`REACH_FLOOR`].
///
/// # Cost
/// A box per face of the state.
pub(super) fn reach(state: &State) -> f64 {
    let world = state.world();
    let mut all = Box3::from_points([]);
    for &b in state.bodies() {
        for face in world.body(b).faces() {
            all = all.union(&face.space_box());
        }
    }
    let diagonal = if all.is_empty() { 0.0 } else { all.diagonal() };
    AT_REACH
        * larger_exact(
            diagonal,
            REACH_FLOOR,
            "a size against its floor; a tie gives the same reach",
        )
}

/// The candidates `hits` (distance and object), nearest first.
fn nearest_first<T>(hits: &mut [(f64, T)]) {
    hits.sort_by(|a, b| {
        compare_exact(
            a.0,
            b.0,
            "measured distances, ordered to take the nearest; equal ones are told apart afterwards",
        )
    });
}

/// Whether the second nearest of `hits` (sorted nearest first) lies as near to the point as the nearest, within the
/// linear resolution.
fn tied<T>(hits: &[(f64, T)]) -> bool {
    match hits {
        [first, second, ..] => match compare_with_tolerance(second.0, first.0, LINEAR_RESOLUTION) {
            Comparison::Within | Comparison::Less => true,
            Comparison::Greater => false,
        },
        _ => false,
    }
}

/// The face of `state` nearest to `at`, within the [`reach`].
///
/// # Errors
/// [`TranslationError::Unresolved`] if no face lies within the reach, or two lie equally near.
///
/// # Cost
/// A projection onto every face whose surface comes within the reach.
pub(super) fn face_at(state: &State, at: Vec3) -> Result<FaceId, TranslationError> {
    let reach = reach(state);
    let world = state.world();
    let mut hits: Vec<(f64, FaceId)> = Vec::new();
    for &b in state.bodies() {
        for face in world.body(b).faces() {
            if let Some(d) = face.distance_below(at, reach) {
                hits.push((d, face.id()));
            }
        }
    }
    nearest_first(&mut hits);
    if tied(&hits) {
        return Err(TranslationError::Unresolved(format!("two faces at {at:?}")));
    }
    hits.first()
        .map(|h| h.1)
        .ok_or_else(|| TranslationError::Unresolved(format!("no face within {reach} of {at:?}")))
}

/// The faces of `state` at the points `points` ([`face_at`]), each once, in the order of the points.
///
/// # Errors
/// Those of [`face_at`].
pub(super) fn faces_at(state: &State, points: &[Vec3]) -> Result<Vec<FaceId>, TranslationError> {
    let mut faces = Vec::new();
    for &p in points {
        let face = face_at(state, p)?;
        if !faces.contains(&face) {
            faces.push(face);
        }
    }
    Ok(faces)
}

/// The body of the face nearest to `at` ([`face_at`]).
///
/// # Errors
/// Those of [`face_at`].
pub(super) fn body_at(state: &State, at: Vec3) -> Result<BodyId, TranslationError> {
    let face = face_at(state, at)?;
    Ok(state.world().face(face).body().id())
}

/// The edge of `state` nearest to `at`, within the [`reach`], among those with `faces` faces: one for the rim of a
/// sheet, two where two faces meet. Where several lie equally near, the one all of whose faces are among `named` (the
/// faces the reference names, as far as they are known).
///
/// # Errors
/// [`TranslationError::Unresolved`] if no such edge lies within the reach, or several equally near are not told apart
/// by `named`.
///
/// # Cost
/// A projection onto the curve of every edge of the state.
pub(super) fn edge_at(state: &State, at: Vec3, faces: usize, named: &[FaceId]) -> Result<EdgeId, TranslationError> {
    let reach = reach(state);
    let world = state.world();
    let mut hits: Vec<(f64, EdgeId)> = Vec::new();
    for &b in state.bodies() {
        for edge in world.body(b).edges() {
            let mut own: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
            own.sort_unstable();
            own.dedup();
            if own.len() != faces {
                continue;
            }
            let (_, d) = edge.project(at);
            match compare_with_tolerance(d, reach, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => hits.push((d, edge.id())),
                Comparison::Greater => {}
            }
        }
    }
    nearest_first(&mut hits);
    if tied(&hits) {
        let nearest = hits[0].0;
        let told: Vec<EdgeId> = hits
            .iter()
            .filter(|h| match compare_with_tolerance(h.0, nearest, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            })
            .map(|h| h.1)
            .filter(|&e| world.edge(e).faces().all(|f| named.contains(&f.id())))
            .collect();
        return match told.as_slice() {
            [one] => Ok(*one),
            _ => Err(TranslationError::Unresolved(format!(
                "{} edges at {at:?}",
                told.len().max(2)
            ))),
        };
    }
    hits.first()
        .map(|h| h.1)
        .ok_or_else(|| TranslationError::Unresolved(format!("no edge of {faces} faces within {reach} of {at:?}")))
}
