//! The objects of this kernel that the references of an old part name by a point: the face, the edge or the body at
//! the point. Nearest wins; two objects equally near (within the linear resolution, e.g. the rim of a sheet lying on
//! the edge of a solid, two sheets lying on each other) are told apart by what else the reference says, and otherwise
//! the reference is ambiguous.
//!
//! | The old object | Its points | The object of this kernel |
//! |---|---|---|
//! | a face | a point strictly inside each of its pieces, the farthest from their edges | per point the nearest face that lies at it ([`named_faces_at`]): within the [`reach`], or, where the point lies over the interior of the face, within the reach and [`PARTING`] times the depth of the foot in the face; of faces equally near, those the features made that the faces of its name became (the old feature of the name, and an extrusion whose cap the earlier code base named after the curved face it ends at) |
//! | an edge | the middle of the edge, and the points of the faces it names | of the edges with as many faces as the reference names, within the reach of the middle or, where every named face is found at its points, between those faces, the nearest ([`edge_at`]) |
//! | a body | a point of a face of it | the body of the face at the point ([`body_at`]) |
//!
//! A face whose surface this kernel computes by another method than the earlier one (a fill, a loft, a rebuilt
//! face) shares the edges of the old face and parts from it towards its interior, most at the point the locator gives,
//! the one farthest from the edges; the faces beside it pass the point only beyond their own edges. So a face is at the
//! point when it passes it nearer than a share of the depth of the point in the face, which no face beside it does.

use std::cmp::Ordering;

use pm_face_algorithms::{FaceAlgorithmsEdgeRef, FaceAlgorithmsFaceRef};
use pm_features::State;
use pm_naming::Name;
use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, Vec3, compare_exact, compare_with_tolerance, larger_exact, smaller_exact,
};
use pm_oriented_geometry::prelude::*;
use pm_topology::{BodyId, EdgeId, FaceId, FaceRef};

use crate::TranslationError;

/// The reach of a point of a reference, relative to the diagonal of the box of the part: an object farther from the
/// point (and, for a face, not over its interior, [`PARTING`]) is not the one named. The reach of the edge references
/// of the earlier code base, whose points lie on their edges to its accuracy.
pub(super) const AT_REACH: f64 = 1e-3;

/// The smallest diagonal the reach is taken of, in mm: in a part smaller than this the reach stays a micrometre, as in
/// the earlier code base.
pub(super) const REACH_FLOOR: f64 = 1.0;

/// How far a face of this kernel may pass the located point of an old face beyond the [`reach`], as a share of the
/// depth of the point's foot in the face (its distance to the nearest edge of the face): the tangent of the angle by
/// which two surfaces built for one face by different methods, or after earlier features built otherwise, may part
/// from their common edges. Such faces part by well under a fifth of the depth; a face beside the point that is not the
/// old one passes it, where it passes it over its interior at all, at markedly more; any other face beside the point
/// passes it only beyond its edges, at the depth 0.
pub(super) const PARTING: f64 = 0.2;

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

/// Whether the distance `d` lies within `bound`, to the linear resolution.
fn within(d: f64, bound: f64) -> bool {
    match compare_with_tolerance(d, bound, LINEAR_RESOLUTION) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The distance from `at` to `face` if the face lies at the point: within `reach`, or within `reach` and [`PARTING`]
/// times the depth of the foot of the point in the face. The depth is at most the diagonal of the box of the face,
/// which also bounds it for a face without edges.
///
/// # Cost
/// A projection onto the surface where it comes within the reach and the parting over the whole face; beyond the
/// reach a classification of the foot and a projection per edge.
fn at_face(face: FaceRef<'_>, at: Vec3, reach: f64) -> Option<f64> {
    let size = face.space_box().diagonal();
    let d = face.distance_below(at, reach + PARTING * size)?;
    if within(d, reach) {
        return Some(d);
    }
    let depth = smaller_exact(
        face.depth_of_foot(at),
        size,
        "a depth against the size of its face, which bounds it; a tie gives the same bound",
    );
    within(d, reach + PARTING * depth).then_some(d)
}

/// The face of `state` nearest to `at` that lies at the point ([`named_faces_at`]), which must be one.
///
/// # Errors
/// Those of [`named_faces_at`], and [`TranslationError::Unresolved`] where several faces are named there.
///
/// # Cost
/// That of [`named_faces_at`].
pub(super) fn face_at(state: &State, at: Vec3, makers: &[Name]) -> Result<FaceId, TranslationError> {
    match named_faces_at(state, at, makers)?.as_slice() {
        [one] => Ok(*one),
        _ => Err(TranslationError::Unresolved(format!("two faces at {at:?}"))),
    }
}

/// The faces of `state` an old face name names at `at`: the nearest face that lies at the point (within the [`reach`],
/// or over its interior within the reach and [`PARTING`] times the depth of the point in it), or, where several lie
/// equally near (faces of bodies lying on each other), those whose names belong to one of the features `makers`
/// ([`Name::owning_feature`]): the features of the kernel that made faces the old name names. An old name names faces
/// of several bodies where the earlier code base gave a face the name of another it lay on (the cap where an extrusion
/// ends at a curved face), so several of them may be named there, in the order of their distances.
///
/// # Errors
/// [`TranslationError::Unresolved`] if no face lies at the point, or several lie equally near and none belongs to
/// `makers`.
///
/// # Cost
/// A projection onto every face whose surface comes within the reach and the parting over the whole face, and for
/// those beyond the reach a classification and a projection per edge.
pub(super) fn named_faces_at(state: &State, at: Vec3, makers: &[Name]) -> Result<Vec<FaceId>, TranslationError> {
    let world = state.world();
    let reach = reach(state);
    let mut hits: Vec<(f64, FaceId)> = state
        .bodies()
        .iter()
        .flat_map(|&b| world.body(b).faces())
        .filter_map(|face| at_face(face, at, reach).map(|d| (d, face.id())))
        .collect();
    nearest_first(&mut hits);
    if tied(&hits) {
        let nearest = hits[0].0;
        let told: Vec<FaceId> = hits
            .iter()
            .filter(|h| within(h.0, nearest))
            .map(|h| h.1)
            .filter(|&face| {
                world
                    .face(face)
                    .name()
                    .owning_feature()
                    .is_some_and(|owner| makers.contains(&owner))
            })
            .collect();
        return match told.as_slice() {
            [] => Err(TranslationError::Unresolved(format!("two faces at {at:?}"))),
            _ => Ok(told),
        };
    }
    hits.first()
        .map(|h| vec![h.1])
        .ok_or_else(|| TranslationError::Unresolved(format!("no face at {at:?}, within {reach} or over its interior")))
}

/// The face of the bodies `bodies` of `state` nearest to `at`, whatever its distance.
///
/// # Errors
/// [`TranslationError::Unresolved`] if the bodies have no face.
///
/// # Cost
/// A distance per face of the bodies ([`FaceAlgorithmsFaceRef::distance_below`]).
pub(super) fn nearest_face(state: &State, bodies: &[BodyId], at: Vec3) -> Result<FaceId, TranslationError> {
    let world = state.world();
    let mut best: Option<(f64, FaceId)> = None;
    for &body in bodies {
        for face in world.body(body).faces() {
            let Some(d) = face.distance_below(at, f64::INFINITY) else {
                continue;
            };
            let nearer = best.is_none_or(|(b, _)| {
                compare_exact(
                    d,
                    b,
                    "measured distances, the smaller of which is taken; a tie keeps the first",
                ) == Ordering::Less
            });
            if nearer {
                best = Some((d, face.id()));
            }
        }
    }
    best.map(|(_, face)| face)
        .ok_or_else(|| TranslationError::Unresolved(format!("no face of a sheet near {at:?}")))
}

/// The faces of `state` an old face name names at the points `points` of the old faces of that name, which the
/// features `makers` made ([`named_faces_at`]), each once, in the order of the points.
///
/// # Errors
/// Those of [`named_faces_at`].
pub(super) fn faces_at(state: &State, points: &[Vec3], makers: &[Name]) -> Result<Vec<FaceId>, TranslationError> {
    let mut faces = Vec::new();
    for &p in points {
        for face in named_faces_at(state, p, makers)? {
            if !faces.contains(&face) {
                faces.push(face);
            }
        }
    }
    Ok(faces)
}

/// The body of the face at `at` of an old face that the features `makers` made ([`face_at`]).
///
/// # Errors
/// Those of [`face_at`].
pub(super) fn body_at(state: &State, at: Vec3, makers: &[Name]) -> Result<BodyId, TranslationError> {
    let face = face_at(state, at, makers)?;
    Ok(state.world().face(face).body().id())
}

/// The edge of `state` an old edge reference names, by the middle `at` of the old edge and the faces of this kernel
/// its named faces are at, `named`: one list per face the reference names, `None` where the file does not locate it or
/// no face is at its points.
///
/// The candidates have as many faces as the reference names (one for the rim of a sheet, two where two faces meet)
/// and lie within the [`reach`] of `at` or, where every named face is found, between those faces (their faces one of
/// each list), however far: the earlier code base took the nearest of the edges between the faces of the names, and
/// where the two kernels place an edge otherwise its faces still tell it. The nearest candidate wins; of several
/// equally near, the one all of whose faces are among those found.
///
/// # Errors
/// [`TranslationError::Unresolved`] if no candidate is there, or several equally near are not told apart.
///
/// # Cost
/// A projection onto the curve of every edge of the state.
pub(super) fn edge_at(state: &State, at: Vec3, named: &[Option<Vec<FaceId>>]) -> Result<EdgeId, TranslationError> {
    let world = state.world();
    let found: Option<Vec<&Vec<FaceId>>> = named.iter().map(Option::as_ref).collect();
    let reach = reach(state);
    let mut hits: Vec<(f64, EdgeId)> = Vec::new();
    for &b in state.bodies() {
        for edge in world.body(b).edges() {
            let mut own: Vec<FaceId> = edge.faces().map(|f| f.id()).collect();
            own.sort_unstable();
            own.dedup();
            if own.len() != named.len() {
                continue;
            }
            let (_, d) = edge.project(at);
            if within(d, reach) || found.as_ref().is_some_and(|lists| one_of_each(&own, lists)) {
                hits.push((d, edge.id()));
            }
        }
    }
    nearest_first(&mut hits);
    if tied(&hits) {
        let nearest = hits[0].0;
        let among: Vec<FaceId> = named.iter().flatten().flatten().copied().collect();
        let told: Vec<EdgeId> = hits
            .iter()
            .filter(|h| within(h.0, nearest))
            .map(|h| h.1)
            .filter(|&e| world.edge(e).faces().all(|f| among.contains(&f.id())))
            .collect();
        return match told.as_slice() {
            [one] => Ok(*one),
            _ => Err(TranslationError::Unresolved(format!(
                "{} edges at {at:?}",
                told.len().max(2)
            ))),
        };
    }
    hits.first().map(|h| h.1).ok_or_else(|| {
        TranslationError::Unresolved(format!(
            "no edge of {} faces within {reach} of {at:?} or between the faces named",
            named.len()
        ))
    })
}

/// Whether the faces `own` (distinct, as many as `lists`) are one of each list of `lists`, in some order.
fn one_of_each(own: &[FaceId], lists: &[&Vec<FaceId>]) -> bool {
    match lists {
        [] => own.is_empty(),
        [first, rest @ ..] => own.iter().enumerate().any(|(i, face)| {
            first.contains(face) && {
                let mut others = own.to_vec();
                others.remove(i);
                one_of_each(&others, rest)
            }
        }),
    }
}

#[cfg(test)]
mod tests;
