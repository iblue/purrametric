//! What the operations on the topology, the tags and the shape share: handles checked against the cage, distinct
//! elements in the order they were given, and the outcome of a built cage whose invariants are checked.

use std::cmp::Ordering;
use std::collections::BTreeSet;

use pm_geometry::Motion;
use pm_numerics::compare_exact;

use crate::builder::{Built, CageBuilder};
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, HalfEdgeIndex};
use crate::ops::Outcome;
use crate::topology::CageTopology;

/// The items without repeats, in the order of their first occurrence.
pub(crate) fn distinct<T: Ord + Copy>(items: &[T]) -> Vec<T> {
    let mut seen = BTreeSet::new();
    items.iter().copied().filter(|item| seen.insert(*item)).collect()
}

/// Asserts that the cage holds every vertex: a handle of an operation names an element of the cage it runs on.
///
/// # Preconditions
/// Every vertex belongs to the cage; otherwise a bug of the caller.
pub(crate) fn require_vertices(cage: &Cage, vertices: &[CageVertexId]) {
    for &vertex in vertices {
        assert!(
            cage.try_vertex(vertex).is_some(),
            "the operation names {vertex:?}, which the cage does not hold"
        );
    }
}

/// Asserts that the cage holds every edge, see [`require_vertices`].
pub(crate) fn require_edges(cage: &Cage, edges: &[CageEdgeId]) {
    for &edge in edges {
        assert!(
            cage.try_edge(edge).is_some(),
            "the operation names {edge:?}, which the cage does not hold"
        );
    }
}

/// Asserts that the cage holds every face, see [`require_vertices`].
pub(crate) fn require_faces(cage: &Cage, faces: &[CageFaceId]) {
    for &face in faces {
        assert!(
            cage.try_face(face).is_some(),
            "the operation names {face:?}, which the cage does not hold"
        );
    }
}

/// Checks that the numbers of a motion are usable ([`Motion::is_usable`]).
///
/// # Errors
/// [`CageError::ValueOutOfRange`] with [`Parameter::Motion`] otherwise.
pub(crate) fn check_motion(motion: &Motion) -> Result<(), CageError> {
    match motion.is_usable() {
        true => Ok(()),
        false => Err(CageError::ValueOutOfRange(Parameter::Motion)),
    }
}

/// The outcome of an operation that changed nothing: the cage as it is, nothing created, nothing selected.
pub(crate) fn unchanged(cage: &Cage) -> Outcome {
    Outcome {
        cage: cage.clone(),
        created: Elements::default(),
        selection: Elements::default(),
        deviation: None,
    }
}

/// The outcome of an operation that changed the topology: the built cage after the check of all its invariants.
///
/// A violation of the manifold, orientation or shape invariants is what the user can cause by the operation, so it
/// is its failure ([`CageError::into_failure`]), not a bug.
///
/// # Parameters
/// - `built`: what the builder returned.
/// - `selection`: the elements the tool leaves selected; those the built cage no longer holds are dropped.
///
/// # Errors
/// [`CageError::NotManifold`] for a violation of manifoldness, orientation or the shape of an edge or a face that a
/// merge can cause; otherwise the violation itself ([`Cage::check`]).
pub(crate) fn checked(built: Built, selection: Elements) -> Result<Outcome, CageError> {
    built.cage.check().map_err(CageError::into_failure)?;
    let (created, selection) = (surviving(&built.cage, built.created), surviving(&built.cage, selection));
    Ok(Outcome {
        cage: built.cage,
        created,
        selection,
        deviation: None,
    })
}

/// The outcome of an operation that can leave vertices with two edges inside the surface (a merge, a dissolve, a
/// turned edge): the built cage is checked, then those vertices are removed ([`CageBuilder::remove_two_valent_vertices`]
/// (crate::CageBuilder::remove_two_valent_vertices)), and the cage is checked again.
///
/// The first check is of the cage the operation made. Only a valid cage is cleaned up: the removal of a vertex with two
/// edges is a rule of the surface, and on a cage that violates the invariants it could hide the violation.
///
/// # Errors
/// As [`checked`], for either cage.
pub(crate) fn tidied(built: Built, selection: Elements) -> Result<Outcome, CageError> {
    built.cage.check().map_err(CageError::into_failure)?;
    let mut builder = CageBuilder::new(&built.cage);
    if builder.remove_two_valent_vertices().is_empty() {
        return checked(built, selection);
    }
    checked(
        Built {
            cage: builder.finish().cage,
            created: built.created,
        },
        selection,
    )
}

/// The outcome of an operation that only moved vertices, changed tags or added elements that are valid by
/// construction: the cage after the check of its positions.
///
/// # Parameters
/// - `cage`: the cage the operation made.
/// - `created`: the elements it created.
/// - `selection`: the elements the tool leaves selected.
///
/// # Errors
/// [`CageError::PositionNotFinite`] or [`CageError::PositionOutsideModel`] for the first vertex that violates it.
pub(crate) fn moved(cage: Cage, created: Elements, selection: Elements) -> Result<Outcome, CageError> {
    cage.check_positions()?;
    let selection = surviving(&cage, selection);
    Ok(Outcome {
        cage,
        created,
        selection,
        deviation: None,
    })
}

/// The elements of the set that the cage still holds, in ascending order of their handles, each once: the form
/// [`Elements`] has when an operation returns it.
pub(crate) fn surviving(cage: &Cage, elements: Elements) -> Elements {
    let mut kept = Elements {
        vertices: elements
            .vertices
            .into_iter()
            .filter(|&v| cage.try_vertex(v).is_some())
            .collect(),
        edges: elements
            .edges
            .into_iter()
            .filter(|&e| cage.try_edge(e).is_some())
            .collect(),
        faces: elements
            .faces
            .into_iter()
            .filter(|&f| cage.try_face(f).is_some())
            .collect(),
    };
    kept.vertices.sort();
    kept.vertices.dedup();
    kept.edges.sort();
    kept.edges.dedup();
    kept.faces.sort();
    kept.faces.dedup();
    kept
}

/// The edge of `output` that lies where a side of a face of the input cage was: the side that starts at the same
/// corner of the same face.
///
/// An operation that gives a face other vertices without changing their order ([`CageBuilder::replace_face`]
/// (crate::CageBuilder::replace_face)) finds its edges again by this.
///
/// # Parameters
/// - `input`: the index of the cage the operation ran on.
/// - `half_edge`: the side, as a half-edge of `input`.
/// - `output`: the cage the operation returned.
///
/// # Returns
/// The edge between the vertices that now are the two ends of the side; empty if the face is gone, has other
/// corners, or its two ends are not joined by an edge.
///
/// # Cost
/// O(valence).
pub(crate) fn edge_of_side(input: &CageTopology, half_edge: HalfEdgeIndex, output: &Cage) -> Option<CageEdgeId> {
    let face = input.face(half_edge);
    let first = input.face_half_edges(face).next()?;
    let corner = half_edge.at() - first.at();
    let corners = output.try_face(input.face_id(face))?.corners();
    let (from, to) = (*corners.get(corner)?, corners[(corner + 1) % corners.len()]);
    let topology = output.try_topology().ok()?;
    let edge = topology.edge_joining(topology.vertex_index(from)?, topology.vertex_index(to)?)?;
    Some(topology.edge_id(edge))
}

/// A number checked against the range of a parameter that is given as a number and whose bounds are part of its
/// definition: the sign of a ratio, the strength of a step.
///
/// # Parameters
/// - `value`: the number.
/// - `lowest`: the smallest value allowed, and whether `lowest` itself is allowed.
/// - `highest`: the largest value allowed, which is allowed.
/// - `which`: the parameter, for the error.
///
/// # Errors
/// [`CageError::ValueOutOfRange`] with `which` for a number that is not finite or outside the range.
pub(crate) fn in_range(
    value: f64,
    (lowest, lowest_allowed): (f64, bool),
    highest: f64,
    which: Parameter,
) -> Result<f64, CageError> {
    if !value.is_finite() {
        return Err(CageError::ValueOutOfRange(which));
    }
    let above = match compare_exact(
        value,
        lowest,
        "the range of a parameter given as a number is part of its definition: its lower bound is exact",
    ) {
        Ordering::Greater => true,
        Ordering::Equal => lowest_allowed,
        Ordering::Less => false,
    };
    if above
        && compare_exact(
            value,
            highest,
            "the range of a parameter given as a number is part of its definition: its upper bound is exact",
        ) != Ordering::Greater
    {
        Ok(value)
    } else {
        Err(CageError::ValueOutOfRange(which))
    }
}
