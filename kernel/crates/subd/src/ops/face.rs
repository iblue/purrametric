//! Face: one face through given vertices and new points.

use std::collections::BTreeSet;

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Element, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::Outcome;
use crate::sharpness::FACE_SIDES_MAX;
use crate::source::GeometrySource;

/// A corner of the face a Face tool creates: a vertex of the cage or a point that becomes one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FacePoint {
    /// A vertex of the cage.
    Vertex(CageVertexId),
    /// A point in model space; the tool adds a vertex there.
    Position(Vec3),
}

/// The parameters of the tool Face.
///
/// The face runs through the points in the order given: counter-clockwise seen from the side its normal points to. It is
/// appended to what it shares vertices with.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. The points that are positions are placed by the
/// caller, in the frame of the first element it names, and nothing is displaced; what lies beyond a bounding plane is
/// cut by the fold.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceParameters {
    /// The corners in order: 3 to [`FACE_SIDES_MAX`](crate::FACE_SIDES_MAX) points, no vertex twice.
    pub points: Vec<FacePoint>,
}

/// Runs the tool Face: adds one face through the points.
///
/// A point that is no vertex becomes one, numbered in the order of the points; the edges of the sides that the cage does
/// not have are new and smooth, and the edges it has keep their tags. The new face is left selected.
///
/// # Parameters
/// - `cage`: the cage the face is added to.
/// - `parameters`: the points of the face.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::CountOutOfRange`] with [`Parameter::Points`] for fewer than 3 or more than
/// [`FACE_SIDES_MAX`](crate::FACE_SIDES_MAX) points, [`CageError::UnknownElement`] for a vertex the cage does not hold,
/// [`CageError::RepeatedPoint`] for a vertex given twice, [`CageError::NotFinite`] for a position that is not finite,
/// [`CageError::NotManifold`] if a side of the face is an edge that already has two faces or the face would touch a
/// vertex that is inside the surface without sharing an edge with the faces around it, [`CageError::Orientation`] if
/// it would run through an edge in the direction of the face already beside it, and [`CageError::PositionOutsideModel`]
/// for a position outside the model space.
///
/// # Cost
/// O(points) with the builder's cost per element, plus the check of the result.
pub(crate) fn run(
    cage: &Cage,
    parameters: &FaceParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let points = &parameters.points;
    if !(3..=FACE_SIDES_MAX).contains(&points.len()) {
        return Err(CageError::CountOutOfRange(Parameter::Points));
    }
    let mut seen = BTreeSet::new();
    for point in points {
        match *point {
            FacePoint::Vertex(vertex) => {
                if cage.try_vertex(vertex).is_none() {
                    return Err(CageError::UnknownElement(Element::Vertex(vertex)));
                }
                if !seen.insert(vertex) {
                    return Err(CageError::RepeatedPoint(Element::Vertex(vertex)));
                }
            }
            FacePoint::Position(position) => {
                if !position.is_finite() {
                    return Err(CageError::NotFinite(Parameter::Points));
                }
            }
        }
    }
    let mut builder = CageBuilder::new(cage);
    let corners: Vec<CageVertexId> = points
        .iter()
        .map(|point| match *point {
            FacePoint::Vertex(vertex) => vertex,
            FacePoint::Position(position) => builder.add_vertex(position),
        })
        .collect();
    let face = builder.add_face(&corners);
    let selection = Elements {
        faces: vec![face],
        ..Elements::default()
    };
    Outcome::checked(builder.finish(), selection)
}

#[cfg(test)]
#[path = "face_tests.rs"]
mod tests;
