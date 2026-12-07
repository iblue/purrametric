//! Inset: a ring of faces inside the selected faces.

use std::collections::BTreeMap;

use pm_numerics::{ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, classify, smaller_exact};

use crate::cage::Cage;
use crate::error::{CageError, Parameter};
use crate::ids::{CageFaceId, VertexIndex};
use crate::measure::has_area_along;
use crate::ops::region::{self, Grouping, Shell};
use crate::ops::{Outcome, face_set, size};
use crate::source::GeometrySource;

/// How far an inset goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InsetAmount {
    /// A distance in millimetres, measured in the face from each side of the boundary of the region, perpendicular to
    /// the side. Positive.
    Distance(f64),
    /// A multiple of the distance at which the first side of the boundary of the region shrinks to nothing (so 1 is the
    /// largest inset there is, at which the tool refuses). Positive.
    Ratio(f64),
}

/// The parameters of the tool Inset.
///
/// The vertices on the boundary of every region of the faces (see [`Grouping`]) are copied into the faces, so that every
/// side of the boundary has moved by the distance perpendicular to itself in its face (at a corner the vertex moves to
/// where the two moved sides meet); the faces of the region move onto the copies and a ring of quads joins old and new.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. What it builds or moves follows from the faces
/// and edges it works on and from distances measured in them, so it is the same on every image and no image can enter
/// the domain.
#[derive(Clone, Debug, PartialEq)]
pub struct InsetParameters {
    /// The faces to inset: at least one, and every region must have a boundary (not a whole closed component).
    pub faces: Vec<CageFaceId>,
    /// Whether faces that share an edge are inset as one region or each face alone.
    pub grouping: Grouping,
    /// How far to inset.
    pub amount: InsetAmount,
}

/// Runs the tool Inset.
///
/// The faces keep their handles and numbers and are left selected; the copies of the vertices on the boundary are new, and
/// the ring of quads is new. The images of the sides carry the tags of the sides, the edges across the ring are smooth.
/// A frozen vertex on the boundary of a region stays and its copy moves.
///
/// # Parameters
/// - `cage`: the cage.
/// - `parameters`: the faces, their grouping and the amount.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::EmptySelection`] for no face, [`CageError::UnknownElement`] for a face the cage does not hold,
/// [`CageError::SizeNotPositive`] with [`Parameter::Distance`] or [`Parameter::Ratio`] for an amount that is not a
/// positive finite number, [`CageError::NoBoundary`] for a region that is a whole closed component,
/// [`CageError::FaceWithoutNormal`] for a face of a region without area, [`CageError::InsetTooLarge`] naming a face if
/// the boundary turns back on itself at a vertex, or if a side of the boundary would shrink to nothing or turn round or a
/// face of a region would turn over, [`CageError::RatioOutOfRange`] with [`Parameter::Ratio`] for a ratio of a region none
/// of whose sides shrinks, [`CageError::NotManifold`] for a region whose boundary touches itself at a vertex, and the
/// violations of [`Cage::check`] a result can have.
///
/// # Cost
/// O(faces of the regions · valence) and the check of the result.
pub(crate) fn run(
    cage: &Cage,
    parameters: &InsetParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let amount = match parameters.amount {
        InsetAmount::Distance(distance) => InsetAmount::Distance(size(distance, Parameter::Distance)?),
        InsetAmount::Ratio(ratio) => InsetAmount::Ratio(size(ratio, Parameter::Ratio)?),
    };
    let faces = face_set(cage, &parameters.faces)?;
    let topology = cage.topology();
    let shells = region::shells(topology, &faces, parameters.grouping)?;
    let mut offsets: Vec<BTreeMap<VertexIndex, Vec3>> = Vec::with_capacity(shells.len());
    let mut distances = Vec::with_capacity(shells.len());
    for shell in &shells {
        if shell.boundary.is_empty() {
            return Err(CageError::NoBoundary);
        }
        let unit = unit_offsets(cage, shell)?;
        let distance = match amount {
            InsetAmount::Distance(distance) => distance,
            InsetAmount::Ratio(ratio) => ratio * collapse_distance(cage, shell, &unit)?,
        };
        check_not_turned_over(cage, shell, &unit, distance)?;
        offsets.push(unit);
        distances.push(distance);
    }
    let mut displacement = |k: usize, vertex: VertexIndex| -> Result<Vec3, CageError> {
        Ok(offsets[k].get(&vertex).map_or(Vec3::ZERO, |&unit| unit * distances[k]))
    };
    let (built, moved) = region::raise(cage, &shells, &mut displacement)?;
    Outcome::checked(built, moved)
}

/// The displacement of every vertex on the boundary of a region for an inset by 1: the vector to the point where the sides
/// of the boundary at the vertex, each moved by 1 perpendicular to itself in its face, meet. With m₁ and m₂ the unit
/// directions into the faces perpendicular to the two sides, it is (m₁ + m₂) / (1 + m₁ · m₂).
///
/// # Errors
/// [`CageError::FaceWithoutNormal`] for a face beside the boundary without area, [`CageError::InsetTooLarge`] where
/// the boundary turns back on itself (m₁ · m₂ = −1: no point where the moved sides meet).
fn unit_offsets(cage: &Cage, shell: &Shell) -> Result<BTreeMap<VertexIndex, Vec3>, CageError> {
    let topology = cage.topology();
    let mut offsets = BTreeMap::new();
    for vertex in shell.rim() {
        let (arriving, leaving) = (
            shell
                .arriving(vertex)
                .expect("a vertex on the boundary has a boundary half-edge arriving"),
            shell
                .leaving(vertex)
                .expect("a vertex on the boundary has a boundary half-edge leaving"),
        );
        let inward = |h| {
            cage.inward_direction(h)
                .ok_or(CageError::FaceWithoutNormal(topology.face_id(topology.face(h))))
        };
        let (before, after) = (inward(arriving)?, inward(leaving)?);
        let denominator = 1.0 + before.dot(after);
        match classify(denominator, ANGULAR_RESOLUTION) {
            Comparison::Greater => {
                offsets.insert(vertex, (before + after) * (1.0 / denominator));
            }
            Comparison::Within | Comparison::Less => {
                return Err(CageError::InsetTooLarge(topology.face_id(topology.face(leaving))));
            }
        }
    }
    Ok(offsets)
}

/// The distance at which the first side of the boundary of a region shrinks to nothing: for every side the length
/// changes linearly with the distance, by the change of the offsets of its two ends along the side.
///
/// # Errors
/// [`CageError::RatioOutOfRange`] if no side shrinks.
fn collapse_distance(cage: &Cage, shell: &Shell, unit: &BTreeMap<VertexIndex, Vec3>) -> Result<f64, CageError> {
    let topology = cage.topology();
    let mut first: Option<f64> = None;
    for &h in &shell.boundary {
        let (a, b) = (topology.origin(h), topology.target(h));
        let side = cage.position_at(b) - cage.position_at(a);
        let length = side.length();
        if classify(length, LINEAR_RESOLUTION) != Comparison::Greater {
            continue;
        }
        // Change of the length of the side per unit of distance: negative where the side shrinks.
        let rate = (unit[&b] - unit[&a]).dot(side * (1.0 / length));
        if classify(rate, ANGULAR_RESOLUTION) == Comparison::Less {
            let at = length / -rate;
            first = Some(first.map_or(at, |other| {
                smaller_exact(
                    at,
                    other,
                    "both are distances computed by the same formula; the smaller is the first event",
                )
            }));
        }
    }
    first.ok_or(CageError::RatioOutOfRange(Parameter::Ratio))
}

/// Checks that an inset by `distance` turns nothing over: no side of the boundary shrinks to nothing or runs the other
/// way, and no face of the region has its area turned against its normal.
///
/// # Errors
/// [`CageError::InsetTooLarge`] naming the face, [`CageError::FaceWithoutNormal`].
fn check_not_turned_over(
    cage: &Cage,
    shell: &Shell,
    unit: &BTreeMap<VertexIndex, Vec3>,
    distance: f64,
) -> Result<(), CageError> {
    let topology = cage.topology();
    let moved =
        |vertex: VertexIndex| cage.position_at(vertex) + unit.get(&vertex).map_or(Vec3::ZERO, |&u| u * distance);
    for &h in &shell.boundary {
        let (a, b) = (topology.origin(h), topology.target(h));
        let side = cage.position_at(b) - cage.position_at(a);
        let length = side.length();
        if classify(length, LINEAR_RESOLUTION) != Comparison::Greater {
            continue;
        }
        let along = (moved(b) - moved(a)).dot(side * (1.0 / length));
        if classify(along, LINEAR_RESOLUTION) != Comparison::Greater {
            return Err(CageError::InsetTooLarge(topology.face_id(topology.face(h))));
        }
    }
    for &face in &shell.faces {
        let normal = cage
            .face_normal(face)
            .ok_or(CageError::FaceWithoutNormal(topology.face_id(face)))?;
        let corners: Vec<Vec3> = topology.face_vertices(face).map(moved).collect();
        if !has_area_along(&corners, normal) {
            return Err(CageError::InsetTooLarge(topology.face_id(face)));
        }
    }
    Ok(())
}

#[cfg(test)]
#[path = "inset_tests.rs"]
mod tests;
