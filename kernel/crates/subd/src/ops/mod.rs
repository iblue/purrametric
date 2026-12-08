//! The operations on a cage, one module per tool.
//!
//! Every tool is one variant of [`CageOp`](crate::CageOp) with a parameter type of its own, defined in its module, and
//! a function `run` in the same module that builds the new cage through a [`CageBuilder`](crate::CageBuilder). `run`
//! takes the cage, the parameters and the geometry source and returns the new cage with the elements it created and the
//! elements it leaves selected, or an error that names the elements or the parameter at fault; it never changes its
//! input. What every operation shares (frozen vertices, symmetry, the check of the result) is done by
//! [`Cage::apply`](crate::Cage::apply), not by the operations.
//!
//! Parameters are lengths in millimetres, ratios in 0 … 1, angles in radians and elements by their handles. A placement
//! of a primitive is a frame and an anchor.

use pm_geometry::Frame;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, PARAMETER_RESOLUTION, Vec3, classify, compare_with_tolerance};

use crate::builder::Built;
use crate::cage::{Cage, Element, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::{CageEdgeId, CageFaceId, CageVertexId, EdgeIndex, FaceIndex, VertexIndex};

pub(crate) mod cuboid;
pub(crate) mod plane;

// The operations on the topology, the tags and the shape.
pub(crate) mod circularize;
pub(crate) mod collapse;
pub(crate) mod crease;
pub(crate) mod delete;
pub(crate) mod detach;
pub(crate) mod dissolve;
pub(crate) mod duplicate;
pub(crate) mod flatten;
pub(crate) mod flip;
pub(crate) mod freeze;
pub(crate) mod mirror;
pub(crate) mod motion;
pub(crate) mod set_position;
pub(crate) mod sharpness;
pub(crate) mod slide;
pub(crate) mod smooth;
pub(crate) mod soft;
pub(crate) mod spin;
pub(crate) mod stitch;
pub(crate) mod straighten;
pub(crate) mod support;
pub(crate) mod transform;
pub(crate) mod unweld;
pub(crate) mod weld;
// The tools that edit the topology (Face, Extrude, Inset, Insert Loop, Offset Edges, Insert Point, Subdivide, Bevel,
// Bridge, Fill Hole) and what they share.
pub(crate) mod bevel;
pub(crate) mod bridge;
pub(crate) mod extrude;
pub(crate) mod face;
pub(crate) mod fill_hole;
pub(crate) mod insert_loop;
pub(crate) mod insert_point;
pub(crate) mod inset;
pub(crate) mod offset_edges;
pub(crate) mod region;
pub(crate) mod splits;
pub(crate) mod subdivide;

// The tools that need the surface of the cage (Interpolate, Pull, Thicken) and what they share.
pub(crate) mod interpolate;
pub(crate) mod limit;
pub(crate) mod pull;
pub(crate) mod thicken;
// The round primitives (Disc, Cylinder, Cone, Sphere, Quadball, Torus) and what they share.
pub(crate) mod centre;
pub(crate) mod cone;
pub(crate) mod cylinder;
pub(crate) mod disc;
pub(crate) mod disc_net;
pub(crate) mod embed;
pub(crate) mod quadball;
pub(crate) mod round;
pub(crate) mod sphere;
pub(crate) mod torus;

/// The most faces a primitive has along one of its directions.
///
/// A box of 256 faces in each direction has 6 · 256² ≈ 4 · 10⁵ faces, forty times the realistic large cage of 10⁴
/// faces: a bound that no designer reaches and that keeps a request from allocating without limit.
pub const FACES_PER_DIRECTION_MAX: u32 = 256;

/// What the function `run` of an operation returns: the new cage and what the tool reports of it.
#[derive(Clone, Debug)]
pub(crate) struct Outcome {
    /// The cage after the operation.
    pub cage: Cage,
    /// The elements the operation created.
    pub created: Elements,
    /// The elements the tool leaves selected, so that the next drag continues the tool.
    pub selection: Elements,
    /// The largest distance between the surface of the new cage and the geometry the operation put it on, in millimetres:
    /// filled by the operations that place the surface on geometry of another feature (Match), empty for every other.
    pub deviation: Option<f64>,
}

/// Where the base rectangle of a primitive lies relative to the origin of its frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Anchor {
    /// The origin of the frame is the centre of the base rectangle.
    Centre,
    /// The origin of the frame is the corner of the base rectangle with the smallest coordinates: the rectangle
    /// extends along the positive axes.
    Corner,
}

/// The place of a primitive: a frame, whose x and y axes span its base rectangle on the plane z = 0 of the frame and
/// whose z axis is the direction of its height, and where the origin of the frame lies in that rectangle.
///
/// Invariant: those of [`Frame`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placement {
    /// The frame.
    pub frame: Frame,
    /// Where the origin of the frame lies in the base rectangle.
    pub anchor: Anchor,
}

impl Placement {
    /// The point of the primitive at `local`, measured from the corner of its base rectangle with the smallest
    /// coordinates, in model space.
    ///
    /// # Parameters
    /// - `length`: the extent of the base rectangle along the x axis of the frame.
    /// - `width`: its extent along the y axis.
    /// - `local`: the point as offsets along the three axes of the frame from that corner.
    pub fn point(&self, length: f64, width: f64, local: Vec3) -> Vec3 {
        let corner = match self.anchor {
            Anchor::Centre => Vec3::new(-length / HALF_DIVISOR, -width / HALF_DIVISOR, 0.0),
            Anchor::Corner => Vec3::ZERO,
        };
        self.frame.global(corner + local)
    }

    /// True if the frame is left-handed: placing a primitive in it turns it inside out, so its faces are reversed to
    /// keep them facing outward.
    pub fn reverses_faces(&self) -> bool {
        self.frame.is_mirrored()
    }
}

/// The divisor that halves a length: the centre of a rectangle lies half its length from its corner.
const HALF_DIVISOR: f64 = 2.0;

/// A length of a primitive, checked.
///
/// # Errors
/// [`CageError::SizeNotPositive`] with `which` if the length is not finite or does not exceed the linear resolution.
pub(crate) fn size(value: f64, which: Parameter) -> Result<f64, CageError> {
    if value.is_finite() && classify(value, LINEAR_RESOLUTION) == Comparison::Greater {
        Ok(value)
    } else {
        Err(CageError::SizeNotPositive(which))
    }
}

/// A number of faces along a direction, checked.
///
/// # Errors
/// [`CageError::CountOutOfRange`] with `which` if the count is 0 or above [`FACES_PER_DIRECTION_MAX`].
pub(crate) fn count(value: u32, which: Parameter) -> Result<usize, CageError> {
    if (1..=FACES_PER_DIRECTION_MAX).contains(&value) {
        Ok(value as usize)
    } else {
        Err(CageError::CountOutOfRange(which))
    }
}

impl Outcome {
    /// The outcome of an operation whose builder produced `built`, after the invariants of the cage are checked.
    ///
    /// What the user can cause by choosing elements, positions or numbers is found here and returned as an error that
    /// names the element: an edge with a third face, a face that runs against its neighbour, a vertex whose faces are
    /// no longer one fan, a face with too many corners, a valence that is too high, a position that is not finite or
    /// lies outside the model space. The input cage is untouched in every case.
    ///
    /// # Parameters
    /// - `built`: the cage the operation built and the elements it created.
    /// - `selection`: the elements the tool leaves selected.
    ///
    /// # Errors
    /// [`CageError::NotManifold`] for an edge with a third face, a vertex that is no fan or an edge without a face,
    /// [`CageError::Orientation`] for two faces that run through an edge in the same direction, and the other
    /// violations of [`Cage::check`] under their own names.
    pub(crate) fn checked(built: Built, selection: Elements) -> Result<Outcome, CageError> {
        built.cage.check().map_err(CageError::into_failure)?;
        Ok(Outcome {
            cage: built.cage,
            created: built.created,
            selection: tidy(selection),
            deviation: None,
        })
    }
}

/// The elements in ascending order of their handles, each once.
pub(crate) fn tidy(mut elements: Elements) -> Elements {
    elements.vertices.sort_unstable();
    elements.vertices.dedup();
    elements.edges.sort_unstable();
    elements.edges.dedup();
    elements.faces.sort_unstable();
    elements.faces.dedup();
    elements
}

/// The dense index of a vertex of the cage.
///
/// # Errors
/// [`CageError::UnknownElement`] if the cage does not hold the vertex.
pub(crate) fn vertex_index(cage: &Cage, vertex: CageVertexId) -> Result<VertexIndex, CageError> {
    cage.topology()
        .vertex_index(vertex)
        .ok_or(CageError::UnknownElement(Element::Vertex(vertex)))
}

/// The dense index of an edge of the cage.
///
/// # Errors
/// [`CageError::UnknownElement`] if the cage does not hold the edge.
pub(crate) fn edge_index(cage: &Cage, edge: CageEdgeId) -> Result<EdgeIndex, CageError> {
    cage.topology()
        .edge_index(edge)
        .ok_or(CageError::UnknownElement(Element::Edge(edge)))
}

/// The dense index of a face of the cage.
///
/// # Errors
/// [`CageError::UnknownElement`] if the cage does not hold the face.
pub(crate) fn face_index(cage: &Cage, face: CageFaceId) -> Result<FaceIndex, CageError> {
    cage.topology()
        .face_index(face)
        .ok_or(CageError::UnknownElement(Element::Face(face)))
}

/// The dense indices of faces of the cage, in ascending order and without repeats.
///
/// # Errors
/// [`CageError::EmptySelection`] for no face, [`CageError::UnknownElement`] for a face the cage does not hold.
pub(crate) fn face_set(cage: &Cage, faces: &[CageFaceId]) -> Result<Vec<FaceIndex>, CageError> {
    let mut set = faces
        .iter()
        .map(|&face| face_index(cage, face))
        .collect::<Result<Vec<_>, _>>()?;
    set.sort_unstable();
    set.dedup();
    if set.is_empty() {
        return Err(CageError::EmptySelection);
    }
    Ok(set)
}

/// A distance that may have either sign, checked.
///
/// # Errors
/// [`CageError::NotFinite`] with `which` if the value is not finite.
pub(crate) fn finite(value: f64, which: Parameter) -> Result<f64, CageError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(CageError::NotFinite(which))
    }
}

/// A ratio strictly between 0 and 1, checked: the value is finite and further from both ends than the resolution of
/// a parameter.
///
/// # Errors
/// [`CageError::NotFinite`] for a value that is not finite, [`CageError::RatioOutOfRange`] with `which` otherwise.
pub(crate) fn open_ratio(value: f64, which: Parameter) -> Result<f64, CageError> {
    finite(value, which)?;
    let above = compare_with_tolerance(value, 0.0, PARAMETER_RESOLUTION) == Comparison::Greater;
    let below = compare_with_tolerance(value, 1.0, PARAMETER_RESOLUTION) == Comparison::Less;
    if above && below {
        Ok(value)
    } else {
        Err(CageError::RatioOutOfRange(which))
    }
}

/// A direction as a unit vector, checked.
///
/// # Errors
/// [`CageError::NotFinite`] with `which` for a component that is not finite, [`CageError::ZeroDirection`] for the zero
/// vector.
pub(crate) fn direction(value: Vec3, which: Parameter) -> Result<Vec3, CageError> {
    if !value.is_finite() {
        return Err(CageError::NotFinite(which));
    }
    value.normalized().ok_or(CageError::ZeroDirection)
}

// Slice.
pub(crate) mod slice;

// The tools that take Curves and Surfaces of other features, and what they share.
pub(crate) mod extrude_curves;
pub(crate) mod from_faces;
pub(crate) mod lattice;
pub(crate) mod loft;
pub(crate) mod match_chain;
pub(crate) mod pipe;
pub(crate) mod revolve;
pub(crate) mod sweep;
