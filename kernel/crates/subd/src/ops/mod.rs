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
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};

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
