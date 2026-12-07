//! Plane: an open rectangle of quads.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ops::{Outcome, Placement, count, size};
use crate::source::GeometrySource;

/// The parameters of the tool Plane.
///
/// The plane is the base rectangle of its placement, `length` along the x axis of the frame and `width` along y, as a
/// grid of quads with `faces` of them along each direction. Its faces face the direction of the z axis of the frame.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It names no element and adds a component of its
/// own, which touches no symmetric component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlaneParameters {
    /// The frame and where its origin lies in the rectangle.
    pub placement: Placement,
    /// The extent along the x axis of the frame, in millimetres; above the linear resolution.
    pub length: f64,
    /// The extent along the y axis, in millimetres; above the linear resolution.
    pub width: f64,
    /// The number of faces along the length and the width, each 1 to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub faces: [u32; 2],
}

/// Runs the tool Plane: adds an open rectangle of quads to the cage as a component of its own.
///
/// The vertices are numbered row by row along the width, within a row along the length; the faces likewise.
///
/// # Parameters
/// - `cage`: the cage the plane is added to.
/// - `parameters`: the size, counts and placement of the plane.
/// - `_context`: the geometry of other features, which the tool does not use.
///
/// # Errors
/// [`CageError::SizeNotPositive`] for a length that is not a finite number above the linear resolution,
/// [`CageError::CountOutOfRange`] for a count of faces that is 0 or above
/// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
///
/// # Cost
/// O(faces) with the builder's cost per element.
pub(crate) fn run(
    cage: &Cage,
    parameters: &PlaneParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let PlaneParameters {
        placement,
        length,
        width,
        faces,
    } = *parameters;
    let (length, width) = (size(length, Parameter::Length)?, size(width, Parameter::Width)?);
    let (nx, ny) = (
        count(faces[0], Parameter::LengthFaces)?,
        count(faces[1], Parameter::WidthFaces)?,
    );

    let mut builder = CageBuilder::new(cage);
    let mut vertices = Vec::with_capacity((nx + 1) * (ny + 1));
    for j in 0..=ny {
        for i in 0..=nx {
            let local = Vec3::new(length * (i as f64 / nx as f64), width * (j as f64 / ny as f64), 0.0);
            vertices.push(builder.add_vertex(placement.point(length, width, local)));
        }
    }
    let mut selection = Elements::default();
    for j in 0..ny {
        for i in 0..nx {
            let mut corners = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)].map(|(a, b)| vertices[b * (nx + 1) + a]);
            if placement.reverses_faces() {
                corners.reverse();
            }
            selection.faces.push(builder.add_face(&corners));
        }
    }
    let built = builder.finish();
    Ok(Outcome {
        cage: built.cage,
        created: built.created,
        selection,
        deviation: None,
    })
}
