//! Box: a closed box of quads.

use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::{Cage, Elements};
use crate::error::{CageError, Parameter};
use crate::ids::CageVertexId;
use crate::ops::{Outcome, Placement, count, size};
use crate::source::GeometrySource;

/// The parameters of the tool Box.
///
/// The box stands on the base rectangle of its placement, `length` along the x axis of the frame and `width` along y,
/// and rises `height` along its z axis. Every side is a grid of quads, `faces` of them along each direction of the box;
/// the sides share the vertices on their common edges, so the cage has no vertex inside.
///
/// # Under symmetry
///
/// Carried ([`SymmetryClass::Carried`](crate::SymmetryClass::Carried)): it runs on the expanded cage with its elements
/// and geometry carried into the frame of the first element it names. It names no element and adds a component of its
/// own, which touches no symmetric component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxParameters {
    /// The frame and where its origin lies in the base rectangle.
    pub placement: Placement,
    /// The extent along the x axis of the frame, in millimetres; above the linear resolution.
    pub length: f64,
    /// The extent along the y axis, in millimetres; above the linear resolution.
    pub width: f64,
    /// The extent along the z axis, in millimetres; above the linear resolution.
    pub height: f64,
    /// The number of faces along the length, the width and the height, each 1 to
    /// [`FACES_PER_DIRECTION_MAX`](crate::FACES_PER_DIRECTION_MAX).
    pub faces: [u32; 3],
}

/// The lattice points of the box: the grid of its vertices, of which only those on its surface exist.
struct Lattice {
    counts: [usize; 3],
    vertices: Vec<Option<CageVertexId>>,
}

impl Lattice {
    /// The vertex at the lattice point (i, j, k).
    fn at(&self, i: usize, j: usize, k: usize) -> CageVertexId {
        let [nx, ny, _] = self.counts;
        self.vertices[(k * (ny + 1) + j) * (nx + 1) + i].expect("the face of a box lies on its surface")
    }
}

/// Runs the tool Box: adds a closed box of quads to the cage as a component of its own.
///
/// The vertices are numbered by lattice point, the lowest layer of the height first, within a layer row by row along
/// the width, within a row along the length; the faces by side in the order bottom, top, front (the side at the
/// smallest width), back, left (the smallest length), right, within a side row by row. The faces face outward.
///
/// # Parameters
/// - `cage`: the cage the box is added to.
/// - `parameters`: the size, counts and placement of the box.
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
    parameters: &BoxParameters,
    _context: &dyn GeometrySource,
) -> Result<Outcome, CageError> {
    let BoxParameters {
        placement,
        length,
        width,
        height,
        faces,
    } = *parameters;
    let (length, width, height) = (
        size(length, Parameter::Length)?,
        size(width, Parameter::Width)?,
        size(height, Parameter::Height)?,
    );
    let counts = [
        count(faces[0], Parameter::LengthFaces)?,
        count(faces[1], Parameter::WidthFaces)?,
        count(faces[2], Parameter::HeightFaces)?,
    ];
    let [nx, ny, nz] = counts;

    let mut builder = CageBuilder::new(cage);
    let mut lattice = Lattice {
        counts,
        vertices: vec![None; (nx + 1) * (ny + 1) * (nz + 1)],
    };
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                let on_surface = i == 0 || i == nx || j == 0 || j == ny || k == 0 || k == nz;
                if !on_surface {
                    continue;
                }
                let local = Vec3::new(
                    length * (i as f64 / nx as f64),
                    width * (j as f64 / ny as f64),
                    height * (k as f64 / nz as f64),
                );
                lattice.vertices[(k * (ny + 1) + j) * (nx + 1) + i] =
                    Some(builder.add_vertex(placement.point(length, width, local)));
            }
        }
    }

    let add = |builder: &mut CageBuilder, corners: [CageVertexId; 4]| {
        let mut corners = corners;
        if placement.reverses_faces() {
            corners.reverse();
        }
        builder.add_face(&corners)
    };
    let mut selection = Elements::default();
    // Bottom (normal −z) and top (+z): the grid of the length and the width.
    for j in 0..ny {
        for i in 0..nx {
            let bottom = [(i, j), (i, j + 1), (i + 1, j + 1), (i + 1, j)].map(|(a, b)| lattice.at(a, b, 0));
            selection.faces.push(add(&mut builder, bottom));
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            let top = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)].map(|(a, b)| lattice.at(a, b, nz));
            selection.faces.push(add(&mut builder, top));
        }
    }
    // Front (−y) and back (+y): the grid of the length and the height.
    for k in 0..nz {
        for i in 0..nx {
            let front = [(i, k), (i + 1, k), (i + 1, k + 1), (i, k + 1)].map(|(a, c)| lattice.at(a, 0, c));
            selection.faces.push(add(&mut builder, front));
        }
    }
    for k in 0..nz {
        for i in 0..nx {
            let back = [(i, k), (i, k + 1), (i + 1, k + 1), (i + 1, k)].map(|(a, c)| lattice.at(a, ny, c));
            selection.faces.push(add(&mut builder, back));
        }
    }
    // Left (−x) and right (+x): the grid of the width and the height.
    for k in 0..nz {
        for j in 0..ny {
            let left = [(j, k), (j, k + 1), (j + 1, k + 1), (j + 1, k)].map(|(b, c)| lattice.at(0, b, c));
            selection.faces.push(add(&mut builder, left));
        }
    }
    for k in 0..nz {
        for j in 0..ny {
            let right = [(j, k), (j + 1, k), (j + 1, k + 1), (j, k + 1)].map(|(b, c)| lattice.at(nx, b, c));
            selection.faces.push(add(&mut builder, right));
        }
    }

    let built = builder.finish();
    Ok(Outcome {
        cage: built.cage,
        created: built.created,
        selection,
    })
}
