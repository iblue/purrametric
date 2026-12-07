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

/// The surface of a box of quads as pure topology: the lattice points that carry vertices and the faces over them, outward.
///
/// Invariants: `points` lists the lattice points (i, j, k) with 0 ≤ i ≤ `counts[0]`, 0 ≤ j ≤ `counts[1]`, 0 ≤ k ≤
/// `counts[2]` that lie on the surface, the lowest layer of the height first, within a layer row by row along the
/// width, within a row along the length; `faces` lists quads as indices into `points`, by side in the order bottom,
/// top, front (the side at the smallest width), back, left (the smallest length), right, within a side row by row;
/// every quad runs counter-clockwise seen from outside. Established by [`BoxSurface::new`].
///
/// # Cost
/// O(faces): 8 bytes per face index and 12 per point.
#[derive(Clone, Debug)]
pub(crate) struct BoxSurface {
    pub(crate) points: Vec<[usize; 3]>,
    pub(crate) faces: Vec<[usize; 4]>,
}

impl BoxSurface {
    /// The surface of a box of `counts[0]` × `counts[1]` × `counts[2]` quads.
    ///
    /// # Preconditions
    /// Every count is at least 1.
    pub(crate) fn new(counts: [usize; 3]) -> BoxSurface {
        let [nx, ny, nz] = counts;
        assert!(
            nx >= 1 && ny >= 1 && nz >= 1,
            "a box has at least one face along every direction"
        );
        let mut slot = vec![usize::MAX; (nx + 1) * (ny + 1) * (nz + 1)];
        let mut points = Vec::new();
        for k in 0..=nz {
            for j in 0..=ny {
                for i in 0..=nx {
                    let on_surface = i == 0 || i == nx || j == 0 || j == ny || k == 0 || k == nz;
                    if on_surface {
                        slot[(k * (ny + 1) + j) * (nx + 1) + i] = points.len();
                        points.push([i, j, k]);
                    }
                }
            }
        }
        let at = |i: usize, j: usize, k: usize| slot[(k * (ny + 1) + j) * (nx + 1) + i];
        let mut faces = Vec::new();
        // Bottom (normal −z) and top (+z): the grid of the length and the width.
        for j in 0..ny {
            for i in 0..nx {
                faces.push([(i, j), (i, j + 1), (i + 1, j + 1), (i + 1, j)].map(|(a, b)| at(a, b, 0)));
            }
        }
        for j in 0..ny {
            for i in 0..nx {
                faces.push([(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)].map(|(a, b)| at(a, b, nz)));
            }
        }
        // Front (−y) and back (+y): the grid of the length and the height.
        for k in 0..nz {
            for i in 0..nx {
                faces.push([(i, k), (i + 1, k), (i + 1, k + 1), (i, k + 1)].map(|(a, c)| at(a, 0, c)));
            }
        }
        for k in 0..nz {
            for i in 0..nx {
                faces.push([(i, k), (i, k + 1), (i + 1, k + 1), (i + 1, k)].map(|(a, c)| at(a, ny, c)));
            }
        }
        // Left (−x) and right (+x): the grid of the width and the height.
        for k in 0..nz {
            for j in 0..ny {
                faces.push([(j, k), (j, k + 1), (j + 1, k + 1), (j + 1, k)].map(|(b, c)| at(0, b, c)));
            }
        }
        for k in 0..nz {
            for j in 0..ny {
                faces.push([(j, k), (j + 1, k), (j + 1, k + 1), (j, k + 1)].map(|(b, c)| at(nx, b, c)));
            }
        }
        BoxSurface { points, faces }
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
    let surface = BoxSurface::new(counts);

    let mut builder = CageBuilder::new(cage);
    let ids: Vec<CageVertexId> = surface
        .points
        .iter()
        .map(|&[i, j, k]| {
            let local = Vec3::new(
                length * (i as f64 / counts[0] as f64),
                width * (j as f64 / counts[1] as f64),
                height * (k as f64 / counts[2] as f64),
            );
            builder.add_vertex(placement.point(length, width, local))
        })
        .collect();
    let mut selection = Elements::default();
    for quad in &surface.faces {
        let mut corners = quad.map(|point| ids[point]);
        if placement.reverses_faces() {
            corners.reverse();
        }
        selection.faces.push(builder.add_face(&corners));
    }
    let built = builder.finish();
    Ok(Outcome {
        cage: built.cage,
        created: built.created,
        selection,
        deviation: None,
    })
}
