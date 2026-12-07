//! Cages for the tests: grids with chosen heights, boxes, and the tags of their edges.

use pm_geometry::Frame;
use pm_numerics::Vec3;

use crate::builder::CageBuilder;
use crate::cage::Cage;
use crate::ids::{CageEdgeId, CageVertexId};
use crate::ops::cuboid::BoxParameters;
use crate::ops::{Anchor, Placement};
use crate::sharpness::Sharpness;
use crate::{CageOp, NoGeometry};

/// A grid of nx × ny quads in the plane z = height(i, j) over the points (i, j), the faces facing +z. Its vertex at the
/// grid point (i, j) has the number j · (nx + 1) + i + 1.
pub(crate) fn grid(nx: usize, ny: usize, height: impl Fn(usize, usize) -> f64) -> Cage {
    grid_with(nx, ny, |i, j| Vec3::new(i as f64, j as f64, height(i, j)))
}

/// A grid of nx × ny quads whose vertex at the grid point (i, j) lies at `position(i, j)`, numbered as in [`grid`].
pub(crate) fn grid_with(nx: usize, ny: usize, position: impl Fn(usize, usize) -> Vec3) -> Cage {
    let mut builder = CageBuilder::new(&Cage::new());
    let mut ids = Vec::new();
    for j in 0..=ny {
        for i in 0..=nx {
            ids.push(builder.add_vertex(position(i, j)));
        }
    }
    for j in 0..ny {
        for i in 0..nx {
            let at = |a: usize, b: usize| ids[b * (nx + 1) + a];
            builder.add_face(&[at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)]);
        }
    }
    builder.finish().cage
}

/// The vertex of a grid built by [`grid`] at the grid point (i, j).
pub(crate) fn grid_vertex(cage: &Cage, nx: usize, i: usize, j: usize) -> CageVertexId {
    cage.vertex_by_number((j * (nx + 1) + i + 1) as u32)
        .expect("the grid point is a vertex")
}

/// The edge between two grid points of a grid built by [`grid`].
pub(crate) fn grid_edge(cage: &Cage, nx: usize, a: (usize, usize), b: (usize, usize)) -> CageEdgeId {
    let (a, b) = (grid_vertex(cage, nx, a.0, a.1), grid_vertex(cage, nx, b.0, b.1));
    CageBuilder::new(cage)
        .edge_between(a, b)
        .expect("the grid points are joined by an edge")
}

/// An edge of a grid by the grid points at its ends.
pub(crate) type GridEdge = ((usize, usize), (usize, usize));

/// The cage with the edges between the given grid points tagged.
pub(crate) fn tagged(cage: &Cage, nx: usize, edges: &[GridEdge], sharpness: Sharpness) -> Cage {
    let ids: Vec<CageEdgeId> = edges.iter().map(|&(a, b)| grid_edge(cage, nx, a, b)).collect();
    let mut builder = CageBuilder::new(cage);
    for id in ids {
        builder.set_sharpness(id, sharpness);
    }
    builder.finish().cage
}

/// The parameters of a box in the world frame standing on its corner.
pub(crate) fn box_parameters(size: [f64; 3], faces: [u32; 3]) -> BoxParameters {
    BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Corner,
        },
        length: size[0],
        width: size[1],
        height: size[2],
        faces,
    }
}

/// The cube of side 2 centred on the origin, as the tool Box makes it.
pub(crate) fn cube() -> Cage {
    let parameters = BoxParameters {
        placement: Placement {
            frame: Frame::WORLD,
            anchor: Anchor::Centre,
        },
        length: 2.0,
        width: 2.0,
        // The tool puts the height above the base rectangle, so the cube is lowered by its half height below.
        height: 2.0,
        faces: [1, 1, 1],
    };
    let cage = Cage::new()
        .apply(&CageOp::Box(parameters), &NoGeometry)
        .expect("the sizes are positive")
        .cage;
    let mut builder = CageBuilder::new(&cage);
    let ids: Vec<CageVertexId> = cage.vertices().map(|(id, _)| id).collect();
    for id in ids {
        let position = cage.vertex(id).position();
        builder.set_position(id, position - Vec3::Z);
    }
    builder.finish().cage
}
