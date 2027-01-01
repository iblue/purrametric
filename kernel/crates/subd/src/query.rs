//! Queries on the surface of a cage: where a place of a face of the cage lies on the complex, the point and the normal
//! of the surface there, and at a vertex of the cage.
//!
//! A place of the cage is given as a cell of level 1, the quarter of a face of the cage at one of its corners, and a place
//! (s, t) in the unit square of the cell: the corner at (0, 0), the edge point of the side that leaves the corner at (1, 0),
//! the face point at (1, 1) and the edge point of the side that arrives at the corner at (0, 1). For a face with four sides
//! the unit square of the face is cut into the four quarters by [`Layout::locate_in_face`].

use pm_geometry::SurfaceEval;
use pm_numerics::{Vec3, compare_exact};
use std::cmp::Ordering;

use crate::complex::Complex;
use crate::ids::{FaceIndex, VertexIndex};
use crate::layout::Layout;
use crate::local::PATH_BITS;
use crate::locator::CellEntry;

/// The place on the complex of a place of a cell of the cage: the face of the complex and the parameters of its surface.
///
/// Invariant: `face` is an index of [`Complex::faces`] and (`u`, `v`) lies in the range of the knots of its surface.
/// Established by [`Layout::locate`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Location {
    /// The face of the complex.
    pub face: usize,
    /// The parameter of its surface along u.
    pub u: f64,
    /// The parameter of its surface along v.
    pub v: f64,
}

/// The point of the surface at a place and its derivatives with respect to the parameters of the face it lies on.
///
/// Invariant: `point` is the surface of the face at (`location.u`, `location.v`), `du` and `dv` its partial derivatives
/// there, whose cross product points to the side the faces of the cage face.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Evaluation {
    /// Where the place lies on the complex.
    pub location: Location,
    /// The point.
    pub point: Vec3,
    /// The derivative along u.
    pub du: Vec3,
    /// The derivative along v.
    pub dv: Vec3,
}

/// Which of the four quarters of a cell the place (s, t) lies in, the corner of the cell the quarter is at, and the
/// place in the unit square of that quarter, in its own chart: its corner at (0, 0), its edge point of the next side at
/// (1, 0), the face point at (1, 1).
///
/// A place on the boundary between two quarters belongs to either: the surface is continuous across it.
fn quarter(s: f64, t: f64) -> (usize, f64, f64) {
    let right = compare_exact(
        s,
        0.5,
        "a place on a cell: the boundary between two quarters belongs to either",
    ) != Ordering::Less;
    let upper = compare_exact(
        t,
        0.5,
        "a place on a cell: the boundary between two quarters belongs to either",
    ) != Ordering::Less;
    match (right, upper) {
        (false, false) => (0, 2.0 * s, 2.0 * t),
        (true, false) => (1, 2.0 * t, 2.0 * (1.0 - s)),
        (true, true) => (2, 2.0 * (1.0 - s), 2.0 * (1.0 - t)),
        (false, true) => (3, 2.0 * (1.0 - t), 2.0 * s),
    }
}

/// The place (r, s) of a place (s, t) of a face in the chart whose origin is the corner `corner` of the face: the chart
/// of an oriented quad turned so that its corner `corner` is at (0, 0).
fn in_chart(corner: u8, s: f64, t: f64) -> (f64, f64) {
    match corner {
        0 => (s, t),
        1 => (t, 1.0 - s),
        2 => (1.0 - s, 1.0 - t),
        _ => (1.0 - t, s),
    }
}

impl Layout {
    /// Where the place (`s`, `t`) of the cell of level 1 of the face `face` of the cage at its corner `corner` lies on the
    /// complex.
    ///
    /// # Parameters
    /// - `face`: the dense index of the face of the cage in its topology.
    /// - `corner`: the position of the vertex of the cell among the corners of the face.
    /// - `s`: the place along the side that leaves the corner, from 0 to 1.
    /// - `t`: the place along the side that arrives at the corner, from 0 to 1.
    ///
    /// # Returns
    /// The face of the complex and its parameters. On the boundary between faces either is returned.
    ///
    /// # Preconditions
    /// `face` is a face of the cage the layout was built from, `corner` a corner of it, and (s, t) lies in the unit square.
    ///
    /// # Cost
    /// One step per level of the cell and a lookup.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, FaceIndex, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // The corner of a cell is the corner of its cap: the origin of the parameters of the face.
    /// let place = layout.locate(FaceIndex::from_at(0), 0, 0.0, 0.0);
    /// assert_eq!((place.u, place.v), (0.0, 0.0));
    /// ```
    pub fn locate(&self, face: FaceIndex, corner: usize, s: f64, t: f64) -> Location {
        let cell = self.cage.control.start[face.at()] as usize + corner;
        assert!(corner < self.cage.face_corners(face.at()).len(), "a corner of the face");
        let levels = self.levels[cell] as usize;
        let (mut s, mut t) = (s, t);
        let mut path = 0u32;
        // The corner of the cell the descent is at: the chart of the cell itself is that of the corner 0 of its face
        // in the mesh of the first level, which has the vertex of the cell as its corner 0.
        for _ in 1..levels {
            let (digit, ns, nt) = quarter(s, t);
            path = (path << PATH_BITS) | digit as u32;
            (s, t) = (ns, nt);
        }
        let entry: &CellEntry = self
            .locator
            .get(cell as u32, path)
            .expect("every place of a cell of the cage lies in a face of the complex");
        let (r, q) = in_chart(entry.corner, s, t);
        Location {
            face: entry.patch as usize,
            u: f64::from(entry.i) + r,
            v: f64::from(entry.j) + q,
        }
    }

    /// The place (`s`, `t`) of the unit square of a face of the cage with four sides: the corner 0 of the face at (0, 0), the
    /// corner 1 at (1, 0), the corner 3 at (0, 1).
    ///
    /// # Parameters
    /// - `face`: the dense index of the face, which has four corners.
    /// - `s`: the place along the side from the corner 0 to the corner 1, from 0 to 1.
    /// - `t`: the place along the side from the corner 0 to the corner 3, from 0 to 1.
    ///
    /// # Preconditions
    /// The face has four corners.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, FaceIndex, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// // The middle of a face of the cube is the face point at which its four cells meet.
    /// let middle = layout.locate_in_face(FaceIndex::from_at(0), 0.5, 0.5);
    /// assert!(middle.face < layout.face_count());
    /// ```
    pub fn locate_in_face(&self, face: FaceIndex, s: f64, t: f64) -> Location {
        assert_eq!(self.cage.face_corners(face.at()).len(), 4, "a face with four sides");
        // The quarter at the corner k has the sides to the corners k + 1 and k − 1 as its axes.
        let half = |x: f64| {
            compare_exact(
                x,
                0.5,
                "a place on a face: the boundary between quarters belongs to either",
            ) != Ordering::Less
        };
        let (corner, cs, ct) = match (half(s), half(t)) {
            (false, false) => (0, 2.0 * s, 2.0 * t),
            (true, false) => (1, 2.0 * t, 2.0 * (1.0 - s)),
            (true, true) => (2, 2.0 * (1.0 - s), 2.0 * (1.0 - t)),
            (false, true) => (3, 2.0 * (1.0 - t), 2.0 * s),
        };
        // In the quarter at the corner k the place along the side that leaves the corner is cs, along the side that
        // arrives at it ct, as the cell has them.
        self.locate(face, corner, cs, ct)
    }

    /// The point of the surface at a place of a cell of the cage, with its derivatives.
    ///
    /// # Parameters
    /// - `complex`: the complex of this layout.
    /// - `face`, `corner`, `s`, `t`: the place, as for [`Layout::locate`].
    ///
    /// # Cost
    /// A lookup, then the evaluation of one surface with its first derivatives.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, FaceIndex, NoGeometry, Placement, SubdFaces};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [3, 3, 3],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// let at = layout.evaluate(&complex, FaceIndex::from_at(0), 0, 0.3, 0.6);
    /// // The box is symmetric: its surface lies within the box of its cage.
    /// assert!(Vec3::new(0.0, 0.0, 0.0).dist(at.point) < 2.0);
    /// ```
    pub fn evaluate(&self, complex: &Complex, face: FaceIndex, corner: usize, s: f64, t: f64) -> Evaluation {
        let location = self.locate(face, corner, s, t);
        let surface = &complex.faces()[location.face].surface;
        let derivatives = surface.derivatives(location.u, location.v, 1);
        Evaluation {
            location,
            point: derivatives.at(0, 0),
            du: derivatives.at(1, 0),
            dv: derivatives.at(0, 1),
        }
    }

    /// The limit point of a vertex of the cage: where the surface passes through it.
    ///
    /// # Parameters
    /// - `complex`: the complex of this layout.
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Cost
    /// One evaluation of a surface.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces, VertexIndex};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// // The surface rounds the corner of the cage: its point lies inside the box, near the corner.
    /// let corner = cage.positions()[0];
    /// let limit = layout.limit_point(&complex, VertexIndex::from_at(0));
    /// assert!(limit.dist(corner) > 0.0 && limit.dist(corner) < 0.5);
    /// ```
    pub fn limit_point(&self, complex: &Complex, vertex: VertexIndex) -> Vec3 {
        let cell = self.cage.vertex_cell[vertex.at()] as usize;
        let (face, corner) = self.cell_place(cell);
        self.evaluate(complex, face, corner, 0.0, 0.0).point
    }

    /// The unit normal of the surface at a vertex of the cage, on the side the faces of the cage face; empty where the
    /// surface has no tangent plane at the vertex or the vertex has more than one: at the vertex of a crease or a corner
    /// that is surrounded by more than one sector, and at a corner whose sector has no cap.
    ///
    /// # Parameters
    /// - `complex`: the complex of this layout.
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Cost
    /// One evaluation of a surface.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, BoxParameters, Cage, CageOp, NoGeometry, Placement, SubdFaces, VertexIndex};
    ///
    /// let op = CageOp::Box(BoxParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 1.0,
    ///     width: 1.0,
    ///     height: 1.0,
    ///     faces: [1, 1, 1],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a box").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a box has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a box has a surface");
    /// // The corner of the box at the origin points away from the box: along (−1, −1, −1).
    /// let normal = layout.limit_normal(&complex, VertexIndex::from_at(0)).expect("a cube corner has a normal");
    /// assert!(normal.x < 0.0 && normal.y < 0.0 && normal.z < 0.0);
    /// ```
    pub fn limit_normal(&self, complex: &Complex, vertex: VertexIndex) -> Option<Vec3> {
        if !self.cage.normal_defined[vertex.at()] {
            return None;
        }
        self.cell_normal(complex, self.cage.vertex_cell[vertex.at()] as usize)
    }

    /// The unit normal of the surface at the corner of a cell of level 1, the vertex of the cage the cell is at, as the
    /// cell sees it: on the side the faces of the cage face, empty where the derivatives of the surface there are parallel.
    ///
    /// A vertex whose cells do not share a tangent plane (a corner whose sector has no cap, a vertex of several sectors) has
    /// a normal of its own in each cell; [`Layout::limit_normal`] has none there.
    ///
    /// # Parameters
    /// - `complex`: the complex of this layout.
    /// - `cell`: the index of the cell, the dense index of the half-edge of the cage that leaves the vertex in the face of
    ///   the cell.
    ///
    /// # Preconditions
    /// `cell` is a half-edge of the cage the layout was built from.
    ///
    /// # Cost
    /// One evaluation of a surface.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, SubdFaces};
    ///
    /// let op = CageOp::Plane(PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 2.0,
    ///     width: 2.0,
    ///     faces: [2, 2],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a plane has a layout");
    /// let complex = layout.surface(&cage.positions()).expect("a plane has a surface");
    /// // Every cell of a plane faces along the z axis of its frame.
    /// let normal = layout.cell_normal(&complex, 0).expect("a normal");
    /// assert!(normal.dist(Vec3::Z) < 1e-12);
    /// ```
    pub fn cell_normal(&self, complex: &Complex, cell: usize) -> Option<Vec3> {
        let (face, corner) = self.cell_place(cell);
        let at = self.evaluate(complex, face, corner, 0.0, 0.0);
        at.du.cross(at.dv).normalized()
    }

    /// The face of the cage and the corner of a cell of level 1.
    pub(crate) fn cell_place(&self, cell: usize) -> (FaceIndex, usize) {
        let face = self.cage.cell_face[cell] as usize;
        (FaceIndex::from_at(face), cell - self.cage.control.start[face] as usize)
    }
}
