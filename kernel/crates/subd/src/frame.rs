//! The frames of a fan: per cell the bicubic patch of the natural net of the cell, with the point diagonally across V
//! that does not exist replaced by the limit point of V.
//!
//! A cell has a 4 × 4 net of points P(r, s), r and s from −1 to 2, as a cell of a regular grid has, with V at P(0, 0),
//! r along the u axis of the cell (spoke i) and s along its v axis (spoke i + 1). The three rows beyond the quadrant of
//! V are the points of the neighbouring cells across the spokes, or the phantom row 2 P₀ − P₁ beyond a sharp spoke;
//! only the point P(−1, −1) across V from the cell has no counterpart in an irregular fan. Converted to Bernstein form
//! by the uniform cubic B-spline, the net gives the 16 Bézier points of the **frame** of the cell, of which only the
//! point at V needs P(−1, −1); it is set to the limit point of V, which the caller computed.
//!
//! The points of a fan are given as rings around V, which is the data the cage has there:
//!
//! ```text
//!   s = 2   a′ᵢ₊₁   f      g
//!   s = 1   aᵢ₊₁    d      e         the quadrant of V of cell i: V at (0, 0), spoke i along r, spoke i + 1 along s;
//!   s = 0   V       aᵢ     a′ᵢ       d, e, f and g are the four points of the cell not on a spoke
//!           r = 0   r = 1  r = 2
//!
//!   beyond the spoke i + 1 (r = −1): aᵢ₊₂, dᵢ₊₁, eᵢ₊₁ at s = 0, 1, 2   (cell i + 1, or the phantom row)
//!   beyond the spoke i     (s = −1): aᵢ₋₁, dᵢ₋₁, fᵢ₋₁ at r = 0, 1, 2   (cell i − 1, or the phantom row)
//!   across V               (−1, −1): none; the limit point of V stands in for it
//! ```
//!
//! The points are of any type that can be added with weights ([`RefinePoint`]): positions, or stencils that say which
//! cage vertices a point is a weighted sum of. Everything here is a fixed weighted sum of the points of the fan.

use std::array::from_fn;

use pm_cache::Cache;
use pm_geometry::UNIFORM_CUBIC_BEZIER_WEIGHTS;
use pm_numerics::{Matrix, bernstein_elevation_matrix};
use pm_trace::Trace;

use crate::fan::FanShape;
use crate::stencil::RefinePoint;

/// The degree of a frame in each direction: bicubic, the degree of the uniform B-spline whose pieces the frames are.
pub const FRAME_DEGREE: usize = 3;

/// The number of Bézier points of a frame per direction.
pub const FRAME_ORDER: usize = FRAME_DEGREE + 1;

/// The degree of a cap patch in each direction: the lowest in which the identity of the G1 join across a spoke can
/// hold with the two outer layers of control points taken from the frames.
pub const CAP_DEGREE: usize = 5;

/// The number of Bézier points of a cap patch per direction.
pub const CAP_ORDER: usize = CAP_DEGREE + 1;

/// The number of Bézier points of a cap patch, the length of a block of rows of a cap table: the point (j, l) is at
/// the index `j · CAP_ORDER + l`.
pub(crate) const PATCH_POINTS: usize = CAP_ORDER * CAP_ORDER;

/// The number of outer layers of control points of a cap patch that are those of its raised frame: two, which fix the
/// value and the first derivative across the outer side.
pub(crate) const OUTER_LAYERS: usize = 2;

/// The Bézier points of a frame: entry `[j][l]` belongs to the Bernstein functions B_j(u) · B_l(v), with the spoke i
/// of the cell along u (l = 0) and the spoke i + 1 along v (j = 0). Entry `[0][0]` is V.
pub type FrameNet<P> = [[P; FRAME_ORDER]; FRAME_ORDER];

/// The Bézier points of a patch of a cap, indexed as [`FrameNet`].
pub type CapNet<P> = [[P; CAP_ORDER]; CAP_ORDER];

/// The place of V, of r = 0 and s = 0, in the net of the points of a cell, which runs from −1 to 2 in r and in s: the
/// net is indexed by r + 1 and s + 1.
const AT_V: usize = 1;

/// The place of the end of a spoke, of r = 1 or s = 1, in the net of the points of a cell.
const AT_FIRST: usize = AT_V + 1;

/// The place of the point beyond the end of a spoke, of r = 2 or s = 2, in the net of the points of a cell.
const AT_SECOND: usize = AT_V + 2;

/// The place of the row or the column beyond a spoke, of r = −1 or s = −1, in the net of the points of a cell.
const BEYOND: usize = 0;

/// The matrix of the rise of the Bézier points of a frame to those of a cap patch in one direction, built on first use,
/// unrecorded ([`Trace::unrecorded`]): the build is work of the process, not of the feature that happens to ask first.
static RAISE: Cache<Matrix> = Cache::new();

/// The matrix of the rise from [`FRAME_DEGREE`] to [`CAP_DEGREE`]: [`CAP_ORDER`] rows, [`FRAME_ORDER`] columns.
fn raise() -> &'static Matrix {
    RAISE.get_or_build(|| Trace::unrecorded(|| bernstein_elevation_matrix(FRAME_DEGREE, CAP_DEGREE)))
}

/// The two points of a spoke beyond V, in the order of their distance: the end of the spoke in the cage and the point
/// beyond it in the cage, collinear with V and the end in a regular grid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpokePoints<P> {
    /// The point one step from V along the spoke, aᵢ.
    pub first: P,
    /// The point two steps from V along the spoke, a′ᵢ.
    pub second: P,
}

/// The four points of a cell in the quadrant of V that are not on its spokes, named by their place (r, s) in the net
/// of the cell: `p11` is the point diagonally across the cell from V.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CellPoints<P> {
    /// The point at (1, 1), d.
    pub p11: P,
    /// The point at (2, 1), e: beside the end of the spoke i and one step off it.
    pub p21: P,
    /// The point at (1, 2), f: beside the end of the spoke i + 1 and one step off it.
    pub p12: P,
    /// The point at (2, 2), g.
    pub p22: P,
}

/// The points around V that determine the frames of a fan: V, its limit point, the points of every spoke and of every
/// cell.
///
/// Invariants: `spokes` has [`FanShape::spokes`] entries and `cells` has [`FanShape::cells`] entries. Established by
/// [`FanPoints::new`]. The limit point is the one the caller computed for the fan; the frames and the caps use it
/// unchecked.
///
/// # Cost
/// 2 allocations; 2 points per spoke and 4 per cell.
#[derive(Clone, Debug, PartialEq)]
pub struct FanPoints<P> {
    fan: FanShape,
    vertex: P,
    limit: P,
    spokes: Vec<SpokePoints<P>>,
    cells: Vec<CellPoints<P>>,
}

impl<P: RefinePoint> FanPoints<P> {
    /// The points of the fan `fan`.
    ///
    /// # Parameters
    /// - `fan`: the kind and the size of the fan.
    /// - `vertex`: the position of V.
    /// - `limit`: the limit point of V: where the surface passes. It is the left eigenvector of the refinement of
    ///   the fan applied to its points; for a smooth vertex of valence n it is (n² V + 4 Σ aᵢ + Σ dᵢ) / (n (n + 5)),
    ///   at a crease (a + 4 V + b) / 6 with the ends of the two sharp spokes, at a corner V. In a crease sector the
    ///   cap reads the midpoint of the first control points of the two sharp spokes instead, which is the same point
    ///   for the limit point of a crease.
    /// - `spokes`: the two points of every spoke, spoke 0 first.
    /// - `cells`: the four points of every cell, cell 0 first.
    ///
    /// # Preconditions
    /// `spokes` has [`FanShape::spokes`] entries and `cells` has [`FanShape::cells`] entries.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{CellPoints, FanPoints, FanShape, SpokePoints, VertexKind};
    ///
    /// let fan = FanShape::new(VertexKind::Smooth, 3);
    /// let spoke = SpokePoints { first: 1.0, second: 2.0 };
    /// let cell = CellPoints { p11: 1.5, p21: 2.5, p12: 2.5, p22: 3.5 };
    /// let points = FanPoints::new(fan, 0.0, 0.5, vec![spoke; 3], vec![cell; 3]);
    /// assert_eq!(points.fan(), fan);
    /// ```
    pub fn new(
        fan: FanShape,
        vertex: P,
        limit: P,
        spokes: Vec<SpokePoints<P>>,
        cells: Vec<CellPoints<P>>,
    ) -> FanPoints<P> {
        assert_eq!(
            spokes.len(),
            fan.spokes(),
            "a fan of {} cells has {} spokes",
            fan.cells(),
            fan.spokes()
        );
        assert_eq!(cells.len(), fan.cells(), "a fan has the points of each of its cells");
        FanPoints {
            fan,
            vertex,
            limit,
            spokes,
            cells,
        }
    }

    /// The shape of the fan the points belong to.
    pub fn fan(&self) -> FanShape {
        self.fan
    }

    /// The position of V.
    pub fn vertex(&self) -> &P {
        &self.vertex
    }

    /// The limit point of V.
    pub fn limit(&self) -> &P {
        &self.limit
    }

    /// The points of spoke `spoke`.
    ///
    /// # Preconditions
    /// `spoke` < [`FanShape::spokes`].
    pub fn spoke(&self, spoke: usize) -> &SpokePoints<P> {
        &self.spokes[spoke]
    }

    /// The points of cell `cell` in the quadrant of V.
    ///
    /// # Preconditions
    /// `cell` < [`FanShape::cells`].
    pub fn cell(&self, cell: usize) -> &CellPoints<P> {
        &self.cells[cell]
    }

    /// The net of the uniform bicubic B-spline of cell `cell`, indexed by (r + 1, s + 1) for r and s from −1 to 2,
    /// with the points beyond the spokes from the neighbouring cells or reflected at a sharp spoke. The place
    /// (−1, −1) holds zero: no point of the fan stands for it.
    fn uniform_net(&self, cell: usize) -> [[P; FRAME_ORDER]; FRAME_ORDER] {
        let fan = self.fan;
        let (u_spoke, v_spoke) = (fan.u_spoke(cell), fan.v_spoke(cell));
        let mut net: [[P; FRAME_ORDER]; FRAME_ORDER] = from_fn(|_| from_fn(|_| P::zero()));
        let own = &self.cells[cell];
        net[AT_V][AT_V] = self.vertex.clone();
        net[AT_FIRST][AT_V] = self.spokes[u_spoke].first.clone();
        net[AT_SECOND][AT_V] = self.spokes[u_spoke].second.clone();
        net[AT_V][AT_FIRST] = self.spokes[v_spoke].first.clone();
        net[AT_V][AT_SECOND] = self.spokes[v_spoke].second.clone();
        net[AT_FIRST][AT_FIRST] = own.p11.clone();
        net[AT_SECOND][AT_FIRST] = own.p21.clone();
        net[AT_FIRST][AT_SECOND] = own.p12.clone();
        net[AT_SECOND][AT_SECOND] = own.p22.clone();
        // Beyond the spoke i + 1, at r = −1: the next cell turned to this chart, whose points at (0, 1), (1, 1) and
        // (2, 1) are those at s = 0, 1 and 2 here; or the reflection of the row r = 1 in the row r = 0.
        if fan.is_sharp(v_spoke) {
            let reflected: [P; AT_SECOND - AT_V + 1] =
                from_fn(|k| reflection(&net[AT_V][AT_V + k], &net[AT_FIRST][AT_V + k]));
            for (place, point) in net[BEYOND][AT_V..=AT_SECOND].iter_mut().zip(reflected) {
                *place = point;
            }
        } else {
            let next = fan.next_cell(cell);
            net[BEYOND][AT_V] = self.spokes[fan.v_spoke(next)].first.clone();
            net[BEYOND][AT_FIRST] = self.cells[next].p11.clone();
            net[BEYOND][AT_SECOND] = self.cells[next].p21.clone();
        }
        // Beyond the spoke i, at s = −1: the previous cell turned to this chart, whose points at (1, 0), (1, 1) and
        // (1, 2) are those at r = 0, 1 and 2 here; or the reflection of the row s = 1 in the row s = 0.
        if fan.is_sharp(u_spoke) {
            for row in &mut net[AT_V..=AT_SECOND] {
                row[BEYOND] = reflection(&row[AT_V], &row[AT_FIRST]);
            }
        } else {
            let previous = fan.previous_cell(cell);
            net[AT_V][BEYOND] = self.spokes[fan.u_spoke(previous)].first.clone();
            net[AT_FIRST][BEYOND] = self.cells[previous].p11.clone();
            net[AT_SECOND][BEYOND] = self.cells[previous].p12.clone();
        }
        net
    }
}

/// The reflection of `beyond` in `at`: 2 `at` − `beyond`, the point of the phantom row beyond a sharp spoke, where `at`
/// lies on the spoke and `beyond` one step from it.
fn reflection<P: RefinePoint>(at: &P, beyond: &P) -> P {
    P::combination([(2.0, at), (-1.0, beyond)])
}

/// The four Bézier points of the segment of a uniform cubic B-spline with the control points `points`
/// ([`UNIFORM_CUBIC_BEZIER_WEIGHTS`]).
fn bezier_of_uniform<P: RefinePoint>(points: &[P; FRAME_ORDER]) -> [P; FRAME_ORDER] {
    from_fn(|j| P::combination(UNIFORM_CUBIC_BEZIER_WEIGHTS[j].iter().copied().zip(points)))
}

/// The frames of a fan: per cell the bicubic patch of its natural net, with its Bézier point at V set to the limit
/// point of V.
///
/// A frame agrees with the limit surface along its two outer sides in position, first and second derivative across;
/// the frames of a fan share their Bézier points along every spoke and have opposite cross differences at the Bézier
/// indices 1, 2 and 3 along every smooth spoke. For a regular fan the frames are the Bézier forms of the pieces of the
/// uniform bicubic B-spline of the net.
///
/// Invariants: one net per cell; the point `[0][0]` of every net is the limit point of V; along each spoke the cells
/// beside it hold the same points. Established by [`Frames::new`].
///
/// # Cost
/// 16 points per cell, one allocation.
#[derive(Clone, Debug, PartialEq)]
pub struct Frames<P> {
    fan: FanShape,
    nets: Vec<FrameNet<P>>,
}

impl<P: RefinePoint> Frames<P> {
    /// The frames of the fan with the points `points`.
    ///
    /// For each cell, the 4 × 4 net of the uniform cubic B-spline is formed (the points beyond a smooth spoke from the
    /// neighbouring cell, beyond a sharp spoke the reflection 2 P₀ − P₁), converted to Bernstein form along s and then
    /// along r with [`UNIFORM_CUBIC_BEZIER_WEIGHTS`], and its point at V replaced by the limit point.
    ///
    /// # Parameters
    /// - `points`: the points around V, with the limit point of V.
    ///
    /// # Returns
    /// The frames, one per cell, in the order of the cells.
    ///
    /// # Cost
    /// 32 weighted sums of four points per cell, one allocation per cell for each point that owns one.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{CellPoints, FanPoints, FanShape, Frames, SpokePoints, VertexKind};
    ///
    /// // A fan whose points all lie at the same value has frames that all have it: the frames are affine in the
    /// // points, and the weights of a point in a frame sum to 1.
    /// let fan = FanShape::new(VertexKind::Smooth, 5);
    /// let spoke = SpokePoints { first: 7.0, second: 7.0 };
    /// let cell = CellPoints { p11: 7.0, p21: 7.0, p12: 7.0, p22: 7.0 };
    /// let frames = Frames::new(&FanPoints::new(fan, 7.0, 7.0, vec![spoke; 5], vec![cell; 5]));
    /// assert!(frames.cell(3).iter().flatten().all(|&b| (b - 7.0).abs() < 1e-14));
    /// ```
    pub fn new(points: &FanPoints<P>) -> Frames<P> {
        let nets = (0..points.fan.cells())
            .map(|cell| {
                let uniform = points.uniform_net(cell);
                // Along s in every row of constant r, then along r in every column of constant s.
                let along_s: [[P; FRAME_ORDER]; FRAME_ORDER] = from_fn(|r| bezier_of_uniform(&uniform[r]));
                let columns: [[P; FRAME_ORDER]; FRAME_ORDER] =
                    from_fn(|l| bezier_of_uniform(&from_fn(|r| along_s[r][l].clone())));
                let mut frame: FrameNet<P> = from_fn(|j| from_fn(|l| columns[l][j].clone()));
                frame[0][0] = points.limit.clone();
                frame
            })
            .collect();
        Frames { fan: points.fan, nets }
    }

    /// The shape of the fan the frames belong to.
    pub fn fan(&self) -> FanShape {
        self.fan
    }

    /// The frame of cell `cell`.
    ///
    /// # Preconditions
    /// `cell` < [`FanShape::cells`].
    pub fn cell(&self, cell: usize) -> &FrameNet<P> {
        &self.nets[cell]
    }

    /// The frames, one per cell in the order of the cells.
    pub fn nets(&self) -> &[FrameNet<P>] {
        &self.nets
    }

    /// The limit point of V, the Bézier point at V of every frame.
    pub fn limit(&self) -> &P {
        &self.nets[0][0][0]
    }

    /// The frame of cell `cell` raised to degree [`CAP_DEGREE`] in both directions: the same patch with the control
    /// net of a cap patch, whose outer layers a cap takes over.
    ///
    /// # Parameters
    /// - `cell`: the number of the cell.
    ///
    /// # Preconditions
    /// `cell` < [`FanShape::cells`].
    ///
    /// # Cost
    /// 4 + 6 raisings of a row, each 6 weighted sums of up to 3 points.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{CellPoints, FanPoints, FanShape, Frames, SpokePoints, VertexKind};
    ///
    /// let fan = FanShape::new(VertexKind::Smooth, 3);
    /// let spoke = SpokePoints { first: 1.0, second: 2.0 };
    /// let cell = CellPoints { p11: 1.5, p21: 2.5, p12: 2.5, p22: 3.5 };
    /// let frames = Frames::new(&FanPoints::new(fan, 0.0, 0.5, vec![spoke; 3], vec![cell; 3]));
    /// // The raised patch keeps the corners of the frame.
    /// let raised = frames.raised(0);
    /// assert_eq!(raised[0][0], frames.cell(0)[0][0]);
    /// assert_eq!(raised[5][5], frames.cell(0)[3][3]);
    /// ```
    pub fn raised(&self, cell: usize) -> CapNet<P> {
        let (net, rise) = (&self.nets[cell], raise());
        // Every row raised along v, then every column of the result along u.
        let along_v: [[P; CAP_ORDER]; FRAME_ORDER] =
            from_fn(|j| from_fn(|l| P::combination(rise.row(l).iter().copied().zip(&net[j]))));
        from_fn(|j| from_fn(|l| P::combination(rise.row(j).iter().copied().zip(along_v.iter().map(|row| &row[l])))))
    }
}
