//! The shape of a fan: the kind of vertex and the number of cells of the cells around one vertex V whose surface is not
//! a finite spline, and the numbering of the cells and spokes that the frames and the caps of a fan share.
//!
//! A fan is a run of k cells around V, the faces of a sector of V ([`crate::Sector`]) with the first level of
//! refinement taken as cells. Cell i lies between spoke i and spoke i + 1; its parameters (u, v) run along spoke i (the
//! u axis, at v = 0) and along spoke i + 1 (the v axis, at u = 0), V at (0, 0). A **closed** fan is the whole cycle of
//! cells around V (a smooth vertex, a dart whose one crease ends at V, or a corner tag on a vertex without a sharp
//! edge): k cells and k spokes, spoke k being spoke 0. An **open** fan is the sector between two sharp edges (a crease
//! vertex, a corner): k cells and k + 1 spokes, the first and the last of them sharp; where the one sharp edge of a
//! vertex starts and ends the whole turn, they are the same edge.
//!
//! ```text
//!        spoke 2          cell i, seen from outside
//!          │
//!   cell 1 │ cell 2          v = 1  ┌─────────┐
//!          │                        │         │ spoke i + 1 is the v axis (u = 0),
//!   ───────V───── spoke 0           │  cell i │ spoke i is the u axis (v = 0)
//!   cell 0 │                 V ─────┴─────────┘ u = 1
//!          │
//! ```

use std::f64::consts::{FRAC_PI_2, PI};

use pm_numerics::cos;

use crate::kinds::VertexKind;
use crate::sharpness::VALENCE_MAX;

/// The number of faces of the one sector at a corner that has a cap: the inner corner of an L, a crease that turns at a
/// vertex of four faces. Its spokes run straight through V, a quarter of a turn apart.
pub const CORNER_CAP_CELLS: usize = 3;

/// The cells of a smooth vertex or a dart around which the fan closes after a full turn, and the cells of a regular
/// vertex: a regular fan of four cells.
const REGULAR_SMOOTH_CELLS: usize = 4;

/// The cells of the regular sector at a crease: one half of the regular vertex of four cells.
const REGULAR_CREASE_CELLS: usize = 2;

/// The cells of the regular sector at a corner: one quadrant.
const REGULAR_CORNER_CELLS: usize = 1;

/// The fewest cells around a smooth vertex or a dart: a vertex of valence 2 is removed by the cage.
const CLOSED_CELLS_MIN: usize = 3;

/// The shape of a fan: the kind of its vertex, its number of cells k and whether the cells close around V. Of the kinds
/// of a vertex a fan has four, the two corners ([`VertexKind::Corner`] and [`VertexKind::AutomaticCorner`]) being one:
///
/// | Kind | Fan | Sharp spokes | Angle between spokes |
/// |---|---|---|---|
/// | `Smooth` | closed, a smooth vertex of valence k | none | 2π / k |
/// | `Dart` | closed, a crease ends at V | spoke 0, free | 2π / k |
/// | `Crease` | open, a sector at a crease vertex | spokes 0 and k, fixed | π / k |
/// | `Corner` | open, a sector at a corner | spokes 0 and k, fixed | π / 2 for k = 3, else none |
/// | `Corner` | closed, a corner tag on a vertex without a sharp edge | none | none |
///
/// The sharp spokes of the table are the sharp edges of the cage: the rows of points beyond a spoke come from the
/// neighbouring cell across it where the edge is smooth, and are the phantom row where it is sharp. A fan has a cap
/// where it has an angle; the surface of a corner without one is its frames, whose edges along the spokes the complex
/// marks sharp whatever the spokes are in the cage.
///
/// A sharp spoke is **fixed** when the surface along it is the crease curve of the frames, which no cap changes; the
/// sharp spoke of a dart is free: it is a curve of the cap, shared by the last and the first cell, beyond which the
/// surface goes on smoothly.
///
/// Invariants: the kind is never [`VertexKind::AutomaticCorner`], which is stored as `Corner`; k lies in the range of
/// the kind (see [`FanShape::new`]); the fan is closed for `Smooth` and `Dart`, open for `Crease` and either for
/// `Corner`. Established by [`FanShape::new`] and [`FanShape::corner_ring`]. A shape is a key: it determines the cap
/// table, the numbering of spokes and the frames, and nothing else of the cage near V.
///
/// # Cost
/// 24 bytes, `Copy`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct FanShape {
    kind: VertexKind,
    cells: usize,
    closed: bool,
}

impl FanShape {
    /// The shape of the fan of a vertex of the kind `kind` with `cells` cells: closed for a smooth vertex and a dart,
    /// open for a crease and a corner (a corner whose cells close around it is [`FanShape::corner_ring`]).
    ///
    /// # Parameters
    /// - `kind`: the kind of the vertex; an automatic corner is a corner to its fan.
    /// - `cells`: k, the number of cells.
    ///
    /// # Preconditions
    /// k is at least 3 and at most [`VALENCE_MAX`] for `Smooth` and `Dart`; at least 2 and at most
    /// [`VALENCE_MAX`] − 1 for `Crease` (one face at a crease vertex is a corner, and the k + 1 spokes are edges of
    /// the vertex); at least 1 and at most [`VALENCE_MAX`] − 1 for a corner.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// // A smooth vertex of valence 5 has 5 cells and 5 spokes; the sector of 3 faces at a crease has 4 spokes.
    /// assert_eq!(FanShape::new(VertexKind::Smooth, 5).spokes(), 5);
    /// assert_eq!(FanShape::new(VertexKind::Crease, 3).spokes(), 4);
    /// // An automatic corner is a corner to its fan.
    /// assert_eq!(FanShape::new(VertexKind::AutomaticCorner, 3), FanShape::new(VertexKind::Corner, 3));
    /// ```
    pub fn new(kind: VertexKind, cells: usize) -> FanShape {
        match FanShape::try_new(kind, cells) {
            Some(fan) => fan,
            None => {
                let kind = if kind.is_corner() { VertexKind::Corner } else { kind };
                let (least, most) = FanShape::cells_range(kind, FanShape::closes(kind));
                panic!("a fan of kind {kind:?} has {least} to {most} cells, got {cells}")
            }
        }
    }

    /// The shape of the fan of a vertex of the kind `kind` with `cells` cells, closed for a smooth vertex and a dart and
    /// open for a crease and a corner, or nothing where no fan of the kind has that many cells: the cage a vertex of
    /// such a fan belongs to cannot be converted.
    ///
    /// # Parameters
    /// - `kind`: the kind of the vertex; an automatic corner is a corner to its fan.
    /// - `cells`: k, the number of cells.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// assert!(FanShape::try_new(VertexKind::Smooth, 5).is_some());
    /// // A smooth vertex with two faces is no fan: the cage removes such vertices.
    /// assert!(FanShape::try_new(VertexKind::Smooth, 2).is_none());
    /// ```
    pub fn try_new(kind: VertexKind, cells: usize) -> Option<FanShape> {
        let kind = if kind.is_corner() { VertexKind::Corner } else { kind };
        let closed = FanShape::closes(kind);
        let (least, most) = FanShape::cells_range(kind, closed);
        (least..=most)
            .contains(&cells)
            .then_some(FanShape { kind, cells, closed })
    }

    /// The shape of the fan of a corner whose cells close around it: a corner tag on a vertex without a sharp edge,
    /// whose faces form a whole cycle.
    ///
    /// # Parameters
    /// - `cells`: k, the number of cells, the valence of the vertex.
    ///
    /// # Returns
    /// The closed corner fan, or nothing where k is below 3 or above [`VALENCE_MAX`]: the cage a vertex of such a fan
    /// belongs to cannot be converted.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// // A corner tag on a vertex of a cube: three cells and three spokes, no sharp spoke, no cap.
    /// let fan = FanShape::corner_ring(3).expect("a closed fan of three cells");
    /// assert_eq!((fan.kind(), fan.spokes(), fan.is_closed(), fan.has_cap()), (VertexKind::Corner, 3, true, false));
    /// assert!(FanShape::corner_ring(2).is_none());
    /// ```
    pub fn corner_ring(cells: usize) -> Option<FanShape> {
        let (least, most) = FanShape::cells_range(VertexKind::Corner, true);
        (least..=most).contains(&cells).then_some(FanShape {
            kind: VertexKind::Corner,
            cells,
            closed: true,
        })
    }

    /// True if the fan of a vertex of the kind closes around it unless it is a corner ring: a smooth vertex and a dart.
    fn closes(kind: VertexKind) -> bool {
        matches!(kind, VertexKind::Smooth | VertexKind::Dart)
    }

    /// The fewest and the most cells a fan of the kind has, closed or open.
    fn cells_range(kind: VertexKind, closed: bool) -> (usize, usize) {
        match kind {
            VertexKind::Smooth | VertexKind::Dart => (CLOSED_CELLS_MIN, VALENCE_MAX),
            VertexKind::Crease => (REGULAR_CREASE_CELLS, VALENCE_MAX - 1),
            VertexKind::Corner | VertexKind::AutomaticCorner if closed => (CLOSED_CELLS_MIN, VALENCE_MAX),
            VertexKind::Corner | VertexKind::AutomaticCorner => (REGULAR_CORNER_CELLS, VALENCE_MAX - 1),
        }
    }

    /// The kind of the fan.
    pub fn kind(self) -> VertexKind {
        self.kind
    }

    /// k, the number of cells.
    pub fn cells(self) -> usize {
        self.cells
    }

    /// True if the fan is the whole cycle around V (`Smooth`, `Dart`, a corner ring), false for the sector between two
    /// sharp edges.
    pub fn is_closed(self) -> bool {
        self.closed
    }

    /// The number of different spokes: k for a closed fan (spoke k is spoke 0), k + 1 for an open one.
    pub fn spokes(self) -> usize {
        if self.is_closed() { self.cells } else { self.cells + 1 }
    }

    /// The spoke along the u axis of cell `cell`: spoke `cell`.
    ///
    /// # Parameters
    /// - `cell`: the number of the cell.
    ///
    /// # Returns
    /// The number of the spoke, below [`FanShape::spokes`].
    ///
    /// # Preconditions
    /// `cell` < k.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// // The cell 2 of a fan of five lies between the spokes 2 and 3.
    /// let fan = FanShape::new(VertexKind::Smooth, 5);
    /// assert_eq!((fan.u_spoke(2), fan.v_spoke(2)), (2, 3));
    /// ```
    pub fn u_spoke(self, cell: usize) -> usize {
        assert!(cell < self.cells, "cell {cell} of a fan of {} cells", self.cells);
        cell
    }

    /// The spoke along the v axis of cell `cell`: spoke `cell` + 1, which for the last cell of a closed fan is spoke 0.
    ///
    /// # Parameters
    /// - `cell`: the number of the cell.
    ///
    /// # Returns
    /// The number of the spoke, below [`FanShape::spokes`].
    ///
    /// # Preconditions
    /// `cell` < k.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// // The last cell of a closed fan closes the cycle: its v axis is spoke 0. In an open fan it is the last spoke.
    /// assert_eq!(FanShape::new(VertexKind::Smooth, 5).v_spoke(4), 0);
    /// assert_eq!(FanShape::new(VertexKind::Crease, 3).v_spoke(2), 3);
    /// ```
    pub fn v_spoke(self, cell: usize) -> usize {
        assert!(cell < self.cells, "cell {cell} of a fan of {} cells", self.cells);
        (cell + 1) % self.spokes()
    }

    /// The cell after `cell` around V, the one across its v axis; for the last cell of a closed fan the first.
    ///
    /// # Parameters
    /// - `cell`: the number of the cell.
    ///
    /// # Returns
    /// The number of the next cell, whose u axis is the v axis of `cell`.
    ///
    /// # Preconditions
    /// `cell` < k, and the fan is closed or `cell` is not the last cell (the last cell of an open fan has a sharp
    /// edge behind it).
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// assert_eq!(FanShape::new(VertexKind::Smooth, 5).next_cell(4), 0);
    /// assert_eq!(FanShape::new(VertexKind::Crease, 3).next_cell(1), 2);
    /// ```
    pub fn next_cell(self, cell: usize) -> usize {
        assert!(cell < self.cells, "cell {cell} of a fan of {} cells", self.cells);
        assert!(
            self.is_closed() || cell + 1 < self.cells,
            "the last cell of an open fan has no cell behind its v axis"
        );
        (cell + 1) % self.cells
    }

    /// The cell before `cell` around V, the one across its u axis; for the first cell of a closed fan the last.
    ///
    /// # Parameters
    /// - `cell`: the number of the cell.
    ///
    /// # Returns
    /// The number of the previous cell, whose v axis is the u axis of `cell`.
    ///
    /// # Preconditions
    /// `cell` < k, and the fan is closed or `cell` is not the first cell.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// assert_eq!(FanShape::new(VertexKind::Smooth, 5).previous_cell(0), 4);
    /// assert_eq!(FanShape::new(VertexKind::Crease, 3).previous_cell(1), 0);
    /// ```
    pub fn previous_cell(self, cell: usize) -> usize {
        assert!(cell < self.cells, "cell {cell} of a fan of {} cells", self.cells);
        assert!(
            self.is_closed() || cell > 0,
            "the first cell of an open fan has no cell behind its u axis"
        );
        (cell + self.cells - 1) % self.cells
    }

    /// True if the edge of the cage along `spoke` is sharp: the sharp spoke of a dart (spoke 0), the first and the last
    /// spoke of an open fan; no spoke of a closed fan of a smooth vertex or a corner.
    ///
    /// # Parameters
    /// - `spoke`: the number of the spoke.
    ///
    /// # Preconditions
    /// `spoke` < [`FanShape::spokes`].
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// let crease = FanShape::new(VertexKind::Crease, 3);
    /// assert!(crease.is_sharp(0) && crease.is_sharp(3) && !crease.is_sharp(1));
    /// assert!(!FanShape::new(VertexKind::Smooth, 5).is_sharp(0));
    /// ```
    pub fn is_sharp(self, spoke: usize) -> bool {
        assert!(
            spoke < self.spokes(),
            "spoke {spoke} of a fan of {} spokes",
            self.spokes()
        );
        match self.kind {
            VertexKind::Smooth => false,
            VertexKind::Dart => spoke == 0,
            VertexKind::Crease | VertexKind::Corner | VertexKind::AutomaticCorner => {
                !self.closed && (spoke == 0 || spoke == self.cells)
            }
        }
    }

    /// True if `spoke` is sharp and its curve is the crease curve of the frames, which no cap changes: the sharp
    /// spokes of an open fan. The sharp spoke of a dart is not fixed.
    ///
    /// # Parameters
    /// - `spoke`: the number of the spoke.
    ///
    /// # Preconditions
    /// `spoke` < [`FanShape::spokes`].
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// assert!(FanShape::new(VertexKind::Crease, 3).is_fixed(0));
    /// // The crease of a dart ends at V: its curve is a curve of the cap.
    /// assert!(FanShape::new(VertexKind::Dart, 5).is_sharp(0) && !FanShape::new(VertexKind::Dart, 5).is_fixed(0));
    /// ```
    pub fn is_fixed(self, spoke: usize) -> bool {
        self.is_sharp(spoke) && !self.is_closed()
    }

    /// φ, the angle of the regular fan to which the spokes are an affine image, so that the neighbouring spokes of a
    /// spoke add up to 2 cos φ times it: 2π / k for a closed fan, π / k for a crease sector, π / 2 for the corner
    /// sector of three faces; none for any other corner sector and for a corner ring, whose surface has no tangent
    /// plane at V.
    ///
    /// # Returns
    /// The angle in rad, or `None` where the fan has no cap.
    ///
    /// # Examples
    /// ```
    /// use std::f64::consts::PI;
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// // A smooth vertex of valence 6 has the spokes of a regular hexagon, a crease sector of 3 faces a third of a half
    /// // turn between them.
    /// assert!((FanShape::new(VertexKind::Smooth, 6).angle().expect("a closed fan") - PI / 3.0).abs() < 1e-15);
    /// assert!((FanShape::new(VertexKind::Crease, 3).angle().expect("a crease sector") - PI / 3.0).abs() < 1e-15);
    /// assert_eq!(FanShape::new(VertexKind::Corner, 4).angle(), None);
    /// ```
    pub fn angle(self) -> Option<f64> {
        match self.kind {
            VertexKind::Smooth | VertexKind::Dart => Some(2.0 * PI / self.cells as f64),
            VertexKind::Crease => Some(PI / self.cells as f64),
            VertexKind::Corner | VertexKind::AutomaticCorner => {
                (!self.closed && self.cells == CORNER_CAP_CELLS).then_some(FRAC_PI_2)
            }
        }
    }

    /// cos φ, the factor of the identity that makes the cells G1 across a smooth spoke.
    ///
    /// # Returns
    /// cos φ, or `None` where the fan has no angle.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// // Three cells around a vertex, 120° apart: cos φ = −1/2.
    /// let c = FanShape::new(VertexKind::Smooth, 3).cosine().expect("a closed fan");
    /// assert!((c + 0.5).abs() < 1e-15);
    /// ```
    pub fn cosine(self) -> Option<f64> {
        self.angle().map(cos)
    }

    /// True if the fan has a cap: it has an angle. A fan without one is covered by its frames alone.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// assert!(FanShape::new(VertexKind::Corner, 3).has_cap());
    /// assert!(!FanShape::new(VertexKind::Corner, 2).has_cap());
    /// ```
    pub fn has_cap(self) -> bool {
        self.angle().is_some()
    }

    /// True if the fan is regular: four cells around a smooth vertex, two at a crease, one at a corner. The frames of
    /// a regular fan are the pieces of the uniform bicubic B-spline that is the surface there; the cap of a regular
    /// fan that has an angle is its frames, and the conversion makes no cap for it.
    ///
    /// # Examples
    /// ```
    /// use pm_subd::{FanShape, VertexKind};
    ///
    /// assert!(FanShape::new(VertexKind::Smooth, 4).is_regular());
    /// assert!(!FanShape::new(VertexKind::Smooth, 5).is_regular());
    /// ```
    pub fn is_regular(self) -> bool {
        match self.kind {
            VertexKind::Smooth => self.cells == REGULAR_SMOOTH_CELLS,
            VertexKind::Crease => self.cells == REGULAR_CREASE_CELLS,
            VertexKind::Corner | VertexKind::AutomaticCorner => !self.closed && self.cells == REGULAR_CORNER_CELLS,
            VertexKind::Dart => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::TAU;

    use super::*;

    /// All the fans a cage can have, per kind in the range of its cells.
    fn every_fan() -> Vec<FanShape> {
        let mut fans = Vec::new();
        for (kind, cells) in [
            (VertexKind::Smooth, 3..=VALENCE_MAX),
            (VertexKind::Dart, 3..=VALENCE_MAX),
            (VertexKind::Crease, 2..=VALENCE_MAX - 1),
            (VertexKind::Corner, 1..=VALENCE_MAX - 1),
        ] {
            fans.extend(cells.map(|k| FanShape::new(kind, k)));
        }
        fans.extend(
            (3..=VALENCE_MAX).map(|k| FanShape::corner_ring(k).expect("a corner ring of 3 to the largest valence")),
        );
        fans
    }

    #[test]
    fn a_closed_fan_has_as_many_spokes_as_cells_and_an_open_one_has_one_more() {
        for fan in every_fan() {
            let expected = if fan.is_closed() { fan.cells() } else { fan.cells() + 1 };
            assert_eq!(fan.spokes(), expected, "{fan:?}");
            assert!(
                fan.spokes() <= VALENCE_MAX,
                "{fan:?} has at most as many spokes as edges"
            );
        }
    }

    #[test]
    fn the_spokes_of_a_cell_are_consecutive_and_wrap_in_a_closed_fan() {
        for fan in every_fan() {
            for cell in 0..fan.cells() {
                assert_eq!(fan.u_spoke(cell), cell);
                assert_eq!(fan.v_spoke(cell), (cell + 1) % fan.spokes(), "{fan:?}");
            }
            let last = fan.cells() - 1;
            // The v axis of the last cell is spoke 0 in a closed fan and the new last spoke in an open one.
            assert_eq!(fan.v_spoke(last), if fan.is_closed() { 0 } else { fan.cells() });
        }
    }

    #[test]
    fn the_neighbours_of_a_cell_share_its_spokes() {
        for fan in every_fan() {
            for cell in 0..fan.cells() {
                if fan.is_closed() || cell + 1 < fan.cells() {
                    // The next cell has the v axis of this cell as its u axis.
                    assert_eq!(fan.u_spoke(fan.next_cell(cell)), fan.v_spoke(cell), "{fan:?}");
                }
                if fan.is_closed() || cell > 0 {
                    assert_eq!(fan.v_spoke(fan.previous_cell(cell)), fan.u_spoke(cell), "{fan:?}");
                }
            }
        }
    }

    #[test]
    fn the_sharp_spokes_follow_the_kind() {
        for fan in every_fan() {
            let sharp: Vec<usize> = (0..fan.spokes()).filter(|&s| fan.is_sharp(s)).collect();
            let expected: Vec<usize> = match fan.kind() {
                VertexKind::Smooth => vec![],
                VertexKind::Dart => vec![0],
                // A corner ring has no sharp edge of the cage around it.
                VertexKind::Corner if fan.is_closed() => vec![],
                VertexKind::Crease | VertexKind::Corner | VertexKind::AutomaticCorner => vec![0, fan.cells()],
            };
            assert_eq!(sharp, expected, "{fan:?}");
            // Only the sharp spokes of an open fan are fixed.
            for spoke in 0..fan.spokes() {
                assert_eq!(fan.is_fixed(spoke), fan.is_sharp(spoke) && !fan.is_closed());
            }
        }
    }

    #[test]
    fn the_angle_is_a_full_turn_per_cycle_and_a_half_turn_per_sector() {
        for k in 3..=VALENCE_MAX {
            for kind in [VertexKind::Smooth, VertexKind::Dart] {
                let angle = FanShape::new(kind, k).angle().expect("a closed fan has an angle");
                assert!((angle * k as f64 - TAU).abs() < 1e-14, "{kind:?} {k}");
            }
        }
        for k in 2..VALENCE_MAX {
            let angle = FanShape::new(VertexKind::Crease, k)
                .angle()
                .expect("a crease sector has an angle");
            assert!((angle * k as f64 - PI).abs() < 1e-14, "crease {k}");
        }
        // Of the corner sectors only the one of three faces has an angle, a quarter turn.
        for k in 1..VALENCE_MAX {
            let fan = FanShape::new(VertexKind::Corner, k);
            match fan.angle() {
                Some(angle) => {
                    assert_eq!(k, CORNER_CAP_CELLS);
                    assert_eq!(angle, FRAC_PI_2);
                }
                None => assert!(!fan.has_cap(), "corner {k}"),
            }
        }
    }

    #[test]
    fn a_corner_ring_is_closed_without_sharp_spokes_without_an_angle_and_without_a_cap() {
        for k in 3..=VALENCE_MAX {
            let ring = FanShape::corner_ring(k).expect("a corner ring");
            let open = FanShape::new(VertexKind::Corner, k.min(VALENCE_MAX - 1));
            assert!(ring.is_closed() && !open.is_closed(), "{k}");
            assert_eq!((ring.cells(), ring.spokes()), (k, k));
            assert!(
                (0..k).all(|spoke| !ring.is_sharp(spoke) && !ring.is_fixed(spoke)),
                "{k}"
            );
            assert!(ring.angle().is_none() && ring.cosine().is_none() && !ring.has_cap() && !ring.is_regular());
            // The ring that wraps is another shape than the sector that starts and ends at sharp edges, even at three
            // cells, where the sector has a cap.
            assert_ne!(ring, FanShape::new(VertexKind::Corner, 3));
        }
        assert!(FanShape::corner_ring(2).is_none() && FanShape::corner_ring(VALENCE_MAX + 1).is_none());
        // The sector of three faces of the inner corner of an L keeps its cap.
        assert!(FanShape::new(VertexKind::Corner, CORNER_CAP_CELLS).has_cap());
    }

    #[test]
    fn the_cosine_of_the_regular_fans_is_zero() {
        // A quarter turn between the spokes: the neighbours of a spoke add up to zero, they are opposite.
        for fan in [
            FanShape::new(VertexKind::Smooth, 4),
            FanShape::new(VertexKind::Crease, 2),
            FanShape::new(VertexKind::Corner, CORNER_CAP_CELLS),
        ] {
            assert!(fan.cosine().expect("the fan has an angle").abs() < 1e-15, "{fan:?}");
        }
        assert!(FanShape::new(VertexKind::Corner, 2).cosine().is_none());
    }

    #[test]
    fn the_regular_fans_are_four_cells_two_at_a_crease_and_one_at_a_corner() {
        let regular: Vec<FanShape> = every_fan().into_iter().filter(|fan| fan.is_regular()).collect();
        assert_eq!(
            regular,
            vec![
                FanShape::new(VertexKind::Smooth, 4),
                FanShape::new(VertexKind::Crease, 2),
                FanShape::new(VertexKind::Corner, 1)
            ]
        );
    }

    #[test]
    #[should_panic(expected = "cells")]
    fn a_smooth_fan_of_two_cells_is_a_bug() {
        FanShape::new(VertexKind::Smooth, 2);
    }

    #[test]
    #[should_panic(expected = "cells")]
    fn a_crease_sector_with_more_spokes_than_edges_is_a_bug() {
        FanShape::new(VertexKind::Crease, VALENCE_MAX);
    }

    #[test]
    #[should_panic(expected = "no cell behind")]
    fn the_cell_behind_the_last_cell_of_an_open_fan_does_not_exist() {
        FanShape::new(VertexKind::Crease, 3).next_cell(2);
    }
}
