//! Recover display stresses by lumped projection, then evaluate the same trilinear
//! shape functions as the solid elements. A point on a faired Surface can be outside
//! the FE mesh. It receives the field at the closest point of the occupied elements.

use pm_numerics::{
    Box3, BoxTree, Comparison, LINEAR_RESOLUTION, Vec2, Vec3, clamp_exact, classify, compare_with_tolerance,
};

use crate::domain::Domain;
use crate::element::Brick;
use crate::grid::Grid;
use crate::structure::{Response, Structure};

/// Values on the deformed structure, in mm and MPa.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Sample {
    /// Length of the interpolated displacement vector.
    pub displacement: f64,
    /// Recovered equivalent stress.
    pub stress: f64,
}

/// In the plane of a polar cell, the two chords are normal to the
/// bisector. The wedge is bounded by the lines y = ± slope · x.
#[derive(Clone, Copy, Debug)]
struct Sector {
    bisector: Vec2,
    slope: f64,
}

impl Sector {
    /// The two outer corners of the first radial layer are distinct and
    /// span at most a right angle, so their sum gives the bisector.
    fn new(grid: &Grid, y: usize) -> Self {
        let nodes = grid.nodes(grid.index([0, y, 0]));
        let [a, b] = [nodes[1], nodes[3]].map(|i| grid.local_position(i).xy());
        let bisector = (a + b).normalized().expect("a sector spans less than a half-circle");
        let slope = b.dot(bisector.perpendicular()) / b.dot(bisector);
        Self { bisector, slope }
    }

    /// The orthogonal projection onto a trapezoid. For a fixed x take the
    /// nearest y. The resulting squared distance is convex and quadratic on
    /// either side of |y| = slope · x, so its minimizer clips to the two chords.
    fn project(&self, p: Vec2, chords: [f64; 2]) -> (Vec2, Vec2) {
        let x = p.dot(self.bisector);
        let y = p.dot(self.bisector.perpendicular());
        let k = self.slope;
        let free = match classify(y.abs() - k * x, LINEAR_RESOLUTION) {
            Comparison::Greater => (x + k * y.abs()) / (1.0 + k * k),
            Comparison::Within | Comparison::Less => x,
        };
        let [inner, outer] = chords;
        let a = clamp_exact(free, inner, outer, "nearest point between the two chords");
        let half = k * a;
        let b = clamp_exact(y, -half, half, "nearest point on the chord");
        let t = match classify(half, LINEAR_RESOLUTION) {
            Comparison::Greater => 0.5 * (1.0 + b / half),
            // Both angular corners have the same nodal value at the pole.
            Comparison::Within | Comparison::Less => 0.5,
        };
        let delta = Vec2::new(a - x, b - y);
        (delta, Vec2::new((a - inner) / (outer - inner), t))
    }
}

/// One fitted element of the spatial index. In the Cartesian case the local
/// axis-aligned box already describes the entire element.
#[derive(Clone, Copy, Debug)]
struct Cell {
    index: usize,
    chords: [f64; 2],
}

/// Fields of the accepted elements. The displacement vector is continuous at shared
/// nodes. Equivalent stresses are averaged with shape and volume weights there.
/// Stress limits use the separate, unaveraged integration point maximum.
#[derive(Clone, Debug)]
pub struct Fields {
    /// Target voxel edge length, in mm.
    pub pitch: f64,
    grid: Grid,
    cells: Vec<Cell>,
    sectors: Vec<Sector>,
    tree: BoxTree,
    displacement: Vec<Vec3>,
    stress: Vec<f64>,
}

impl Fields {
    pub(crate) fn new(domain: &Domain, material: &[bool], system: &Structure, response: &Response) -> Self {
        let grid = &domain.grid;
        let sectors: Vec<_> = if grid.polar() {
            (0..grid.n[1]).map(|y| Sector::new(grid, y)).collect()
        } else {
            Vec::new()
        };
        let nodes: Vec<_> = (0..domain.nodes.len()).map(|i| grid.local_position(i)).collect();
        let mut cells = Vec::new();
        let mut boxes = Vec::new();
        for (index, &present) in material.iter().enumerate() {
            if !present {
                continue;
            }
            let points = grid.nodes(index).map(|id| nodes[id]);
            let chords = if grid.polar() {
                let axis = sectors[grid.coordinates(index)[1]].bisector;
                [points[0], points[1]].map(|p| p.xy().dot(axis))
            } else {
                [0.0; 2]
            };
            cells.push(Cell { index, chords });
            boxes.push(Box3::from_points(points));
        }
        let tree = BoxTree::new(boxes);
        Self {
            pitch: grid.pitch,
            grid: grid.clone(),
            cells,
            sectors,
            tree,
            displacement: response.displacement.clone(),
            stress: system.recover(material, response),
        }
    }

    /// The distance and natural coordinates of the closest point on one element.
    fn project(&self, index: usize, p: Vec3) -> (f64, Vec3) {
        let cell = self.cells[index];
        let bounds = self.tree.bounds_of(index);
        let interval = |i: usize| {
            let (lo, hi) = (bounds.min[i], bounds.max[i]);
            let value = clamp_exact(p[i], lo, hi, "nearest coordinate on the element interval");
            (value - p[i], (value - lo) / (hi - lo))
        };
        let (dz, w) = interval(2);
        if self.grid.polar() {
            let sector = self.sectors[self.grid.coordinates(cell.index)[1]];
            let (delta, uv) = sector.project(p.xy(), cell.chords);
            (delta.with_z(dz).length(), uv.with_z(w))
        } else {
            let (dx, u) = interval(0);
            let (dy, v) = interval(1);
            (Vec3::new(dx, dy, dz).length(), Vec3::new(u, v, w))
        }
    }

    /// Evaluates the fields on the nearest point of the structural mesh.
    ///
    /// # Parameters
    /// - `point` is a point of the reconstructed Body in World coordinates.
    ///
    /// # Returns
    /// The magnitude of the interpolated motion and the equivalent stress in the
    /// nearest element. At equal distance within resolution the first grid cell wins.
    ///
    /// # Preconditions
    /// The point is finite and in model space.
    ///
    /// # Cost
    /// A spatial query, usually O(log occupied cells). No allocation.
    ///
    /// # Examples
    /// ```
    /// # use pm_optimization::Fields;
    /// # use pm_numerics::Vec3;
    /// fn stress_at_origin(fields: &Fields) -> f64 { fields.at(Vec3::ZERO).stress }
    /// ```
    pub fn at(&self, point: Vec3) -> Sample {
        assert!(point.is_finite(), "a field sample has finite coordinates");
        let p = self.grid.frame.local(point);
        let mut best = None;
        self.tree.visit_near(p, f64::INFINITY, |index| {
            let (distance, location) = self.project(index, p);
            let take = best.is_none_or(
                |(d, i, _)| match compare_with_tolerance(distance, d, LINEAR_RESOLUTION) {
                    Comparison::Less => true,
                    Comparison::Greater => false,
                    Comparison::Within => index < i,
                },
            );
            if take {
                best = Some((distance, index, location));
            }
            best.expect("the first visited cell gives a candidate").0 + LINEAR_RESOLUTION
        });
        let (_, index, location) = best.expect("a solved design occupies at least one cell");
        let nodes = self.grid.nodes(self.cells[index].index);
        let mut motion = Vec3::ZERO;
        let mut stress = 0.0;
        for (node, w) in nodes.into_iter().zip(Brick::weights(location)) {
            motion = motion + self.displacement[node] * w;
            stress += self.stress[node] * w;
        }
        Sample {
            displacement: motion.length(),
            stress,
        }
    }
}
