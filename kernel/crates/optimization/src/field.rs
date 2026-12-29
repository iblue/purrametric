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

    /// Project onto a radial and angular subinterval of this sector.
    /// The two slopes bound its angular sides. If the nearest point of
    /// the radial strip misses the wedge, the active side supplies the
    /// minimizer after clamping its perpendicular foot to the segment.
    fn project(&self, p: Vec2, chords: [f64; 2], lo: Vec2, hi: Vec2) -> (Vec2, Vec2) {
        let x = p.dot(self.bisector);
        let y = p.dot(self.bisector.perpendicular());
        let k = self.slope;
        let [inner, outer] = chords;
        let width = outer - inner;
        let left = inner + width * lo.x;
        let right = inner + width * hi.x;
        let first = k * (2.0 * lo.y - 1.0);
        let last = k * (2.0 * hi.y - 1.0);
        let free = clamp_exact(x, left, right, "nearest point on the radial strip");
        let project_side = |slope: f64| {
            let foot = (x + slope * y) / (1.0 + slope * slope);
            let u = clamp_exact(foot, left, right, "nearest point on the angular side");
            (u, u * slope)
        };
        let (a, b) = match classify(y - first * free, LINEAR_RESOLUTION) {
            Comparison::Less => project_side(first),
            Comparison::Within => (free, first * free),
            Comparison::Greater => match classify(y - last * free, LINEAR_RESOLUTION) {
                Comparison::Greater => project_side(last),
                Comparison::Within => (free, last * free),
                Comparison::Less => (free, y),
            },
        };
        let t = match classify(k * a, LINEAR_RESOLUTION) {
            Comparison::Greater => 0.5 * (1.0 + b / (k * a)),
            // Both angular corners have the same nodal value at the pole.
            Comparison::Within | Comparison::Less => lo.y,
        };
        (Vec2::new(a - x, b - y), Vec2::new((a - inner) / width, t))
    }
}

/// One fitted element of the spatial index. In the Cartesian case the local
/// axis-aligned box already describes the entire element.
#[derive(Clone, Debug)]
struct Cell {
    cuts: Option<std::sync::Arc<[Box3]>>,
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
            cells.push(Cell {
                index,
                chords,
                cuts: system.cuts(index).cloned(),
            });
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
        let cell = &self.cells[index];
        let bounds = self.tree.bounds_of(index);
        let project = |lo: Vec3, hi: Vec3| {
            let interval = |i: usize| {
                let origin = bounds.min[i];
                let width = bounds.max[i] - origin;
                let start = origin + width * lo[i];
                let end = origin + width * hi[i];
                let value = clamp_exact(p[i], start, end, "nearest coordinate in occupied material");
                (value - p[i], (value - origin) / width)
            };
            let (dz, w) = interval(2);
            if self.grid.polar() {
                let sector = self.sectors[self.grid.coordinates(cell.index)[1]];
                let (delta, uv) = sector.project(p.xy(), cell.chords, lo.xy(), hi.xy());
                (delta.with_z(dz).length(), uv.with_z(w))
            } else {
                let (dx, u) = interval(0);
                let (dy, v) = interval(1);
                (Vec3::new(dx, dy, dz).length(), Vec3::new(u, v, w))
            }
        };
        let Some(parts) = &cell.cuts else {
            return project(Vec3::ZERO, Vec3::new(1.0, 1.0, 1.0));
        };
        let mut best = (f64::INFINITY, Vec3::ZERO);
        for part in parts.iter() {
            let candidate = project(Brick::fractions(part.min), Brick::fractions(part.max));
            match compare_with_tolerance(candidate.0, best.0, LINEAR_RESOLUTION) {
                Comparison::Less => best = candidate,
                Comparison::Greater | Comparison::Within => {}
            }
        }
        best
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Resolution, tests::bar};

    #[test]
    fn the_nearest_angular_side_can_end_at_either_radial_bound() {
        let sector = Sector {
            bisector: Vec2::X,
            slope: 1.0,
        };
        let project = |x, y| sector.project(Vec2::new(x, y), [0., 4.], Vec2::new(0.25, 0.5), Vec2::new(0.75, 1.));
        for (x, y, u, v) in [
            (0., -1., 0.25, 0.5),
            (2., 1., 0.5, 0.75),
            (1., 3., 0.5, 1.0),
            (2., 6., 0.75, 1.0),
            (-1., 1., 0.25, 1.0),
        ] {
            let (delta, at) = project(x, y);
            let nearest = Vec2::new(u * 4., u * 4. * (2. * v - 1.));
            assert!((at - Vec2::new(u, v)).length() < 1e-12);
            assert!((Vec2::new(x, y) + delta - nearest).length() < 1e-12);
        }
    }

    #[test]
    fn the_field_stops_at_the_cut_even_inside_the_parent_element() {
        let (world, study) = bar();
        let grid = Grid::new(world.body(study.source), Resolution::Automatic(0), &[]).unwrap();
        let mut displacement = vec![Vec3::ZERO; grid.node_count()];
        for (i, node) in grid.nodes(0).into_iter().enumerate() {
            if i % 2 == 1 {
                displacement[node] = Vec3::X;
            }
        }
        let one = Vec3::new(1.0, 1.0, 1.0);
        let half = Box3::new(-one, Vec3::new(0., 1., 1.));
        let fields = Fields {
            pitch: grid.pitch,
            stress: vec![0.0; grid.node_count()],
            cells: vec![Cell {
                index: 0,
                chords: [0.0; 2],
                cuts: Some(vec![half].into()),
            }],
            tree: BoxTree::new(vec![Box3::new(Vec3::ZERO, one)]),
            sectors: vec![],
            displacement,
            grid,
        };
        let at = |v| fields.at(fields.grid.frame.global(one * v)).displacement;
        assert!((at(0.25) - 0.25).abs() < 1e-12);
        assert!((at(0.75) - 0.5).abs() < 1e-12);
    }
}
