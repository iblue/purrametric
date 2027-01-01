//! Adaptive rows of a regular thickness tool. The two sheets share a
//! rectangular lattice, including every retained control on its border.

use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, Vec3, compare_parameters, compare_with_tolerance, larger_exact, smaller_exact,
};

use super::{Layer, Net, Patch, Row, SIDES, Stack};
use crate::grid::SAMPLES;

/// A cubic span uses four controls. Three retained controls on each
/// side of a deletion keep its first and last knot positions unchanged.
const ANCHORS: usize = 3;

/// Even on a plane, keep one editable interval per two full cubic
/// supports so that the spacing near the ends stays bounded.
const MAX_SPAN: usize = 2 * (ANCHORS + 1);

/// Limit the shift of a graph to one eighth of a final integration
/// sample spacing. Each axis receives half of this allowance. The old
/// and new splines may touch opposite sides of the same affine strip.
const STRIP_RADIUS: f64 = 1.0 / (8 * SAMPLES * 2 * 2) as f64;

impl Layer {
    /// Indices retained along one axis. A run can lose interior controls
    /// only when each line of both sheets lies in an affine strip. Extend
    /// each strip by intersecting the possible slopes through its first
    /// observation. Adjacent runs share their three untouched anchors.
    ///
    /// # Preconditions
    /// Axis 0 or 1. The sheets have the same ordered lateral coordinates.
    ///
    /// # Cost
    /// Linear in the control count. One pair of slope bounds per line.
    fn retained(&self, positions: &[Vec3], axis: usize) -> Vec<usize> {
        let height = self.count / self.width;
        let size = [self.width, height][axis];
        if size <= 2 * ANCHORS {
            return (0..size).collect();
        }
        let stride = [1, self.width][axis];
        let across = self.count / size;
        let basis = |line: usize| self.offset + (line / across) * self.count + (line % across) * [self.width, 1][axis];
        let mut slopes = vec![[0.0; 2]; 2 * across];
        let mut keep = Vec::with_capacity(size);
        let mut first = 0;
        while size - first > 2 * ANCHORS {
            let origin = first * stride;
            let mut end = first + 1;
            'extend: while end < size {
                let i = end * stride;
                let dx = positions[self.offset + i][axis] - positions[self.offset + origin][axis];
                match compare_with_tolerance(dx, 0.0, LINEAR_RESOLUTION) {
                    Comparison::Greater => {}
                    Comparison::Less | Comparison::Within => break,
                }
                for (line, bounds) in slopes.iter_mut().enumerate() {
                    let start = basis(line);
                    let dz = positions[start + i].z - positions[start + origin].z;
                    let lo = (dz - STRIP_RADIUS) / dx;
                    let hi = (dz + STRIP_RADIUS) / dx;
                    if end == first + 1 {
                        *bounds = [lo, hi];
                    } else {
                        bounds[0] = larger_exact(bounds[0], lo, "lower endpoint of the common slope interval");
                        bounds[1] = smaller_exact(bounds[1], hi, "upper endpoint of the common slope interval");
                        match compare_parameters(bounds[0] * dx, bounds[1] * dx) {
                            Comparison::Less => {}
                            Comparison::Within | Comparison::Greater => break 'extend,
                        }
                    }
                }
                end += 1;
            }
            if end - first > 2 * ANCHORS {
                keep.extend(first..first + ANCHORS);
                let from = first + ANCHORS - 1;
                first = end - ANCHORS;
                let length = first - from;
                let intervals = length.div_ceil(MAX_SPAN);
                for k in 1..intervals {
                    keep.push(from + Row::boundary(length, intervals, k));
                }
            } else {
                keep.push(first);
                first += 1;
            }
        }
        keep.extend(first..size);
        keep
    }

    /// A sparse pair of sheets, or None if no reduction fits the preview.
    /// Over each affected span the old and new cubic bases are nonnegative
    /// partitions of unity, so both graphs lie in the same affine strips
    /// at any common lateral coordinate. Blending across the other axis
    /// preserves that bound. Both axes retain the original outer extents.
    ///
    /// # Preconditions
    /// A single independent pair of graphs, with heights in layer units.
    ///
    /// # Cost
    /// Linear in control count. A new position buffer only on reduction.
    pub(super) fn reduced(&self, positions: &[Vec3]) -> Option<(Self, Vec<Vec3>)> {
        let x = self.retained(positions, 0);
        let y = self.retained(positions, 1);
        let count = x.len() * y.len();
        if count == self.count || Stack::quads(x.len(), y.len())? > Stack::CAPACITY {
            return None;
        }
        let mut sparse = Vec::with_capacity(2 * count);
        for side in [self.offset, self.offset + self.count] {
            for &j in &y {
                let row = side + j * self.width;
                sparse.extend(x.iter().map(|&i| positions[row + i]));
            }
        }
        Some((
            Self {
                offset: 0,
                count,
                width: x.len(),
                padding: self.padding,
            },
            sparse,
        ))
    }

    /// Close both sheets with a strip along each side.
    ///
    /// # Preconditions
    /// The layer's position indices are free in `net`.
    ///
    /// # Errors
    /// Returns None for an incompatible seam or a preview over budget.
    ///
    /// # Cost
    /// Linear storage, logarithmic seam lookup for each emitted quad.
    pub(super) fn attach(&self, net: &mut Net) -> Option<()> {
        let Self {
            offset, count, width, ..
        } = *self;
        let height = count / width;
        if Stack::quads(width, height)? > Stack::CAPACITY {
            return None;
        }
        for j in 0..height - 1 {
            for i in 0..width - 1 {
                let p = i + width * j + offset;
                let ids = [p, p + 1, p + width, p + width + 1];
                for (s, yes) in [i == 0, i + 2 == width, j == 0, j + 2 == height, true, true]
                    .into_iter()
                    .enumerate()
                {
                    if !yes {
                        continue;
                    }
                    let corners = SIDES[s].map(|v| ids[v % 4] + count * (v / 4));
                    net.add(corners.to_vec(), Patch::Wall(s), None).ok()?;
                }
            }
        }
        Some(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{domain::Domain, tests::bar};
    use pm_geometry::SurfaceEval;

    fn sheet(width: usize, height: usize, z: impl Fn(usize, usize, usize) -> f64) -> (Layer, Vec<Vec3>) {
        let count = width * height;
        let mut controls = Vec::with_capacity(2 * count);
        for side in 0..2 {
            for y in 0..height {
                for x in 0..width {
                    controls.push(Vec3::new(x as f64, y as f64, z(x, y, side)));
                }
            }
        }
        (
            Layer {
                offset: 0,
                count,
                width,
                padding: 1,
            },
            controls,
        )
    }

    #[test]
    fn broad_bilinear_sheets_fit_the_preview_without_changing_the_limit() {
        let level = |x: f64, y: f64| 0.02 * x + 0.03 * y + 0.0001 * x * y;
        let (original, p) = sheet(512, 256, |x, y, side| level(x as f64, y as f64) + 5.0 * side as f64);
        assert!(original.attach(&mut Net::default()).is_none());
        let (layer, controls) = original.reduced(&p).unwrap();
        assert!(layer.count < original.count / 32);
        for d in [0, 1] {
            let retained = original.retained(&p, d);
            assert!(retained.windows(2).all(|w| (1..=MAX_SPAN).contains(&(w[1] - w[0]))));
        }
        let (world, study) = bar();
        let domain = Domain::new(&world, &study).unwrap();
        let mut net = Net::default();
        layer.attach(&mut net).unwrap();
        let count = controls.len();
        let tool = net
            .finish(&domain.grid, controls.clone(), controls, &vec![false; count], false)
            .unwrap();
        let complex = tool
            .cage
            .compact_layout()
            .unwrap()
            .surface(&tool.cage.positions())
            .unwrap();
        assert!(complex.components()[0].closed);
        assert_eq!(complex.faces().len(), 6);
        let mut sheets = 0;
        for face in complex.faces() {
            let range = face.surface.knot_range();
            let at = |a, b| {
                let u = range.min.x + (range.max.x - range.min.x) * a;
                let v = range.min.y + (range.max.y - range.min.y) * b;
                face.surface.eval(u, v)
            };
            let mid = at(0.5, 0.5);
            if !(1.0..510.0).contains(&mid.x) || !(1.0..254.0).contains(&mid.y) {
                continue;
            }
            sheets += 1;
            for i in 0..=17 {
                for j in 0..=13 {
                    let p = at(i as f64 / 17., j as f64 / 13.);
                    let z = p.z - level(p.x, p.y);
                    assert!(z.abs() < 1e-10 || (z - 5.0).abs() < 1e-10, "{p:?}");
                }
            }
        }
        assert_eq!(sheets, 2);
    }

    #[test]
    fn a_local_rib_on_either_sheet_keeps_its_entire_cubic_support() {
        let (layer, p) = sheet(60, 48, |x, y, side| match (x, y, side) {
            (15, 30, 0) => -7.,
            (41, 12, 1) => 50.,
            _ => 5.0 * side as f64,
        });
        let (sparse, q) = layer.reduced(&p).unwrap();
        assert!(sparse.count < layer.count / 2);
        for (x, y) in [(15, 30), (41, 12)] {
            for j in y - ANCHORS..=y + ANCHORS {
                for i in x - ANCHORS..=x + ANCHORS {
                    let a = i + layer.width * j;
                    let b = q[..sparse.count].iter().position(|pos| pos == &p[a]).unwrap();
                    assert_eq!(q[b + sparse.count], p[a + layer.count]);
                }
            }
        }
    }

    #[test]
    fn a_sheet_with_no_redundant_rows_retains_all_controls() {
        let (layer, p) = sheet(40, 23, |x, y, side| (2 * side + (x + y) % 2) as f64);
        assert!(layer.reduced(&p).is_none());
    }
}
