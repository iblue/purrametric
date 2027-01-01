//! Subdivision of the Cartesian intervals that meet undersampled Face selections.
//! A cut traverses the whole mesh, so each brick still has only conforming neighbours.
//! Intervals of equal bisection depth share their element stiffness.

use std::{array, collections::BTreeMap, sync::Arc};

use pm_numerics::{
    Box3, Comparison, LINEAR_RESOLUTION, MIN_FEATURE_FACTOR, classify, compare_with_tolerance, part_bound,
};

use super::{Grid, MAX_CELLS, RADIAL_TEMPLATES, SAMPLES};
/// Reserve room for the narrow intervals at both ends of each axis
/// and at the selected interfaces, up to four times the interior count.
const INTERIOR: usize = MAX_CELLS / 4;
use crate::Failure;

/// At most an eightfold reduction in pitch at small interfaces. This limits
/// both the aspect ratio and the contrast in local element stiffness.
const DEPTH: usize = 3;
/// Width of a nominal interval in units of the finest permitted bisection.
/// A grade of n intervals has width n * TICKS before further subdivision.
const TICKS: usize = 1 << DEPTH;

/// The ordered coordinates of an axis and the tick width of each open interval.
#[derive(Clone, Debug)]
struct Partition {
    coordinates: Vec<f64>,
    widths: Vec<usize>,
}

/// Nonuniform intervals and one stiffness template ID per cell, in order of first use.
#[derive(Clone, Debug)]
pub(super) struct Refinement {
    axes: [Partition; 3],
    pub(super) templates: Vec<usize>,
}

/// Include touching intervals on both sides of a Face coincident with a grid line.
fn touches(a: f64, b: f64, lo: f64, hi: f64) -> bool {
    let before = |x, y| match compare_with_tolerance(x, y, LINEAR_RESOLUTION) {
        Comparison::Less => true,
        Comparison::Within | Comparison::Greater => false,
    };
    !before(b, lo) && !before(hi, a)
}

impl Grid {
    pub(crate) fn at(&self, axis: usize, i: usize) -> f64 {
        match &self.refinement {
            Some(data) => data.axes[axis].coordinates[i],
            None => part_bound(self.lower[axis], self.upper[axis], self.n[axis], i),
        }
    }

    /// Uniform depth intervals preserve physical volume ratios when
    /// fitting layers, including after bisecting every interval of an axis.
    pub(crate) fn uniform_axis(&self, axis: usize) -> bool {
        self.refinement.as_ref().is_none_or(|r| {
            let widths = &r.axes[axis].widths;
            widths.iter().all(|&d| d == widths[0])
        })
    }

    fn partition(&self, axis: usize, boxes: &[Box3], narrow: bool) -> Partition {
        let n = self.n[axis];
        let mut bisect = vec![false; n];
        for i in 0..n {
            let a = self.at(axis, i);
            let b = self.at(axis, i + 1);
            if boxes.iter().any(|bounds| {
                let span = bounds.max[axis] - bounds.min[axis];
                let thin = match compare_with_tolerance(span, b - a, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => true,
                    Comparison::Greater => false,
                };
                (!narrow || thin) && touches(a, b, bounds.min[axis], bounds.max[axis])
            }) {
                bisect[i] = true;
                if self.mirror[axis] {
                    bisect[n - i - 1] = true;
                }
            }
        }
        let mut coordinates = vec![self.lower[axis]];
        let mut widths = Vec::with_capacity(n);
        for (i, &divide) in bisect.iter().enumerate() {
            let width = self.refinement.as_ref().map_or(TICKS, |data| data.axes[axis].widths[i]);
            let (a, b) = (self.at(axis, i), self.at(axis, i + 1));
            let smallest = LINEAR_RESOLUTION * MIN_FEATURE_FACTOR;
            let resolved = match classify((b - a) * 0.5, smallest) {
                Comparison::Less | Comparison::Within => false,
                Comparison::Greater => true,
            };
            if divide && width.is_multiple_of(2) && resolved {
                widths.extend([width / 2; 2]);
                coordinates.push(part_bound(a, b, 2, 1));
            } else {
                widths.push(width);
            }
            coordinates.push(b);
        }
        Partition { coordinates, widths }
    }

    /// Refines the union of the selected boxes in local coordinates and their mirror images.
    /// The new dimensions are checked before any cell array is allocated.
    pub(crate) fn refine(&mut self, boxes: &[Box3], resolution: crate::Resolution) -> Result<(), Failure> {
        if self.polar() {
            return Err(Failure::Resolution);
        }
        // Automatic meshes refine all axes together. For a prescribed
        // volume retain the requested spacing in the broad dimensions
        // while a narrower interval still admits a split.
        let split = |narrow| array::from_fn::<_, 3, _>(|i| self.partition(i, boxes, narrow));
        let narrow = matches!(resolution, crate::Resolution::Volume(_));
        let mut axes = split(narrow);
        if narrow && axes.iter().zip(self.n).all(|(p, n)| p.widths.len() == n) {
            axes = split(false);
        }
        let n = array::from_fn(|i| axes[i].widths.len());
        if n == self.n || n.into_iter().fold(1usize, usize::saturating_mul) > MAX_CELLS {
            return Err(Failure::Resolution);
        }
        // Every build layer must admit the support relation. The smallest layer
        // supplies a conservative common distance when the axis was subdivided.
        if let Some(print) = self.support.as_mut() {
            let smallest = |axis: &Partition| axis.widths.iter().min().copied().expect("a grid has intervals");
            let old = self.refinement.as_ref().map_or(TICKS, |r| smallest(&r.axes[2]));
            let new = smallest(&axes[2]);
            print.reach *= new as f64 / old as f64;
        }
        self.install(axes, n);
        Ok(())
    }

    /// The displacement lattice can use one element per voxel until
    /// either the volume allocation or the polar templates are exhausted.
    pub(crate) fn needs_grading(&self) -> bool {
        self.count() > MAX_CELLS || self.polar() && self.n[0] * self.n[1] > RADIAL_TEMPLATES
    }

    /// An element is supported on at most one slice word in each direction.
    /// Keep a full-resolution row against each selected interface and the
    /// bounds. Double the interval length towards the interior, pairing
    /// the intervals about the midpoint of each gap.
    pub(crate) fn grade(&mut self, boxes: &[Box3]) -> Result<(), Failure> {
        let mut step = 1;
        while step < SAMPLES
            && (self.n.map(|n| n.div_ceil(step)).into_iter().product::<usize>() > INTERIOR
                || self.polar() && self.n[0].div_ceil(step) * self.n[1].div_ceil(step) > RADIAL_TEMPLATES)
        {
            step *= 2;
        }
        if self.polar() {
            let multiple = self.sectors * if self.mirror[0] || self.mirror[1] { 2 } else { 1 };
            let [r, t, z] = self.n;
            self.n = [
                r.div_ceil(step),
                t.div_ceil(step * multiple).max(super::MIN_PER_SECTOR) * multiple,
                z.div_ceil(step),
            ];
            if let Some(print) = self.support.as_mut() {
                print.reach *= z as f64 / self.n[2] as f64;
            }
            if self.needs_grading() {
                return Err(Failure::Resolution);
            }
            return Ok(());
        }
        let axes = array::from_fn(|a| self.graded_axis(a, step, boxes));
        let n = array::from_fn(|a| axes[a].widths.len());
        if n.into_iter().fold(1usize, usize::saturating_mul) > MAX_CELLS {
            return Err(Failure::Resolution);
        }
        self.install(axes, n);
        Ok(())
    }

    /// Pair interior intervals across a uniform Cartesian grid. The map on each axis
    /// identifies the containing interval for every fine cell. A complete cubic
    /// support must fit along each axis even at twice the pitch.
    pub(crate) fn paired(&self) -> Option<(Self, [Vec<usize>; 3])> {
        const PAIR: usize = 2;
        const CUBIC_SUPPORT: usize = 4;
        if self.polar() || !self.uniform() || self.n.into_iter().any(|n| n < PAIR * CUBIC_SUPPORT) {
            return None;
        }
        let axes = array::from_fn(|axis| {
            let n = self.n[axis];
            // Keep the outside intervals single unless both halves of
            // an odd axis pair exactly up to the single central interval.
            let keep_ends = n.is_multiple_of(2) || !(n / 2).is_multiple_of(PAIR);
            let ends = [0, n - 1];
            let fixed = if keep_ends { &ends[..] } else { &[] };
            self.group_intervals(axis, PAIR, fixed.iter().copied())
        });
        Some(self.control_grid(axes))
    }

    /// Put the original plane back inside each marked pair and its
    /// reflected image. Other intervals keep both of their end planes.
    /// Returns none when none of the marks lies on a pair.
    ///
    /// # Preconditions
    /// `self` is a control grid over `fine`, with one mark per control interval.
    ///
    /// # Cost
    /// One scan over the axes and a new template index per resulting cell.
    pub(crate) fn split_pairs(&self, fine: &Self, split: &[Vec<bool>; 3]) -> Option<(Self, [Vec<usize>; 3])> {
        let prior = &self.refinement.as_ref().expect("a control grid has a partition").axes;
        let axes = array::from_fn(|axis| {
            let mut cursor = 0;
            let mut widths = Vec::new();
            let mut coordinates = vec![fine.at(axis, 0)];
            for (i, &width) in prior[axis].widths.iter().enumerate() {
                let reflected = self.n[axis] - i - 1;
                let divide = width > TICKS && (split[axis][i] || self.mirror[axis] && split[axis][reflected]);
                let copies = if divide { 2 } else { 1 };
                for _ in 0..copies {
                    let part = width / copies;
                    cursor += part / TICKS;
                    widths.push(part);
                    coordinates.push(fine.at(axis, cursor));
                }
            }
            Partition { coordinates, widths }
        });
        (axes.each_ref().map(|axis| axis.widths.len()) != self.n).then(|| fine.control_grid(axes))
    }

    /// A Cartesian control grid and the containing interval of every sample along each axis.
    fn control_grid(&self, axes: [Partition; 3]) -> (Self, [Vec<usize>; 3]) {
        let map = axes.each_ref().map(|p| {
            p.widths
                .iter()
                .enumerate()
                .flat_map(|(i, &w)| std::iter::repeat_n(i, w / TICKS))
                .collect()
        });
        let mut paired = self.clone();
        let n = axes.each_ref().map(|p| p.widths.len());
        paired.install(axes, n);
        (paired, map)
    }

    fn graded_axis(&self, axis: usize, step: usize, boxes: &[Box3]) -> Partition {
        let n = self.n[axis];
        let mut fixed = vec![false; n];
        fixed[0] = true;
        fixed[n - 1] = true;
        for i in 0..n {
            let lo = self.at(axis, i);
            let hi = self.at(axis, i + 1);
            if boxes
                .iter()
                .any(|b| [b.min[axis], b.max[axis]].iter().any(|&p| touches(lo, hi, p, p)))
            {
                fixed[i] = true;
                if self.mirror[axis] {
                    fixed[n - 1 - i] = true;
                }
            }
        }
        self.group_intervals(axis, step, (0..n).filter(|&i| fixed[i]))
    }

    /// Grow symmetric groups in the gaps between successive fixed intervals.
    /// The sentinel closes the last gap even if the last interval can grow.
    fn group_intervals(&self, axis: usize, step: usize, fixed: impl Iterator<Item = usize>) -> Partition {
        let n = self.n[axis];
        let mut widths = Vec::new();
        let mut start = 0;
        for i in fixed.chain([n]) {
            let mut gap = i - start;
            let left = widths.len();
            let mut width = 2;
            while gap >= 2 * width {
                widths.push(width);
                gap -= 2 * width;
                width = (2 * width).min(step);
            }
            let right = widths.len();
            if gap > width {
                let half = gap / 2;
                widths.push(half);
                if !gap.is_multiple_of(2) {
                    widths.push(1);
                }
                widths.push(half);
            } else if gap > 0 {
                widths.push(gap);
            }
            for j in (left..right).rev() {
                widths.push(widths[j]);
            }
            if i < n {
                widths.push(1);
            }
            start = i + 1;
        }
        let mut coordinates = vec![self.at(axis, 0)];
        let mut cursor = 0;
        for &advance in &widths {
            cursor += advance;
            coordinates.push(self.at(axis, cursor));
        }
        for width in &mut widths {
            *width *= TICKS;
        }
        Partition { coordinates, widths }
    }

    /// Intern equal shapes in enumeration order. The keys are tick widths
    /// shared by graded intervals and local bisections.
    fn install(&mut self, axes: [Partition; 3], n: [usize; 3]) {
        self.n = n;
        let mut classes = BTreeMap::new();
        let templates = (0..self.count())
            .map(|i| {
                let p = self.coordinates(i);
                let shape: [usize; 3] = array::from_fn(|j| axes[j].widths[p[j]]);
                let next = classes.len();
                *classes.entry(shape).or_insert(next)
            })
            .collect();
        self.refinement = Some(Arc::new(Refinement { axes, templates }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Resolution, tests::bar};
    use pm_numerics::Vec3;

    #[test]
    fn pairing_preserves_reflections_and_every_original_interval() {
        let (world, study) = bar();
        let mut fine = Grid::new(world.body(study.source), study.resolution, &[]).unwrap();
        assert!(fine.paired().is_none());
        for n in 8..=15 {
            fine.n = [n; 3];
            let (paired, map) = fine.paired().unwrap();
            assert!(paired.paired().is_none());
            for (a, cells) in map.iter().enumerate() {
                assert_eq!(cells.len(), n);
                for (i, &j) in cells.iter().enumerate() {
                    assert_eq!(j + cells[n - 1 - i] + 1, paired.n[a]);
                    assert!(paired.at(a, j) <= fine.at(a, i));
                    assert!(fine.at(a, i + 1) <= paired.at(a, j + 1));
                }
                for j in 0..paired.n[a] {
                    assert!((1..=2).contains(&cells.iter().filter(|&&c| c == j).count()));
                }
            }
        }
    }

    #[test]
    fn splitting_a_pair_preserves_remote_spans_and_reflects_only_on_constraint_axes() {
        let (world, study) = bar();
        let mut fine = Grid::new(world.body(study.source), study.resolution, &[]).unwrap();
        fine.n = [12; 3];
        fine.mirror = [true, false, false];
        let (coarse, before) = fine.paired().unwrap();
        let mut split = coarse.n.map(|n| vec![false; n]);
        split[0][0] = true;
        assert!(coarse.split_pairs(&fine, &split).is_none());
        split[0][1] = true;
        split[1][1] = true;
        let (grid, after) = coarse.split_pairs(&fine, &split).unwrap();
        assert_eq!(grid.n, [9, 8, 7]);
        assert_eq!(after[2], before[2]);
        for axis in 0..3 {
            for i in 0..fine.n[axis] - 1 {
                let expected =
                    before[axis][i] != before[axis][i + 1] || i == 1 && axis != 2 || i == fine.n[axis] - 3 && axis == 0;
                let j = after[axis][i + 1];
                assert_eq!(j != after[axis][i], expected);
                if expected {
                    assert_eq!(grid.at(axis, j), fine.at(axis, i + 1));
                }
            }
        }
    }

    #[test]
    fn grading_and_local_bisection_share_templates_only_for_equal_bricks() {
        let (world, study) = bar();
        let mut grid = Grid::new(world.body(study.source), Resolution::Volume(1.0), &[]).unwrap();
        let axes = array::from_fn(|a| grid.graded_axis(a, 4, &[]));
        let n = array::from_fn(|a| axes[a].widths.len());
        grid.install(axes, n);
        let seat = Box3::new(Vec3::new(0.0, -2.0, -2.0), Vec3::new(0.0, 2.0, 2.0));
        grid.refine(&[seat], Resolution::Volume(1.0)).unwrap();
        assert_eq!(grid.n, [n[0] + 1, n[1], n[2]]);
        assert_eq!(grid.at(0, 1), 0.5);
        assert_eq!(grid.template(0), grid.template(1));
        assert_ne!(grid.template(0), grid.template(2));
        let mut shapes = BTreeMap::new();
        for i in 0..grid.count() {
            let p = grid.coordinates(i);
            let shape: [f64; 3] = array::from_fn(|a| grid.at(a, p[a] + 1) - grid.at(a, p[a]));
            if let Some(other) = shapes.insert(grid.template(i), shape) {
                assert_eq!(shape, other);
            }
        }
    }
}
