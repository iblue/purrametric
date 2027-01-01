//! Ordered material intervals of a Cartesian projection. Thin interruptions
//! introduced by whole-cell transfers can be fitted with a common interval
//! when the underlying level field and the surrounding columns agree.

use pm_numerics::{Comparison, MEASURE_ACCURACY, classify};

use super::{Chart, Design, Domain, STRIDE, WIDE_STRIDE};

/// Position of the interface between unit material and void.
const LEVEL: f64 = 0.5;

/// Half-open depth intervals of each projected column. Consecutive offsets
/// delimit the run list. Runs stay ordered and disjoint. At separate
/// tips a missing wall can continue from the adjacent columns.
#[derive(Clone)]
pub(super) struct Columns {
    offsets: Vec<usize>,
    intervals: Vec<[f64; 2]>,
    pub(super) bands: usize,
    /// Common lateral sampling interval, in projected columns.
    pub(super) stride: usize,
}

/// The solver's accepted material and the continuous field that preceded
/// the discrete exchanges. The projection groups cells in increasing depth.
struct Samples<'a> {
    chart: &'a Chart,
    domain: &'a Domain,
    design: &'a Design,
    stride: usize,
}

impl Samples<'_> {
    fn index(&self, column: usize, z: usize) -> usize {
        self.chart.frame.index(&self.domain.grid, column, z)
    }

    fn occupied(&self, column: usize, z: usize) -> bool {
        self.design.material[self.index(column, z)]
    }

    /// A narrow channel can persist across a full transverse control span
    /// on both sides even when the continuous level field misses it.
    fn channel(&self, column: usize, lo: usize, hi: usize) -> bool {
        let follows = |side: usize| {
            let mut j = column;
            for _ in 0..self.stride {
                let Some(next) = self.chart.frame.neighbors(j)[side] else {
                    return false;
                };
                if !self.occupied(next, lo - 1) || !self.occupied(next, hi) || (lo..hi).any(|z| self.occupied(next, z))
                {
                    return false;
                }
                j = next;
            }
            true
        };
        (0..super::super::SIDES_2D).all(follows)
    }

    /// A negative sample between two positive runs establishes two true
    /// interface crossings. Preserve unresolved samples at the threshold.
    fn separated(&self, column: usize, [a, b]: [usize; 2], [c, d]: [usize; 2]) -> bool {
        // Two full control intervals can resolve both sides independently.
        if c - b >= 2 * self.stride {
            return true;
        }
        let sign = |z| classify(self.design.field()[self.index(column, z)] - LEVEL, MEASURE_ACCURACY);
        let wet = |z| match sign(z) {
            Comparison::Greater | Comparison::Within => true,
            Comparison::Less => false,
        };
        let dry = |z| match sign(z) {
            Comparison::Greater => false,
            Comparison::Less | Comparison::Within => true,
        };
        ((a..b).any(wet) && (b..c).any(dry) && (c..d).any(wet)) || self.channel(column, b, c)
    }

    /// At the end of one wall, duplicating the remaining observation
    /// across all bands would draw the other wall across the opening.
    /// Continue only their shared depth interval from face neighbors
    /// that also contain the observed wall and a resolved gap. Conflicting
    /// sides or disjoint observations have empty intersection.
    fn opposite(&self, column: usize, adjacent: &mut Vec<[usize; 2]>) -> Option<[usize; 2]> {
        let [lo, hi] = self.chart.spans[column].ends;
        let reach = 2 * self.stride;
        if hi - lo > reach || !(lo..hi).all(|z| self.occupied(column, z)) {
            return None;
        }
        let mut left = 0;
        let mut right = self.chart.frame.count[2];
        let mut found = false;
        for j in self.chart.frame.neighbors(column).into_iter().flatten() {
            self.collect(j, adjacent, false);
            let Some(k) = adjacent.iter().position(|&[a, b]| a < hi && b > lo) else {
                continue;
            };
            // Several overlapping walls leave the correspondence ambiguous.
            if adjacent.get(k + 1).is_some_and(|r| r[0] < hi) {
                continue;
            }
            let lower = k.checked_sub(1).map(|p| adjacent[p]).filter(|r| r[1] + reach <= lo);
            let upper = adjacent.get(k + 1).copied().filter(|r| hi + reach <= r[0]);
            for [a, b] in lower.into_iter().chain(upper) {
                found = true;
                left = left.max(a);
                right = right.min(b);
            }
        }
        if !found
            || left >= right
            || (left.min(lo)..right.max(hi)).any(|z| {
                let i = self.index(column, z);
                !self.domain.inside[i] || self.domain.required[i] || self.domain.excluded[i]
            })
        {
            return None;
        }
        // Centre the extension symmetrically. Keep a single extra
        // layer if the two widths have different parity.
        let trim = (right - left).saturating_sub(hi - lo) / 2;
        Some([left + trim, right - trim])
    }

    /// The final cut applies every reflected source and exclusion. A
    /// paired chart can have only the reflection along its depth axis.
    fn cut(&self, column: usize, z: usize) -> bool {
        let i = self.index(column, z);
        let mut cut = !self.domain.inside[i];
        let side = self.chart.frame.side(super::super::SIDES_2D);
        self.domain
            .grid
            .side_images(i, side, |(j, _)| cut |= !self.domain.inside[j]);
        cut
    }

    fn collect(&self, i: usize, runs: &mut Vec<[usize; 2]>, recut: bool) {
        runs.clear();
        let col = self.chart.spans[i];
        if !col.present() {
            return;
        }
        if self.chart.bands == 1 {
            runs.push(col.ends);
            return;
        }
        let [lo, hi] = col.ends;
        let mut z = lo;
        while z < hi {
            if !self.occupied(i, z) {
                z += 1;
                continue;
            }
            let start = z;
            while z < hi && self.occupied(i, z) {
                z += 1;
            }
            // The final stock intersection cuts these gaps exactly. A
            // continuation through removed stock supplies uninterrupted
            // observations to the cubic fit on either side of the cut.
            if recut
                && let Some(previous) = runs.last_mut()
                && (previous[1]..start).all(|s| self.cut(i, s))
            {
                previous[1] = z;
            } else {
                runs.push([start, z]);
            }
        }
    }
}

/// Width and twice the first moment of occupied layers in a group. Integer
/// accumulation makes opposite column orders equivalent under reflection.
#[derive(Default)]
struct Moment {
    width: u64,
    twice: u64,
}

impl Moment {
    fn include(&mut self, [a, b]: [usize; 2]) {
        let w = (b - a) as u64;
        self.width += w;
        self.twice += w * (a + b) as u64;
    }

    fn interval(&self) -> [f64; 2] {
        let mid = self.twice as f64 / (2 * self.width) as f64;
        let half = self.width as f64 * 0.5;
        [mid - half, mid + half]
    }
}

impl Columns {
    /// Each run retains both endpoints. With `recut`, a gap entirely
    /// inside a stock cut is spanned by the fit. Compact fitting can
    /// combine further runs only in an unprotected column.
    ///
    /// # Preconditions
    /// The chart comes from this design and domain. Compact fitting
    /// requires the sampled continuous field. A recut requires the final
    /// stock intersection and exclusion tools, including all images.
    ///
    /// # Cost
    /// Linear in the cell count. One offset per column and two heights per
    /// retained run, plus a reusable buffer for the deepest run list.
    pub(super) fn new(chart: &Chart, domain: &Domain, design: &Design, compact: bool, recut: bool) -> Self {
        let stride = if compact && domain.grid.uniform() && chart.crowded() {
            WIDE_STRIDE
        } else {
            STRIDE
        };
        let samples = Samples {
            chart,
            domain,
            design,
            stride,
        };
        let mut offsets = Vec::with_capacity(chart.spans.len() + 1);
        let mut intervals = Vec::new();
        let mut runs = Vec::with_capacity(chart.bands);
        let mut adjacent = Vec::new();
        let mut max = 1;
        for i in 0..chart.spans.len() {
            let start = intervals.len();
            offsets.push(start);
            samples.collect(i, &mut runs, recut);
            if chart.opposing
                && runs.len() == 1
                && let Some(other) = samples.opposite(i, &mut adjacent)
            {
                if other[0] < runs[0][0] {
                    runs.insert(0, other);
                } else {
                    runs.push(other);
                }
            }
            let [lo, hi] = chart.spans[i].ends;
            let fit = compact
                && runs.len() > 2
                && !(lo..hi).any(|z| {
                    let j = samples.index(i, z);
                    domain.required[j] || domain.excluded[j]
                });
            let mut moment = Moment::default();
            for (k, &run) in runs.iter().enumerate() {
                moment.include(run);
                if fit
                    && let Some(&next) = runs.get(k + 1)
                    && !samples.separated(i, run, next)
                {
                    continue;
                }
                intervals.push(moment.interval());
                moment = Moment::default();
            }
            max = max.max(intervals.len() - start);
        }
        offsets.push(intervals.len());
        let bands = if max == 1 { 1 } else { max.next_multiple_of(2) };
        Self {
            offsets,
            intervals,
            bands,
            stride,
        }
    }

    /// Raise free ends of thin printed webs and count the added cells.
    /// Returns None outside a uniform block print without exclusions or
    /// if no column can grow without touching a stock plane.
    ///
    /// # Preconditions
    /// These intervals belong to this chart and domain. The callback
    /// gives a rise in layers for each column index and upper endpoint.
    ///
    /// # Cost
    /// One scan of the exclusions and one of the footprint. One copy of
    /// the intervals if any change.
    pub(super) fn raised(
        &self,
        chart: &Chart,
        domain: &Domain,
        rise: impl Fn(usize, usize) -> usize,
    ) -> Option<(Self, usize)> {
        if !chart.refine || domain.grid.support.is_none() || !domain.grid.block || domain.excluded.iter().any(|&v| v) {
            return None;
        }
        let mut raised = None;
        let mut count = 0;
        for (i, span) in chart.spans.iter().enumerate() {
            let [_, hi] = span.ends;
            if !span.present() || span.locked[1] || hi > super::FIT_REACH {
                continue;
            }
            if domain.required[chart.frame.index(&domain.grid, i, hi - 1)] {
                continue;
            }
            let layers = rise(i, hi);
            if layers == 0 || layers >= chart.frame.count[2] - hi {
                continue;
            }
            let columns = raised.get_or_insert_with(|| self.clone());
            columns.intervals[self.offsets[i]][1] += layers as f64;
            count += layers;
        }
        Some((raised?, count))
    }

    /// Inward velocity for each free endpoint, in layers per unit of
    /// displacement. At depth one each side shares the motion. The lock
    /// on a stock contact applies only to the outermost run on that side.
    ///
    /// # Preconditions
    /// These intervals were collected from this chart and domain.
    pub(super) fn motion(&self, chart: &Chart, domain: &Domain) -> Vec<[f64; 2]> {
        let mut motion = vec![[0.0; 2]; self.intervals.len()];
        for (i, span) in chart.spans.iter().enumerate() {
            let [lo, hi] = span.ends;
            let fixed = |z| domain.required[chart.frame.index(&domain.grid, i, z)];
            if !span.present() {
                continue;
            }
            // In a build each column starts on the bed. The upper end
            // can retreat within its last layer even over a fixed base.
            let held = if domain.grid.support.is_some() {
                fixed(hi - 1)
            } else {
                (lo..hi).any(fixed)
            };
            if held {
                continue;
            }
            let runs = self.at(i);
            for (j, &[a, b]) in runs.iter().enumerate() {
                let left = j != 0 || !span.locked[0];
                let right = j + 1 != runs.len() || !span.locked[1];
                let speed = if left && right {
                    pm_numerics::smaller_exact(1.0, (b - a) * 0.5, "inward motion limited by half the occupied run")
                } else {
                    1.0
                };
                motion[self.offsets[i] + j] = [if left { speed } else { 0.0 }, if right { -speed } else { 0.0 }];
            }
        }
        motion
    }

    /// The endpoints move inwards by at most half a cell, so no occupied
    /// run can vanish or cross the next. Internal seams follow the run.
    ///
    /// # Preconditions
    /// The motion belongs to these intervals. Distance is in [0, 0.5].
    pub(super) fn contracted(&self, motion: &[[f64; 2]], distance: f64) -> Self {
        let mut result = self.clone();
        for (ends, speeds) in result.intervals.iter_mut().zip(motion) {
            for (end, speed) in ends.iter_mut().zip(speeds) {
                *end += speed * distance;
            }
        }
        result
    }

    /// Returns the ordered intervals of one column, empty outside the footprint.
    ///
    /// # Preconditions
    /// The index addresses a column of the chart.
    pub(super) fn at(&self, i: usize) -> &[[f64; 2]] {
        &self.intervals[self.offsets[i]..self.offsets[i + 1]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Resolution, design::Rules, structure::Structure, tests::bar};

    fn fixture() -> (pm_topology::World, Domain, Rules, Design) {
        fixture_at(0.25)
    }

    fn fixture_at(pitch: f64) -> (pm_topology::World, Domain, Rules, Design) {
        stock(pitch, vec![])
    }

    fn stock(pitch: f64, shapes: Vec<crate::Shape>) -> (pm_topology::World, Domain, Rules, Design) {
        let (world, mut study) = bar();
        study.shapes = shapes;
        study.resolution = Resolution::Volume(pitch * pitch * pitch);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        (world, domain, rules, initial)
    }

    /// A fragmented depth profile in a connected solid. The field starts
    /// solid as it would immediately before a whole-cell erosion.
    fn sample(radius: usize, voids: &[usize]) -> (Domain, Rules, Design, Chart, usize) {
        let (_, domain, rules, initial) = fixture();
        let grid = &domain.grid;
        let [nx, ny, nz] = grid.n;
        assert_eq!(nz, 16);
        let (u, v) = (nx / 2, ny / 2);
        let mut material = initial.material.clone();
        for x in (u - radius)..=(u + radius) {
            for y in (v - radius)..=(v + radius) {
                for &z in voids {
                    material[grid.index([x, y, z])] = false;
                }
            }
        }
        let mut design = rules.restore(grid, &initial, &material).unwrap();
        design.set_level(&rules, |_| Some(1.0)).unwrap();
        let chart = Chart::find(&domain, &design, 2, true).unwrap();
        (domain, rules, design, chart, u + nx * v)
    }

    #[test]
    fn only_a_gap_entirely_outside_the_stock_can_be_recaptured_by_the_final_cut() {
        let (mut domain, _, design, chart, i) = sample(0, &[3, 4, 5]);
        for z in [3, 4] {
            domain.inside[chart.frame.index(&domain.grid, i, z)] = false;
        }
        let split = [[0., 3.], [6., 16.]];
        assert_eq!(Columns::new(&chart, &domain, &design, false, true).at(i), split);
        domain.inside[chart.frame.index(&domain.grid, i, 5)] = false;
        assert_eq!(Columns::new(&chart, &domain, &design, false, false).at(i), split);
        let recut = Columns::new(&chart, &domain, &design, false, true);
        assert_eq!(recut.bands, 1);
        assert_eq!(recut.at(i), &[[0., 16.]]);
    }

    #[test]
    fn cutting_an_asymmetric_source_and_its_reflection_preserves_band_symmetry() {
        let (mut domain, _, design, chart, i) = sample(0, &[3, 12]);
        domain.grid.mirror[2] = true;
        domain.inside[chart.frame.index(&domain.grid, i, 3)] = false;
        let recut = Columns::new(&chart, &domain, &design, false, true);
        assert_eq!(recut.bands, 1);
        assert_eq!(recut.at(i), &[[0., 16.]]);
    }

    #[test]
    fn a_narrow_solid_web_stays_closed_between_two_deep_slots_after_spline_fitting() {
        use pm_face_algorithms::{Containment3, prelude::*};
        let (world, domain, rules, initial) = fixture();
        let grid = &domain.grid;
        let [nx, ny, nz] = grid.n;
        let web = nx / 2 - 1..=nx / 2;
        let cells = (0..grid.count())
            .map(|i| {
                let [x, _, z] = grid.coordinates(i);
                x < 6 || x >= nx - 6 || web.contains(&x) || z < 3 || z >= nz - 3
            })
            .collect::<Vec<_>>();
        let mut design = rules.restore(grid, &initial, &cells).unwrap();
        design
            .set_level(&rules, |g| Some(if cells[g.cells[0]] { 1. } else { 0. }))
            .unwrap();
        let chart = Chart::find(&domain, &design, 2, true).unwrap();
        let fit = super::super::Fit {
            domain: &domain,
            design: &design,
            world: &world,
            masks: None,
            compact: false,
        };
        let columns = Columns::new(&chart, &domain, &design, false, false);
        let candidate = chart.trim(&fit, &columns).unwrap();
        let body = candidate.world.body(candidate.body);
        for x in [nx / 4, nx / 2 - 1, nx / 2, 3 * nx / 4] {
            for y in [ny / 4, ny / 2, 3 * ny / 4] {
                let centre = |z| domain.centers[grid.index([x, y, z])];
                let mid = (centre(nz / 2 - 1) + centre(nz / 2)) * 0.5;
                let location = body.classify(mid, None);
                if web.contains(&x) {
                    assert!(matches!(location, Containment3::Inside), "web at {mid:?}");
                } else {
                    assert!(matches!(location, Containment3::Outside), "gap at {mid:?}");
                }
            }
        }
    }

    #[test]
    fn opposing_wall_tips_do_not_create_a_bridge_in_the_fitted_opening() {
        use pm_face_algorithms::{Containment3, prelude::*};
        let (world, mut domain, rules, initial) = fixture();
        let grid = &domain.grid;
        let [nx, ny, nz] = grid.n;
        let (x0, y0) = (nx / 2, ny / 2);
        let cells = (0..grid.count())
            .map(|i| {
                let [x, y, z] = grid.coordinates(i);
                x < 6 || x >= nx - 6 || (z < 3 && (x, y) != (x0, y0)) || (z >= nz - 3 && (x, y) != (x0 - 1, y0))
            })
            .collect::<Vec<_>>();
        let mut design = rules.restore(grid, &initial, &cells).unwrap();
        design
            .set_level(&rules, |g| Some(if cells[g.cells[0]] { 1. } else { 0. }))
            .unwrap();
        let chart = Chart::find(&domain, &design, 2, true).unwrap();
        assert!(chart.opposing);
        let columns = Columns::new(&chart, &domain, &design, false, false);
        let right = x0 + nx * y0;
        for i in [right - 1, right] {
            assert_eq!(columns.at(i), &[[0., 3.], [13., 16.]]);
        }
        let candidate = chart
            .trim(
                &super::super::Fit {
                    domain: &domain,
                    design: &design,
                    world: &world,
                    masks: None,
                    compact: false,
                },
                &columns,
            )
            .unwrap();
        let body = candidate.world.body(candidate.body);
        for x in [x0 - 1, x0] {
            for z in [1, nz / 2, nz - 2] {
                let p = domain.centers[grid.index([x, y0, z])];
                let expected = if z == nz / 2 {
                    Containment3::Outside
                } else {
                    Containment3::Inside
                };
                assert_eq!(body.classify(p, None), expected);
            }
        }
        domain.required[grid.index([x0, y0, nz - 1])] = true;
        domain.excluded[grid.index([x0 - 1, y0, nz - 1])] = true;
        let protected = Columns::new(&chart, &domain, &design, false, false);
        assert_eq!(protected.at(right), &[[13., 16.]]);
        assert_eq!(protected.at(right - 1), &[[0., 3.]]);
    }

    #[test]
    fn one_fragmented_column_does_not_duplicate_the_whole_thickness_lattice() {
        use pm_face_algorithms::{Containment3, prelude::*};
        let (world, domain, rules, initial) = fixture_at(0.1);
        let grid = &domain.grid;
        let [nx, ny, nz] = grid.n;
        assert_eq!([nx, ny, nz], [120, 40, 40]);
        let web = nx / 2 - 1..=nx / 2;
        let cells = (0..grid.count())
            .map(|i| {
                let [x, y, z] = grid.coordinates(i);
                if x == 6 && y == ny / 2 {
                    return z.is_multiple_of(2);
                }
                x < 12 || x >= nx - 12 || web.contains(&x) || z < 6 || z >= nz - 6
            })
            .collect::<Vec<_>>();
        let mut design = rules.restore(grid, &initial, &cells).unwrap();
        design
            .set_level(&rules, |g| {
                let i = g.cells[0];
                Some(if grid.coordinates(i)[0] == 6 || cells[i] {
                    1.
                } else {
                    0.
                })
            })
            .unwrap();
        let chart = Chart::find(&domain, &design, 2, true).unwrap();
        assert_eq!(chart.bands, 20);
        assert!(chart.crowded());
        let exact = Columns::new(&chart, &domain, &design, false, false);
        assert_eq!((exact.stride, exact.bands), (STRIDE, chart.bands));
        let columns = Columns::new(&chart, &domain, &design, true, false);
        assert_eq!((columns.stride, columns.bands), (WIDE_STRIDE, 2));
        let candidate = chart
            .trim(
                &super::super::Fit {
                    domain: &domain,
                    design: &design,
                    world: &world,
                    masks: None,
                    compact: true,
                },
                &columns,
            )
            .unwrap();
        let body = candidate.world.body(candidate.body);
        for x in [nx / 4, nx / 2 - 1, nx / 2, 3 * nx / 4] {
            let mid = domain.centers[grid.index([x, ny / 2, nz / 2])];
            if web.contains(&x) {
                assert!(matches!(body.classify(mid, None), Containment3::Inside));
            } else {
                assert!(matches!(body.classify(mid, None), Containment3::Outside));
            }
        }
        let count = candidate.thickness.vertex_count();
        assert_eq!(count, 2 * (43 * 17 + 45 * 19));
    }

    #[test]
    fn only_a_free_thin_web_can_receive_a_layer_inside_the_remaining_mass() {
        use crate::Shape;
        use pm_numerics::Vec3;
        let (world, mut domain, rules, initial) = stock(0.25, vec![Shape::Print(Vec3::Z, 10.0f64.to_radians())]);
        let grid = &domain.grid;
        let [nx, ny, _] = grid.n;
        let i = nx / 2 + nx * (ny / 2);
        let mut cells = initial.material.clone();
        let depth = super::super::FIT_REACH;
        for (k, present) in cells.iter_mut().enumerate() {
            let [x, y, z] = grid.coordinates(k);
            if x + nx * y == i {
                *present = z < depth;
            }
        }
        let design = rules.restore(grid, &initial, &cells).unwrap();
        let mut chart = Chart::find(&domain, &design, 2, false).unwrap();
        let columns = Columns::new(&chart, &domain, &design, false, false);
        let (raised, count) = columns.raised(&chart, &domain, |_, _| 1).unwrap();
        assert_eq!(count, 1);
        assert_eq!(raised.at(i), &[[0., depth as f64 + 1.]]);
        assert_eq!(columns.at(i), &[[0., depth as f64]]);
        let fit = super::super::Fit {
            domain: &domain,
            design: &design,
            world: &world,
            masks: None,
            compact: false,
        };
        let cell = domain.mass / grid.count() as f64;
        let m = design.mass;
        assert!(chart.reinforce(&fit, &columns, m, domain.mass, cell).is_none());
        assert!(
            chart
                .reinforce(&fit, &columns, m - cell, m - cell * 0.5, cell)
                .is_none()
        );
        chart.spans[i].locked[1] = true;
        assert!(columns.raised(&chart, &domain, |_, _| 1).is_none());
        chart.spans[i].locked[1] = false;
        domain.required[chart.frame.index(grid, i, depth - 1)] = true;
        assert!(columns.raised(&chart, &domain, |_, _| 1).is_none());
    }

    #[test]
    fn the_maximum_inward_motion_keeps_a_thin_layer_and_locks_required_columns() {
        let (mut domain, _, design, chart, i) = sample(0, &[3, 4, 5, 6, 8, 9, 10, 11, 12]);
        let columns = Columns::new(&chart, &domain, &design, true, false);
        let adjusted = columns.contracted(&columns.motion(&chart, &domain), super::super::MAX_RETREAT);
        assert_eq!(adjusted.at(i), &[[0., 2.5], [7.25, 7.75], [13.5, 16.]]);
        let required = chart.frame.index(&domain.grid, i, 7);
        domain.required[required] = true;
        let unchanged = columns.contracted(&columns.motion(&chart, &domain), super::super::MAX_RETREAT);
        assert_eq!(unchanged.at(i), columns.at(i));
    }

    #[test]
    fn the_two_internal_sheets_overlap_across_the_complete_fixed_and_loaded_faces() {
        use pm_analysis::prelude::*;
        let (world, domain, rules, initial) = fixture();
        let grid = &domain.grid;
        let [nx, ny, nz] = grid.n;
        let cells = (0..grid.count())
            .map(|i| {
                let [x, y, z] = grid.coordinates(i);
                let end = x == 0 || x + 1 == nx;
                let sheets = z < 3 || z >= nz - 3;
                let interruption = x == nx / 2 && y == ny / 2 && (z == 1 || z + 2 == nz);
                end || (sheets && !interruption)
            })
            .collect::<Vec<_>>();
        let mut design = rules.restore(grid, &initial, &cells).unwrap();
        design.set_level(&rules, |_| Some(1.0)).unwrap();
        let chart = Chart::find(&domain, &design, 2, true).unwrap();
        let columns = Columns::new(&chart, &domain, &design, true, false);
        assert!(chart.bands > 2);
        assert_eq!(columns.bands, 2);
        let candidate = chart
            .trim(
                &super::super::Fit {
                    domain: &domain,
                    design: &design,
                    world: &world,
                    masks: None,
                    compact: true,
                },
                &columns,
            )
            .unwrap();
        let ends = candidate
            .world
            .body(candidate.body)
            .faces()
            .filter(|f| matches!(f.surface(), pm_geometry::Surface::Plane(p) if p.frame().z().x.abs() > 0.99))
            .collect::<Vec<_>>();
        assert_eq!(ends.len(), 2);
        for end in ends {
            assert_eq!(end.loops().count(), 1);
            assert!((end.area().unwrap() - 16.0).abs() < 1e-8);
        }
    }

    #[test]
    fn the_measured_mass_correction_preserves_the_native_cages_and_the_material_mask() {
        use pm_analysis::prelude::*;
        let (world, domain, rules, initial) = fixture();
        let grid = &domain.grid;
        let [nx, ny, nz] = grid.n;
        let cells = (0..grid.count())
            .map(|i| {
                let [x, y, z] = grid.coordinates(i);
                let end = !(6..nx - 6).contains(&x);
                let inside = (3..nz - 3).contains(&z);
                let gaps = x == nx / 2 && y == ny / 2 && (z == 5 || z == 10);
                end || (inside && !gaps)
            })
            .collect::<Vec<_>>();
        let mut design = rules.restore(grid, &initial, &cells).unwrap();
        design.set_level(&rules, |_| Some(1.0)).unwrap();
        let chart = Chart::find(&domain, &design, 2, true).unwrap();
        let columns = Columns::new(&chart, &domain, &design, true, false);
        let initial = chart
            .trim(
                &super::super::Fit {
                    domain: &domain,
                    design: &design,
                    world: &world,
                    masks: None,
                    compact: true,
                },
                &columns,
            )
            .unwrap();
        let before = initial.mass(&domain).unwrap();
        let mut scratch = world.clone();
        let super::super::Trim {
            body,
            profile,
            thickness: tool,
            world,
        } = chart
            .fit(&super::super::Fit {
                domain: &domain,
                design: &design,
                world: &world,
                masks: None,
                compact: true,
            })
            .unwrap();
        let after = world.body(body).measure().unwrap().mass.unwrap().volume * domain.kg_per_volume;
        let cell = domain.mass / grid.count() as f64;
        assert!(before > design.mass);
        assert!(after <= design.mass && after > design.mass - 2.0 * cell);
        assert_eq!(design.material, cells);
        let rebuilt = domain.edited(&mut scratch, &profile, Some(&tool)).unwrap();
        let rebuilt = scratch.body(rebuilt).measure().unwrap().mass.unwrap().volume * domain.kg_per_volume;
        assert!((rebuilt - after).abs() < MEASURE_ACCURACY * domain.mass);
    }

    #[test]
    fn fitting_a_fragmented_column_preserves_mass_moment_reflection_and_the_broad_gap() {
        let (mut domain, _, design, chart, i) = sample(0, &[3, 6, 7, 8, 9, 12]);
        let exact = Columns::new(&chart, &domain, &design, false, false);
        assert_eq!(exact.at(i), &[[0., 3.], [4., 6.], [10., 12.], [13., 16.]]);
        let compact = Columns::new(&chart, &domain, &design, true, false);
        assert_eq!(compact.bands, 2);
        let [left, right] = compact.at(i) else {
            panic!("the central gap must remain open");
        };
        assert_eq!(left[1] - left[0], 5.0);
        assert!(((left[1] + left[0]) * 5.0 - 29.0).abs() < 1e-12);
        assert_eq!(*right, [16.0 - left[1], 16.0 - left[0]]);

        let required = chart.frame.index(&domain.grid, i, 4);
        domain.required[required] = true;
        assert_eq!(Columns::new(&chart, &domain, &design, true, false).at(i), exact.at(i));
    }

    #[test]
    fn a_single_split_a_supported_channel_and_a_field_crossing_each_retain_thin_gaps() {
        let (domain, _, design, chart, i) = sample(0, &[3]);
        assert_eq!(
            Columns::new(&chart, &domain, &design, true, false).at(i),
            &[[0., 3.], [4., 16.]]
        );

        let expected = [[0., 3.], [4., 12.], [13., 16.]];
        let (domain, _, design, chart, i) = sample(STRIDE, &[3, 12]);
        assert_eq!(Columns::new(&chart, &domain, &design, true, false).at(i), &expected);

        let (domain, rules, mut design, chart, i) = sample(0, &[3, 12]);
        for level in [0.0, LEVEL] {
            design
                .set_level(&rules, |g| {
                    let z = domain.grid.coordinates(g.cells[0])[2];
                    Some(if z == 3 || z == 12 { level } else { 1.0 })
                })
                .unwrap();
            assert_eq!(Columns::new(&chart, &domain, &design, true, false).at(i), &expected);
        }
    }
}
