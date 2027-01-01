//! Retopology of a slot between two arms. A periodic net runs down one
//! side of the opening, turns around its end and returns along the other
//! side. Regular subdivision rows carry both turns without a crease.

use pm_numerics::{Comparison, Vec2, Vec3, clamp_exact, compare_parameters, larger_exact, part_bound, smaller_exact};

use super::super::{RIM_WEIGHT, Run};
use super::{Chart, Columns, Domain, JOINT_LAP, Layer, Net, Patch, Row, STRIDE, Stack, joints::Sample};

/// Each turn needs one control span. The two sides of the strip must
/// have independent supports between the two turns.
const CLEARANCE: usize = 2 * STRIDE;
/// An opening needs enough samples to resolve both dimensions of a turn.
const MIN_AREA: usize = CLEARANCE * CLEARANCE;
/// One extra ghost row beyond the enclosing thickness tool at both ends.
const PADDING: usize = 2;
/// The bending energy uses the fourth derivative on a lattice spaced
/// STRIDE cells apart. Match the smoothing length of the footprint.
const BEND: f64 = RIM_WEIGHT / (STRIDE * STRIDE * STRIDE * STRIDE) as f64;

/// One continuous interval of free midplane samples per axial station.
/// The two possible choices of axis exchange the order of the coordinates.
struct Strip<'a> {
    columns: &'a Columns,
    bounds: Vec<[usize; 2]>,
    split: usize,
    swap: bool,
}

impl<'a> Strip<'a> {
    /// At each station choose the widest open interval, then the most
    /// observations on opposed walls, then the larger starting coordinate.
    fn new(chart: &Chart, columns: &'a Columns, swap: bool) -> Option<Self> {
        let [nx, ny, _] = chart.frame.count;
        let [n, m] = if swap { [ny, nx] } else { [nx, ny] };
        let mut bounds = Vec::with_capacity(n);
        let mut split = 0;
        let mut missed = vec![false; nx * ny];
        for i in 0..n {
            let at = |j| if swap { j + i * nx } else { i + j * nx };
            let mut start = 0;
            let mut gaps = 0;
            let mut best = (0, 0, 0);
            for j in 0..=m {
                if j < m {
                    let count = columns.at(at(j)).len();
                    // In a reflected column every run off the mirror has a
                    // partner. An odd count puts material on the mirror.
                    if count.is_multiple_of(2) {
                        gaps += usize::from(count > 0);
                        continue;
                    }
                }
                best = best.max((j - start, gaps, start));
                start = j + 1;
                gaps = 0;
            }
            let (width, observations, mut low) = best;
            if width < CLEARANCE {
                return None;
            }
            let mut high = low + width;
            split += observations;
            for j in (0..low).chain(high..m) {
                let k = at(j);
                missed[k] = columns.at(k).len() > 1;
            }
            // Where a turn goes into open air, leave one control span
            // between its tip and the outside rim of the material.
            if low > 0 && columns.at(at(low)).is_empty() {
                low += STRIDE;
            }
            if high < m && columns.at(at(high - 1)).is_empty() {
                high -= STRIDE;
            }
            bounds.push([low, high]);
        }
        if split < MIN_AREA || Self::competing(chart, missed) {
            return None;
        }
        // Limit either tip to one control interval of motion per cell.
        // Each pass propagates the closest support from one direction.
        let restrict = |[a, b]: [usize; 2], [c, d]: [usize; 2]| [a.max(c.saturating_sub(STRIDE)), b.min(d + STRIDE)];
        for i in 1..n {
            bounds[i] = restrict(bounds[i], bounds[i - 1]);
        }
        for i in (0..n - 1).rev() {
            bounds[i] = restrict(bounds[i], bounds[i + 1]);
        }
        if bounds.iter().any(|&[a, b]| a + CLEARANCE > b) {
            return None;
        }
        Some(Self {
            bounds,
            split,
            swap,
            columns,
        })
    }

    /// Reject a single strip when it would seal a separate resolved opening.
    fn competing(chart: &Chart, mut missed: Vec<bool>) -> bool {
        let mut front = Vec::with_capacity(MIN_AREA);
        for seed in 0..missed.len() {
            if !std::mem::take(&mut missed[seed]) {
                continue;
            }
            front.push(seed);
            let mut area = 0;
            while let Some(i) = front.pop() {
                area += 1;
                if area >= MIN_AREA {
                    return true;
                }
                for j in chart.frame.neighbors(i).into_iter().flatten() {
                    if std::mem::take(&mut missed[j]) {
                        front.push(j);
                    }
                }
            }
        }
        false
    }

    fn orient(&self, x: usize, y: usize) -> [usize; 2] {
        if self.swap { [y, x] } else { [x, y] }
    }

    /// Fit both tip curves, then project each violated bound onto its
    /// supporting cubic ordinates. Each control moves only inward. The
    /// nonnegative basis keeps all other inequalities satisfied.
    fn tips(&self, rows: &[Row]) -> Option<Vec<[f64; 2]>> {
        let points = rows
            .iter()
            .map(|row| {
                let [l, r] = row.sample;
                Vec2::new(
                    self.bounds[l][0].max(self.bounds[r - 1][0]) as f64,
                    self.bounds[l][1].min(self.bounds[r - 1][1]) as f64,
                )
            })
            .collect();
        let line = Run { points, cyclic: false };
        let mut tips: Vec<_> = line.smooth(BEND)?.into_iter().map(|p| [p.x, p.y]).collect();
        let mut adjust = vec![[0.0; 2]; rows.len()];
        for (span, sample) in self.bounds.iter().zip(Sample::axis(self.bounds.len(), STRIDE)) {
            let start = sample.first + PADDING - 1;
            let norm = sample.weights.iter().map(|x| x * x).sum::<f64>();
            for (end, &limit) in span.iter().enumerate() {
                let x = sample
                    .weights
                    .iter()
                    .enumerate()
                    .map(|(i, w)| w * tips[start + i][end])
                    .sum::<f64>();
                let distance = if end == 0 { limit as f64 - x } else { x - limit as f64 };
                for (i, w) in sample.weights.iter().enumerate() {
                    let d = &mut adjust[start + i][end];
                    *d = larger_exact(
                        *d,
                        w * distance / norm,
                        "largest inward displacement of a shared control",
                    );
                }
            }
        }
        for (tip, delta) in tips.iter_mut().zip(adjust) {
            tip[0] += delta[0];
            tip[1] -= delta[1];
            match compare_parameters(tip[1] - tip[0], CLEARANCE as f64) {
                Comparison::Greater => {}
                Comparison::Within | Comparison::Less => return None,
            }
        }
        Some(tips)
    }

    /// Smooth both axes of the half-width field in turn. The first and
    /// last observations of each line are fixed by the bending solve.
    fn fair(field: &mut [f64], stride: usize) -> Option<()> {
        for j in 0..stride {
            let points = field[j..].iter().step_by(stride).map(|&w| Vec2::new(w, 0.0)).collect();
            let line = Run { points, cyclic: false };
            for (p, smooth) in field[j..].iter_mut().step_by(stride).zip(line.smooth(BEND)?) {
                *p = larger_exact(JOINT_LAP, smooth.x, "keep opposite controls a layer apart");
            }
        }
        Some(())
    }

    /// Interpolate between the central sheets on the parameter lattice
    /// of the slot. The two halves share a single positive width field.
    fn widths(&self, section: &Section, tips: &[[f64; 2]], layers: &[Layer], points: &[Vec3]) -> Option<Vec<f64>> {
        let spans = section.spans;
        let stride = spans + 1;
        let first = layers[layers.len() / 2 - 1];
        let second = layers[layers.len() / 2];
        let mut widths = Vec::with_capacity(tips.len() * stride);
        for (i, &[lo, hi]) in tips.iter().enumerate() {
            let at = i.saturating_sub(PADDING).min(self.bounds.len().div_ceil(STRIDE));
            let gap = |j| {
                let [x, y] = self.orient(at, j);
                let a = first.lower(x + 1, y + 1) + first.count;
                let b = second.lower(x + 1, y + 1);
                (points[b].z - points[a].z) * 0.5
            };
            for j in 0..=spans {
                let u = part_bound(lo, hi, spans, j);
                let v = clamp_exact(
                    u * spans as f64 / section.cells as f64,
                    0.0,
                    spans as f64,
                    "bound the sampling range to the sheet",
                );
                let index = (v as usize).min(spans - 1);
                let t = v - index as f64;
                let height = gap(index) * (1.0 - t) + gap(index + 1) * t;
                widths.push(larger_exact(JOINT_LAP, height, "keep opposite controls a layer apart"));
            }
        }
        Self::fair(&mut widths, stride)?;
        for (column, &[lo, hi]) in widths.chunks_exact_mut(stride).zip(tips) {
            // At a tip the cubic has tangent length w and normal second
            // derivative s. A tangent of one span gives radius w²/s = s.
            let step = (hi - lo) * section.pitch / (spans as f64 * section.depth_pitch);
            let reach = smaller_exact(step, section.mid - JOINT_LAP, "leave a half layer at each stock plane");
            for j in [0, spans] {
                column[j] = larger_exact(column[j], reach, "round a turn over the available control span");
            }
            Self::fair(column, 1)?;
        }
        Some(widths)
    }

    /// One weighted residual correction on the regular walls of a fitted slot.
    /// The two control spans next to a turn have a non-affine transverse
    /// coordinate. Leave their tip and tangent controls at the fair fit.
    ///
    /// # Preconditions
    /// The widths are the paired half-gaps in depth layers, with one
    /// row per tip pair and one ordinate per transverse knot.
    ///
    /// # Cost
    /// One cubic tensor support per observed pair of walls. Two extra
    /// scalars per width, plus the two univariate sampling lattices.
    fn correct(&self, section: &Section, tips: &[[f64; 2]], widths: &mut [f64]) {
        // The cubic central ordinate has a support radius of two spans.
        const RADIUS: usize = 2;
        let spans = section.spans;
        if spans <= 2 * RADIUS {
            return;
        }
        let stride = spans + 1;
        let rows = self.bounds.len();
        let nx = self.orient(rows, section.cells)[0];
        let knots = Sample::knots(spans - 2);
        let mut delta = vec![[0.0; 2]; widths.len()];
        for (i, axial) in Sample::axis(rows, STRIDE).into_iter().enumerate() {
            let start = axial.first + PADDING - 1;
            let [low, high] = std::array::from_fn(|k| {
                axial
                    .weights
                    .iter()
                    .enumerate()
                    .map(|(r, w)| w * tips[start + r][k])
                    .sum::<f64>()
            });
            for j in self.bounds[i][0]..self.bounds[i][1] {
                let [x, y] = self.orient(i, j);
                let intervals = self.columns.at(y * nx + x);
                let count = intervals.len();
                if count == 0 || !count.is_multiple_of(2) {
                    continue;
                }
                let u = (j as f64 + 0.5 - low) * spans as f64 / (high - low);
                let border = RADIUS as f64;
                let edge = (spans - RADIUS) as f64;
                match compare_parameters(u, border) {
                    Comparison::Greater => {}
                    Comparison::Less | Comparison::Within => continue,
                }
                match compare_parameters(u, edge) {
                    Comparison::Less => {}
                    Comparison::Greater | Comparison::Within => continue,
                }
                // Width index zero is the first control next to the transverse
                // tip. The first regular span starts one knot farther in.
                let cross = Sample::uniform(&knots, u - 1.0);
                let support = axial.weights.iter().enumerate().flat_map(|(r, wr)| {
                    let at = (start + r) * stride + cross.first;
                    cross.weights.iter().enumerate().map(move |(c, wc)| (at + c, wr * wc))
                });
                let fitted = support
                    .clone()
                    .map(|(index, weight)| widths[index] * weight)
                    .sum::<f64>();
                let observed = (intervals[count / 2][0] - intervals[count / 2 - 1][1]) * 0.5;
                for (index, weight) in support {
                    delta[index][0] += weight * (observed - fitted);
                    delta[index][1] += weight;
                }
            }
        }
        for (width, [residual, sum]) in widths.iter_mut().zip(delta) {
            match compare_parameters(sum, 0.0) {
                Comparison::Within | Comparison::Less => continue,
                Comparison::Greater => {}
            }
            // A total basis weight below one represents less than one
            // complete observation. Keep its influence proportional.
            let weight = larger_exact(1.0, sum, "minimum of one observation per control");
            *width = clamp_exact(
                *width + residual / weight,
                JOINT_LAP,
                section.mid - JOINT_LAP,
                "leave half a layer at the midplane and each stock plane",
            );
        }
    }

    /// Each ring lies in a plane normal to the selected axis. Its two
    /// triangular ends lie outside the source, behind the regular collar.
    fn remesh(
        &self,
        chart: &Chart,
        domain: &Domain,
        layers: &[Layer],
        points: &[Vec3],
        out: &mut Vec<Vec3>,
        net: &mut Net,
    ) -> Option<()> {
        let [nx, ny, depth] = chart.frame.count;
        let [_, cells] = self.orient(nx, ny);
        let [u, v, w] = chart.frame.axes;
        let [a, b] = self.orient(u, v);
        let grid = &domain.grid;
        let base = grid.at(b, 0);
        let section = Section {
            base,
            cells,
            spans: cells.div_ceil(STRIDE),
            mid: depth as f64 / 2.0,
            pitch: (grid.at(b, cells) - base) / cells as f64,
            depth_pitch: (grid.at(w, depth) - grid.at(w, 0)) / depth as f64,
        };
        let rows = Row::rows(grid, a, PADDING, STRIDE);
        let tips = self.tips(&rows)?;
        let mut widths = self.widths(&section, &tips, layers, points)?;
        self.correct(&section, &tips, &mut widths);
        let side = section.spans + 2;
        let ring = side * 2;
        out.reserve(rows.len() * ring);
        for (i, row) in rows.iter().enumerate() {
            let start = out.len();
            let widths = &widths[i * (side - 1)..];
            for k in 0..ring {
                let j = k.min(ring - k);
                let upper = (k < side) ^ self.swap;
                let [y, z] = section.control(tips[i], widths, j, upper);
                out.push(if self.swap {
                    Vec3::new(y, row.coord, z)
                } else {
                    Vec3::new(row.coord, y, z)
                });
            }
            if i > 0 {
                for j in 0..ring {
                    let p = start + j;
                    let q = start + (j + 1) % ring;
                    net.add(vec![p - ring, q - ring, q, p], Patch::Free, None).ok()?;
                }
            }
            if i == 0 || i + 1 == rows.len() {
                let mut cap = |mut ids: Vec<usize>| {
                    if i == 0 {
                        ids.reverse();
                    }
                    net.add(ids, Patch::Cap, None).ok()
                };
                cap(vec![start, start + 1, start + ring - 1])?;
                for j in 1..side - 1 {
                    cap(vec![start + j, start + j + 1, start + ring - j - 1, start + ring - j])?;
                }
                cap(vec![start + side - 1, start + side, start + side + 1])?;
            }
        }
        Some(())
    }
}

/// A uniform transverse lattice in a strip. Control heights stay in
/// depth layers until the complete cage is placed in the World.
struct Section {
    base: f64,
    cells: usize,
    spans: usize,
    mid: f64,
    pitch: f64,
    depth_pitch: f64,
}

impl Section {
    /// At a cubic knot the three active controls have weights 1:4:1.
    /// Moving the tip out by s/6 and its neighbours in by s/3 puts
    /// the limit on the fitted bound with a transverse tangent.
    fn control(&self, [lo, hi]: [f64; 2], widths: &[f64], j: usize, upper: bool) -> [f64; 2] {
        let side = self.spans + 2;
        let step = (hi - lo) / self.spans as f64;
        let (u, z) = if j == 0 {
            (lo - step / 6.0, self.mid)
        } else if j == side {
            (hi + step / 6.0, self.mid)
        } else {
            let mut u = part_bound(lo, hi, self.spans, j - 1);
            if j == 1 {
                u += step / 3.0;
            } else if j + 1 == side {
                u -= step / 3.0;
            }
            let width = widths[j - 1];
            (u, if upper { self.mid + width } else { self.mid - width })
        };
        [self.base + u * self.pitch, z]
    }
}

impl Chart {
    /// Replace the open central joint of a reflected stack by one
    /// inward periodic component. All other joints must be closed.
    ///
    /// # Preconditions
    /// The uniform projection has an even number of at least two
    /// layers, ordered from low to high with increasing padding.
    ///
    /// # Errors
    /// Returns None if the stack needs multiple independent openings,
    /// the fit has inadequate clearance or the net cannot be closed.
    ///
    /// # Cost
    /// Linear work and storage in the number of input controls and
    /// projected columns, plus ordered insertion of the new Edges.
    pub(super) fn fold(
        &self,
        domain: &Domain,
        columns: &Columns,
        layers: &[Layer],
        positions: &[Vec3],
    ) -> Option<(Vec<Vec3>, Net)> {
        if !domain.grid.mirror[self.frame.axes[2]] {
            return None;
        }
        for (k, pair) in layers.windows(2).enumerate() {
            if k + 1 == layers.len() / 2 {
                continue;
            }
            let [a, b] = [pair[0], pair[1]];
            for i in 0..a.count {
                // A successive band has one additional row on all sides.
                let j = b.offset + (i / a.width + 1) * b.width + i % a.width + 1;
                match compare_parameters(positions[j].z, positions[a.offset + a.count + i].z) {
                    Comparison::Greater => return None,
                    Comparison::Within | Comparison::Less => {}
                }
            }
        }
        let strip = [false, true]
            .into_iter()
            .filter_map(|s| Strip::new(self, columns, s))
            .max_by_key(|s| (s.split, !s.swap))?;
        let mut net = Net::default();
        let mut out = Vec::new();
        let mut envelope = vec![[0.0; 2]; self.spans.len()];
        for (i, span) in self.spans.iter().enumerate() {
            if span.present() {
                let runs = columns.at(i);
                let ends = [runs.first()?[0], runs.last()?[1]];
                envelope[i] = Stack::band(ends, 0, 1, self.frame.count[2], JOINT_LAP);
            }
        }
        self.layer(domain, &self.extended(envelope, None), 1, STRIDE, None, &mut out)?
            .attach(&mut net)?;
        strip.remesh(self, domain, layers, positions, &mut out, &mut net)?;
        Some((out, net))
    }
}
