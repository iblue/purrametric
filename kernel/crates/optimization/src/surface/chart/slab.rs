//! Two closed subdivision cages for a variable section. The first is a straight
//! sweep of the footprint clipped to the stock planes. The second is bounded by
//! pairs of regular cubic sheets that extend beyond the footprint. Their intersection
//! trims the sweep walls directly against the sheets and the stock.

use std::collections::VecDeque;

use pm_analysis::prelude::*;
use pm_numerics::{
    Comparison, MEASURE_ACCURACY, Vec2, Vec3, compare_with_tolerance, equal_exact, part_bound, smaller_exact,
};
use pm_operations::BoolOp;
use pm_subd::Cage;
use pm_topology::{BodyId, CheckScope, World};

use super::super::Patch;
use super::{Boundary, Chart, Design, Domain, Net, SIDES};
use crate::{Failure, masks::Masks};

/// A thickness fit starts from the same unmodified material tools for
/// every candidate. A mass bound applies after restoring the source cuts
/// and all required and excluded regions.
struct Fit<'a> {
    domain: &'a Domain,
    design: &'a Design,
    world: &'a World,
    masks: Option<(&'a Masks, Option<f64>)>,
    compact: bool,
}

mod annulus;
mod columns;
mod fold;
mod joints;
mod lattice;
use columns::Columns;
use joints::Layer;

/// One control interval for two column widths, matching the finest implicit
/// design basis. Each successive band adds a control row on every side.
const STRIDE: usize = 2;
/// For a large stack keep one pair of observations per three columns.
/// The intervening column shares both neighbors' diffusion stencils.
/// This is the widest step that skips at most one observation.
const WIDE_STRIDE: usize = STRIDE + 1;
/// The cubic basis extends two control intervals from each ordinate.
pub(super) const FIT_REACH: usize = 2 * STRIDE;
/// Two turns separated by a straight span occupy three full cubic supports.
/// Taller steps get explicit control rows along the wall.
const WALL_HEIGHT: usize = 3 * 2 * FIT_REACH;
/// A contact sample overreaches its stock plane by half a layer. At the
/// midpoint to an absent layer the source therefore cuts across the sheet.
const OVERREACH: f64 = 0.5;
/// Within one continuous run, a seam extends to the neighbouring sample
/// centre in an exact fit. The compact fit spans one full control interval
/// on each side so the wider averaging stencil cannot reopen thin gaps.
/// Either reach is limited to half the depth of its own band.
const JOINT_LAP: f64 = 0.5;
const COMPACT_LAP: f64 = STRIDE as f64;

/// The cell boundary is half a layer from the observation centre.
const MAX_RETREAT: f64 = 0.5;
/// An area estimate followed by up to two measured secant updates.
const RETREAT_PASSES: usize = 3;

/// A closed intersection and the two native cages that rebuild it.
struct Trim {
    world: World,
    body: BodyId,
    profile: Cage,
    thickness: Cage,
}

impl Trim {
    fn mass(&self, domain: &Domain) -> Option<f64> {
        Some(self.world.body(self.body).measure().ok()?.mass?.volume * domain.kg_per_volume)
    }
}

/// Position of one control row relative to a row of uniform grid samples.
/// `sample` bounds a nonempty half-open interval of column indices. The
/// adjacent row of a ghost control lies one step towards the interior.
#[derive(Clone, Copy)]
struct Row {
    coord: f64,
    sample: [usize; 2],
    /// For an inserted row, the adjacent column across the refined boundary
    /// and the distance towards its centre, as a fraction of the pitch.
    toward: Option<(usize, f64)>,
}

impl Row {
    /// Nearest column boundary when `spans` equal intervals cover `count`
    /// columns. A tie goes to the boundary farther from the ends, so that a
    /// mirror maps the boundaries onto each other.
    ///
    /// # Preconditions
    /// The column count fits in 32 bits and `k <= spans <= count`, with
    /// at least one span. The product can exceed a 32-bit index.
    fn boundary(count: usize, spans: usize, k: usize) -> usize {
        if 2 * k > spans {
            return count - Self::boundary(count, spans, spans - k);
        }
        ((k as u64 * count as u64 + (spans / 2) as u64) / spans as u64) as usize
    }

    /// Distribute controls according to the transverse sampling density, with
    /// a linear extension through either end. Average the nearest pair of
    /// columns at an interior control. At either end use only the last column.
    fn rows(grid: &crate::grid::Grid, axis: usize, padding: usize, stride: usize) -> Vec<Self> {
        let count = grid.n[axis];
        let lo = grid.at(axis, 0);
        let hi = grid.at(axis, count);
        let mut spans = count.div_ceil(stride);
        // A middle row samples one column on either side. A mirrored odd
        // number of columns gets a middle span instead.
        if grid.mirror[axis] && !count.is_multiple_of(2) && spans.is_multiple_of(2) {
            spans += 1;
        }
        let step = (hi - lo) / spans as f64;
        let mut rows = Vec::with_capacity(spans + 1 + 2 * padding);
        for i in (1..=padding).rev() {
            rows.push(Self {
                coord: lo - step * i as f64,
                sample: [0, 1],
                toward: None,
            });
        }
        for k in 0..=spans {
            let at = Self::boundary(count, spans, k);
            rows.push(Self {
                coord: if grid.uniform_axis(axis) {
                    part_bound(lo, hi, spans, k)
                } else {
                    grid.at(axis, at)
                },
                sample: [at.saturating_sub(1), (at + 1).min(count)],
                toward: None,
            });
        }
        for i in 1..=padding {
            rows.push(Self {
                coord: hi + step * i as f64,
                sample: [count - 1, count],
                toward: None,
            });
        }
        rows
    }
}

/// Regular sheets indexed first by depth band and then by projected
/// column. Either there is one sheet pair, or an even number of pairs so
/// that a mirror exchanges bands on either side of the centre.
struct Stack {
    layers: Vec<Vec<[f64; 2]>>,
    reach: f64,
}

impl Stack {
    /// One preview step splits a control quad into four pairs of triangles.
    const CAPACITY: usize = pm_subd::SUBD_TRIANGLES_MAX / (4 * 2);

    /// The two sheets and four side walls on a rectangular control lattice.
    fn quads(width: usize, height: usize) -> Option<usize> {
        (width.checked_mul(height)? - 1).checked_mul(2)
    }

    /// Charge all six sides of each slab, including the successive
    /// collars, against a common budget before allocating any controls.
    fn fits([nx, ny, _]: [usize; 3], bands: usize, stride: usize, budget: usize) -> bool {
        (1..=bands)
            .try_fold(budget, |remaining, i| {
                let u = nx.div_ceil(stride) + 2 * i;
                let v = ny.div_ceil(stride) + 2 * i;
                remaining.checked_sub(Self::quads(u + 1, v + 1)?)
            })
            .is_some()
    }

    /// Multiple bands share a lattice through joint projection. A single
    /// band can drop rows before the preview budget is applied.
    fn new(chart: &Chart, columns: &Columns, compact: bool) -> Option<Self> {
        let bands = columns.bands;
        if bands > 1 && !Self::fits(chart.frame.count, bands, columns.stride, Self::CAPACITY) {
            return None;
        }
        Some(Self {
            layers: vec![vec![[0.0; 2]; chart.spans.len()]; bands],
            reach: if compact { COMPACT_LAP } else { JOINT_LAP },
        })
    }

    /// Assign band midpoints to the occupied runs in order. Resolve an
    /// exact tie towards the centre on each side so the assignment commutes
    /// with a reflection. Every run receives at least one band.
    fn run(n: usize, band: usize, count: usize) -> usize {
        let k = band.min(n - 1 - band);
        let index = (2 * k + 1) * count / (2 * n);
        if k == band { index } else { count - 1 - index }
    }

    /// Subdivide a contiguous run when it receives multiple bands. Slight
    /// overlap makes the union regular. At a real gap the two neighbouring
    /// bands retain the original independent faces of the interval.
    fn band([a, b]: [f64; 2], k: usize, count: usize, depth: usize, reach: f64) -> [f64; 2] {
        let lap = pm_numerics::smaller_exact(reach, (b - a) / (2 * count) as f64, "bound overlap by one band width");
        let p = part_bound(a, b, count, k);
        let q = part_bound(a, b, count, k + 1);
        let lower = if k > 0 {
            p - lap
        } else if equal_exact(&a, &0.0, "only an original stock contact starts at layer zero") {
            -OVERREACH
        } else {
            p
        };
        let upper = if k + 1 < count {
            q + lap
        } else if equal_exact(
            &b,
            &(depth as f64),
            "only an original stock contact reaches the last layer",
        ) {
            q + OVERREACH
        } else {
            q
        };
        [lower, upper]
    }

    fn column(&mut self, i: usize, runs: &[[f64; 2]], depth: usize) {
        let n = self.layers.len();
        let mut j = 0;
        while j < n {
            let start = j;
            let r = Self::run(n, j, runs.len());
            while j < n && Self::run(n, j, runs.len()) == r {
                j += 1;
            }
            for (k, sheet) in self.layers[start..j].iter_mut().enumerate() {
                sheet[i] = Self::band(runs[r], k, j - start, depth, self.reach);
            }
        }
    }
}

/// A continuation beyond the footprint towards uniformly spaced
/// overlapping bands. Only the two external sheets can contact stock.
#[derive(Clone, Copy)]
struct Extension {
    stride: usize,
    target: [f64; 2],
    outer: [bool; 2],
}

impl Chart {
    /// During volume correction the best and trial tools coexist.
    /// For fragmented stacks reserve half the preview budget per tool.
    fn crowded(&self) -> bool {
        self.bands > 2 && !Stack::fits(self.frame.count, self.bands, STRIDE, Stack::CAPACITY / 2)
    }

    /// At a complete annular contact the web meets a full wall. Its
    /// extension across openings comes only from the neighboring web.
    fn annular_wall(&self, i: usize) -> bool {
        self.frame.periodic && self.spans[i].ends == [0, self.frame.count[2]]
    }

    /// Fill the undefined heights outside material in order of increasing
    /// distance to the footprint. Each sample averages its predecessors one
    /// step nearer to the material. The two sheets use the same convex weights.
    fn extended(&self, mut heights: Vec<[f64; 2]>, extension: Option<Extension>) -> Vec<[f64; 2]> {
        let mut front = VecDeque::new();
        let mut distance = vec![usize::MAX; heights.len()];
        for (i, col) in self.spans.iter().enumerate() {
            if !col.present() {
                continue;
            }
            if !self.annular_wall(i) {
                front.push_back(i);
            }
            distance[i] = 0;
        }
        while let Some(i) = front.pop_front() {
            let mut sum = [0.0; 2];
            let mut count = 0;
            for j in self.frame.neighbors(i).into_iter().flatten() {
                if distance[j] == usize::MAX {
                    distance[j] = distance[i] + 1;
                    front.push_back(j);
                } else if distance[j] < distance[i] && !self.annular_wall(j) {
                    count += 1;
                    for (s, x) in sum.iter_mut().zip(heights[j]) {
                        *s += x;
                    }
                }
            }
            if count != 0 {
                heights[i] = sum.map(|x| x / count as f64);
                // Beyond one control span exchange a quarter of the sample
                // with a full-width band to separate distant extrapolations.
                if let Some(ext) = &extension
                    && distance[i] > ext.stride
                {
                    for (height, target) in heights[i].iter_mut().zip(ext.target) {
                        *height += (target - *height) / super::SIDES_2D as f64;
                    }
                }
            }
        }
        // Smooth the signed distance through the plane of the stock. A patch
        // inside that plane and one outside it contribute on equal terms.
        // On a protected lateral Face every internal seam must also remain
        // closed. Its row prescribes both endpoints of the full section.
        let moving = |i: usize, end: usize| {
            if self.annular_wall(i) {
                return false;
            }
            extension
                .as_ref()
                .is_some_and(|ext| !ext.outer[end] && self.spans[i].locked != [true, true])
                || !self.spans[i].locked[end]
                || self.frame.neighbors(i).iter().all(Option::is_some)
        };
        let relaxed = self.relax(heights, moving);
        // Twice the variance for the sparse fit extends its averaging
        // width from one to approximately two cells on each axis.
        if extension.is_some() {
            self.relax(relaxed, moving)
        } else {
            relaxed
        }
    }

    /// One pair of regular sheets per depth band. Each successive layer
    /// extends one additional control interval beyond the stock so its
    /// side walls cannot coincide with those of an overlapping layer.
    /// Try a continuous turn around a central gap first. If that tool
    /// does not close after trimming, retain the original joint fit.
    fn trim(&self, fit: &Fit<'_>, columns: &Columns) -> Option<Trim> {
        let domain = fit.domain;
        let compact = fit.compact;
        let mut stack = Stack::new(self, columns, compact)?;
        let depth = self.frame.count[2];
        for (i, col) in self.spans.iter().enumerate() {
            if col.present() {
                stack.column(i, columns.at(i), depth);
            }
        }
        if self.frame.periodic {
            return self.annulus(fit, &self.extended(stack.layers.pop()?, None));
        }
        let mut positions = Vec::new();
        let mut net = Net::default();
        let mut layers = Vec::with_capacity(columns.bands);
        for (j, h) in stack.layers.into_iter().enumerate() {
            let extension = compact.then(|| Extension {
                stride: columns.stride,
                target: Stack::band([0.0, depth as f64], j, columns.bands, depth, stack.reach),
                outer: [j == 0, j + 1 == columns.bands],
            });
            let layer = self.layer(
                domain,
                &self.extended(h, extension),
                j + 1,
                columns.stride,
                extension,
                &mut positions,
            )?;
            if columns.bands == 1
                && domain.grid.uniform()
                && let Some((sparse, controls)) = layer.reduced(&positions)
            {
                let mut walls = Net::default();
                if sparse.attach(&mut walls).is_some()
                    && let Some(result) = self.clip(fit, controls, walls, false)
                {
                    return Some(result);
                }
            }
            layer.attach(&mut net)?;
            layers.push(layer);
        }
        let grid = &domain.grid;
        if layers.len() > 1 {
            self.close_joints(grid, &layers, columns, &mut positions);
            if columns.stride == STRIDE
                && self.frame.axes[..2].iter().all(|&a| grid.uniform_axis(a))
                && let Some((ring, folded)) = self.fold(domain, columns, &layers, &positions)
                && let Some(result) = self.clip(fit, ring, folded, true)
            {
                return Some(result);
            }
        }
        self.clip(fit, positions, net, false)
    }

    /// A step deeper than the entire cubic support separates two height
    /// observations. Diffusion must not exchange their values. The print
    /// chart has a shared lower plane, so only the upper graph can jump.
    pub(super) fn steep(&self, i: usize, j: usize) -> bool {
        let a = self.spans[i];
        let b = self.spans[j];
        if self.frame.periodic {
            return self.annular_wall(i) != self.annular_wall(j)
                || (a.present() && b.present() && (0..2).any(|k| a.ends[k].abs_diff(b.ends[k]) > FIT_REACH));
        }
        self.refine && a.present() && b.present() && a.ends[1].abs_diff(b.ends[1]) > 2 * FIT_REACH
    }

    /// Place four regularly spaced ordinates across each steep transition.
    /// Two observations on either side leave a full cubic span centred on
    /// the step. Their support lies inside the two adjacent cells. Every
    /// ordinate remains strictly ordered, even on consecutive transitions.
    fn rows(&self, grid: &crate::grid::Grid, axis: usize, padding: usize, stride: usize) -> Vec<Row> {
        // Keep one verification sample between adjacent ordinates. A
        // periodic web uses two to cover the radial difference between
        // its chordal control polygon and the analytical rim.
        let parts = if self.frame.periodic {
            crate::grid::SAMPLES
        } else {
            2 * crate::grid::SAMPLES
        };
        // Two pairs of control rows centred on the transition.
        const OFFSETS: [usize; 2] = [1, 3];
        let mut rows = Row::rows(grid, axis, padding, stride);
        if !self.refine {
            return rows;
        }
        let mut steps = vec![false; grid.n[axis]];
        let width = self.frame.count[0];
        let along_u = axis == self.frame.axes[0];
        let side = 2 * usize::from(!along_u) + 1;
        for i in 0..self.spans.len() {
            if let Some(j) = self.frame.neighbors(i)[side]
                && self.steep(i, j)
                && (self.frame.periodic || self.spans[i].ends[1].abs_diff(self.spans[j].ends[1]) > WALL_HEIGHT)
            {
                steps[if along_u { j % width } else { j / width }] = true;
            }
        }
        if !steps.contains(&true) {
            return rows;
        }
        // A regular row sampling both sides would average across the jump.
        rows.retain(|row| {
            let [a, b] = row.sample;
            b == a + 1 || !steps[a + 1]
        });
        for (j, &step) in steps.iter().enumerate() {
            if step {
                for offset in OFFSETS {
                    for (cell, other, part) in [(j - 1, j, parts - offset), (j, j - 1, offset)] {
                        rows.push(Row {
                            coord: part_bound(grid.at(axis, cell), grid.at(axis, cell + 1), parts, part),
                            sample: [cell, cell + 1],
                            toward: Some((other, (parts / 2 - offset) as f64 / parts as f64)),
                        });
                    }
                }
            }
        }
        rows.sort_by_key(|r| pm_numerics::total_order_key(r.coord));
        rows
    }

    /// An inserted control row crosses the entire sheet. Away from the
    /// jump it must reproduce a sloping plane rather than repeat a sample
    /// at several distinct positions. Interpolate towards each face
    /// neighbour independently. Each weight is less than one half, so
    /// even at a crossing the centre keeps a positive share. The two
    /// graphs use identical weights and never sample across a deep step.
    fn sample(&self, heights: &[[f64; 2]], x: Row, y: Row) -> [f64; 2] {
        let nx = self.frame.count[0];
        let [x0, x1] = x.sample;
        let [y0, y1] = y.sample;
        let mut sum = [0.0; 2];
        for v in y0..y1 {
            for u in x0..x1 {
                let i = u + v * nx;
                let mut value = heights[i];
                let adjacent = [
                    x.toward.map(|(a, w)| (a + v * nx, w)),
                    y.toward.map(|(b, w)| (u + b * nx, w)),
                ];
                for (j, weight) in adjacent.into_iter().flatten() {
                    if !self.steep(i, j) {
                        for (k, z) in value.iter_mut().enumerate() {
                            *z += weight * (heights[j][k] - heights[i][k]);
                        }
                    }
                }
                for (s, z) in sum.iter_mut().zip(value) {
                    *s += z;
                }
            }
        }
        sum.map(|z| z / ((x1 - x0) * (y1 - y0)) as f64)
    }

    /// Append the graphs on identical lateral coordinates. Heights stay
    /// in layer units until the internal joints have been fitted. On a
    /// protected side the end samples lie beyond the stock so the original
    /// plane supplies the complete analytical interface.
    fn layer(
        &self,
        domain: &Domain,
        heights: &[[f64; 2]],
        padding: usize,
        stride: usize,
        extension: Option<Extension>,
        positions: &mut Vec<Vec3>,
    ) -> Option<Layer> {
        let grid = &domain.grid;
        let f = self.frame;
        let nz = f.count[2];
        let [u, v, _] = f.axes;
        let x = self.rows(grid, u, padding, stride);
        let y = self.rows(grid, v, padding, stride);
        let width = x.len();
        // The temporary lattice can grow on both axes at steep steps.
        // Bound its sample pairs by the allocation for a full design grid.
        let count = y.len().checked_mul(width)?;
        if count > crate::grid::MAX_CELLS {
            return None;
        }
        let offset = positions.len();
        positions.resize(offset + 2 * count, Vec3::ZERO);
        let sample = |i: usize, j: usize| self.sample(heights, x[i], y[j]);
        for (j, row) in y.iter().enumerate() {
            for (i, col) in x.iter().enumerate() {
                let p = i + width * j + offset;
                let mut z = sample(i, j);
                // At a plane through a regular control row the cubic evaluates
                // to (ghost + 4 * end + inside) / 6. Extrapolate a contact
                // outward so the value all along that row clears the stock.
                let ghost = |k: usize, n: usize| {
                    if k < padding {
                        Some(padding + 1)
                    } else if k + padding >= n {
                        Some(n - padding - 2)
                    } else {
                        None
                    }
                };
                for inner in [
                    ghost(i, x.len()).map(|k| sample(k, j)),
                    ghost(j, y.len()).map(|k| sample(i, k)),
                ]
                .into_iter()
                .flatten()
                {
                    let end = sample(i, j);
                    // Continue a prescribed internal seam through the boundary
                    // row. The outward correction cannot narrow either band.
                    if let Some(ext) = extension {
                        if !ext.outer[0] && equal_exact(&end[0], &ext.target[0], "prescribed lower seam height") {
                            z[0] += smaller_exact(0.0, end[0] - inner[0], "extrapolate only towards larger overlap");
                        }
                        if !ext.outer[1] && equal_exact(&end[1], &ext.target[1], "prescribed upper seam height") {
                            z[1] -= smaller_exact(0.0, inner[1] - end[1], "extrapolate only towards larger overlap");
                        }
                    }
                    if equal_exact(&end[0], &-OVERREACH, "sample contains only prescribed bottom contacts") {
                        z[0] += end[0] - inner[0];
                    }
                    if equal_exact(
                        &end[1],
                        &(nz as f64 + OVERREACH),
                        "sample contains only prescribed top contacts",
                    ) {
                        z[1] += end[1] - inner[1];
                    }
                }
                for (k, z) in z.into_iter().enumerate() {
                    positions[p + k * count] = Vec3::new(col.coord, row.coord, z);
                }
            }
        }
        Some(Layer {
            offset,
            count,
            width,
            padding,
        })
    }

    /// Fit from sparse to dense on a folded profile. The profile always
    /// spans the two stock planes. Only the second cage sets the thickness.
    fn fit(&self, fit: &Fit<'_>) -> Option<Trim> {
        let domain = fit.domain;
        // A graded projection can contain several small gaps within
        // one coarse support. Fit their moments only where the continuous
        // field and neighbouring sections admit a single interval.
        let combine = fit.compact || !domain.grid.uniform();
        let mut columns = Columns::new(self, domain, fit.design, combine, fit.masks.is_some());
        let limit = if fit.compact && domain.grid.block {
            Some(fit.design.mass)
        } else {
            fit.masks.and_then(|(_, cap)| cap)
        };
        if let Some(cap) = limit
            && let Some((corners, _)) = columns.raised(self, domain, |i, hi| self.corner_rise(i, hi))
            && let Some(mut candidate) = self.trim(fit, &corners)
            && let Some(mass) = self.balance(fit, &corners, cap, &mut candidate)
        {
            match compare_with_tolerance(mass, cap, MEASURE_ACCURACY * domain.mass) {
                Comparison::Less | Comparison::Within => return Some(candidate),
                Comparison::Greater => {}
            }
        }
        let mut result = self.trim(fit, &columns)?;
        // A sparse basis can close neighboring gaps while fitting the
        // joints. Once retreat is exhausted, resolve the same observations
        // at every column boundary before changing the load path.
        let tolerance = MEASURE_ACCURACY * domain.mass;
        if let Some(cap) = limit
            && let Some(mass) = self.balance(fit, &columns, cap, &mut result)
            && matches!(compare_with_tolerance(mass, cap, tolerance), Comparison::Greater)
            && columns.bands > 1
            && !combine
            && Stack::fits(self.frame.count, columns.bands, 1, Stack::CAPACITY / 2)
        {
            columns.stride = 1;
            if let Some(mut fine) = self.trim(fit, &columns)
                && let Some(next) = self.balance(fit, &columns, cap, &mut fine)
                && matches!(compare_with_tolerance(next, mass, tolerance), Comparison::Less)
            {
                return Some(fine);
            }
        }
        Some(result)
    }

    /// At a reentrant rim a shallow column can lie below two transverse
    /// walls. Support the turn up to one cubic radius below their common
    /// height. Closely spaced levels already share a smoothing stencil
    /// and an explicit wall already has its own control rows.
    fn corner_rise(&self, i: usize, hi: usize) -> usize {
        let sides = self.frame.neighbors(i).map(|p| p.map_or(0, |j| self.spans[j].ends[1]));
        if !sides.contains(&0) {
            return 0;
        }
        let [a, b, c, d] = sides;
        let x = a.max(b).saturating_sub(hi);
        let y = c.max(d).saturating_sub(hi);
        if x.min(y) > 2 * FIT_REACH && x.max(y) <= WALL_HEIGHT {
            x.min(y) - FIT_REACH
        } else {
            0
        }
    }

    /// A roof within the reach of one cubic fit from the bed can lose
    /// much of its section during smoothing. Try one additional layer
    /// over all such free ends together, retaining the level bed. The
    /// estimated cost and the measured solid must both fit the budget.
    fn reinforce(&self, fit: &Fit<'_>, columns: &Columns, mass: f64, cap: f64, cell: f64) -> Option<(Trim, f64)> {
        let domain = fit.domain;
        let ceiling = smaller_exact(cap, fit.design.mass, "replace only the mass lost in fitting");
        let tolerance = MEASURE_ACCURACY * domain.mass;
        let available = ceiling - mass;
        match compare_with_tolerance(available, cell, tolerance) {
            Comparison::Less => return None,
            Comparison::Within | Comparison::Greater => {}
        }
        let (raised, count) = columns.raised(self, domain, |_, _| 1)?;
        match compare_with_tolerance(count as f64 * cell, available, tolerance) {
            Comparison::Greater => return None,
            Comparison::Less | Comparison::Within => {}
        }
        let candidate = self.trim(fit, &raised)?;
        let next = candidate.mass(domain)?;
        match compare_with_tolerance(next, mass, tolerance) {
            Comparison::Less | Comparison::Within => return None,
            Comparison::Greater => {}
        }
        match compare_with_tolerance(next, ceiling, tolerance) {
            Comparison::Greater => None,
            Comparison::Less | Comparison::Within => Some((candidate, next)),
        }
    }

    /// One layer of motion removes approximately one cell per free end.
    /// On a graded or polar lattice start with the mean cell volume.
    /// Update the rate from measured volumes after all Booleans. Return
    /// the mass of the selected trim if its volume could be measured.
    fn balance(&self, fit: &Fit<'_>, columns: &Columns, cap: f64, best: &mut Trim) -> Option<f64> {
        let domain = fit.domain;
        let mut mass = best.mass(domain)?;
        let grid = &domain.grid;
        let cell = if self.frame.periodic {
            domain.mass / grid.count() as f64
        } else if grid.uniform() {
            domain.kg_per_volume * (0..3).map(|a| grid.at(a, 1) - grid.at(a, 0)).product::<f64>()
        } else {
            domain.kg_per_volume
                * (0..3)
                    .map(|a| (grid.at(a, grid.n[a]) - grid.at(a, 0)) / grid.n[a] as f64)
                    .product::<f64>()
        };
        let tolerance = MEASURE_ACCURACY * domain.mass;
        if let Some((raised, next)) = self.reinforce(fit, columns, mass, cap, cell) {
            *best = raised;
            return Some(next);
        }
        let motion = columns.motion(self, domain);
        let mut rate = motion.iter().map(|[a, b]| a - b).sum::<f64>() * cell;
        let mut distance = 0.0;
        for _ in 0..RETREAT_PASSES {
            match compare_with_tolerance(mass, cap, tolerance) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            match compare_with_tolerance(rate, 0.0, tolerance) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            let target = smaller_exact(
                MAX_RETREAT,
                distance + (mass - cap + cell) / rate,
                "half-cell retreat bound",
            );
            if equal_exact(&target, &distance, "saturation of the retreat parameter") {
                break;
            }
            let adjusted = columns.contracted(&motion, target);
            let Some(candidate) = self.trim(fit, &adjusted) else {
                break;
            };
            let Some(next) = candidate.mass(domain) else { break };
            match compare_with_tolerance(next, mass, tolerance) {
                Comparison::Greater | Comparison::Within => break,
                Comparison::Less => {}
            }
            rate = (mass - next) / (target - distance);
            distance = target;
            mass = next;
            *best = candidate;
        }
        Some(mass)
    }

    /// Place the fitted net in the source frame, trim it by the footprint
    /// and restore all analytic interfaces before checking the final Faces.
    fn clip(&self, fit: &Fit<'_>, mut positions: Vec<Vec3>, net: Net, collar: bool) -> Option<Trim> {
        let domain = fit.domain;
        let design = fit.design;
        let columns: Vec<_> = self
            .spans
            .iter()
            .enumerate()
            .map(|(i, s)| {
                s.present().then(|| {
                    // The middle can lie in an original bore. A material
                    // sample on the same column carries the retained wall.
                    let middle = (s.ends[0] + s.ends[1]) / 2;
                    if domain.inside[self.frame.index(&domain.grid, i, middle)] {
                        middle
                    } else {
                        s.ends[0]
                    }
                })
            })
            .collect();
        let grid = &domain.grid;
        let w = self.frame.axes[2];
        let depth = self.frame.count[2];
        let a = grid.at(w, 0);
        let h = (grid.at(w, depth) - a) / depth as f64;
        for p in &mut positions {
            *p = grid
                .frame
                .global(grid.cartesian(self.frame.lift(Vec2::new(p.x, p.y), a + h * p.z)));
        }
        let len = positions.len();
        let slab = net
            .finish(grid, positions.clone(), positions, &vec![false; len], collar)
            .ok()?;
        let mut trial = fit.world.clone();
        let b = slab.build_tool(&mut trial).ok()?;

        for k in [1, 2, 4] {
            let Some(mut profile) = self.frame.sweep(domain, design, &columns, k) else {
                continue;
            };

            let mut candidate = trial.clone();
            let Ok(a) = profile.build_profile(domain, &mut candidate) else {
                continue;
            };

            let Ok(body) = Domain::intersect(&mut candidate, a, b) else {
                continue;
            };
            let body = if let Some((masks, _)) = fit.masks {
                let Ok(final_body) = masks.finish(&mut candidate, body, domain, false, Some(&profile.cage)) else {
                    continue;
                };
                final_body
            } else {
                body
            };
            let faces: Vec<_> = candidate.body(body).faces().map(|f| f.id()).collect();
            if !candidate.check_faces(&faces).is_empty() {
                continue;
            }
            return Some(Trim {
                world: candidate,
                body,
                profile: profile.cage,
                thickness: slab.cage,
            });
        }
        None
    }
}

impl Domain {
    /// Returns the clipped Body and both editable cages. A chart follows the
    /// build direction and places any mirror perpendicular to the layers'
    /// axis. A reflection in the footprint requires the volume net instead.
    /// On uniform stock without excluded cells, unresolved gaps may be
    /// combined. Large stacks start with this compact fit. The compact fit
    /// adjusts free heights towards the accepted material mass. The caller
    /// verifies the final trimmed solid against the requested limits.
    ///
    /// # Preconditions
    /// The design belongs to this domain and its source exists in the World.
    ///
    /// # Errors
    /// Returns None without changing the World if no admissible fit closes.
    ///
    /// # Cost
    /// A fixed number of linear cell scans, followed by surface extraction
    /// and one or two solid Booleans for each fitted candidate.
    pub(crate) fn trimmed(
        &self,
        design: &Design,
        world: &mut World,
        masks: Option<(&Masks, Option<f64>)>,
    ) -> Option<(BodyId, Cage, Cage)> {
        if design.field().is_empty() {
            return None;
        }
        // Sheets on either side of a mirror are images of each other. A chart that the mirror
        // cuts across follows if there is no such pair, as for a print.
        let orders = [(true, false), (true, true), (false, false), (false, true)];
        let chosen = orders.into_iter().find_map(|(along, paired)| {
            let charts = self.charts(design, paired);
            let aligned = |c: &&Chart| {
                let [u, v, _] = c.frame.axes;
                let across = self.grid.mirror[u] || self.grid.mirror[v];
                if along { !across } else { across && !c.frame.periodic }
            };
            let compact = paired && self.grid.uniform() && !self.excluded.iter().any(|&v| v);
            charts.iter().filter(aligned).find_map(|c| {
                let fit = Fit {
                    domain: self,
                    design,
                    world,
                    masks,
                    compact: false,
                };
                let retry = compact && c.bands > 2;
                let first = retry && c.crowded();
                c.fit(&Fit { compact: first, ..fit }).or_else(|| {
                    if retry {
                        c.fit(&Fit { compact: !first, ..fit })
                    } else {
                        None
                    }
                })
            })
        })?;
        *world = chosen.world;
        Some((chosen.body, chosen.profile, chosen.thickness))
    }

    /// Rebuilds the edited control nets, without relaxing their positions.
    ///
    /// # Preconditions
    /// The source Body exists in the World. The World is scratch storage.
    ///
    /// # Errors
    /// Rejects open, folded, empty or disconnected results. The caller must
    /// discard the scratch World on failure.
    pub(crate) fn edited(&self, world: &mut World, cage: &Cage, thickness: Option<&Cage>) -> Result<BodyId, Failure> {
        let tool = thickness
            .map(|tool| Boundary::edited(tool).build_tool(world))
            .transpose()?;
        let a = Boundary::edited(cage).build_profile(self, world)?;
        if let Some(b) = tool {
            Self::intersect(world, a, b)
        } else {
            Ok(a)
        }
    }

    /// The two nets may only contribute one regular solid. The final names
    /// of Edges and Vertices are supplied by the owning feature afterwards.
    fn intersect(world: &mut World, profile: BodyId, slab: BodyId) -> Result<BodyId, Failure> {
        let body = Masks::apply(world, profile, &[slab], BoolOp::Intersect, Failure::Surface)?;
        if !world.check_topology(CheckScope::Operation).is_empty() {
            return Err(Failure::Surface);
        }
        Ok(body)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::surface::chart::{Projection, Span};

    #[test]
    fn a_mirror_maps_the_column_boundaries_of_the_controls_onto_each_other() {
        for count in 1..40 {
            for spans in 1..=count {
                assert_eq!(Row::boundary(count, spans, 0), 0);
                for k in 0..=spans {
                    let [a, b] = [k, spans - k].map(|k| Row::boundary(count, spans, k));
                    // The middle of an odd number of columns has no boundary.
                    assert!(
                        a + b == count || 2 * k == spans && count % 2 == 1,
                        "{count} {spans} {k}"
                    );
                }
            }
        }
    }

    #[test]
    fn only_a_rim_corner_between_two_unresolved_walls_needs_a_return() {
        let rise = |sides: [usize; 4]| {
            let mut chart = Chart {
                frame: Projection {
                    axes: [0, 1, 2],
                    count: [3, 3, 32],
                    periodic: false,
                },
                spans: vec![Span::default(); 9],
                cost: 0,
                extra: 0,
                bands: 1,
                opposing: false,
                refine: true,
                mixed: false,
            };
            let middle = 4;
            chart.spans[middle].ends[1] = 1;
            for (j, z) in chart.frame.neighbors(middle).into_iter().zip(sides) {
                chart.spans[j.unwrap()].ends[1] = z;
            }
            chart.corner_rise(middle, 1)
        };
        let expected = 16 - FIT_REACH;
        assert_eq!(rise([0, 17, 18, 1]), expected);
        assert_eq!(rise([1, 18, 17, 0]), expected);
        assert_eq!(rise([1, 17, 18, 1]), 0);
        assert_eq!(rise([0, 17, 1, 1]), 0);
        assert_eq!(rise([0, 17, 1 + 2 * FIT_REACH, 1]), 0);
        assert_eq!(rise([0, 17, 2 + WALL_HEIGHT, 1]), 0);
    }

    #[test]
    fn inserted_rows_reproduce_a_plane_and_do_not_mix_across_a_steep_wall() {
        let chart = Chart {
            frame: Projection {
                axes: [0, 1, 2],
                count: [2, 2, 32],
                periodic: false,
            },
            spans: [4, 6, 8, 24]
                .map(|z| Span {
                    ends: [0, z],
                    locked: [true, false],
                })
                .to_vec(),
            cost: 0,
            extra: 0,
            bands: 1,
            opposing: false,
            refine: true,
            mixed: false,
        };
        let heights: Vec<_> = chart.spans.iter().map(|s| s.ends.map(|z| z as f64)).collect();
        let row = |a, w| Row {
            coord: if a == 0 { 0.5 + w } else { 1.5 - w },
            sample: [a, a + 1],
            toward: Some((1 - a, w)),
        };
        for u in [0.125, 0.375] {
            for v in [0.125, 0.375] {
                assert_eq!(
                    chart.sample(&heights, row(0, u), row(0, v)),
                    [0.0, 4.0 + 2.0 * u + 4.0 * v]
                );
                assert_eq!(chart.sample(&heights, row(1, u), row(0, v)), [0.0, 6.0 - 2.0 * u]);
                assert_eq!(chart.sample(&heights, row(1, u), row(1, v)), [0.0, 24.0]);
            }
        }
    }
}
