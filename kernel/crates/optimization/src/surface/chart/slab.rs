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

mod columns;
mod fold;
mod joints;
use columns::Columns;
use joints::Layer;

/// One control interval for two column widths, matching the finest implicit
/// design basis. Each successive band adds a control row on every side.
const STRIDE: usize = 2;
/// The cubic basis extends two control intervals from each ordinate.
pub(super) const FIT_REACH: usize = 2 * STRIDE;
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
}

impl Row {
    /// Distribute controls according to the transverse sampling density, with
    /// a linear extension through either end. Average the nearest pair of
    /// columns at an interior control. At either end use only the last column.
    fn rows(grid: &crate::grid::Grid, axis: usize, padding: usize) -> Vec<Self> {
        let count = grid.n[axis];
        let lo = grid.at(axis, 0);
        let hi = grid.at(axis, count);
        let spans = count.div_ceil(STRIDE);
        let step = (hi - lo) / spans as f64;
        let mut rows = Vec::with_capacity(spans + 1 + 2 * padding);
        for i in (1..=padding).rev() {
            rows.push(Self {
                coord: lo - step * i as f64,
                sample: [0, 1],
            });
        }
        for k in 0..=spans {
            // The product of two valid axis lengths can exceed a 32-bit index.
            let at = ((k as u64 * count as u64 + (spans / 2) as u64) / spans as u64) as usize;
            rows.push(Self {
                coord: if grid.uniform_axis(axis) {
                    part_bound(lo, hi, spans, k)
                } else {
                    grid.at(axis, at)
                },
                sample: [at.saturating_sub(1), (at + 1).min(count)],
            });
        }
        for i in 1..=padding {
            rows.push(Self {
                coord: hi + step * i as f64,
                sample: [count - 1, count],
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
    /// Each padded layer is a closed rectangular net. Account for all six
    /// sides before allocating the tool. A native cage preview splits each
    /// control quad into four quads of two triangles each.
    fn new(chart: &Chart, bands: usize, compact: bool) -> Option<Self> {
        const TRIANGLES_PER_QUAD: usize = 4 * 2;
        let [nx, ny, _] = chart.frame.count;
        let mut budget = pm_subd::SUBD_TRIANGLES_MAX / TRIANGLES_PER_QUAD;
        for i in 1..=bands {
            let u = nx.div_ceil(STRIDE) + 2 * i;
            let v = ny.div_ceil(STRIDE) + 2 * i;
            let quads = (u + 1).checked_mul(v + 1)? - 1;
            budget = budget.checked_sub(quads.checked_mul(2)?)?;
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
    target: [f64; 2],
    outer: [bool; 2],
}

impl Chart {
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
            front.push_back(i);
            distance[i] = 0;
        }
        while let Some(i) = front.pop_front() {
            let mut sum = [0.0; 2];
            let mut count = 0;
            for j in self.frame.neighbors(i).into_iter().flatten() {
                if distance[j] == usize::MAX {
                    distance[j] = distance[i] + 1;
                    front.push_back(j);
                } else if distance[j] < distance[i] {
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
                if distance[i] > STRIDE
                    && let Some(ext) = &extension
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
        let mut stack = Stack::new(self, columns.bands, compact)?;
        let depth = self.frame.count[2];
        for (i, col) in self.spans.iter().enumerate() {
            if col.present() {
                stack.column(i, columns.at(i), depth);
            }
        }
        let mut positions = Vec::new();
        let mut net = Net::default();
        let mut layers = Vec::with_capacity(columns.bands);
        for (j, h) in stack.layers.into_iter().enumerate() {
            let extension = compact.then(|| Extension {
                target: Stack::band([0.0, depth as f64], j, columns.bands, depth, stack.reach),
                outer: [j == 0, j + 1 == columns.bands],
            });
            layers.push(self.layer(
                domain,
                &self.extended(h, extension),
                j + 1,
                extension,
                &mut positions,
                &mut net,
            )?);
        }
        let grid = &domain.grid;
        if layers.len() > 1 && self.frame.axes[..2].iter().all(|&a| grid.uniform_axis(a)) {
            self.close_joints(&layers, columns, &mut positions);
            if let Some((ring, folded)) = self.fold(domain, columns, &layers, &positions)
                && let Some(result) = self.clip(fit, ring, folded, true)
            {
                return Some(result);
            }
        }
        self.clip(fit, positions, net, false)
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
        extension: Option<Extension>,
        positions: &mut Vec<Vec3>,
        net: &mut Net,
    ) -> Option<Layer> {
        let grid = &domain.grid;
        let f = self.frame;
        let [nx, _, nz] = f.count;
        let [u, v, _] = f.axes;
        let rows = |axis: usize| Row::rows(grid, axis, padding);
        let x = rows(u);
        let y = rows(v);
        let width = x.len();
        let count = y.len() * width;
        let offset = positions.len();
        positions.resize(offset + 2 * count, Vec3::ZERO);
        let sample = |i: usize, j: usize| {
            let [x0, x1] = x[i].sample;
            let [y0, y1] = y[j].sample;
            let mut sum = [0.0; 2];
            for v in y0..y1 {
                for u in x0..x1 {
                    for (s, z) in sum.iter_mut().zip(heights[u + v * nx]) {
                        *s += z;
                    }
                }
            }
            sum.map(|z| z / ((x1 - x0) * (y1 - y0)) as f64)
        };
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
                if i + 1 == width || j + 1 == y.len() {
                    continue;
                }
                let ids = [p, p + 1, p + width, p + width + 1];
                for (s, yes) in [i == 0, i + 2 == width, j == 0, j + 2 == y.len(), true, true]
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
        let columns = Columns::new(self, domain, fit.design, fit.compact, fit.masks.is_some());
        let mut result = self.trim(fit, &columns)?;
        let limit = if fit.compact && domain.grid.block {
            Some(fit.design.mass)
        } else {
            fit.masks.and_then(|(_, cap)| cap)
        };
        if let Some(cap) = limit
            && domain.grid.uniform()
        {
            self.balance(fit, &columns, cap, &mut result);
        }
        Some(result)
    }

    /// On a uniform grid a unit displacement removes one cell per free
    /// end before smoothing. Refine that estimate by the change in volume
    /// after all Booleans. Leave one cell of margin at the requested bound.
    fn balance(&self, fit: &Fit<'_>, columns: &Columns, cap: f64, best: &mut Trim) {
        let domain = fit.domain;
        let Some(mut mass) = best.mass(domain) else { return };
        let grid = &domain.grid;
        let cell = domain.kg_per_volume * (0..3).map(|a| grid.at(a, 1) - grid.at(a, 0)).product::<f64>();
        let tolerance = MEASURE_ACCURACY * domain.mass;
        let motion = columns.motion(self, domain);
        let mut rate = motion.iter().map(|[a, b]| a - b).sum::<f64>() * cell;
        let mut distance = 0.0;
        for _ in 0..RETREAT_PASSES {
            match compare_with_tolerance(mass, cap, tolerance) {
                Comparison::Less | Comparison::Within => return,
                Comparison::Greater => {}
            }
            match compare_with_tolerance(rate, 0.0, tolerance) {
                Comparison::Less | Comparison::Within => return,
                Comparison::Greater => {}
            }
            let target = smaller_exact(
                MAX_RETREAT,
                distance + (mass - cap + cell) / rate,
                "half-cell retreat bound",
            );
            if equal_exact(&target, &distance, "saturation of the retreat parameter") {
                return;
            }
            let adjusted = columns.contracted(&motion, target);
            let Some(candidate) = self.trim(fit, &adjusted) else {
                return;
            };
            let Some(next) = candidate.mass(domain) else { return };
            match compare_with_tolerance(next, mass, tolerance) {
                Comparison::Greater | Comparison::Within => return,
                Comparison::Less => {}
            }
            rate = (mass - next) / (target - distance);
            distance = target;
            mass = next;
            *best = candidate;
        }
    }

    /// Place the fitted net in the source frame, trim it by the footprint
    /// and restore all analytic interfaces before checking the final Faces.
    fn clip(&self, fit: &Fit<'_>, mut positions: Vec<Vec3>, net: Net, collar: bool) -> Option<Trim> {
        let domain = fit.domain;
        let design = fit.design;
        let columns: Vec<_> = self
            .spans
            .iter()
            .map(|s| s.present().then_some((s.ends[0] + s.ends[1]) / 2))
            .collect();
        let grid = &domain.grid;
        let w = self.frame.axes[2];
        let depth = self.frame.count[2];
        let a = grid.at(w, 0);
        let h = (grid.at(w, depth) - a) / depth as f64;
        for p in &mut positions {
            *p = grid.frame.global(self.frame.lift(Vec2::new(p.x, p.y), a + h * p.z));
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

impl Boundary {
    fn build_profile(&mut self, domain: &Domain, world: &mut World) -> Result<BodyId, Failure> {
        let limit = self.limit()?;
        self.build(world, domain.source, &limit, domain.grid.support.map(|s| s.bed))
    }
}

impl Domain {
    /// Returns the clipped Body and both editable cages. A chart follows the
    /// build direction and places any mirror perpendicular to the layers'
    /// axis. A reflection in the footprint requires the volume net instead.
    /// On a uniform block without excluded cells, a failed exact layered
    /// fit can be retried with unresolved gaps combined. The compact fit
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
        let chosen = [false, true].into_iter().find_map(|paired| {
            let charts = self.charts(design, paired);
            let aligned = |c: &&Chart| {
                let [u, v, _] = c.frame.axes;
                !self.grid.mirror[u] && !self.grid.mirror[v]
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
                c.fit(&fit).or_else(|| {
                    if compact && c.bands > 2 {
                        c.fit(&Fit { compact: true, ..fit })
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
