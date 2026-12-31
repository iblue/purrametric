//! Graph charts on a Cartesian lattice or a periodic annulus. A chart replaces the turns of a stepped sheet by
//! a regular tensor-product net of heights. Its two graphs share a footprint, including
//! every hole. A vertical band connects the graphs on every loop of that footprint.

use super::fit::Run;
use std::{array, collections::BTreeMap};

use pm_numerics::{Comparison, Vec2, Vec3, compare_parameters, part_bound};

use super::{Boundary, Design, Domain, Grid, Net, SIDES};

/// A single ruled strip meets each graph at a sharp limit curve.
const STRIPS: usize = 1;
/// Four passes of a five-point stencil. Each increases the variance by two
/// fifths of a cell squared along each coordinate. The interpolation at the
/// corners then adds a quarter of a cell squared, before subdivision.
const DIFFUSION: usize = 4;
/// A two-cell smoothing length on the control polygon. The fourth
/// derivative of a beam scales as the inverse fourth power of length.
const RIM_WEIGHT: f64 = 16.0;
/// Twelve Jacobi sweeps extend the short wavelengths of rim offsets
/// over a band of roughly three cells in the interior.
const EXTEND: usize = 12;
/// Number of sides of a column in the footprint.
const SIDES_2D: usize = 4;
/// Share exchanged in each direction in one pass. The centre has the same share.
const SHARE: f64 = 1.0 / (SIDES_2D + 1) as f64;

/// The projection frame always has a right-handed ordering of the three axes.
/// The first two directions are u and v, the last is height.
#[derive(Clone, Copy)]
pub(super) struct Projection {
    pub(super) axes: [usize; 3],
    /// The last angular column shares its upper vertices with the first.
    pub(super) periodic: bool,
    pub(super) count: [usize; 3],
}

/// Evidence for the continuation of two disjoint tips on a transverse row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Turn {
    /// A solid path runs all the way around the rim.
    Joined,
    /// Two walls continue side by side, with a gap between them.
    Separate,
}

impl Projection {
    pub(super) fn new(grid: &Grid, axis: usize) -> Self {
        let axes = [(axis + 1) % 3, (axis + 2) % 3, axis];
        Self {
            axes,
            count: axes.map(|a| grid.n[a]),
            periodic: grid.polar() && axis == 2,
        }
    }

    fn coordinates(&self, p: [usize; 3]) -> [usize; 3] {
        self.axes.map(|a| p[a])
    }

    pub(super) fn index(&self, grid: &Grid, id: usize, z: usize) -> usize {
        let mut p = [0; 3];
        let [u, v, w] = self.axes;
        p[u] = id % self.count[0];
        p[v] = id / self.count[0];
        p[w] = z;
        grid.index(p)
    }

    /// A transverse row distinguishes a solid return around a rim from a
    /// pair of separate walls. Each wall must run across both columns at
    /// the height of its own tip. A common empty layer between the tips
    /// establishes a split. A complete return takes priority on either row.
    fn rim_turn(
        &self,
        columns: [usize; 2],
        side: usize,
        spans: &[Span],
        mut occupied: impl FnMut(usize, usize) -> bool,
    ) -> Option<Turn> {
        let [a, b] = columns.map(|i| spans[i].ends);
        let first = a[1].min(b[1]) - 1;
        let last = a[0].max(b[0]);
        let across = if side / 2 == 0 { [2, 3] } else { [0, 1] };
        let mut result = None;
        for d in across {
            let [Some(i), Some(j)] = columns.map(|k| self.neighbors(k)[d]) else {
                continue;
            };
            if (first..=last).all(|z| occupied(i, z) && occupied(j, z)) {
                return Some(Turn::Joined);
            }
            let both = columns
                .into_iter()
                .zip([a, b])
                .all(|(k, [lo, hi])| (lo..hi).any(|z| occupied(k, z) && occupied(i, z) && occupied(j, z)));
            if both && (first + 1..last).any(|z| !occupied(i, z) && !occupied(j, z)) {
                result = Some(Turn::Separate);
            }
        }
        result
    }

    pub(super) fn side(&self, side: usize) -> usize {
        2 * self.axes[side / 2] + side % 2
    }

    pub(super) fn corners(&self, id: usize) -> [usize; 4] {
        let u = self.count[0];
        let a = id + id / u;
        let next = if self.periodic && id / u + 1 == self.count[1] {
            id % u
        } else {
            a + u + 1
        };
        [a, a + 1, next, next + 1]
    }

    fn nodes(&self) -> usize {
        (self.count[0] + 1) * (self.count[1] + 1)
    }

    pub(super) fn neighbors(&self, id: usize) -> [Option<usize>; SIDES_2D] {
        let [u, v, _] = self.count;
        [
            (!id.is_multiple_of(u)).then(|| id - 1),
            (!(id + 1).is_multiple_of(u)).then_some(id + 1),
            if id >= u {
                Some(id - u)
            } else {
                self.periodic.then_some(id + u * (v - 1))
            },
            if id + u < u * v {
                Some(id + u)
            } else {
                self.periodic.then_some(id % u)
            },
        ]
    }
}

/// Occupied intervals are half-open in layers. Empty intervals have both ends zero.
/// Locks protect the two heights independently on interfaces.
#[derive(Clone, Copy, Default)]
struct Span {
    ends: [usize; 2],
    locked: [bool; 2],
}

impl Span {
    fn present(&self) -> bool {
        self.ends[1] > self.ends[0]
    }
}

/// One point of the footprint shared by both sheets and all incident strips.
/// A common occupied layer keeps its original corners connected through material.
#[derive(Clone, Copy, Default)]
struct Vertex {
    /// Mean of the heights of the incident columns, accumulated before division.
    sums: [f64; 2],
    raw: [usize; 2],
    count: usize,
    /// The layers occupied in common by all the incident columns.
    overlap: [usize; 2],
    /// Required exact heights, coming only from protected CAD Faces.
    fixed: [Option<usize>; 2],
}

impl Vertex {
    fn include(&mut self, span: Span, heights: [f64; 2]) -> Option<()> {
        if self.count == 0 {
            self.overlap = span.ends;
        }
        self.count += 1;
        for (total, z) in self.raw.iter_mut().zip(span.ends) {
            *total += z;
        }
        for (total, z) in self.sums.iter_mut().zip(heights) {
            *total += z;
        }
        self.overlap[0] = self.overlap[0].max(span.ends[0]);
        self.overlap[1] = self.overlap[1].min(span.ends[1]);
        (self.overlap[0] < self.overlap[1]).then_some(())
    }

    /// The mean over the incident columns, overridden by either exact interface.
    fn levels(&self, sums: [f64; 2]) -> Option<[f64; STRIPS + 1]> {
        let [a, b] = array::from_fn(|end| self.fixed[end].map_or(sums[end] / self.count as f64, |z| z as f64));
        match compare_parameters(a, b) {
            Comparison::Less => {}
            Comparison::Within | Comparison::Greater => return None,
        }
        Some([a, b])
    }

    fn fix(&mut self, side: usize, z: usize) -> Option<()> {
        if self.fixed[side].replace(z).is_some_and(|h| h != z) {
            return None;
        }
        Some(())
    }
}

/// The envelope of the occupied layers of each column. A layered chart
/// recovers the interior gaps during fitting. Cost counts control polygons.
struct Chart {
    frame: Projection,
    spans: Vec<Span>,
    cost: usize,
    /// Additional gaps beyond the first in each column.
    extra: usize,
    /// Number of pairs of regular sheets covering the full projection.
    bands: usize,
    /// Opposite tips occur in adjacent columns of the same opening.
    opposing: bool,
    /// A uniform print chart can resolve deep steps by inserting control rows.
    refine: bool,
    /// Some wall on an end plane of the block is only partly on a kept Face.
    mixed: bool,
}

impl Chart {
    /// Scanning in cell index order encounters each column from bottom to top.
    /// A column may span an isolated notch at the outer boundary, where the
    /// adjacent columns bound the material on the inside. A paired chart
    /// can represent a gap. Neither chart absorbs any protected riser.
    fn find(domain: &Domain, design: &Design, axis: usize, paired: bool) -> Option<Self> {
        let grid = &domain.grid;
        let frame = Projection::new(grid, axis);
        let [nu, nv, _] = frame.count;
        let mut spans = vec![Span::default(); nu * nv];
        let mut gaps = vec![0usize; spans.len()];
        let mut extra = 0;
        let mut intervals = 1;
        let mut opposing = false;
        let mut mixed = false;
        for (i, &solid) in design.material.iter().enumerate() {
            if !solid {
                continue;
            }
            let [u, v, z] = frame.coordinates(grid.coordinates(i));
            let id = u + v * nu;
            let span = &mut spans[id];
            if !span.present() {
                span.ends[0] = z;
            } else if span.ends[1] != z {
                extra += usize::from(gaps[id] > 0);
                gaps[id] += 1;
                intervals = intervals.max(gaps[id] + 1);
            }
            span.ends[1] = z + 1;
        }
        let mut cost = 0;
        let mut stepped = paired && intervals > 1;
        if paired && !stepped {
            return None;
        }
        for id in 0..spans.len() {
            let span = spans[id];
            if !span.present() {
                continue;
            }
            let [lo, hi] = span.ends;
            if !paired && gaps[id] > 0 && frame.periodic {
                // A single missing free layer is below the support of
                // a web graph. Preserve deeper and prescribed gaps.
                let missing = (lo..hi).filter(|&z| !design.material[frame.index(grid, id, z)]).count();
                if missing > 1
                    || (lo..hi).any(|z| {
                        let i = frame.index(grid, id, z);
                        domain.required[i] || domain.excluded[i]
                    })
                {
                    return None;
                }
            } else if !paired && gaps[id] > 0 {
                let mut inside = false;
                let mut outside = false;
                for neighbor in frame.neighbors(id) {
                    if let Some(j) = neighbor.filter(|&j| spans[j].present()) {
                        let [a, b] = spans[j].ends;
                        if gaps[j] > 0 || a > lo || b < hi {
                            return None;
                        }
                        inside = true;
                    } else {
                        outside = true;
                    }
                }
                if !inside
                    || !outside
                    || grid.support.is_some()
                    || (lo..hi).any(|z| {
                        let i = frame.index(grid, id, z);
                        domain.required[i] || domain.excluded[i]
                    })
                {
                    return None;
                }
            }
            // The bed is one complete planar sheet with a common rim.
            if grid.support.is_some() && lo != 0 {
                return None;
            }
            cost += 2;
            for (end, z) in [lo, hi - 1].into_iter().enumerate() {
                let key = (frame.index(grid, id, z), frame.side(SIDES_2D + end));
                let plane = if end == 0 { 0 } else { frame.count[2] };
                spans[id].locked[end] = span.ends[end] == plane || domain.protected.contains_key(&key);
            }
            for (s, neighbor) in frame.neighbors(id).into_iter().enumerate() {
                let side = frame.side(s);
                let adjacent = neighbor.map_or_else(Span::default, |j| spans[j]);
                if adjacent.present() {
                    if lo >= adjacent.ends[1] || hi <= adjacent.ends[0] {
                        let j = neighbor.expect("occupied neighboring column");
                        let columns = [id, j];
                        let begin = hi.min(adjacent.ends[1]);
                        let end = lo.max(adjacent.ends[0]);
                        let free_turn = || {
                            end - begin <= slab::FIT_REACH
                                && columns.into_iter().all(|c| {
                                    (begin - 1..=end).all(|z| {
                                        let i = frame.index(grid, c, z);
                                        !domain.required[i] && !domain.excluded[i]
                                    })
                                })
                        };
                        if !paired {
                            return None;
                        }
                        if !free_turn() {
                            let turn =
                                frame.rim_turn(columns, s, &spans, |k, z| design.material[frame.index(grid, k, z)])?;
                            opposing |= turn == Turn::Separate;
                        }
                    }
                    stepped |= span.ends != adjacent.ends;
                    // An internal riser disappears. A protected one cannot be absorbed.
                    if (lo..hi).any(|z| domain.protected.contains_key(&(frame.index(grid, id, z), side))) {
                        return None;
                    }
                } else {
                    cost += STRIPS;
                    let label = |z: usize| domain.protected.get(&(frame.index(grid, id, z), side));
                    // A paired fit spans stock cuts. A gap removed by
                    // the final Boolean contributes no wall to match.
                    let differs = (lo + 1..hi)
                        .any(|z| (!paired || domain.inside[frame.index(grid, id, z)]) && label(z) != label(lo));
                    // The end plane of a block supplies kept and free stretches alike.
                    if differs && !(grid.block && neighbor.is_none()) {
                        return None;
                    }
                    mixed |= differs;
                    if (lo..hi).any(|z| label(z).is_some()) {
                        spans[id].locked = [true; 2];
                    }
                }
            }
        }
        // A uniform extrusion has no stair turns to absorb.
        let bands = if paired { intervals.next_multiple_of(2) } else { 1 };
        stepped.then_some(Self {
            frame,
            spans,
            cost,
            extra,
            bands,
            opposing,
            refine: (grid.support.is_some() || frame.periodic) && grid.uniform() && bands == 1,
            mixed,
        })
    }

    /// Neumann diffusion on each sheet. Every exchange is paired with an
    /// equal and opposite exchange. Neither holes nor locked regions leak.
    fn diffuse(&self) -> Vec<[f64; 2]> {
        self.relax(
            self.spans.iter().map(|s| s.ends.map(|z| z as f64)).collect(),
            |i, end| {
                let span = self.spans[i];
                span.present() && !span.locked[end]
            },
        )
    }

    /// The Dirichlet samples outside the moving set are not exchanged with
    /// adjacent columns. A Neumann condition holds on the moving portion.
    fn relax(&self, mut heights: Vec<[f64; 2]>, moving: impl Fn(usize, usize) -> bool) -> Vec<[f64; 2]> {
        let mut next = heights.clone();
        for _ in 0..DIFFUSION {
            for i in 0..self.spans.len() {
                let neighbors = self.frame.neighbors(i);
                for end in 0..2 {
                    if !moving(i, end) {
                        continue;
                    }
                    let mut delta = 0.0;
                    for j in neighbors.into_iter().flatten() {
                        if moving(j, end) && !self.steep(i, j) {
                            delta += heights[j][end] - heights[i][end];
                        }
                    }
                    next[i][end] = heights[i][end] + SHARE * delta;
                }
            }
            std::mem::swap(&mut heights, &mut next);
        }
        heights
    }

    /// Fit each boundary loop with prescribed corners where a protected
    /// Face meets it. Harmonic extension carries the offsets into each
    /// sheet. An interior vertex is shared by four incident columns.
    fn shifts(&self, vertices: &[Vertex]) -> Option<Vec<[Vec2; 2]>> {
        let f = self.frame;
        let width = f.count[0] + 1;
        let mut next = BTreeMap::new();
        const EDGES: [[usize; 2]; SIDES_2D] = [[2, 0], [1, 3], [0, 1], [3, 2]];
        for (i, s) in self.spans.iter().enumerate() {
            if !s.present() {
                continue;
            }
            let corners = f.corners(i);
            for (side, neighbor) in f.neighbors(i).into_iter().enumerate() {
                if neighbor.is_none_or(|j| !self.spans[j].present()) {
                    let [a, b] = EDGES[side].map(|k| corners[k]);
                    next.insert(a, b).is_none().then_some(())?;
                }
            }
        }
        let pinned = |i: usize| vertices[i].fixed.iter().any(Option::is_some);
        let mut coordinates = vec![[Vec2::ZERO; 2]; vertices.len()];
        for (i, v) in vertices.iter().enumerate() {
            if v.count > 0 {
                let [a, b] = v.levels(v.sums)?;
                coordinates[i] = [Vec2::new((i % width) as f64, (i / width) as f64), Vec2::new(a, b)];
            }
        }
        let mut shifts = vec![[Vec2::ZERO; 2]; vertices.len()];
        while let Some((&start, _)) = next.first_key_value() {
            let mut ids = vec![start];
            let mut cursor = next.remove(&start)?;
            while cursor != start {
                ids.push(cursor);
                cursor = next.remove(&cursor)?;
            }
            let n = ids.len();
            let fixed = (0..n).filter(|&i| pinned(ids[i])).collect();
            let strand = pm_subd::Strand::new(n, true, fixed);
            let cyclic = strand.is_cyclic();
            for (from, length) in strand.runs() {
                if !cyclic && length == 1 {
                    continue;
                }
                let index = |i: usize| ids[(i + from) % n];
                for pair in 0..2 {
                    let points = (0..length + usize::from(!cyclic))
                        .map(|k| coordinates[index(k)][pair])
                        .collect();
                    let fit = Run { points, cyclic }.smooth(RIM_WEIGHT)?;
                    for (j, p) in fit.into_iter().enumerate() {
                        let i = index(j);
                        if !pinned(i) {
                            shifts[i][pair] = p - coordinates[i][pair];
                        }
                    }
                }
            }
        }
        let mut scratch = shifts.clone();
        for _ in 0..EXTEND {
            for (i, p) in vertices.iter().enumerate() {
                if p.count == SIDES_2D && !pinned(i) {
                    scratch[i] = array::from_fn(|k| {
                        (shifts[i - 1][k] + shifts[i + 1][k] + shifts[i - width][k] + shifts[i + width][k]) * 0.25
                    });
                }
            }
            std::mem::swap(&mut shifts, &mut scratch);
        }
        Some(shifts)
    }

    /// One quad per column end, one strip of quads per exposed wall. The two
    /// graphs and intermediate wall rings use the same planar node indices.
    /// None if a wall has several labels, which one strip of quads cannot carry.
    fn build(self, domain: &Domain) -> Option<Boundary> {
        if self.mixed {
            return None;
        }
        let grid = &domain.grid;
        let f = self.frame;
        let n = f.nodes();
        let mut vertices = vec![Vertex::default(); n];
        let heights = self.diffuse();
        let mut net = Net::default();
        for (id, &span) in self.spans.iter().enumerate() {
            if !span.present() {
                continue;
            }
            let [lo, hi] = span.ends;
            let ids = f.corners(id);
            for j in ids {
                vertices[j].include(span, heights[id])?;
            }
            for (end, z) in [lo, hi - 1].into_iter().enumerate() {
                let s = SIDES_2D + end;
                let side = f.side(s);
                let cell = f.index(grid, id, z);
                let key = (cell, side);
                let corners = SIDES[s].map(|v| ids[v % SIDES_2D] + STRIPS * n * end);
                if domain.protected.contains_key(&key) {
                    for j in ids {
                        vertices[j].fix(end, span.ends[end])?;
                    }
                }
                net.add(
                    corners.to_vec(),
                    super::Patch::Cap,
                    domain.interfaces.get(&key).copied(),
                )
                .ok()?;
            }
            for (s, neighbor) in f.neighbors(id).into_iter().enumerate() {
                if neighbor.is_some_and(|i| self.spans[i].present()) {
                    continue;
                }
                let side = f.side(s);
                let cell = f.index(grid, id, lo);
                let key = (cell, side);
                let edge = SIDES[s].map(|v| ids[v % SIDES_2D]);
                if domain.protected.contains_key(&key) {
                    for j in edge {
                        vertices[j].fix(0, lo)?;
                        vertices[j].fix(1, hi)?;
                    }
                }
                for strip in 0..STRIPS {
                    let corners = SIDES[s].map(|v| ids[v % SIDES_2D] + (strip + v / SIDES_2D) * n);
                    net.add(
                        corners.to_vec(),
                        domain.patch(cell, side, true),
                        domain.interfaces.get(&key).copied(),
                    )
                    .ok()?;
                }
            }
        }
        let mut positions = vec![Vec3::ZERO; n * (STRIPS + 1)];
        let mut original = positions.clone();
        let mut locked = vec![false; positions.len()];
        let [u, v, w] = f.axes;
        let low = grid.local_position(0);
        let high = grid.local_position(grid.node_count() - 1);
        let bed = grid.support.is_some();
        let width = f.count[0] + 1;
        let shift = self.shifts(&vertices)?;
        for (i, vertex) in vertices.iter().enumerate() {
            if vertex.count == 0 {
                continue;
            }
            let mut local: [f64; 3] = low.into();
            local[u] = part_bound(low[u], high[u], f.count[0], i % width);
            local[v] = part_bound(low[v], high[v], f.count[1], i / width);
            let raw = vertex.levels(vertex.raw.map(|z| z as f64))?;
            let [plan, depth] = shift[i];
            let mut fair = vertex.levels(vertex.sums)?;
            fair[0] += depth.x;
            fair[1] += depth.y;
            if !matches!(compare_parameters(fair[0], fair[1]), Comparison::Less) {
                return None;
            }
            for k in 0..=STRIPS {
                let j = i + k * n;
                locked[j] = match k {
                    0 => vertex.fixed[0].is_some(),
                    STRIPS => vertex.fixed[1].is_some(),
                    _ => vertex.fixed.iter().all(Option::is_some),
                };
                let point = |z: f64, change: Vec2| {
                    let mut p = local;
                    p[u] += change.x * (high[u] - low[u]) / f.count[0] as f64;
                    p[v] += change.y * (high[v] - low[v]) / f.count[1] as f64;
                    p[w] = low[w] + (high[w] - low[w]) * (z / f.count[2] as f64);
                    let q = grid.frame.global(Vec3::from(p));
                    if locked[j] { q } else { grid.confine(q, bed && k == 0) }
                };
                original[j] = point(raw[k], Vec2::ZERO);
                positions[j] = point(fair[k], plan);
            }
        }
        net.finish(grid, original, positions, &locked, true).ok()
    }
}

impl Domain {
    /// Prefer projections with fewer secondary gaps to track between
    /// columns, then fewer control polygons. Resolve equal costs by the
    /// axis number in the fitted frame. A build keeps the bed axis.
    fn charts(&self, design: &Design, paired: bool) -> Vec<Chart> {
        let grid = &self.grid;
        // Layer units represent equal physical volumes only on a uniform grid.
        if grid.cylinder
            && !grid.pole
            && !grid.extrude
            && grid.uniform()
            && !paired
            && grid.sectors == 1
            && grid.support.is_none()
        {
            return Chart::find(self, design, 2, false).into_iter().collect();
        }
        if (paired && grid.support.is_some()) || grid.polar() || grid.extrude {
            return Vec::new();
        }
        let first = if grid.support.is_some() { 2 } else { 0 };
        let mut charts: Vec<_> = (first..3)
            .filter(|&a| grid.uniform_axis(a))
            .filter_map(|a| Chart::find(self, design, a, paired))
            .collect();
        charts.sort_unstable_by_key(|c| (c.extra, c.cost, c.frame.axes[2]));
        charts
    }

    /// The least expensive admissible single-cage chart.
    pub(super) fn chart(&self, design: &Design) -> Option<Boundary> {
        if !self.grid.block || !self.grid.uniform() {
            return None;
        }
        self.charts(design, false).into_iter().find_map(|c| c.build(self))
    }
}

#[cfg(test)]
mod tests;

mod slab;
