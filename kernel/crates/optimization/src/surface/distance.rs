//! Signed distances to the filtered density contour. A narrow padded band continues
//! attached material through the stock so that the final trim can recover its Faces.
//! A diffusion of the distances removes the imprint of the design lattice.

mod seeds;
pub(crate) use seeds::{SEED_CAP, Seeds, THRESHOLDS};

use crate::{domain::Domain, element::Brick, grid::Grid, positive};
use pm_geometry::Frame;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MEASURE_ACCURACY, Vec3, clamp_exact, classify, compare_with_tolerance, larger_exact,
    smaller_exact, sqrt, total_order_key,
};
use std::{array, cmp::Reverse, collections::BTreeSet, sync::Arc};

/// Five ghost cells enclose the four-cell band used by the thickness walk.
const PAD: usize = 5;
const THICKNESS_BAND: f64 = 4.0;
/// The side of the box on the bed of a print, the lower one of the third axis.
const BED: usize = 4;
/// Sample a coarse density on 64 intervals, a refined one at 1.5 times that rate. The
/// intervals span the reference length in the scale of the fitted nets.
const COARSE: usize = 64;
const FINE: usize = 96;
/// Distance of a zero crossing from a sample in units of pitch.
const CUT_FLOOR: f64 = 0.02;
/// The surface tolerance includes the base error and the allowance per percent stiffness loss.
const BASE_ERROR: f64 = 0.7;
const ERROR_PER_PERCENT: f64 = 0.6;
/// The target error can use up to 28 percent of local half thickness and a sampling offset.
const THIN_SHARE: f64 = 0.28;
const THIN_OFFSET: f64 = 0.15;
/// A crest between two centres has at least this fraction of a cell of support.
const MIN_DEPTH: f64 = 0.4;
/// The smoothing radius is reached in three equal parts, each with a new distance
/// field and the original volume. One averaging step has a variance of a sixth of
/// a squared pitch along every axis.
const LAPS: usize = 3;
const STEPS_PER_VARIANCE: f64 = 6.0;
/// Rounding radius of a member relative to its half thickness, and the averages
/// that blend the radii of adjacent members.
const THIN_ROUNDING: f64 = 0.5;
const BLEND: usize = 6;
/// Rounding removes at most this part of the half thickness, so no member breaks.
const RETREAT: f64 = 0.4;
/// Evaluate one in three interface observations, estimating the gradient on either side.
const SAMPLE_STEP: usize = 3;
const DIFFERENCE: f64 = 0.3;
/// Refit after filling cavities. Forty bisections resolve a shift to about a trillionth of its range.
const REFITS: usize = 3;
const BISECTIONS: usize = 40;
const SHIFT_LIMIT: f64 = 20.0;
/// Reserve one fifth of a sample next to a required attachment during shrinking.
const BACKING: f64 = 0.2;

/// The samples of the box, the prescribed and the excluded ones among them, those outside the
/// stock, whose value only shapes the net beyond the trim, and the ghosts with the samples
/// they copy. Ghosts surround the box and lie behind the contacts of a recess or a bore. One
/// behind several contacts has several entries and takes the largest value. An open ghost lies
/// beyond a side without a contact. Established together with the field at sampling.
#[derive(Debug)]
struct Sites {
    keep: Vec<bool>,
    excluded: Vec<bool>,
    outside: Vec<bool>,
    inner: Vec<usize>,
    ghost: Vec<(usize, usize, bool)>,
}

/// A cell-centred, positive-inside field. The padding, dimensions and axes are
/// established together at sampling. Distances and thickness are in model units.
#[derive(Clone, Debug)]
pub(crate) struct Sdf {
    frame: Frame,
    low: Vec3,
    scale: f64,
    tolerance: f64,
    pitch: f64,
    n: [usize; 3],
    stride: [usize; 3],
    values: Vec<f64>,
    thickness: Vec<f64>,
    points: Vec<Vec3>,
    attached: [bool; 6],
    walls: [bool; 6],
    sites: Arc<Sites>,
}

impl Sdf {
    /// Trilinear interpolation of the final Helmholtz field on the CAD grid.
    /// The physical cell mask clips the contour and preserves required cells.
    /// With `skins`, a skin along a wall of the box that is thinner than half a sample still
    /// fills its samples.
    pub(crate) fn from_density(
        domain: &Domain,
        loss: f64,
        (nodal, eta): (&[f64], f64),
        volume: f64,
        hole: f64,
        skins: bool,
    ) -> Self {
        let grid = &domain.grid;
        let samples = if grid.n.into_iter().max().expect("three axes") >= COARSE {
            FINE
        } else {
            COARSE
        };
        let mut s = Self::sampled(domain, loss, samples, skins, |cell, frac| {
            grid.nodes(cell)
                .into_iter()
                .zip(Brick::weights(frac))
                .map(|(node, w)| nodal[node] * w)
                .sum::<f64>()
                - eta
        });
        if s.clean() {
            s.reset();
        }
        s.close(hole);
        for _ in 0..REFITS {
            s.balance(volume);
            if !s.clean() {
                break;
            }
            s.reset();
        }
        s.observe();
        s
    }

    /// Sample a connected sharp proposal when the prescribed seats
    /// form separate islands in the continuous field. The geometric
    /// volume correction takes place on the fitted net.
    pub(crate) fn from_material(domain: &Domain, loss: f64, material: &[bool]) -> Self {
        let mut s = Self::sampled(
            domain,
            loss,
            FINE,
            false,
            |cell, _| if material[cell] { 0.5 } else { -0.5 },
        );
        s.observe();
        s
    }

    /// Thicken all members by the given number of samples on every side and take the volume
    /// back from the stout ones. This joins pieces that a skin thinner than the samples held
    /// together.
    pub(crate) fn thickened(&self, samples: usize, volume: f64) -> Self {
        let mut s = self.clone();
        s.shift(-(samples as f64) * s.pitch);
        if s.clean() {
            s.reset();
        }
        s.balance(volume);
        s.observe();
        s
    }

    /// Round the shape at the given radius in model units and restore its volume.
    /// Steps of the design lattice below the radius and gaps
    /// narrower than `hole` disappear. Prescribed sites keep
    /// at least their depth and every member keeps its core.
    ///
    /// # Cost
    /// Six averages over the lattice per squared ratio of the radius to the pitch.
    pub(crate) fn smoothed(&self, radius: f64, hole: f64, volume: f64) -> Self {
        let mut s = self.clone();
        let sites = self.sites.clone();
        let ratio = radius / self.pitch;
        let steps = (STEPS_PER_VARIANCE * ratio * ratio / LAPS as f64).round() as usize;
        let share = self.mobility(radius);
        for _ in 0..LAPS {
            for _ in 0..steps {
                s.extend(|_| false);
                let old = s.values.clone();
                for &i in &sites.inner {
                    let mean = self.stride.iter().map(|&d| old[i - d] + old[i + d]).sum::<f64>() / 6.0;
                    s.values[i] = old[i] + (mean - old[i]) * (0.5 * share[i]);
                }
            }
            for &i in &sites.inner {
                if sites.keep[i] {
                    s.values[i] = larger_exact(s.values[i], self.values[i], "depth of a retained site");
                } else if sites.excluded[i] {
                    s.values[i] = smaller_exact(s.values[i], self.values[i], "depth of an excluded site");
                } else {
                    s.values[i] = larger_exact(s.values[i], self.core(i), "retreat within a member");
                }
            }
            s.reset();
            s.close(hole);
            s.balance(volume);
        }
        s.observe();
        s
    }

    /// Fill the space under every face that leans out over the bed too far. `drop` is the sine
    /// of the largest admissible angle from the vertical. The volume is taken back between the
    /// fillings. The last one can leave a tenth too much under a wide overhang, which an even
    /// offset of the fitted net removes without changing a slope.
    ///
    /// # Preconditions
    /// The third axis of the lattice is the build direction.
    ///
    /// # Cost
    /// Three new distance fields with a volume search each.
    pub(crate) fn propped(&self, drop: f64, volume: f64) -> Self {
        let mut s = self.clone();
        for _ in 0..LAPS {
            s.prop(drop);
            s.reset();
            s.balance(volume);
        }
        s.prop(drop);
        s.observe();
        s
    }

    /// Give every sample at least the distance of the one above it less the drop over a layer.
    /// Below a face at the limit angle the distance falls by just this amount. The ghosts
    /// below the bed take part, so that walls run straight through its plane.
    fn prop(&mut self, drop: f64) {
        let sites = self.sites.clone();
        let up = self.stride[2];
        for i in (0..self.values.len() - up).rev() {
            if !sites.excluded[i] {
                let least = self.values[i + up] - drop * self.pitch;
                self.values[i] = larger_exact(self.values[i], least, "support of the layer above");
            }
        }
    }

    /// Share of the full averaging step at every sample. A member rounds at no more than
    /// a part of its half thickness, which keeps the section of a slender strut. The
    /// share is a squared ratio of radii and varies gradually between members.
    fn mobility(&self, radius: f64) -> Vec<f64> {
        let mut share: Vec<_> = self
            .thickness
            .iter()
            .map(|&half| {
                if !positive(half) {
                    return 1.0;
                }
                let ratio = smaller_exact(THIN_ROUNDING * half / radius, 1.0, "full rounding of a thick member");
                ratio * ratio
            })
            .collect();
        for _ in 0..BLEND {
            let old = share.clone();
            for &i in &self.sites.inner {
                let mean = self.stride.iter().map(|&d| old[i - d] + old[i + d]).sum::<f64>() / 6.0;
                share[i] = (mean + old[i]) * 0.5;
            }
        }
        share
    }

    /// Continue attached material into the ghost cells, put air beyond the
    /// open sides and restore unit gradients.
    fn reset(&mut self) {
        self.extend(|open| open);
        self.redistance();
    }

    /// Copy the field into the ghosts, except for those that `air` selects by their open side.
    fn extend(&mut self, air: impl Fn(bool) -> bool) {
        let sites = self.sites.clone();
        for &(i, _, _) in &sites.ghost {
            self.values[i] = f64::NEG_INFINITY;
        }
        for &(i, source, _) in sites.ghost.iter().filter(|&&(_, _, open)| !air(open)) {
            self.values[i] = larger_exact(self.values[i], self.values[source], "union of the continued members");
        }
    }

    /// The samples outside the stock behind a contact, each with the last sample of the stock
    /// before that contact. A shallow recess has them beyond the box.
    fn behind(&self, domain: &Domain) -> Vec<(usize, usize, bool)> {
        let grid = &domain.grid;
        let mut facing = vec![[false; 6]; grid.count()];
        for contact in &domain.contacts {
            facing[contact.cell][contact.side] = true;
        }
        let image = |i: usize, axis: usize| {
            let mut p = self.coordinates(i);
            p[axis] = self.n[axis] - 1 - p[axis];
            self.index(p)
        };
        let mut ghosts = BTreeSet::new();
        for i in 0..self.values.len() {
            let p = self.coordinates(i);
            if !self.interior(p, PAD) {
                continue;
            }
            let (cell, _) = grid.locate(self.local(p));
            for side in (0..facing[cell].len()).filter(|&side| facing[cell][side]) {
                let stride = self.stride[side / 2];
                let mut out = i;
                for _ in 0..PAD {
                    out = if side % 2 == 1 { out + stride } else { out - stride };
                    let at = self.coordinates(out);
                    if self.interior(at, PAD) && domain.inside[grid.locate(self.local(at)).0] {
                        break;
                    }
                    let mut images = vec![(out, i)];
                    for axis in (0..3).filter(|&axis| grid.mirror[axis]) {
                        let copies: Vec<_> = images.iter().map(|&(i, j)| (image(i, axis), image(j, axis))).collect();
                        images.extend(copies);
                    }
                    ghosts.extend(images.into_iter().map(|(i, source)| (i, source, false)));
                }
            }
        }
        ghosts.into_iter().collect()
    }

    /// Fill gaps narrower than the given width and enclosed cavities.
    fn close(&mut self, width: f64) {
        if !positive(width) {
            return;
        }
        self.shift(-width * 0.5);
        if self.clean() {
            self.reset();
        }
        self.shift(width * 0.5);
    }

    /// The least value of a sample after a loss of material.
    fn core(&self, i: usize) -> f64 {
        if positive(self.values[i]) {
            self.values[i] - RETREAT * self.thickness[i]
        } else {
            f64::NEG_INFINITY
        }
    }

    /// Move the contour inward by an offset without giving up prescribed sites.
    fn shift(&mut self, offset: f64) {
        let sites = self.sites.clone();
        for &i in &sites.inner {
            let d = self.values[i] - offset;
            self.values[i] = if sites.keep[i] {
                larger_exact(d, BACKING * self.pitch, "backing at a retained site")
            } else if sites.excluded[i] {
                smaller_exact(d, -BACKING * self.pitch, "excluded site")
            } else {
                d
            };
        }
        self.reset();
    }

    /// Shift the contour until it encloses the given volume. A member keeps its core,
    /// so stout members give up more material than slender ones.
    fn balance(&mut self, volume: f64) {
        self.measure_thickness();
        let pitch = self.pitch;
        let target = volume / (pitch * pitch * pitch);
        let sites = self.sites.clone();
        let core: Vec<_> = sites.inner.iter().map(|&i| self.core(i)).collect();
        let shifted =
            |value: f64, core: f64, offset: f64| larger_exact(value - offset, core, "retreat within a member");
        let mut lo = -SHIFT_LIMIT * self.scale;
        let mut hi = -lo;
        for _ in 0..BISECTIONS {
            let offset = (lo + hi) * 0.5;
            let cells = sites
                .inner
                .iter()
                .zip(&core)
                .filter(|&(&i, _)| !sites.outside[i])
                .map(|(&i, &core)| {
                    clamp_exact(
                        shifted(self.values[i], core, offset) / pitch + 0.5,
                        0.0,
                        1.0,
                        "fraction swept by the plane inside a sample",
                    )
                })
                .sum::<f64>();
            match compare_with_tolerance(cells, target, MEASURE_ACCURACY * target) {
                Comparison::Less => hi = offset,
                Comparison::Greater => lo = offset,
                Comparison::Within => {
                    lo = offset;
                    hi = offset;
                    break;
                }
            }
        }
        let offset = (lo + hi) * 0.5;
        for (&i, &core) in sites.inner.iter().zip(&core) {
            self.values[i] = shifted(self.values[i], core, offset);
        }
        self.shift(0.0);
    }

    /// Derive the local thickness and the surface points of a finished field.
    fn observe(&mut self) {
        self.measure_thickness();
        self.sample();
    }

    fn size(grid: &Grid, pitch: f64) -> [usize; 3] {
        array::from_fn(|a| (((grid.at(a, grid.n[a]) - grid.at(a, 0)) / pitch).round() as usize).max(1))
    }

    fn sampled(domain: &Domain, loss: f64, samples: usize, skins: bool, sample: impl Fn(usize, Vec3) -> f64) -> Self {
        let grid = &domain.grid;
        let scale = grid.net_scale();
        let pitch = scale * Grid::REFERENCE_LENGTH / samples as f64;
        let size = Self::size(grid, pitch);
        // Centre the sampled box even when a short side spans a
        // nonintegral number of pitches. Every reflected cell then has
        // an exact index partner across the prescribed plane.
        let low = Vec3::from(array::from_fn(|a| {
            (grid.at(a, 0) + grid.at(a, grid.n[a]) - size[a] as f64 * pitch) * 0.5
        }));
        let n = size.map(|s| s + 2 * PAD);
        let stride = [1, n[0], n[0] * n[1]];
        let count = n.into_iter().product();
        let mut s = Self {
            frame: grid.frame,
            low,
            scale,
            tolerance: (BASE_ERROR + ERROR_PER_PERCENT * loss) * scale,
            pitch,
            n,
            stride,
            values: vec![0.0; count],
            thickness: Vec::new(),
            points: Vec::new(),
            attached: [false; 6],
            walls: [false; 6],
            sites: Arc::new(Sites {
                keep: Vec::new(),
                excluded: Vec::new(),
                outside: Vec::new(),
                inner: Vec::new(),
                ghost: Vec::new(),
            }),
        };
        let mut keep = vec![false; count];
        let mut excluded = vec![false; count];
        let mut outside = vec![false; count];
        let mut inner = Vec::with_capacity(size.into_iter().product());
        for z in PAD..n[2] - PAD {
            for y in PAD..n[1] - PAD {
                for x in PAD..n[0] - PAD {
                    let i = s.index([x, y, z]);
                    inner.push(i);
                    let at = s.local([x, y, z]);
                    let (cell, frac) = grid.locate(at);
                    let mut value = sample(cell, frac);
                    for (a, k) in [x, y, z].into_iter().enumerate().filter(|_| skins) {
                        for (end, wall) in [(PAD, 0), (n[a] - PAD - 1, grid.n[a])] {
                            if k == end {
                                let p = array::from_fn(|b| if b == a { grid.at(a, wall) } else { at[b] });
                                let (cell, frac) = grid.locate(p.into());
                                value = larger_exact(value, sample(cell, frac), "skin along a wall");
                            }
                        }
                    }
                    keep[i] = domain.required[cell];
                    outside[i] = !domain.inside[cell];
                    excluded[i] = domain.inside[cell] && domain.excluded[cell];
                    s.values[i] = if excluded[i] || outside[i] {
                        -1.0
                    } else if keep[i] {
                        larger_exact(BACKING, value, "attachment floor")
                    } else {
                        value
                    };
                }
            }
        }
        for a in 0..3 {
            if !grid.mirror[a] {
                continue;
            }
            for &i in &inner {
                let mut p = s.coordinates(i);
                p[a] = n[a] - 1 - p[a];
                let j = s.index(p);
                if j <= i {
                    continue;
                }
                let on = keep[i] || keep[j];
                let off = excluded[i] || excluded[j];
                let beyond = outside[i] || outside[j];
                let mut value = (s.values[i] + s.values[j]) * 0.5;
                if off || beyond {
                    value = -1.0;
                } else if on {
                    value = larger_exact(BACKING, value, "reflected attachment floor");
                }
                for k in [i, j] {
                    keep[k] = on && !off && !beyond;
                    excluded[k] = off;
                    outside[k] = beyond;
                    s.values[k] = value;
                }
            }
        }
        for contact in &domain.contacts {
            let side = contact.side;
            if grid.neighbors(contact.cell)[side].is_some() {
                continue;
            }
            let nodes = grid.nodes(contact.cell);
            let fixed = crate::grid::SIDES[side].iter().all(|&j| domain.fixed[nodes[j]]);
            s.attached[side] = true;
            s.walls[side] |= fixed;
            if grid.mirror[side / 2] {
                s.attached[side ^ 1] = true;
                s.walls[side ^ 1] |= fixed;
            }
        }
        // A print stands on the bed with its whole base, also without a fixture there.
        s.attached[BED] |= grid.support.is_some();
        let mut ghost = Vec::new();
        for i in 0..count {
            let mut p = s.coordinates(i);
            let mut outside = false;
            let mut open = false;
            for a in 0..3 {
                let end = n[a] - PAD;
                if p[a] < PAD {
                    open |= !s.attached[2 * a];
                    outside = true;
                    p[a] = (2 * PAD - 1 - p[a]).min(end - 1);
                } else if p[a] >= end {
                    open |= !s.attached[2 * a + 1];
                    outside = true;
                    p[a] = (2 * end - 1 - p[a]).max(PAD);
                }
            }
            if outside {
                ghost.push((i, s.index(p), open));
            }
        }
        let behind = s.behind(domain);
        inner.retain(|i| behind.binary_search_by_key(i, |g| g.0).is_err());
        ghost.extend(behind);
        s.sites = Arc::new(Sites {
            keep,
            excluded,
            outside,
            inner,
            ghost,
        });
        s.reset();
        s
    }

    fn index(&self, [x, y, z]: [usize; 3]) -> usize {
        x + self.stride[1] * y + self.stride[2] * z
    }
    fn coordinates(&self, i: usize) -> [usize; 3] {
        [i % self.n[0], i / self.n[0] % self.n[1], i / self.stride[2]]
    }
    fn local(&self, p: [usize; 3]) -> Vec3 {
        self.low + Vec3::from(p.map(|i| (i as f64 + 0.5 - PAD as f64) * self.pitch))
    }
    fn interior(&self, p: [usize; 3], pad: usize) -> bool {
        (0..3).all(|a| p[a] >= pad && p[a] < self.n[a] - pad)
    }

    /// Six-connected solid and air components. Prescribed pockets and separated
    /// attachments remain explicit for the connectivity and mask checks.
    fn clean(&mut self) -> bool {
        let sites = self.sites.clone();
        let mut seen = vec![false; self.values.len()];
        let mut part = Vec::new();
        let mut largest = Vec::new();
        let mut changed = false;
        for &seed in &sites.inner {
            if seen[seed] {
                continue;
            }
            let solid = positive(self.values[seed]);
            seen[seed] = true;
            part.clear();
            part.push(seed);
            let mut open = false;
            let mut pos = 0;
            while pos < part.len() {
                let i = part[pos];
                pos += 1;
                open |= if solid { sites.keep[i] } else { sites.excluded[i] };
                for d in self.stride {
                    for j in [i - d, i + d] {
                        if !self.interior(self.coordinates(j), PAD) {
                            open |= !solid;
                            continue;
                        }
                        if !seen[j] && positive(self.values[j]) == solid {
                            seen[j] = true;
                            part.push(j);
                        }
                    }
                }
            }
            if solid && part.len() > largest.len() {
                std::mem::swap(&mut part, &mut largest);
                open = part.iter().any(|&i| sites.keep[i]);
            }
            if !open && !part.is_empty() {
                changed = true;
                for &i in &part {
                    let d = self.values[i].abs() + self.pitch;
                    self.values[i] = if solid { -d } else { d };
                }
            }
        }
        changed
    }

    /// Fix the interface from interpolated crossings, then sweep in all eight
    /// directions with the upwind solution of the unit-speed Eikonal equation.
    fn redistance(&mut self) {
        let g = self.pitch;
        let mut d = vec![f64::INFINITY; self.values.len()];
        let mut fixed = vec![false; d.len()];
        for (i, &v) in self.values.iter().enumerate() {
            let p = self.coordinates(i);
            let mut sum = 0.0;
            for (a, step) in self.stride.into_iter().enumerate() {
                let mut cut = f64::INFINITY;
                for j in [(p[a] > 0).then(|| i - step), (p[a] + 1 < self.n[a]).then_some(i + step)]
                    .into_iter()
                    .flatten()
                {
                    let w = self.values[j];
                    if positive(v) == positive(w) {
                        continue;
                    }
                    let t = if v.is_finite() && w.is_finite() {
                        v / (v - w)
                    } else {
                        0.5
                    };
                    cut = smaller_exact(
                        cut,
                        larger_exact(t, CUT_FLOOR, "minimum crossing offset"),
                        "nearest crossing",
                    );
                }
                if cut.is_finite() {
                    sum += 1.0 / (cut * cut);
                }
            }
            if positive(sum) {
                fixed[i] = true;
                d[i] = g / sqrt(sum);
            }
        }
        // A completely attached blank has no zero within the padding.
        if !fixed.contains(&true) {
            d.fill(g * self.n.into_iter().max().expect("three axes") as f64);
        }
        let [nx, ny, nz] = self.n;
        for sweep in 0..crate::element::CORNERS {
            let coord = |a: usize, k: usize| if sweep & (1 << a) == 0 { k } else { self.n[a] - 1 - k };
            for z in 1..nz - 1 {
                for y in 1..ny - 1 {
                    let row = self.index([0, coord(1, y), coord(2, z)]);
                    for x in 1..nx - 1 {
                        let i = row + coord(0, x);
                        if fixed[i] {
                            continue;
                        }
                        let mut values = self.stride.map(|h| smaller_exact(d[i - h], d[i + h], "upwind sample"));
                        values.sort_unstable_by_key(|&v| total_order_key(v));
                        let [a, b, c] = values;
                        if !a.is_finite() {
                            continue;
                        }
                        let mut u = a + g;
                        if b.is_finite()
                            && matches!(compare_with_tolerance(u, b, LINEAR_RESOLUTION), Comparison::Greater)
                        {
                            u = (a + b + sqrt(2.0 * g * g - (a - b) * (a - b))) * 0.5;
                            if c.is_finite()
                                && matches!(compare_with_tolerance(u, c, LINEAR_RESOLUTION), Comparison::Greater)
                            {
                                let sum = a + b + c;
                                let disc = sum * sum - 3.0 * (a * a + b * b + c * c - g * g);
                                u = (sum + sqrt(larger_exact(0.0, disc, "nonnegative quadratic discriminant"))) / 3.0;
                            }
                        }
                        d[i] = smaller_exact(d[i], u, "decreasing distance in the sweep");
                    }
                }
            }
        }
        for i in 0..d.len() {
            let mut p = self.coordinates(i);
            if !fixed[i] && !self.interior(p, 1) {
                for (a, k) in p.iter_mut().enumerate() {
                    *k = (*k).clamp(1, self.n[a] - 2);
                }
                d[i] = d[self.index(p)] + g;
            }
            self.values[i] = if positive(self.values[i]) { d[i] } else { -d[i] };
        }
    }

    /// Each site inherits the depth of the ridge above it, along the steepest ascent
    /// through the 26-neighbour stencil. The ascent ends where the slope falls below half
    /// that of a distance, so the ridge of a neck does not lead on into a stout member.
    /// Descending order visits the ridge first.
    fn measure_thickness(&mut self) {
        const RIDGE_SLOPE: f64 = 0.5;
        let mut order: Vec<_> = (0..self.values.len())
            .filter(|&i| {
                self.interior(self.coordinates(i), 1)
                    && matches!(
                        compare_with_tolerance(self.values[i], -THICKNESS_BAND * self.pitch, LINEAR_RESOLUTION),
                        Comparison::Greater
                    )
            })
            .collect();
        order.sort_unstable_by_key(|&i| (Reverse(total_order_key(self.values[i])), i));
        self.thickness = vec![0.0; self.values.len()];
        // Inverse length of a step across a Face, an Edge and a corner of a sample.
        let inverse = [1.0, 2.0, 3.0].map(|squares| 1.0 / (sqrt(squares) * self.pitch));
        for i in order {
            let mut ridge = i;
            let mut steepest = RIDGE_SLOPE;
            let [_, y, z] = self.stride;
            for (dz, k) in [i - z, i, i + z].into_iter().enumerate() {
                for (dy, r) in [k - y, k, k + y].into_iter().enumerate() {
                    for (dx, q) in (r - 1..=r + 1).enumerate() {
                        let axes = [dx, dy, dz].into_iter().filter(|&d| d != 1).count();
                        if axes == 0 {
                            continue;
                        }
                        let slope = (self.values[q] - self.values[i]) * inverse[axes - 1];
                        if matches!(
                            compare_with_tolerance(slope, steepest, MEASURE_ACCURACY),
                            Comparison::Greater
                        ) {
                            steepest = slope;
                            ridge = q;
                        }
                    }
                }
            }
            self.thickness[i] = if positive(self.thickness[ridge]) {
                self.thickness[ridge]
            } else {
                larger_exact(self.values[i], MIN_DEPTH * self.pitch, "minimum supported depth")
            };
        }
    }

    fn sample(&mut self) {
        self.points.clear();
        let mut count = 0usize;
        for &i in &self.sites.clone().inner {
            let value = self.values[i];
            if !matches!(classify(value, self.pitch * 0.5), Comparison::Within) {
                continue;
            }
            count += 1;
            if !(count - 1).is_multiple_of(SAMPLE_STEP) {
                continue;
            }
            let p = self.frame.global(self.local(self.coordinates(i)));
            if let Some(inward) = self.inward(p) {
                self.points.push(p - inward * value);
            }
        }
    }

    /// The unit direction of growing depth in model coordinates. None on a ridge.
    pub(super) fn inward(&self, p: Vec3) -> Option<Vec3> {
        let gradient = Vec3::from([self.frame.x(), self.frame.y(), self.frame.z()].map(|axis| {
            let step = axis * (DIFFERENCE * self.pitch);
            self.at(p + step) - self.at(p - step)
        }));
        Some(self.frame.global_vector(gradient.normalized()?))
    }

    pub(super) fn points(&self) -> &[Vec3] {
        &self.points
    }
    pub(crate) fn scale(&self) -> f64 {
        self.scale
    }
    pub(crate) fn tolerance(&self) -> f64 {
        self.tolerance
    }
    pub(crate) fn at(&self, p: Vec3) -> f64 {
        let v = (self.frame.local(p) - self.low) * (1.0 / self.pitch);
        let x: [f64; 3] = array::from_fn(|a| {
            clamp_exact(
                v[a] + PAD as f64 - 0.5,
                0.0,
                (self.n[a] - 1) as f64,
                "clipped field query",
            )
        });
        let lo = array::from_fn(|a| (x[a] as usize).min(self.n[a] - 2));
        let frac = Vec3::from(array::from_fn(|a| x[a] - lo[a] as f64));
        let base = self.index(lo);
        let [_, dy, dz] = self.stride;
        Brick::weights(frac)
            .into_iter()
            .enumerate()
            .map(|(c, w)| self.values[base + (c & 1) + ((c >> 1) & 1) * dy + (c >> 2) * dz] * w)
            .sum()
    }
    pub(crate) fn half(&self, p: Vec3) -> f64 {
        const DEFAULT_DEPTH: f64 = 9.0;
        let v = (self.frame.local(p) - self.low) * (1.0 / self.pitch);
        let id = self.index(array::from_fn(|a| ((v[a] + PAD as f64) as usize).min(self.n[a] - 1)));
        let h = self.thickness[id];
        if positive(h) { h } else { DEFAULT_DEPTH * self.scale }
    }
    pub(super) fn gain(&self, p: Vec3) -> f64 {
        larger_exact(
            1.0,
            self.tolerance() / (THIN_SHARE * self.half(p) + THIN_OFFSET * self.scale),
            "emphasize thin members",
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Action, Resolution, Study,
        tests::{bar, block, planar},
    };
    use pm_analysis::AnalysisFaceRef;
    use pm_operations::{BoolOp, OperationsWorld};
    use pm_topology::World;

    /// A block of 40 mm fixed on the floor of a recess of the given depth across one end.
    fn recessed(depth: f64) -> (World, Study) {
        let (mut world, mut study) = bar();
        let blank = block(&mut world, Vec3::ZERO, Vec3::new(40.0, 40.0, 40.0));
        let tool = block(
            &mut world,
            Vec3::new(-1.0, 10.0, 10.0),
            Vec3::new(1.0 + depth, 20.0, 20.0),
        );
        let body = world.boolean(blank, &[tool], BoolOp::Subtract).unwrap().bodies[0];
        let seat = world
            .body(body)
            .faces()
            .find(|f| (f.area().unwrap() - 400.0).abs() < 1e-6)
            .unwrap()
            .id();
        study.source = body;
        study.fixed = vec![seat];
        study.loads = vec![(vec![planar(&world, body, Vec3::X)], Action::Force(Vec3::Y))];
        study.resolution = Resolution::Automatic(3);
        (world, study)
    }

    fn solid(domain: &Domain) -> Sdf {
        let nodal = vec![1.0; domain.grid.node_count()];
        let volume = domain.mass / domain.kg_per_volume;
        Sdf::from_density(domain, 0.0, (&nodal, 0.5), volume, 0.0, false)
    }

    #[test]
    fn material_continues_behind_a_recessed_support_but_not_behind_an_open_wall() {
        // One depth spans several samples, the other one ends within the first.
        for depth in [6.0, 0.2] {
            let (world, study) = recessed(depth);
            let domain = Domain::new(&world, &study).unwrap();
            let sdf = solid(&domain);
            let middle = Vec3::new(depth, 20.0, 20.0);
            assert!(sdf.at(middle) > 0.5 * sdf.pitch, "{depth}");
            assert!(sdf.at(Vec3::new(20.0, 40.0, 20.0)).abs() < 0.5 * sdf.pitch);
            assert!(sdf.at(Vec3::new(20.0, 41.0, 20.0)) < 0.0);
        }
    }

    #[test]
    fn a_propped_layout_supports_every_overhang_with_little_extra_volume() {
        let (mut world, mut study) = bar();
        let body = block(&mut world, Vec3::ZERO, Vec3::new(40.0, 40.0, 40.0));
        study.source = body;
        study.fixed = vec![planar(&world, body, -Vec3::Z)];
        study.loads = vec![(vec![planar(&world, body, Vec3::Z)], Action::Force(Vec3::X))];
        study.shapes = vec![crate::Shape::Print(Vec3::Z, 0.5)];
        study.resolution = Resolution::Automatic(4);
        let domain = Domain::new(&world, &study).unwrap();
        // A plate on a narrower wall overhangs it by 12 mm.
        let volume = 40.0 * (40.0 * 10.0 + 16.0 * 30.0);
        let nodal: Vec<_> = domain
            .nodes
            .iter()
            .map(|p| if p.z > 30.0 || p.x < 16.0 { 1.0 } else { 0.0 })
            .collect();
        let bare = Sdf::from_density(&domain, 0.0, (&nodal, 0.5), volume, 0.0, false);
        let drop = 0.25;
        let gap = |s: &Sdf| {
            (s.stride[2]..s.values.len())
                .map(|i| s.values[i] - drop * s.pitch - s.values[i - s.stride[2]])
                .fold(f64::NEG_INFINITY, f64::max)
        };
        assert!(gap(&bare) > 0.5 * bare.pitch);
        let propped = bare.propped(drop, volume);
        assert!(gap(&propped) < 1e-9);
        // The space under the plate is filled next to the wall and free far below it.
        assert!(propped.at(Vec3::new(18.0, 20.0, 24.0)) > 0.0);
        assert!(propped.at(Vec3::new(36.0, 20.0, 4.0)) < 0.0);
        let samples = propped.sites.inner.iter().filter(|&&i| propped.values[i] > 0.0).count();
        let filled = samples as f64 * propped.pitch * propped.pitch * propped.pitch;
        assert!(filled > 0.95 * volume && filled < 1.15 * volume, "{filled} {volume}");
    }

    #[test]
    fn thickening_joins_two_pieces_across_a_lost_skin_at_the_same_volume() {
        let (mut world, mut study) = bar();
        let body = block(&mut world, Vec3::ZERO, Vec3::new(40.0, 40.0, 40.0));
        study.source = body;
        study.fixed = vec![planar(&world, body, -Vec3::X)];
        study.loads = vec![(vec![planar(&world, body, Vec3::X)], Action::Force(Vec3::Y))];
        study.resolution = Resolution::Automatic(4);
        let domain = Domain::new(&world, &study).unwrap();
        let gap = 1.5;
        let material: Vec<_> = domain.centers.iter().map(|p| (p.x - 20.0).abs() > gap).collect();
        let volume = 40.0 * 40.0 * (40.0 - 2.0 * gap);
        let parted = Sdf::from_material(&domain, 0.0, &material);
        assert!(Seeds::new(&domain, &parted).is_none());
        let joined = (1..=6)
            .map(|samples| parted.thickened(samples, volume))
            .find(|field| Seeds::new(&domain, field).is_some())
            .unwrap();
        let cells = joined
            .sites
            .inner
            .iter()
            .filter(|&&i| positive(joined.values[i]))
            .count();
        let measured = cells as f64 * joined.pitch * joined.pitch * joined.pitch;
        assert!((measured - volume).abs() < 0.05 * volume, "{measured} {volume}");
    }
}
