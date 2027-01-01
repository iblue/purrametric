//! Fit one closed Cartesian control net to the material field. All sides share
//! vertices, including at a change of dominant direction or a branching web.
//! The net runs past stock contacts so the source Faces trim the limit surface.

use std::{array, sync::Arc};

use pm_analysis::AnalysisWorld;
use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MEASURE_ACCURACY, Vec3, clamp_exact, classify, compare_with_tolerance, smaller_exact,
};
use pm_subd::CageBuilder;

use super::fairing::Fit;
use super::{Boundary, CROSSING_MARGIN, Design, Domain, Grid, Net, Patch, SIDES, Solid};
use crate::Failure;
use crate::design::Rules;
use crate::masks::Masks;

/// A free fit follows the field up to the stock. A supported contact
/// keeps a full sampling interval of backing where there is room.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum ContactFit {
    Field,
    Backed,
}

/// The first missing sample along the outward grid direction.
/// Only a cell inside every image of the stock carries a field value.
#[derive(Clone, Copy)]
enum Outside {
    Air(usize),
    Stock,
    Bound,
}

/// A measurement constrains only the coordinate along its sample line.
/// The sums are displacements from the control lattice. A stock contact
/// records its axis even when its Face is oblique to that line.
#[derive(Clone, Copy, Default)]
struct Samples {
    sums: [f64; 3],
    count: [usize; 3],
    stock: [bool; 3],
    at_bound: bool,
}

impl Samples {
    fn include(&mut self, axis: usize, delta: f64, outside: Outside) {
        self.sums[axis] += delta;
        self.count[axis] += 1;
        self.stock[axis] |= !matches!(outside, Outside::Air(_));
        self.at_bound |= matches!(outside, Outside::Bound);
    }

    /// The least-squares translation per coordinate is the mean observation.
    /// At a stock rim on the box, extend the paired net by a second half
    /// span on both sides to cover the rounding of the convex turn.
    fn shift(self, extend_rim: bool) -> Vec3 {
        let rim = extend_rim && self.at_bound && self.stock.into_iter().filter(|&b| b).count() > 1;
        array::from_fn(|i| {
            let mean = self.sums[i] / self.count[i].max(1) as f64;
            if rim && self.stock[i] { 2.0 * mean } else { mean }
        })
        .into()
    }
}

/// A Cartesian control lattice and the assignment of the fine samples.
/// The identity assignment borrows the unmodified design grid.
struct Lattice<'a> {
    grid: &'a Grid,
    map: Option<&'a [Vec<usize>; 3]>,
}

impl Design {
    /// Extend the free side of a contact by at most one local pitch.
    /// Opposing walls can each use a quarter of the gap, keeping half
    /// the width of even a single empty interval between their targets.
    fn backing(&self, grid: &Grid, mut air: usize, side: usize, plane: f64, width: f64) -> f64 {
        let axis = side / 2;
        loop {
            let far = grid.at(axis, grid.coordinates(air)[axis] + side % 2);
            let allowance = (far - plane).abs() * CROSSING_MARGIN;
            match compare_with_tolerance(allowance, width, LINEAR_RESOLUTION) {
                Comparison::Greater | Comparison::Within => return width,
                Comparison::Less => {}
            }
            let Some(next) = grid.neighbors(air)[side] else {
                return width;
            };
            if self.material[next] {
                return allowance;
            }
            air = next;
        }
    }
}

impl Lattice<'_> {
    fn cell(&self, fine: &Grid, i: usize) -> usize {
        if let Some(map) = self.map {
            let p = fine.coordinates(i);
            self.grid.index(array::from_fn(|a| map[a][p[a]]))
        } else {
            i
        }
    }

    /// With paired intervals even a strut one fine cell thick contributes to the union.
    fn occupancy(&self, fine: &Grid, design: &Design) -> Vec<bool> {
        let mut material = vec![false; self.grid.count()];
        for (i, &solid) in design.material.iter().enumerate() {
            if solid {
                material[self.cell(fine, i)] = true;
            }
        }
        material
    }

    /// A pinch requires the original neighbourhood of the offending node.
    /// Restore the planes on each side so every incident cell there is fine.
    fn splits(&self, rules: &Rules, fine: &Grid, solid: &[bool], material: &[bool]) -> [Vec<bool>; 3] {
        let mut split = self.grid.n.map(|n| vec![false; n]);
        for node in rules.pinches(self.grid, material) {
            for (marks, i) in split.iter_mut().zip(node) {
                if i > 0 {
                    marks[i - 1] = true;
                }
                if i < marks.len() {
                    marks[i] = true;
                }
            }
        }
        self.mark_openings(fine, solid, material, &mut split);
        split
    }

    /// A void with a full stencil of air must still have air within one
    /// fine interval. A thinner slot has a resolved interior when the
    /// same gap separates its two walls at all four lateral neighbours.
    /// Pairing can swallow at most two consecutive empty intervals.
    fn mark_openings(&self, fine: &Grid, solid: &[bool], material: &[bool], split: &mut [Vec<bool>; 3]) {
        let covered = |i| material[self.cell(fine, i)];
        for (i, &on) in solid.iter().enumerate() {
            if on || !covered(i) {
                continue;
            }
            let neighbors = fine.neighbors(i);
            if neighbors.iter().all(|n| n.is_some_and(|j| !solid[j] && covered(j))) {
                let cell = self.grid.coordinates(self.cell(fine, i));
                for (marks, j) in split.iter_mut().zip(cell) {
                    marks[j] = true;
                }
                continue;
            }
            for (axis, marks) in split.iter_mut().enumerate() {
                let low = 2 * axis;
                if !neighbors[low].is_some_and(|j| solid[j]) {
                    continue;
                }
                let gap = |at| {
                    let sides = fine.neighbors(at);
                    if solid[at] || !covered(at) || !solid[sides[low]?] {
                        return None;
                    }
                    let next = sides[low + 1]?;
                    if solid[next] {
                        Some(1)
                    } else if covered(next) && solid[fine.neighbors(next)[low + 1]?] {
                        Some(2)
                    } else {
                        None
                    }
                };
                if let Some(width) = gap(i)
                    && neighbors
                        .iter()
                        .enumerate()
                        .all(|(s, n)| s / 2 == axis || n.and_then(gap) == Some(width))
                {
                    let mark = |j| self.grid.coordinates(self.cell(fine, j))[axis];
                    marks[mark(i)] = true;
                    if width == 2 {
                        marks[mark(neighbors[low + 1].expect("the second interval of the slot"))] = true;
                    }
                }
            }
        }
    }

    /// Measure from the common fine cell side towards the air. Crossing
    /// bounds reserve a quarter of each incident interval on graded grids.
    /// At a stock boundary the target lies half a control span beyond the
    /// box or the first missing sample. A fitted block has exact box
    /// planes, so its clearance uses the fine pitch. Keep one full fine
    /// interval at fixtures, where the endpoint cannot move in fairing.
    fn distance(&self, domain: &Domain, design: &Design, i: usize, outside: Outside, width: f64) -> f64 {
        if let Outside::Air(j) = outside {
            let Some(t) = design.crossing(i, j) else { return 0.0 };
            let spacing = domain.centers[i].dist(domain.centers[j]);
            return clamp_exact(
                t * spacing - width * 0.5,
                -width * CROSSING_MARGIN,
                (2.0 * spacing - width) * CROSSING_MARGIN,
                "reserve half of each layer between opposite contour observations",
            );
        }
        let half_span = if self.map.is_some() && !domain.grid.block {
            1.0
        } else {
            0.5
        };
        let beyond = if matches!(outside, Outside::Stock) {
            half_span + 0.5
        } else if domain.required[i] {
            1.0
        } else {
            half_span
        };
        width * beyond
    }

    /// Fit each exposed side from the fine samples facing it. All observations
    /// at a shared corner contribute before the fairing starts.
    fn fit(
        &self,
        domain: &Domain,
        design: &Design,
        inside: &[bool],
        contacts: &[u8],
        material: &[bool],
    ) -> Result<Boundary, Failure> {
        let fine = &domain.grid;
        let grid = self.grid;
        let mut net = Net {
            contour: true,
            ..Net::default()
        };
        for (i, s, _) in grid.exposed(material) {
            net.add(grid.polygon(i, s)?, Patch::Free, None)?;
        }
        let mut samples = vec![Samples::default(); grid.node_count()];
        let mut locked = vec![false; samples.len()];
        for (i, &sides) in contacts.iter().enumerate() {
            if sides != 0 {
                let nodes = grid.nodes(self.cell(fine, i));
                for (s, face) in SIDES.iter().enumerate() {
                    if sides & (1 << s) != 0 {
                        for &j in face {
                            locked[nodes[j]] = true;
                        }
                    }
                }
            }
        }
        for (i, s, other) in fine.exposed(&design.material) {
            let cell = self.cell(fine, i);
            if grid.neighbors(cell)[s].is_some_and(|j| material[j]) {
                continue;
            }
            let axis = s / 2;
            let x = fine.coordinates(i)[axis];
            let width = fine.at(axis, x + 1) - fine.at(axis, x);
            let outside = match other {
                Some(j) if inside[j] => Outside::Air(j),
                Some(_) => Outside::Stock,
                None => Outside::Bound,
            };
            let plane = fine.at(axis, x + s % 2);
            let distance = if let Outside::Air(j) = outside
                && contacts.get(i).is_some_and(|&sides| sides != 0)
            {
                design.backing(fine, j, s, plane, width)
            } else {
                self.distance(domain, design, i, outside, width)
            };
            let base = grid.at(axis, grid.coordinates(cell)[axis] + s % 2);
            let delta = plane - base + if s.is_multiple_of(2) { -distance } else { distance };
            let nodes = grid.nodes(cell);
            let fixed = domain.protected.contains_key(&(i, s));
            for id in SIDES[s].map(|j| nodes[j]) {
                samples[id].include(axis, delta, outside);
                locked[id] |= fixed;
            }
        }
        let paired = self.map.is_some();
        let original = if paired {
            (0..grid.node_count()).map(|i| grid.position(i)).collect()
        } else {
            domain.nodes.clone()
        };
        let stock: Vec<_> = samples.iter().map(|s| s.stock.contains(&true)).collect();
        let targets: Vec<_> = samples
            .into_iter()
            .zip(&original)
            .map(|(s, &p)| p + grid.frame.global_vector(s.shift(paired && !fine.block)))
            .collect();
        let fit = Fit::Contour {
            targets: &targets,
            stock: &stock,
            paired,
        };
        let positions = net.fair(grid, &original, material, &locked, fit)?;
        net.finish(grid, original, positions, &locked, false)
    }
}

/// Move the intersection off chart corners with a small retreat of
/// one eighth of the step, then try the midpoint of the interval.
const RETREATS: [f64; 2] = [1.0 / 8.0, 0.5];

impl Boundary {
    /// Each trial starts in a fresh World. A curve grazing a chart corner
    /// at the trim can leave an Edge shorter than its minimum size.
    pub(crate) fn trim_trial(&mut self, domain: &Domain, masks: &Masks) -> Result<Solid, Failure> {
        let mut world = masks.world.clone();
        let skin = self.build_profile(domain, &mut world)?;
        let body = masks.finish(&mut world, skin, domain, true, Some(&self.cage))?;
        let faces: Vec<_> = world.body(body).faces().map(|f| f.id()).collect();
        if !world.check_faces(&faces).is_empty() {
            return Err(Failure::Surface);
        }
        Solid::measure(domain, world, body, Arc::new(self.cage.clone()), None)
    }

    /// Recover lost volume along the free normals without moving stock
    /// observations. Estimate the first step from the projected area and
    /// subsequent steps from the measured change after the trims.
    fn replenish(&self, domain: &Domain, masks: &Masks, target: f64, mut best: Solid) -> Solid {
        // Leave the fit alone within one percent of the discrete mass.
        // Aim halfway into this band to allow for curvature in the volume response.
        const BAND: f64 = 0.01;
        // One area estimate and at most two secant corrections or retreats.
        const PASSES: usize = 1 + RETREATS.len();
        let tolerance = MEASURE_ACCURACY * domain.mass;
        let mut rate = self.before_projection.iter().map(|(_, p)| p.area).sum::<f64>() * domain.kg_per_volume;
        let mut offset = 0.0;
        let mut steps = RETREATS.into_iter();
        let mut retreat = 0.0;
        let mut mass = best.mass;
        for _ in 0..PASSES {
            match compare_with_tolerance(target - best.mass, BAND * target, tolerance) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            match classify(rate * domain.grid.pitch, tolerance) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            let step = (1.0 - retreat) * (target * (1.0 - BAND / 2.0) - mass) / rate;
            let trial = offset + step;
            match classify(trial, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => break,
                Comparison::Greater => {}
            }
            let mut builder = CageBuilder::new(&self.cage);
            for &(id, p) in &self.before_projection {
                let position = self.cage.vertex(id).position();
                let travel = p.radius - position.dist(p.origin);
                let delta = clamp_exact(travel, 0.0, trial, "growth within the unused projection travel");
                builder.set_position(id, position + p.motion * delta);
            }
            let mut candidate = Self::edited(&builder.finish().cage);
            let Ok(solid) = candidate.trim_trial(domain, masks) else {
                let Some(next) = steps.next() else { break };
                retreat = next;
                continue;
            };
            retreat = 0.0;
            offset = trial;
            rate = (solid.mass - mass) / step;
            mass = solid.mass;
            match compare_with_tolerance(mass, target, tolerance) {
                Comparison::Greater | Comparison::Within => continue,
                Comparison::Less => {}
            }
            match compare_with_tolerance(mass, best.mass, tolerance) {
                Comparison::Greater => best = solid,
                Comparison::Less | Comparison::Within => break,
            }
        }
        best
    }

    /// Keep the greatest tested projection that admits a checked trim.
    /// A small retreat retains seven eighths of the smoothing, a half
    /// step bisects the interval, and the final trial uses diffusion alone.
    fn trim(mut self, domain: &Domain, masks: &Masks, target: Option<f64>) -> Result<Solid, Failure> {
        let projected = self.cage.clone();
        let mut trial = self.trim_trial(domain, masks);
        if !self.before_projection.is_empty() {
            for retreat in RETREATS.into_iter().chain([1.0]) {
                if trial.is_ok() {
                    break;
                }
                let mut builder = CageBuilder::new(&projected);
                for &(id, start) in &self.before_projection {
                    let end = projected.vertex(id).position();
                    builder.set_position(id, start.origin * retreat + end * (1.0 - retreat));
                }
                self.cage = builder.finish().cage;
                trial = self.trim_trial(domain, masks);
            }
        }
        let solid = trial?;
        Ok(if let Some(target) = target {
            self.replenish(domain, masks, target, solid)
        } else {
            solid
        })
    }
}

impl Domain {
    /// Build and trim a free volume in a private World. A paired lattice can
    /// pinch at a diagonal or produce a sliver at the trim. Retry the full
    /// lattice from the same observations if any construction check fails.
    /// With a prescribed mass limit, restore volume lost in the fit
    /// up to the smaller of this limit and the accepted discrete mass.
    /// A backed fit fixes the controls on contact sides and extends the
    /// free sides of their cells within the available gap.
    ///
    /// # Preconditions
    /// The design and rules describe the same Cartesian volume without
    /// manufacturing constraints. Material tools are applied after clipping.
    ///
    /// # Errors
    /// Returns the full-resolution construction or trim error when neither fit closes.
    ///
    /// # Cost
    /// Linear storage in the grid, a sorted boundary edge map and at most
    /// four checked stock and material trims per lattice with projection, one without.
    /// Up to three additional measured solids for volume recovery, one at a time.
    /// Backing uses one byte per cell to label contact sides. Each exposed
    /// side searches at most four local pitches for the opposite wall.
    pub(crate) fn contour(
        &self,
        design: &Design,
        rules: &Rules,
        masks: &Masks,
        cap: Option<f64>,
        fit: ContactFit,
    ) -> Result<Solid, Failure> {
        // A sample outside any image of the stock lies beyond the common
        // design space, even if it is inside the unreflected source.
        let mut inside = vec![false; self.grid.count()];
        for group in &rules.groups {
            for &i in &group.cells {
                inside[i] = true;
            }
        }
        // Accumulate in group order so a restored field has the same
        // target regardless of the order in which the solve removed cells.
        let target = cap.map(|cap| {
            let mass = rules.groups.iter().filter(|g| design.enabled(g)).map(|g| g.mass).sum();
            smaller_exact(cap, mass, "replace only the accepted material lost in the fit")
        });
        let contacts = if fit == ContactFit::Backed {
            let mut sides = vec![0u8; self.grid.count()];
            let mut stack = Vec::new();
            for c in self.contacts.iter().filter(|c| !c.optional) {
                self.grid.side_orbit((c.cell, c.side), &mut stack, |(i, s)| {
                    let before = sides[i];
                    sides[i] |= 1 << s;
                    before != sides[i]
                });
            }
            sides
        } else {
            Vec::new()
        };
        let build = |lattice: Lattice<'_>, material: &[bool]| {
            lattice
                .fit(self, design, &inside, &contacts, material)?
                .trim(self, masks, target)
        };
        let mut paired = self.grid.paired();
        while let Some((grid, map)) = paired {
            let lattice = Lattice {
                grid: &grid,
                map: Some(&map),
            };
            let material = lattice.occupancy(&self.grid, design);
            let split = lattice.splits(rules, &self.grid, &design.material, &material);
            if split.iter().any(|axis| axis.contains(&true)) {
                paired = grid.split_pairs(&self.grid, &split);
                continue;
            }
            if let Ok(result) = build(lattice, &material) {
                return Ok(result);
            }
            break;
        }
        build(
            Lattice {
                grid: &self.grid,
                map: None,
            },
            &design.material,
        )
    }
}

#[cfg(test)]
mod tests {
    use pm_subd::{FaceIndex, VertexIndex};

    use super::*;
    use crate::{Resolution, structure::Structure, tests::bar};

    // Eight samples per millimetre leave several rings on each side of
    // the middle third even at twice the pitch.
    const PITCH: f64 = 0.125;

    #[test]
    fn grouped_cells_must_share_a_side_to_meet() {
        let (world, study) = bar();
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, _) = Rules::new(&mut domain, &system).unwrap();
        let grid = &domain.grid;
        for (neighbour, count) in [([1, 0, 0], 0), ([1, 1, 0], 2), ([1, 1, 1], 1)] {
            let mut material = vec![false; grid.count()];
            material[0] = true;
            material[grid.index(neighbour)] = true;
            assert_eq!(rules.pinches(grid, &material).count(), count);
        }
    }

    #[test]
    fn a_local_collapse_retracts_both_images_and_leaves_distant_controls_untouched() {
        let (world, mut study) = bar();
        study.resolution = Resolution::Volume(0.125);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (_, initial) = Rules::new(&mut domain, &system).unwrap();
        domain.grid.mirror[1] = true;
        let grid = &domain.grid;
        let lattice = Lattice { grid, map: None };
        let mut net = lattice
            .fit(&domain, &initial, &domain.inside, &[], &initial.material)
            .unwrap();
        let images = net.local.as_ref().unwrap();
        assert!(!images.is_empty());
        let (face, quad) = net.cage.faces().next().unwrap();
        let depth = net.retreat_depth(&[face], images);
        assert!(images.iter().any(|&(i, first)| depth[i] == 0 && depth[first] == 0));
        for &(i, first) in images {
            assert_eq!(depth[i], depth[first]);
        }
        let mut builder = CageBuilder::new(&net.cage);
        let [a, b, _, _] = *quad.corners() else {
            panic!("a Cartesian quad")
        };
        builder.set_position(a, net.cage.vertex(b).position());
        net.cage = builder.finish().cage;
        let previous = net.cage.clone();
        let far = previous.vertices().filter(|(_, v)| v.position().x > 10.).count();
        assert!(far > 0);
        net.limit().unwrap();
        assert_ne!(net.cage.vertex(a).position(), previous.vertex(a).position());
        for (id, vertex) in previous.vertices().filter(|(_, v)| v.position().x > 10.) {
            assert_eq!(net.cage.vertex(id).position(), vertex.position());
        }
    }

    #[test]
    fn opposing_contact_pads_share_the_clearance_and_leave_half_the_slot_open() {
        let (world, study) = bar();
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (_, mut design) = Rules::new(&mut domain, &system).unwrap();
        let grid = &domain.grid;
        let cell = |x| grid.index([x, 0, 0]);
        for gap in 1..=5 {
            design.material[cell(gap)] = false;
            let right = grid.at(0, gap + 1);
            let left = grid.at(0, 1);
            let from_left = design.backing(grid, cell(1), 1, left, 1.0);
            let from_right = design.backing(grid, cell(gap), 0, right, 1.0);
            assert_eq!(from_left, from_right);
            assert_eq!(from_left, ((right - left) * 0.25).min(1.0));
        }
    }

    #[test]
    fn reflected_contact_sides_reach_the_other_images_once() {
        use std::collections::BTreeSet;
        let (world, study) = bar();
        let mut grid = Domain::new(&world, &study).unwrap().grid;
        grid.mirror = [true, true, false];
        let mut stack = Vec::new();
        let mut sides = BTreeSet::new();
        for start in [(0, 0), (grid.index([11, 3, 0]), 1)] {
            grid.side_orbit(start, &mut stack, |at| sides.insert(at));
            assert!(stack.is_empty());
            assert_eq!(
                sides,
                BTreeSet::from([
                    (0, 0),
                    (grid.index([11, 0, 0]), 1),
                    (grid.index([0, 3, 0]), 0),
                    (grid.index([11, 3, 0]), 1),
                ])
            );
        }
    }

    /// Compare limit points inside the bar to a known profile. Keep the two
    /// end plates intact for the fixture and load. All errors are in voxels.
    fn check_profile(solid: impl Fn([usize; 3], Vec3) -> bool, error: impl Fn(Vec3) -> Option<f64>, max_ripple: f64) {
        let (world, mut study) = bar();
        study.resolution = Resolution::Volume(PITCH * PITCH * PITCH);
        let mut domain = Domain::new(&world, &study).unwrap();
        let system = Structure::new(&domain, study.material.law().unwrap()).unwrap();
        let (rules, initial) = Rules::new(&mut domain, &system).unwrap();
        let grid = &domain.grid;
        assert_eq!(grid.n, [96, 32, 32]);
        let material: Vec<_> = (0..grid.count())
            .map(|i| {
                let cell = grid.coordinates(i);
                !(2..94).contains(&cell[0]) || solid(cell, domain.centers[i])
            })
            .collect();
        let design = rules.restore(grid, &initial, &material).unwrap();
        let (paired, map) = grid.paired().unwrap();
        for lattice in [
            Lattice { grid, map: None },
            Lattice {
                grid: &paired,
                map: Some(&map),
            },
        ] {
            let material = lattice.occupancy(grid, &design);
            let mut boundary = lattice.fit(&domain, &design, &domain.inside, &[], &material).unwrap();
            let surface = boundary.limit().unwrap();
            let cage = &boundary.cage;
            let layout = cage.compact_layout().unwrap();
            let positions = cage.positions();
            // Inspect both the fitted limit points and the surface between them.
            let vertices = (0..positions.len()).map(|i| layout.limit_position(VertexIndex::from_at(i), &positions));
            let centres =
                (0..cage.face_count()).map(|i| layout.evaluate(&surface, FaceIndex::from_at(i), 0, 1.0, 1.0).point);
            let offsets: Vec<_> = vertices
                .chain(centres)
                .filter(|p| (4.0..8.0).contains(&p.x))
                .filter_map(&error)
                .collect();
            assert!(offsets.len() >= 64);
            let bias = offsets.iter().sum::<f64>() / offsets.len() as f64;
            let variance = offsets.iter().map(|h| (h - bias) * (h - bias)).sum::<f64>() / offsets.len() as f64;
            let ripple = pm_numerics::sqrt(variance);
            let coarse = lattice.map.is_some();
            assert!(bias.abs() < 1.0 / 16.0, "paired {coarse}, bias {bias}");
            assert!(ripple < max_ripple, "paired {coarse}, RMS ripple {ripple}");
        }
    }

    #[test]
    fn both_lattices_suppress_voxel_steps_on_an_inclined_sheet() {
        // A rise of one cell every four to sixteen columns. The plane
        // bisects the step from layer 15 to layer 16 at the middle.
        for run in [4, 8, 12, 16] {
            check_profile(
                |[x, _, z], _| z < 16 - 48 / run + x / run,
                |p| (p.y.abs() < 0.6 && p.z > -1.0).then(|| (p.z - (p.x - 6.0) / run as f64) / PITCH + 0.5),
                1.0 / 50.0,
            );
        }
    }

    #[test]
    fn both_lattices_suppress_steps_crossing_both_grid_axes() {
        // With x and y measured at cell centres, the step at x+y=64
        // lies half a pitch beyond the middle in their sum.
        const RUN: usize = 16;
        check_profile(
            |[x, y, z], _| z < 16 - 64 / RUN + (x + y) / RUN,
            |p| {
                (p.y.abs() < 0.6 && p.z > -1.0)
                    .then(|| (p.z - (p.x + p.y - 6.0 - 0.5 * PITCH) / RUN as f64) / PITCH + 0.5)
            },
            1.0 / 50.0,
        );
    }

    #[test]
    fn both_lattices_round_a_voxelized_strut_without_flattening_it() {
        const RADIUS: f64 = 10.0 * PITCH;
        let squared = |p: Vec3| p.y * p.y + p.z * p.z;
        check_profile(
            |_, p| squared(p) < RADIUS * RADIUS,
            |p| Some((pm_numerics::sqrt(squared(p)) - RADIUS) / PITCH),
            1.0 / 32.0,
        );
    }
}
