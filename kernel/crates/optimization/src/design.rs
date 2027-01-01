//! Feasible material moves. A group is removed or added as a whole. Each grid node
//! keeps an eight-bit occupancy mask of its incident octants. Local tests exclude
//! non-manifold contacts and check the support cones affected by a move.
//! Connectivity is checked for a batch, bisecting only a batch that splits the Body.

mod continuity;
mod openings;
mod support;

/// The four full sides within a print layer or a projected section.
const LATERAL: usize = SIDES.len() - 2;
pub(crate) use support::Pools;

/// The median density separates the two material phases. An exact tie
/// belongs to the interior in both the analysis and the preview.
pub(crate) const INTERFACE: f64 = 0.5;
pub(crate) fn solid(value: f64) -> bool {
    match pm_numerics::classify(value - INTERFACE, MEASURE_ACCURACY) {
        Comparison::Less => false,
        Comparison::Within | Comparison::Greater => true,
    }
}

use pm_numerics::{Comparison, MEASURE_ACCURACY, compare_with_tolerance};

use crate::Failure;
use crate::domain::Domain;
use crate::grid::{Grid, SIDES};
use crate::structure::Structure;

/// Trimming protects a thin bar even in a closed loop. Cutting can open a loop.
/// Both operations preserve connectivity.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum Move {
    Grow,
    Nucleate,
    Trim,
    Cut,
}

/// Allowed neighbourhoods around a lattice node. On each plane of four cells, the two diagonal
/// patterns give a four-way boundary edge. Across the body diagonal, isolated opposite corners
/// give a pinched vertex in the solid or in its complement.
fn manifold(mask: u8) -> bool {
    repairs(mask) == 0
}

/// Empty octants that can eliminate the first ambiguous Edge or Vertex.
/// An isolated body diagonal can require a second pass after the first fill.
pub(crate) fn repairs(mask: u8) -> u8 {
    for [a, b, c, d] in SIDES {
        let has = |bit| mask & (1u8 << bit) != 0;
        if has(a) == has(c) && has(b) == has(d) && has(a) != has(b) {
            return !mask & ((1 << a) | (1 << b) | (1 << c) | (1 << d));
        }
    }
    for i in 0..4 {
        let pair = (1u8 << i) | (1u8 << (7 - i));
        if mask == pair || !mask == pair {
            return !mask;
        }
    }
    0
}

impl Grid {
    /// A cell toggles its octant at each node. A polar axis has no angular boundary.
    pub(crate) fn toggle_octants(&self, i: usize, octants: &mut [u8]) {
        let nodes = self.nodes(i);
        let pole = nodes[0] == nodes[2];
        for (j, node) in nodes.into_iter().enumerate() {
            if !pole || j % 2 == 1 {
                octants[node] ^= 1 << j;
            }
        }
    }
}

/// A single independent binary variable shared by every image and layer in its orbit.
#[derive(Clone, Debug)]
pub(crate) struct Group {
    pub(crate) cells: Vec<usize>,
    /// A through profile also spans the pits of the source. These cells only
    /// take part in the boundary topology of the uncut extrusion.
    missing: Vec<usize>,
    pub(crate) mass: f64,
    pub(crate) free: bool,
}

/// An admissible set of cells and the local state needed to change them.
#[derive(Clone, Debug)]
pub(crate) struct Design {
    pub(crate) material: Vec<bool>,
    pub(crate) mass: f64,
    /// Density observations on the design grid. An empty field denotes a full blank.
    level: std::sync::Arc<[f64]>,
    octants: Vec<u8>,
}

/// Geometry-dependent membership and support relations shared across iterations.
#[derive(Clone, Debug)]
pub(crate) struct Rules {
    pub(crate) groups: Vec<Group>,
    support: Vec<Vec<usize>>,
    /// Reverse links for both build support and in-plane paths.
    dependents: Vec<Vec<usize>>,
    /// Cells in descending layer distance, excluding roots and unreached cells.
    routes: Vec<usize>,
    distance: Vec<usize>,
    neighbors: Vec<[Option<usize>; 6]>,
    legal: [bool; 256],
    /// Sites at the optional contacts. Material needs at least one of them.
    anchors: Vec<usize>,
}

impl Rules {
    /// Find non-manifold nodes after grouping Cartesian cells. Each octant is
    /// marked with the same corner ordering as in an individual design move.
    ///
    /// # Preconditions
    /// The occupancy has one entry per cell of the given grid.
    ///
    /// # Cost
    /// One byte per node and a linear scan of the cells and nodes.
    pub(crate) fn pinches<'a>(&'a self, grid: &'a Grid, material: &[bool]) -> impl Iterator<Item = [usize; 3]> + 'a {
        let mut octants = vec![0; grid.node_count()];
        for (i, &solid) in material.iter().enumerate() {
            if solid {
                grid.toggle_octants(i, &mut octants);
            }
        }
        octants
            .into_iter()
            .enumerate()
            .filter(|&(_, mask)| !self.legal[mask as usize])
            .map(|(i, _)| grid.node_coordinates(i))
    }

    /// Initializes a design with all admissible groups. A keep-out wins over optional material.
    /// No choice is made between contradictory requirements.
    pub(crate) fn new(domain: &mut Domain, structure: &Structure) -> Result<(Self, Design), Failure> {
        let grid = &domain.grid;
        let mut support = Vec::new();
        let mut above = Vec::new();
        if grid.support.is_some() {
            above.resize_with(grid.count(), Vec::new);
            for i in 0..grid.count() {
                let below = grid.supports(i, &domain.centers);
                for &j in &below {
                    above[j].push(i);
                }
                support.push(below);
            }
        }
        let mut rules = Self {
            groups: Vec::new(),
            support,
            dependents: above,
            routes: Vec::new(),
            distance: Vec::new(),
            neighbors: (0..grid.count()).map(|i| grid.neighbors(i)).collect(),
            legal: std::array::from_fn(|m| manifold(m as u8)),
            anchors: domain.contacts.iter().filter(|c| c.optional).map(|c| c.cell).collect(),
        };
        let mut design = Design {
            material: vec![false; grid.count()],
            mass: 0.0,
            level: std::sync::Arc::from([]),
            octants: vec![0; domain.nodes.len()],
        };
        for mut cells in grid.groups() {
            let required = cells.iter().any(|&i| domain.required[i]);
            let mut missing = Vec::new();
            if grid.extrude {
                cells.retain(|&i| {
                    let removed = !domain.inside[i] && !domain.excluded[i];
                    if removed {
                        missing.push(i);
                    }
                    !removed
                });
            }
            if cells.is_empty() || !cells.iter().all(|&i| domain.inside[i]) {
                if required {
                    return Err(Failure::Conflict);
                }
                continue;
            }
            if required {
                for &i in &cells {
                    domain.required[i] = true;
                }
            }
            let mass = cells.iter().map(|&i| structure.volume(i)).sum::<f64>() * domain.kg_per_volume;
            let group = Group {
                cells,
                missing,
                mass,
                free: !required,
            };
            design.set(grid, &group, true);
            rules.groups.push(group);
        }
        rules.prepare(grid, &mut design)?;
        if !grid.extrude {
            rules.connect_layers(&domain.required, &design);
        }
        Ok((rules, design))
    }

    /// Imports a complete set of decisions into a copy of the initial design.
    /// Membership, orbit equality, protected material, manifold contacts, connectivity
    /// and downward support all have to pass before the equilibrium can be checked.
    pub(crate) fn restore(&self, grid: &Grid, initial: &Design, material: &[bool]) -> Option<Design> {
        let mut result = initial.clone();
        for group in &self.groups {
            let present = material[group.cells[0]];
            if present != result.enabled(group) {
                if !group.free {
                    return None;
                }
                result.set(grid, group, present);
            }
        }
        (result.material == material && self.valid(&result)).then_some(result)
    }

    /// The material must be a single manifold solid supported in the build direction.
    fn valid(&self, design: &Design) -> bool {
        design.octants.iter().all(|&mask| self.legal[mask as usize])
            && self.connected(design)
            && (self.support.is_empty()
                || design
                    .material
                    .iter()
                    .enumerate()
                    .all(|(i, &on)| !on || self.supported(design, i)))
    }

    /// Removes unsupported or ambiguous optional cells of the initial sampling. A shrinking set
    /// terminates even where support and symmetry propagate through several layers.
    fn prepare(&mut self, grid: &Grid, design: &mut Design) -> Result<(), Failure> {
        loop {
            let mut changed = false;
            for g in &self.groups {
                if !design.enabled(g) {
                    continue;
                }
                let supported = g.cells.iter().all(|&i| self.supported(design, i));
                if !supported && !g.free {
                    return Err(Failure::Unsupported);
                }
                if !supported || (g.free && !design.manifold_at(self, grid, g)) {
                    design.set(grid, g, false);
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }
        if design.octants.iter().any(|&mask| !self.legal[mask as usize]) {
            return Err(Failure::Surface);
        }
        if !self.connected(design) {
            return Err(Failure::Disconnected);
        }
        Ok(())
    }

    /// At least one exposed full side for erosion, or a full side on material for accretion.
    fn adjacent(&self, grid: &Grid, design: &Design, g: &Group, adding: bool) -> bool {
        let sides = grid.design_sides();
        g.cells.iter().any(|&i| {
            self.neighbors[i][..sides]
                .iter()
                .any(|n| n.is_some_and(|j| design.material[j]) == adding)
        })
    }

    /// Whether all material is connected by full sides and reaches a support. In particular no
    /// transfer of bending through a single node or a hinge along a single line can satisfy this test.
    fn connected(&self, design: &Design) -> bool {
        let Some(start) = design.material.iter().position(|&b| b) else {
            return false;
        };
        self.anchored(&design.material) && self.reachable(design, start) == design.material
    }

    /// Whether material lies at one of the optional supports, if there are any.
    fn anchored(&self, material: &[bool]) -> bool {
        self.anchors.is_empty() || self.anchors.iter().any(|&i| material[i])
    }

    /// The material component reached by complete sides from a material site.
    fn reachable(&self, design: &Design, start: usize) -> Vec<bool> {
        self.flood(vec![start], &design.material, true, SIDES.len())
    }

    /// Sites of one phase reached from the seed set via full sides.
    /// A swept section uses only the first two pairs of directions.
    fn flood(&self, mut queue: Vec<usize>, material: &[bool], phase: bool, sides: usize) -> Vec<bool> {
        let mut seen = vec![false; material.len()];
        for &seed in &queue {
            seen[seed] = true;
        }
        self.extend(&mut queue, &mut seen, material, phase, sides);
        seen
    }

    /// Complete a flood in place, retaining the reached sites in visit order.
    fn extend(&self, queue: &mut Vec<usize>, seen: &mut [bool], material: &[bool], phase: bool, sides: usize) {
        let mut head = 0;
        while head < queue.len() {
            let i = queue[head];
            for &j in self.neighbors[i][..sides].iter().flatten() {
                if material[j] == phase && !seen[j] {
                    seen[j] = true;
                    queue.push(j);
                }
            }
            head += 1;
        }
    }

    /// The two remaining neighbours of a bar touch it on opposite sides. Evaluate
    /// after the whole group has gone so an extruded strip counts as one member.
    fn cuts_bar(&self, design: &Design, i: usize) -> bool {
        let occupied = self.neighbors[i].map(|n| n.is_some_and(|j| design.material[j]));
        occupied.iter().filter(|&&b| b).count() == 2
            && occupied.as_chunks::<2>().0.iter().any(|pair| pair[0] && pair[1])
    }

    /// Removes the lowest cost groups, stopping at the first connected design at or below
    /// the target. The first `open` groups are lightly loaded and may open a loop.
    /// The remaining groups spare bars unless that would exceed the budget.
    /// A split rejects a single move or divides its batch into two smaller ones.
    pub(crate) fn erode(&self, grid: &Grid, design: &mut Design, order: &[usize], target: f64, open: usize) {
        self.reduce(grid, design, &order[..open], target, Move::Cut);
        self.reduce(grid, design, &order[open..], target, Move::Trim);
        // Removing the tip of a supported path can expose a predecessor
        // earlier in the ranking. Revisit only the remaining candidates.
        let mut previous = order.len() + 1;
        while design.above(target) {
            let rest: Vec<_> = order
                .iter()
                .copied()
                .filter(|&j| design.enabled(&self.groups[j]))
                .collect();
            if rest.len() >= previous {
                break;
            }
            previous = rest.len();
            self.reduce(grid, design, &rest, target, Move::Cut);
            if self.routes.is_empty() {
                break;
            }
        }
    }

    /// Open new holes at low values of the continuous field, retaining
    /// symmetry, a single connected load path and supported features.
    pub(crate) fn project(
        &self,
        grid: &Grid,
        initial: &Design,
        order: &[usize],
        samples: &[f64],
        target: f64,
    ) -> Design {
        if let Some(mut design) = self.threshold(grid, initial, order, samples, INTERFACE, target) {
            let rest: Vec<_> = order
                .iter()
                .copied()
                .filter(|&j| design.enabled(&self.groups[j]))
                .collect();
            self.erode(grid, &mut design, &rest, target, 0);
            self.grow(grid, &mut design, order, target);
            return design;
        }
        let mut design = initial.clone();
        self.reduce(grid, &mut design, order, target, Move::Nucleate);
        design
    }

    /// Cut the constrained density field, restoring the strongest
    /// adjacent cells until every meeting of surface patches is manifold.
    /// No cell outside the initial admissible groups can be added.
    pub(crate) fn threshold(
        &self,
        grid: &Grid,
        initial: &Design,
        order: &[usize],
        samples: &[f64],
        cut: f64,
        target: f64,
    ) -> Option<Design> {
        let mut design = initial.clone();
        let mut end = 0;
        while (grid.support.is_some() || design.above(target)) && end < order.len() {
            let group = &self.groups[order[end]];
            match compare_with_tolerance(samples[group.cells[0]], cut, MEASURE_ACCURACY) {
                Comparison::Less => {}
                Comparison::Within | Comparison::Greater => break,
            }
            design.set(grid, group, false);
            end += 1;
        }
        {
            // Fill the lower-valued side of each ambiguous contact, in
            // decreasing order of desirability. Existing cuts outside the
            // design domain are never filled. A pass strictly adds material.
            loop {
                let mut changed = false;
                for &index in order[..end].iter().rev() {
                    let g = &self.groups[index];
                    if !design.enabled(g) && !design.manifold_at(self, grid, g) {
                        design.set(grid, g, true);
                        changed = true;
                    }
                }
                if !changed {
                    break;
                }
            }
            if self.valid(&design) && (grid.sectors == 1 || order.iter().all(|&i| design.web(grid, &self.groups[i]))) {
                return Some(design);
            }
        }
        None
    }

    fn reduce(&self, grid: &Grid, design: &mut Design, order: &[usize], target: f64, action: Move) {
        let mut offset = 0;
        while offset < order.len() && design.above(target) {
            let start = offset;
            let before = design.mass;
            while offset < order.len() && design.above(target) {
                let g = &self.groups[order[offset]];
                offset += 1;
                if action == Move::Nucleate || self.adjacent(grid, design, g, false) {
                    design.change(self, grid, g, action);
                }
            }
            if !self.connected(design) {
                // All groups in the order were enabled at entry and occur once.
                for &index in &order[start..offset] {
                    let g = &self.groups[index];
                    if !design.enabled(g) {
                        design.set(grid, g, true);
                    }
                }
                design.mass = before;
                if offset > start + 1 {
                    let middle = (start + offset) / 2;
                    self.reduce(grid, design, &order[start..middle], target, action);
                    self.reduce(grid, design, &order[middle..offset], target, action);
                }
            }
        }
    }

    /// Restores material at the highest cost exposed sites up to the requested budget.
    pub(crate) fn grow(&self, grid: &Grid, design: &mut Design, order: &[usize], target: f64) {
        for &index in order.iter().rev() {
            let group = &self.groups[index];
            if design.enabled(group) || !self.adjacent(grid, design, group, true) {
                continue;
            }
            let tol = MEASURE_ACCURACY * target;
            match compare_with_tolerance(design.mass + group.mass, target, tol) {
                Comparison::Less | Comparison::Within => {}
                Comparison::Greater => continue,
            }
            // Attaching every image directly to the existing component certifies
            // connectivity. Only a group that extends beyond that layer needs a search.
            let attached = group.cells.len() == 1
                || group
                    .cells
                    .iter()
                    .all(|&i| self.neighbors[i].iter().flatten().any(|&j| design.material[j]));
            let before = design.mass;
            if design.change(self, grid, group, Move::Grow) && !attached && !self.connected(design) {
                design.set(grid, group, false);
                design.mass = before;
            }
        }
    }
}

impl Design {
    /// Record one independent ordinate per group, expanding it over all
    /// symmetry images, including the blank across a transverse bore.
    pub(crate) fn set_level(&mut self, rules: &Rules, mut value: impl FnMut(&Group) -> Option<f64>) -> Option<()> {
        let mut field = vec![0.0; self.material.len()];
        for g in &rules.groups {
            let f = if g.free { value(g)? } else { 1.0 };
            match compare_with_tolerance((f - 0.5).abs(), 0.5, MEASURE_ACCURACY) {
                Comparison::Greater => return None,
                Comparison::Within | Comparison::Less => {}
            }
            for &i in g.cells.iter().chain(&g.missing) {
                field[i] = f;
            }
        }
        self.level = field.into();
        Some(())
    }

    pub(crate) fn field(&self) -> &[f64] {
        &self.level
    }

    /// The zero of the interpolated level set as a fraction of the line
    /// between the two sample centres. Where an exchange has changed the
    /// sign pattern, use the common cell side as the new observation.
    pub(crate) fn crossing(&self, inside: usize, outside: usize) -> Option<f64> {
        let a = *self.level.get(inside)? - 0.5;
        let b = 0.5 - self.level[outside];
        match (
            pm_numerics::classify(a, MEASURE_ACCURACY),
            pm_numerics::classify(b, MEASURE_ACCURACY),
        ) {
            (Comparison::Greater, Comparison::Greater) => Some(a / (a + b)),
            (Comparison::Less | Comparison::Within, _)
            | (Comparison::Greater, Comparison::Less | Comparison::Within) => None,
        }
    }

    /// The blank of an extrusion spans every original cut along the extrusion direction.
    /// The measured Body is intersected with the source after subdivision. Stiffness,
    /// loads, mass and fields always refer to the material actually present.
    pub(crate) fn blank(&self, grid: &Grid) -> std::borrow::Cow<'_, Self> {
        use std::borrow::Cow;
        if !grid.extrude || grid.block || grid.cylinder {
            return Cow::Borrowed(self);
        }
        let mut blank = self.clone();
        let stride = grid.n[0] * grid.n[1];
        for i in 0..stride {
            if self.material.iter().skip(i).step_by(stride).any(|&m| m) {
                for cell in blank.material.iter_mut().skip(i).step_by(stride) {
                    *cell = true;
                }
            }
        }
        Cow::Owned(blank)
    }

    pub(crate) fn enabled(&self, g: &Group) -> bool {
        self.material[g.cells[0]]
    }

    pub(crate) fn above(&self, target: f64) -> bool {
        let tol = MEASURE_ACCURACY * target;
        match compare_with_tolerance(self.mass, target, tol) {
            Comparison::Less | Comparison::Within => false,
            Comparison::Greater => true,
        }
    }

    /// Each corner has its own bit at its node. At the pole all incident wedges are tied
    /// together and the axis has no angular boundary.
    fn set(&mut self, grid: &Grid, group: &Group, value: bool) {
        self.mass += if value { group.mass } else { -group.mass };
        for &i in &group.cells {
            self.material[i] = value;
        }
        for &i in group.cells.iter().chain(&group.missing) {
            grid.toggle_octants(i, &mut self.octants);
        }
    }

    fn manifold_at(&self, rules: &Rules, grid: &Grid, g: &Group) -> bool {
        g.cells
            .iter()
            .chain(&g.missing)
            .all(|&i| grid.nodes(i).iter().all(|&n| rules.legal[self.octants[n] as usize]))
    }

    /// A radial run of material may taper or turn across a sector seam. One run per
    /// sector keeps the requested number of webs. Pre-existing cuts in the source stay.
    fn web(&self, grid: &Grid, g: &Group) -> bool {
        if grid.sectors == 1 {
            return true;
        }
        let period = grid.n[1] / grid.sectors;
        for &i in &g.cells {
            let [x, y, z] = grid.coordinates(i);
            if y >= period {
                continue;
            }
            let mut last = self.material[grid.index([x, period - 1, z])];
            let mut starts = 0;
            let mut cut = 0;
            for k in 0..period {
                let on = self.material[grid.index([x, k, z])];
                if on && !last {
                    starts += 1;
                }
                if !on {
                    cut += 1;
                }
                if starts > 1 {
                    return false;
                }
                last = on;
            }
            // The first cut of a ring continues the opening of an adjacent ring. All places for
            // a new opening are alike, and it starts in the middle of the sector.
            let continues = [x.checked_sub(1), Some(x + 1).filter(|&a| a < grid.n[0])]
                .into_iter()
                .flatten()
                .any(|a| {
                    (0..period).any(|k| !self.material[grid.index([a, k, z])] && !self.material[grid.index([x, k, z])])
                });
            if cut == 1 && !continues && self.material[grid.index([x, period / 2, z])] {
                return false;
            }
            // A through opening in a repeated annular section grows from either
            // end. Keep it a single opening across the radial layers of the sector.
            if grid.extrude && grid.cylinder && !grid.pole {
                let open = |a| (0..period).any(|b| !self.material[grid.index([a, b, z])]);
                let left = (0..x).rev().find(|&a| open(a));
                let right = (x + 1..grid.n[0]).find(|&a| open(a));
                if cut == 0 {
                    if left.is_some() && right.is_some() {
                        return false;
                    }
                } else {
                    // Adjacent rings must share some air as well as solid.
                    // Otherwise the same angular cut makes two separate holes.
                    for neighbor in [left, right].into_iter().flatten() {
                        if x.abs_diff(neighbor) > 1
                            || !(0..period).any(|k| {
                                !self.material[grid.index([neighbor, k, z])] && !self.material[grid.index([x, k, z])]
                            })
                        {
                            return false;
                        }
                    }
                }
            }
        }
        true
    }

    /// Changes a design group atomically, restoring all entries on rejection.
    fn change(&mut self, rules: &Rules, grid: &Grid, g: &Group, action: Move) -> bool {
        let value = action == Move::Grow;
        let mass = self.mass;
        self.set(grid, g, value);
        let supported = rules.support.is_empty()
            || g.cells.iter().all(|&i| {
                if value {
                    rules.supported(self, i)
                } else {
                    rules.dependents[i]
                        .iter()
                        .all(|&j| !self.material[j] || rules.supported(self, j))
                }
            });
        let severs = action == Move::Trim && g.cells.iter().any(|&i| rules.cuts_bar(self, i));
        if supported && !severs && self.web(grid, g) && self.manifold_at(rules, grid, g) {
            return true;
        }
        self.set(grid, g, !value);
        self.mass = mass;
        false
    }
}
