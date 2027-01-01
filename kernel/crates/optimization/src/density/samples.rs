//! The independent densities of a search. A free volume has one variable
//! per leaf of the mesh and equal variables at mirrored leaves. A section,
//! a sector or a print keeps every lattice cell, because its constraints
//! relate single cells.

use super::{Design, Domain, Fem, Rules, Structure};
use crate::structure::Sites;
use pm_numerics::DisjointSets;
use std::sync::Arc;

/// Sites with one common density. The mass is that of all members in kg.
#[derive(Clone, Debug)]
pub(super) struct Orbit {
    pub(super) members: Vec<usize>,
    pub(super) mass: f64,
    pub(super) free: bool,
    pub(super) enabled: bool,
}

/// The sites of one mesh with their roles. Every site belongs to exactly
/// one orbit or lies outside the design. Rebuilt with the mesh.
#[derive(Clone, Debug)]
pub(super) struct Samples {
    pub(super) sites: Sites,
    pub(super) required: Vec<bool>,
    pub(super) enabled: Vec<bool>,
    pub(super) orbits: Arc<[Orbit]>,
}

impl Samples {
    /// The variables of the given mesh. The previous samples supply the
    /// orbits of a constrained design, which do not depend on the mesh.
    pub(super) fn new(
        fem: &Fem,
        system: &Structure,
        domain: &Domain,
        rules: &Rules,
        initial: &Design,
        previous: Option<&Self>,
    ) -> Self {
        if !domain.grid.free_volume() {
            return Self::cells(fem, system, domain, rules, initial, previous);
        }
        let sites = Sites::merged(fem, system, |i| initial.material[i].then_some(domain.required[i]));
        let n = sites.len();
        let mut required = vec![false; n];
        let mut sets = DisjointSets::new(n);
        for group in rules.groups.iter().filter(|g| initial.enabled(g)) {
            let first = sites.of(group.cells[0]);
            required[first] = !group.free;
            for &i in &group.cells[1..] {
                sets.union(first, sites.of(i));
                required[sites.of(i)] = !group.free;
            }
        }
        let mut index = vec![usize::MAX; n];
        let mut orbits: Vec<Orbit> = Vec::with_capacity(n);
        for (i, &fixed) in required.iter().enumerate() {
            let slot = &mut index[sets.find(i)];
            if *slot == usize::MAX {
                *slot = orbits.len();
                orbits.push(Orbit {
                    members: Vec::new(),
                    mass: 0.0,
                    free: !fixed,
                    enabled: true,
                });
            }
            let orbit = &mut orbits[*slot];
            orbit.members.push(i);
            orbit.mass += sites.volume(i) * domain.kg_per_volume;
        }
        Self {
            sites,
            required,
            enabled: vec![true; n],
            orbits: orbits.into(),
        }
    }

    /// One variable per design group on the cells of the lattice.
    pub(super) fn cells(
        fem: &Fem,
        system: &Structure,
        domain: &Domain,
        rules: &Rules,
        initial: &Design,
        previous: Option<&Self>,
    ) -> Self {
        let orbits = previous.map_or_else(
            || {
                rules
                    .groups
                    .iter()
                    .map(|g| Orbit {
                        members: g.cells.clone(),
                        mass: g.mass,
                        free: g.free,
                        enabled: initial.enabled(g),
                    })
                    .collect()
            },
            |old| old.orbits.clone(),
        );
        Self {
            sites: Sites::cells(fem, system),
            required: domain.required.clone(),
            enabled: initial.material.clone(),
            orbits,
        }
    }

    /// Density one on prescribed and zero on absent sites, the given value
    /// of its leaf on every other site.
    pub(super) fn assign(&self, leaves: &[f64]) -> Arc<[f64]> {
        (0..self.sites.len())
            .map(|i| match (self.enabled[i], self.required[i]) {
                (false, _) => 0.0,
                (true, true) => 1.0,
                (true, false) => leaves[self.sites.leaf(i)],
            })
            .collect()
    }

    /// Orthogonal projection in the volume inner product onto equal values
    /// in every orbit. The transpose in that metric is the same operation.
    pub(super) fn share(&self, values: &mut [f64]) {
        for orbit in self.orbits.iter().filter(|o| o.members.len() > 1) {
            let mut integral = 0.0;
            let mut volume = 0.0;
            for &i in &orbit.members {
                let v = self.sites.volume(i);
                integral += v * values[i];
                volume += v;
            }
            let value = integral / volume;
            for &i in &orbit.members {
                values[i] = value;
            }
        }
    }
}
