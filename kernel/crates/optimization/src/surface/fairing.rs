//! Fairing of a control net with arbitrary topology. Each step reads the same
//! old positions at every vertex, including all images under a shape constraint.

use std::collections::BTreeSet;

use pm_numerics::{LINEAR_RESOLUTION, Vec3};

use super::{Design, Domain, Net, Patch};
use crate::Failure;
use crate::grid::SIDES;

/// A half step annihilates the alternating mode at the top of the spectrum, 2.
const RELAX: f64 = 0.5;
/// A forward and an equal backward step multiply a mode of eigenvalue λ by
/// 1 − (λ/2)². Three pairs bring half-frequency ripples below half amplitude.
const SECTION_PAIRS: usize = 3;
/// Leave one sixteenth of a step after the backward pass. On a regular sheet
/// this adds 1/32 of a cell squared of variance along each coordinate per pair.
const NET_STEP: f64 = 1.0 / 16.0;
/// A variance of one and a half cells squared across a regular sheet damps
/// stair steps while retaining curvature at the scale of several layers.
const SHEET_PAIRS: usize = 48;
/// The diffusion radius is at most one thirteenth of the narrowest dimension
/// on a resolved sheet (√1.5 / 16). On coarser grids use the same fraction
/// down to the three pairs needed to remove alternating grid ripples.
const FULL_WIDTH: usize = 16;

/// Two opposite sides of a single layer, paired across the material of a
/// thin web or the air of a narrow slot. The direction is unit length.
struct Tie {
    ends: [usize; 2],
    direction: Vec3,
}

impl Domain {
    /// Each pair of corners is represented once, even on a periodic seam.
    /// Coincident corners of a wedge have no separation to preserve.
    fn ties(&self, design: &Design) -> Vec<Tie> {
        let mut pairs = BTreeSet::new();
        for (i, &solid) in design.material.iter().enumerate() {
            for (axis, pair) in self.grid.neighbors(i).as_chunks::<2>().0.iter().enumerate() {
                if pair
                    .iter()
                    .all(|other| other.is_some_and(|j| design.material[j]) != solid)
                {
                    let nodes = self.grid.nodes(i);
                    for v in SIDES[2 * axis] {
                        let a = nodes[v];
                        let b = nodes[v | (1 << axis)];
                        pairs.insert([a.min(b), a.max(b)]);
                    }
                }
            }
        }
        pairs
            .into_iter()
            .filter_map(|[a, b]| {
                let direction = (self.nodes[b] - self.nodes[a]).normalized()?;
                Some(Tie {
                    ends: [a, b],
                    direction,
                })
            })
            .collect()
    }
}

/// A moving vertex and its stencil. Cap interiors and protected rims never
/// enter this list. Cap boundary vertices move only in the plane of the cap.
struct Ring {
    at: usize,
    adjacent: Vec<usize>,
    cap: bool,
    ties: usize,
}

impl Net {
    /// Collect all free adjacency once. In an extrusion the only contributors
    /// are neighbours in the same section, including on both end planes.
    fn rings(&self, domain: &Domain, locked: &[bool], ties: &[Tie]) -> Result<Vec<Ring>, Failure> {
        let grid = &domain.grid;
        let mut links = vec![Vec::new(); domain.nodes.len()];
        let mut cap = vec![false; domain.nodes.len()];
        let mut degree = vec![0usize; domain.nodes.len()];
        for tie in ties {
            for i in tie.ends {
                degree[i] += 1;
            }
        }
        for (&[a, b], seam) in &self.edges {
            let other = seam.second.ok_or(Failure::Surface)?;
            if seam.first == Patch::Cap || other == Patch::Cap {
                cap[a] = true;
                cap[b] = true;
            }
            if seam.first == Patch::Cap && other == Patch::Cap {
                continue;
            }
            let edge = domain.nodes[a] - domain.nodes[b];
            if grid.extrude
                && edge
                    .normalized()
                    .is_some_and(|d| d.is_parallel_within(grid.frame.z(), edge.length(), LINEAR_RESOLUTION))
            {
                continue;
            }
            links[a].push(b);
            links[b].push(a);
        }
        Ok(links
            .into_iter()
            .enumerate()
            .filter(|(i, adjacent)| !locked[*i] && !adjacent.is_empty())
            .map(|(i, adjacent)| Ring {
                at: i,
                adjacent,
                cap: cap[i],
                ties: degree[i],
            })
            .collect())
    }

    /// Interleave Laplacian fairing with a correction of the change in thickness
    /// across each one-cell layer. The two sides share the correction equally.
    /// At a junction each vertex takes the mean of its incident corrections.
    /// Work per pair is linear in the boundary size, with no allocations.
    pub(super) fn fair(&self, domain: &Domain, design: &Design, locked: &[bool]) -> Result<Vec<Vec3>, Failure> {
        let grid = &domain.grid;
        let (pairs, reverse, ties) = if grid.extrude {
            (SECTION_PAIRS, -RELAX, Vec::new())
        } else {
            let width = grid.n.into_iter().fold(FULL_WIDTH, usize::min);
            let scaled = SHEET_PAIRS * width * width / (FULL_WIDTH * FULL_WIDTH);
            (scaled.max(SECTION_PAIRS), NET_STEP - RELAX, domain.ties(design))
        };
        let rings = self.rings(domain, locked, &ties)?;
        let mut positions = domain.nodes.clone();
        let mut next = positions.clone();
        for _ in 0..pairs {
            for step in [RELAX, reverse] {
                for ring in &rings {
                    let i = ring.at;
                    let mut shift = ring
                        .adjacent
                        .iter()
                        .fold(Vec3::ZERO, |sum, &j| sum + (positions[j] - positions[i]))
                        * (step / ring.adjacent.len() as f64);
                    if ring.cap {
                        shift = shift.perpendicular_to(grid.frame.z());
                    }
                    next[i] = positions[i] + shift;
                }
                std::mem::swap(&mut positions, &mut next);
            }
            if !ties.is_empty() {
                // Accumulate in the spare buffer. Entries outside the moving
                // rings stay at their original positions in both buffers.
                for tie in &ties {
                    for i in tie.ends {
                        next[i] = Vec3::ZERO;
                    }
                }
                for tie in &ties {
                    let [a, b] = tie.ends;
                    let relative = (positions[b] - domain.nodes[b]) - (positions[a] - domain.nodes[a]);
                    let correction = tie.direction * (0.5 * relative.dot(tie.direction));
                    next[a] = next[a] + correction;
                    next[b] = next[b] - correction;
                }
                for ring in &rings {
                    if ring.ties > 0 && !ring.cap {
                        let i = ring.at;
                        positions[i] = positions[i] + next[i] * (1.0 / ring.ties as f64);
                    }
                }
                for tie in &ties {
                    for i in tie.ends {
                        next[i] = domain.nodes[i];
                    }
                }
            }
        }
        for ring in rings {
            positions[ring.at] = grid.confine(positions[ring.at], ring.cap);
        }
        Ok(positions)
    }
}
