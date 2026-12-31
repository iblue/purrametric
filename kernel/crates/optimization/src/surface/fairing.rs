//! Fairing of a control net with arbitrary topology. Each step reads the same
//! old positions at every vertex, including all images under a shape constraint.

mod diffusion;

use std::collections::BTreeSet;

use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify};

use super::{Grid, Net, Patch};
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

/// At twice the pitch, half the passes give twice the fine-grid
/// variance, covering the uncertainty within each pair of samples.
const PAIRED_PASSES: usize = SHEET_PAIRS / 2;
/// At each pair of passes spend one eighth of the net diffusion step
/// pulling the fit back towards its observations.
const DATA_WEIGHT: f64 = NET_STEP / 8.0;
/// Allow the two sides together to lose half of one crossing margin
/// before opposing the contraction of a fitted layer.
const CONTRACTION: f64 = super::CROSSING_MARGIN / 2.0;

/// The reference positions for the fairing. Observations use the same
/// node numbering as the control lattice, including its fixed corners.
#[derive(Clone, Copy)]
pub(super) enum Fit<'a> {
    Lattice,
    Contour {
        targets: &'a [Vec3],
        paired: bool,
        stock: &'a [bool],
    },
}

/// Origin and outward motion per unit step of a free control. Both
/// the motion and this control's share of the projected area include
/// the taper into fixed rims. Travel accounts for opposing layers and
/// the local span.
#[derive(Clone, Copy, Debug)]
pub(super) struct Projection {
    pub(super) origin: Vec3,
    pub(super) motion: Vec3,
    pub(super) radius: f64,
    pub(super) area: f64,
}

/// Control positions and the free controls' starting points for the
/// final projection, both in grid node numbering. Other fits have no step.
pub(super) struct Fitted {
    pub(super) positions: Vec<Vec3>,
    pub(super) before: Vec<(usize, Projection)>,
}

impl From<Vec<Vec3>> for Fitted {
    fn from(positions: Vec<Vec3>) -> Self {
        Self {
            positions,
            before: Vec::new(),
        }
    }
}

/// Two opposite sides of a single layer, paired across the material of a
/// thin web or the air of a narrow slot. The direction is unit length.
struct Tie {
    ends: [usize; 2],
    direction: Vec3,
    width: f64,
}

impl Tie {
    /// A lattice tie restores the original separation. A contour tie
    /// permits expansion and corrects only a resolved loss past its allowance.
    fn correction(&self, change: Vec3, fit: Fit<'_>) -> Vec3 {
        let shift = change.dot(self.direction);
        let excess = match fit {
            Fit::Lattice => shift,
            Fit::Contour { .. } => {
                let residual = shift + self.width * CONTRACTION;
                match classify(residual, LINEAR_RESOLUTION) {
                    Comparison::Less => residual,
                    Comparison::Within | Comparison::Greater => 0.0,
                }
            }
        };
        self.direction * (0.5 * excess)
    }
}

impl Grid {
    /// Each pair of corners is represented once, even on a periodic seam.
    /// Coincident corners of a wedge have no separation to preserve.
    fn ties(&self, nodes: &[Vec3], material: &[bool]) -> Vec<Tie> {
        let mut pairs = BTreeSet::new();
        for (i, &solid) in material.iter().enumerate() {
            for (axis, pair) in self.neighbors(i).as_chunks::<2>().0.iter().enumerate() {
                if pair.iter().all(|other| other.is_some_and(|j| material[j]) != solid) {
                    let nodes = self.nodes(i);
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
                let direction = (nodes[b] - nodes[a]).normalized()?;
                Some(Tie {
                    ends: [a, b],
                    direction,
                    width: nodes[b].dist(nodes[a]),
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

impl Ring {
    /// Unnormalised umbrella stencil from the common positions of a pass.
    fn sum(&self, positions: &[Vec3]) -> Vec3 {
        self.adjacent
            .iter()
            .fold(Vec3::ZERO, |sum, &j| sum + (positions[j] - positions[self.at]))
    }
}

impl Net {
    /// Collect all free adjacency once. In an extrusion the only contributors
    /// are neighbours in the same section, including on both end planes.
    fn rings(&self, grid: &Grid, nodes: &[Vec3], locked: &[bool], ties: &[Tie]) -> Result<Vec<Ring>, Failure> {
        let mut links = vec![Vec::new(); nodes.len()];
        let mut cap = vec![false; nodes.len()];
        let mut degree = vec![0usize; nodes.len()];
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
            let edge = nodes[a] - nodes[b];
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
    pub(super) fn fair(
        &self,
        grid: &Grid,
        nodes: &[Vec3],
        material: &[bool],
        locked: &[bool],
        fit: Fit<'_>,
    ) -> Result<Fitted, Failure> {
        let (pairs, reverse, ties) = if grid.extrude {
            (SECTION_PAIRS, -RELAX, Vec::new())
        } else {
            let width = grid.n.into_iter().fold(FULL_WIDTH, usize::min);
            let scaled = SHEET_PAIRS * width * width / (FULL_WIDTH * FULL_WIDTH);
            (scaled.max(SECTION_PAIRS), NET_STEP - RELAX, grid.ties(nodes, material))
        };
        let rings = self.rings(grid, nodes, locked, &ties)?;
        let (base, pairs) = match fit {
            Fit::Lattice => (nodes, pairs),
            Fit::Contour { targets, paired, .. } => (targets, if paired { PAIRED_PASSES } else { pairs }),
        };
        let mut positions = base.to_vec();
        let mut next = positions.clone();
        for _ in 0..pairs {
            for step in [RELAX, reverse] {
                for ring in &rings {
                    let i = ring.at;
                    let mut shift = ring.sum(&positions) * (step / ring.adjacent.len() as f64);
                    if ring.cap {
                        shift = shift.perpendicular_to(grid.frame.z());
                    }
                    next[i] = positions[i] + shift;
                }
                std::mem::swap(&mut positions, &mut next);
            }
            if let Fit::Contour { targets, .. } = fit {
                for ring in &rings {
                    let i = ring.at;
                    positions[i] = positions[i] + (targets[i] - positions[i]) * DATA_WEIGHT;
                }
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
                    let relative = (positions[b] - base[b]) - (positions[a] - base[a]);
                    let correction = tie.correction(relative, fit);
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
                        next[i] = base[i];
                    }
                }
            }
        }
        if let Fit::Contour { stock, .. } = fit {
            let before = self.diffuse(&rings, &mut positions, &mut next, &ties, stock, grid.pitch);
            Ok(Fitted { positions, before })
        } else {
            for ring in rings {
                positions[ring.at] = grid.confine(positions[ring.at], ring.cap);
            }
            Ok(positions.into())
        }
    }
}
