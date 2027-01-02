//! Fair fit of a quadrilateral control cage to a distance field. The net keeps the
//! topology of its start and trades distance for even curvature.
//! The fit works in the orthogonal frame of the stock. Positions exposed to the
//! distance field and the equilibrium solver are in model coordinates.

mod fitter;
mod limit;
mod model;
#[cfg(test)]
mod tests;

use super::{Boundary, Domain, distance::Sdf};
use crate::grid::Grid;
use fitter::Fitter;
pub(crate) use limit::Quadrature;
use limit::{Rows, SIDES};
use pm_numerics::{Comparison, DisjointSets, LINEAR_RESOLUTION, Vec3, clamp_exact, classify, compare_with_tolerance};
use pm_subd::{Cage, CageBuilder, Sharpness, SubdError};
use pm_topology::FaceId;
use std::array;
use std::collections::BTreeSet;
use std::sync::Arc;

/// One limit sample of a closed cage, supplied by the normal fit.
/// The area is its share of incident quads in mm². A protected rim may
/// move tangentially but must retain its support under a volume correction.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Sample {
    pub(crate) point: Vec3,
    pub(crate) normal: Vec3,
    pub(crate) area: f64,
    pub(crate) rim: bool,
}

/// One control with its images across the three mirror planes. The identity stands
/// for an absent plane. A fixed coordinate never moves.
#[derive(Clone, Copy, Debug)]
struct Vertex {
    images: [usize; 3],
    fixed: [bool; 3],
    corner: bool,
}

/// An oriented quad together with its smooth region and optional source.
#[derive(Clone, Copy, Debug)]
struct Quad {
    ids: [usize; SIDES],
    region: usize,
    source: Option<FaceId>,
}

/// A closed, oriented, all-quad cage with dense indices in the order of its
/// control and face arrays. The construction checks the adjacency and the mirror images.
#[derive(Clone, Debug)]
struct Model {
    cage: Cage,
    points: Vec<Vec3>,
    vertices: Vec<Vertex>,
    faces: Vec<Quad>,
    rings: Vec<Vec<usize>>,
    sharp: Vec<usize>,
    mirrors: [bool; 3],
}

impl Model {
    /// A coordinate outside the stock belongs to an extension removed by
    /// the final trim. A coordinate exactly on a bound is still admissible.
    fn beyond(grid: &Grid, p: Vec3, a: usize) -> bool {
        let below = compare_with_tolerance(p[a], grid.at(a, 0), LINEAR_RESOLUTION);
        let above = compare_with_tolerance(p[a], grid.at(a, grid.n[a]), LINEAR_RESOLUTION);
        matches!(below, Comparison::Less) || matches!(above, Comparison::Greater)
    }

    /// Apply a simultaneous motion respecting all reflection planes and
    /// immutable coordinates. Coordinates already past the stock are held.
    fn apply(&mut self, grid: &Grid, mut motion: Vec<Vec3>, separation: f64) -> f64 {
        self.project(&mut motion);
        let mut largest = 0.0;
        for (i, p) in self.points.iter_mut().enumerate() {
            let q: Vec3 = array::from_fn(|a| {
                if self.vertices[i].fixed[a] {
                    return p[a];
                }
                let [mut low, mut high] = grid.clear_span(a);
                if self.mirrors[a] {
                    match classify(p[a], LINEAR_RESOLUTION) {
                        Comparison::Within => return 0.0,
                        Comparison::Greater => {
                            low = pm_numerics::smaller_exact(separation, high, "minimum off-plane span")
                        }
                        Comparison::Less => {
                            high = pm_numerics::larger_exact(-separation, low, "minimum off-plane span")
                        }
                    }
                }
                clamp_exact(
                    p[a] + motion[i][a],
                    low,
                    high,
                    "free coordinate of a control inside the stock",
                )
            })
            .into();
            largest = pm_numerics::larger_exact(largest, (q - *p).max_norm(), "largest movement of any coordinate");
            *p = q;
        }
        largest
    }

    /// Orthogonal projection onto the subspace of admissible displacements.
    /// Each commuting reflection contributes one half-sum.
    fn project(&self, x: &mut [Vec3]) {
        for (a, &active) in self.mirrors.iter().enumerate() {
            if !active {
                continue;
            }
            let flip = |p: Vec3| Vec3::from(array::from_fn(|k| if a == k { -p[k] } else { p[k] }));
            for (i, v) in self.vertices.iter().enumerate() {
                let j = v.images[a];
                if j < i {
                    continue;
                }
                let mean = (x[i] + flip(x[j])) * 0.5;
                x[i] = mean;
                x[j] = flip(mean);
            }
        }
        for (p, v) in x.iter_mut().zip(&self.vertices) {
            *p = Vec3::from(array::from_fn(|a| if v.fixed[a] { 0.0 } else { p[a] }));
        }
    }

    fn result(&self, grid: &Grid) -> Option<Boundary> {
        let mut builder = CageBuilder::new(&self.cage);
        for (&id, &p) in self.cage.topology().vertex_ids().iter().zip(&self.points) {
            builder.set_position(id, grid.frame.global(p));
        }
        let cage = builder.finish().cage;
        cage.check().ok()?;
        let sources = cage
            .topology()
            .face_ids()
            .iter()
            .zip(&self.faces)
            .filter_map(|(&id, q)| Some((cage.face(id).number(), q.source?)))
            .collect();
        Some(Boundary {
            sources,
            ..Boundary::edited(&cage)
        })
    }
}

impl Boundary {
    /// Full-cage quadrature including the images of every reflected control.
    ///
    /// # Preconditions
    /// `quadrature` belongs to a cage of the same structure.
    pub(crate) fn samples(&self, domain: &Domain, quadrature: &Quadrature) -> Option<Vec<Sample>> {
        let grid = &domain.grid;
        let model = Model::new(self, grid)?;
        let fit = Fitter::new(&model, domain, quadrature.rows.clone());
        Some(
            fit.geometry(&model)
                .into_iter()
                .map(|s| Sample {
                    point: grid.frame.global(s.point),
                    normal: grid.frame.global_vector(s.normal),
                    ..s
                })
                .collect(),
        )
    }

    /// Fit a prescribed scalar normal displacement in mm at every sample.
    /// A failed fit leaves the original cage unchanged.
    ///
    /// # Preconditions
    /// `quadrature` belongs to a cage of the same structure.
    pub(crate) fn displaced(&self, domain: &Domain, quadrature: &Quadrature, distances: &[f64]) -> Option<Self> {
        let grid = &domain.grid;
        let mut model = Model::new(self, grid)?;
        let fit = Fitter::new(&model, domain, quadrature.rows.clone());
        fit.displace(&mut model, grid, distances)?;
        model.result(grid)
    }

    /// Smooth and project a starting net and fit its limit Surface. Then subdivide the
    /// net once and settle it again. The irregular controls stay those of the coarse
    /// net, so the added ones follow the shape without ripples.
    /// Returns the fitted cage with its two-sided deviation in model units, which
    /// includes a penalty per fold.
    /// Unsupported or invalid nets and unresolved fits return none.
    ///
    /// # Cost
    /// One sparse least-squares solve per step on sixteen samples per quad of the start.
    pub(crate) fn fit(&self, domain: &Domain, target: &Sdf) -> Option<(Self, f64)> {
        let grid = &domain.grid;
        let mut model = Model::new(self, grid)?;
        model.wrap(grid, target);
        let rows = Arc::new(Rows::new(&model.cage, limit::LEVEL)?);
        Fitter::new(&model, domain, rows).fit(&mut model, grid, target, false)?;
        let mut model = Model::new(&model.result(grid)?.subdivided(), grid)?;
        let rows = Arc::new(Rows::new(&model.cage, limit::LEVEL - 1)?);
        let score = Fitter::new(&model, domain, rows).fit(&mut model, grid, target, true)?;
        Some((model.result(grid)?, score))
    }

    /// The same limit Surface with four quads for each one. The quads of a contact keep its source.
    fn subdivided(&self) -> Self {
        let (cage, parents) = self.cage.subdivided();
        let sources = cage
            .topology()
            .face_ids()
            .iter()
            .zip(parents)
            .filter_map(|(&id, parent)| {
                let source = self.sources.get(&self.cage.face(parent).number())?;
                Some((cage.face(id).number(), *source))
            })
            .collect();
        Self {
            sources,
            ..Self::edited(&cage)
        }
    }

    /// Make every exact limit patch regular. Samples can miss a fold
    /// inside a patch, so the native conversion decides. The corners of a
    /// folded patch move towards their neighbours until it opens. Returns
    /// whether a control moved, or none if a fold persists or the net does
    /// not bound a single solid. The net keeps its topology either way.
    ///
    /// # Cost
    /// One conversion of the net to patches per round.
    pub(crate) fn mend(&mut self, domain: &Domain) -> Option<bool> {
        // Each round halves the offset of a corner from its neighbours.
        // After eight rounds less than half a percent of it remains.
        const ROUNDS: usize = 8;
        let mut moved = false;
        for _ in 0..=ROUNDS {
            let layout = self.cage.compact_layout().ok()?;
            let faces = match layout.surface(&self.cage.positions()) {
                Ok(complex) => return Self::encloses(&complex).then_some(moved),
                Err(SubdError::Fold { faces } | SubdError::Degenerate { faces }) => faces,
                Err(_) => return None,
            };
            let mut model = Model::new(self, &domain.grid)?;
            let topology = self.cage.topology();
            let quads = faces.iter().filter_map(|&id| topology.face_index(id)).map(|f| f.at());
            if !matches!(
                classify(model.relax(&domain.grid, quads), LINEAR_RESOLUTION),
                Comparison::Greater
            ) {
                return None;
            }
            *self = model.result(&domain.grid)?;
            moved = true;
        }
        None
    }
}
