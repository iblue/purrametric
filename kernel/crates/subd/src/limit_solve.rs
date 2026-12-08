//! The limit map of a layout as a linear map, and the least-squares solve that inverts it: the positions of some vertices
//! of a cage whose limit points are nearest to given targets.
//!
//! For a fixed connectivity and fixed tags the limit point of every vertex is a fixed weighted sum of the positions of
//! the vertices of the cage (a [`Stencil`]); the layout keeps them. A solve works with those sums alone: it builds no
//! surface, so it cannot fail on a surface that folds on the way.

use std::cmp::Ordering;

use pm_numerics::{Comparison, ConjugateGradient, LINEAR_RESOLUTION, MODEL_EXTENT, Vec3, classify, compare_exact};

use crate::error::CageError;
use crate::ids::VertexIndex;
use crate::layout::Layout;
use crate::stencil::{RefinePoint, Stencil};

/// By how much the residual of the normal equations must fall, relative to its start, for the gaps to fall to the linear
/// resolution.
///
/// A gap between a limit point and its target is at most the model extent at the start and must end below the linear
/// resolution, so it falls by the ratio of the two. The residual of the normal equations is the gap times the transpose of
/// the limit matrix, whose singular values are not below a hundredth of the largest for the cages of the kernel (the slowest
/// mode of a regular grid has the singular value 1/9, a face of many sides lowers it to a few hundredths); the residual is
/// that much smaller than the gap in the slowest mode, so it must fall by a hundredth of the ratio more.
pub(crate) const NORMAL_RESIDUAL_FRACTION: f64 = LINEAR_RESOLUTION / MODEL_EXTENT / SINGULAR_VALUE_MARGIN;

/// The ratio of the smallest singular value of the limit matrix that matters to its largest, below which the gap in that
/// mode is not brought to the linear resolution by [`NORMAL_RESIDUAL_FRACTION`]: a hundredth.
const SINGULAR_VALUE_MARGIN: f64 = 100.0;

/// The positions a solve found and the number of rounds it took.
///
/// Invariant: `positions` has an entry for every vertex of the cage, in the order of the dense indices; the vertices
/// that were not asked for are where they were.
#[derive(Clone, Debug, PartialEq)]
pub struct LimitSolution {
    /// The position of every vertex of the cage.
    pub positions: Vec<Vec3>,
    /// The number of rounds of the method of conjugate gradients, the most any of the three coordinates took: 0 if the
    /// limit points were at their targets already.
    pub rounds: usize,
}

/// The rows of the limit matrix of some vertices, restricted to the columns of those vertices.
///
/// Invariant: `start` has one entry more than there are unknowns and rises; the terms of unknown k are
/// `columns[start[k]..start[k + 1]]` with the weights at the same places. Established by [`Restricted::new`].
pub(crate) struct Restricted {
    start: Vec<usize>,
    columns: Vec<u32>,
    weights: Vec<f64>,
}

impl Restricted {
    /// The restriction of the limit matrix to the rows and columns of `unknowns`.
    ///
    /// # Returns
    /// The restricted matrix, and for every unknown the part of its limit point that the fixed vertices contribute.
    pub(crate) fn new(layout: &Layout, unknowns: &[VertexIndex], positions: &[Vec3]) -> (Restricted, Vec<Vec3>) {
        let mut place = vec![u32::MAX; positions.len()];
        for (k, vertex) in unknowns.iter().enumerate() {
            place[vertex.at()] = u32::try_from(k).expect("a cage has fewer than u32::MAX vertices");
        }
        let mut restricted = Restricted {
            start: vec![0],
            columns: Vec::new(),
            weights: Vec::new(),
        };
        let mut fixed = Vec::with_capacity(unknowns.len());
        for vertex in unknowns {
            let (vertices, weights) = layout.limits.terms(vertex.at());
            let mut contribution = Vec3::ZERO;
            for (&other, &weight) in vertices.iter().zip(weights) {
                match place[other as usize] {
                    u32::MAX => contribution.add_scaled(weight, &positions[other as usize]),
                    column => {
                        restricted.columns.push(column);
                        restricted.weights.push(weight);
                    }
                }
            }
            restricted.start.push(restricted.columns.len());
            fixed.push(contribution);
        }
        (restricted, fixed)
    }

    /// The diagonal of Lᵀ L: for each unknown, the sum of the squares of its weights in the rows.
    pub(crate) fn normal_diagonal(&self) -> Vec<f64> {
        let mut diagonal = vec![0.0; self.unknowns()];
        for (column, weight) in self.columns.iter().zip(&self.weights) {
            diagonal[*column as usize] += weight * weight;
        }
        diagonal
    }

    pub(crate) fn unknowns(&self) -> usize {
        self.start.len() - 1
    }

    /// Writes L v into `out`.
    pub(crate) fn apply(&self, v: &[f64], out: &mut [f64]) {
        for (k, row) in out.iter_mut().enumerate().take(self.unknowns()) {
            let mut sum = 0.0;
            for t in self.start[k]..self.start[k + 1] {
                sum += self.weights[t] * v[self.columns[t] as usize];
            }
            *row = sum;
        }
    }

    /// Writes L v into `out` for the three coordinates at once: `v` and `out` hold all x, then all y, then all z, each of
    /// the length of the number of unknowns. The same sums as three calls of [`Restricted::apply`], in one pass over
    /// the terms.
    pub(crate) fn apply_axes(&self, v: &[f64], out: &mut [f64]) {
        let n = self.unknowns();
        for k in 0..n {
            let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
            for t in self.start[k]..self.start[k + 1] {
                let (w, c) = (self.weights[t], self.columns[t] as usize);
                x += w * v[c];
                y += w * v[n + c];
                z += w * v[2 * n + c];
            }
            (out[k], out[n + k], out[2 * n + k]) = (x, y, z);
        }
    }

    /// Writes Lᵀ v into `out` for the three coordinates at once, as [`Restricted::apply_axes`] does for L.
    pub(crate) fn apply_transposed_axes(&self, v: &[f64], out: &mut [f64]) {
        let n = self.unknowns();
        out.fill(0.0);
        for k in 0..n {
            let (x, y, z) = (v[k], v[n + k], v[2 * n + k]);
            for t in self.start[k]..self.start[k + 1] {
                let (w, c) = (self.weights[t], self.columns[t] as usize);
                out[c] += w * x;
                out[n + c] += w * y;
                out[2 * n + c] += w * z;
            }
        }
    }

    /// Writes Lᵀ v into `out`, summed in the order of the rows.
    pub(crate) fn apply_transposed(&self, v: &[f64], out: &mut [f64]) {
        out.fill(0.0);
        for (k, &value) in v.iter().enumerate().take(self.unknowns()) {
            for t in self.start[k]..self.start[k + 1] {
                out[self.columns[t] as usize] += self.weights[t] * value;
            }
        }
    }
}

/// The coordinate `axis` of a point.
pub(crate) fn coordinate(p: Vec3, axis: usize) -> f64 {
    match axis {
        0 => p.x,
        1 => p.y,
        _ => p.z,
    }
}

impl Layout {
    /// The limit point of a vertex as a weighted sum of the vertices of the cage.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex.
    ///
    /// # Returns
    /// The stencil whose sum over the positions is the point where the surface passes through the vertex, the point
    /// [`Layout::limit_point`] evaluates. The weights sum to 1.
    ///
    /// # Preconditions
    /// `vertex` is a vertex of the cage the layout was built from.
    ///
    /// # Cost
    /// O(terms), an allocation per merged term; a few dozen terms for a vertex of valence 4.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, SubdFaces};
    ///
    /// let op = CageOp::Plane(PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 3.0,
    ///     width: 3.0,
    ///     faces: [3, 3],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a plane has a layout");
    /// // A vertex of the inner part of a grid has the mask (1, 4, 1) ⊗ (1, 4, 1) / 36: nine vertices, the middle one 16/36.
    /// let inner = cage.topology().vertex_index(cage.vertex_by_number(6).expect("a vertex")).expect("indexed");
    /// let stencil = layout.limit_stencil(inner);
    /// assert_eq!(stencil.terms().len(), 9);
    /// assert!((stencil.weight_sum() - 1.0).abs() < 1e-12);
    /// ```
    pub fn limit_stencil(&self, vertex: VertexIndex) -> Stencil {
        let (vertices, weights) = self.limits.terms(vertex.at());
        let units: Vec<Stencil> = vertices.iter().map(|&v| Stencil::unit(v as usize)).collect();
        Stencil::combination(weights.iter().copied().zip(&units))
    }

    /// The limit point of a vertex for the positions of the cage, by its stencil: no surface is built.
    ///
    /// # Parameters
    /// - `vertex`: the dense index of the vertex.
    /// - `positions`: the position of every vertex of the cage, by dense index.
    ///
    /// # Preconditions
    /// `vertex` is a vertex of the cage the layout was built from and `positions` has an entry for every vertex.
    ///
    /// # Cost
    /// O(terms of the stencil), no allocation.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, SubdFaces, VertexIndex};
    ///
    /// let op = CageOp::Plane(PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 3.0,
    ///     width: 3.0,
    ///     faces: [3, 3],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a plane has a layout");
    /// // A flat grid with an evenly spaced lattice is its own limit surface: the limit point of a vertex is the vertex.
    /// let positions = cage.positions();
    /// let limit = layout.limit_position(VertexIndex::from_at(5), &positions);
    /// assert!(limit.dist(positions[5]) < 1e-12);
    /// ```
    pub fn limit_position(&self, vertex: VertexIndex, positions: &[Vec3]) -> Vec3 {
        self.limits.position(vertex.at(), positions)
    }

    /// The positions of some vertices whose limit points are nearest to their targets in least squares, all other vertices
    /// staying where they are; among several such positions, the ones nearest to the present positions.
    ///
    /// The limit points of the unknown vertices are L x + c, where L is the matrix of the limit weights between the
    /// unknown vertices and c what the fixed vertices contribute. The least-squares positions are those with
    /// Lᵀ L x = Lᵀ (target − c); they are found for each coordinate by the method of conjugate gradients
    /// ([`ConjugateGradient`]) started at the present positions, whose iterates stay in the present positions plus the
    /// range of Lᵀ L, so that a change of the positions along the null space of L (which changes no limit point) is never
    /// made: the result is the minimizer nearest to the start. Where the targets can be reached, the limit points end within
    /// the linear resolution of them; where a part of them lies outside the range of L (the alternating mode of the
    /// corners of a cube, whose limit points it does not move), they cannot, and the solve fails.
    ///
    /// # Parameters
    /// - `positions`: the position of every vertex of the cage, by dense index; the start of the solve.
    /// - `unknowns`: the dense indices of the vertices that are placed, each once.
    /// - `targets`: where the limit point of each unknown vertex is to lie, in the order of `unknowns`.
    ///
    /// # Returns
    /// The positions of every vertex and the number of rounds.
    ///
    /// # Preconditions
    /// `positions` has an entry for every vertex of the cage the layout was built from, `unknowns` names vertices of it,
    /// none twice, and `targets` has one finite point for each.
    ///
    /// # Errors
    /// [`CageError::Unreachable`] with the vertex whose limit point lies farthest from its target, if any lies farther
    /// than the linear resolution after the solve.
    ///
    /// # Cost
    /// At most [`ConjugateGradient::rounds_max`] rounds per coordinate, each over the terms of the stencils of the unknown
    /// vertices twice (the matrix and its transpose); in practice tens of rounds. No surface is built.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_numerics::Vec3;
    /// use pm_subd::{Anchor, Cage, CageOp, NoGeometry, Placement, PlaneParameters, SubdFaces, VertexIndex};
    ///
    /// let op = CageOp::Plane(PlaneParameters {
    ///     placement: Placement { frame: Frame::WORLD, anchor: Anchor::Corner },
    ///     length: 3.0,
    ///     width: 3.0,
    ///     faces: [3, 3],
    /// });
    /// let cage = Cage::new().apply(&op, &NoGeometry).expect("a plane").cage;
    /// let layout = cage.layout(SubdFaces::Merged).expect("a plane has a layout");
    /// let positions = cage.positions();
    /// // Lift the limit point of the vertex 5 by one: its cage point rises by more, since the neighbours stay.
    /// let target = positions[5] + Vec3::Z;
    /// let vertex = VertexIndex::from_at(5);
    /// let solution = layout
    ///     .solve_limit_points(&positions, &[vertex], &[target])
    ///     .expect("the target can be reached");
    /// assert!(layout.limit_position(vertex, &solution.positions).dist(target) < 1e-5);
    /// // The mask weights the vertex by 16/36, so its height is 36/16 = 2.25.
    /// assert!((solution.positions[5].z - 2.25).abs() < 1e-4);
    /// ```
    pub fn solve_limit_points(
        &self,
        positions: &[Vec3],
        unknowns: &[VertexIndex],
        targets: &[Vec3],
    ) -> Result<LimitSolution, CageError> {
        assert_eq!(unknowns.len(), targets.len(), "one target per unknown vertex");
        let (matrix, fixed) = Restricted::new(self, unknowns, positions);
        let n = unknowns.len();
        let mut solved = positions.to_vec();
        let mut rounds = 0;
        let mut scratch = vec![0.0; n];
        for axis in 0..3 {
            // Lᵀ L x = Lᵀ (target − c), from the present coordinates.
            let wanted: Vec<f64> = (0..n)
                .map(|k| coordinate(targets[k], axis) - coordinate(fixed[k], axis))
                .collect();
            let mut rhs = vec![0.0; n];
            matrix.apply_transposed(&wanted, &mut rhs);
            let start: Vec<f64> = unknowns.iter().map(|v| coordinate(positions[v.at()], axis)).collect();
            let normal = |v: &[f64], out: &mut [f64]| {
                matrix.apply(v, &mut scratch);
                matrix.apply_transposed(&scratch, out);
            };
            let solution = ConjugateGradient::solve(normal, &rhs, &start, NORMAL_RESIDUAL_FRACTION)
                .expect("LᵀL is positive semidefinite");
            rounds = rounds.max(solution.rounds);
            for (k, vertex) in unknowns.iter().enumerate() {
                let place = &mut solved[vertex.at()];
                match axis {
                    0 => place.x = solution.x[k],
                    1 => place.y = solution.x[k],
                    _ => place.z = solution.x[k],
                }
            }
        }
        let mut worst: Option<(usize, f64)> = None;
        for (k, &vertex) in unknowns.iter().enumerate() {
            let miss = self.limit_position(vertex, &solved).dist(targets[k]);
            let farther = worst.is_none_or(|(_, far)| {
                compare_exact(
                    miss,
                    far,
                    "the misses of the vertices are ordered only to name the one that fails; a tie names either",
                ) == Ordering::Greater
            });
            if farther {
                worst = Some((k, miss));
            }
        }
        if let Some((k, miss)) = worst
            && classify(miss, LINEAR_RESOLUTION) == Comparison::Greater
        {
            return Err(CageError::Unreachable(self.cage.vertex_ids[unknowns[k].at()]));
        }
        Ok(LimitSolution {
            positions: solved,
            rounds,
        })
    }
}
