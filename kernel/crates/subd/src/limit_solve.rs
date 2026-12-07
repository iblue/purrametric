//! The limit map of a layout as a linear map, and the solve that inverts it: the positions of some vertices of a cage for
//! which their limit points lie at given targets.
//!
//! For a fixed connectivity and fixed tags the limit point of every vertex is a fixed weighted sum of the positions of
//! the vertices of the cage (a [`Stencil`]); the layout keeps them. A solve works with those sums alone: it builds no
//! surface, so it cannot fail on a surface that folds on the way.

use std::cmp::Ordering;

use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact};

use crate::error::CageError;
use crate::ids::VertexIndex;
use crate::layout::Layout;
use crate::stencil::{RefinePoint, Stencil};

/// The most rounds of the iteration that places limit points ([`Layout::solve_limit_points`]) before it gives up.
///
/// The gap of a round is the gap of the round before it multiplied by I − A, where A is the matrix of the limit masks of
/// the vertices that are placed. On a regular grid A has the eigenvalues of a tensor product of the mask (4 + 2 cos θ) / 6,
/// so the slowest mode (θ = π in both directions) has the eigenvalue 1/9 and I − A the eigenvalue 8/9: the gap shrinks to
/// 8/9 of itself per round at worst. From a gap of 10³ millimetres, the size of the largest model, to the linear
/// resolution of 10⁻⁵ millimetres is a factor of 10⁸, which takes ln(10⁸) / ln(9/8) = 156.4, so 157 rounds. The bound is
/// twice that, 314: regular grids, tubes, vertices of valence 3 and 12 and the cages measured in the tests settle in at
/// most 116 rounds from that start (a face of 6 sides: 176), and the margin covers cages whose rates are measured and not
/// proved. A cage with a face of many sides settles slower still and may need more than the bound, which is then reported by
/// [`CageError::PullDiverged`].
pub const PULL_STEPS_MAX: usize = 314;

/// The positions a solve found and the number of rounds it took.
///
/// Invariant: `positions` has an entry for every vertex of the cage, in the order of the dense indices; the vertices
/// that were not asked for are where they were.
#[derive(Clone, Debug, PartialEq)]
pub struct LimitSolution {
    /// The position of every vertex of the cage.
    pub positions: Vec<Vec3>,
    /// The number of rounds that changed the positions: 0 if the limit points were at their targets already.
    pub rounds: usize,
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

    /// The positions of some vertices for which their limit points lie at targets, all other vertices staying where
    /// they are.
    ///
    /// Each round moves every unknown vertex by the vector from its limit point to its target, p ← p + (target − limit
    /// point), all vertices from the limit points of the round before. It ends when every limit point is within the
    /// linear resolution of its target. The limit points are the weighted sums of [`Layout::limit_stencil`], so a round
    /// costs the terms of the stencils and builds no surface.
    ///
    /// **When it converges.** For targets that stay where they are, the gaps (target − limit point) of the unknown
    /// vertices are multiplied by I − A in every round, A being the square matrix of the limit weights between the
    /// unknown vertices (the weights of the fixed vertices only move the targets by a constant). The weights of a mask are
    /// positive and sum to 1, so every eigenvalue λ of A has |λ| ≤ 1; the iteration contracts where 0 < λ, at the rate
    /// |1 − λ|. On a regular grid A is the symmetric tensor product of the mask (4 + 2 cos θ) / 6, its eigenvalues lie in
    /// [1/9, 1] and the slowest mode contracts by 8/9 per round, the rate [`PULL_STEPS_MAX`] is derived from. At the
    /// vertices of other valences A is not symmetric and the eigenvalues are measured, not proved: valences 3 and 12 settle
    /// as fast as the regular grid, but around a face of many sides there are eigenvalues near 0 and the rate rises above
    /// 0.97. A part of the targets that lies in the null space of A (λ = 0, as for the alternating mode of the corners of a
    /// cube) has no solution and is never reached. Both end in [`CageError::PullDiverged`] after [`PULL_STEPS_MAX`] rounds.
    ///
    /// # Parameters
    /// - `positions`: the position of every vertex of the cage, by dense index, as the iteration starts from them.
    /// - `unknowns`: the dense indices of the vertices that are placed, each once.
    /// - `target`: asked in every round for every unknown vertex: the place in `unknowns` and the limit point it has now;
    ///   returns the point it is to have, or nothing where it has none. A target that does not depend on the limit
    ///   point is a plain solve; one that does (the nearest point of a surface) makes the vertices slide onto it.
    ///
    /// # Returns
    /// The positions and the number of rounds.
    ///
    /// # Preconditions
    /// `positions` has an entry for every vertex of the cage the layout was built from, and `unknowns` names vertices of
    /// it, none twice; `target` returns finite points.
    ///
    /// # Errors
    /// [`CageError::NoTarget`] with the first vertex of `unknowns` for which `target` has no answer;
    /// [`CageError::PullDiverged`] with the vertex whose limit point is furthest from its target, if [`PULL_STEPS_MAX`]
    /// rounds were not enough or a position left the finite numbers.
    ///
    /// # Cost
    /// O(rounds · terms of the stencils of the unknown vertices) and `rounds` asks of `target` per vertex; no surface.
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
    /// let solution = layout
    ///     .solve_limit_points(&positions, &[VertexIndex::from_at(5)], |_, _| Some(target))
    ///     .expect("the iteration contracts");
    /// let limit = layout.limit_position(VertexIndex::from_at(5), &solution.positions);
    /// assert!(limit.dist(target) < 1e-5);
    /// // The mask weights the vertex by 16/36, so its height is 36/16 = 2.25 higher than its target's rise of 1.
    /// assert!((solution.positions[5].z - 2.25).abs() < 1e-4);
    /// ```
    pub fn solve_limit_points(
        &self,
        positions: &[Vec3],
        unknowns: &[VertexIndex],
        mut target: impl FnMut(usize, Vec3) -> Option<Vec3>,
    ) -> Result<LimitSolution, CageError> {
        let mut positions = positions.to_vec();
        let mut rounds = 0;
        loop {
            let round = self.measure(&positions, unknowns, &mut target)?;
            if round.settled {
                return Ok(LimitSolution { positions, rounds });
            }
            let named = |k: usize| self.cage.vertex_ids[unknowns[k].at()];
            if rounds == PULL_STEPS_MAX {
                return Err(CageError::PullDiverged(named(round.worst)));
            }
            for (k, &vertex) in unknowns.iter().enumerate() {
                let moved = positions[vertex.at()] + round.gaps[k];
                if !moved.is_finite() {
                    return Err(CageError::PullDiverged(named(k)));
                }
                positions[vertex.at()] = moved;
            }
            rounds += 1;
        }
    }

    /// The gap of every unknown vertex between its limit point and its target at some positions, whether all gaps are
    /// within the linear resolution, and the unknown with the greatest gap.
    ///
    /// # Errors
    /// [`CageError::NoTarget`] for the first unknown without a target.
    fn measure(
        &self,
        positions: &[Vec3],
        unknowns: &[VertexIndex],
        target: &mut impl FnMut(usize, Vec3) -> Option<Vec3>,
    ) -> Result<Round, CageError> {
        let mut round = Round {
            gaps: Vec::with_capacity(unknowns.len()),
            settled: true,
            worst: 0,
        };
        let mut farthest = 0.0;
        for (k, &vertex) in unknowns.iter().enumerate() {
            let limit = self.limit_position(vertex, positions);
            let Some(wanted) = target(k, limit) else {
                return Err(CageError::NoTarget(self.cage.vertex_ids[vertex.at()]));
            };
            assert!(wanted.is_finite(), "a target of the solve is a finite point");
            let gap = wanted - limit;
            round.settled &= limit.coincides(wanted, LINEAR_RESOLUTION);
            let distance = gap.length();
            let farther = compare_exact(
                distance,
                farthest,
                "the gaps of one round are ordered only to name the vertex that fails; a tie names either",
            ) == Ordering::Greater;
            if farther {
                farthest = distance;
                round.worst = k;
            }
            round.gaps.push(gap);
        }
        Ok(round)
    }
}

/// What one round of the solve found: the vector from the limit point to the target of every unknown vertex, whether all
/// of them are within the linear resolution, and the place of the unknown with the greatest gap.
struct Round {
    gaps: Vec<Vec3>,
    settled: bool,
    worst: usize,
}
