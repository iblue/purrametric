//! The limit solve with the faces kept: the least squares of the limit points under a convex family of linear constraints
//! that implies that no face of the cage turns over.
//!
//! **The problem.** The positions of some vertices whose limit points are nearest to given targets in least squares
//! ([`Layout::solve_limit_points`]) are not always a cage whose faces face the right way. Along a line of the net the
//! limit points of a smooth chain of cage points are (1, 4, 1) / 6 of them, so the spacings d of the cage solve a
//! tridiagonal system whose right side is the spacings h of the targets, and the inverse of that system has the kernel
//! (−(2 − √3))^|k|, which alternates in sign. A spacing of the targets that rises by more than 3 + √3 between two
//! neighbouring intervals therefore makes a spacing of the cage negative: the faces over that interval are turned over,
//! though the surface they define is smooth. Where that happens the targets cannot be reached by a cage that faces the
//! right way, and the nearest targets that can are wanted.
//!
//! **The constraints.** Every face has a nominal polygon, the polygon of the targets of its corners, a side N (the
//! direction of its area vector) and, seen along N from the centre of the polygon, the vectors ρ_i to its corners. The
//! cage face has the vectors r_i from the mean of its corners to them, in the plane across N. The constraints, linear in
//! the positions, are for every corner: r_i · u_i is at least a share of |ρ_i| (u_i the direction of ρ_i), and r_i lies
//! within the angle α_i of u_i, as two half planes (r_i · (tan α_i · u_i ∓ N × u_i) ≥ 0). With θ_i the angle from ρ_i to
//! ρ_(i+1), α_i is a share of the half of the least of θ and π − θ of the two fans at the corner. The constraints imply
//! that the area of the cage face along N is positive (see [`Facing`]).
//!
//! **The solve.** Where the unconstrained solution keeps every face (its area along N, over its perimeter, is above the
//! linear resolution) it is the result, bit for bit. Where one turns over, the result is the minimum of the squared
//! misses of the limit points under the constraints of every face, a convex quadratic program
//! ([`ConstrainedLeastSquares`]), started at the unconstrained solution; it exists, since the targets themselves as
//! positions meet the constraints.

use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, ConstrainedAccuracy, ConstrainedLeastSquares, LINEAR_RESOLUTION, LinearInequality,
    Vec3, atan2, classify, smaller_exact, tan,
};

use crate::error::CageError;
use crate::ids::VertexIndex;
use crate::layout::Layout;
use crate::limit_solve::{LimitSolution, Restricted, coordinate};

/// The share of the angle that the proof allows which the corners of a fan triangle may turn together from their nominal
/// directions: nine tenths. The proof allows them to turn by the whole of the smaller of its angle and its supplement, at
/// which the triangle would have no area; with nine tenths each fan triangle keeps at least a tenth of that angle, so its
/// area stays above the resolution by a margin and not at the boundary. A smaller share needs fewer corners to be near
/// their cone and makes the program that follows cost several times more (measured at a half).
const TURN_SHARE: f64 = 0.9;

/// The share of its nominal distance from the centre that a corner keeps at least: a half. It keeps a fan triangle from
/// collapsing onto the centre, where its area would be lost though its angle is kept.
const REACH_SHARE: f64 = 0.5;

/// By how much the residual of each linear system of the program must fall: a thousandth. The steps of Newton's method are
/// repeated, so the error of each only has to be small against the step.
const PROGRAM_RESIDUAL_FRACTION: f64 = 1e-3;

/// A face of the cage that must keep its side.
///
/// Invariant: `corners` are at least 3 vertices of the cage in the order of the face, `nominal` their targets in the same
/// order. Established by the caller (the faces of a blueprint).
#[derive(Clone, Debug)]
pub(crate) struct FacingFace {
    /// The dense indices of the corners of the face, in the order around it.
    pub(crate) corners: Vec<VertexIndex>,
    /// The targets of the corners, in the same order.
    pub(crate) nominal: Vec<Vec3>,
}

/// The nominal geometry of a face seen from its centre.
///
/// **Why the constraints keep the face.** Let r_i be the vectors from the mean of the cage corners to the corners, in the
/// plane across N (the part of a corner along N does not change the area along N), and ρ_i those of the nominal polygon.
/// The area of a polygon along N is the sum over the sides of the area of the fan triangle from any point, ½ N · (r_i ×
/// r_(i+1)), and the mean is such a point. A fan triangle has a positive area when the angle from r_i to r_(i+1) lies in
/// (0, π). That angle is θ_i + φ_(i+1) − φ_i, with θ_i the nominal angle from ρ_i to ρ_(i+1) and φ_i the angle from ρ_i to
/// r_i. The constraints keep |φ_i| ≤ α_i and r_i · u_i above 0, so the angle is at least θ_i − α_i − α_(i+1) and at most
/// θ_i + α_i + α_(i+1), and with α_i + α_(i+1) below the least of θ_i and π − θ_i it lies in (0, π). So every fan triangle,
/// hence the face, has a positive area. The proof needs the nominal fans to be positive (θ_i in (0, π) for all i: the
/// nominal polygon is star-shaped about its mean), and a face for which they are not has no constraints.
struct Facing {
    /// The columns of the corners among the unknowns, none for a corner that stays.
    columns: Vec<Option<usize>>,
    /// The positions of the corners that stay (zero for the others).
    held: Vec<Vec3>,
    /// The unit side of the face.
    normal: Vec3,
    /// The unit directions of the nominal corners from the centre, in the plane across N, their lengths, and the half
    /// angles α_i.
    directions: Vec<Vec3>,
    lengths: Vec<f64>,
    turns: Vec<f64>,
}

impl Facing {
    /// The geometry of a face, or nothing where its nominal polygon has no side or is not star-shaped about its mean.
    fn new(face: &FacingFace, column: &[usize], positions: &[Vec3]) -> Option<Facing> {
        let count = face.nominal.len();
        let normal = Vec3::area_vector(face.nominal.iter().copied()).normalized()?;
        let size = Vec3::perimeter(&face.nominal);
        if classify(
            Vec3::area_vector(face.nominal.iter().copied()).length(),
            LINEAR_RESOLUTION * size,
        ) != Comparison::Greater
        {
            return None;
        }
        let centre = face.nominal.iter().fold(Vec3::ZERO, |sum, &p| sum + p) * (1.0 / count as f64);
        let seen: Vec<Vec3> = face
            .nominal
            .iter()
            .map(|&p| {
                let d = p - centre;
                d - normal * d.dot(normal)
            })
            .collect();
        let lengths: Vec<f64> = seen.iter().map(|d| d.length()).collect();
        if lengths
            .iter()
            .any(|&l| classify(l, LINEAR_RESOLUTION) != Comparison::Greater)
        {
            return None;
        }
        let directions: Vec<Vec3> = seen.iter().zip(&lengths).map(|(d, &l)| *d * (1.0 / l)).collect();
        // The angle from each corner to the next, in (0, π) for a star-shaped polygon.
        let angles: Vec<f64> = (0..count)
            .map(|i| {
                let (a, b) = (seen[i], seen[(i + 1) % count]);
                atan2(normal.dot(a.cross(b)), a.dot(b))
            })
            .collect();
        if angles.iter().any(|&t| {
            classify(t, ANGULAR_RESOLUTION) != Comparison::Greater
                || classify(std::f64::consts::PI - t, ANGULAR_RESOLUTION) != Comparison::Greater
        }) {
            return None;
        }
        // The room of a fan triangle: the least of its angle and its supplement.
        let room: Vec<f64> = angles
            .iter()
            .map(|&t| {
                smaller_exact(
                    t,
                    std::f64::consts::PI - t,
                    "an angle and its supplement of one fan triangle",
                )
            })
            .collect();
        let turns: Vec<f64> = (0..count)
            .map(|i| {
                TURN_SHARE
                    * 0.5
                    * smaller_exact(
                        room[(i + count - 1) % count],
                        room[i],
                        "the rooms of the two fans at a corner",
                    )
            })
            .collect();
        Some(Facing {
            columns: face
                .corners
                .iter()
                .map(|v| Some(column[v.at()]).filter(|&c| c != usize::MAX))
                .collect(),
            held: face
                .corners
                .iter()
                .map(|v| {
                    if column[v.at()] == usize::MAX {
                        positions[v.at()]
                    } else {
                        Vec3::ZERO
                    }
                })
                .collect(),
            normal,
            directions,
            lengths,
            turns,
        })
    }

    /// The inequality "the vector from the mean of the corners to corner `i`, along `a`, is at least `least`", for the
    /// unknowns of `n` vertices laid out by axis block (all x, then all y, then all z).
    fn along(&self, i: usize, a: Vec3, least: f64, n: usize) -> LinearInequality {
        let count = self.columns.len();
        let share = 1.0 / count as f64;
        let mut terms = Vec::new();
        let mut offset = -least;
        for k in 0..count {
            let weight = if k == i { 1.0 - share } else { -share };
            match self.columns[k] {
                Some(c) => {
                    terms.push((c, weight * a.x));
                    terms.push((n + c, weight * a.y));
                    terms.push((2 * n + c, weight * a.z));
                }
                None => offset += weight * a.dot(self.held[k]),
            }
        }
        LinearInequality { terms, offset }
    }

    /// The inequalities of the face: for each corner the share of its nominal distance and the two half planes of its cone.
    fn inequalities(&self, n: usize) -> Vec<LinearInequality> {
        let mut out = Vec::with_capacity(3 * self.columns.len());
        for i in 0..self.columns.len() {
            let u = self.directions[i];
            let w = self.normal.cross(u);
            let slope = tan(self.turns[i]);
            out.push(self.along(i, u, REACH_SHARE * self.lengths[i], n));
            out.push(self.along(i, u * slope - w, 0.0, n));
            out.push(self.along(i, u * slope + w, 0.0, n));
        }
        out
    }

    /// Whether the face of the cage at `positions` has its area along the side above the linear resolution times its
    /// perimeter (the convention of [`Cage::face_normal`](crate::Cage::face_normal)).
    fn keeps_side(&self, polygon: &[Vec3]) -> bool {
        classify(
            Vec3::area_vector(polygon.iter().copied()).dot(self.normal),
            LINEAR_RESOLUTION * Vec3::perimeter(polygon),
        ) == Comparison::Greater
    }
}

impl Layout {
    /// The positions of some vertices whose limit points are nearest to their targets in least squares, among those whose
    /// faces keep their sides; all other vertices stay where they are.
    ///
    /// The result is that of [`Layout::solve_limit_points`] where its cage keeps every face (the area of the face along
    /// its nominal side, over its perimeter, above the linear resolution). Where it does not, it is the minimum of the
    /// squared misses of the limit points under the linear constraints of every face (see the module), so the limit points
    /// miss their targets by what the constraints cost.
    ///
    /// # Parameters
    /// - `positions`: the position of every vertex of the cage, by dense index; the start of the solve.
    /// - `unknowns`: the dense indices of the vertices that are placed, each once.
    /// - `targets`: where the limit point of each unknown vertex is to lie, in the order of `unknowns`.
    /// - `faces`: the faces whose sides are kept; a face with no corner among the unknowns is not constrained.
    ///
    /// # Returns
    /// The positions of every vertex and the largest number of rounds of the unconstrained solve; the rounds of the
    /// constrained program are not counted.
    ///
    /// # Preconditions
    /// As for [`Layout::solve_limit_points`]; the faces satisfy the invariant of [`FacingFace`].
    ///
    /// # Errors
    /// [`CageError::Unreachable`] as for [`Layout::solve_limit_points`], for targets that cannot be reached even where the
    /// faces are not constrained; with the first vertex of the first face that still turns over, if the program does not
    /// settle at positions that keep every face.
    ///
    /// # Cost
    /// One unconstrained solve and one evaluation of every face. Only where a face turns over, a convex program with three
    /// constraints per corner of every face: a few rounds of multipliers of a few Newton steps, each a conjugate-gradient
    /// solve over the unknowns (see [`ConstrainedLeastSquares`]).
    pub(crate) fn solve_limit_points_facing(
        &self,
        positions: &[Vec3],
        unknowns: &[VertexIndex],
        targets: &[Vec3],
        faces: &[FacingFace],
    ) -> Result<LimitSolution, CageError> {
        let unconstrained = self.solve_limit_points(positions, unknowns, targets)?;
        let mut column = vec![usize::MAX; positions.len()];
        for (k, vertex) in unknowns.iter().enumerate() {
            column[vertex.at()] = k;
        }
        let kept: Vec<(&FacingFace, Facing)> = faces
            .iter()
            .filter(|face| face.corners.iter().any(|v| column[v.at()] != usize::MAX))
            .filter_map(|face| Facing::new(face, &column, positions).map(|facing| (face, facing)))
            .collect();
        let turned = |at: &[Vec3]| {
            kept.iter().position(|(face, facing)| {
                let polygon: Vec<Vec3> = face.corners.iter().map(|v| at[v.at()]).collect();
                !facing.keeps_side(&polygon)
            })
        };
        if turned(&unconstrained.positions).is_none() {
            return Ok(unconstrained);
        }
        let facings: Vec<&Facing> = kept.iter().map(|(_, facing)| facing).collect();
        let solved = self.solve_within_cones(positions, unknowns, targets, &unconstrained.positions, &facings)?;
        if let Some(face) = turned(&solved) {
            return Err(CageError::Unreachable(
                self.cage.vertex_ids[kept[face].0.corners[0].at()],
            ));
        }
        Ok(LimitSolution {
            positions: solved,
            rounds: unconstrained.rounds,
        })
    }

    /// The positions of the unknown vertices that minimize the squared misses of their limit points under the constraints
    /// of `facings`, from `start`: the convex program of the module.
    ///
    /// # Parameters
    /// - `positions`: the position of every vertex of the cage, by dense index.
    /// - `unknowns`: the dense indices of the vertices that are placed, each once.
    /// - `targets`: where the limit point of each unknown vertex is to lie, in the order of `unknowns`.
    /// - `start`: the positions the iteration starts at, one per vertex of the cage.
    /// - `facings`: the faces whose constraints hold.
    ///
    /// # Returns
    /// The positions of every vertex.
    ///
    /// # Errors
    /// [`CageError::Unreachable`] with the first unknown vertex if the program does not settle within its rounds.
    fn solve_within_cones(
        &self,
        positions: &[Vec3],
        unknowns: &[VertexIndex],
        targets: &[Vec3],
        start: &[Vec3],
        facings: &[&Facing],
    ) -> Result<Vec<Vec3>, CageError> {
        let n = unknowns.len();
        let (matrix, fixed) = Restricted::new(self, unknowns, positions);
        let b: Vec<f64> = (0..3)
            .flat_map(|axis| (0..n).map(move |k| (axis, k)))
            .map(|(axis, k)| coordinate(targets[k], axis) - coordinate(fixed[k], axis))
            .collect();
        let diagonal: Vec<f64> = matrix.normal_diagonal().repeat(3);
        let constraints: Vec<LinearInequality> = facings.iter().flat_map(|facing| facing.inequalities(n)).collect();
        let start: Vec<f64> = (0..3)
            .flat_map(|axis| unknowns.iter().map(move |v| (axis, v)))
            .map(|(axis, v)| coordinate(start[v.at()], axis))
            .collect();
        let solution = ConstrainedLeastSquares::solve(
            |v: &[f64], out: &mut [f64]| matrix.apply_axes(v, out),
            |v: &[f64], out: &mut [f64]| matrix.apply_transposed_axes(v, out),
            &diagonal,
            &b,
            &constraints,
            &start,
            ConstrainedAccuracy {
                slack: LINEAR_RESOLUTION,
                relative_tolerance: PROGRAM_RESIDUAL_FRACTION,
            },
        );
        let mut solved = positions.to_vec();
        for (k, vertex) in unknowns.iter().enumerate() {
            solved[vertex.at()] = Vec3::new(solution.x[k], solution.x[n + k], solution.x[2 * n + k]);
        }
        if !solution.settled {
            return Err(CageError::Unreachable(self.cage.vertex_ids[unknowns[0].at()]));
        }
        Ok(solved)
    }
}

#[cfg(test)]
#[path = "limit_solve_facing_tests.rs"]
mod tests;
