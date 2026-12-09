//! The analysis of a solved sketch: degrees of freedom, which points and entities are determined, and which
//! constraints contradict the others.
//!
//! The Jacobian at the solution is decomposed by QR with column pivoting: the rank gives the degrees of freedom
//! (unknowns minus rank), the null space which unknowns can still move, and the dependent rows (Householder in the
//! order of the rows) the redundant constraints. A redundant constraint whose residual does not vanish contradicts
//! the others.
//!
//! The analysis runs after every structural change, not after dragging: rank, null space and redundancy depend on the
//! structure, not on the values, and the dense QR costs O(m·n²), seconds at 2,000 unknowns.
//!
//! The Jacobian is decomposed block by block ([`Matrix::blocks`]): entities couple only through shared points and
//! constraints, so a sketch of many separate profiles, holes or teeth falls apart into many small blocks, and a block
//! with a few dozen unknowns costs microseconds where the whole matrix costs seconds. Rank, null space and
//! dependent rows are those of the whole matrix: it is block diagonal after permuting rows and columns. The
//! threshold of the rank stays relative to the largest pivot of the whole matrix ([`Matrix::largest_column_norm`]),
//! so that a block counts the same pivots as zero as the whole decomposition.

use pm_naming::Name;
use std::cmp::Ordering;

use pm_numerics::{Comparison, Matrix, SKETCH_RESOLUTION, Vector, classify, compare_exact, max_abs};

use crate::ANALYSIS_RATIO;
use crate::entity::EntityGeometry;
use crate::sketch::Sketch;
use crate::system::System;

/// The result of the last analysis of a sketch.
///
/// Invariant: `determined` is sorted by name order without duplicates. Established by the analysis.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SketchAnalysis {
    /// Unknowns minus the rank of the Jacobian: how many independent ways the sketch can still move.
    pub degrees_of_freedom: usize,
    /// The points and entities whose unknowns are all determined, e.g. for their colour in the application.
    pub determined: Vec<Name>,
}

impl SketchAnalysis {
    /// True if the point or entity is determined.
    ///
    /// # Cost
    /// O(log n) comparisons of names.
    pub fn is_determined(&self, name: &Name) -> bool {
        self.determined.binary_search(name).is_ok()
    }
}

/// The analysis of `sketch` at its stored state, without a solve: from the Jacobian of its system at the stored
/// coordinates and radii, which need not meet the constraints.
///
/// # Cost
/// One evaluation of the system and [`free_unknowns`].
pub(crate) fn analyze_stored(sketch: &Sketch) -> SketchAnalysis {
    let system = System::new(sketch, sketch);
    let (_, jacobian) = system.evaluate(&system.start());
    analyze(sketch, &system, &jacobian)
}

/// The analysis of `sketch` from the Jacobian of its system at the solution.
///
/// # Cost
/// See [`free_unknowns`].
pub(crate) fn analyze(sketch: &Sketch, system: &System, jacobian: &Matrix) -> SketchAnalysis {
    let n = system.unknowns();
    let free = free_unknowns(jacobian, n);
    let degrees_of_freedom = free.directions;
    let determined_column = |c: usize| !free.moves[c];
    let determined_point = |c: usize| (c..c + system.dimension()).all(determined_column);
    let mut determined = Vec::new();
    for (id, column) in system.point_columns() {
        if determined_point(column) {
            determined.push(sketch.point(id).name.clone());
        }
    }
    for (id, entity) in sketch.entities() {
        let points = entity
            .geometry
            .points()
            .into_iter()
            .all(|p| determined_point(system.point_column(p)));
        let radius = match &entity.geometry {
            EntityGeometry::Circle(_) => system.radius_column(id).is_none_or(determined_column),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => true,
        };
        if points && radius {
            determined.push(entity.name.clone());
        }
    }
    determined.sort();
    SketchAnalysis {
        degrees_of_freedom,
        determined,
    }
}

/// The directions in which the unknowns can move: their number, and per unknown whether some direction moves it.
struct Freedom {
    directions: usize,
    moves: Vec<bool>,
}

/// The null space of the Jacobian, block by block: an unknown moves if a basis direction of its block moves it by
/// more than [`ANALYSIS_RATIO`] times the largest motion of that direction. An unknown that no equation touches is a
/// block of its own and moves.
///
/// # Cost
/// O(m · n) for the blocks, and per block O(mᵦ · nᵦ · min(mᵦ, nᵦ)) for its QR decomposition and O(nᵦ² · rᵦ) for its
/// null space.
fn free_unknowns(jacobian: &Matrix, n: usize) -> Freedom {
    assert_eq!(jacobian.columns(), n, "the Jacobian has one column per unknown");
    let threshold = ANALYSIS_RATIO * jacobian.largest_column_norm();
    let mut moves = vec![false; n];
    let mut directions = 0;
    for block in jacobian.blocks() {
        // One basis direction of the null space of the block per row.
        let basis = jacobian
            .submatrix(&block.rows, &block.columns)
            .qr()
            .null_space(threshold)
            .transposed();
        for j in 0..basis.rows() {
            let direction = basis.row(j);
            let scale = max_abs(direction);
            for (&column, motion) in block.columns.iter().zip(direction) {
                // A component within the analysis ratio of the largest one counts as zero: the unknown does not move
                // along this direction.
                match classify(*motion, ANALYSIS_RATIO * scale) {
                    Comparison::Less | Comparison::Greater => moves[column] = true,
                    Comparison::Within => {}
                }
            }
        }
        directions += basis.rows();
    }
    Freedom { directions, moves }
}

/// The constraints that contradict the others at a failed solve: the owners of the rows that depend on earlier rows
/// and whose residual is above the sketch resolution. Sorted by name, without duplicates.
///
/// # Cost
/// O(m · n) for the blocks, and per block O(mᵦ · nᵦ · min(mᵦ, nᵦ)).
pub(crate) fn conflicts(sketch: &Sketch, system: &System, residuals: &Vector, jacobian: &Matrix) -> Vec<Name> {
    let mut names: Vec<Name> = dependent_rows(jacobian)
        .into_iter()
        // A residual within the sketch resolution is met: a solved sketch satisfies its constraints that closely.
        .filter(|&row| match classify(residuals[row], SKETCH_RESOLUTION) {
            Comparison::Less | Comparison::Greater => true,
            Comparison::Within => false,
        })
        .filter_map(|row| system.owner(row))
        .map(|c| sketch.constraint(c).name.clone())
        .collect();
    names.sort();
    names.dedup();
    names
}

/// The rows of the Jacobian that depend on earlier rows ([`Matrix::dependent_rows`]), block by block, ascending.
///
/// # Cost
/// See [`conflicts`].
fn dependent_rows(jacobian: &Matrix) -> Vec<usize> {
    let threshold = ANALYSIS_RATIO * jacobian.largest_column_norm();
    let mut rows: Vec<usize> = jacobian
        .blocks()
        .into_iter()
        .flat_map(|block| {
            let dependent = jacobian
                .submatrix(&block.rows, &block.columns)
                .dependent_rows(threshold);
            dependent.into_iter().map(move |row| block.rows[row])
        })
        .collect();
    rows.sort_unstable();
    rows
}

/// The constraint with the largest residual, the first on equal residuals; empty if no row belongs to a constraint.
pub(crate) fn worst(sketch: &Sketch, system: &System, residuals: &Vector) -> Option<Name> {
    let mut best: Option<(f64, usize)> = None;
    for row in 0..system.rows() {
        if system.owner(row).is_none() {
            continue;
        }
        let r = residuals[row].abs();
        if best.is_none_or(|(b, _)| {
            compare_exact(
                r,
                b,
                "the largest of the residuals of one evaluation, which names a constraint: a tie keeps the first",
            ) == Ordering::Greater
        }) {
            best = Some((r, row));
        }
    }
    best.and_then(|(_, row)| system.owner(row))
        .map(|c| sketch.constraint(c).name.clone())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraint::ValueConstraint;
    use crate::solve::{Diagnosis, solve};
    use crate::test_support::{arc, build, circle_edits, created, dimension, dimensioned_rectangle, point};

    /// The freedom from one dense decomposition of the whole Jacobian: the general case.
    fn dense_freedom(jacobian: &Matrix) -> Freedom {
        let qr = jacobian.qr();
        let directions = qr.null_space(ANALYSIS_RATIO * qr.largest_pivot()).transposed();
        let mut moves = vec![false; jacobian.columns()];
        for j in 0..directions.rows() {
            let direction = directions.row(j);
            let scale = max_abs(direction);
            for (m, motion) in moves.iter_mut().zip(direction) {
                *m |= motion.abs() > ANALYSIS_RATIO * scale;
            }
        }
        Freedom {
            directions: directions.rows(),
            moves,
        }
    }

    #[test]
    fn the_blocks_give_the_freedom_and_the_dependent_rows_of_the_whole_jacobian() {
        // A dimensioned rectangle with a redundant dimension of its width, a circle and an arc of their own.
        let mut edits = dimensioned_rectangle();
        edits.push(dimension(ValueConstraint::PointPointDistance {
            a: created(0, 0),
            b: created(1, 0),
            value: 20.0,
        }));
        let first = edits.len();
        edits.extend(circle_edits(first, 40.0, 0.0, 3.0));
        let (mut s, _) = build(&edits);
        let (center, start, mid, end) = (
            point(&mut s, 0.0, 30.0),
            point(&mut s, 5.0, 30.0),
            point(&mut s, 0.0, 35.0),
            point(&mut s, -5.0, 30.0),
        );
        arc(&mut s, center, start, mid, end);
        let solved = solve(&s, &s, &[], Diagnosis::Conflicts).expect("solves");
        let jacobian = &solved.jacobian;
        assert!(jacobian.blocks().len() > 2, "the sketch falls apart into blocks");
        let (blocks, whole) = (free_unknowns(jacobian, jacobian.columns()), dense_freedom(jacobian));
        assert_eq!(blocks.directions, whole.directions);
        assert_eq!(blocks.moves, whole.moves);
        assert!(blocks.moves.contains(&true) && blocks.moves.contains(&false));
        let dense = jacobian.dependent_rows(ANALYSIS_RATIO * jacobian.qr().largest_pivot());
        assert_eq!(dependent_rows(jacobian), dense);
        assert_eq!(dense.len(), 1, "the redundant dimension");
    }
}
