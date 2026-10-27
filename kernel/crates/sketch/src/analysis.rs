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

use pm_naming::Name;
use pm_numerics::{Matrix, SKETCH_RESOLUTION, Vector, max_abs};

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

/// The analysis of `sketch` from the Jacobian of its system at the solution.
///
/// # Cost
/// O(m · n · min(m, n)) for the QR decomposition and O(n² · rank) for the null space.
pub(crate) fn analyze(sketch: &Sketch, system: &System, jacobian: &Matrix) -> SketchAnalysis {
    let n = system.unknowns();
    let free = free_unknowns(jacobian, n);
    let degrees_of_freedom = free.directions;
    let determined_column = |c: usize| !free.moves[c];
    let mut determined = Vec::new();
    for (id, column) in system.point_columns() {
        if determined_column(column) && determined_column(column + 1) {
            determined.push(sketch.point(id).name.clone());
        }
    }
    for (id, entity) in sketch.entities() {
        let points = entity
            .geometry
            .points()
            .into_iter()
            .all(|p| determined_column(system.point_column(p)) && determined_column(system.point_column(p) + 1));
        let radius = match &entity.geometry {
            EntityGeometry::Circle(_) => system.radius_column(id).is_none_or(determined_column),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_) => true,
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

/// The null space of the Jacobian: an unknown moves if a basis direction moves it by more than [`ANALYSIS_RATIO`]
/// times the largest motion of that direction.
fn free_unknowns(jacobian: &Matrix, n: usize) -> Freedom {
    if jacobian.rows() == 0 {
        return Freedom {
            directions: n,
            moves: vec![true; n],
        };
    }
    let qr = jacobian.qr();
    let threshold = ANALYSIS_RATIO * qr.largest_pivot();
    // One basis direction of the null space per row.
    let directions = qr.null_space(threshold).transposed();
    let mut moves = vec![false; n];
    for j in 0..directions.rows() {
        let direction = directions.row(j);
        let scale = max_abs(direction);
        for (m, motion) in moves.iter_mut().zip(direction) {
            if motion.abs() > ANALYSIS_RATIO * scale {
                *m = true;
            }
        }
    }
    Freedom {
        directions: directions.rows(),
        moves,
    }
}

/// The constraints that contradict the others at a failed solve: the owners of the rows that depend on earlier rows
/// and whose residual is above the sketch resolution. Sorted by name, without duplicates.
///
/// # Cost
/// O(m · n · min(m, n)).
pub(crate) fn conflicts(sketch: &Sketch, system: &System, residuals: &Vector, jacobian: &Matrix) -> Vec<Name> {
    if jacobian.rows() == 0 {
        return Vec::new();
    }
    let threshold = ANALYSIS_RATIO * jacobian.qr().largest_pivot();
    let mut names: Vec<Name> = jacobian
        .dependent_rows(threshold)
        .into_iter()
        .filter(|&row| residuals[row].abs() > SKETCH_RESOLUTION)
        .filter_map(|row| system.owner(row))
        .map(|c| sketch.constraint(c).name.clone())
        .collect();
    names.sort();
    names.dedup();
    names
}

/// The constraint with the largest residual, the first on equal residuals; empty if no row belongs to a constraint.
pub(crate) fn worst(sketch: &Sketch, system: &System, residuals: &Vector) -> Option<Name> {
    let mut best: Option<(f64, usize)> = None;
    for row in 0..system.rows() {
        if system.owner(row).is_none() {
            continue;
        }
        let r = residuals[row].abs();
        if best.is_none_or(|(b, _)| r > b) {
            best = Some((r, row));
        }
    }
    best.and_then(|(_, row)| system.owner(row))
        .map(|c| sketch.constraint(c).name.clone())
}
