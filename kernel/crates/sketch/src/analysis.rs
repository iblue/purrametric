//! The analysis of a solved sketch: degrees of freedom, which points and entities are determined, and which
//! constraints contradict the others.
//!
//! The Jacobian at the solution is analysed by the analysis every system of constraints shares ([`Matrix::freedom`],
//! [`Matrix::redundant_rows`]): the rank gives the degrees of freedom (unknowns minus rank), the null space which
//! unknowns can still move, and the dependent rows the redundant constraints. A redundant constraint whose residual
//! does not vanish contradicts the others. Entities couple only through shared points and constraints, so a sketch of
//! many separate profiles, holes or teeth falls apart into many small blocks, which that analysis decomposes one by
//! one.
//!
//! The analysis runs after every structural change, not after dragging: rank, null space and redundancy depend on the
//! structure, not on the values, and the dense QR costs O(m·n²), seconds at 2,000 unknowns.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};

use pm_naming::Name;
use pm_numerics::{CONSTRAINT_RESOLUTION, Comparison, Freedom, Matrix, Vector, classify, compare_exact};

use crate::entity::EntityGeometry;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::system::System;

/// The result of the last analysis of a sketch.
///
/// Invariant: `determined` and `held_radii` are sorted by name order without duplicates. Established by the analysis.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SketchAnalysis {
    /// Unknowns minus the rank of the Jacobian: how many independent ways the sketch can still move.
    pub degrees_of_freedom: usize,
    /// The points and entities whose unknowns are all determined, e.g. for their colour in the application.
    pub determined: Vec<Name>,
    /// The circles and the arcs whose radius the constraints determine, wherever their points can still move.
    pub held_radii: Vec<Name>,
}

impl SketchAnalysis {
    /// Replaces the names of objects that are called something else now.
    ///
    /// # Parameters
    /// - `renamed`: the new name of every such object by its old one.
    ///
    /// # Cost
    /// A lookup per determined object, and sorting them.
    pub(crate) fn rename(&mut self, renamed: &BTreeMap<Name, Name>) {
        for names in [&mut self.determined, &mut self.held_radii] {
            for name in names.iter_mut() {
                if let Some(new) = renamed.get(name) {
                    *name = new.clone();
                }
            }
            names.sort();
        }
    }

    /// True if the point or entity is determined.
    ///
    /// # Cost
    /// O(log n) comparisons of names.
    pub fn is_determined(&self, name: &Name) -> bool {
        self.determined.binary_search(name).is_ok()
    }

    /// True if the constraints determine the radius of the circle or the arc of this name.
    ///
    /// # Cost
    /// O(log n) comparisons of names.
    pub fn is_radius_held(&self, name: &Name) -> bool {
        self.held_radii.binary_search(name).is_ok()
    }
}

/// The analysis of `sketch` at its stored state, without a solve: from the Jacobian of its system at the stored
/// coordinates and radii, which need not meet the constraints.
///
/// # Cost
/// One evaluation of the system and [`Matrix::freedom`].
pub(crate) fn analyze_stored(sketch: &Sketch) -> SketchAnalysis {
    let system = System::new(sketch);
    let (_, jacobian) = system.evaluate(&system.start());
    analyze(sketch, &system, &jacobian)
}

/// The analysis of `sketch` from the Jacobian of its system at the solution.
///
/// # Cost
/// See [`Matrix::freedom`].
pub(crate) fn analyze(sketch: &Sketch, system: &System, jacobian: &Matrix) -> SketchAnalysis {
    assert_eq!(
        jacobian.columns(),
        system.unknowns(),
        "the Jacobian has one column per unknown"
    );
    let free = jacobian.freedom();
    let degrees_of_freedom = free.directions();
    let determined_column = |c: usize| !free.moves(c);
    let mut fixed: BTreeSet<SketchPointId> = system
        .point_columns()
        .filter(|&(_, c)| (c..c + system.dimension()).all(determined_column))
        .map(|(id, _)| id)
        .collect();
    // A point of an instance without unknowns stays where no free direction of the seed and the step moves it.
    fixed.extend(
        system
            .followers()
            .filter(|&p| !follower_moves(sketch, system, &free, p)),
    );
    let mut determined: Vec<Name> = fixed.iter().map(|&id| sketch.point(id).name.clone()).collect();
    for (id, entity) in sketch.entities() {
        let points = entity.geometry.points().into_iter().all(|p| fixed.contains(&p));
        let radius = match &entity.geometry {
            EntityGeometry::Circle(_) => system.radius_column(id).is_none_or(determined_column),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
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
    let mut held_radii: Vec<Name> = sketch
        .entities()
        .filter(|&(id, _)| radius_stays(sketch, system, &free, id))
        .map(|(_, entity)| entity.name.clone())
        .collect();
    held_radii.sort();
    SketchAnalysis {
        degrees_of_freedom,
        determined,
        held_radii,
    }
}

/// Whether `entity` is a circle or an arc whose radius no free direction of the solved system changes: of a circle its
/// unknown, of an arc the distance of its start from its centre. Not told, and so false, for an arc of an instance,
/// whose points follow its original without unknowns.
///
/// # Cost
/// O(free directions of the blocks these unknowns are in).
fn radius_stays(sketch: &Sketch, system: &System, free: &Freedom, entity: EntityId) -> bool {
    match &sketch.entity(entity).geometry {
        EntityGeometry::Circle(_) => system.radius_column(entity).is_some_and(|c| !free.moves(c)),
        EntityGeometry::Arc(arc) => {
            if ![arc.start, arc.center].into_iter().all(|p| system.has_unknowns(p)) {
                return false;
            }
            let at = |p: SketchPointId| sketch.point(p).position;
            let Some(outwards) = (at(arc.start) - at(arc.center)).normalized() else {
                return false;
            };
            let (start, center) = (system.point_column(arc.start), system.point_column(arc.center));
            let derivatives: Vec<(usize, f64)> = (0..system.dimension())
                .flat_map(|k| [(start + k, outwards[k]), (center + k, -outwards[k])])
                .collect();
            !free.changes(&derivatives)
        }
        EntityGeometry::Point(_)
        | EntityGeometry::Line(_)
        | EntityGeometry::Ellipse(_)
        | EntityGeometry::EllipticalArc(_)
        | EntityGeometry::Conic(_)
        | EntityGeometry::InterpolatingSpline(_)
        | EntityGeometry::ControlPointSpline(_)
        | EntityGeometry::Text(_)
        | EntityGeometry::FixedCurve(_)
        | EntityGeometry::FixedPlane(_) => false,
    }
}

/// Whether a free direction of the solved system moves the point `point` of an instance, which has no unknown: whether
/// it changes one of its coordinates, by their derivatives by the unknowns of its original and of the step
/// ([`crate::pattern::InstanceMotion::moved`]).
///
/// # Cost
/// O(free directions of the blocks these unknowns are in).
fn follower_moves(sketch: &Sketch, system: &System, free: &Freedom, point: SketchPointId) -> bool {
    let motion = sketch
        .motion_of_instance(point, sketch)
        .expect("a follower is a point of an instance");
    let of = sketch
        .point(point)
        .instance
        .expect("a follower is a point of an instance")
        .of;
    let at = |p: SketchPointId| sketch.point(p).position;
    let moved = motion.moved(at(of), at);
    let coordinates = 0..system.dimension();
    coordinates.clone().any(|row| {
        let derivatives: Vec<(usize, f64)> = std::iter::once((of, moved.by_original))
            .chain(moved.by_points())
            .flat_map(|(p, derivative)| {
                let (column, by) = (system.point_column(p), derivative.row(row));
                coordinates.clone().map(move |k| (column + k, by[k]))
            })
            .collect();
        free.changes(&derivatives)
    })
}

/// The constraints that contradict the others at a failed solve: the owners of the rows that depend on earlier rows
/// and whose residual is above the constraint resolution. Sorted by name, without duplicates.
///
/// # Cost
/// O(m · n) for the blocks, and per block O(mᵦ · nᵦ · min(mᵦ, nᵦ)).
pub(crate) fn conflicts(sketch: &Sketch, system: &System, residuals: &Vector, jacobian: &Matrix) -> Vec<Name> {
    let mut names: Vec<Name> = jacobian
        .redundant_rows()
        .into_iter()
        // A residual within the constraint resolution is met: a solved sketch satisfies its constraints that closely.
        .filter(|&row| match classify(residuals[row], CONSTRAINT_RESOLUTION) {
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
    use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
    use crate::solve::{Diagnosis, solve};
    use crate::test_support::{
        arc, build, circle_edits, constrain, created, dimension, dimensioned_rectangle, empty, fix, line, point,
    };

    use pm_numerics::{ANALYSIS_RATIO, Vec3, max_abs};

    /// The degrees of freedom and the unknowns that move, from one dense decomposition of the whole Jacobian: the
    /// general case.
    fn dense_freedom(jacobian: &Matrix) -> (usize, Vec<bool>) {
        let directions = jacobian.qr().null_space(ANALYSIS_RATIO).transposed();
        let mut moves = vec![false; jacobian.columns()];
        for j in 0..directions.rows() {
            let direction = directions.row(j);
            let scale = max_abs(direction);
            for (m, motion) in moves.iter_mut().zip(direction) {
                *m |= motion.abs() > ANALYSIS_RATIO * scale;
            }
        }
        (directions.rows(), moves)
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
        let solved = solve(&s, (&s).into(), &[], Diagnosis::Conflicts).expect("solves");
        let jacobian = &solved.jacobian;
        assert!(jacobian.blocks().len() > 2, "the sketch falls apart into blocks");
        let blocks = jacobian.freedom();
        let moves: Vec<bool> = (0..jacobian.columns()).map(|c| blocks.moves(c)).collect();
        let (directions, whole) = dense_freedom(jacobian);
        assert_eq!(blocks.directions(), directions);
        assert_eq!(moves, whole);
        assert!(moves.contains(&true) && moves.contains(&false));
        let dense = jacobian.dependent_rows(ANALYSIS_RATIO);
        assert_eq!(jacobian.redundant_rows(), dense);
        assert_eq!(dense.len(), 1, "the redundant dimension");
    }

    /// A point on the line y = 0 at the distance `length` from a fixed point that far above the line, drawn `off`
    /// beside the only place there is.
    fn touching(length: f64, off: f64) -> (Sketch, SketchPointId) {
        let mut s = empty();
        let (left, right) = (point(&mut s, -length, 0.0), point(&mut s, length, 0.0));
        let above = point(&mut s, 0.0, length);
        for p in [left, right, above] {
            fix(&mut s, p);
        }
        let curve = line(&mut s, left, right);
        let on = point(&mut s, off, 0.0);
        constrain(
            &mut s,
            Constraint::Geometric(GeometricConstraint::PointOnCurve { point: on, curve }),
        );
        constrain(
            &mut s,
            Constraint::Value(ValueConstraint::PointPointDistance {
                a: on,
                b: above,
                value: length,
            }),
        );
        let solved = solve(&s, (&s).into(), &[], Diagnosis::Conflicts).expect("solves");
        (solved.analyzed(), on)
    }

    #[test]
    fn a_point_a_touch_holds_has_no_freedom_as_a_drag_shows() {
        for length in [1.0, 40.0, 1000.0, 4000.0] {
            let (s, on) = touching(length, length / 10.0);
            assert_eq!(s.analysis().degrees_of_freedom, 0, "{length}");
            assert!(s.analysis().is_determined(&s.point(on).name), "{length}");
            // The touch leaves the place open by √(2 · length · resolution).
            let open = pm_numerics::sqrt(2.0 * length * CONSTRAINT_RESOLUTION);
            let to = Vec3::new(length / 10.0, 0.0, 0.0);
            let dragged = s.drag(&s.point(on).name, to).expect("a drag");
            assert!(dragged.point(on).position.x.abs() <= open, "{length}");
        }
        // Met to the last digit the two conditions are the same, and the direction along the line counts.
        assert_eq!(touching(40.0, 0.0).0.analysis().degrees_of_freedom, 1);
    }
}
