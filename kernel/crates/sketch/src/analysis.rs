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
use pm_numerics::{
    CONSTRAINT_RESOLUTION, Comparison, Freedom, LINEAR_RESOLUTION, Matrix, Vector, classify, compare_exact,
    compare_with_tolerance, total_order_key,
};

use crate::curve::EntityCurve;
use crate::entity::EntityGeometry;
use crate::id::{EntityId, SketchPointId};
use crate::pattern::{InstanceOf, PlacedPaths};
use crate::sketch::{Sketch, SketchSpace};
use crate::system::System;

/// The result of the last analysis of a sketch.
///
/// Invariant: `determined`, `held_radii`, `held_fullnesses`, `held` and both lists of `level` are sorted by name order
/// without duplicates, and a point comes once in each list of `level`. Established by the analysis.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SketchAnalysis {
    /// Unknowns minus the rank of the Jacobian: how many independent ways the sketch can still move.
    pub degrees_of_freedom: usize,
    /// The points and entities whose unknowns are all determined, e.g. for their colour in the application.
    pub determined: Vec<Name>,
    /// The circles and the arcs whose radius the constraints determine, wherever their points can still move.
    pub held_radii: Vec<Name>,
    /// The conics whose fullness the constraints determine, wherever their points can still move.
    pub held_fullnesses: Vec<Name>,
    /// Points with a curve each that the constraints hold them on ([`SketchAnalysis::held_on`]).
    held: Vec<(Name, Name)>,
    /// For x and for y the points that keep the same one as others, each with the first of them
    /// ([`SketchAnalysis::level_with`]).
    level: [Vec<(Name, Name)>; 2],
}

impl SketchAnalysis {
    /// Replaces the names of objects that are called something else now.
    ///
    /// # Parameters
    /// - `renamed`: the new name of every such object by its old one.
    ///
    /// # Cost
    /// A lookup per object named, and sorting them.
    pub(crate) fn rename(&mut self, renamed: &BTreeMap<Name, Name>) {
        let pairs = self.held.iter_mut().chain(self.level.iter_mut().flatten());
        let paired = pairs.flat_map(|(a, b)| [a, b]);
        let sizes = self.held_radii.iter_mut().chain(&mut self.held_fullnesses);
        for name in self.determined.iter_mut().chain(sizes).chain(paired) {
            if let Some(new) = renamed.get(name) {
                *name = new.clone();
            }
        }
        self.determined.sort();
        self.held_radii.sort();
        self.held_fullnesses.sort();
        self.held.sort();
        self.level.iter_mut().for_each(|points| points.sort());
    }

    /// The curves the constraints hold the point on, but for those that are built on it, in name order: those a
    /// constraint names with it, and of a point that can still move the lines, arcs and circles it stays on wherever it
    /// goes because they go with it, e.g. the line that is tangent to a spline at its end for the handle there. A line
    /// counts beyond its ends, an arc as its whole circle. A relation of the point with one of them says nothing new,
    /// and it lies under the pointer that drags the point wherever that goes.
    ///
    /// Not named is a curve no equation links with the point, although the point cannot leave it either, e.g. the fixed
    /// line it slides along because both are horizontal at the same height.
    ///
    /// # Cost
    /// O(log n) comparisons of names for the first.
    pub fn held_on(&self, point: &Name) -> impl Iterator<Item = &Name> {
        let first = self.held.partition_point(|(p, _)| p < point);
        self.held[first..]
            .iter()
            .take_while(move |(p, _)| p == point)
            .map(|(_, curve)| curve)
    }

    /// The point that stands for all that have the same coordinate `axis` as `point` wherever the sketch goes, itself
    /// among them: two points keep the same one where this is the same for both. None if no other point keeps that of
    /// `point`, for a point of an instance without unknowns, and in a sketch in space, where nothing asks for it. Not
    /// told of two points no equation links, although they cannot leave the height they share, e.g. two corners of the
    /// model: nothing in the sketch puts them there.
    ///
    /// A relation that puts two such points level says nothing new, and where one of them is dragged, the line through
    /// the other along the other axis lies under the pointer.
    ///
    /// # Preconditions
    /// `axis` is 0 for x or 1 for y.
    ///
    /// # Cost
    /// O(log n) comparisons of names.
    pub fn level_with(&self, point: &Name, axis: usize) -> Option<&Name> {
        let level = &self.level[axis];
        let at = level.binary_search_by(|(p, _)| p.cmp(point)).ok()?;
        Some(&level[at].1)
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

    /// True if the constraints determine the fullness of the conic of this name: a dimension of it, or anything that
    /// comes to the same, e.g. one of the conic it is the mirror image of. Of a conic of a pattern the first one it
    /// repeats is asked for.
    ///
    /// # Cost
    /// O(log n) comparisons of names.
    pub fn is_fullness_held(&self, name: &Name) -> bool {
        self.held_fullnesses.binary_search(name).is_ok()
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
    let mut placed = PlacedPaths::default();
    fixed.extend(
        system
            .followers()
            .filter(|&p| sketch.point(p).instance.is_some())
            .filter(|&p| !follower_moves(sketch, system, &free, &mut placed, p)),
    );
    // One of an offset stays where the points of its sources do, those of offsets it is taken from before it.
    let of_offsets = system.followers().filter(|&p| sketch.point(p).follows);
    let mut left: Vec<(SketchPointId, Vec<SketchPointId>)> = of_offsets
        .filter_map(|p| Some((p, sketch.place_in_offset(p, sketch)?.points(sketch))))
        .collect();
    loop {
        let (stays, moves): (Vec<_>, Vec<_>) = left
            .into_iter()
            .partition(|(_, points)| points.iter().all(|of| fixed.contains(of)));
        if stays.is_empty() {
            break;
        }
        fixed.extend(stays.into_iter().map(|(p, _)| p));
        left = moves;
    }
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
    let named = |stays: &dyn Fn(EntityId) -> bool| {
        let staying = sketch.entities().filter(|&(id, _)| stays(id));
        let mut names: Vec<Name> = staying.map(|(_, entity)| entity.name.clone()).collect();
        names.sort();
        names
    };
    SketchAnalysis {
        degrees_of_freedom,
        determined,
        held_radii: named(&|id| radius_stays(sketch, system, &free, id)),
        held_fullnesses: named(&|id| fullness_stays(sketch, system, &free, id)),
        held: held(sketch, system, &free, &fixed),
        level: [0, 1].map(|axis| level(sketch, system, &free, axis)),
    }
}

/// The pairs of [`SketchAnalysis::level_with`] for the coordinate `axis`, sorted by name.
///
/// Of the points whose coordinate lies in the same block of unknowns, in the order of the coordinate, a point joins the
/// points whose first has the same one within the linear resolution, if no free direction changes the difference of the
/// two.
///
/// # Preconditions
/// `axis` is 0 or 1.
///
/// # Cost
/// O(n · log n) for n points, and per pair of points with the same coordinate in one block O(its free directions).
fn level(sketch: &Sketch, system: &System, free: &Freedom, axis: usize) -> Vec<(Name, Name)> {
    match sketch.space() {
        SketchSpace::Planar => {}
        SketchSpace::Spatial => return Vec::new(),
    }
    let mut blocks: BTreeMap<usize, Vec<(f64, usize, SketchPointId)>> = BTreeMap::new();
    for (point, first_column) in system.point_columns() {
        let column = first_column + axis;
        let at = sketch.point(point).position[axis];
        blocks
            .entry(free.block_of(column))
            .or_default()
            .push((at, column, point));
    }
    let mut named = Vec::new();
    for mut points in blocks.into_values() {
        points.sort_by_key(|&(at, _, point)| (total_order_key(at), point));
        // The points that keep the same coordinate, by that of their first ascending.
        let mut lines: Vec<Vec<(f64, usize, SketchPointId)>> = Vec::new();
        for point in points {
            let (at, column, _) = point;
            let line = lines
                .iter_mut()
                .rev()
                .take_while(|line| match compare_with_tolerance(at, line[0].0, LINEAR_RESOLUTION) {
                    Comparison::Within => true,
                    Comparison::Less | Comparison::Greater => false,
                })
                .find(|line| !free.changes(&[(column, 1.0), (line[0].1, -1.0)]));
            match line {
                Some(line) => line.push(point),
                None => lines.push(vec![point]),
            }
        }
        for line in lines.iter().filter(|line| line.len() > 1) {
            let name = |&(_, _, point): &(f64, usize, SketchPointId)| sketch.point(point).name.clone();
            named.extend(line.iter().map(|point| (name(point), name(&line[0]))));
        }
    }
    named.sort();
    named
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

/// Whether `entity` is a conic whose fullness no free direction of the solved system changes. Asked is how far the
/// shoulder leaves the place at the fullness ρ on the way of the length l from the middle of the chord to the apex: it
/// goes along that way by the shoulder itself, by 1 − ρ of the way of the middle and by ρ of that of the apex, so
/// the difference is l times the change of the fullness. Not told, and so false, for a conic of an instance, whose
/// points follow its original without unknowns.
///
/// # Cost
/// O(free directions of the blocks these unknowns are in).
fn fullness_stays(sketch: &Sketch, system: &System, free: &Freedom, entity: EntityId) -> bool {
    let EntityGeometry::Conic(points) = &sketch.entity(entity).geometry else {
        return false;
    };
    if !points.to_array().into_iter().all(|p| system.has_unknowns(p)) {
        return false;
    }
    let conic = points.map(|&p| sketch.point(p).position);
    let Some(along) = (conic.apex - conic.middle()).normalized() else {
        return false;
    };
    let rho = conic.fullness();
    let by_an_end = (rho - 1.0) * 0.5;
    let shares = [
        (points.start, by_an_end),
        (points.end, by_an_end),
        (points.apex, -rho),
        (points.shoulder, 1.0),
    ];
    let derivatives: Vec<(usize, f64)> = shares
        .into_iter()
        .flat_map(|(p, share)| (0..system.dimension()).map(move |k| (system.point_column(p) + k, share * along[k])))
        .collect();
    !free.changes(&derivatives)
}

/// The pairs of [`SketchAnalysis::held_on`]: a point and a curve, sorted by name without duplicates.
///
/// 1. Every pair a constraint names ([`Constraint::held_on_curve`]).
/// 2. A point that can still move with every line, arc and circle that shares a block of unknowns with it, is not built
///    on it, lies under it now, and whose condition to hold it ([`System::derivatives_on_curve`]) no free direction
///    changes. The points of instances without unknowns are left out, and the curves on them.
///
/// # Parameters
/// - `free`: the free directions of the sketch.
/// - `fixed`: the points none of them moves.
///
/// # Cost
/// Per block a distance for each of its points and curves, which are fewer than its unknowns each, so less than its
/// decomposition; per point that lies on a curve O(unknowns).
fn held(sketch: &Sketch, system: &System, free: &Freedom, fixed: &BTreeSet<SketchPointId>) -> Vec<(Name, Name)> {
    let mut held: BTreeSet<(SketchPointId, EntityId)> = sketch
        .constraints()
        .filter_map(|(_, c)| c.constraint.held_on_curve())
        .filter(|&(_, on)| !matches!(sketch.entity(on).geometry, EntityGeometry::Point(_)))
        .collect();
    let blocks_of = |point: SketchPointId| {
        let column = system.point_column(point);
        (column..column + system.dimension()).map(|c| free.block_of(c))
    };
    let mut curves: BTreeMap<usize, BTreeSet<EntityId>> = BTreeMap::new();
    let mut lies: BTreeMap<EntityId, EntityCurve> = BTreeMap::new();
    for (id, entity) in sketch.entities() {
        let points = entity.geometry.points();
        let is_line_or_round = matches!(
            entity.geometry,
            EntityGeometry::Line(_) | EntityGeometry::Arc(_) | EntityGeometry::Circle(_)
        );
        if !is_line_or_round || !points.iter().all(|&p| system.has_unknowns(p)) {
            continue;
        }
        // A curve that is none now, e.g. a line without a length, holds nothing.
        let Ok(Some(curve)) = sketch.entity_curve(id) else {
            continue;
        };
        lies.insert(id, curve);
        let radius = system.radius_column(id).map(|c| free.block_of(c));
        for block in points.into_iter().flat_map(blocks_of).chain(radius) {
            curves.entry(block).or_default().insert(id);
        }
    }
    for (point, _) in system.point_columns() {
        if fixed.contains(&point) {
            continue;
        }
        let place = sketch.point(point).position;
        let near: BTreeSet<EntityId> = blocks_of(point)
            .filter_map(|block| curves.get(&block))
            .flatten()
            .copied()
            .collect();
        for curve in near {
            if !sketch.is_on_curve(point, curve)
                && lies[&curve].carries(place)
                && system
                    .derivatives_on_curve(sketch, point, curve)
                    .iter()
                    .all(|row| !free.changes(row))
            {
                held.insert((point, curve));
            }
        }
    }
    let mut named: Vec<(Name, Name)> = held
        .into_iter()
        .map(|(point, curve)| (sketch.point(point).name.clone(), sketch.entity(curve).name.clone()))
        .collect();
    named.sort();
    named
}

/// Whether a free direction of the solved system moves the point `point` of an instance, which has no unknown: whether
/// it changes one of its coordinates, by their derivatives by the unknowns of its original and of the step
/// ([`crate::pattern::InstanceMotion::moved`]). `placed` keeps the curves the patterns go along from one point to the
/// next.
///
/// # Cost
/// O(free directions of the blocks these unknowns are in).
fn follower_moves(
    sketch: &Sketch,
    system: &System,
    free: &Freedom,
    placed: &mut PlacedPaths,
    point: SketchPointId,
) -> bool {
    let motion = sketch
        .motion_of_instance(point, sketch)
        .expect("a follower is a point of an instance");
    let InstanceOf { pattern, of, steps } = sketch
        .point(point)
        .instance
        .expect("a follower is a point of an instance");
    let at = |p: SketchPointId| sketch.point(p).position;
    let mut by_points = Vec::new();
    let each = |p, derivative| by_points.push((p, derivative));
    let moved = motion.moved((pattern, steps), at(of), at, placed, each);
    by_points.push((of, moved.by_original));
    let coordinates = 0..system.dimension();
    coordinates.clone().any(|row| {
        let derivatives: Vec<(usize, f64)> = by_points
            .iter()
            .flat_map(|&(p, derivative)| {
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
    use crate::entity::InterpolatingSplineEntity;
    use crate::solve::{Diagnosis, solve};
    use crate::test_support::{
        arc, build, circle, circle_edits, constrain, created, dimension, dimensioned_rectangle, empty, entity,
        entity_id, fix, ground, line, point, rectangles, sketch_name,
    };

    use pm_geometry::CubicEnds;
    use pm_numerics::{ANALYSIS_RATIO, LINEAR_RESOLUTION, Vec3, max_abs};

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

    /// A sketch where a line runs into another one, an arc or the handle of a spline at (0, 0) in the direction of x,
    /// with the relation `relation(line, other)`, and the point of the other curve that lies on the line of the first
    /// beyond it: (sketch, the line, that point).
    fn running_on(
        spatial: bool,
        other: impl Fn(&mut Sketch, SketchPointId) -> (EntityId, SketchPointId),
        relation: impl Fn(EntityId, EntityId) -> GeometricConstraint<SketchPointId, EntityId>,
    ) -> (Sketch, EntityId, SketchPointId) {
        let mut s = if spatial {
            Sketch::new_spatial(sketch_name(), ground())
        } else {
            empty()
        };
        let (from, joint) = (point(&mut s, -20.0, 0.0), point(&mut s, 0.0, 0.0));
        let l = line(&mut s, from, joint);
        let (curve, on) = other(&mut s, joint);
        constrain(&mut s, Constraint::Geometric(relation(l, curve)));
        s.set_analysis(analyze_stored(&s));
        (s, l, on)
    }

    fn held_on(s: &Sketch, p: SketchPointId) -> Vec<EntityId> {
        let names = s.analysis().held_on(&s.point(p).name);
        names.map(|name| entity_id(s, name)).collect()
    }

    #[test]
    fn a_curve_that_goes_with_a_point_holds_it() {
        let next_line = |s: &mut Sketch, joint| {
            let end = point(s, 30.0, 0.0);
            (line(s, joint, end), end)
        };
        let handle = |s: &mut Sketch, joint| {
            let points = vec![joint, point(s, 20.0, 15.0), point(s, 40.0, 0.0)];
            let handle = point(s, 10.0, 0.0);
            // A relation with the spline goes to its leg.
            let leg = line(s, joint, handle);
            let spline = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points,
                ends: CubicEnds::Open([Some(handle), None]),
                nodes: None,
            });
            entity(s, spline);
            (leg, handle)
        };
        let parallel = |line_a, line_b| GeometricConstraint::Parallel { line_a, line_b };
        for spatial in [false, true] {
            // The line turns with the end of the next one, and with the handle of the spline it runs into.
            let (s, l, end) = running_on(spatial, next_line, parallel);
            assert_eq!(held_on(&s, end), [l]);
            let (s, l, handle) = running_on(spatial, handle, parallel);
            assert_eq!(held_on(&s, handle), [l]);
        }
        // Where only the lengths are equal, the point lies on the line now and leaves it.
        let (s, _, end) = running_on(false, next_line, |line_a, line_b| GeometricConstraint::EqualLength {
            line_a,
            line_b,
        });
        assert_eq!(held_on(&s, end), []);
    }

    #[test]
    fn a_circle_that_grows_with_a_point_holds_it() {
        let mut s = empty();
        let c = point(&mut s, 5.0, 5.0);
        let k = circle(&mut s, c, 10.0);
        let end = point(&mut s, 15.0, 5.0);
        let radius = line(&mut s, c, end);
        s.set_analysis(analyze_stored(&s));
        assert_eq!(held_on(&s, end), []);
        let other = circle(&mut s, c, 10.0);
        constrain(
            &mut s,
            Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: end,
                curve: other,
            }),
        );
        constrain(
            &mut s,
            Constraint::Geometric(GeometricConstraint::EqualRadius { a: k, b: other }),
        );
        s.set_analysis(analyze_stored(&s));
        assert_eq!(held_on(&s, end), [k, other]);
        assert_eq!(
            held_on(&s, c),
            [],
            "the line of the radius is built on its centre: {radius:?}"
        );
    }

    #[test]
    fn a_curve_a_constraint_names_holds_a_point_that_cannot_move_as_well() {
        let mut s = empty();
        let (a, b) = (point(&mut s, 0.0, 10.0), point(&mut s, 20.0, 10.0));
        let l = line(&mut s, a, b);
        let on = point(&mut s, 5.0, 10.0);
        constrain(
            &mut s,
            Constraint::Geometric(GeometricConstraint::PointOnCurve { point: on, curve: l }),
        );
        for p in [a, b, on] {
            fix(&mut s, p);
        }
        s.set_analysis(analyze_stored(&s));
        assert_eq!(held_on(&s, on), [l]);
    }

    #[test]
    fn points_that_keep_the_same_coordinate_are_level() {
        // Two rectangles at the same height, a point level with a corner of the first by a relation, and one that only
        // lies at that height.
        let mut s = rectangles(&[(0.0, 0.0, 40.0, 20.0), (60.0, 0.0, 90.0, 20.0)]);
        let at = |s: &Sketch, x: f64, y: f64| {
            let place = Vec3::new(x, y, 0.0);
            let found = s.points().find(|(_, p)| p.position.coincides(place, LINEAR_RESOLUTION));
            found.map(|(id, _)| id).expect("a corner")
        };
        let (related, beside) = (point(&mut s, 50.0, 20.0), point(&mut s, 55.0, 20.0));
        let corner = at(&s, 40.0, 20.0);
        constrain(
            &mut s,
            Constraint::Geometric(GeometricConstraint::HorizontalPoints { a: related, b: corner }),
        );
        s.set_analysis(analyze_stored(&s));
        let level = |s: &Sketch, a: SketchPointId, b: SketchPointId, axis: usize| {
            let [a, b] = [a, b].map(|p| s.analysis().level_with(&s.point(p).name, axis));
            a.is_some() && a == b
        };
        let (left, below) = (at(&s, 0.0, 20.0), at(&s, 40.0, 0.0));
        assert!(
            level(&s, related, corner, 1) && level(&s, related, left, 1),
            "along the side as well"
        );
        assert!(level(&s, corner, below, 0) && !level(&s, corner, below, 1) && !level(&s, corner, left, 0));
        assert!(!level(&s, beside, related, 1), "it goes its own way");
        assert!(!level(&s, at(&s, 60.0, 20.0), corner, 1), "so does the other rectangle");
        assert_eq!(s.analysis().level_with(&s.point(beside).name, 0), None);
        // Held at its height by the relation, the point stays level; one held there for itself is not told.
        fix(&mut s, beside);
        fix(&mut s, corner);
        s.set_analysis(analyze_stored(&s));
        assert!(level(&s, corner, related, 1) && !level(&s, beside, related, 1));
    }

    /// The general case: two points are level where a relation that puts them level takes no freedom from the sketch.
    #[test]
    fn points_are_level_where_a_relation_takes_no_freedom() {
        let mut s = rectangles(&[(0.0, 0.0, 40.0, 20.0), (40.0, 20.0, 90.0, 50.0)]);
        let points: Vec<SketchPointId> = s.points().map(|(id, _)| id).collect();
        s.set_analysis(analyze_stored(&s));
        let freedom = s.analysis().degrees_of_freedom;
        let (mut kept, mut left) = (0, 0);
        for (i, &a) in points.iter().enumerate() {
            for &b in &points[i + 1..] {
                for axis in [0, 1] {
                    let [p, q] = [a, b].map(|p| s.point(p));
                    if (p.position[axis] - q.position[axis]).abs() > LINEAR_RESOLUTION {
                        continue;
                    }
                    let mut related = s.clone();
                    let relation = [
                        GeometricConstraint::VerticalPoints { a, b },
                        GeometricConstraint::HorizontalPoints { a, b },
                    ];
                    constrain(&mut related, Constraint::Geometric(relation[axis].clone()));
                    let [of_a, of_b] = [p, q].map(|p| s.analysis().level_with(&p.name, axis));
                    let is_level = of_a.is_some() && of_a == of_b;
                    assert_eq!(
                        analyze_stored(&related).degrees_of_freedom == freedom,
                        is_level,
                        "{a:?} and {b:?} along {axis}"
                    );
                    if is_level { kept += 1 } else { left += 1 }
                }
            }
        }
        assert!(kept >= 8 && left >= 4, "both cases are met: {kept}, {left}");
    }

    /// The general case: a relation of a point with a curve that holds it takes no freedom from the sketch. Of the
    /// curves that lie under a point that can move, one that is not named although that is so for it as well shares no
    /// equation with the point.
    #[test]
    fn a_point_is_held_where_a_relation_with_the_curve_takes_no_freedom() {
        let mut s = rectangles(&[(0.0, 0.0, 40.0, 20.0), (60.0, 0.0, 90.0, 20.0)]);
        // A line from a corner in the direction of a side, one that is parallel to it, and one that only lies there.
        let corner = s
            .points()
            .find(|(_, p)| p.position.coincides(Vec3::new(40.0, 20.0, 0.0), LINEAR_RESOLUTION))
            .map(|(id, _)| id)
            .expect("the corner of the first rectangle");
        let lines: Vec<EntityId> = (0..2)
            .map(|k| {
                let end = point(&mut s, 50.0, 20.0 + 10.0 * f64::from(k));
                line(&mut s, corner, end)
            })
            .collect();
        constrain(
            &mut s,
            Constraint::Geometric(GeometricConstraint::HorizontalLine { line: lines[0] }),
        );
        s.set_analysis(analyze_stored(&s));
        let freedom = s.analysis().degrees_of_freedom;
        let (mut held, mut left) = (0, 0);
        let points: Vec<SketchPointId> = s.points().map(|(id, _)| id).collect();
        for (curve, e) in s.entities() {
            let EntityGeometry::Line(_) = e.geometry else { continue };
            let under = s.entity_curve(curve).ok().flatten().expect("a line");
            for &p in &points {
                let place = s.point(p);
                if s.is_on_curve(p, curve) || s.analysis().is_determined(&place.name) || !under.carries(place.position)
                {
                    continue;
                }
                let mut related = s.clone();
                constrain(
                    &mut related,
                    Constraint::Geometric(GeometricConstraint::PointOnCurve { point: p, curve }),
                );
                let is_held = held_on(&s, p).contains(&curve);
                assert_eq!(
                    analyze_stored(&related).degrees_of_freedom == freedom,
                    is_held,
                    "{p:?} on {curve:?}"
                );
                if is_held { held += 1 } else { left += 1 }
            }
        }
        assert!(held >= 2 && left >= 4, "both cases are met: {held}, {left}");
    }
}
