//! The solution of a sketch where the direct solve finds none, or one in which an entity of the user vanishes: it is
//! followed from the start over a long way.
//!
//! **What vanishes.** The equations of a line, a circle or an arc hold as well for one of no size, e.g. an angle with a
//! line of no length. So where an entity has to turn, the closest solution takes its size instead: a line turned by the
//! angle w keeps cos w of its length, cos² w of it along what it was, and nothing from a right angle on. An entity
//! vanishes if as little is left of one of its sizes ([`Size`]) as of a line turned nearly by a right angle
//! ([`VANISHING_SHARE`]), although it could be longer in the direction it has now. One that becomes short otherwise
//! follows what its ends hang on, e.g. a dimension that is set to a twentieth, and is what the user asked for.
//!
//! **How it is followed.** A step of a solve moves the unknowns least, and points that have to go far together are
//! moved least one by one: the centre of an arc alone, or the ends of a line towards each other where it should turn.
//! So an entity is drawn out of its shape on a long way, down to one of no size. Therefore every group of points that
//! hang together by entities has a rigid motion as a whole among the unknowns, at a small part of the cost of its
//! points: what is free moves and turns first, and deforms only as far as the equations ask for it.
//!
//! **Where it starts.** Where the solve does: points the model moved lie at their new places there, and what hangs on
//! them does not. That tears a conic: a chord moved past the apex has it on its other side by then, so the conic is
//! lost before anything is solved. Then the way starts with all that the model holds where it was, and what the conic
//! was is taken from there ([`beginning`]). The same tears it where one of its points was merged into another one: that
//! starts where the conic had the point it replaced.
//!
//! A point of a group lies at x + t + R(q) · v − v: x its own unknowns, t and q the motion of the group and v its place
//! at the start seen from the middle of the group. R(q) is the rotation of the quaternion q = (a, b) of any length,
//! R(q) v = v + 2 (a (b × v) + b × (b × v)) / (a² + b²), which is smooth for every rotation. In the plane b lies along
//! z.
//!
//! **Special positions.** Where two lines at a right angle become parallel, or parallel ones perpendicular, turning
//! changes nothing at first order, but shrinking does. What holds in general is therefore asked at a place beside the
//! start, where nothing is at a right angle by chance ([`moved_beside`]): whether a condition that does not hold can
//! change at all without those that hold, which tells a contradiction. And where the way from the start leads nowhere,
//! it is sought once more with the first part starting beside it, which tells the side on which it leaves, while what
//! would vanish keeps its shape.

use std::borrow::Cow;
use std::ops::Range;

use pm_numerics::{
    ANGULAR_RESOLUTION, Box3, CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, Comparison, DRAG_WEIGHT, GaussNewton,
    GaussNewtonResult, LINEAR_RESOLUTION, Matrix, SolveError, Vec3, Vector, classify, compare_with_tolerance, cos,
    larger_exact, second_order_reach, sin,
};

use crate::entity::{ConicEntity, EntityGeometry};
use crate::hanging::Hanging;
use crate::id::{ConstraintId, EntityId, SketchPointId};
use crate::quantity::{self, Axis};
use crate::shoulder::Shoulders;
use crate::sketch::Sketch;
use crate::system::System;

/// The share of its size at the start below which little is left of a size (see the module), and the square of which is
/// left of it along what it was: as of a line that the closest solution turns by more than arccos(1/10), about 84°.
///
/// A choice: a turned entity comes out shorter the closer the turn is to a right angle, and from here on keeps its
/// size. A line drawn by hand as good as horizontal and made vertical lies well beyond it. One that gets short without
/// turning has little left only below a hundredth.
const VANISHING_SHARE: f64 = 0.1;

/// The share of a gradient below which the equations leave no part of it free: a quantity that is free but moves less
/// than this against the unknowns would need a move across the model space to change by a millimetre. Far above the
/// rounding of a decomposition and what its damping leaves ([`pm_numerics::GN_DAMPING`]).
const FREE_SHARE: f64 = 1e-6;

/// The weight of moving a group as a whole by a length, against 1 of moving one coordinate of one of its points: as
/// light as a dragged unknown is heavy, within the same bounds on the condition of the system ([`DRAG_WEIGHT`]). What a
/// group deforms on its way is about this share of the way, so with a weight ten times larger still less than a
/// thousandth; towards 1 it is drawn out as without its motion.
const CARRY_WEIGHT: f64 = 1.0 / DRAG_WEIGHT;

/// How far beside their places the points of a group lie for a place beside the start ([`moved_beside`]), as a share
/// of the reach of the group.
///
/// The residual of a line turned by a small angle φ from a special position falls by about φ² / 2 of its length, so a
/// first part of 1/16 to 1/64 of it, as [`GaussNewton::follow`] takes them, turns the line by 0.35 to 0.18: from a
/// twentieth Gauss-Newton gets there within the steps of a part, from a hundredth it overshoots. What nothing holds
/// comes out changed by up to this share, which bounds it upwards.
const ASIDE: f64 = 0.05;

/// The angle between the directions in which neighbouring points are moved beside their places, in rad: the golden
/// angle, π · (3 − √5), whose multiples lie along no direction twice, so that no two points of a line move alike.
const ASIDE_TURN: f64 = 2.399_963_229_728_653;

/// How many times farther apart than a double root at nothing leaves them two points are placed to ask whether their
/// distance is free ([`is_rest_of_nothing`]): ten times, where the equation of the square is off by a hundred times the
/// resolution. That is far more than a solve can hide in the other equations, and still short, half a millimetre in a
/// sketch of a metre.
const WELL_BEYOND: f64 = 10.0;

/// A size an entity cannot do without: one of size 0 is degenerate. By the columns of the unknowns, those of a point by
/// that of its first coordinate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Size {
    /// The radius of a circle, an unknown.
    Radius(usize),
    /// The distance of two points of the entity.
    Distance(usize, usize),
    /// The side of its chord on which the apex of a conic lies.
    Side(ConicEntity<usize>),
    /// The way of the shoulder of a conic from the chord and from the apex, between which it lies.
    Between(ConicEntity<usize>),
}

/// What becomes of a size in a solution (see the module).
#[derive(Clone, Copy, Debug, PartialEq)]
enum Fate {
    /// It stays, or changes with what the entity hangs on.
    Stays,
    /// Nothing is left of it.
    Vanishes,
    /// Little is left of it ([`VANISHING_SHARE`]): a short way between two points.
    Dwindles(Rest),
}

/// What little is left of a size: the way from one point to another, by the columns of their unknowns.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Rest {
    /// The columns of the two points.
    points: (usize, usize),
    /// The direction of the way, a unit vector.
    along: Vec3,
}

impl Size {
    /// The sizes that give an entity its shape: the length of a line, the radius of a circle, the distances of the
    /// start of an arc from its centre, its middle and its end, the semi-axes of an ellipse, the sides of the triangle
    /// of a conic, the side of its chord it lies on and its shoulder between chord and apex. None for the kinds whose
    /// shape lies in no fixed number of points.
    fn shape(geometry: &EntityGeometry<SketchPointId>, entity: EntityId, system: &System) -> Vec<Size> {
        let distance = |a, b| Size::Distance(system.point_column(a), system.point_column(b));
        match geometry {
            EntityGeometry::Line(l) => vec![distance(l.start, l.end)],
            EntityGeometry::Circle(_) => system.radius_column(entity).map(Size::Radius).into_iter().collect(),
            EntityGeometry::Arc(a) => [a.center, a.mid, a.end].map(|p| distance(a.start, p)).to_vec(),
            EntityGeometry::Ellipse(e) => [e.major, e.minor].map(|p| distance(e.center, p)).to_vec(),
            EntityGeometry::EllipticalArc(e) => {
                let axes = [e.major, e.minor].map(|p| distance(e.center, p));
                axes.into_iter()
                    .chain([e.mid, e.end].map(|p| distance(e.start, p)))
                    .collect()
            }
            EntityGeometry::Conic(c) => {
                let sides = [(c.start, c.apex), (c.end, c.apex), (c.start, c.end)].map(|(a, b)| distance(a, b));
                let columns = c.map(|&p| system.point_column(p));
                sides
                    .into_iter()
                    .chain([Size::Side(columns), Size::Between(columns)])
                    .collect()
            }
            EntityGeometry::Point(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => Vec::new(),
        }
    }

    /// The sizes of an entity that can give way to a turn: those of its shape, and the radii of an arc to its middle
    /// and its end, which have directions of their own, as a tangency there holds them.
    fn of(geometry: &EntityGeometry<SketchPointId>, entity: EntityId, system: &System) -> Vec<Size> {
        let mut sizes = Size::shape(geometry, entity, system);
        if let EntityGeometry::Arc(a) = geometry {
            let radius = |p| Size::Distance(system.point_column(a.center), system.point_column(p));
            sizes.extend([a.mid, a.end].map(radius));
        }
        sizes
    }

    /// The unknowns that are this size alone, in a sketch of `dimension` coordinates per point: the radius of a circle,
    /// and the shoulder of a conic, whose unknowns are its place in its triangle ([`Shoulders`]).
    fn own_unknowns(self, dimension: usize) -> Range<usize> {
        match self {
            Size::Radius(column) => column..column + 1,
            Size::Between(conic) => conic.shoulder..conic.shoulder + dimension,
            Size::Distance(..) | Size::Side(_) => 0..0,
        }
    }

    /// What becomes of the size from `start` to `x`, in a sketch of `dimension` coordinates per point. What had no size
    /// at the start has none to lose. Of the way of the shoulder of a conic, that to the apex can dwindle: there the
    /// conic comes to run along its legs by the square of what is left, while it leaves its chord in proportion.
    fn fate(self, start: &Vector, x: &Vector, dimension: usize) -> Fate {
        // What is there at the start and not in the solution, vanishes.
        let lost = |is_there: &dyn Fn(&Vector) -> bool| match is_there(start) && !is_there(x) {
            true => Fate::Vanishes,
            false => Fate::Stays,
        };
        let (a, b) = match self {
            Size::Radius(column) => return lost(&|x| exceeds(x[column], LINEAR_RESOLUTION)),
            Size::Side(conic) => {
                let [was, is] = [start, x].map(|x| conic.map(|&c| place(x, dimension, c)));
                return if is.is_on_the_side_of(&was) {
                    Fate::Stays
                } else {
                    Fate::Vanishes
                };
            }
            Size::Between(conic) => match lost(&|x| conic.map(|&c| place(x, dimension, c)).has_shoulder_between()) {
                Fate::Stays => (conic.apex, conic.shoulder),
                fate => return fate,
            },
            Size::Distance(a, b) => (a, b),
        };
        let (was, is) = (way(start, dimension, a, b), way(x, dimension, a, b));
        if !exceeds(was.length(), LINEAR_RESOLUTION) {
            return Fate::Stays;
        }
        if !exceeds(is.length(), LINEAR_RESOLUTION) {
            return Fate::Vanishes;
        }
        let along = is * (1.0 / is.length());
        let is_below =
            |left: f64, share: f64| match compare_with_tolerance(left, share * was.length(), LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            };
        let along_what_it_was = was.dot(is).abs() / was.length();
        match is_below(is.length(), VANISHING_SHARE) && is_below(along_what_it_was, VANISHING_SHARE * VANISHING_SHARE) {
            true => Fate::Dwindles(Rest { points: (a, b), along }),
            false => Fate::Stays,
        }
    }

    /// How the size changes with the unknowns, at `x`, in a sketch of `dimension` coordinates per point. A distance of
    /// nothing changes in no direction, and what makes the triangle of a conic one is no length: nothing is told of it.
    fn gradient(self, x: &Vector, dimension: usize) -> Vector {
        let mut gradient = Vector::zeros(x.len());
        match self {
            Size::Radius(column) => gradient[column] = 1.0,
            Size::Distance(a, b) => {
                let way = way(x, dimension, a, b);
                if exceeds(way.length(), LINEAR_RESOLUTION) {
                    let along = way * (1.0 / way.length());
                    for k in 0..dimension {
                        gradient[a + k] = -along[k];
                        gradient[b + k] = along[k];
                    }
                }
            }
            Size::Side(_) | Size::Between(_) => {}
        }
        gradient
    }
}

/// Where the point at column `c` lies, the unknowns at `x`, in a sketch of `dimension` coordinates per point.
fn place(x: &Vector, dimension: usize, c: usize) -> Vec3 {
    (0..dimension).fold(Vec3::ZERO, |place, k| place + Axis::ALL[k].unit() * x[c + k])
}

/// The way from the point at column `a` to that at column `b`, the unknowns at `x`, in a sketch of `dimension`
/// coordinates per point.
fn way(x: &Vector, dimension: usize, a: usize, b: usize) -> Vec3 {
    place(x, dimension, b) - place(x, dimension, a)
}

/// Whether a value is above a tolerance.
fn exceeds(value: f64, tol: f64) -> bool {
    match classify(value, tol) {
        Comparison::Less | Comparison::Within => false,
        Comparison::Greater => true,
    }
}

/// Which of `gradients` the rows of `jacobian` leave free ([`FREE_SHARE`]).
///
/// # Cost
/// One decomposition of the rows ([`GaussNewton::free_parts`]).
fn free(jacobian: &Matrix, gradients: &[Vector]) -> Vec<bool> {
    let norm = |v: &Vector| pm_numerics::sqrt(v.values().iter().fold(0.0, |sum, x| sum + x * x));
    let parts = GaussNewton::free_parts(jacobian, gradients, FREE_SHARE * FREE_SHARE);
    let pairs = gradients.iter().zip(&parts);
    pairs
        .map(|(whole, part)| exceeds(norm(part), FREE_SHARE * norm(whole)))
        .collect()
}

/// Which of the distances `sizes` the constraints leave free at `x` while none of them changes its direction.
///
/// # Cost
/// An evaluation of the system and a decomposition of its rows with `dimension` more per size.
fn free_along(system: &System, x: &Vector, sizes: &[Rest]) -> Vec<bool> {
    let dimension = system.dimension();
    // The change of the way from a to b along a direction.
    let change = |&Rest { points: (a, b), .. }: &Rest, along: Vec3| {
        let mut row = Vector::zeros(system.unknowns());
        for k in 0..dimension {
            row[a + k] = -along[k];
            row[b + k] = along[k];
        }
        row
    };
    let (_, jacobian) = system.evaluate(x);
    let mut rows = jacobian.values().to_vec();
    for size in sizes {
        for axis in &Axis::ALL[..dimension] {
            let across = axis.unit() - size.along * size.along.dot(axis.unit());
            rows.extend(change(size, across).values());
        }
    }
    let held = Matrix::from_rows(jacobian.rows() + sizes.len() * dimension, system.unknowns(), rows);
    let gradients: Vec<Vector> = sizes.iter().map(|size| change(size, size.along)).collect();
    free(&held, &gradients)
}

/// The sizes of the entities of the user, each with its entity. An entity of an instance has the size of its original.
///
/// # Cost
/// O(entities).
fn own_sizes(sketch: &Sketch, system: &System) -> Vec<(EntityId, Size)> {
    sketch
        .entities()
        .filter(|(_, e)| !e.is_taken() && e.copy.is_none() && e.instance.is_none())
        .flat_map(|(id, e)| {
            Size::of(&e.geometry, id, system)
                .into_iter()
                .map(move |size| (id, size))
        })
        .collect()
}

/// The entities of `sizes` that vanish from `start` to `x` (see the module), one per size that does. A conic left free
/// to become as full as its triangle does not vanish by that: only one that the constraints hold there.
///
/// # Cost
/// O(sizes) where enough is left of each; else that of [`free_along`], and of [`is_rest_of_nothing`] per size.
fn vanishing(system: &System, sizes: &[(EntityId, Size)], start: &Vector, x: &Vector) -> Vec<EntityId> {
    let (mut vanishing, mut little, mut of) = (Vec::new(), Vec::new(), Vec::new());
    for &(entity, size) in sizes {
        match (size.fate(start, x, system.dimension()), size) {
            (Fate::Stays, _) => {}
            (Fate::Vanishes, _) => vanishing.push(entity),
            (Fate::Dwindles(rest), Size::Between(_)) => {
                if is_rest_of_nothing(system, x, rest) {
                    vanishing.push(entity);
                }
            }
            (Fate::Dwindles(rest), Size::Distance(..) | Size::Radius(_) | Size::Side(_)) => {
                little.push(rest);
                of.push(entity);
            }
        }
    }
    if !little.is_empty() {
        let is_free = free_along(system, x, &little);
        let left = of.into_iter().zip(&little).zip(is_free);
        vanishing.extend(left.filter_map(|((entity, &rest), is_free)| {
            (is_free || is_rest_of_nothing(system, x, rest)).then_some(entity)
        }));
    }
    vanishing
}

/// Whether what is left of a size at `x`, a solution, is nothing up to the accuracy of a solve.
///
/// An equation can hold for a distance of nothing alone and change by its square, e.g. that of the middle of an arc on
/// the middle of a side whose corner is one end of the arc: how far the arc is high over its chord. Or that of a conic
/// through a point of one of its legs, which it meets only as full as its triangle. A solve stops where
/// the square is within its target, by the root of that before nothing ([`second_order_reach`]). So the constraints
/// hold as well with both points at one place, and do not with the points well farther apart ([`WELL_BEYOND`]). A
/// distance they determine otherwise, however short, does not become nothing without breaking one, and one that is free
/// can as well be longer.
///
/// # Cost
/// O(points); for a distance within that reach one or two solves of the system with an equation more per coordinate.
fn is_rest_of_nothing(system: &System, x: &Vector, rest: Rest) -> bool {
    let Rest { points: (a, b), along } = rest;
    let dimension = system.dimension();
    let points = Box3::from_points(system.point_columns().map(|(_, column)| place(x, dimension, column)));
    let reach = second_order_reach(1.0 / points.diagonal(), CONSTRAINT_RESOLUTION);
    if exceeds(way(x, dimension, a, b).length(), reach) {
        return false;
    }
    let weights = Vector::from_values(vec![1.0; system.unknowns()]);
    // Whether the constraints hold with the points apart by this length, near to where they are.
    let holds_with = |length: f64| {
        let evaluate = |x: &Vector| {
            let (residuals, jacobian) = system.evaluate(x);
            let (mut r, mut rows) = (residuals.values().to_vec(), jacobian.values().to_vec());
            for k in 0..dimension {
                r.push(x[b + k] - x[a + k] - length * along[k]);
                let mut row = Vector::zeros(system.unknowns());
                (row[a + k], row[b + k]) = (-1.0, 1.0);
                rows.extend(row.values());
            }
            let rows = Matrix::from_rows(r.len(), system.unknowns(), rows);
            (Vector::from_values(r), rows)
        };
        let found = GaussNewton::solve(
            evaluate,
            x.clone(),
            x,
            &weights,
            CONSTRAINT_TARGET,
            CONSTRAINT_RESOLUTION,
        );
        found.is_ok_and(|found| {
            let moved = (0..x.len()).map(|i| (found.x[i] - x[i]).abs());
            moved.into_iter().all(|moved| !exceeds(moved, WELL_BEYOND * reach))
        })
    };
    holds_with(0.0) && !holds_with(WELL_BEYOND * reach)
}

/// The entities of the user that vanish from `before` to `after` (see the module), one per size that does.
///
/// # Preconditions
/// Both have the same points, entities and constraints.
///
/// # Cost
/// That of the system; where little is left of a size, that of [`free_along`] more.
pub(crate) fn vanished(before: &Sketch, after: &Sketch) -> Vec<EntityId> {
    let system = System::after(after, before.into(), &[]);
    let (was, is) = (system.state_of(before), system.state_of(after));
    vanishing(&system, &own_sizes(after, &system), &was, &is)
}

/// An entity of which nothing is left in a solution.
pub(crate) struct Collapse {
    /// The entity.
    pub(crate) entity: EntityId,
    /// The constraints that hold its size at nothing, ascending; empty where none are found.
    pub(crate) held_by: Vec<ConstraintId>,
}

/// The first entity of the user that has a size in `before`, or where it is new in `sketch`, and none in `solution`, a
/// solution of `sketch`, with the constraints that let it have none. One a point of which was merged into another point
/// has the size it had with its own. A conic whose apex lies on the other side of its chord is there; one whose
/// shoulder does not lie between the chord and the apex is not.
///
/// Constraints that contradict each other for every line of some length hold for one of none. So its length depends on
/// them, as a condition does on those it contradicts: asked beside the start, where nothing is at a right angle by
/// chance ([`moved_beside`]). Of constraints that say the same, the earlier ones are named.
///
/// # Parameters
/// - `sketch`: `before` with the change, not solved.
/// - `system`: the system `solution` was found with.
///
/// # Preconditions
/// `solution` has the points, entities and constraints of `sketch`.
///
/// # Cost
/// O(entities · log entities), and O(points) per entity with another point than before; where little is left of a size
/// that of [`is_rest_of_nothing`] more; for an entity that collapses, two evaluations and that of
/// [`Matrix::rows_giving`].
pub(crate) fn collapse(sketch: &Sketch, before: &Sketch, solution: &Sketch, system: &System) -> Option<Collapse> {
    let (start, x) = (system.state_of(sketch), system.state_of(solution));
    let start_of = |entity: EntityId| {
        let was = before.try_entity(entity).map(|e| e.geometry.points());
        let is = sketch.entity(entity).geometry.points();
        match was.filter(|was| was.len() == is.len() && *was != is) {
            Some(was) => {
                let mut own = start.clone();
                system.put_where_replaced(&mut own, is.into_iter().zip(was), before);
                Cow::Owned(own)
            }
            None => Cow::Borrowed(&start),
        }
    };
    let is_lost = |start: &Vector, size: Size| match (size, size.fate(start, &x, system.dimension())) {
        (Size::Side(_), _) | (_, Fate::Stays) => false,
        (_, Fate::Vanishes) => true,
        (_, Fate::Dwindles(rest)) => is_rest_of_nothing(system, &x, rest),
    };
    let (entity, size, start) = own_sizes(sketch, system).into_iter().find_map(|(entity, size)| {
        let start = start_of(entity);
        is_lost(&start, size).then_some((entity, size, start))
    })?;
    let beside = moved_beside(system, &Group::all(sketch, system, &start), &start);
    let gradient = size.gradient(&beside, system.dimension());
    let rows = system.evaluate(&beside).1.rows_giving(&gradient);
    let held_by = owners(system, rows.into_iter().flatten());
    Some(Collapse { entity, held_by })
}

/// The constraints the rows `rows` of `system` belong to, ascending, each once.
fn owners(system: &System, rows: impl Iterator<Item = usize>) -> Vec<ConstraintId> {
    let mut owners: Vec<ConstraintId> = rows.filter_map(|row| system.owner(row)).collect();
    owners.sort_unstable();
    owners.dedup();
    owners
}

/// The other constraints of `sketch` that the constraints `of` contradict where no solution is found: those a row of
/// one of them depends on, beside the start (as [`collapse`] asks) or, if none does there, at the start itself. Of
/// constraints that say the same, the earlier ones are named.
///
/// # Parameters
/// - `before`: the sketch before the change, from which the signs and the places of fixed points are taken.
///
/// # Returns
/// The constraints, ascending; none if the rows depend on others only elsewhere.
///
/// # Cost
/// The system, up to three evaluations and that of [`Matrix::rows_giving`] per row of `of`.
pub(crate) fn contradicted(sketch: &Sketch, before: &Sketch, of: &[ConstraintId]) -> Vec<ConstraintId> {
    let system = System::after(sketch, before.into(), &[]);
    let start = system.start();
    let beside = moved_beside(&system, &Group::all(sketch, &system, &start), &start);
    let columns: Vec<usize> = (0..system.unknowns()).collect();
    for place in [&beside, &start] {
        let (_, jacobian) = system.evaluate(place);
        let mut rows = Vec::new();
        for &constraint in of {
            let (own, others): (Vec<usize>, Vec<usize>) =
                (0..jacobian.rows()).partition(|&row| system.owner(row) == Some(constraint));
            let held = jacobian.submatrix(&others, &columns);
            for row in own {
                let row = Vector::from_values(jacobian.row(row).to_vec());
                rows.extend(held.rows_giving(&row).into_iter().flatten().map(|k| others[k]));
            }
        }
        if !rows.is_empty() {
            return owners(&system, rows.into_iter());
        }
    }
    Vec::new()
}

/// Where the way of [`followed`] starts: the start of `system`, or the start as it lay in `was`
/// ([`System::start_as_it_lay`]) if that has a point of one of the conics among `sizes` elsewhere. Then the change tore
/// that conic: some of its points are where they went and the others where they were.
///
/// # Cost
/// O(points + entities) where there are conics among `sizes`, else that of a copy of the start.
fn beginning(sketch: &Sketch, was: &Sketch, system: &System, sizes: &[(EntityId, Size)]) -> Vector {
    let start = system.start();
    let conics: Vec<ConicEntity<usize>> = sizes
        .iter()
        .filter_map(|&(_, size)| match size {
            Size::Side(conic) => Some(conic),
            Size::Radius(_) | Size::Distance(..) | Size::Between(_) => None,
        })
        .collect();
    if conics.is_empty() {
        return start;
    }
    let as_it_lay = system.start_as_it_lay(sketch, was);
    let is_elsewhere = |column: usize| {
        let [a, b] = [&start, &as_it_lay].map(|x| place(x, system.dimension(), column));
        !a.coincides(b, CONSTRAINT_RESOLUTION)
    };
    match conics
        .iter()
        .any(|conic| conic.to_array().into_iter().any(is_elsewhere))
    {
        true => as_it_lay,
        false => start,
    }
}

/// A course on which [`followed`] seeks a solution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Course {
    /// From the start, what would vanish held where its size is an unknown of its own. The radius of a circle moves as
    /// readily as its centre and gives way where a line it touches moves past the centre: held, it lets the centre
    /// move. So does the shoulder of a conic in its triangle, where it is drawn past the chord or the apex: held, it
    /// takes the triangle along.
    Held,
    /// From beside the start, which tells the side to turn to, the distances of what would vanish kept as well.
    HeldBeside,
    /// From the start with nothing held: where the rest cannot give way, e.g. as all corners of a conic are fixed, a
    /// size that is held moves less than the solve tells from a condition that says nothing new.
    GivingWay,
}

impl Course {
    /// Every one, in the order they are tried.
    const ALL: [Course; 3] = [Course::Held, Course::HeldBeside, Course::GivingWay];
}

/// The solution followed from the start of a solve, where the direct one is none, or takes an entity of the user to
/// nothing (see the module). Of the direct solution and those found the one in which the fewest entities vanish, the
/// first of equal ones.
///
/// # Parameters
/// - `sketch`: the sketch of `system`.
/// - `was`: the sketch in which what hangs together in `sketch` lay together.
/// - `weights`: the weights of the unknowns in the direct solve.
/// - `shoulders`: the shoulders of its conics that go with their triangles.
/// - `direct`: the solution of the direct solve, if it found one.
/// - `bounds`: the target and the accepted residual of a solve ([`GaussNewton::follow`]).
///
/// # Returns
/// None where the direct solution stays, or none is found either.
///
/// # Cost
/// O(entities) where the direct solve found a solution in which enough is left of every size. Else a decomposition to
/// tell what is free ([`free_along`]) or in contradiction, and nothing more where the constraints determine what is
/// short or contradict each other; else up to three times the steps of [`GaussNewton::follow`] ([`Course`]) with four
/// further unknowns per group of points, seven in space.
pub(crate) fn followed(
    sketch: &Sketch,
    was: &Sketch,
    system: &System,
    weights: &Vector,
    shoulders: &Shoulders,
    direct: Option<&Vector>,
    bounds: (f64, f64),
) -> Option<GaussNewtonResult> {
    let sizes = own_sizes(sketch, system);
    // The start in the unknowns of the solve, and where every point is there, the shoulders in their triangles.
    let own_start = &beginning(sketch, was, system, &sizes);
    let start = &shoulders.carried(own_start);
    let vanishing = |x: &Vector| vanishing(system, &sizes, start, x);
    let mut least = direct.map(vanishing);
    if least.as_ref().is_some_and(Vec::is_empty) {
        return None;
    }
    // Asked where the direct solve started: there the conditions of the model hold, against which one of the user is
    // told.
    if direct.is_none() && contradicts_itself(sketch, system, &system.start()) {
        return None;
    }
    let mut carried = Carried::new(sketch, system, start, shoulders);
    let mut beside = moved_beside(system, &carried.groups, start);
    shoulders.stay(&mut beside, own_start);
    let mut vanishes = least.clone().unwrap_or_default();
    let shapes = |of: &[EntityId]| -> Vec<Size> {
        let shape = |&entity| Size::shape(&sketch.entity(entity).geometry, entity, system);
        of.iter().flat_map(shape).collect()
    };
    let has_own_unknowns = |size: &Size| !size.own_unknowns(system.dimension()).is_empty();
    let first_holds = shapes(&vanishes).iter().any(has_own_unknowns);
    let mut best = None;
    for course in Course::ALL {
        if least.as_ref().is_some_and(Vec::is_empty) {
            break;
        }
        let mut weights = weights.clone();
        let from = match course {
            Course::Held | Course::HeldBeside => {
                let shapes = shapes(&vanishes);
                for column in shapes.iter().flat_map(|size| size.own_unknowns(system.dimension())) {
                    weights[column] = DRAG_WEIGHT;
                }
                if course == Course::Held {
                    own_start
                } else {
                    carried.keep(start, &shapes);
                    &beside
                }
            }
            Course::GivingWay if first_holds => {
                carried.kept.clear();
                own_start
            }
            Course::GivingWay => break,
        };
        let Ok(found) = carried.follow(own_start, from, &weights, bounds) else {
            continue;
        };
        let left = vanishing(&found.x);
        vanishes.extend(&left);
        if least.as_ref().is_none_or(|least| left.len() < least.len()) {
            (best, least) = (Some(found), Some(left));
        }
    }
    best
}

/// Whether the conditions of a system contradict each other as far as its start tells ([`is_contradiction`]): then no
/// solution is found from there.
///
/// # Parameters
/// - `sketch`: the sketch of `system`.
/// - `start`: where the solve would start.
///
/// # Cost
/// Three evaluations of the system and one decomposition of the rows that hold at the start.
pub(crate) fn contradicts_itself(sketch: &Sketch, system: &System, start: &Vector) -> bool {
    let beside = moved_beside(system, &Group::all(sketch, system, start), start);
    is_contradiction(&system.evaluate(start).0, &system.evaluate(&beside).1)
}

/// Whether the conditions contradict each other: one with a residual in `residuals`, those at the start, cannot change
/// without one that holds there. Asked of `general`, the Jacobian beside the start; a contradiction only among
/// conditions that do not hold is not told.
///
/// # Cost
/// One decomposition of the rows that hold.
fn is_contradiction(residuals: &Vector, general: &Matrix) -> bool {
    let row = |i: usize| (0..general.columns()).map(move |k| general[(i, k)]);
    let (off, holding): (Vec<usize>, Vec<usize>) =
        (0..residuals.len()).partition(|&i| exceeds(residuals[i].abs(), CONSTRAINT_RESOLUTION));
    let held = Matrix::from_rows(
        holding.len(),
        general.columns(),
        holding.into_iter().flat_map(row).collect(),
    );
    let gradients: Vec<Vector> = off.into_iter().map(|i| Vector::from_values(row(i).collect())).collect();
    free(&held, &gradients).contains(&false)
}

/// A group of points that hang together, with its motion.
struct Group {
    /// Per point the column of its first coordinate and its place at the start seen from the middle of the group.
    points: Vec<(usize, Vec3)>,
    /// The column of the first of the further unknowns: the translation, a coordinate per dimension, then a and the
    /// components of b ([`Group::turns`]).
    first: usize,
    /// The farthest a point of the group lies from its middle, at least the linear resolution: the length by which a
    /// turn by the angle 1 moves it.
    reach: f64,
}

impl Group {
    /// The points of `sketch` that hang together and have unknowns in `system`, two or more each, as they lie at
    /// `start`.
    fn all(sketch: &Sketch, system: &System, start: &Vector) -> Vec<Group> {
        let dimension = system.dimension();
        let mut groups = Vec::new();
        for ids in Hanging::of(sketch).groups() {
            // What follows an instance has no unknowns and moves with its original.
            let ids = ids.into_iter().filter(|&p| system.has_unknowns(p));
            let columns: Vec<usize> = ids.map(|p| system.point_column(p)).collect();
            if columns.len() <= 1 {
                continue;
            }
            let at = |c: usize| Vec3::new(start[c], start[c + 1], if dimension == 3 { start[c + 2] } else { 0.0 });
            let sum = columns.iter().fold(Vec3::ZERO, |sum, &c| sum + at(c));
            let middle = sum * (1.0 / columns.len() as f64);
            let points: Vec<(usize, Vec3)> = columns.into_iter().map(|c| (c, at(c) - middle)).collect();
            let reach = points.iter().fold(LINEAR_RESOLUTION, |reach, (_, v)| {
                larger_exact(
                    reach,
                    v.length(),
                    "the reach of a group, a scale of its turn: at a tie either",
                )
            });
            groups.push(Group {
                points,
                first: system.unknowns() + groups.len() * Self::unknowns(dimension),
                reach,
            });
        }
        groups
    }

    /// The number of the further unknowns of one group in a sketch of `dimension` coordinates per point.
    fn unknowns(dimension: usize) -> usize {
        dimension + 1 + Self::turns(dimension).len()
    }

    /// The axes a group turns about in a sketch of `dimension` coordinates per point.
    fn turns(dimension: usize) -> &'static [Vec3] {
        match dimension {
            2 => &[Vec3::Z],
            _ => &[Vec3::X, Vec3::Y, Vec3::Z],
        }
    }
}

/// `start` with the points of `groups` moved by [`ASIDE`] that a condition acts on which does not hold there,
/// each in a direction of its own.
///
/// # Cost
/// One evaluation of the system.
fn moved_beside(system: &System, groups: &[Group], start: &Vector) -> Vector {
    let (r, jacobian) = system.evaluate(start);
    let off: Vec<usize> = (0..r.len())
        .filter(|&i| exceeds(r[i].abs(), CONSTRAINT_RESOLUTION))
        .collect();
    let dimension = system.dimension();
    let acts_on = |column: usize| {
        off.iter().any(|&row| {
            // A condition changes by about the length an unknown it depends on moves.
            (0..dimension).any(|k| exceeds(jacobian[(row, column + k)].abs(), ANGULAR_RESOLUTION))
        })
    };
    let mut x = start.clone();
    for group in groups {
        if !group.points.iter().any(|&(column, _)| acts_on(column)) {
            continue;
        }
        for (i, &(column, _)) in group.points.iter().enumerate() {
            let turn = ASIDE_TURN * i as f64;
            // In space alternately above and below as well.
            let direction = [cos(turn), sin(turn), if i % 2 == 0 { 0.5 } else { -0.5 }];
            for k in 0..dimension {
                x[column + k] += ASIDE * group.reach * direction[k];
            }
        }
    }
    x
}

/// The unknowns of a system with the motions of its groups after them.
struct Carried<'a> {
    system: &'a System,
    shoulders: &'a Shoulders,
    groups: Vec<Group>,
    /// Two points, by the columns of their first coordinates, and the distance they keep on the way.
    kept: Vec<(usize, usize, f64)>,
    /// The number of all unknowns.
    unknowns: usize,
}

impl<'a> Carried<'a> {
    /// Follows the solution of the system ([`GaussNewton::follow`]), every group free to move as a whole at
    /// [`CARRY_WEIGHT`].
    ///
    /// # Parameters
    /// - `start`, `from`: the start and the place the first part starts from, in the unknowns of the solve, a shoulder
    ///   by its own way in its triangle.
    /// - `weights`: the weights of the unknowns of the system.
    /// - `bounds`: the target and the accepted residual.
    ///
    /// # Returns
    /// The solution in the unknowns of the system, with its Jacobian.
    ///
    /// # Errors
    /// Those of [`GaussNewton::follow`]; also where the distances kept contradict the system.
    fn follow(
        &self,
        start: &Vector,
        from: &Vector,
        weights: &Vector,
        (target, accepted): (f64, f64),
    ) -> Result<GaussNewtonResult, SolveError> {
        let (start, from, weights) = (self.start(start), self.start(from), self.weights(weights));
        let evaluate = |y: &Vector| self.evaluate(y);
        let followed = GaussNewton::follow(evaluate, &start, &from, &weights, target, accepted)?;
        let x = self.positions(&followed.x);
        let (residuals, jacobian) = self.system.evaluate(&x);
        let residual = residuals.max_abs();
        Ok(GaussNewtonResult { x, jacobian, residual })
    }

    /// The unknowns of `system` with those of the groups of `sketch`, which stand still at `start`: every point where
    /// it is there, the shoulders in their triangles.
    fn new(sketch: &Sketch, system: &'a System, start: &Vector, shoulders: &'a Shoulders) -> Carried<'a> {
        let groups = Group::all(sketch, system, start);
        Carried {
            system,
            shoulders,
            unknowns: system.unknowns() + groups.len() * Group::unknowns(system.dimension()),
            groups,
            kept: Vec::new(),
        }
    }

    /// Keeps the distances among `sizes` as they are at `start`; the radius of a circle is an unknown, which its weight
    /// keeps.
    fn keep(&mut self, start: &Vector, sizes: &[Size]) {
        for &size in sizes {
            if let Size::Distance(a, b) = size
                && !self.kept.iter().any(|&(p, q, _)| (p, q) == (a, b))
            {
                self.kept
                    .push((a, b, way(start, self.system.dimension(), a, b).length()));
            }
        }
    }

    /// The unknowns of the system at `x` with every group where it is.
    fn start(&self, x: &Vector) -> Vector {
        let mut y = x.values().to_vec();
        y.resize(self.unknowns, 0.0);
        for group in &self.groups {
            y[group.first + self.system.dimension()] = 1.0;
        }
        Vector::from_values(y)
    }

    /// The weights of the unknowns: `own` those of the system, and per group [`CARRY_WEIGHT`] for a move and for a turn
    /// that moves its farthest point as far. The quaternion of a turn by a small angle φ is (1, φ / 2 · axis).
    fn weights(&self, own: &Vector) -> Vector {
        let mut weights = own.values().to_vec();
        for group in &self.groups {
            let turn = CARRY_WEIGHT * (2.0 * group.reach) * (2.0 * group.reach);
            weights.extend(std::iter::repeat_n(CARRY_WEIGHT, self.system.dimension()));
            weights.extend(std::iter::repeat_n(
                turn,
                1 + Group::turns(self.system.dimension()).len(),
            ));
        }
        Vector::from_values(weights)
    }

    /// The quaternion (a, b) of a group.
    fn quaternion(&self, group: &Group, y: &Vector) -> (f64, Vec3) {
        let first = group.first + self.system.dimension();
        let axes = Group::turns(self.system.dimension()).iter();
        let b = axes
            .enumerate()
            .fold(Vec3::ZERO, |b, (k, &axis)| b + axis * y[first + 1 + k]);
        (y[first], b)
    }

    /// The unknowns of the system at `y`: every shoulder of a conic moved with its triangle, then every point with its
    /// group.
    fn positions(&self, y: &Vector) -> Vector {
        let dimension = self.system.dimension();
        let mut x: Vec<f64> = y.values()[..self.system.unknowns()].to_vec();
        self.shoulders.carry(&mut x);
        for group in &self.groups {
            let (a, b) = self.quaternion(group, y);
            for &(column, v) in &group.points {
                let turned = Turned::of(a, b, v).by;
                for k in 0..dimension {
                    x[column + k] += y[group.first + k] + turned[k];
                }
            }
        }
        Vector::from_values(x)
    }

    /// The residuals of the system at `y`, then those of the lengths kept, with their derivatives by all unknowns.
    fn evaluate(&self, y: &Vector) -> (Vector, Matrix) {
        let dimension = self.system.dimension();
        let x = self.positions(y);
        let (r, own) = self.system.evaluate(&x);
        let rows = own.rows() + self.kept.len();
        let mut residuals = r.values().to_vec();
        let mut jacobian = Matrix::zeros(rows, self.unknowns);
        for row in 0..own.rows() {
            for column in 0..own.columns() {
                jacobian[(row, column)] = own[(row, column)];
            }
        }
        for (row, &(a, b, length)) in (own.rows()..).zip(&self.kept) {
            let (is, along) = quantity::length(way(&x, dimension, a, b));
            residuals.push(is - length);
            for k in 0..dimension {
                jacobian[(row, a + k)] = -along[k];
                jacobian[(row, b + k)] = along[k];
            }
        }
        for group in &self.groups {
            let (a, b) = self.quaternion(group, y);
            for &(column, v) in &group.points {
                let turned = Turned::of(a, b, v);
                let by_axes = Group::turns(dimension).iter().map(|&axis| turned.by_axis(axis));
                let by_turn: Vec<Vec3> = std::iter::once(turned.by_a()).chain(by_axes).collect();
                for row in 0..rows {
                    for k in 0..dimension {
                        let entry = jacobian[(row, column + k)];
                        jacobian[(row, group.first + k)] += entry;
                        for (i, d) in by_turn.iter().enumerate() {
                            jacobian[(row, group.first + dimension + i)] += entry * d[k];
                        }
                    }
                }
            }
        }
        // Last: the motions of the groups move every point as it is, a shoulder among them.
        self.shoulders.by_own(&mut jacobian, rows);
        (Vector::from_values(residuals), jacobian)
    }
}

/// The way R(q) v − v a place v moves by the rotation of the quaternion q = (a, b), with what its derivatives take.
struct Turned {
    a: f64,
    b: Vec3,
    v: Vec3,
    /// 1 / (a² + b²).
    k: f64,
    /// The way.
    by: Vec3,
}

impl Turned {
    /// # Preconditions
    /// q is not zero.
    fn of(a: f64, b: Vec3, v: Vec3) -> Turned {
        let k = 1.0 / (a * a + b.dot(b));
        let across = b.cross(v);
        let by = (across * a + b.cross(across)) * (2.0 * k);
        Turned { a, b, v, k, by }
    }

    /// The derivative of the way by a.
    fn by_a(&self) -> Vec3 {
        self.b.cross(self.v) * (2.0 * self.k) - self.by * (2.0 * self.a * self.k)
    }

    /// The derivative of the way by the component of b along the unit vector `axis`.
    fn by_axis(&self, axis: Vec3) -> Vec3 {
        let (e, b, v) = (axis, self.b, self.v);
        let turn = e.cross(v) * self.a + e.cross(b.cross(v)) + b.cross(e.cross(v));
        turn * (2.0 * self.k) - self.by * (2.0 * b.dot(e) * self.k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraint::{Constraint, GeometricConstraint as G, ValueConstraint as V};
    use crate::edit::SketchEdit;
    use crate::entity::SketchPoint;
    use crate::pattern::{LinearStep, PatternDirection, PatternSpec, Spacing, StepSpec, Steps};
    use crate::test_support::{arc, constrain, empty, entity, ground, line, named, point, sketch_name};

    #[test]
    fn a_quaternion_of_any_length_turns_a_place_and_its_derivatives_match_difference_quotients() {
        let (v, axis) = (Vec3::new(1.3, -0.4, 0.8), Vec3::new(0.6, -0.3, 0.7));
        let axis = axis.normalized().expect("a direction");
        for (angle, length) in [(0.0, 1.0), (0.7, 1.0), (2.5, 3.0), (3.1, 0.2)] {
            let (a, b) = (length * cos(angle / 2.0), axis * (length * sin(angle / 2.0)));
            let turned = Turned::of(a, b, v);
            let along = axis * v.dot(axis);
            let expected = along + (v - along) * cos(angle) + axis.cross(v) * sin(angle);
            assert!((v + turned.by - expected).length() < 1e-14, "by {angle}");
            let h = 1e-6;
            let quotient = |plus: Turned, minus: Turned| (plus.by - minus.by) * (0.5 / h);
            let by_a = quotient(Turned::of(a + h, b, v), Turned::of(a - h, b, v));
            assert!((turned.by_a() - by_a).length() < 1e-7 / length, "by {angle}");
            for e in [Vec3::X, Vec3::Y, Vec3::Z] {
                let by_axis = quotient(Turned::of(a, b + e * h, v), Turned::of(a, b - e * h, v));
                assert!((turned.by_axis(e) - by_axis).length() < 1e-7 / length, "by {angle}");
            }
        }
    }

    #[test]
    fn a_conic_vanishes_flat_on_the_other_side_of_its_chord_and_with_its_shoulder_beyond_its_triangle() {
        let mut s = empty();
        let [start, end, apex, shoulder] =
            [(0.0, 0.0), (10.0, 0.0), (4.0, 6.0), (4.5, 3.0)].map(|(x, y)| point(&mut s, x, y));
        let conic = ConicEntity {
            start,
            end,
            apex,
            shoulder,
        };
        let id = entity(&mut s, EntityGeometry::Conic(conic));
        let system = System::new(&s);
        let before = system.start();
        let sizes = Size::shape(&s.entity(id).geometry, id, &system);
        let vanishes = |moved: &[(SketchPointId, f64, f64)]| {
            let mut x = before.values().to_vec();
            for &(p, to_x, to_y) in moved {
                let column = system.point_column(p);
                (x[column], x[column + 1]) = (to_x, to_y);
            }
            let x = Vector::from_values(x);
            sizes
                .iter()
                .any(|size| matches!(size.fate(&before, &x, system.dimension()), Fate::Vanishes))
        };
        assert!(!vanishes(&[]));
        assert!(
            !vanishes(&[(apex, 9.0, 2.0), (shoulder, 6.0, 0.5)]),
            "another triangle, the same way round"
        );
        assert!(vanishes(&[(apex, 4.0, 0.0), (shoulder, 4.5, 0.0)]), "flat");
        assert!(
            vanishes(&[(apex, 4.0, -6.0), (shoulder, 4.5, -3.0)]),
            "the other side of the chord"
        );
        assert!(vanishes(&[(shoulder, 5.5, -3.0)]), "the shoulder through the chord");
        assert!(vanishes(&[(shoulder, 3.5, 9.0)]), "the shoulder beyond the apex");
        assert!(vanishes(&[(shoulder, 4.0, 6.0)]), "the shoulder on the apex");
        assert!(
            vanishes(&[(apex, 0.0, 0.0), (shoulder, 2.5, 0.0)]),
            "a leg without length"
        );
    }

    #[test]
    fn the_derivatives_by_the_motions_of_groups_match_difference_quotients() {
        for spatial in [false, true] {
            let mut s = match spatial {
                true => Sketch::new_spatial(sketch_name(), ground()),
                false => empty(),
            };
            let z = |z: f64| if spatial { z } else { 0.0 };
            let mut at = |x: f64, y: f64, h: f64| s.insert_point(Vec3::new(x, y, z(h))).0;
            let (a, b, c, d) = (
                at(0.0, 0.0, 1.0),
                at(4.0, 1.0, -2.0),
                at(9.0, -3.0, 0.5),
                at(12.0, 2.0, 3.0),
            );
            let (l, k) = (line(&mut s, a, b), line(&mut s, c, d));
            constrain(&mut s, Constraint::Geometric(G::Parallel { line_a: l, line_b: k }));
            let system = System::new(&s);
            let start = system.start();
            let shoulders = Shoulders::new(&s, &s, &system, &[]);
            let mut carried = Carried::new(&s, &system, &start, &shoulders);
            for line in [l, k] {
                carried.keep(&start, &Size::shape(&s.entity(line).geometry, line, &system));
            }
            assert_eq!((carried.groups.len(), carried.kept.len()), (2, 2));
            let mut y = carried.start(&start);
            assert_eq!(
                carried.positions(&y).values(),
                start.values(),
                "the groups stand still at the start"
            );
            for i in system.unknowns()..carried.unknowns {
                y[i] += 0.1 + 0.05 * (i % 5) as f64;
            }
            let (_, jacobian) = carried.evaluate(&y);
            let h = 1e-6;
            for i in 0..carried.unknowns {
                let shifted = |by: f64| {
                    let mut y = y.clone();
                    y[i] += by;
                    carried.evaluate(&y).0
                };
                let (plus, minus) = (shifted(h), shifted(-h));
                for row in 0..jacobian.rows() {
                    let quotient = (plus[row] - minus[row]) / (2.0 * h);
                    assert!((jacobian[(row, i)] - quotient).abs() < 1e-6 * (1.0 + quotient.abs()));
                }
            }
        }
    }

    #[test]
    fn a_free_arc_and_a_free_line_are_carried_in_their_shape() {
        let mut s = empty();
        let (c, a, m, b) = (
            point(&mut s, 0.0, 0.0),
            point(&mut s, 5.0, 0.0),
            point(&mut s, 0.0, 5.0),
            point(&mut s, -5.0, 0.0),
        );
        arc(&mut s, c, a, m, b);
        let (p, q) = (point(&mut s, 20.0, 0.0), point(&mut s, 30.0, 0.0));
        let (r, t) = (point(&mut s, 100.0, 50.0), point(&mut s, 100.0, 60.0));
        let (free, across) = (line(&mut s, p, q), line(&mut s, r, t));
        for point in [r, t] {
            constrain(&mut s, Constraint::Geometric(G::Fix { point }));
        }
        let far = point(&mut s, 300.0, -200.0);
        constrain(&mut s, Constraint::Geometric(G::Fix { point: far }));
        constrain(
            &mut s,
            Constraint::Geometric(G::PointOnCurve {
                point: far,
                curve: free,
            }),
        );
        constrain(
            &mut s,
            Constraint::Geometric(G::Parallel {
                line_a: free,
                line_b: across,
            }),
        );
        let system = System::new(&s);
        let (start, ones) = (system.start(), Vector::from_values(vec![1.0; system.unknowns()]));
        let shoulders = Shoulders::new(&s, &s, &system, &[]);
        let mut carried = Carried::new(&s, &system, &start, &shoulders);
        carried.keep(&start, &Size::shape(&s.entity(free).geometry, free, &system));
        let beside = moved_beside(&system, &carried.groups, &start);
        let found = carried.follow(&start, &beside, &ones, (1e-8, 1e-7)).expect("a way");
        let at = |p: SketchPointId| {
            let c = system.point_column(p);
            Vec3::new(found.x[c], found.x[c + 1], 0.0)
        };
        assert!((at(p).dist(at(q)) - 10.0).abs() < 1e-6, "{:?} {:?}", at(p), at(q));
        assert!(
            (at(p).x - 300.0).abs() < 1e-6,
            "the line runs through the far point, upright"
        );
        assert!(at(a).dist(Vec3::X * 5.0) < 1e-12, "what nothing asks to move stays");
    }

    /// A free line 10 long along x and a held line along x, with the angle between them dimensioned to `angle`.
    fn turned(angle: f64) -> (Sketch, [SketchPointId; 2]) {
        let mut s = empty();
        let (a, b) = (point(&mut s, 0.0, 5.0), point(&mut s, 10.0, 5.0));
        let (c, d) = (point(&mut s, 0.0, 0.0), point(&mut s, 30.0, 0.0));
        let (free, held) = (line(&mut s, a, b), line(&mut s, c, d));
        for point in [c, d] {
            constrain(&mut s, Constraint::Geometric(G::Fix { point }));
        }
        let turn = V::Angle {
            line_a: held,
            line_b: free,
            supplementary: false,
            value: angle,
        };
        constrain(&mut s, Constraint::Value(turn));
        (s, [a, b])
    }

    #[test]
    fn a_line_comes_out_short_down_to_the_share_and_keeps_its_length_below_it() {
        let length = |degrees: f64| {
            let (s, [a, b]) = turned(degrees.to_radians());
            let (solved, _) = s.edit(&[]).expect("solves");
            solved.point(a).position.dist(solved.point(b).position)
        };
        // The closest line at an angle is the projection of the line onto its new direction: 10 · cos(angle).
        for degrees in [30.0_f64, 60.0, 80.0, 84.0] {
            let projected = 10.0 * cos(degrees.to_radians());
            assert!(
                (length(degrees) - projected).abs() < 0.02,
                "{degrees}: {}",
                length(degrees)
            );
        }
        // From there on it would come out below a tenth and, from a right angle on, vanish: it is followed.
        for degrees in [85.0, 90.0, 120.0, 179.0] {
            assert!((length(degrees) - 10.0).abs() < 0.02, "{degrees}: {}", length(degrees));
        }
    }

    #[test]
    fn a_seed_that_is_followed_takes_its_instances_along() {
        for is_held in [false, true] {
            // A line at an angle of half a radian, repeated, then turned by more than a right angle; also with a line
            // of the user on the last instance, whose point there has unknowns by it.
            let (s, [a, b]) = turned(0.5);
            let (free, _) = s.entities().next().expect("the free line");
            let step = LinearStep {
                along: None,
                reverse: false,
                distance: 40.0,
            };
            let repeat = SketchEdit::AddPattern {
                seeds: vec![named(&s.entity(free).name)],
                layout: PatternSpec::Linear {
                    first: PatternDirection {
                        step: StepSpec::New(step),
                        spacing: Spacing::Step,
                        count: 3,
                    },
                    second: None,
                },
                skipped: Vec::new(),
            };
            let (mut s, _) = s.edit(&[repeat]).expect("solves");
            let of_last = |s: &Sketch, of: SketchPointId| {
                let steps = Steps::to((3, 1));
                let is_it = |p: &SketchPoint| p.instance.is_some_and(|i| i.of == of && i.steps == steps);
                s.points().find(|(_, p)| is_it(p)).expect("a point of the last").0
            };
            if is_held {
                let (start, end) = (of_last(&s, b), point(&mut s, 200.0, 90.0));
                line(&mut s, start, end);
            }
            let (_, angle) = s
                .constraints()
                .find(|(_, c)| is_angle(&c.constraint))
                .expect("the angle");
            let at = |s: &Sketch, p: SketchPointId| s.point(p).position;
            let length = at(&s, a).dist(at(&s, b));
            for degrees in [130.0_f64, 170.0] {
                let solved = s.set_value(&angle.name, degrees.to_radians()).expect("solves");
                let left = at(&solved, a).dist(at(&solved, b));
                assert!(
                    (left - length).abs() < 0.05,
                    "{left} of {length} are left at {degrees}, held: {is_held}"
                );
                let way = at(&solved, of_last(&solved, b)) - at(&solved, b);
                assert!((way - Vec3::X * 80.0).length() < 1e-6, "{way:?} at {degrees}");
            }
        }
    }

    fn is_angle(constraint: &Constraint<SketchPointId, EntityId>) -> bool {
        matches!(constraint, Constraint::Value(V::Angle { .. }))
    }

    /// What [`followed`] finds where the direct solve of `s` ends, the solution of that solve if there is one.
    fn beyond_the_direct(s: &Sketch) -> (Option<Vector>, Option<Vector>) {
        let system = System::new(s);
        let (start, ones) = (system.start(), Vector::from_values(vec![1.0; system.unknowns()]));
        let shoulders = Shoulders::new(s, s, &system, &[]);
        let evaluate = |x: &Vector| system.evaluate(x);
        let direct = GaussNewton::solve(evaluate, start.clone(), &start, &ones, 1e-8, 1e-7).ok();
        let direct = direct.map(|solution| solution.x);
        let found = followed(s, s, &system, &ones, &shoulders, direct.as_ref(), (1e-8, 1e-7));
        (direct, found.map(|solution| solution.x))
    }

    #[test]
    fn a_line_drawn_by_hand_nearly_across_what_it_is_made_keeps_its_length() {
        for off in [0.0, 0.5, -3.0] {
            let mut s = empty();
            let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, 100.0, off));
            let line = line(&mut s, a, b);
            constrain(&mut s, Constraint::Geometric(G::VerticalLine { line }));
            let (solved, _) = s.edit(&[]).expect("solves");
            let length = solved.point(a).position.dist(solved.point(b).position);
            assert!((length - 100.0).abs() < 0.2, "drawn {off} off: {length}");
        }
    }

    /// A rectangle from the origin with horizontal and vertical sides, its width dimensioned to `width`: the corners
    /// and the sides from the bottom one on, counterclockwise.
    fn rectangle(s: &mut Sketch, (x, y): (f64, f64), width: f64) -> ([SketchPointId; 4], [EntityId; 4]) {
        let corners = [(0.0, 0.0), (x, 0.0), (x, y), (0.0, y)].map(|(x, y)| point(s, x, y));
        let sides = [0, 1, 2, 3].map(|i| line(s, corners[i], corners[(i + 1) % 4]));
        for (i, line) in sides.into_iter().enumerate() {
            let along = match i % 2 {
                0 => G::HorizontalLine { line },
                _ => G::VerticalLine { line },
            };
            constrain(s, Constraint::Geometric(along));
        }
        let [a, b, ..] = corners;
        constrain(s, Constraint::Value(V::PointPointDistance { a, b, value: width }));
        (corners, sides)
    }

    #[test]
    fn what_becomes_short_with_what_it_hangs_on_is_taken_as_it_is() {
        let on = |s: &mut Sketch, point: SketchPointId, curve: EntityId| {
            constrain(s, Constraint::Geometric(G::PointOnCurve { point, curve }));
        };
        let stays = |s: &Sketch, what: &str| {
            let (direct, found) = beyond_the_direct(s);
            assert!(direct.is_some() && found.is_none(), "{what}: the direct solution stays");
        };
        // The width of a part goes from 100 to a tenth, a twentieth and a thousandth.
        for width in [50.0, 9.0, 5.0, 1.0, 0.1] {
            // The sides, whose lengths the constraints determine, and a free height.
            let mut s = empty();
            let (corners, _) = rectangle(&mut s, (100.0, 4.0), width);
            line(&mut s, corners[0], corners[2]);
            stays(&s, &format!("a diagonal with a free height, width {width}"));
            // Between the sides, with its ends on them: it could keep its length by standing at an angle.
            for tilt in [0.0, 0.5, 8.0] {
                let mut s = empty();
                let (_, [_, right, _, left]) = rectangle(&mut s, (100.0, 40.0), width);
                let (a, b) = (point(&mut s, 0.0, 20.0), point(&mut s, 100.0, 20.0 + tilt));
                line(&mut s, a, b);
                on(&mut s, a, left);
                on(&mut s, b, right);
                stays(&s, &format!("a line between the sides tilted by {tilt}, width {width}"));
            }
            // About a point of one side through a point of the other.
            let mut s = empty();
            let (_, [_, right, _, left]) = rectangle(&mut s, (100.0, 40.0), width);
            let (center, through) = (point(&mut s, 0.0, 20.0), point(&mut s, 100.0, 20.0));
            let round = crate::test_support::circle(&mut s, center, 100.0);
            on(&mut s, center, left);
            on(&mut s, through, right);
            on(&mut s, through, round);
            stays(&s, &format!("a circle from side to side, width {width}"));
            // An arc by its radius.
            let mut s = empty();
            let [c, a, m, b] =
                [(0.0, 0.0), (100.0, 0.0), (0.0, 100.0), (-100.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
            let circle = arc(&mut s, c, a, m, b);
            constrain(&mut s, Constraint::Value(V::Radius { circle, value: width }));
            stays(&s, &format!("an arc of the radius {width}"));
            // Two free lines in a row, the distance of their ends dimensioned; they stand across what they were below.
            if width < 1.0 {
                continue;
            }
            let mut s = empty();
            let [a, b, c] = [(0.0, 0.0), (50.0, 1.0), (100.0, 0.0)].map(|(x, y)| point(&mut s, x, y));
            line(&mut s, a, b);
            line(&mut s, b, c);
            constrain(
                &mut s,
                Constraint::Value(V::PointPointDistance { a, b: c, value: width }),
            );
            stays(&s, &format!("a flat chain, its ends {width} apart"));
        }
    }

    #[test]
    fn a_contradiction_is_not_followed_and_what_only_looks_like_one_is() {
        // Two lengths for one line.
        let mut s = empty();
        let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, 10.0, 0.0));
        line(&mut s, a, b);
        for value in [10.0, 12.0] {
            constrain(&mut s, Constraint::Value(V::PointPointDistance { a, b, value }));
        }
        let system = System::new(&s);
        let start = system.start();
        assert!(contradicts_itself(&s, &system, &start));
        // A dimensioned line perpendicular to a parallel one: at the start itself neither can change.
        let mut s = empty();
        let [a, b, c, d] = [(0.0, 0.0), (10.0, 0.0), (0.0, 5.0), (20.0, 5.0)].map(|(x, y)| point(&mut s, x, y));
        let (line_a, line_b) = (line(&mut s, a, b), line(&mut s, c, d));
        for (a, b, value) in [(a, b, 10.0), (c, d, 20.0)] {
            constrain(&mut s, Constraint::Value(V::PointPointDistance { a, b, value }));
        }
        constrain(&mut s, Constraint::Geometric(G::Perpendicular { line_a, line_b }));
        let system = System::new(&s);
        let start = system.start();
        let (residuals, at_start) = system.evaluate(&start);
        assert!(
            is_contradiction(&residuals, &at_start),
            "at the start it looks like one"
        );
        assert!(!contradicts_itself(&s, &system, &start));
        let (direct, found) = beyond_the_direct(&s);
        assert!(direct.is_none() && found.is_some());
    }

    #[test]
    fn a_size_is_free_along_its_direction_only_where_nothing_holds_it_there() {
        // A line from (0, 0) to (0.1, 8), its extent in x dimensioned: with its direction it has its length. Held
        // vertical it may have any.
        for (is_dimensioned, x) in [(true, 0.1), (false, 0.0)] {
            let mut s = empty();
            let (a, b) = (point(&mut s, 0.0, 0.0), point(&mut s, x, 8.0));
            let line = line(&mut s, a, b);
            constrain(
                &mut s,
                match is_dimensioned {
                    true => Constraint::Value(V::HorizontalDistance { a, b, value: x }),
                    false => Constraint::Geometric(G::VerticalLine { line }),
                },
            );
            let system = System::new(&s);
            let start = system.start();
            let (a, b) = (system.point_column(a), system.point_column(b));
            let along = way(&start, 2, a, b).normalized().expect("a line");
            assert_eq!(
                free_along(&system, &start, &[Rest { points: (a, b), along }]),
                [!is_dimensioned]
            );
        }
    }

    #[test]
    fn little_is_left_of_a_size_that_turned_across_or_collapsed() {
        let vector = |values: [f64; 4]| Vector::from_values(values.to_vec());
        let fate = |was: (f64, f64), is: (f64, f64)| {
            let at = |(x, y): (f64, f64)| vector([3.0, 4.0, 3.0 + x, 4.0 + y]);
            Size::Distance(0, 2).fate(&at(was), &at(is), 2)
        };
        let dwindles = |was, is| matches!(fate(was, is), Fate::Dwindles(_));
        assert_eq!(fate((100.0, 0.0), (0.0, 0.0)), Fate::Vanishes);
        assert!(dwindles((100.0, 0.5), (0.0, 0.5)), "turned across what it was");
        assert!(dwindles((100.0, 0.0), (0.02, 0.0)), "collapsed where it was");
        // What the closest solution leaves of a line turned by an angle, on both sides of arccos(1/10) = 84.26°.
        for (degrees, is_little) in [(80.0_f64, false), (84.0, false), (84.5, true), (89.0, true)] {
            let (s, c) = (sin(degrees.to_radians()), cos(degrees.to_radians()));
            assert_eq!(
                dwindles((100.0, 0.0), (100.0 * c * c, 100.0 * c * s)),
                is_little,
                "{degrees}"
            );
        }
        assert_eq!(fate((100.0, 0.0), (5.0, 0.0)), Fate::Stays, "short, but not turned");
        assert_eq!(fate((100.0, 0.0), (0.0, 11.0)), Fate::Stays, "turned, but not short");
        assert_eq!(fate((0.0, 0.0), (0.0, 0.0)), Fate::Stays, "it had no size");
        // A radius has no direction, so it vanishes where nothing is left of it, or less.
        let radius = |is: f64| Size::Radius(0).fate(&vector([9.0; 4]), &vector([is; 4]), 2);
        assert_eq!(
            [radius(0.1), radius(0.0), radius(-3.0)],
            [Fate::Stays, Fate::Vanishes, Fate::Vanishes]
        );
    }
}
