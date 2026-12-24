//! Solving a sketch: Gauss-Newton with minimal norm from the numerics on the system of the sketch, weights for what is
//! dragged, and the diagnosis of a failed solve.
//!
//! The method seeks the solution closest to an anchor in a weighted norm: a sketch is usually underdetermined while
//! it is drawn, and this moves the geometry least, so nothing jumps. The solve starts from the stored state. Without
//! a drag the anchor is the stored state itself; in a drag it is the stored state with what is dragged (a point, the
//! points of an entity, the radius of a circle) at its target with the weight [`DRAG_WEIGHT`], and the rest follows
//! it. The dragged unknowns are not put at their targets as the start: from the stored state the solver slides along
//! the solutions towards the targets (see [`GaussNewton::solve`]), so a drag the constraints forbid moves nothing, and
//! a drag that repeats many solves does not accumulate their errors.
//!
//! The sketch shares [`CONSTRAINT_RESOLUTION`], [`CONSTRAINT_TARGET`] and [`DRAG_WEIGHT`] with the other systems
//! of constraints. A solve with integrated lengths aims at [`SKETCH_METRIC_TARGET`], also within that resolution.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_naming::Name;
use pm_numerics::{
    ANGULAR_RESOLUTION, CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, Comparison, DRAG_WEIGHT, GaussNewton,
    GaussNewtonResult, LINEAR_RESOLUTION, Matrix, SKETCH_METRIC_TARGET, Vec3, Vector, classify, compare_exact,
    equal_exact,
};
use pm_trace::{Module, Span, Trace};

use crate::analysis::{analyze, conflicts, worst};
use crate::constraint::{Constraint, ValueConstraint};
use crate::cut_corner::CutCorner;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::followed::{contradicts_itself, followed};
use crate::id::{EntityId, SketchPointId};
use crate::pattern::PatternLayout;
use crate::quantity::turn_through;
use crate::runs_on::{Among, Hinge, Turning};
use crate::sketch::{Sketch, SketchSpace};
use crate::system::System;

/// A solved sketch with its system and the Jacobian at the solution, for the analysis.
pub(crate) struct Solved {
    pub(crate) sketch: Sketch,
    pub(crate) system: System,
    pub(crate) jacobian: Matrix,
}

impl Solved {
    /// The sketch with its analysis.
    ///
    /// # Cost
    /// That of [`analyze`].
    pub(crate) fn analyzed(self) -> Sketch {
        let analysis = analyze(&self.sketch, &self.system, &self.jacobian);
        let mut sketch = self.sketch;
        sketch.set_analysis(analysis);
        sketch
    }
}

/// Whether a failed solve looks for contradicting constraints (a QR decomposition) or only names the worst one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Diagnosis {
    /// Report contradicting constraints as [`SketchError::Overconstrained`] where there are some.
    Conflicts,
    /// Report only [`SketchError::NotConverged`]: dragging runs many times per second and adds no constraint.
    Worst,
}

/// What a drag pulls towards a target: a point to a position, or the radius of a circle to a length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DragPull {
    /// A point to a position (in a planar sketch its z discarded).
    Point {
        /// The point.
        point: SketchPointId,
        /// Where it is pulled.
        target: Vec3,
    },
    /// The radius of a circle to a length.
    Radius {
        /// The circle.
        circle: EntityId,
        /// The radius it is pulled to.
        target: f64,
    },
}

/// Solves `sketch` from its stored state; a fixed point stays where it is in `before` (see [`System::new`]). The
/// solution is the one closest to the stored state with what `drag` pulls at its target, weighted with
/// [`DRAG_WEIGHT`]. Without a drag, where the solver finds no such solution or one in which an entity of the user
/// vanishes, the solution is followed from the stored state instead ([`followed`]).
///
/// A solution may turn something over against `before`: a curve leaves another one to another side ([`Sketch::hinges`],
/// not asked in a drag), or a segment of a corner that was cut lies on the other side of the sharp corner, or its cut
/// is gone ([`Sketch::overturned_corners`]). Then, and without a drag also where nothing was found, the solve starts
/// again from one start after the other ([`Again::ALL`]) until nothing is turned over. The solution that turns the
/// fewest over is taken, of equal ones the first. As long as nothing was found, a start is left out where the
/// constraints contradict each other there ([`contradicts_itself`]); a solution shows that they do not.
///
/// Done as soon as every residual is below the constraint target; a solve that ends above it but within the sketch
/// resolution is still solved. Without a drag, a stored state whose residuals are within the sketch resolution itself
/// is the solution where the solve does not reach the target from it: a sketch that was solved as well as it can be
/// stays where it is, however often it is solved.
///
/// The radius of a circle is an unknown that may pass 0, e.g. where a line that touches the circle is dragged across
/// its centre. The solution is then the circle of the size of that radius, touched from the other side ([`solved`]).
///
/// # Errors
/// [`SketchError::Degenerate`] with a circle whose radius comes out below 0 and whose size does not fulfil the
/// constraints, e.g. a difference of radii;
/// [`SketchError::Lost`] with the copies on other turns of a Surface Sketch whose Faces no longer go around;
/// [`SketchError::Overconstrained`] with the contradicting constraints, if `diagnosis` asks for it and there are
/// some; otherwise [`SketchError::NotConverged`] with the constraint of the largest residual.
///
/// # Cost
/// Per step of Gauss-Newton one evaluation of the system per shrinking and O(m²·n + m³); where the solution has to be
/// followed, the cost of [`followed`] more; for a failure with [`Diagnosis::Conflicts`] one QR decomposition more.
/// That of [`Sketch::overturned_corners`] and, without a drag, of [`Sketch::hinges`]; where something was turned over
/// all of it once more per start; of a start that is left out, that of [`contradicts_itself`] alone.
pub(crate) fn solve(
    sketch: &Sketch,
    before: &Sketch,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    let turned_over_in = |sketch: &Sketch| TurnedOver {
        moved: match drag {
            [] => sketch.hinges(before, Among::Moved),
            _ => Vec::new(),
        },
        corners: sketch.overturned_corners(before),
    };
    let first = match solve_from(sketch, before, drag, diagnosis) {
        Ok(solved) => {
            let turned_over = turned_over_in(&solved.sketch);
            if turned_over.count() == 0 {
                return Ok(solved);
            }
            Ok((solved, turned_over))
        }
        Err(error) if drag.is_empty() && !sketch.hinges(before, Among::Moved).is_empty() => Err(error),
        Err(error) => return Err(error),
    };
    let hinges = match drag {
        [] => {
            let found = first.as_ref().map_or(sketch, |(solved, _)| &solved.sketch);
            found.hinges(before, Among::All)
        }
        _ => Vec::new(),
    };
    // The best solution with what it turned over, and the start it was found from.
    let mut best = first;
    let mut best_start = sketch.pulled(drag);
    for again in Again::ALL {
        let start = match (again, &best) {
            (Again::Turned(_), _) if hinges.is_empty() => None,
            (Again::Turned(turning), _) => sketch.turned(before, &hinges, turning),
            (_, Err(_)) => None,
            (_, Ok((_, turned_over))) if turned_over.corners.is_empty() => None,
            (Again::CutFromItsStart, Ok((solved, turned_over))) => {
                Some(best_start.cut_anew(before, &solved.sketch, &turned_over.corners))
            }
            (Again::CutFromTheSolution, Ok((solved, turned_over))) => {
                Some(solved.sketch.cut_anew(before, &solved.sketch, &turned_over.corners))
            }
        };
        let Some(start) = start else {
            continue;
        };
        if best.is_err() && is_hopeless(&start, before) {
            continue;
        }
        let Ok(solved) = solve_from(&start, before, drag, Diagnosis::Worst) else {
            continue;
        };
        let turned_over = turned_over_in(&solved.sketch);
        let count = turned_over.count();
        // No solution is worse than one with whatever it turned over.
        if best.as_ref().map_or(true, |(_, fewest)| count < fewest.count()) {
            (best, best_start) = (Ok((solved, turned_over)), start);
        }
        if count == 0 {
            break;
        }
    }
    best.map(|(solved, _)| solved)
}

/// What a solution turned over against the sketch before the change.
struct TurnedOver {
    /// The hinges at which a curve moved.
    moved: Vec<Hinge>,
    /// The corners that were cut and are not on the side they were.
    corners: Vec<CutCorner>,
}

impl TurnedOver {
    /// The hinges at which a curve leaves the other one to another side.
    fn flips(&self) -> usize {
        self.moved.iter().filter(|hinge| hinge.has_flipped).count()
    }

    /// How much is turned over: a corner counts as a curve on another side does.
    fn count(&self) -> usize {
        self.flips() + self.corners.len()
    }
}

/// From where a solve starts again where its solution turned something over, or there is none.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Again {
    /// From the stored state with what hangs on a curve that changed its side turned along ([`Sketch::turned`]).
    Turned(Turning),
    /// From where the best solution so far was found from, with the corners it turned over cut anew
    /// ([`Sketch::cut_anew`]): the far ends of their segments are where the change found them.
    CutFromItsStart,
    /// From the best solution so far, with the corners it turned over cut anew.
    CutFromTheSolution,
}

impl Again {
    /// Every one, in the order they are tried. The corners come last: what hangs on a curve turns along with the
    /// corners in it, and a corner still turned over after that is cut anew where the turned solution has it.
    const ALL: [Again; 6] = {
        let [on_the_model, along, gave_way, turned_more] = Turning::ALL;
        [
            Again::Turned(on_the_model),
            Again::Turned(along),
            Again::Turned(gave_way),
            Again::Turned(turned_more),
            Again::CutFromItsStart,
            Again::CutFromTheSolution,
        ]
    };
}

/// Whether the constraints of `sketch` contradict each other in its stored state ([`contradicts_itself`]), so that no
/// solve finds a solution from there.
///
/// # Cost
/// That of the system and of [`contradicts_itself`].
fn is_hopeless(sketch: &Sketch, before: &Sketch) -> bool {
    let system = System::with_pulled(sketch, before, &[]);
    contradicts_itself(sketch, &system, &system.start())
}

/// Solves `sketch` from its stored state as [`solve`] says, without a second start for what was turned over.
///
/// The opening angle of an arc in the plane is measured in the sense in which the arc runs as signs are taken
/// ([`System::new`]), and the instances of a pattern about a centre lie in the sense of the arc of its step. The
/// solution may have the arc run the other way, as its middle came to lie on the other part of the circle. Then the
/// sketch is solved with the signs of that solution:
/// - An opening angle is that of the rest of the circle there ([`Sketch::opening_not_held`]), so the solution does not
///   hold it: from the stored state, else from the solution.
/// - Of a step the arc lies well, and only the instances do not lie on it ([`Sketch::step_run_back`]): from the
///   solution, else from the stored state.
///
/// # Errors
/// Those of [`solve`]; [`SketchError::NotConverged`] with the opening angle or the step where the arc runs against the
/// signs in all of these.
///
/// # Cost
/// That of [`solve`], without its second start; where an arc runs against the signs up to twice more.
fn solve_from(
    sketch: &Sketch,
    before: &Sketch,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    let first = solve_with_signs(sketch, before, drag, diagnosis)?;
    let (against, starts) = if let Some(opening) = first.sketch.opening_not_held() {
        (opening, [sketch, &first.sketch])
    } else if let Some(step) = first.sketch.step_run_back(before) {
        (step, [&first.sketch, sketch])
    } else {
        return Ok(first);
    };
    let holding = starts.into_iter().find_map(|start| {
        let second = solve_with_signs(start, &first.sketch, drag, Diagnosis::Worst).ok()?;
        let holds = second.sketch.opening_not_held().is_none() && second.sketch.step_run_back(&first.sketch).is_none();
        holds.then_some(second)
    });
    holding.ok_or_else(|| SketchError::NotConverged(Some(against.clone())))
}

/// Solves `sketch` from its stored state with the signs of `before`, whether or not the opening angles hold on the arcs
/// as they come to lie ([`solve_from`]).
///
/// # Errors
/// Those of [`solve`].
///
/// # Cost
/// That of [`solve`], without its second start.
fn solve_with_signs(
    sketch: &Sketch,
    before: &Sketch,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    Trace::span(Span::SketchSolve, Module::Sketch, || {
        sketch.refuse_lost_copies()?;
        let pulled: Vec<SketchPointId> = drag
            .iter()
            .filter_map(|pull| match pull {
                DragPull::Point { point, .. } => Some(*point),
                DragPull::Radius { .. } => None,
            })
            .collect();
        let system = System::with_pulled(sketch, before, &pulled);
        let n = system.unknowns();
        let start = system.start();
        let mut anchor = start.clone();
        let mut weights = Vector::from_values(vec![1.0; n]);
        for pull in drag {
            match *pull {
                DragPull::Point { point, target } => {
                    let c = system.point_column(point);
                    for k in 0..system.dimension() {
                        anchor[c + k] = target[k];
                        weights[c + k] = DRAG_WEIGHT;
                    }
                }
                DragPull::Radius { circle, target } => {
                    let c = system
                        .radius_column(circle)
                        .expect("a pull on a radius pulls a circle, which has a radius among the unknowns");
                    anchor[c] = target;
                    weights[c] = DRAG_WEIGHT;
                }
            }
        }
        if system.rows() == 0 {
            let (_, jacobian) = system.evaluate(&anchor);
            return Ok(Solved {
                sketch: written(sketch, before, &system, &anchor),
                system,
                jacobian,
            });
        }
        let target = match system.measures_lengths() {
            true => SKETCH_METRIC_TARGET,
            false => CONSTRAINT_TARGET,
        };
        // Gauss-Newton accepts a step only if it makes the largest residual smaller, so the iterate it ends on is the
        // evaluation with the smallest largest residual, the first of equal ones. Keeping that evaluation gives the
        // state at which a failure is diagnosed.
        let mut best: Option<(f64, Vector, Matrix)> = None;
        let mut result = GaussNewton::solve(
            |x| {
                let (r, j) = system.evaluate(x);
                let norm = r.max_abs();
                if best.as_ref().is_none_or(|(b, _, _)| {
                    compare_exact(
                        norm,
                        *b,
                        "the largest residuals of the evaluations, of which the solver keeps the smallest: a tie keeps \
                         the first, as the solver does",
                    ) == Ordering::Less
                }) {
                    best = Some((norm, r.clone(), j.clone()));
                }
                (r, j)
            },
            start.clone(),
            &anchor,
            &weights,
            target,
            CONSTRAINT_RESOLUTION,
        );
        let is_reached = result.as_ref().is_ok_and(|solution| {
            compare_exact(
                solution.residual,
                target,
                "the largest residual of a solution against the target of its solve, as the solver compares them",
            ) == Ordering::Less
        });
        if drag.is_empty() && !is_reached {
            let (residuals, jacobian) = system.evaluate(&start);
            let residual = residuals.max_abs();
            if is_met(residual) {
                let there = GaussNewtonResult {
                    x: start,
                    jacobian,
                    residual,
                };
                return solved(sketch, before, system, there, &pulled);
            }
        }
        if drag.is_empty() {
            let direct = result.as_ref().ok().map(|solution| &solution.x);
            let bounds = (target, CONSTRAINT_RESOLUTION);
            if let Some(followed) = followed(sketch, &system, &start, &weights, direct, bounds) {
                result = Ok(followed);
            }
        }
        match result {
            Ok(solution) => solved(sketch, before, system, solution, &pulled),
            Err(_) => {
                let (_, residuals, jacobian) = best.expect("the solver evaluates the start before it can fail");
                if diagnosis == Diagnosis::Conflicts {
                    if let Some(arc) = system.arc_beyond_diameter(sketch) {
                        return Err(SketchError::ArcDiameterTooSmall(sketch.entity(arc).name.clone()));
                    }
                    let conflicting = conflicts(sketch, &system, &residuals, &jacobian);
                    if !conflicting.is_empty() {
                        return Err(SketchError::Overconstrained(conflicting));
                    }
                }
                Err(SketchError::NotConverged(worst(sketch, &system, &residuals)))
            }
        }
    })
}

/// The solved sketch of `solution`, which `system` has for `sketch`; `pulled` are the points a drag pulls.
///
/// A radius below 0 is written by its size. The conditions a circle is in hold for that one as well where they name
/// the side it lies on, e.g. a tangency, once the side is taken from the solution instead of the sketch before. So the
/// system of the sketch as solved replaces `system` then, and is asked whether it holds there.
///
/// # Errors
/// [`SketchError::Degenerate`] with the first circle of a radius below 0 where it does not.
///
/// # Cost
/// O(what changed); with a radius below 0 the system is built and evaluated once more.
fn solved(
    sketch: &Sketch,
    before: &Sketch,
    system: System,
    solution: GaussNewtonResult,
    pulled: &[SketchPointId],
) -> Result<Solved, SketchError> {
    let out = written(sketch, before, &system, &solution.x);
    let below = system.radius_columns().find(|&(_, c)| {
        compare_exact(
            solution.x[c],
            0.0,
            "the sign of an unknown as it is: the size that is written differs from it only below 0",
        ) == Ordering::Less
    });
    let Some((circle, _)) = below else {
        return Ok(Solved {
            sketch: out,
            system,
            jacobian: solution.jacobian,
        });
    };
    let system = System::with_pulled(&out, &out, pulled);
    let (residuals, jacobian) = system.evaluate(&system.start());
    match is_met(residuals.max_abs()) {
        true => Ok(Solved {
            sketch: out,
            system,
            jacobian,
        }),
        false => Err(SketchError::Degenerate(sketch.entity(circle).name.clone())),
    }
}

/// Whether the largest residual is that of a solution: not above the one a solve accepts ([`CONSTRAINT_RESOLUTION`]).
fn is_met(largest: f64) -> bool {
    compare_exact(
        largest,
        CONSTRAINT_RESOLUTION,
        "the largest residual against the one a solve accepts",
    ) != Ordering::Greater
}

/// `sketch` with the solved positions and the sizes of the solved radii of `x`, and the points of instances that have
/// no unknown where these put them, by the signs of `before` as the system has them; only what changed is written, so
/// that unchanged leaves stay shared with the previous version.
fn written(sketch: &Sketch, before: &Sketch, system: &System, x: &Vector) -> Sketch {
    let mut out = sketch.clone();
    for (id, c) in system.point_columns() {
        let z = match system.dimension() {
            2 => 0.0,
            _ => x[c + 2],
        };
        let p = Vec3::new(x[c], x[c + 1], z);
        if !equal_exact(
            &out.point(id).position,
            &p,
            "a position against the copy taken before the solve: moved or not",
        ) {
            out.set_position(id, p);
        }
    }
    for (id, c) in system.radius_columns() {
        let radius = x[c].abs();
        if let EntityGeometry::Circle(circle) = &out.entity(id).geometry
            && compare_exact(
                circle.radius,
                radius,
                "the stored radius against the solved one: only a changed number is written, an unchanged one keeps \
                 the leaf shared",
            ) != Ordering::Equal
        {
            out.set_radius(id, radius);
        }
    }
    out.place_images(system.followers(), before);
    out
}

impl Sketch {
    /// The angle by which an arc in the plane turns from its start through its middle to its end, with the sense it
    /// runs in ([`turn_through`]), its points where `positions` has them, one it does not have as it stands here.
    fn turn_of(&self, arc: EntityId, positions: &Sketch) -> f64 {
        let arc = self.entity(arc).geometry.arc();
        let at = |p: SketchPointId| positions.try_point(p).unwrap_or(self.point(p)).position.xy();
        let [start, middle, end] = [arc.start, arc.mid, arc.end].map(|p| at(p) - at(arc.center));
        turn_through(start, middle, end)
    }

    /// The first opening angle of an arc in the plane that is the one of the rest of the circle: the arc through its
    /// middle opens by a full turn less the value of the dimension.
    ///
    /// # Cost
    /// O(constraints).
    fn opening_not_held(&self) -> Option<&Name> {
        if self.space() == SketchSpace::Spatial {
            return None;
        }
        self.constraints().find_map(|(_, held)| {
            let Constraint::Value(ValueConstraint::ArcAngle { arc, value }) = held.constraint else {
                return None;
            };
            let opening = self.turn_of(arc, self).abs();
            let is_the_rest = compare_exact(
                (opening - value).abs(),
                (opening - (TAU - value)).abs(),
                "which of the two arcs with these ends the solved one is: they differ by far more than the solve \
                 leaves open but at half a turn, where the dimension holds on both",
            ) == Ordering::Greater;
            is_the_rest.then_some(&held.name)
        })
    }

    /// The first step of a pattern about a centre whose arc runs the other way than in `signs`, from where the sense of
    /// its instances was taken ([`Sketch::instance_motion`]).
    ///
    /// # Cost
    /// O(patterns).
    fn step_run_back(&self, signs: &Sketch) -> Option<&Name> {
        let steps = self.patterns().filter_map(|(_, pattern)| match &pattern.layout {
            PatternLayout::Circular { turn, .. } => turn.as_ref().map(|turn| turn.step),
            PatternLayout::Linear { .. } => None,
        });
        let mut run_back = steps.filter(|&step| {
            match [self, signs].map(|positions| classify(self.turn_of(step, positions), ANGULAR_RESOLUTION)) {
                [Comparison::Less, Comparison::Greater] | [Comparison::Greater, Comparison::Less] => true,
                [Comparison::Less, Comparison::Less] | [Comparison::Greater, Comparison::Greater] => false,
                // An arc that opens by nothing runs in neither sense.
                [Comparison::Within, _] | [_, Comparison::Within] => false,
            }
        });
        run_back.next().map(|step| &self.entity(step).name)
    }

    /// This sketch with what `drag` pulls at its target, and nothing else moved.
    fn pulled(&self, drag: &[DragPull]) -> Sketch {
        let mut pulled = self.clone();
        for pull in drag {
            match *pull {
                DragPull::Point { point, target } => pulled.set_position(point, target),
                DragPull::Radius { circle, target } => pulled.set_radius(circle, target),
            }
        }
        pulled
    }

    /// Solves every constraint from the stored state as the start and returns the sketch with the solved coordinates
    /// and radii. The analysis stays that of the last structural change. The sketch feature solves at every
    /// regeneration through [`Sketch::with_derived`], which is this solve for a sketch without derivations: because the
    /// stored state is the start and the solver is deterministic, a sketch solved while it was edited comes out the
    /// same.
    ///
    /// # Errors
    /// [`SketchError::Overconstrained`] if constraints contradict each other, [`SketchError::NotConverged`] if the
    /// solver finds no solution for another reason.
    ///
    /// # Cost
    /// See the solver: per step O(m²·n + m³) for m equations and n unknowns.
    pub fn solve(&self) -> Result<Sketch, SketchError> {
        solve(self, self, &[], Diagnosis::Conflicts).map(|s| s.sketch)
    }

    /// Pulls the point towards `target` (its z discarded) and solves, without analysis: the point is anchored at the
    /// target with a high weight, the rest at where it is, and the solution is the one closest to these anchors; where
    /// that loses something, e.g. turns a rounded corner over, the one of a pointer that went there slowly
    /// ([`Sketch::dragged`]). For dragging with the mouse, called many times per second; the result is for display, and
    /// the end of a drag enters the history as one step (see [`Sketch::edit`] with no edits, which solves and
    /// analyses).
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if `point` is no point of this sketch;
    /// [`SketchError::NotConverged`] if the solver finds no solution.
    ///
    /// # Cost
    /// As [`Sketch::solve`], without a decomposition for the analysis; where something is lost, a solve per part of the
    /// way of the pointer more, 16 as a rule.
    pub fn drag(&self, point: &Name, target: Vec3) -> Result<Sketch, SketchError> {
        let p = self.point_id(point)?;
        self.drag_pulls(&[DragPull::Point { point: p, target }])
    }

    /// Pulls what `pulls` names towards its targets and solves, without analysis, as [`Sketch::drag`] does for one
    /// point. Fills a gap: an entity is dragged by pulling several unknowns (see [`Sketch::entity_pulls`]).
    ///
    /// # Preconditions
    /// The points and circles of `pulls` exist in this sketch.
    ///
    /// # Errors
    /// [`SketchError::NotConverged`] if the solver finds no solution.
    ///
    /// # Cost
    /// As [`Sketch::drag`].
    pub fn drag_pulls(&self, pulls: &[DragPull]) -> Result<Sketch, SketchError> {
        self.dragged(pulls)
    }

    /// What dragging an entity of this sketch from `grab` to `target` pulls, taken on the sketch as it was before the
    /// drag (this one), so that every step of the drag pulls from the same start: a line, an ellipse, an arc of one and
    /// a spline move along with the pointer (all their points by `target` − `grab`); a circle keeps its centre and
    /// takes the radius out to the pointer; an arc keeps its centre and puts its points on the radius out to the
    /// pointer; a point entity follows the pointer.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if `entity` is no entity of this sketch.
    ///
    /// # Cost
    /// O(1).
    pub fn entity_pulls(&self, entity: &Name, grab: Vec3, target: Vec3) -> Result<Vec<DragPull>, SketchError> {
        let e = self.entity_id(entity)?;
        let at = |p: SketchPointId| self.point(p).position;
        let pull = |point: SketchPointId, target: Vec3| DragPull::Point { point, target };
        Ok(match &self.entity(e).geometry {
            EntityGeometry::Point(p) => vec![pull(p.point, self.placed(target))],
            EntityGeometry::Line(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                let shift = self.placed(target - grab);
                let geometry = &self.entity(e).geometry;
                geometry.points().into_iter().map(|p| pull(p, at(p) + shift)).collect()
            }
            EntityGeometry::Circle(c) => vec![
                pull(c.center, at(c.center)),
                DragPull::Radius {
                    circle: e,
                    target: self.placed(target).dist(at(c.center)),
                },
            ],
            EntityGeometry::Arc(a) => {
                let center = at(a.center);
                let radius = self.placed(target).dist(center);
                // A point within the linear resolution of the centre has no direction to the radius: it stays.
                let onto = |p: SketchPointId| {
                    let d = at(p) - center;
                    pull(
                        p,
                        if at(p).coincides(center, LINEAR_RESOLUTION) {
                            at(p)
                        } else {
                            center + d * (radius / d.length())
                        },
                    )
                };
                vec![pull(a.center, center), onto(a.start), onto(a.mid), onto(a.end)]
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraint::{Constraint, GeometricConstraint};
    use crate::edit::SketchEdit;
    use crate::test_support::{circle, constrain, empty, line, named, point};

    #[test]
    fn a_solved_sketch_stays_where_it_is_however_often_it_is_solved() {
        // A rounded corner whose sharp corner and the middle of whose arc are mirrored about a line through the far end
        // of one side: the corner has to become straight, where both come to lie on each other. There a residual
        // within the resolution leaves the places open by its square root, and a further solve would go on from them.
        for height in [5.0, 10.0, 20.0] {
            let mut s = empty();
            let places = [(-48.0, -6.0), (0.0, 0.0), (38.0, height), (33.0, 4.0)];
            let [far, corner, end, other] = places.map(|(x, y)| point(&mut s, x, y));
            line(&mut s, far, corner);
            line(&mut s, corner, end);
            let axis = line(&mut s, far, other);
            let name = |s: &Sketch, p: SketchPointId| s.point(p).name.clone();
            let fillet = SketchEdit::Fillet {
                corner: named(&name(&s, corner)),
                radius: 35.0,
            };
            let (s, _) = s.edit(&[fillet]).expect("it fits");
            let round = s.entities().find_map(|(_, e)| match &e.geometry {
                EntityGeometry::Arc(arc) => Some(arc.mid),
                _ => None,
            });
            let mirrored = Constraint::Geometric(GeometricConstraint::Symmetric {
                a: named(&name(&s, corner)),
                b: named(&name(&s, round.expect("the round"))),
                line: named(&s.entity(axis).name),
            });
            let (solved, _) = s
                .edit(&[SketchEdit::AddConstraint { constraint: mirrored }])
                .expect("a straight corner");
            let places = |s: &Sketch| s.points().map(|(_, p)| p.position).collect::<Vec<_>>();
            let mut again = solved.clone();
            for _ in 0..5 {
                again = again.edit(&[]).expect("it is solved").0;
                assert_eq!(places(&again), places(&solved), "height {height}");
            }
        }
    }

    #[test]
    fn a_radius_below_zero_is_refused_where_no_circle_of_its_size_fulfils_the_constraints() {
        // A circle through a point 5 from its centre, and a solution as no solve finds it: 7 below zero.
        let mut s = empty();
        let (center, rim) = (point(&mut s, 0.0, 0.0), point(&mut s, 5.0, 0.0));
        let ring = circle(&mut s, center, 5.0);
        let on = GeometricConstraint::PointOnCurve {
            point: rim,
            curve: ring,
        };
        constrain(&mut s, Constraint::Geometric(on));
        let at = |radius: f64| {
            let system = System::new(&s, &s);
            let mut x = system.start();
            x[system.radius_column(ring).expect("a circle has a radius")] = radius;
            let (residuals, jacobian) = system.evaluate(&x);
            let residual = residuals.max_abs();
            solved(&s, &s, system, GaussNewtonResult { x, jacobian, residual }, &[])
        };
        assert_eq!(
            at(-7.0).err(),
            Some(SketchError::Degenerate(s.entity(ring).name.clone()))
        );
        let written = at(-5.0).expect("the circle of radius 5 runs through the point").sketch;
        assert_eq!(written.content(), s.content());
    }
}
