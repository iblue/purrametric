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
//! The geometry moves least with one exception: the shoulder of a conic goes with its triangle ([`Shoulders`]), so that
//! a conic keeps its fullness where nothing else changes it. Where something does, the solution is sought once more
//! from there with the shoulders wanted where they came to lie, so that the triangles stay.
//!
//! The sketch shares [`CONSTRAINT_RESOLUTION`], [`CONSTRAINT_TARGET`] and [`DRAG_WEIGHT`] with the other systems
//! of constraints. A solve with integrated lengths aims at [`SKETCH_METRIC_TARGET`], also within that resolution.

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::f64::consts::TAU;

use pm_naming::Name;
use pm_numerics::{
    CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, Comparison, DRAG_WEIGHT, GaussNewton, GaussNewtonResult,
    LINEAR_RESOLUTION, Matrix, SKETCH_METRIC_TARGET, SolveError, Vec3, Vector, classify, compare_exact, equal_exact,
};
use pm_trace::{Module, Span, Trace};

use crate::analysis::{analyze, conflicts, worst};
use crate::before::Before;
use crate::conics_put_back::PutBack;
use crate::constraint::{Constraint, ValueConstraint};
use crate::curve::arc_normal;
use crate::cut_corner::CutCorner;
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::followed::{contradicts_itself, followed};
use crate::id::{EntityId, SketchPointId};
use crate::pattern::{LED_WEIGHT, PatternLayout, TurnAxis};
use crate::runs_on::{Among, Hinge, Turning};
use crate::shoulder::Shoulders;
use crate::sight::{Pointer, Sights};
use crate::sketch::{Sketch, SketchSpace};
use crate::system::System;

/// How often a solve goes on from its solution at most because the lengths that scale its rows grew
/// ([`solve_with_signs`]). The lengths of a solution that lies near its start hardly change, so the second solve is
/// the last one but where a spline unfolds from a point.
const RESCALINGS: usize = 4;

/// How often a solve goes on at most because an offset of entities of the sketch, computed anew where the solve ended,
/// lies elsewhere than what hangs on its curve ([`solve_with_signs`]). The points of an offset are held to its entities
/// in the solve, so that after the first time only what lies on a parallel without a closed form is left, and that is
/// followed as by Newton's method: each time leaves about the square of what was off.
const OFFSET_ROUNDS: usize = 8;

/// A solved sketch with its system and the Jacobian at the solution, for the analysis.
pub(crate) struct Solved {
    pub(crate) sketch: Sketch,
    pub(crate) system: System,
    pub(crate) jacobian: Matrix,
    /// Whether it was followed from the start, as the closest solution was none or took an entity to nothing
    /// ([`followed`]).
    is_followed: bool,
    /// How many entities of the user have no size left in it all the same, by the sizes they lose. Not asked in a drag.
    vanished: usize,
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

/// What a drag pulls towards a target: a point to a position or to a line, or the radius of a circle to a length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DragPull {
    /// A point to a position (in a planar sketch its z discarded).
    Point {
        /// The point.
        point: SketchPointId,
        /// Where it is pulled.
        target: Vec3,
        /// The unit direction in which the user sees the target, in a sketch in space: where the constraints keep the
        /// point off the target, it goes to the line through it along this direction ([`Pointer`]). None in a planar
        /// sketch, and where the target alone is meant.
        sight: Option<Vec3>,
    },
    /// A point of a sketch in space to a line of sight and to a place on it: as near to the line as the constraints let
    /// it, and there as near to the place, which weighs much less ([`DEPTH_WEIGHT`]).
    ///
    /// [`DEPTH_WEIGHT`]: crate::sight::DEPTH_WEIGHT
    Line {
        /// The point.
        point: SketchPointId,
        /// The place on the line.
        through: Vec3,
        /// The unit direction of the line.
        along: Vec3,
    },
    /// The radius of a circle to a length.
    Radius {
        /// The circle.
        circle: EntityId,
        /// The radius it is pulled to.
        target: f64,
    },
}

/// Solves `sketch` from its stored state; a fixed point stays where it is in `before` (see [`System::after`]). The
/// solution is the one closest to the stored state with what `drag` pulls at its target, weighted with
/// [`DRAG_WEIGHT`]. Without a drag, where the solver finds no such solution or one in which an entity of the user
/// vanishes, the solution is followed from the stored state instead ([`followed`]).
///
/// A solution may turn something over against `before`:
/// - a curve leaves another one to another side ([`Sketch::hinges`]; not asked in a drag);
/// - a conic lies on the other side of its chord ([`Sketch::overturned_conics`]; not asked in a drag, as the pointer
///   may take its apex across);
/// - a segment of a corner that was cut lies on the other side of the sharp corner, or its cut is gone
///   ([`Sketch::overturned_corners`]).
///
/// Then, and without a drag also where nothing was found or the solution had to be followed, the solve starts again
/// from one start after the other ([`Again::ALL`]) until nothing is turned over in a solution that is the closest to
/// its start. The solution of the lowest rank is taken ([`TurnedOver::rank`]), of equal ones the first.
/// As long as nothing was found, a start is left out where the constraints contradict each other there
/// ([`contradicts_itself`]); a solution shows that they do not.
///
/// Done as soon as every residual is below the constraint target; a solve that ends above it but within the sketch
/// resolution is still solved. Without a drag, a stored state whose residuals are within the sketch resolution itself
/// is the solution where the solve does not reach the target from it: a sketch that was solved as well as it can be
/// stays where it is, however often it is solved.
///
/// The radius of a circle is an unknown that may pass 0, e.g. where a line that touches the circle is dragged across
/// its centre. The solution is then the circle of the size of that radius, touched from the other side ([`solved`]).
///
/// A spline through points with nodes of its own has those that go with where its points came to lie
/// ([`Sketch::carry_own_nodes`]). They go along with every state on the way there as well, the starts and the solutions
/// that another solve goes on from: what follows from the curve, as an instance along it, would else be held on another
/// one than the sketch has in the end.
///
/// # Errors
/// [`SketchError::Degenerate`] with a circle whose radius comes out below 0 and whose size does not fulfil the
/// constraints, e.g. a difference of radii, or with a conic that is lost, as its shoulder comes out beyond the chord or
/// the apex ([`Sketch::lost_conic`]);
/// [`SketchError::Lost`] with the copies on other turns of a Surface Sketch whose Faces no longer go around;
/// [`SketchError::Overconstrained`] with the contradicting constraints, if `diagnosis` asks for it and there are
/// some; otherwise [`SketchError::NotConverged`] with the constraint of the largest residual.
///
/// # Cost
/// Per step of Gauss-Newton one evaluation of the system per shrinking and O(m²·n + m³); where the solution has to be
/// followed, the cost of [`followed`] more; for a failure with [`Diagnosis::Conflicts`] one QR decomposition more, and
/// an evaluation and a second one where the first tells nothing. That of [`Sketch::overturned_corners`] and, without a
/// drag, of [`Sketch::hinges`]; where something was turned over or the solution was followed all of it once more per
/// start that moves something; of a start that is left out, that of [`contradicts_itself`] alone.
pub(crate) fn solve(
    sketch: &Sketch,
    before: Before<'_>,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    // `moved`, which is `from` with points of it moved, with the nodes that go with that.
    let carried = |mut moved: Sketch, from: &Sketch| {
        moved.carry_own_nodes(before.solved, from);
        moved
    };
    let sketch = &carried(sketch.clone(), sketch);
    // No start brings a copy back, and none of them has a system with a copy that is lost.
    sketch.refuse_lost_copies()?;
    let turned_over_in = |sketch: &Sketch| TurnedOver {
        moved: match drag {
            [] => sketch.hinges(before, Among::Moved),
            _ => Vec::new(),
        },
        conics: match drag {
            [] => sketch.overturned_conics(before.solved),
            _ => Vec::new(),
        },
        corners: sketch.overturned_corners(before.solved),
    };
    let first = match solve_from(sketch, before.laid, before, drag, diagnosis) {
        Ok(solved) => {
            let turned_over = turned_over_in(&solved.sketch);
            if turned_over.rank(&solved) == TurnedOver::NOTHING {
                return Ok(solved);
            }
            Ok((solved, turned_over))
        }
        Err(error) if drag.is_empty() => Err(error),
        Err(error) => return Err(error),
    };
    let (hinges, conics) = match drag {
        [] => {
            let found = first.as_ref().map_or(sketch, |(solved, _)| &solved.sketch);
            (found.hinges(before, Among::All), found.overturned_conics(before.solved))
        }
        _ => (Vec::new(), Vec::new()),
    };
    // The best solution with what it turned over, and the start it was found from, with whether what the change moved
    // had taken along there what hangs on it.
    let mut best = first;
    let (mut best_start, mut had_gone_along) = (carried(sketch.pulled(drag), sketch), false);
    for again in Again::ALL {
        let start = match (again, &best) {
            (Again::ConicsRunOn, Ok((solved, turned_over)))
                if turned_over.conics.is_empty() && solved.vanished == 0 =>
            {
                None
            }
            (Again::ConicsRunOn, _) => sketch.conics_run_on(before).map(|start| carried(start, sketch)),
            // A conic alone hangs on no curve it could be turned with.
            (Again::Turned(turning), _) if hinges.is_empty() && (conics.is_empty() || turning != Turning::Along) => {
                None
            }
            (Again::Turned(turning), _) => {
                let start = sketch.turned(before, &hinges, &conics, turning);
                start.map(|start| carried(start, sketch))
            }
            (_, Err(_)) => None,
            (Again::TurnedBack, Ok((solved, _))) => {
                let start = solved.sketch.turned_back(sketch, before);
                start.map(|start| carried(start, &solved.sketch))
            }
            (Again::ConicsBack(how), Ok((solved, turned_over))) => {
                let start = solved.sketch.conics_put_back(before, &turned_over.conics, how);
                start.map(|start| carried(start, &solved.sketch))
            }
            (_, Ok((_, turned_over))) if turned_over.corners.is_empty() => None,
            (Again::CutFromItsStart, Ok((solved, turned_over))) => {
                let start = best_start.cut_anew(before.laid, &solved.sketch, &turned_over.corners);
                Some(carried(start, &best_start))
            }
            (Again::CutFromTheSolution, Ok((solved, turned_over))) => {
                let start = solved
                    .sketch
                    .cut_anew(before.laid, &solved.sketch, &turned_over.corners);
                Some(carried(start, &solved.sketch))
            }
        };
        let Some(start) = start else {
            continue;
        };
        if best.is_err() && is_hopeless(&start, before) {
            continue;
        }
        let has_gone_along = had_gone_along || again != Again::CutFromItsStart;
        let was = if has_gone_along { &start } else { before.laid };
        let Ok(solved) = solve_from(&start, was, before, drag, Diagnosis::Worst) else {
            continue;
        };
        let turned_over = turned_over_in(&solved.sketch);
        let rank = turned_over.rank(&solved);
        // No solution is worse than one with whatever it turned over.
        if best.as_ref().map_or(true, |(found, least)| rank < least.rank(found)) {
            (best, best_start, had_gone_along) = (Ok((solved, turned_over)), start, has_gone_along);
        }
        if rank == TurnedOver::NOTHING {
            break;
        }
    }
    best.map(|(solved, _)| solved)
}

/// What a solution turned over against the sketch before the change.
struct TurnedOver {
    /// The hinges at which a curve moved.
    moved: Vec<Hinge>,
    /// The conics that lie on the other side of their chord.
    conics: Vec<EntityId>,
    /// The corners that were cut and are not on the side they were.
    corners: Vec<CutCorner>,
}

impl TurnedOver {
    /// The hinges at which a curve leaves the other one to another side.
    fn flips(&self) -> usize {
        self.moved.iter().filter(|hinge| hinge.has_flipped).count()
    }

    /// The rank of a solution of which nothing is turned over or gone, and which is the closest to its start.
    const NOTHING: (usize, usize, usize, bool) = (0, 0, 0, false);

    /// What `solved` turned over as a rank, a lower one first: what vanishes in it, which no edit takes; the hinges and
    /// the corners; then the conics, as one has to lie on the other side of its chord where the leg that a hinge holds
    /// turned past that; then whether it had to be followed, which deforms something on the way.
    fn rank(&self, solved: &Solved) -> (usize, usize, usize, bool) {
        let turned = self.flips() + self.corners.len();
        (solved.vanished, turned, self.conics.len(), solved.is_followed)
    }
}

/// From where a solve starts again where its solution turned something over, or there is none.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Again {
    /// From the stored state with what hangs on a curve that changed its side turned along ([`Sketch::turned`]).
    Turned(Turning),
    /// From the best solution so far with what flipped there turned back ([`Sketch::turned_back`]): the lengths the
    /// change asks for hold there already, so that nothing short is overrun by what grows.
    TurnedBack,
    /// From the stored state with the conics that are to run on from another curve with its curvature bent as they
    /// then are ([`Sketch::conics_run_on`]), where nothing was found, a conic turned over or something vanished: the
    /// solve ran past them, or straightened them until they had no curvature that differs.
    ConicsRunOn,
    /// From the best solution so far with the conics it turned over put back on their side
    /// ([`Sketch::conics_put_back`]).
    ConicsBack(PutBack),
    /// From where the best solution so far was found from, with the corners it turned over cut anew
    /// ([`Sketch::cut_anew`]): the far ends of their segments are where the change found them.
    CutFromItsStart,
    /// From the best solution so far, with the corners it turned over cut anew.
    CutFromTheSolution,
}

impl Again {
    /// Every one, in the order they are tried. The corners come last: what hangs on a curve turns along with the
    /// corners in it, and a corner still turned over after that is cut anew where the turned solution has it.
    const ALL: [Again; 8 + PutBack::ALL.len()] = {
        let [on_the_model, along, gave_way, turned_more] = Turning::ALL;
        let [apex, end, start, mirrored] = PutBack::ALL;
        [
            Again::Turned(on_the_model),
            Again::Turned(along),
            Again::TurnedBack,
            Again::Turned(gave_way),
            Again::Turned(turned_more),
            Again::ConicsRunOn,
            Again::ConicsBack(apex),
            Again::ConicsBack(end),
            Again::ConicsBack(start),
            Again::ConicsBack(mirrored),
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
fn is_hopeless(sketch: &Sketch, before: Before<'_>) -> bool {
    let system = System::after(sketch, before, &[]);
    contradicts_itself(sketch, &system, &system.start())
}

/// Solves `sketch` from its stored state as [`solve`] says, without a second start for what was turned over.
///
/// `was` is the sketch in which what hangs together in `sketch` lay together: [`Before::laid`] where the change moved
/// some of it and the rest is where it was, `sketch` itself where all of it has gone along.
///
/// The opening angle of an arc in the plane is measured in the sense in which the arc runs as signs are taken
/// ([`System::after`]), and the instances of a pattern about an axis lie in the sense of the arc of its step. The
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
    was: &Sketch,
    before: Before<'_>,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    let first = solve_with_signs(sketch, was, before, drag, diagnosis)?;
    let (against, starts) = if let Some(opening) = first.sketch.opening_not_held() {
        (opening, [(sketch, was), (&first.sketch, &first.sketch)])
    } else if let Some(step) = first.sketch.step_run_back(&sketch.signs_since(before.solved)) {
        (step, [(&first.sketch, &first.sketch), (sketch, was)])
    } else {
        return Ok(first);
    };
    let holding = starts.into_iter().find_map(|(start, was)| {
        let second = solve_with_signs(start, was, (&first.sketch).into(), drag, Diagnosis::Worst).ok()?;
        let holds = second.sketch.opening_not_held().is_none() && second.sketch.step_run_back(&first.sketch).is_none();
        holds.then_some(second)
    });
    holding.ok_or_else(|| SketchError::NotConverged(Some(against.clone())))
}

/// Solves `sketch` from its stored state with the signs of `before`, whether or not the opening angles hold on the arcs
/// as they come to lie; `was` is that of [`solve_from`].
///
/// Rows that are scaled by a length of the state a system is built from ([`System::is_scaled_by_state`]) say less than
/// they should where that length grew: with the points of a spline on each other a continuity holds however it runs on.
/// So a solution is asked by the system of its own state, and where it is none there, the solve goes on from it.
///
/// So it is with the offsets of entities of the sketch, which are computed anew where these come to lie
/// ([`Sketch::bring_offsets`]): what hangs on a curve of one follows it there. They are brought up to date before the
/// solve as well, as its equations are taken from them; where that fails, the entities may still come to lie where they
/// have a parallel.
///
/// # Errors
/// Those of [`solve`]; [`SketchError::NotConverged`] where [`RESCALINGS`] solves leave the lengths still growing, or
/// [`OFFSET_ROUNDS`] what hangs on an offset still off it; those of [`Sketch::bring_offsets`] where the solution leaves
/// an entity without its parallel.
///
/// # Cost
/// That of [`solve`], without its second start; with scaled rows a system is built and evaluated once more, and so it
/// is with offsets of entities of the sketch, which are computed before and after.
fn solve_with_signs(
    sketch: &Sketch,
    was: &Sketch,
    before: Before<'_>,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    let brought = sketch.own_offsets().next().is_some().then(|| {
        let mut brought = sketch.clone();
        let is_whole = brought.bring_offsets().is_ok();
        is_whole.then_some(brought)
    });
    let start = brought.as_ref().and_then(Option::as_ref);
    let mut solved = solve_at_scale(start.unwrap_or(sketch), was, before, drag, diagnosis)?;
    if brought.is_some() {
        solved = on_its_offsets(solved, drag)?;
    }
    let mut rescaled = 0;
    while solved.system.is_scaled_by_state() {
        let system = System::new(&solved.sketch);
        let (residuals, _) = system.evaluate(&system.start());
        if is_met(residuals.max_abs()) {
            break;
        }
        if rescaled == RESCALINGS {
            return Err(SketchError::NotConverged(worst(&solved.sketch, &system, &residuals)));
        }
        rescaled += 1;
        let there = solved.sketch;
        solved = solve_at_scale(&there, &there, (&there).into(), drag, Diagnosis::Worst)?;
        if brought.is_some() {
            solved = on_its_offsets(solved, drag)?;
        }
    }
    Ok(solved)
}

/// `solved` with the offsets of entities of the sketch where these came to lie, and what hangs on them there.
///
/// # Errors
/// Those of [`Sketch::bring_offsets`] and of [`solve`]; [`SketchError::NotConverged`] with the constraint that is
/// farthest off after [`OFFSET_ROUNDS`].
///
/// # Cost
/// The offsets and a system with one evaluation, and a solve more per round; the first is the last one where nothing
/// but the ends of an offset is held.
fn on_its_offsets(mut solved: Solved, drag: &[DragPull]) -> Result<Solved, SketchError> {
    for round in 0..=OFFSET_ROUNDS {
        let mut there = solved.sketch.clone();
        there.bring_offsets()?;
        let system = System::new(&there);
        let signs = there.clone();
        there.place_images(system.followers(), &signs);
        let (residuals, jacobian) = system.evaluate(&system.start());
        let largest = residuals.max_abs();
        let target = match system.measures_lengths() {
            true => SKETCH_METRIC_TARGET,
            false => CONSTRAINT_TARGET,
        };
        let is_exact = compare_exact(
            largest,
            target,
            "the largest residual against the target of a solve, as the solver compares them",
        ) != Ordering::Greater;
        if is_exact || (round == OFFSET_ROUNDS && is_met(largest)) {
            return Ok(Solved {
                sketch: there,
                system,
                jacobian,
                ..solved
            });
        }
        if round == OFFSET_ROUNDS {
            return Err(SketchError::NotConverged(worst(&there, &system, &residuals)));
        }
        // What is dragged stays where the drag took it.
        let pulls: Vec<DragPull> = drag.iter().map(|pull| there.pulled_there(pull)).collect();
        let next = solve_at_scale(&there, &there, (&there).into(), &pulls, Diagnosis::Worst)?;
        solved = Solved {
            is_followed: solved.is_followed || next.is_followed,
            vanished: solved.vanished.max(next.vanished),
            ..next
        };
    }
    unreachable!("the last round returns")
}

/// [`solve_with_signs`] with the rows scaled as `sketch` lies.
///
/// # Errors
/// Those of [`solve`].
///
/// # Cost
/// That of [`solve`], without its second start.
fn solve_at_scale(
    sketch: &Sketch,
    was: &Sketch,
    before: Before<'_>,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    Trace::span(Span::SketchSolve, Module::Sketch, || {
        let pulled: Vec<SketchPointId> = drag
            .iter()
            .filter_map(|pull| match pull {
                DragPull::Point { point, .. } | DragPull::Line { point, .. } => Some(*point),
                DragPull::Radius { .. } => None,
            })
            .collect();
        let system = System::after(sketch, before, &pulled);
        let n = system.unknowns();
        let mut sights = Sights::default();
        for pull in drag {
            if let DragPull::Line { point, along, .. } = *pull {
                sights.add(system.point_column(point), along);
            }
        }
        let start = sights.seen(&system.start());
        let mut anchor = start.clone();
        let mut weights = Vector::from_values(vec![1.0; n]);
        // What follows entities of the sketch has no say in how these move.
        for c in system.columns_of_offsets() {
            weights[c] = LED_WEIGHT;
        }
        for point in sketch.led_about_lines() {
            let c = system.point_column(point);
            for k in 0..system.dimension() {
                weights[c + k] = LED_WEIGHT;
            }
        }
        for pull in drag {
            match *pull {
                DragPull::Point { point, target, .. } => {
                    let c = system.point_column(point);
                    for k in 0..system.dimension() {
                        anchor[c + k] = target[k];
                        weights[c + k] = DRAG_WEIGHT;
                    }
                }
                DragPull::Line { point, through, .. } => {
                    let c = system.point_column(point);
                    let wanted = sights.of(c, through).into_iter().zip(Sights::WEIGHTS);
                    for (k, (place, weight)) in wanted.enumerate() {
                        anchor[c + k] = place;
                        weights[c + k] = weight;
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
        let shoulders = Shoulders::new(sketch, was, &system, &pulled);
        // The unknowns of the system at those of the solve.
        let in_system = |y: &Vector| shoulders.carried(&sights.placed(y));
        if system.rows() == 0 {
            let anchor = in_system(&anchor);
            let (_, jacobian) = system.evaluate(&anchor);
            return Ok(Solved {
                sketch: written(sketch, before, &system, &anchor),
                system,
                jacobian,
                is_followed: false,
                vanished: 0,
            });
        }
        shoulders.weigh(&system, &anchor, &mut weights);
        let target = match system.measures_lengths() {
            true => SKETCH_METRIC_TARGET,
            false => CONSTRAINT_TARGET,
        };
        // Gauss-Newton accepts a step only if it makes the largest residual smaller, so the iterate it ends on is the
        // evaluation with the smallest largest residual, the first of equal ones. Keeping that evaluation gives the
        // state at which a failure is diagnosed.
        let mut best: Option<(f64, Vector, Matrix)> = None;
        // The largest residual where the solve starts, the first place it evaluates.
        let mut at_start: Option<f64> = None;
        let mut evaluate = |y: &Vector| {
            let (r, mut j) = match shoulders.is_empty() && sights.is_empty() {
                true => system.evaluate(y),
                false => system.evaluate(&in_system(y)),
            };
            let norm = r.max_abs();
            at_start.get_or_insert(norm);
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
            let rows = r.len();
            shoulders.by_own(&mut j, rows);
            sights.by_seen(&mut j, rows);
            (r, j)
        };
        let mut closest = |start: Vector, anchor: &Vector, weights: &Vector| {
            GaussNewton::solve(&mut evaluate, start, anchor, weights, target, CONSTRAINT_RESOLUTION)
        };
        let is_reached = |result: &Result<GaussNewtonResult, SolveError>| {
            result.as_ref().is_ok_and(|solution| {
                compare_exact(
                    solution.residual,
                    target,
                    "the largest residual of a solution against the target of its solve, as the solver compares them",
                ) == Ordering::Less
            })
        };
        let mut result = closest(start.clone(), &anchor, &weights);
        if let Ok(solution) = &result
            && let Some(anchor) = shoulders.let_go(&anchor, &solution.x)
            && let Ok(closer) = closest(solution.x.clone(), &anchor, &weights)
        {
            result = Ok(closer);
        }
        if !is_reached(&result)
            && let Ok(solution) = &result
            && let Some(even) = shoulders.as_heavy_as_corners(&weights)
        {
            // What the damping of the steps left with light shoulders, taken from the solution, as near to it as can be.
            let closer = closest(solution.x.clone(), &solution.x, &even);
            if is_reached(&closer) {
                result = closer;
            }
        }
        // A sketch that holds within the resolution as it is stays there unless the solution is more exact and the same
        // place: with rows that say little of where a point lies, an exact one may be as far away as one likes.
        let is_better_there = is_reached(&result)
            && result.as_ref().is_ok_and(|solution| {
                let mut moves = (0..n).map(|c| classify(solution.x[c] - start[c], LINEAR_RESOLUTION));
                moves.all(|moved| moved == Comparison::Within)
            });
        if drag.is_empty()
            && !is_better_there
            && let Some(residual) = at_start.filter(|&residual| is_met(residual))
        {
            // Where the solve starts, with the shoulders in their triangles.
            let x = shoulders.carried(&start);
            let (_, jacobian) = system.evaluate(&x);
            let there = GaussNewtonResult { x, jacobian, residual };
            return solved(sketch, before, system, there, &pulled);
        }
        if !(shoulders.is_empty() && sights.is_empty()) {
            result = result.map(|solution| {
                let x = in_system(&solution.x);
                let (_, jacobian) = system.evaluate(&x);
                GaussNewtonResult {
                    x,
                    jacobian,
                    residual: solution.residual,
                }
            });
        }
        let (mut is_followed, mut vanished) = (false, 0);
        if drag.is_empty() {
            let direct = result.as_ref().ok().map(|solution| &solution.x);
            let bounds = (target, CONSTRAINT_RESOLUTION);
            let found = followed(sketch, was, &system, &weights, &shoulders, direct, bounds);
            vanished = found.vanished;
            if let Some(solution) = found.solution {
                result = Ok(solution);
                is_followed = true;
            }
        }
        match result {
            Ok(solution) => {
                let solved = solved(sketch, before, system, solution, &pulled)?;
                Ok(Solved {
                    is_followed,
                    vanished,
                    ..solved
                })
            }
            Err(_) => {
                let (_, residuals, jacobian) = best.expect("the solver evaluates the start before it can fail");
                if diagnosis == Diagnosis::Conflicts {
                    if let Some(arc) = system.arc_beyond_diameter(sketch) {
                        return Err(SketchError::ArcDiameterTooSmall(sketch.entity(arc).name.clone()));
                    }
                    let mut conflicting = conflicts(sketch, &system, &residuals, &jacobian);
                    if conflicting.is_empty() {
                        // What held before holds at the start, but not where the residuals are smallest: rows that
                        // depend on each other only where it does are found there.
                        let (residuals, jacobian) = system.evaluate(&start);
                        conflicting = conflicts(sketch, &system, &residuals, &jacobian);
                    }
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
/// [`SketchError::Degenerate`] with the first circle of a radius below 0 where it does not, and with the first conic
/// that is lost ([`Sketch::lost_conic`]).
///
/// # Cost
/// O(what changed + entities); with a radius below 0 the system is built and evaluated once more.
fn solved(
    sketch: &Sketch,
    before: Before<'_>,
    system: System,
    solution: GaussNewtonResult,
    pulled: &[SketchPointId],
) -> Result<Solved, SketchError> {
    let out = written(sketch, before, &system, &solution.x);
    if let Some(conic) = out.lost_conic(before.solved) {
        return Err(SketchError::Degenerate(out.entity(conic).name.clone()));
    }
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
            is_followed: false,
            vanished: 0,
        });
    };
    let system = System::after(&out, (&out).into(), pulled);
    let (residuals, jacobian) = system.evaluate(&system.start());
    match is_met(residuals.max_abs()) {
        true => Ok(Solved {
            sketch: out,
            system,
            jacobian,
            is_followed: false,
            vanished: 0,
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
/// no unknown where these put them, by the signs of `before` as the system has them, and the nodes of the splines gone
/// along with their points; only what changed is written, so that unchanged leaves stay shared with the previous
/// version.
fn written(sketch: &Sketch, before: Before<'_>, system: &System, x: &Vector) -> Sketch {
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
    out.place_images(system.followers(), &sketch.signs_since(before.solved));
    out.carry_own_nodes(before.solved, sketch);
    out
}

impl Sketch {
    /// The angle by which an arc in the plane turns from its start through its middle to its end, with the sense it
    /// runs in.
    fn turn_of(&self, arc: EntityId) -> f64 {
        let arc = self.entity(arc).geometry.arc();
        let at = |p: SketchPointId| self.point(p).position;
        let axis = TurnAxis::Center(arc.center).placed(at);
        axis.turn_through(at(arc.start), at(arc.mid), at(arc.end))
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
            let opening = self.turn_of(arc).abs();
            let is_the_rest = compare_exact(
                (opening - value).abs(),
                (opening - (TAU - value)).abs(),
                "which of the two arcs with these ends the solved one is: they differ by far more than the solve \
                 leaves open but at half a turn, where the dimension holds on both",
            ) == Ordering::Greater;
            is_the_rest.then_some(&held.name)
        })
    }

    /// The first step of a pattern about an axis whose arc runs the other way than in `signs`, from where the sense of
    /// its instances was taken ([`Sketch::instance_motion`]).
    ///
    /// # Preconditions
    /// `signs` has the points of the steps and of the axes.
    ///
    /// # Cost
    /// O(patterns).
    fn step_run_back(&self, signs: &Sketch) -> Option<&Name> {
        let steps = self.patterns().filter_map(|(_, pattern)| match &pattern.layout {
            PatternLayout::Circular { turn, .. } => turn.as_ref().map(|turn| turn.step),
            PatternLayout::Linear { .. } | PatternLayout::Along(_) => None,
        });
        let mut run_back = steps.filter(|&step| self.runs_back(step, signs));
        run_back.next().map(|step| &self.entity(step).name)
    }

    /// The pull that keeps what `pull` pulls where it is in this sketch.
    fn pulled_there(&self, pull: &DragPull) -> DragPull {
        match *pull {
            DragPull::Point { point, sight, .. } => DragPull::Point {
                point,
                target: self.point(point).position,
                sight,
            },
            DragPull::Line { point, along, .. } => DragPull::Line {
                point,
                through: self.point(point).position,
                along,
            },
            DragPull::Radius { circle, target } => DragPull::Radius {
                circle,
                target: match &self.entity(circle).geometry {
                    EntityGeometry::Circle(circle) => circle.radius,
                    _ => target,
                },
            },
        }
    }

    /// This sketch with what `drag` pulls at its target, and nothing else moved. A point that no solve moves stays
    /// ([`Sketch::is_fixed`]): the system holds it where the sketch it starts from has it.
    fn pulled(&self, drag: &[DragPull]) -> Sketch {
        let mut pulled = self.clone();
        for pull in drag {
            match *pull {
                DragPull::Point { point, .. } | DragPull::Line { point, .. } if self.is_fixed(point) => {}
                DragPull::Point { point, target, .. } => pulled.set_position(point, target),
                DragPull::Line { point, through, along } => {
                    let there = self.point(point).position.nearest_on_line(through, along);
                    pulled.set_position(point, there);
                }
                DragPull::Radius { circle, target } => pulled.set_radius(circle, target),
            }
        }
        pulled
    }

    /// Solves every constraint from the stored state as the start, the steps of its patterns laid out by their
    /// dimensions and their instances where these take them ([`Sketch::lay_out_followers`]), and returns the sketch
    /// with the solved coordinates and radii. The analysis stays that of the last structural change. The sketch feature
    /// solves at every regeneration through [`Sketch::with_derived`], which is this solve for a sketch without
    /// derivations: because the stored state is the start and the solver is deterministic, a sketch solved while it was
    /// edited comes out the same.
    ///
    /// # Errors
    /// [`SketchError::Overconstrained`] if constraints contradict each other, [`SketchError::Degenerate`] with a circle
    /// or a conic that would be none in the solution, [`SketchError::NotConverged`] if the solver finds no solution for
    /// another reason.
    ///
    /// # Cost
    /// See the solver: per step O(m²·n + m³) for m equations and n unknowns.
    pub fn solve(&self) -> Result<Sketch, SketchError> {
        let mut laid_out = self.clone();
        laid_out.lay_out_followers(&BTreeSet::new(), self);
        solve(&laid_out, self.into(), &[], Diagnosis::Conflicts).map(|s| s.sketch)
    }

    /// Pulls the point towards the pointer `to` and solves, without analysis: the point is anchored where the pointer
    /// is with a high weight, the rest at where it is, and the solution is the one closest to these anchors; where that
    /// loses something, e.g. turns a rounded corner over, the one of a pointer that went there slowly. Where the
    /// constraints keep the point off the place of a pointer in space, it comes to lie on the line of sight, as near to
    /// that place as they let it there ([`Sketch::dragged`]). The shoulder of a conic goes along the way from the
    /// middle of its chord to its apex ([`Sketch::shoulder_pull`]). For dragging with the mouse, called many times per
    /// second; the result is for display, and the end of a drag enters the history as one step (see [`Sketch::edit`]
    /// with no edits, which solves and analyses).
    ///
    /// # Parameters
    /// - `to`: the pointer, or a place for one without a line of sight; in a planar sketch its z is discarded.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if `point` is no point of this sketch;
    /// [`SketchError::Degenerate`] with a circle or a conic that would be none there, [`SketchError::NotConverged`] if
    /// the solver finds no solution.
    ///
    /// # Cost
    /// As [`Sketch::solve`], without a decomposition for the analysis; where something is lost, a solve per part of the
    /// way of the pointer more, 16 as a rule; in a sketch in space, where what follows holds the point back or the
    /// constraints keep it off its place, one solve more.
    pub fn drag(&self, point: &Name, to: impl Into<Pointer>) -> Result<Sketch, SketchError> {
        let p = self.point_id(point)?;
        let to = to.into();
        self.drag_pulls(&[DragPull::Point {
            point: p,
            target: self.shoulder_pull(p, to.at()),
            sight: self.sight_of(&to),
        }])
    }

    /// Pulls what `pulls` names towards its targets and solves, without analysis, as [`Sketch::drag`] does for one
    /// point. Fills a gap: an entity is dragged by pulling several unknowns (see [`Sketch::entity_pulls`]).
    ///
    /// # Preconditions
    /// The points and circles of `pulls` exist in this sketch, none is pulled twice, and only in a sketch in space a
    /// point is pulled to a line or has a line of sight.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with a circle or a conic that would be none there, [`SketchError::NotConverged`] if
    /// the solver finds no solution.
    ///
    /// # Cost
    /// As [`Sketch::drag`].
    pub fn drag_pulls(&self, pulls: &[DragPull]) -> Result<Sketch, SketchError> {
        self.dragged(pulls)
    }

    /// The line of sight of a pointer in this sketch: none in a planar one, whose plane makes a place of the pointer.
    fn sight_of(&self, pointer: &Pointer) -> Option<Vec3> {
        match self.space() {
            SketchSpace::Planar => None,
            SketchSpace::Spatial => pointer.sight(),
        }
    }

    /// What dragging an entity of this sketch from `grab` to the pointer `to` pulls, taken on the sketch as it was
    /// before the drag (this one), so that every step of the drag pulls from the same start:
    ///
    /// | Entity | Pulls |
    /// |---|---|
    /// | point entity | its point to the pointer |
    /// | circle whose radius can change | its centre stays, its radius goes out to the pointer |
    /// | arc whose radius can change | its centre stays, its points go onto the radius out to the pointer in its plane ([`Pointer::on_plane`]) |
    /// | circle or arc whose radius the constraints hold, an arc without a plane, any other entity | all its points move along with the pointer, by its way from `grab` |
    ///
    /// Whether the constraints hold a radius is what the last analysis says ([`SketchAnalysis::is_radius_held`]).
    ///
    /// [`SketchAnalysis::is_radius_held`]: crate::analysis::SketchAnalysis::is_radius_held
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if `entity` is no entity of this sketch.
    ///
    /// # Cost
    /// O(points of the entity + log n) for n radii that are held.
    pub fn entity_pulls(
        &self,
        entity: &Name,
        grab: Vec3,
        to: impl Into<Pointer>,
    ) -> Result<Vec<DragPull>, SketchError> {
        let e = self.entity_id(entity)?;
        let to = to.into();
        let sight = self.sight_of(&to);
        let at = |p: SketchPointId| self.point(p).position;
        let pull = |point: SketchPointId, target: Vec3, sight: Option<Vec3>| DragPull::Point { point, target, sight };
        let geometry = &self.entity(e).geometry;
        let can_grow = !self.analysis().is_radius_held(entity);
        match geometry {
            EntityGeometry::Point(p) => return Ok(vec![pull(p.point, self.placed(to.at()), sight)]),
            EntityGeometry::Circle(c) if can_grow => {
                let center = at(c.center);
                let radius = DragPull::Radius {
                    circle: e,
                    target: self.placed(to.at()).dist(center),
                };
                return Ok(vec![pull(c.center, center, None), radius]);
            }
            EntityGeometry::Arc(a) if can_grow => {
                if let Some(normal) = arc_normal(at(a.start), at(a.mid), at(a.end)) {
                    let center = at(a.center);
                    let radius = self.placed(to.on_plane(center, normal)).dist(center);
                    // A point within the linear resolution of the centre has no direction to the radius: it stays.
                    let onto = |p: SketchPointId| {
                        let d = at(p) - center;
                        let there = match at(p).coincides(center, LINEAR_RESOLUTION) {
                            true => at(p),
                            false => center + d * (radius / d.length()),
                        };
                        pull(p, there, None)
                    };
                    return Ok(vec![
                        pull(a.center, center, None),
                        onto(a.start),
                        onto(a.mid),
                        onto(a.end),
                    ]);
                }
            }
            EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {}
        }
        let shift = self.placed(to.at() - grab);
        // A closed spline may name a point twice, which is pulled once.
        let points: BTreeSet<SketchPointId> = geometry.points().into_iter().collect();
        Ok(points.into_iter().map(|p| pull(p, at(p) + shift, sight)).collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraint::{Constraint, GeometricConstraint};
    use crate::edit::SketchEdit;
    use crate::test_support::{circle, constrain, empty, line, named, point, with_model};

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
    fn a_sketch_that_holds_goes_nowhere_for_a_more_exact_solution_far_away() {
        // Two lines of the model that cross at x = `crossing`, and a point on both at x = 0: it lies
        // `crossing` · SLOPE off the second one, within the resolution up to 0.1.
        const SLOPE: f64 = 1e-5;
        for (crossing, stays) in [(0.02, true), (0.08, true), (0.2, false)] {
            let height = |x: f64| SLOPE * (crossing - x);
            let on_axis = (1, Vec3::new(-50.0, 0.0, 0.0), Vec3::new(300.0, 0.0, 0.0));
            let across = (
                2,
                Vec3::new(-50.0, height(-50.0), 0.0),
                Vec3::new(300.0, height(300.0), 0.0),
            );
            let (mut s, lines) = with_model(&[on_axis, across]);
            let p = point(&mut s, 0.0, 0.0);
            for curve in lines {
                let on = GeometricConstraint::PointOnCurve { point: p, curve };
                constrain(&mut s, Constraint::Geometric(on));
            }
            let solved = s.edit(&[]).expect("the lines cross").0;
            let moved = solved.point(p).position.dist(Vec3::ZERO);
            if stays {
                assert_eq!(moved, 0.0, "crossing at {crossing}");
            } else {
                assert!((moved - crossing).abs() < 0.01, "crossing at {crossing}: {moved}");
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
            let system = System::new(&s);
            let mut x = system.start();
            x[system.radius_column(ring).expect("a circle has a radius")] = radius;
            let (residuals, jacobian) = system.evaluate(&x);
            let residual = residuals.max_abs();
            let result = GaussNewtonResult { x, jacobian, residual };
            solved(&s, (&s).into(), system, result, &[])
        };
        assert_eq!(
            at(-7.0).err(),
            Some(SketchError::Degenerate(s.entity(ring).name.clone()))
        );
        let written = at(-5.0).expect("the circle of radius 5 runs through the point").sketch;
        assert_eq!(written.content(), s.content());
    }
}
