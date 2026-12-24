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

use pm_naming::Name;
use pm_numerics::{
    CONSTRAINT_RESOLUTION, CONSTRAINT_TARGET, DRAG_WEIGHT, GaussNewton, LINEAR_RESOLUTION, Matrix,
    SKETCH_METRIC_TARGET, Vec3, Vector, compare_exact, equal_exact,
};
use pm_trace::{Module, Span, Trace};

use crate::analysis::{conflicts, worst};
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::followed::{contradicts_itself, followed};
use crate::id::{EntityId, SketchPointId};
use crate::runs_on::{Among, Turning};
use crate::sketch::Sketch;
use crate::system::System;

/// A solved sketch with its system and the Jacobian at the solution, for the analysis.
pub(crate) struct Solved {
    pub(crate) sketch: Sketch,
    pub(crate) system: System,
    pub(crate) jacobian: Matrix,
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
/// [`DRAG_WEIGHT`].
///
/// Without a drag that solution is not always taken. Where there is none, or an entity of the user vanishes in it, the
/// solution is followed from the stored state instead ([`followed`]). And where a curve leaves another one to another
/// side than in `before`, or nothing was found, the solve starts again with what hangs there turned along, from one
/// start after the other ([`Turning::ALL`], [`Sketch::turned`]), until no curve changes its side. The solution in which
/// the fewest do is taken, of equal ones the first. As long as nothing was found, a start is left out where the
/// constraints contradict each other there ([`contradicts_itself`]).
///
/// Done as soon as every residual is below the constraint target; a solve that ends above it but within the sketch
/// resolution is still solved.
///
/// # Errors
/// [`SketchError::Lost`] with the copies on other turns of a Surface Sketch whose Faces no longer go around;
/// [`SketchError::Overconstrained`] with the contradicting constraints, if `diagnosis` asks for it and there are
/// some; otherwise [`SketchError::NotConverged`] with the constraint of the largest residual.
///
/// # Cost
/// Per step of Gauss-Newton one evaluation of the system per shrinking and O(m²·n + m³); where the solution has to be
/// followed, the cost of [`followed`] more; for a failure with [`Diagnosis::Conflicts`] one QR decomposition more.
/// Without a drag the cost of [`Sketch::hinges`], and where a curve changed its side all of it once more per start; of a
/// start that is left out, that of [`contradicts_itself`] alone.
pub(crate) fn solve(
    sketch: &Sketch,
    before: &Sketch,
    drag: &[DragPull],
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    let first = solve_from(sketch, before, drag, diagnosis);
    if !drag.is_empty() {
        return first;
    }
    let flips_in = |sketch: &Sketch| {
        let moved = sketch.hinges(before, Among::Moved);
        (!moved.is_empty()).then(|| moved.iter().filter(|hinge| hinge.has_flipped).count())
    };
    let found = first.as_ref().map_or(sketch, |solved| &solved.sketch);
    let Some(flips) = flips_in(found) else {
        return first;
    };
    let hinges = match (&first, flips) {
        (Ok(_), 0) => return first,
        _ => found.hinges(before, Among::All),
    };
    // No solution is worse than one with any number of flips.
    let mut fewest = first.as_ref().map_or(usize::MAX, |_| flips);
    let mut best = first;
    for turning in Turning::ALL {
        let Some(turned) = sketch.turned(before, &hinges, turning) else {
            continue;
        };
        if best.is_err() && is_hopeless(&turned, before) {
            continue;
        }
        let Ok(second) = solve_from(&turned, before, drag, Diagnosis::Worst) else {
            continue;
        };
        let flips = flips_in(&second.sketch).unwrap_or(0);
        if flips < fewest {
            (fewest, best) = (flips, Ok(second));
        }
        if fewest == 0 {
            break;
        }
    }
    best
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

/// Solves `sketch` from its stored state as [`solve`] says, without a second start for what changed its side.
///
/// # Errors
/// Those of [`solve`].
///
/// # Cost
/// That of [`solve`], without its second start.
fn solve_from(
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
                sketch: written(sketch, &system, &anchor),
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
        if drag.is_empty() {
            let direct = result.as_ref().ok().map(|solution| &solution.x);
            let bounds = (target, CONSTRAINT_RESOLUTION);
            if let Some(followed) = followed(sketch, &system, &start, &weights, direct, bounds) {
                result = Ok(followed);
            }
        }
        match result {
            Ok(solution) => Ok(Solved {
                sketch: written(sketch, &system, &solution.x),
                system,
                jacobian: solution.jacobian,
            }),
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

/// `sketch` with the solved positions and radii of `x`, and the points of instances that have no unknown where these
/// put them; only what changed is written, so that unchanged leaves stay shared with the previous version.
fn written(sketch: &Sketch, system: &System, x: &Vector) -> Sketch {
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
        if let EntityGeometry::Circle(circle) = &out.entity(id).geometry
            && compare_exact(
                circle.radius,
                x[c],
                "the stored radius against the solved one: only a changed number is written, an unchanged one keeps \
                 the leaf shared",
            ) != Ordering::Equal
        {
            out.set_radius(id, x[c]);
        }
    }
    out.place_images(system.followers());
    out
}

impl Sketch {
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
    /// target with a high weight, the rest at where it is, and the solution is the one closest to these anchors. For
    /// dragging with the mouse, called many times per second; the result is for display, and the end of a drag enters
    /// the history as one step (see [`Sketch::edit`] with no edits, which solves and analyses).
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if `point` is no point of this sketch;
    /// [`SketchError::NotConverged`] if the solver finds no solution.
    ///
    /// # Cost
    /// As [`Sketch::solve`], without a decomposition for the analysis.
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
        solve(self, self, pulls, Diagnosis::Worst).map(|s| s.sketch)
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
