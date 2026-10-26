//! Solving a sketch: Gauss-Newton with minimal norm from the numerics on the system of the sketch, weights for a
//! dragged point, and the diagnosis of a failed solve.
//!
//! The method takes, among all steps that solve the linearized equations, the one of smallest weighted norm: a sketch
//! is usually underdetermined while it is drawn, and this moves the geometry least, so nothing jumps. A dragged point
//! starts at its target with the weight [`DRAG_WEIGHT`], and the rest follows it.

use pm_naming::Name;
use pm_numerics::{GaussNewton, Matrix, SKETCH_RESOLUTION, SKETCH_TARGET, Vec3, Vector};
use pm_trace::{Module, Span, Trace};

use crate::DRAG_WEIGHT;
use crate::analysis::{conflicts, worst};
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::SketchPointId;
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

/// Solves `sketch` from its stored state; a fixed point stays where it is in `before` (see [`System::new`]). With
/// `drag`, the point starts at the target with the weight [`DRAG_WEIGHT`].
///
/// Done as soon as every residual is below the sketch target; a solve that ends above it but within the sketch
/// resolution is still solved.
///
/// # Errors
/// [`SketchError::Overconstrained`] with the contradicting constraints, if `diagnosis` asks for it and there are
/// some; otherwise [`SketchError::NotConverged`] with the constraint of the largest residual.
///
/// # Cost
/// Per step of Gauss-Newton one evaluation of the system per shrinking and O(m²·n + m³); for a failure with
/// [`Diagnosis::Conflicts`] one QR decomposition more.
pub(crate) fn solve(
    sketch: &Sketch,
    before: &Sketch,
    drag: Option<(SketchPointId, Vec3)>,
    diagnosis: Diagnosis,
) -> Result<Solved, SketchError> {
    Trace::span(Span::SketchSolve, Module::Sketch, || {
        let system = System::new(sketch, before);
        let n = system.unknowns();
        let mut start = system.start();
        let mut weights = Vector::from_values(vec![1.0; n]);
        if let Some((point, target)) = drag {
            let c = system.point_column(point);
            start[c] = target.x;
            start[c + 1] = target.y;
            weights[c] = DRAG_WEIGHT;
            weights[c + 1] = DRAG_WEIGHT;
        }
        if system.rows() == 0 {
            let (_, jacobian) = system.evaluate(&start);
            return Ok(Solved {
                sketch: written(sketch, &system, &start),
                system,
                jacobian,
            });
        }
        // Gauss-Newton accepts a step only if it makes the largest residual smaller, so the iterate it ends on is the
        // evaluation with the smallest largest residual, the first of equal ones. Keeping that evaluation gives the
        // state at which a failure is diagnosed.
        let mut best: Option<(f64, Vector, Matrix)> = None;
        let result = GaussNewton::solve(
            |x| {
                let (r, j) = system.evaluate(x);
                let norm = r.max_abs();
                if best.as_ref().is_none_or(|(b, _, _)| norm < *b) {
                    best = Some((norm, r.clone(), j.clone()));
                }
                (r, j)
            },
            start,
            &weights,
            SKETCH_TARGET,
            SKETCH_RESOLUTION,
        );
        match result {
            Ok(solution) => Ok(Solved {
                sketch: written(sketch, &system, &solution.x),
                system,
                jacobian: solution.jacobian,
            }),
            Err(_) => {
                let (_, residuals, jacobian) = best.expect("the solver evaluates the start before it can fail");
                if diagnosis == Diagnosis::Conflicts {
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

/// `sketch` with the solved positions and radii of `x`; only what changed is written, so that unchanged leaves stay
/// shared with the previous version.
fn written(sketch: &Sketch, system: &System, x: &Vector) -> Sketch {
    let mut out = sketch.clone();
    for (id, c) in system.point_columns() {
        let p = Vec3::new(x[c], x[c + 1], 0.0);
        if out.point(id).position != p {
            out.set_position(id, p);
        }
    }
    for (id, c) in system.radius_columns() {
        if let EntityGeometry::Circle(circle) = &out.entity(id).geometry
            && circle.radius != x[c]
        {
            out.set_radius(id, x[c]);
        }
    }
    out
}

impl Sketch {
    /// Solves every constraint from the stored state as the start and returns the sketch with the solved coordinates
    /// and radii. The analysis stays that of the last structural change. Used by the sketch feature at every
    /// regeneration: because the stored state is the start and the solver is deterministic, a sketch solved while it
    /// was edited comes out the same.
    ///
    /// # Errors
    /// [`SketchError::Overconstrained`] if constraints contradict each other, [`SketchError::NotConverged`] if the
    /// solver finds no solution for another reason.
    ///
    /// # Cost
    /// See the solver: per step O(m²·n + m³) for m equations and n unknowns.
    pub fn solve(&self) -> Result<Sketch, SketchError> {
        solve(self, self, None, Diagnosis::Conflicts).map(|s| s.sketch)
    }

    /// Pulls the point towards `target` (its z discarded) and solves, without analysis: the point starts at the
    /// target with a high weight and the rest follows. For dragging with the mouse, called many times per second;
    /// the result is for display, and the end of a drag enters the history as one step (see [`Sketch::edit`] with no
    /// edits, which solves and analyses).
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] if `point` is no point of this sketch;
    /// [`SketchError::NotConverged`] if the solver finds no solution.
    ///
    /// # Cost
    /// As [`Sketch::solve`], without a decomposition for the analysis.
    pub fn drag(&self, point: &Name, target: Vec3) -> Result<Sketch, SketchError> {
        let p = self.point_id(point)?;
        solve(self, self, Some((p, target)), Diagnosis::Worst).map(|s| s.sketch)
    }
}
