//! The translation of CADFS's `skEllipticalArc` into the kernel's arc of an ellipse, placed where the
//! initial guess of its sketch puts it ([`place_elliptical_arcs`]).
//!
//! A program writes an arc of an ellipse without its geometry, `skEllipticalArc(sketch, "E0", {})`, and its place only
//! in the initial guess of the sketch, `skSetInitialGuess(sketch, {"E0": [cx, cy, dx, dy, a, b, t0, t1]})`: the solved
//! state of the arc in CADFS, in metres and radians. The point of the ellipse at the angle t is
//! c + a · cos t · u + b · sin t · v, with c the centre, u = (dx, dy) / |(dx, dy)| the direction of the semi-axis a and
//! v = u turned by a quarter counterclockwise the direction of the semi-axis b; the arc runs counterclockwise from t0
//! to t1 (from t0 to t1 + 2π where t1 lies before t0). An arc without a guess is unsupported, as its program does not
//! say where it lies.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use pm_numerics::{Vec2, compare_exact, sin_cos};
use pm_sketch::{EllipticalArcEntity, EntityGeometry, SketchEdit};

use super::{Builder, OpenSketch, Step, TranslationError, syntax, unsupported};
use crate::featurescript::Expr;

/// Millimetres per metre: the initial guess gives lengths in metres, the sketch takes millimetres. A unit conversion.
const MM_PER_METRE: f64 = 1000.0;

/// The values of the initial guess of an arc of an ellipse: x and y of the centre, x and y of the direction of the
/// semi-axis a, the semi-axes a and b, the start and the end angle.
const ELLIPTICAL_ARC_GUESS_VALUES: usize = 8;

/// An arc of an ellipse of the open sketch whose place the initial guess has not given yet.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct PendingEllipticalArc {
    /// Its id in the program.
    pub(super) id: String,
    /// Whether it is construction geometry.
    pub(super) construction: bool,
}

impl Builder<'_> {
    /// `skEllipticalArc`: an arc of an ellipse of the open sketch, placed when the initial guess gives its place.
    ///
    /// # Errors
    /// [`TranslationError::Syntax`] outside a sketch or without the id and the parameters;
    /// [`TranslationError::Unsupported`] for a parameter other than `construction`.
    pub(super) fn elliptical_arc(&mut self, args: &[Expr]) -> Step {
        let sketch = self
            .open
            .as_mut()
            .ok_or_else(|| syntax("an arc of an ellipse outside a sketch"))?;
        let (Some(Expr::String(id)), Some(Expr::Map(entries))) = (args.get(1), args.get(2)) else {
            return Err(syntax("the id and the parameters of an arc of an ellipse"));
        };
        if let Some((key, _)) = entries.iter().find(|(key, _)| key != "construction") {
            return Err(unsupported(&format!("skEllipticalArc {key}")));
        }
        sketch.elliptical_arcs.push(PendingEllipticalArc {
            id: id.clone(),
            construction: entries
                .iter()
                .any(|(key, value)| key == "construction" && *value == Expr::Bool(true)),
        });
        Ok(Ok(()))
    }
}

/// Places every arc of an ellipse of `sketch` that the initial guess `guess` names, by the rule of the module: the
/// centre and the ends of both semi-axes as points of the sketch, the start and the end as ends that meet the ends of
/// other entities ([`OpenSketch::end`]), and the point at the middle angle between them, which gives the direction of
/// the arc. The arcs the guess does not name stay pending.
///
/// # Errors
/// [`TranslationError::Syntax`] for the guess of an arc that is not eight numbers; [`TranslationError::Unsupported`]
/// for a direction of length zero.
pub(super) fn place_elliptical_arcs(sketch: &mut OpenSketch, guess: &Expr) -> Result<(), TranslationError> {
    let pending = std::mem::take(&mut sketch.elliptical_arcs);
    for arc in pending {
        let Some(values) = guess.get(&arc.id) else {
            sketch.elliptical_arcs.push(arc);
            continue;
        };
        let Expr::List(values) = values else {
            return Err(syntax("the initial guess of an arc of an ellipse"));
        };
        let values: Vec<f64> = values
            .iter()
            .map(|v| {
                v.number()
                    .ok_or_else(|| syntax("a number of the initial guess of an arc of an ellipse"))
            })
            .collect::<Result<_, _>>()?;
        let [cx, cy, dx, dy, a, b, t0, t1]: [f64; ELLIPTICAL_ARC_GUESS_VALUES] = values
            .try_into()
            .map_err(|_| syntax("the eight numbers of the initial guess of an arc of an ellipse"))?;
        let Some(u) = Vec2::new(dx, dy).normalized() else {
            return Err(unsupported("skEllipticalArc without a direction"));
        };
        let v = Vec2::new(-u.y, u.x);
        let (c, a, b) = (Vec2::new(cx, cy) * MM_PER_METRE, a * MM_PER_METRE, b * MM_PER_METRE);
        // The angles as the guess gives them, of one solved arc: an end at or before the start lies a turn later.
        let t1 = match compare_exact(t1, t0, "the angles of one arc as its guess gives them") {
            Ordering::Greater => t1,
            Ordering::Less | Ordering::Equal => t1 + TAU,
        };
        let at = |t: f64| {
            let (sin, cos) = sin_cos(t);
            let p = c + u * (a * cos) + v * (b * sin);
            (p.x, p.y)
        };
        let pair = |p: Vec2| (p.x, p.y);
        let geometry = EntityGeometry::EllipticalArc(EllipticalArcEntity {
            center: sketch.point(pair(c)),
            major: sketch.point(pair(c + u * a)),
            minor: sketch.point(pair(c + v * b)),
            start: sketch.end(at(t0)),
            mid: sketch.point(at((t0 + t1) / 2.0)),
            end: sketch.end(at(t1)),
        });
        sketch.entities.push((arc.id, sketch.edits.len()));
        sketch.edits.push(SketchEdit::AddEntity {
            geometry,
            construction: arc.construction,
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::super::TranslationError;
    use super::super::tests::{ALL_REGIONS, assert_volumes, extrude, translate};

    /// A sketch `F0` on Top with an arc of an ellipse `E0` and the line `E1` from (−20, 0) to (20, 0) mm, with the
    /// statements `guess` after them, extruded by 5 mm.
    fn half_ellipse(guess: &str) -> String {
        format!(
            "var sketch = newSketch(context, id + \"F0\", \
             {{\"sketchPlane\" : qUnion([qCreatedBy(makeId(\"Top.planeOp\"), FACE)])}});\n\
             skEllipticalArc(sketch, \"E0\", {{}});\n\
             skLineSegment(sketch, \"E1\", {{\"start\": v(-20, 0) * mm, \"end\": v(20, 0) * mm}});\n\
             {guess}\nskSolve(sketch);\n{}",
            extrude("F1", ALL_REGIONS, 5.0)
        )
    }

    #[test]
    fn an_arc_of_an_ellipse_lies_where_the_initial_guess_puts_it() {
        // The upper half of the ellipse of the semi-axes 20 along x and 10, from 0 to π counterclockwise, closed by
        // the line: a half ellipse of the area π · 20 · 10 / 2, extruded by 5.
        let program =
            half_ellipse("skSetInitialGuess(sketch, {\"E0\": [0, 0, 1, 0, 0.02, 0.01, 0, 3.141592653589793]});");
        let translation = translate(&program).expect("translated");
        assert!(
            translation.result.is_ok(),
            "{:?}",
            translation.result.as_ref().err().map(|f| &f.error)
        );
        assert_volumes(&translation, &[PI * 20.0 * 10.0 / 2.0 * 5.0]);
        // The same arc with its axis turned by a half turn and the angles moved along: the end before the start runs a
        // turn later, from π to 2π of the turned axis.
        let turned =
            half_ellipse("skSetInitialGuess(sketch, {\"E0\": [0, 0, -1, 0, 0.02, 0.01, 3.141592653589793, 0]});");
        assert_volumes(
            &translate(&turned).expect("translated"),
            &[PI * 20.0 * 10.0 / 2.0 * 5.0],
        );
    }

    #[test]
    fn an_arc_of_an_ellipse_without_an_initial_guess_is_unsupported() {
        match translate(&half_ellipse("")) {
            Err(TranslationError::Unsupported(why)) => assert_eq!(why, "skEllipticalArc without an initial guess"),
            other => panic!("{:?}", other.map(|t| t.result.is_ok())),
        }
    }
}
