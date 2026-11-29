//! The sketch fillet: the corner where two lines end rounded by an arc of a radius, the same edit in the planar and in
//! the spatial sketch.
//!
//! **Rule:** an arc of radius r tangent to both lines, on the inner side of their angle; the lines end where it
//! touches them (the new points T₁ and T₂ replace the corner C as their ends). The arc gets `Tangent` with each line
//! and a `Radius` of r; C stays as the virtual sharp, held on both straight lines by two `PointOnCurve`, so that what
//! held the corner still holds it. Everything is placed at the stored positions and solved with the batch.
//!
//! **Construction** at the stored positions, with d₁ and d₂ the unit directions from C to the far ends of the lines and
//! θ the angle between them: T = C + d · r · (1 + cos θ) / sin θ (the distance r · cot(θ/2) from the corner), the
//! centre C + b · r / sin(θ/2) on the bisector b = (d₁ + d₂) / |d₁ + d₂|, the middle of the arc the centre − b · r.
//!
//! | Corner | Result |
//! |---|---|
//! | two lines end at C, at an angle | the arc, the lines shortened to T₁ and T₂, C on both straight lines |
//! | another entity refers to C, or one of the two is no line | [`SketchError::WrongEntityKind`] with its name |
//! | fewer than two entities end at C | [`SketchError::WrongEntityKind`] with the name of C |
//! | the lines parallel at C (the angle times the shorter line within the linear resolution) | [`SketchError::Degenerate`] with the name of C |
//! | a tangent point at or beyond the far end of its line | [`SketchError::Degenerate`] with the name of the line |
//! | a radius within the linear resolution | [`SketchError::Degenerate`] with the name of C |
//! | a line of a derivation | [`SketchError::Derived`] |
//! | a radius not positive or not finite | [`SketchError::OutOfRange`] |
//!
//! The arc is construction geometry if both lines are. Not included: fillets with arcs, of two picked entities, and
//! the sketch chamfer.

use pm_naming::Name;
use pm_numerics::{Comparison, LINEAR_RESOLUTION, classify, smaller_exact, sqrt};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::curve::beyond_resolution;
use crate::entity::{ArcEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// The number of objects a fillet creates: the arc, its four points (centre, start, middle, end) and its five
/// constraints (two tangencies, the corner on both lines, the radius).
pub const FILLET_CREATES: usize = 10;

impl Sketch {
    /// Rounds the corner `corner` by an arc of `radius` (see the module) in this working copy and returns the names it
    /// created: the arc, its centre, its start (on the first line, the one with the smaller ID), its middle, its end,
    /// then the two `Tangent`, the two `PointOnCurve` of the corner and the `Radius`.
    ///
    /// # Errors
    /// Those of the table of the module.
    ///
    /// # Cost
    /// O(entities) to find the lines at the corner, O(1) to place the arc.
    pub(crate) fn fillet_corner(&mut self, corner: SketchPointId, radius: f64) -> Result<Vec<Name>, SketchError> {
        if !ValueRange::Positive.contains(radius) {
            return Err(SketchError::OutOfRange(ValueRange::Positive));
        }
        let lines = self.corner_lines(corner)?;
        for &line in &lines {
            self.refuse_derived(line)?;
        }
        let c = self.point(corner).position;
        let far = lines.map(|line| {
            let l = self.entity(line).geometry.line();
            let other = if l.start == corner { l.end } else { l.start };
            self.point(other).position
        });
        let lengths = far.map(|p| (p - c).length());
        let directions = [0, 1].map(|k| (far[k] - c) * (1.0 / lengths[k]));
        let shorter = smaller_exact(
            lengths[0],
            lengths[1],
            "the shorter of two lines as a lever: at a tie either",
        );
        if directions[0].is_parallel_within(directions[1], shorter, LINEAR_RESOLUTION) {
            return Err(SketchError::Degenerate(self.point(corner).name.clone()));
        }
        if !beyond_resolution(radius) {
            return Err(SketchError::Degenerate(self.point(corner).name.clone()));
        }
        let cos = directions[0].dot(directions[1]);
        let sin = directions[0].cross(directions[1]).length();
        let reach = radius * (1.0 + cos) / sin;
        for k in 0..2 {
            match classify(lengths[k] - reach, LINEAR_RESOLUTION) {
                Comparison::Greater => {}
                Comparison::Less | Comparison::Within => {
                    return Err(SketchError::Degenerate(self.entity(lines[k]).name.clone()));
                }
            }
        }
        let sum = directions[0] + directions[1];
        let bisector = sum * (1.0 / sum.length());
        let half_sin = sqrt((1.0 - cos) / 2.0);
        let center = c + bisector * (radius / half_sin);
        let touches = directions.map(|d| c + d * reach);
        let mid = center - bisector * radius;
        let construction = lines.iter().all(|&l| self.entity(l).construction);

        let (center_id, center_name) = self.insert_point(center);
        let (t1, t1_name) = self.insert_point(touches[0]);
        let (mid_id, mid_name) = self.insert_point(mid);
        let (t2, t2_name) = self.insert_point(touches[1]);
        for (line, touch) in lines.into_iter().zip([t1, t2]) {
            let l = self.entity(line).geometry.line();
            let shortened = if l.start == corner {
                LineEntity {
                    start: touch,
                    end: l.end,
                }
            } else {
                LineEntity {
                    start: l.start,
                    end: touch,
                }
            };
            self.set_geometry(line, EntityGeometry::Line(shortened));
        }
        let geometry = EntityGeometry::Arc(ArcEntity {
            center: center_id,
            start: t1,
            mid: mid_id,
            end: t2,
        });
        let arc_name = self.new_entity_name(geometry.token());
        let arc = self.insert_checked_entity(arc_name.clone(), geometry, construction)?;
        let mut created = vec![arc_name, center_name, t1_name, mid_name, t2_name];
        let constraints = [
            Constraint::Geometric(GeometricConstraint::Tangent {
                curve_a: lines[0],
                curve_b: arc,
            }),
            Constraint::Geometric(GeometricConstraint::Tangent {
                curve_a: lines[1],
                curve_b: arc,
            }),
            Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: corner,
                curve: lines[0],
            }),
            Constraint::Geometric(GeometricConstraint::PointOnCurve {
                point: corner,
                curve: lines[1],
            }),
            Constraint::Value(ValueConstraint::Radius {
                circle: arc,
                value: radius,
            }),
        ];
        for constraint in constraints {
            self.check_constraint(&constraint)?;
            created.push(self.insert_constraint(constraint).1);
        }
        assert_eq!(
            created.len(),
            FILLET_CREATES,
            "a fillet creates its arc, four points and five constraints"
        );
        Ok(created)
    }

    /// The two lines that end at `corner`, ascending by ID.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with the name of an entity that refers to the corner but is no line ending
    /// there or is a third one, or with the name of the corner if fewer than two do.
    fn corner_lines(&self, corner: SketchPointId) -> Result<[EntityId; 2], SketchError> {
        let entities = self.entities_on_point(corner);
        let ends_there = |e: EntityId| match &self.entity(e).geometry {
            EntityGeometry::Line(l) => l.start == corner || l.end == corner,
            _ => false,
        };
        if let Some(&other) = entities.iter().find(|&&e| !ends_there(e)) {
            return Err(SketchError::WrongEntityKind(self.entity(other).name.clone()));
        }
        match entities[..] {
            [a, b] => Ok([a, b]),
            [_, _, third, ..] => Err(SketchError::WrongEntityKind(self.entity(third).name.clone())),
            _ => Err(SketchError::WrongEntityKind(self.point(corner).name.clone())),
        }
    }
}

#[cfg(test)]
mod tests {
    use pm_geometry::CurveEval;
    use pm_numerics::Vec3;

    use super::*;
    use crate::edit::{SketchEdit, SketchRef};
    use crate::test_support::{SOLVED, created, empty, entity_id, ground, position, sketch_name};

    /// The edits of two lines from `a` and from `b` to the corner `c`: points a (edit 0), c (1), b (2), the lines a–c
    /// (3) and c–b (4).
    fn corner(a: Vec3, c: Vec3, b: Vec3, construction: bool) -> Vec<SketchEdit> {
        let line = |start, end| SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(start, 0),
                end: created(end, 0),
            }),
            construction,
        };
        vec![
            SketchEdit::AddPoint { position: a },
            SketchEdit::AddPoint { position: c },
            SketchEdit::AddPoint { position: b },
            line(0, 1),
            line(1, 2),
        ]
    }

    fn fillet(radius: f64) -> SketchEdit {
        SketchEdit::Fillet {
            corner: created(1, 0),
            radius,
        }
    }

    /// The ends of a line.
    fn ends(s: &Sketch, line: &Name) -> (Vec3, Vec3) {
        let l = s.entity(entity_id(s, line)).geometry.line();
        (s.point(l.start).position, s.point(l.end).position)
    }

    #[test]
    fn a_right_corner_in_the_plane_gets_an_arc_and_keeps_its_freedom() {
        let edits = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(5.0, 15.0, 0.0),
            false,
        );
        let (before, _) = empty().edit(&edits).expect("two lines");
        let mut with = edits.clone();
        with.push(fillet(2.0));
        let (s, c) = empty().edit(&with).expect("the corner is rounded");
        assert_eq!(c[5].len(), FILLET_CREATES);
        assert_eq!(before.analysis().degrees_of_freedom, 6);
        assert_eq!(s.analysis().degrees_of_freedom, 6);
        let [arc, center, start, mid, end] = [0, 1, 2, 3, 4].map(|k| c[5][k].clone());
        assert!(position(&s, &center).coincides(Vec3::new(7.0, 7.0, 0.0), SOLVED));
        assert!(position(&s, &start).coincides(Vec3::new(7.0, 5.0, 0.0), SOLVED));
        assert!(position(&s, &end).coincides(Vec3::new(5.0, 7.0, 0.0), SOLVED));
        let half = 2.0 / sqrt(2.0);
        assert!(position(&s, &mid).coincides(Vec3::new(7.0 - half, 7.0 - half, 0.0), SOLVED));
        // The lines end at the arc, and the corner stays where it was, on both.
        assert!(ends(&s, &c[3][0]).1.coincides(Vec3::new(7.0, 5.0, 0.0), SOLVED));
        assert!(ends(&s, &c[4][0]).0.coincides(Vec3::new(5.0, 7.0, 0.0), SOLVED));
        assert!(position(&s, &c[1][0]).coincides(Vec3::new(5.0, 5.0, 0.0), SOLVED));
        let curve = s.entity_curve(entity_id(&s, &arc)).expect("a curve").expect("an arc");
        assert!((curve.t1 - curve.t0 - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        assert!(!s.entity(entity_id(&s, &arc)).construction);
    }

    #[test]
    fn a_corner_in_space_gets_an_arc_in_the_plane_of_its_lines() {
        let (a, c, b) = (
            Vec3::new(6.0, 2.0, 3.0),
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(1.0, 5.0, 7.0),
        );
        let edits = corner(a, c, b, false);
        let spatial = Sketch::new_spatial(sketch_name(), ground());
        let (before, _) = spatial.edit(&edits).expect("two lines");
        let mut with = edits.clone();
        with.push(fillet(1.5));
        let (s, names) = spatial.edit(&with).expect("the corner is rounded");
        assert_eq!(before.analysis().degrees_of_freedom, 9);
        assert_eq!(s.analysis().degrees_of_freedom, 9);
        let arc = entity_id(&s, &names[5][0]);
        let curve = s.entity_curve(arc).expect("a curve").expect("an arc");
        // The arc leaves each line along it: its tangents at its ends are those of the lines.
        let (s1, e1) = ends(&s, &names[3][0]);
        let (s2, e2) = ends(&s, &names[4][0]);
        let along = |d: Vec3| d * (1.0 / d.length());
        let t0 = along(curve.curve.derivative(curve.t0));
        let t1 = along(curve.curve.derivative(curve.t1));
        assert!(t0.cross(along(e1 - s1)).length() < 1e-9);
        assert!(t1.cross(along(e2 - s2)).length() < 1e-9);
        assert!(curve.curve.eval(curve.t0).coincides(e1, SOLVED));
        assert!(curve.curve.eval(curve.t1).coincides(s2, SOLVED));
        let normal = (a - c).cross(b - c);
        assert!((curve.curve.eval((curve.t0 + curve.t1) / 2.0) - c).dot(normal).abs() < SOLVED * normal.length());
    }

    #[test]
    fn the_arc_of_two_construction_lines_is_construction() {
        let mut edits = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(5.0, 15.0, 0.0),
            true,
        );
        edits.push(fillet(2.0));
        let (s, c) = empty().edit(&edits).expect("the corner is rounded");
        assert!(s.entity(entity_id(&s, &c[5][0])).construction);
    }

    #[test]
    fn a_corner_that_takes_no_arc_is_refused() {
        let right = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(5.0, 15.0, 0.0),
            false,
        );
        let (s, c) = empty().edit(&right).expect("two lines");
        let refused = |edit: SketchEdit| s.edit(&[edit]).err();
        let at = |radius| SketchEdit::Fillet {
            corner: SketchRef::Name(c[1][0].clone()),
            radius,
        };
        assert_eq!(refused(at(-1.0)), Some(SketchError::OutOfRange(ValueRange::Positive)));
        assert_eq!(refused(at(10.0)), Some(SketchError::Degenerate(c[3][0].clone())));
        assert_eq!(
            refused(at(LINEAR_RESOLUTION / 2.0)),
            Some(SketchError::Degenerate(c[1][0].clone()))
        );
        // A far end is no corner of two lines.
        let far = SketchEdit::Fillet {
            corner: SketchRef::Name(c[0][0].clone()),
            radius: 1.0,
        };
        assert_eq!(refused(far), Some(SketchError::WrongEntityKind(c[0][0].clone())));
        // Two lines straight on have no corner to round.
        let mut straight = corner(
            Vec3::new(15.0, 5.0, 0.0),
            Vec3::new(5.0, 5.0, 0.0),
            Vec3::new(-5.0, 5.0, 0.0),
            false,
        );
        straight.push(fillet(1.0));
        assert!(matches!(empty().edit(&straight), Err(SketchError::Degenerate(_))));
        // A third line at the corner.
        let mut three = right.clone();
        three.push(SketchEdit::AddPoint {
            position: Vec3::new(-5.0, -5.0, 0.0),
        });
        three.push(SketchEdit::AddEntity {
            geometry: EntityGeometry::Line(LineEntity {
                start: created(1, 0),
                end: created(5, 0),
            }),
            construction: false,
        });
        three.push(fillet(1.0));
        assert!(matches!(empty().edit(&three), Err(SketchError::WrongEntityKind(_))));
    }
}
