//! Constraints of a sketch: geometric conditions and dimensions with a value.
//!
//! Both kinds lie in the same arena, so that the solver reports e.g. contradicting constraints uniformly, by their
//! names. Every variant carries exactly the points and entities it needs, through the type parameters `P` (a point)
//! and `E` (an entity): inside the sketch [`SketchPointId`](crate::SketchPointId) and
//! [`EntityId`](crate::EntityId), at the interface names or references into a batch of edits. Whether an entity has
//! the kind a constraint needs is checked when the constraint is added.
//!
//! Lengths are in mm, angles in rad. Only the constraints of a planar sketch exist; those along z come with spatial
//! sketches.

use std::cmp::Ordering;
use std::convert::Infallible;
use std::f64::consts::{PI, TAU};

use pm_naming::Name;
use pm_numerics::{Vec2, compare_exact};

use crate::id::{EntityId, SketchPointId};

/// A constraint of a sketch with its name.
///
/// Invariant: the points and entities of `constraint` exist in the sketch and have the kinds the variant needs.
/// Established by the editing methods of the sketch.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchConstraint {
    /// Sketch 1 / Constraint 12, given when the constraint is added.
    pub name: Name,
    /// The condition.
    pub constraint: Constraint<SketchPointId, EntityId>,
    /// Addition: where its label is, as the offset from the anchor of the dimension (see
    /// [`crate::DimensionGeometry::anchor`]) in the sketch's coordinates, so that the label moves with the geometry;
    /// none until the user places it. The solver ignores it.
    pub label: Option<Vec2>,
}

/// A condition between points and entities: geometric, or a dimension with a value.
#[derive(Clone, Debug, PartialEq)]
pub enum Constraint<P, E> {
    /// A geometric condition.
    Geometric(GeometricConstraint<P, E>),
    /// A dimension.
    Value(ValueConstraint<P, E>),
}

/// A geometric condition without a value.
#[derive(Clone, Debug, PartialEq)]
pub enum GeometricConstraint<P, E> {
    /// A line parallel to the x axis of the sketch.
    HorizontalLine {
        /// The line.
        line: E,
    },
    /// Two points on a parallel to the x axis.
    HorizontalPoints {
        /// The first point.
        a: P,
        /// The second point.
        b: P,
    },
    /// A line parallel to the y axis of the sketch.
    VerticalLine {
        /// The line.
        line: E,
    },
    /// Two points on a parallel to the y axis.
    VerticalPoints {
        /// The first point.
        a: P,
        /// The second point.
        b: P,
    },
    /// Two parallel lines (in the same or in opposite directions).
    Parallel {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
    },
    /// Two perpendicular lines.
    Perpendicular {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
    },
    /// Two lines on the same straight line.
    Collinear {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
    },
    /// Two curves tangent (G1): at their common end point if they share one, otherwise anywhere.
    Tangent {
        /// The first curve.
        curve_a: E,
        /// The second curve.
        curve_b: E,
    },
    /// Two curves curvature continuous (G2) at their common end point.
    CurvatureContinuous {
        /// The first curve.
        curve_a: E,
        /// The second curve.
        curve_b: E,
    },
    /// Two curves G3 continuous at their common end point.
    G3 {
        /// The first curve.
        curve_a: E,
        /// The second curve.
        curve_b: E,
    },
    /// Circles or arcs with the same centre.
    Concentric {
        /// The first circle or arc.
        a: E,
        /// The second circle or arc.
        b: E,
    },
    /// Two lines of equal length.
    EqualLength {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
    },
    /// Circles or arcs of equal radius.
    EqualRadius {
        /// The first circle or arc.
        a: E,
        /// The second circle or arc.
        b: E,
    },
    /// A point in the middle of a line.
    Midpoint {
        /// The point.
        point: P,
        /// The line.
        line: E,
    },
    /// Two points mirrored at the straight line through a line.
    Symmetric {
        /// The first point.
        a: P,
        /// The second point.
        b: P,
        /// The line.
        line: E,
    },
    /// A point on a curve: on the straight line through a line, on the circle of a circle or an arc.
    PointOnCurve {
        /// The point.
        point: P,
        /// The curve.
        curve: E,
    },
    /// A point that stays where it is.
    Fix {
        /// The point.
        point: P,
    },
}

/// A dimension: a condition with a value, in mm or rad.
#[derive(Clone, Debug, PartialEq)]
pub enum ValueConstraint<P, E> {
    /// The distance between two points.
    PointPointDistance {
        /// The first point.
        a: P,
        /// The second point.
        b: P,
        /// The distance, ≥ 0.
        value: f64,
    },
    /// The distance of a point from the straight line through a line, on the side the point is on.
    PointLineDistance {
        /// The point.
        point: P,
        /// The line.
        line: E,
        /// The distance, ≥ 0.
        value: f64,
    },
    /// The distance between two lines, which it makes parallel: both ends of `line_b` at this distance from the
    /// straight line through `line_a`.
    LineLineDistance {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
        /// The distance, ≥ 0.
        value: f64,
    },
    /// The distance in x, in the direction from `a` to `b` the points have.
    HorizontalDistance {
        /// The first point.
        a: P,
        /// The second point.
        b: P,
        /// The distance, ≥ 0.
        value: f64,
    },
    /// The distance in y, in the direction from `a` to `b` the points have.
    VerticalDistance {
        /// The first point.
        a: P,
        /// The second point.
        b: P,
        /// The distance, ≥ 0.
        value: f64,
    },
    /// The angle between the directions of two lines, in the sense of rotation they have.
    Angle {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
        /// The angle in [0, π].
        value: f64,
        /// Addition: the angle to the reverse direction of `line_b`, the other pair of the four sectors between two
        /// lines (π minus the angle between the directions), so that a dimension can measure the sector it is placed
        /// in without turning a line.
        supplementary: bool,
    },
    /// The radius of a circle or an arc.
    Radius {
        /// The circle or arc.
        circle: E,
        /// The radius, > 0.
        value: f64,
    },
    /// The diameter of a circle or an arc.
    Diameter {
        /// The circle or arc.
        circle: E,
        /// The diameter, > 0.
        value: f64,
    },
    /// The opening angle of an arc, from start to end in its direction. Its own dimension and not an angle between
    /// two lines, because an arc can open beyond 180°.
    ArcAngle {
        /// The arc.
        arc: E,
        /// The opening angle in (0, 2π).
        value: f64,
    },
}

impl<P: Clone, E: Clone> Constraint<P, E> {
    /// The same constraint with every point translated by `point` and every entity by `entity`, or the first error.
    pub fn try_map<Q, F, X>(
        &self,
        mut point: impl FnMut(&P) -> Result<Q, X>,
        mut entity: impl FnMut(&E) -> Result<F, X>,
    ) -> Result<Constraint<Q, F>, X> {
        use GeometricConstraint as G;
        use ValueConstraint as V;
        Ok(match self {
            Constraint::Geometric(g) => Constraint::Geometric(match g {
                G::HorizontalLine { line } => G::HorizontalLine { line: entity(line)? },
                G::HorizontalPoints { a, b } => G::HorizontalPoints {
                    a: point(a)?,
                    b: point(b)?,
                },
                G::VerticalLine { line } => G::VerticalLine { line: entity(line)? },
                G::VerticalPoints { a, b } => G::VerticalPoints {
                    a: point(a)?,
                    b: point(b)?,
                },
                G::Parallel { line_a, line_b } => G::Parallel {
                    line_a: entity(line_a)?,
                    line_b: entity(line_b)?,
                },
                G::Perpendicular { line_a, line_b } => G::Perpendicular {
                    line_a: entity(line_a)?,
                    line_b: entity(line_b)?,
                },
                G::Collinear { line_a, line_b } => G::Collinear {
                    line_a: entity(line_a)?,
                    line_b: entity(line_b)?,
                },
                G::Tangent { curve_a, curve_b } => G::Tangent {
                    curve_a: entity(curve_a)?,
                    curve_b: entity(curve_b)?,
                },
                G::CurvatureContinuous { curve_a, curve_b } => G::CurvatureContinuous {
                    curve_a: entity(curve_a)?,
                    curve_b: entity(curve_b)?,
                },
                G::G3 { curve_a, curve_b } => G::G3 {
                    curve_a: entity(curve_a)?,
                    curve_b: entity(curve_b)?,
                },
                G::Concentric { a, b } => G::Concentric {
                    a: entity(a)?,
                    b: entity(b)?,
                },
                G::EqualLength { line_a, line_b } => G::EqualLength {
                    line_a: entity(line_a)?,
                    line_b: entity(line_b)?,
                },
                G::EqualRadius { a, b } => G::EqualRadius {
                    a: entity(a)?,
                    b: entity(b)?,
                },
                G::Midpoint { point: p, line } => G::Midpoint {
                    point: point(p)?,
                    line: entity(line)?,
                },
                G::Symmetric { a, b, line } => G::Symmetric {
                    a: point(a)?,
                    b: point(b)?,
                    line: entity(line)?,
                },
                G::PointOnCurve { point: p, curve } => G::PointOnCurve {
                    point: point(p)?,
                    curve: entity(curve)?,
                },
                G::Fix { point: p } => G::Fix { point: point(p)? },
            }),
            Constraint::Value(v) => Constraint::Value(match v {
                V::PointPointDistance { a, b, value } => V::PointPointDistance {
                    a: point(a)?,
                    b: point(b)?,
                    value: *value,
                },
                V::PointLineDistance { point: p, line, value } => V::PointLineDistance {
                    point: point(p)?,
                    line: entity(line)?,
                    value: *value,
                },
                V::LineLineDistance { line_a, line_b, value } => V::LineLineDistance {
                    line_a: entity(line_a)?,
                    line_b: entity(line_b)?,
                    value: *value,
                },
                V::HorizontalDistance { a, b, value } => V::HorizontalDistance {
                    a: point(a)?,
                    b: point(b)?,
                    value: *value,
                },
                V::VerticalDistance { a, b, value } => V::VerticalDistance {
                    a: point(a)?,
                    b: point(b)?,
                    value: *value,
                },
                V::Angle {
                    line_a,
                    line_b,
                    value,
                    supplementary,
                } => V::Angle {
                    line_a: entity(line_a)?,
                    line_b: entity(line_b)?,
                    value: *value,
                    supplementary: *supplementary,
                },
                V::Radius { circle, value } => V::Radius {
                    circle: entity(circle)?,
                    value: *value,
                },
                V::Diameter { circle, value } => V::Diameter {
                    circle: entity(circle)?,
                    value: *value,
                },
                V::ArcAngle { arc, value } => V::ArcAngle {
                    arc: entity(arc)?,
                    value: *value,
                },
            }),
        })
    }

    /// The same constraint with every point translated by `point` and every entity by `entity`.
    pub fn map<Q, F>(&self, mut point: impl FnMut(&P) -> Q, mut entity: impl FnMut(&E) -> F) -> Constraint<Q, F> {
        match self.try_map(|p| Ok::<Q, Infallible>(point(p)), |e| Ok::<F, Infallible>(entity(e))) {
            Ok(mapped) => mapped,
            Err(never) => match never {},
        }
    }

    /// The points the constraint refers to, in the order of its fields.
    ///
    /// # Cost
    /// Two allocations.
    pub fn points(&self) -> Vec<P> {
        let mut points = Vec::new();
        self.map(|p| points.push(p.clone()), |_| ());
        points
    }

    /// The entities the constraint refers to, in the order of its fields.
    ///
    /// # Cost
    /// Two allocations.
    pub fn entities(&self) -> Vec<E> {
        let mut entities = Vec::new();
        self.map(|_| (), |e| entities.push(e.clone()));
        entities
    }

    /// The value of a dimension; empty for a geometric constraint.
    pub fn value(&self) -> Option<f64> {
        match self {
            Constraint::Geometric(_) => None,
            Constraint::Value(v) => Some(match v {
                ValueConstraint::PointPointDistance { value, .. }
                | ValueConstraint::PointLineDistance { value, .. }
                | ValueConstraint::LineLineDistance { value, .. }
                | ValueConstraint::HorizontalDistance { value, .. }
                | ValueConstraint::VerticalDistance { value, .. }
                | ValueConstraint::Angle { value, .. }
                | ValueConstraint::Radius { value, .. }
                | ValueConstraint::Diameter { value, .. }
                | ValueConstraint::ArcAngle { value, .. } => *value,
            }),
        }
    }

    /// The same dimension with another value; empty for a geometric constraint.
    ///
    /// # Preconditions
    /// `value` is valid for the dimension (see [`Constraint::assert_valid_value`]).
    pub fn with_value(&self, value: f64) -> Option<Constraint<P, E>> {
        let mut changed = self.clone();
        let Constraint::Value(v) = &mut changed else {
            return None;
        };
        match v {
            ValueConstraint::PointPointDistance { value: slot, .. }
            | ValueConstraint::PointLineDistance { value: slot, .. }
            | ValueConstraint::LineLineDistance { value: slot, .. }
            | ValueConstraint::HorizontalDistance { value: slot, .. }
            | ValueConstraint::VerticalDistance { value: slot, .. }
            | ValueConstraint::Angle { value: slot, .. }
            | ValueConstraint::Radius { value: slot, .. }
            | ValueConstraint::Diameter { value: slot, .. }
            | ValueConstraint::ArcAngle { value: slot, .. } => *slot = value,
        }
        changed.assert_valid_value();
        Some(changed)
    }

    /// Asserts the precondition on the value of a dimension: finite; distances ≥ 0; radius and diameter > 0; an
    /// angle in [0, π]; an opening angle in (0, 2π). The application validates what a user types before it reaches
    /// the sketch.
    pub fn assert_valid_value(&self) {
        let Constraint::Value(v) = self else {
            return;
        };
        // Where a finite value lies against a bound of the range of its dimension.
        let against = |value: f64, bound: f64| {
            compare_exact(
                value,
                bound,
                "a value as the user gives it, checked against the rule of its dimension: the bound is the rule",
            )
        };
        let (valid, value) = match *v {
            ValueConstraint::PointPointDistance { value, .. }
            | ValueConstraint::PointLineDistance { value, .. }
            | ValueConstraint::LineLineDistance { value, .. }
            | ValueConstraint::HorizontalDistance { value, .. }
            | ValueConstraint::VerticalDistance { value, .. } => {
                (value.is_finite() && against(value, 0.0) != Ordering::Less, value)
            }
            ValueConstraint::Radius { value, .. } | ValueConstraint::Diameter { value, .. } => {
                (value.is_finite() && against(value, 0.0) == Ordering::Greater, value)
            }
            ValueConstraint::Angle { value, .. } => (
                value.is_finite() && against(value, 0.0) != Ordering::Less && against(value, PI) != Ordering::Greater,
                value,
            ),
            ValueConstraint::ArcAngle { value, .. } => (
                value.is_finite() && against(value, 0.0) == Ordering::Greater && against(value, TAU) == Ordering::Less,
                value,
            ),
        };
        assert!(valid, "the value {value} of the dimension is out of its range");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn references_are_listed_in_field_order() {
        let c: Constraint<u32, char> = Constraint::Geometric(GeometricConstraint::Symmetric { a: 1, b: 2, line: 'L' });
        assert_eq!(c.points(), vec![1, 2]);
        assert_eq!(c.entities(), vec!['L']);
        assert_eq!(c.value(), None);
        assert_eq!(c.with_value(1.0), None);
        let mapped = c.map(|p| p + 10, |e| e.to_ascii_lowercase());
        assert_eq!(
            mapped,
            Constraint::Geometric(GeometricConstraint::Symmetric {
                a: 11,
                b: 12,
                line: 'l'
            })
        );
    }

    #[test]
    fn a_dimension_changes_its_value() {
        let c: Constraint<u32, char> = Constraint::Value(ValueConstraint::Radius {
            circle: 'C',
            value: 2.0,
        });
        assert_eq!(c.value(), Some(2.0));
        let changed = c.with_value(3.0).expect("a dimension");
        assert_eq!(changed.value(), Some(3.0));
        assert_eq!(changed.entities(), vec!['C']);
    }

    #[test]
    #[should_panic(expected = "out of its range")]
    fn a_negative_radius_is_a_bug() {
        let c: Constraint<u32, char> = Constraint::Value(ValueConstraint::Radius {
            circle: 'C',
            value: 2.0,
        });
        let _ = c.with_value(-1.0);
    }
}
