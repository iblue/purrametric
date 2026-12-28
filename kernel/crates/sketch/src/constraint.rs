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

use pm_expression::{Expression, NumberKind};
use pm_naming::Name;
use pm_numerics::{Vec3, compare_exact};

use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::quantity::Axis;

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
    /// Where its label is, as the offset from the anchor of the dimension (see
    /// [`crate::DimensionGeometry::anchor`]) in the sketch's coordinates (z = 0 in a planar sketch), so that the
    /// label moves with the geometry; none until the user places it. The solver ignores it.
    pub label: Option<Vec3>,
    /// The expression of variables of the part whose value the dimension holds, of a dimension driven by one; none
    /// for every other constraint. Whoever applies the variables of the part sets the value; the solver ignores it.
    pub expression: Option<Expression>,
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
    /// A line parallel to the z axis of the sketch, in a spatial sketch.
    DepthLine {
        /// The line.
        line: E,
    },
    /// Two points on a parallel to the z axis, in a spatial sketch.
    DepthPoints {
        /// The first point.
        a: P,
        /// The second point.
        b: P,
    },
    /// A point on a plane of a spatial sketch (a [`crate::FixedPlaneEntity`]).
    PointOnPlane {
        /// The point.
        point: P,
        /// The plane.
        plane: E,
    },
    /// A line on a plane of a spatial sketch: both of its ends on it.
    LineOnPlane {
        /// The line.
        line: E,
        /// The plane.
        plane: E,
    },
    /// Two parallel lines (in the same or in opposite directions).
    Parallel {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
    },
    /// Two curves at a right angle, at least one of them a line: two lines wherever they lie; a line and a circle or an
    /// arc, whose centre the straight line then runs through, in a spatial sketch across the tangent of the arc at an
    /// end they share; a line and a fixed curve, across its tangent at a point the sketch puts on both; a line and a
    /// conic, at an end of it on the line, or a spline by control points, at an end they share. An edit may name a
    /// spline through points for a curve: it stands for the leg of its end that lies on the other curve
    /// ([`crate::Sketch::relate_spline_ends`]), which the constraint in the sketch then holds.
    Perpendicular {
        /// The first curve.
        curve_a: E,
        /// The second curve.
        curve_b: E,
    },
    /// Two lines on the same straight line.
    Collinear {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
    },
    /// Two curves tangent (G1): at their common point if the sketch puts a point on both, otherwise anywhere; a fixed
    /// curve only at such a point (an end, or a point held on it), a conic only at an end of it on the other curve, a
    /// spline by control points only at an end where the two meet. An edit may name a spline through points for a
    /// curve: it stands for the leg of its end that lies on the other curve ([`crate::Sketch::relate_spline_ends`]),
    /// which the constraint in the sketch then holds.
    Tangent {
        /// The first curve.
        curve_a: E,
        /// The second curve.
        curve_b: E,
    },
    /// Two curves curvature continuous (G2) at their common end point, which holds their tangency: any two of arcs,
    /// conics, fixed curves and splines by control points but two fixed curves, and a line with another line or with a
    /// spline by control points, as nothing else can be straight at its end.
    CurvatureContinuous {
        /// The first curve.
        curve_a: E,
        /// The second curve.
        curve_b: E,
    },
    /// Two curves G3 continuous at their common end point, which holds G2: of the same pairs as
    /// [`GeometricConstraint::CurvatureContinuous`].
    G3 {
        /// The first curve.
        curve_a: E,
        /// The second curve.
        curve_b: E,
    },
    /// Circles, ellipses or arcs of them with the same centre ([`crate::EntityGeometry::center`]).
    Concentric {
        /// The first curve.
        a: E,
        /// The second curve.
        b: E,
    },
    /// Two lines of equal length.
    EqualLength {
        /// The first line.
        line_a: E,
        /// The second line.
        line_b: E,
    },
    /// Two pairs of points of the same distance: `b` as far from `a` as `d` from `c`, e.g. the ends of a chamfer from
    /// the sharp corner. The pairs may share a point.
    EqualDistance {
        /// The start of the first distance.
        a: P,
        /// The end of the first distance.
        b: P,
        /// The start of the second distance.
        c: P,
        /// The end of the second distance.
        d: P,
    },
    /// Circles or arcs of equal radius.
    EqualRadius {
        /// The first circle or arc.
        a: E,
        /// The second circle or arc.
        b: E,
    },
    /// A point in the middle of a curve with two ends: where the curve halves its length. A line (the mean of its
    /// ends), an arc (at half its opening angle) or a fixed curve with ends. For a curve projected to a
    /// point entity, the point itself.
    Midpoint {
        /// The point.
        point: P,
        /// The curve.
        curve: E,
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
    /// A point on a curve: on the straight line through a line, on the circle of a circle or an arc, on the whole
    /// ellipse, parabola or hyperbola of an arc of one, on a spline or a fixed curve, on the tangent at an end beyond
    /// it. On a curve projected to a point entity, the point itself.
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

/// What a relation holds along an axis of the sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum OnAxis<P, E> {
    /// A line parallel to the axis.
    Line(Axis, E),
    /// Two points on a parallel to the axis.
    Points(Axis, [P; 2]),
}

impl<P, E> OnAxis<P, E> {
    /// The axis.
    pub(crate) fn axis(&self) -> Axis {
        match self {
            OnAxis::Line(axis, _) | OnAxis::Points(axis, _) => *axis,
        }
    }
}

impl<P, E> From<OnAxis<P, E>> for GeometricConstraint<P, E> {
    /// The relation that holds it, the inverse of [`Constraint::on_axis`].
    fn from(on_axis: OnAxis<P, E>) -> GeometricConstraint<P, E> {
        match on_axis {
            OnAxis::Line(Axis::X, line) => GeometricConstraint::HorizontalLine { line },
            OnAxis::Line(Axis::Y, line) => GeometricConstraint::VerticalLine { line },
            OnAxis::Line(Axis::Z, line) => GeometricConstraint::DepthLine { line },
            OnAxis::Points(Axis::X, [a, b]) => GeometricConstraint::HorizontalPoints { a, b },
            OnAxis::Points(Axis::Y, [a, b]) => GeometricConstraint::VerticalPoints { a, b },
            OnAxis::Points(Axis::Z, [a, b]) => GeometricConstraint::DepthPoints { a, b },
        }
    }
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
    /// The distance in z, in the direction from `a` to `b` the points have, in a spatial sketch.
    DepthDistance {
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
        /// The angle to the reverse direction of `line_b`, the other pair of the four sectors between two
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
    /// The fullness ρ of a conic: how far its shoulder lies from the middle of its chord towards its apex, as a
    /// fraction of that way ([`crate::ConicEntity`]).
    Rho {
        /// The conic.
        conic: E,
        /// The fullness, in (0, 1).
        value: f64,
    },
    /// The distance from `a` to `b` as a multiple of a `parts`-th of the distance from `c` to `d`, e.g. the tension
    /// of an end of a bridge: its first leg over the chord between its ends divided by its degree.
    DistanceRatio {
        /// The start of the measured distance.
        a: P,
        /// The end of the measured distance.
        b: P,
        /// The start of the reference distance.
        c: P,
        /// The end of the reference distance.
        d: P,
        /// The number of equal parts of the reference distance the value counts in, ≥ 1.
        parts: u32,
        /// The ratio, > 0.
        value: f64,
    },
    /// The point on the curve at the fraction `value` of its range, by its parameter: the contact of a bridge inside a
    /// curve. A line, an arc, a spline by control points or a fixed curve with ends.
    CurveFraction {
        /// The point.
        point: P,
        /// The curve.
        curve: E,
        /// The fraction, in (0, 1).
        value: f64,
    },
}

impl<P, E: Copy> Constraint<P, E> {
    /// The two curves of a constraint that joins them smoothly and the order in which it does: 1 for a tangency, 2 for
    /// a curvature continuity, 3 for a G3; none for any other constraint.
    pub(crate) fn smooth_joint(&self) -> Option<([E; 2], usize)> {
        use GeometricConstraint as G;
        match *self {
            Constraint::Geometric(G::Tangent { curve_a, curve_b }) => Some(([curve_a, curve_b], 1)),
            Constraint::Geometric(G::CurvatureContinuous { curve_a, curve_b }) => Some(([curve_a, curve_b], 2)),
            Constraint::Geometric(G::G3 { curve_a, curve_b }) => Some(([curve_a, curve_b], 3)),
            _ => None,
        }
    }

    /// The two curves of a constraint on the directions two curves have where they meet: of one that joins them
    /// smoothly ([`Constraint::smooth_joint`]), or of two curves at a right angle; none for any other constraint.
    pub(crate) fn meeting_curves(&self) -> Option<[E; 2]> {
        match *self {
            Constraint::Geometric(GeometricConstraint::Perpendicular { curve_a, curve_b }) => Some([curve_a, curve_b]),
            _ => self.smooth_joint().map(|(curves, _)| curves),
        }
    }
}

impl<P, E: PartialEq> Constraint<P, E> {
    /// Whether the constraint holds only on the whole of `curve`, one of its entities, and not on any piece of it: a
    /// constraint on its length, on its middle or on a share of it does, and one that puts something on the curve does
    /// where the curve ends at its ends, as a point may lie on another piece. All others hold on the line or the circle
    /// a piece lies on as well.
    ///
    /// # Parameters
    /// - `curve`: the entity.
    /// - `runs_on`: whether a point held on the curve may lie beyond its ends, as on a line or an arc; false for a
    ///   fixed curve.
    pub(crate) fn needs_whole(&self, curve: &E, runs_on: bool) -> bool {
        use GeometricConstraint as G;
        use ValueConstraint as V;
        match self {
            Constraint::Geometric(G::Midpoint { curve: on, .. })
            | Constraint::Value(
                V::ArcAngle { arc: on, .. } | V::Rho { conic: on, .. } | V::CurveFraction { curve: on, .. },
            ) => on == curve,
            Constraint::Geometric(G::EqualLength { line_a, line_b }) => line_a == curve || line_b == curve,
            Constraint::Geometric(G::PointOnCurve { curve: on, .. }) => !runs_on && on == curve,
            Constraint::Geometric(
                G::Tangent { curve_a, curve_b }
                | G::Perpendicular { curve_a, curve_b }
                | G::CurvatureContinuous { curve_a, curve_b }
                | G::G3 { curve_a, curve_b },
            ) => !runs_on && (curve_a == curve || curve_b == curve),
            Constraint::Geometric(
                G::HorizontalLine { .. }
                | G::HorizontalPoints { .. }
                | G::VerticalLine { .. }
                | G::VerticalPoints { .. }
                | G::DepthLine { .. }
                | G::DepthPoints { .. }
                | G::PointOnPlane { .. }
                | G::LineOnPlane { .. }
                | G::Parallel { .. }
                | G::Collinear { .. }
                | G::Concentric { .. }
                | G::EqualDistance { .. }
                | G::EqualRadius { .. }
                | G::Symmetric { .. }
                | G::Fix { .. },
            )
            | Constraint::Value(
                V::PointPointDistance { .. }
                | V::PointLineDistance { .. }
                | V::LineLineDistance { .. }
                | V::HorizontalDistance { .. }
                | V::VerticalDistance { .. }
                | V::DepthDistance { .. }
                | V::Angle { .. }
                | V::Radius { .. }
                | V::Diameter { .. }
                | V::DistanceRatio { .. },
            ) => false,
        }
    }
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
                G::DepthLine { line } => G::DepthLine { line: entity(line)? },
                G::PointOnPlane { point: p, plane } => G::PointOnPlane {
                    point: point(p)?,
                    plane: entity(plane)?,
                },
                G::LineOnPlane { line, plane } => G::LineOnPlane {
                    line: entity(line)?,
                    plane: entity(plane)?,
                },
                G::DepthPoints { a, b } => G::DepthPoints {
                    a: point(a)?,
                    b: point(b)?,
                },
                G::Parallel { line_a, line_b } => G::Parallel {
                    line_a: entity(line_a)?,
                    line_b: entity(line_b)?,
                },
                G::Perpendicular { curve_a, curve_b } => G::Perpendicular {
                    curve_a: entity(curve_a)?,
                    curve_b: entity(curve_b)?,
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
                G::EqualDistance { a, b, c, d } => G::EqualDistance {
                    a: point(a)?,
                    b: point(b)?,
                    c: point(c)?,
                    d: point(d)?,
                },
                G::EqualRadius { a, b } => G::EqualRadius {
                    a: entity(a)?,
                    b: entity(b)?,
                },
                G::Midpoint { point: p, curve } => G::Midpoint {
                    point: point(p)?,
                    curve: entity(curve)?,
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
                V::DepthDistance { a, b, value } => V::DepthDistance {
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
                V::Rho { conic, value } => V::Rho {
                    conic: entity(conic)?,
                    value: *value,
                },
                V::DistanceRatio {
                    a,
                    b,
                    c,
                    d,
                    parts,
                    value,
                } => V::DistanceRatio {
                    a: point(a)?,
                    b: point(b)?,
                    c: point(c)?,
                    d: point(d)?,
                    parts: *parts,
                    value: *value,
                },
                V::CurveFraction { point: p, curve, value } => V::CurveFraction {
                    point: point(p)?,
                    curve: entity(curve)?,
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

    /// What the constraint holds along an axis of the sketch; none of one that says nothing of an axis.
    pub(crate) fn on_axis(&self) -> Option<OnAxis<P, E>> {
        use GeometricConstraint as G;
        let line = |axis, line: &E| Some(OnAxis::Line(axis, line.clone()));
        let points = |axis, a: &P, b: &P| Some(OnAxis::Points(axis, [a.clone(), b.clone()]));
        match self {
            Constraint::Geometric(G::HorizontalLine { line: l }) => line(Axis::X, l),
            Constraint::Geometric(G::VerticalLine { line: l }) => line(Axis::Y, l),
            Constraint::Geometric(G::DepthLine { line: l }) => line(Axis::Z, l),
            Constraint::Geometric(G::HorizontalPoints { a, b }) => points(Axis::X, a, b),
            Constraint::Geometric(G::VerticalPoints { a, b }) => points(Axis::Y, a, b),
            Constraint::Geometric(G::DepthPoints { a, b }) => points(Axis::Z, a, b),
            _ => None,
        }
    }

    /// The entities whose direction the constraint takes where they are lines, in the order of its fields: it relates
    /// something else to the straight line on which they lie, which a line without a length does not have. A constraint
    /// of the length of a line, of its middle or of its own direction in the sketch is none of these.
    ///
    /// # Returns
    /// The entities, of any kind the constraint takes there: a tangency names its two curves, lines or not.
    ///
    /// # Cost
    /// Two allocations at most.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{Constraint, GeometricConstraint as G, ValueConstraint as V};
    ///
    /// let away: Constraint<u32, char> = Constraint::Value(V::PointLineDistance { point: 1, line: 'L', value: 2.0 });
    /// assert_eq!(away.directions(), ['L']);
    /// // The middle of a line without a length lies where its ends do.
    /// let middle: Constraint<u32, char> = Constraint::Geometric(G::Midpoint { point: 1, curve: 'L' });
    /// assert!(middle.directions().is_empty());
    /// ```
    pub fn directions(&self) -> Vec<E> {
        use GeometricConstraint as G;
        use ValueConstraint as V;
        match self {
            Constraint::Geometric(
                G::Parallel { .. }
                | G::Perpendicular { .. }
                | G::Collinear { .. }
                | G::Tangent { .. }
                | G::CurvatureContinuous { .. }
                | G::G3 { .. }
                | G::Symmetric { .. }
                | G::PointOnCurve { .. },
            )
            | Constraint::Value(V::PointLineDistance { .. } | V::LineLineDistance { .. } | V::Angle { .. }) => {
                self.entities()
            }
            Constraint::Geometric(
                G::HorizontalLine { .. }
                | G::HorizontalPoints { .. }
                | G::VerticalLine { .. }
                | G::VerticalPoints { .. }
                | G::DepthLine { .. }
                | G::DepthPoints { .. }
                | G::PointOnPlane { .. }
                | G::LineOnPlane { .. }
                | G::Concentric { .. }
                | G::EqualLength { .. }
                | G::EqualDistance { .. }
                | G::EqualRadius { .. }
                | G::Midpoint { .. }
                | G::Fix { .. },
            )
            | Constraint::Value(
                V::PointPointDistance { .. }
                | V::HorizontalDistance { .. }
                | V::VerticalDistance { .. }
                | V::DepthDistance { .. }
                | V::Radius { .. }
                | V::Diameter { .. }
                | V::ArcAngle { .. }
                | V::Rho { .. }
                | V::DistanceRatio { .. }
                | V::CurveFraction { .. },
            ) => Vec::new(),
        }
    }

    /// The point the constraint holds on the curve of an entity, with the entity: of `PointOnCurve`, of `Midpoint` (the
    /// middle of a curve lies on it) and of `CurveFraction`; none of any other constraint. Two curves have such a point
    /// in common where they meet by a constraint and not by a point both are built on.
    ///
    /// # Returns
    /// The point and the entity.
    ///
    /// # Examples
    /// ```
    /// use pm_sketch::{Constraint, GeometricConstraint};
    ///
    /// use GeometricConstraint as G;
    /// let on: Constraint<u32, char> = Constraint::Geometric(G::PointOnCurve { point: 1, curve: 'C' });
    /// assert_eq!(on.held_on_curve(), Some((1, 'C')));
    /// // A fixed point lies where it is, on no curve.
    /// let fix: Constraint<u32, char> = Constraint::Geometric(G::Fix { point: 1 });
    /// assert_eq!(fix.held_on_curve(), None);
    /// ```
    pub fn held_on_curve(&self) -> Option<(P, E)> {
        match self {
            Constraint::Geometric(
                GeometricConstraint::PointOnCurve { point, curve: entity }
                | GeometricConstraint::Midpoint { point, curve: entity },
            )
            | Constraint::Value(ValueConstraint::CurveFraction {
                point, curve: entity, ..
            }) => Some((point.clone(), entity.clone())),
            Constraint::Geometric(_) | Constraint::Value(_) => None,
        }
    }

    /// The kind of the number of a dimension, what it measures: a distance, a radius and a diameter are lengths; an
    /// angle between lines and the opening angle of an arc are angles; a ratio of distances, the fullness of a conic
    /// and a place along a curve are plain. None for a geometric constraint, which has no number.
    ///
    /// # Returns
    /// The kind, which says what an expression entered into the dimension may give and how its value is stored.
    ///
    /// # Examples
    /// ```
    /// use pm_expression::NumberKind;
    /// use pm_sketch::{Constraint, GeometricConstraint, ValueConstraint};
    ///
    /// let arc: Constraint<u32, char> = Constraint::Value(ValueConstraint::ArcAngle { arc: 'A', value: 1.0 });
    /// assert_eq!(arc.number_kind(), Some(NumberKind::Angle));
    /// let radius: Constraint<u32, char> = Constraint::Value(ValueConstraint::Radius { circle: 'C', value: 2.0 });
    /// assert_eq!(radius.number_kind(), Some(NumberKind::Length));
    /// let fix: Constraint<u32, char> = Constraint::Geometric(GeometricConstraint::Fix { point: 1 });
    /// assert_eq!(fix.number_kind(), None);
    /// ```
    pub fn number_kind(&self) -> Option<NumberKind> {
        match self {
            Constraint::Geometric(_) => None,
            Constraint::Value(v) => Some(match v {
                ValueConstraint::PointPointDistance { .. }
                | ValueConstraint::PointLineDistance { .. }
                | ValueConstraint::LineLineDistance { .. }
                | ValueConstraint::HorizontalDistance { .. }
                | ValueConstraint::VerticalDistance { .. }
                | ValueConstraint::DepthDistance { .. }
                | ValueConstraint::Radius { .. }
                | ValueConstraint::Diameter { .. } => NumberKind::Length,
                ValueConstraint::Angle { .. } | ValueConstraint::ArcAngle { .. } => NumberKind::Angle,
                ValueConstraint::DistanceRatio { .. }
                | ValueConstraint::Rho { .. }
                | ValueConstraint::CurveFraction { .. } => NumberKind::Plain,
            }),
        }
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
                | ValueConstraint::DepthDistance { value, .. }
                | ValueConstraint::Angle { value, .. }
                | ValueConstraint::Radius { value, .. }
                | ValueConstraint::Diameter { value, .. }
                | ValueConstraint::ArcAngle { value, .. }
                | ValueConstraint::Rho { value, .. }
                | ValueConstraint::DistanceRatio { value, .. }
                | ValueConstraint::CurveFraction { value, .. } => *value,
            }),
        }
    }

    /// The same dimension with another value; empty for a geometric constraint. Whether the value lies in the range of
    /// the dimension is checked where it enters the sketch (see [`Constraint::check_value`]).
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
            | ValueConstraint::DepthDistance { value: slot, .. }
            | ValueConstraint::Angle { value: slot, .. }
            | ValueConstraint::Radius { value: slot, .. }
            | ValueConstraint::Diameter { value: slot, .. }
            | ValueConstraint::ArcAngle { value: slot, .. }
            | ValueConstraint::Rho { value: slot, .. }
            | ValueConstraint::DistanceRatio { value: slot, .. }
            | ValueConstraint::CurveFraction { value: slot, .. } => *slot = value,
        }
        Some(changed)
    }

    /// The range of the values of a dimension (see [`ValueRange`]); empty for a geometric constraint.
    pub fn value_range(&self) -> Option<ValueRange> {
        let Constraint::Value(v) = self else {
            return None;
        };
        Some(match v {
            ValueConstraint::PointPointDistance { .. }
            | ValueConstraint::PointLineDistance { .. }
            | ValueConstraint::LineLineDistance { .. }
            | ValueConstraint::HorizontalDistance { .. }
            | ValueConstraint::VerticalDistance { .. }
            | ValueConstraint::DepthDistance { .. } => ValueRange::NonNegative,
            ValueConstraint::Radius { .. }
            | ValueConstraint::Diameter { .. }
            | ValueConstraint::DistanceRatio { .. } => ValueRange::Positive,
            ValueConstraint::Angle { .. } => ValueRange::HalfTurn,
            ValueConstraint::ArcAngle { .. } => ValueRange::BelowFullTurn,
            ValueConstraint::Rho { .. } | ValueConstraint::CurveFraction { .. } => ValueRange::Fraction,
        })
    }

    /// Checks that the value of a dimension lies in its range ([`Constraint::value_range`]); a geometric constraint
    /// has no value and passes. The check of every value that enters the sketch from outside (an edit or a file).
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] with the range if the value lies outside it or is not finite.
    pub fn check_value(&self) -> Result<(), SketchError> {
        match (self.value_range(), self.value()) {
            (Some(range), Some(value)) if !range.contains(value) => Err(SketchError::OutOfRange(range)),
            _ => Ok(()),
        }
    }
}

/// The values a kind of dimension takes, the rule a value from outside the sketch is checked against: what the
/// dimension measures gives the range, not the sketch it lies in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValueRange {
    /// A distance: ≥ 0, where 0 lets the points or lines coincide.
    NonNegative,
    /// A radius or a diameter: > 0, a circle of no size is no circle.
    Positive,
    /// The angle between two lines: in [0, π], the angle between two directions.
    HalfTurn,
    /// The opening angle of an arc: in (0, 2π), an arc of no or of a full turn is no arc.
    BelowFullTurn,
    /// A fraction between its two ends: in (0, 1). Of the range of a curve, whose ends are points of their own; of the
    /// way from the chord of a conic to its apex, where at either end no conic is left.
    Fraction,
}

impl ValueRange {
    /// Whether a value lies in the range; a value that is not finite lies in none.
    pub fn contains(self, value: f64) -> bool {
        // Where a finite value lies against a bound of the range.
        let against = |bound: f64| {
            compare_exact(
                value,
                bound,
                "a value as the user gives it, checked against the rule of its dimension: the bound is the rule",
            )
        };
        value.is_finite()
            && match self {
                ValueRange::NonNegative => against(0.0) != Ordering::Less,
                ValueRange::Positive => against(0.0) == Ordering::Greater,
                ValueRange::HalfTurn => against(0.0) != Ordering::Less && against(PI) != Ordering::Greater,
                ValueRange::BelowFullTurn => against(0.0) == Ordering::Greater && against(TAU) == Ordering::Less,
                ValueRange::Fraction => against(0.0) == Ordering::Greater && against(1.0) == Ordering::Less,
            }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_constraint_on_a_length_a_middle_or_a_share_needs_the_whole_curve() {
        use GeometricConstraint as G;
        use ValueConstraint as V;
        let needs =
            |c: Constraint<u32, char>| ['L', 'M'].map(|curve| [true, false].map(|on| c.needs_whole(&curve, on)));
        let (whole, piece, no) = ([true; 2], [false, true], [false; 2]);
        // On the curve L alone, whether its line or circle runs on or not.
        for c in [
            Constraint::Geometric(G::Midpoint { point: 1, curve: 'L' }),
            Constraint::Value(V::ArcAngle { arc: 'L', value: 1.0 }),
            Constraint::Value(V::Rho { conic: 'L', value: 0.4 }),
            Constraint::Value(V::CurveFraction {
                point: 1,
                curve: 'L',
                value: 0.3,
            }),
        ] {
            assert_eq!(needs(c), [whole, no]);
        }
        let equal = G::EqualLength {
            line_a: 'L',
            line_b: 'M',
        };
        assert_eq!(needs(Constraint::Geometric(equal)), [whole, whole]);
        // A point beyond the end of a piece still lies on its line, but not on a fixed curve.
        let on = G::PointOnCurve { point: 1, curve: 'L' };
        assert_eq!(needs(Constraint::Geometric(on)), [piece, no]);
        for across_or_along in [
            G::Tangent {
                curve_a: 'L',
                curve_b: 'M',
            },
            G::Perpendicular {
                curve_a: 'L',
                curve_b: 'M',
            },
        ] {
            assert_eq!(needs(Constraint::Geometric(across_or_along)), [piece, piece]);
        }
        // The direction, the centre and the radius are those of every piece.
        for c in [
            Constraint::Geometric(G::Parallel {
                line_a: 'L',
                line_b: 'M',
            }),
            Constraint::Geometric(G::Concentric { a: 'L', b: 'M' }),
            Constraint::Value(V::Radius {
                circle: 'L',
                value: 2.0,
            }),
            Constraint::Value(V::PointLineDistance {
                point: 1,
                line: 'L',
                value: 2.0,
            }),
        ] {
            assert_eq!(needs(c), [no, no]);
        }
    }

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
    fn the_constraints_that_put_a_point_on_a_curve_tell_the_point_and_the_curve() {
        use GeometricConstraint as G;
        let on: Constraint<u32, char> = Constraint::Geometric(G::PointOnCurve { point: 1, curve: 'C' });
        assert_eq!(on.held_on_curve(), Some((1, 'C')));
        let middle: Constraint<u32, char> = Constraint::Geometric(G::Midpoint { point: 2, curve: 'L' });
        assert_eq!(middle.held_on_curve(), Some((2, 'L')));
        let fraction: Constraint<u32, char> = Constraint::Value(ValueConstraint::CurveFraction {
            point: 3,
            curve: 'S',
            value: 0.25,
        });
        assert_eq!(fraction.held_on_curve(), Some((3, 'S')));
        // A point related to a line without lying on it, and a relation of two curves, hold no point on a curve.
        let mirrored: Constraint<u32, char> = Constraint::Geometric(G::Symmetric { a: 1, b: 2, line: 'L' });
        assert_eq!(mirrored.held_on_curve(), None);
        let tangent: Constraint<u32, char> = Constraint::Geometric(G::Tangent {
            curve_a: 'A',
            curve_b: 'B',
        });
        assert_eq!(tangent.held_on_curve(), None);
        let distance: Constraint<u32, char> = Constraint::Value(ValueConstraint::PointLineDistance {
            point: 1,
            line: 'L',
            value: 2.0,
        });
        assert_eq!(distance.held_on_curve(), None);
    }

    #[test]
    fn the_curves_a_constraint_gives_a_direction_where_they_meet_are_those_of_a_joint_and_of_a_right_angle() {
        use GeometricConstraint as G;
        let (curve_a, curve_b) = ('A', 'B');
        let meeting = |g: G<u32, char>| Constraint::Geometric(g).meeting_curves();
        for constraint in [
            G::Tangent { curve_a, curve_b },
            G::CurvatureContinuous { curve_a, curve_b },
            G::G3 { curve_a, curve_b },
            G::Perpendicular { curve_a, curve_b },
        ] {
            assert_eq!(meeting(constraint), Some(['A', 'B']));
        }
        assert_eq!(meeting(G::Concentric { a: 'A', b: 'B' }), None);
        // A right angle joins no curve smoothly.
        let across: Constraint<u32, char> = Constraint::Geometric(G::Perpendicular { curve_a, curve_b });
        assert_eq!(across.smooth_joint(), None);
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
    fn the_fullness_of_a_conic_is_a_plain_number_between_0_and_1() {
        let rho = |value| -> Constraint<u32, char> { Constraint::Value(ValueConstraint::Rho { conic: 'C', value }) };
        assert_eq!(rho(0.4).number_kind(), Some(NumberKind::Plain));
        assert_eq!(
            (rho(0.4).value(), rho(0.4).with_value(0.7)),
            (Some(0.4), Some(rho(0.7)))
        );
        assert_eq!((rho(0.4).entities(), rho(0.4).points()), (vec!['C'], Vec::new()));
        for value in [0.02, 0.5, 0.98] {
            assert_eq!(rho(value).check_value(), Ok(()));
        }
        for value in [-0.1, 0.0, 1.0, 1.2, f64::NAN, f64::INFINITY] {
            assert_eq!(
                rho(value).check_value(),
                Err(SketchError::OutOfRange(ValueRange::Fraction)),
                "{value}"
            );
        }
    }

    #[test]
    fn a_value_outside_the_range_of_its_dimension_is_refused() {
        let radius: Constraint<u32, char> = Constraint::Value(ValueConstraint::Radius {
            circle: 'C',
            value: 2.0,
        });
        assert_eq!(radius.check_value(), Ok(()));
        let negative = radius.with_value(-1.0).expect("a dimension");
        assert_eq!(
            negative.check_value(),
            Err(SketchError::OutOfRange(ValueRange::Positive))
        );
        let angle: Constraint<u32, char> = Constraint::Value(ValueConstraint::Angle {
            line_a: 'A',
            line_b: 'B',
            value: 1.0,
            supplementary: false,
        });
        assert_eq!(angle.value_range(), Some(ValueRange::HalfTurn));
        let turns = angle.with_value(1200.0_f64.to_radians()).expect("a dimension");
        assert_eq!(turns.check_value(), Err(SketchError::OutOfRange(ValueRange::HalfTurn)));
        let geometric: Constraint<u32, char> = Constraint::Geometric(GeometricConstraint::Fix { point: 1 });
        assert_eq!(geometric.value_range(), None);
        assert_eq!(geometric.check_value(), Ok(()));
    }

    #[test]
    fn a_range_holds_its_bounds_as_its_rule_says() {
        use ValueRange as R;
        assert!(R::NonNegative.contains(0.0) && !R::NonNegative.contains(-1e-300));
        assert!(!R::Positive.contains(0.0) && R::Positive.contains(1e-300));
        assert!(R::HalfTurn.contains(0.0) && R::HalfTurn.contains(PI) && !R::HalfTurn.contains(PI + 1e-12));
        assert!(!R::BelowFullTurn.contains(0.0) && !R::BelowFullTurn.contains(TAU) && R::BelowFullTurn.contains(PI));
        for range in [R::NonNegative, R::Positive, R::HalfTurn, R::BelowFullTurn] {
            assert!(!range.contains(f64::NAN) && !range.contains(f64::INFINITY), "{range:?}");
        }
    }
}
