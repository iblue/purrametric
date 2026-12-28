//! The system of equations of a sketch: unknowns in a fixed order, one equation per implicit condition of an entity
//! and per constraint, with residuals in mm and the Jacobian from the two stages of [`crate::quantity`].
//!
//! **Unknowns**, in this order: x and y (in a spatial sketch also z) of every point ascending by ID, but for the points
//! of instances of patterns that only instances use ([`Sketch::follower_points`]), which follow; then the radius of
//! every circle ascending by ID, but for those that share that of their original. An arc has no radius of its own; it
//! follows from its points, and a spline follows from its fit points.
//!
//! **Dimensions:** a condition at a point (fix, midpoint, the same centre) has one row per coordinate; a condition
//! across a direction (parallel, a point on a line, along an axis) one row per component across it: in the plane the
//! one along z of the cross product, in space two, along directions that turn with it ([`Across`]); a scalar condition
//! one row. In space a
//! distance from a line and an angle have no side or sense, and the distance of two lines makes them parallel by its
//! own rows. A planar sketch has no z column, so its rows are those of the plane exactly.
//!
//! **Rows**, in this order: the implicit equations of the entities ascending by ID (an arc keeps start, mid and end
//! equally far from its centre and mid equally far from start and end, in space also its centre in the plane of the
//! three, or as the step of a pattern about a line its centre on that and the three across it; an ellipse keeps its
//! semi-axes perpendicular, an arc of one also its start, mid and end on the ellipse; a conic keeps its shoulder on the
//! way from the middle of its chord to its apex; a spline has none of its own; a copy on another turn of a Surface
//! Sketch or an entity of an instance of a pattern has none, it follows its original), every copy of a point at its
//! original moved by Rᵗᵘʳⁿ ascending by ID (a copy of a circle shares the radius of its original), every point of an
//! instance that something holds at its original moved to the instance ascending by ID, the held points (the origin at
//! (0, 0), then every point of a derivation where it lies, ascending by ID) and the radii of the circles of
//! derivations, then the constraints ascending by ID, each with its rows in a fixed order. Redundant constraints are
//! thereby found in the order they were added, so the newer of two contradicting constraints is the one reported.
//!
//! **Lengths** that the dimensions hold (a distance, a length, a radius, their ratios and equalities) are measured in
//! the metric of the sketch, through [`Lengths`]: on the Faces of a Surface Sketch their own, elsewhere the flat's own,
//! in which they are the planar formulas. A distance that keeps a side (from a line, in x or y) is a signed length.
//! Every other condition holds in the flat.
//!
//! **Formulations** avoid gradients that vanish where they matter: tangency at a common point is "radius
//! perpendicular to the line" (line and arc) or "centres and common point on a straight line" (two arcs) instead of a
//! distance equal to a radius. A common point is any point that the structure of the sketch puts on both curves: a
//! shared end, or a point that a constraint puts on one curve and that lies on the other. A conic has its tangent at an
//! end along the leg from there to its apex and takes part in a tangency as that line. Every residual is a length,
//! so that "solved" means the same for every constraint: at most the constraint resolution.
//!
//! **Signs** that a distance or an angle keeps (the side of a point, the sense of rotation) are taken when the system
//! is built, so a solve never flips them: from the sketch before the change being solved where an object existed
//! there (before the edits, or before the derivations moved with the model), otherwise from the stored state. A
//! derivation that jumps past a point of the user therefore keeps the side the point was on.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;
use std::sync::Arc;

use pm_numerics::{
    CONSTRAINT_TARGET, LINEAR_RESOLUTION, Mat3, Matrix, Motion2, Vec2, Vec3, Vector, compare_exact, equal_exact,
    larger_exact, part_bounds, smaller_exact,
};

use pm_geometric_algorithms::CurveFoot;
use pm_geometric_algorithms::prelude::GeometricAlgorithmsCurve;
use pm_geometry::{Curve, CurveEval, PlaneMetric, unroll};

use crate::before::Before;
use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::entity::{ArcEntity, Entity, EntityGeometry, FixedCurveEntity, RoundEntity};
use crate::id::{ConstraintId, EntityId, PatternId, SketchPointId};
use crate::lengths::Lengths;
use crate::moving_curve::{MovingCurve, unit_tangent};
use crate::own_offset::OffsetPlace;
use crate::parallel::{CurveEnd, Parallel, ParallelEnd};
use crate::pattern::{InstanceMotion, InstanceOf, PlacedPaths, Steps};
use crate::quantity::{
    Across, Axis, Grad, RowRef, Rows, Scalar, Spatial, UnitNormal, angle_about, angle_between, angle_in_space,
    apex_weight, arc_counterclockwise, binormal_curvature, binormal_curvature_along, binormal_curvature_change,
    binormal_curvature_change_along, conic_derivatives, conic_derivatives_back, cross_over_length, distance_from_line,
    dot_over_length, fraction_along, on_conic, on_ellipse, opening, sine, sine_along,
};
use crate::sketch::Sketch;

/// The unknowns at which the equations are evaluated, with the number of coordinates of a point and the metric of the
/// sketch.
///
/// Invariant: `dimension` is 2 or 3; with a metric it is 2.
#[derive(Clone, Copy)]
struct At<'a> {
    x: &'a [f64],
    dimension: usize,
    /// The metric of the sketch, in which the lengths of its dimensions are measured; none for the flat's own.
    metric: Option<&'a dyn PlaneMetric>,
}

impl At<'_> {
    /// The lengths in the metric of the sketch.
    fn lengths(&self) -> Lengths<'_> {
        Lengths::new(self.metric)
    }

    /// The point whose x coordinate is in `column`.
    fn point(&self, column: usize) -> Spatial {
        Spatial::point(self.x, column, self.dimension)
    }

    /// The unknown in `column` itself, e.g. the radius of a circle.
    fn scalar(&self, column: usize) -> Scalar {
        Scalar::column(self.x, column)
    }
}

/// The columns of a line: its start and end points.
#[derive(Clone, Copy, Debug)]
struct LineColumns {
    start: usize,
    end: usize,
}

impl LineColumns {
    /// Stage 1 of a line: its start point.
    fn start(&self, at: At<'_>) -> Spatial {
        at.point(self.start)
    }

    /// Stage 1 of a line: its end point.
    fn end(&self, at: At<'_>) -> Spatial {
        at.point(self.end)
    }

    /// Stage 1 of a line: its direction, end − start.
    fn direction(&self, at: At<'_>) -> Spatial {
        self.end(at).minus(&self.start(at))
    }
}

/// A straight direction an equation takes: that of a line by its points, end − start, or the unit tangent of a fixed
/// curve at a point the sketch holds on it, which tangency and a right angle there take as the line along it.
#[derive(Clone, Copy, Debug)]
enum Straight {
    /// The direction from the start to the end of a line, or between two points.
    Line(LineColumns),
    /// The unit tangent of a fixed curve at the foot of a point on it.
    Tangent(FootColumns),
}

impl Straight {
    /// Stage 1 of a straight direction: end − start of a line; the unit tangent of a fixed curve at the foot of its
    /// point, which turns as the point moves along the curve ([`FootColumns::tangent`]).
    fn direction(&self, at: At<'_>, curves: &[Arc<Curve>]) -> Spatial {
        match self {
            Straight::Line(line) => line.direction(at),
            Straight::Tangent(foot) => foot.tangent(at, curves),
        }
    }
}

/// The foot of a point on a fixed curve: the column of the x coordinate of the point, the curve by its index into the
/// curves of the system, and where its foot is sought: over [t0, t1] by Newton from `start`, the foot of the point
/// where signs are taken from. Beyond the ends of the range the foot stays at the end.
#[derive(Clone, Copy, Debug)]
struct FootColumns {
    point: usize,
    curve: usize,
    start: f64,
    t0: f64,
    t1: f64,
}

impl FootColumns {
    /// The point and its foot on the curve.
    ///
    /// # Cost
    /// One search of the foot ([`GeometricAlgorithmsCurve::foot_near`]), no allocation.
    fn foot(&self, at: At<'_>, curves: &[Arc<Curve>]) -> (Spatial, CurveFoot) {
        let p = at.point(self.point);
        let foot = curves[self.curve].foot_near(p.value, self.t0, self.t1, self.start);
        (p, foot)
    }

    /// Stage 1 of the unit tangent t = C′ / |C′| of the curve at the foot of the point: it changes by dt/ds =
    /// (C″ − (C″ · t) t) / |C′| per parameter s of the curve, and the parameter of the foot by its rate with the point.
    /// At an end of the range, where the foot stays, it is constant.
    fn tangent(&self, at: At<'_>, curves: &[Arc<Curve>]) -> Spatial {
        let (p, foot) = self.foot(at, curves);
        let (t, turn) = unit_tangent(&foot);
        p.carried(t, turn, foot.rate)
    }
}

/// The columns of an arc: its centre, start, middle and end.
#[derive(Clone, Copy, Debug)]
struct ArcColumns {
    center: usize,
    start: usize,
    mid: usize,
    end: usize,
}

impl ArcColumns {
    /// Stage 1 of an arc: its chords from the start to the middle and to the end, and the unit normal of their plane,
    /// about which the arc runs counterclockwise.
    fn plane(&self, at: At<'_>) -> (Spatial, Spatial, UnitNormal) {
        let s = at.point(self.start);
        let (a, b) = (at.point(self.mid).minus(&s), at.point(self.end).minus(&s));
        let normal = UnitNormal::new(a.value, b.value);
        (a, b, normal)
    }
}

/// The columns of a conic: its ends, its apex and its shoulder.
#[derive(Clone, Copy, Debug)]
struct ConicColumns {
    start: usize,
    end: usize,
    apex: usize,
    shoulder: usize,
}

impl ConicColumns {
    /// Stage 1 of a conic: the ways from the middle of its chord to its shoulder and to its apex.
    fn median(&self, at: At<'_>) -> (Spatial, Spatial) {
        let middle = self.middle(at);
        (
            at.point(self.shoulder).minus(&middle),
            at.point(self.apex).minus(&middle),
        )
    }

    /// Stage 1 of a conic: the middle of its chord.
    fn middle(&self, at: At<'_>) -> Spatial {
        at.point(self.start).midpoint(&at.point(self.end))
    }

    /// Stage 1 of a conic: its chord, end − start.
    fn chord(&self, at: At<'_>) -> Spatial {
        at.point(self.end).minus(&at.point(self.start))
    }

    /// The conic from its end to its start.
    fn reversed(&self) -> ConicColumns {
        ConicColumns {
            start: self.end,
            end: self.start,
            ..*self
        }
    }
}

/// The columns of a circle or an arc.
#[derive(Clone, Copy, Debug)]
enum RoundColumns {
    /// A circle with its radius as an unknown.
    Circle { center: usize, radius: usize },
    /// An arc, whose radius is the distance of its start from its centre, running from its start to its end
    /// counterclockwise for `sense` 1, clockwise for −1, in the plane where signs are taken from; a spatial sketch
    /// measures its radii in the flat, where the sense does not enter.
    Arc {
        center: usize,
        start: usize,
        end: usize,
        sense: f64,
    },
}

impl RoundColumns {
    /// Stage 1 of a circle or an arc: its centre.
    fn center(&self, at: At<'_>) -> Spatial {
        at.point(self.center_column())
    }

    /// The column of the x coordinate of the centre.
    fn center_column(&self) -> usize {
        match *self {
            RoundColumns::Circle { center, .. } | RoundColumns::Arc { center, .. } => center,
        }
    }

    /// Stage 1 of a circle or an arc: its radius in the flat, an unknown of a circle, |start − center| of an arc.
    fn radius(&self, at: At<'_>) -> Scalar {
        match *self {
            RoundColumns::Circle { radius, .. } => at.scalar(radius),
            RoundColumns::Arc { center, start, .. } => at.point(start).minus(&at.point(center)).length(),
        }
    }

    /// Stage 1 of a circle or an arc: its radius as a dimension holds it, in the metric of the sketch
    /// ([`Lengths::circle_radius`], [`Lengths::arc_radius`]).
    fn held_radius(&self, at: At<'_>) -> Scalar {
        let lengths = at.lengths();
        match *self {
            RoundColumns::Circle { center, radius } => lengths.circle_radius(&at.point(center), &at.scalar(radius)),
            RoundColumns::Arc {
                center,
                start,
                end,
                sense,
            } => lengths.arc_radius(&at.point(center), &at.point(start), &at.point(end), sense),
        }
    }
}

/// The orders of a jet: the place itself and its first three derivatives, which G3 takes.
const JET_ORDERS: usize = 4;

/// The chords of equal steps of the parameter whose length stands for that of a fixed curve where it scales a row
/// ([`Builder::scale_of`]): enough that an S and a loop are not cut short by more than a few percent.
const SCALE_CHORDS: usize = 16;

/// A bound of the rounding of a coordinate of a point, in units of its spacing ε = 2u, as the rows of a continuity take
/// it ([`Builder::known_scale`]): the point as it is stored and as the cut or the refinement of its spline gave it, a few
/// combinations of its neighbours at a rounding or two each, and its product and sum in the derivatives of the jet. Four
/// spacings are eight such roundings.
const COORDINATE_ROUNDING: f64 = 4.0;

/// The residual of a point held by a curve that follows from points, in mm, where these give none, e.g. on a spline or
/// beside a line two points of which lie on each other: a hundred metres, more than any step of a solve in a sketch
/// leaves, so that no step ends there.
const NO_CURVE: f64 = 1e5;

/// A curve at one place as continuity there and a point held there take it: its first three derivatives by a parameter
/// that runs from that place to the side its curve comes from (into the curve at an end, see [`Builder::sides`] inside
/// it), and of a curve linear in its points the place itself.
#[derive(Clone, Debug)]
enum Jet {
    /// A line or a spline by control points, linear in its points there: derivative k (0 the place itself) is
    /// Σᵢ `weights[i][k]` · P(`columns[i]`), from its basis there ([`pm_geometry::KnotVector::basis`]).
    Points {
        columns: Vec<usize>,
        weights: Vec<[f64; JET_ORDERS]>,
    },
    /// An arc at its point in `point`, by its angle: C′ = `sense` · n × q, C″ = −q, C‴ = −C′ for q = point − centre
    /// and n the normal of its plane, about which it runs counterclockwise; `sense` 1 along it, −1 against it.
    Arc { arc: ArcColumns, point: usize, sense: f64 },
    /// A conic at its start, by the parameter of its rational quadratic ([`conic_derivatives`]); at its end as the
    /// conic that starts there.
    Conic(ConicColumns),
    /// A fixed curve: its first three derivatives there, constant.
    Constant { derivatives: [Vec3; 3] },
}

impl Jet {
    /// Derivative `k` (0 the place) of a curve linear in its points at `at`.
    fn combined(columns: &[usize], weights: &[[f64; JET_ORDERS]], k: usize, at: At<'_>) -> Vec3 {
        columns
            .iter()
            .zip(weights)
            .fold(Vec3::ZERO, |sum, (&c, w)| sum + at.point(c).value * w[k])
    }

    /// The first three derivatives at `at`.
    fn derivatives(&self, at: At<'_>) -> [Vec3; 3] {
        match self {
            Jet::Points { columns, weights } => std::array::from_fn(|k| Jet::combined(columns, weights, k + 1, at)),
            Jet::Arc { arc, point, sense } => {
                let (_, _, normal) = arc.plane(at);
                let q = at.point(*point).value - at.point(arc.center).value;
                let c1 = normal.value.cross(q) * *sense;
                [c1, q * -1.0, c1 * -1.0]
            }
            Jet::Conic(conic) => {
                let (shoulder, median) = conic.median(at);
                let (w, _, _) = apex_weight(shoulder.value, median.value);
                let start = at.point(conic.start).value;
                conic_derivatives(at.point(conic.apex).value - start, conic.chord(at).value, w)
            }
            Jet::Constant { derivatives } => *derivatives,
        }
    }

    /// Adds to `row` the derivatives by the unknowns of a residual whose derivatives by the three derivatives of the
    /// jet are `g`.
    fn spread(&self, at: At<'_>, g: [Vec3; 3], row: &mut RowRef<'_>) {
        match self {
            Jet::Points { columns, weights } => {
                for (&column, w) in columns.iter().zip(weights) {
                    let d = g[0] * w[1] + g[1] * w[2] + g[2] * w[3];
                    row.spatial(d, &at.point(column));
                }
            }
            Jet::Arc { arc, point, sense } => {
                let (a, b, normal) = arc.plane(at);
                let q = at.point(*point).minus(&at.point(arc.center));
                // C′ = σ n × q and C‴ = −C′ by n and q; C″ = −q by q.
                let g13 = (g[0] - g[2]) * *sense;
                let dq = g13.cross(normal.value) - g[1];
                let dn = q.value.cross(g13);
                let (ga, gb) = normal.back(dn);
                row.spatial(dq, &q).spatial(ga, &a).spatial(gb, &b);
            }
            Jet::Conic(conic) => {
                let (shoulder, median) = conic.median(at);
                let (w, by_shoulder, by_median) = apex_weight(shoulder.value, median.value);
                let (leg, chord) = (at.point(conic.apex).minus(&at.point(conic.start)), conic.chord(at));
                let (ga, ge, gw) = conic_derivatives_back(leg.value, chord.value, w, g);
                row.spatial(ga, &leg)
                    .spatial(ge, &chord)
                    .spatial(by_shoulder * gw, &shoulder)
                    .spatial(by_median * gw, &median);
            }
            Jet::Constant { .. } => {}
        }
    }
}

/// One equation of the system with resolved columns; each yields a fixed number of rows ([`Equation::rows`]).
#[derive(Clone, Copy, Debug)]
enum Equation {
    /// The implicit equations of an arc: |mid − c| = |start − c|, |end − c| = |start − c|, |mid − start| =
    /// |mid − end|.
    Arc {
        center: usize,
        start: usize,
        mid: usize,
        end: usize,
    },
    /// sign · (x[b] − x[a]) − value, on single coordinates: horizontal, vertical, two points along an axis.
    Coordinate { a: usize, b: usize, sign: f64, value: f64 },
    /// sign · (the signed length along `axis` from point a to the line through point b across it,
    /// [`Lengths::along_axis`]) − value: the distance in x, y or z.
    AxisDistance {
        a: usize,
        b: usize,
        axis: Axis,
        sign: f64,
        value: f64,
    },
    /// n · (p − o), the signed distance of the point from the plane through o across the unit normal n: a point on a
    /// plane, and with both ends a line on a plane.
    OnPlane { point: usize, origin: Vec3, normal: Vec3 },
    /// The components of da × db / |db| across: parallel lines, and a line tangent to a fixed curve at their common
    /// point.
    Parallel { a: Straight, b: Straight, across: Across },
    /// dot(da, db) / |db|: perpendicular lines, and a line across a fixed curve, a conic or a spline by control points
    /// at their common point.
    Perpendicular { a: Straight, b: Straight },
    /// dot(t, d) / |d| for the direction d of the line and t = n̂ × (p − c) along the arc at the point p on it, in
    /// space: a line across an arc at their common point.
    AcrossArcInSpace {
        line: LineColumns,
        arc: ArcColumns,
        point: usize,
    },
    /// The components across the line of the distance of the point from the straight line through `line`: a point
    /// on a line, and with both points of another line collinear lines.
    OnLine {
        line: LineColumns,
        point: usize,
        across: Across,
    },
    /// The components across the tangent of w × t, w the offset of the point from its foot on a fixed curve and t the
    /// unit tangent there: a point on a fixed curve. Beyond the ends of the range of the foot, where it stays at the
    /// end, the point is held on the tangent there.
    OnFixedCurve { foot: FootColumns, across: Across },
    /// The components across the tangent of w × t as for a fixed curve, on a spline, which moves with its points
    /// ([`MovingCurve::off`]): a point on a spline. `curve` indexes the moving curves of the system, `start` is the
    /// parameter near which the foot is sought, that of the point where it lay before.
    OnMovingCurve {
        point: usize,
        curve: usize,
        start: f64,
        across: Across,
    },
    /// sign · (the signed length of the segment across the straight line through `line` from it to the point,
    /// [`Lengths::across_line`]) − value, in the plane: the distance of a point from a line, and with both points of
    /// another line the distance of lines.
    LineDistance {
        line: LineColumns,
        point: usize,
        sign: f64,
        value: f64,
    },
    /// |distance of the point from the straight line through `line`| − value, in space: the distance of a point from
    /// a line, and after `Parallel` the distance of lines.
    GapFromLine {
        line: LineColumns,
        point: usize,
        value: f64,
    },
    /// sign · (signed distance of the centre from the line) − radius, in the plane: a line tangent to a circle
    /// anywhere.
    LineTouchesRound {
        line: LineColumns,
        round: RoundColumns,
        sign: f64,
    },
    /// d · n̂ for a straight direction d and the unit normal n̂ of the plane of the arc, in space: the centre of an arc
    /// in the plane of its other points (from its start), a point on an arc in its plane, a line or the tangent of a
    /// fixed curve tangent to an arc in it.
    InPlaneOfArc { direction: Straight, arc: ArcColumns },
    /// For the tangent t = n̂a × (p − ca) of arc a at the common point p, in space: t · n̂b (the tangent in the plane of
    /// b) and, `across_radius`, t · (p − cb) / |p − cb| (across the radius of b): two arcs tangent at p, and the first
    /// row alone for two arcs about one centre curvature continuous there.
    ArcsTangentInSpace {
        point: usize,
        a: ArcColumns,
        b: ArcColumns,
        across_radius: bool,
    },
    /// dot(point − center, d) / |d|: a line, or the tangent of a fixed curve, and an arc tangent at their common point.
    RadiusPerpendicular {
        line: Straight,
        center: usize,
        point: usize,
    },
    /// |ca − cb| − (ra + rb) outside each other, |ca − cb| − sign · (ra − rb) one inside the other, in the plane:
    /// circles tangent anywhere.
    RoundsTouch {
        a: RoundColumns,
        b: RoundColumns,
        internal: bool,
        sign: f64,
    },
    /// cross(ca − p, cb − p) / |cb − p|, in the plane: two arcs tangent at their common point p.
    CentersAligned { point: usize, a: usize, b: usize },
    /// The coordinates of a − b: the same centre, two arcs curvature continuous at a common point, and a point in the
    /// middle of an arc.
    SamePlace { a: usize, b: usize },
    /// The length of a − the length of b ([`Lengths::segment`]).
    EqualLength { a: LineColumns, b: LineColumns },
    /// The radius of a − the radius of b, as a dimension holds them ([`RoundColumns::held_radius`]).
    EqualRadius { a: RoundColumns, b: RoundColumns },
    /// The coordinates of point − (start + end) / 2.
    Midpoint { point: usize, line: LineColumns },
    /// The midpoint of a and b on the line (its components across), b − a perpendicular to it.
    Symmetric {
        a: usize,
        b: usize,
        line: LineColumns,
        across: Across,
    },
    /// |point − c| − r.
    OnRound { point: usize, round: RoundColumns },
    /// (major − c) · (minor − c) / |major − c|: the semi-axes of an ellipse perpendicular.
    EllipseAxes { center: usize, major: usize, minor: usize },
    /// |start − c| · (opening angle − value), the opening angle about the normal of the plane of the arc in [0, 2π),
    /// in space.
    ArcAngleInSpace { arc: ArcColumns, value: f64 },
    /// |start − c| · (the angle from the start to `point` − `value` · the opening angle), both about the normal of the
    /// plane of the arc in [0, 2π): the point at the fraction `value` of the arc by its angle.
    ArcFraction { arc: ArcColumns, point: usize, value: f64 },
    /// `point` − the place of the jet `jet` (of a curve linear in its points), one row per coordinate: the point at a
    /// place of a line or of a spline by control points.
    AtJet { point: usize, jet: usize },
    /// The point on the ellipse, by [`on_ellipse`], in the plane.
    OnEllipse {
        point: usize,
        center: usize,
        major: usize,
        minor: usize,
    },
    /// The shoulder of a conic on the straight line from the middle of its chord to its apex: cross(P − M, A − M) /
    /// |A − M|, in the plane.
    ShoulderOnMedian(ConicColumns),
    /// `lever` · ((P − M) · (A − M) / |A − M|² − `value`): the shoulder of a conic at the fraction `value` of the way
    /// from the middle of its chord to its apex. `lever` is the length of that way where signs are taken from, so that
    /// the residual is a length that no shorter way makes smaller.
    Fullness {
        conic: ConicColumns,
        value: f64,
        lever: f64,
    },
    /// The point on the ellipse, parabola or hyperbola of a conic, by its distance ([`on_conic`]), in the plane.
    OnConic { point: usize, conic: ConicColumns },
    /// The coordinates of point − at.
    Fix { point: usize, at: Vec3 },
    /// The coordinates of point − motion(original), in the plane: the copy of a point on another turn of a Surface
    /// Sketch at its original moved by Rᵗᵘʳⁿ.
    OnTurn {
        point: usize,
        original: usize,
        motion: Motion2,
    },
    /// The length of the segment from a to b ([`Lengths::segment`]) − value.
    Distance { a: usize, b: usize, value: f64 },
    /// |da| · (angle from da to db − target), the angle difference wrapped into [−π, π], in the plane.
    Angle {
        a: LineColumns,
        b: LineColumns,
        target: f64,
    },
    /// |da| · (angle between da and db − value), the angle in [0, π] without a sense, in space.
    AngleInSpace { a: LineColumns, b: LineColumns, value: f64 },
    /// factor · the radius as a dimension holds it ([`RoundColumns::held_radius`]) − value: radius (factor 1) and
    /// diameter (factor 2).
    Radius {
        round: RoundColumns,
        factor: f64,
        value: f64,
    },
    /// x[radius] − value: the radius of a circle of a derivation where the derivation put it, in the flat.
    HeldRadius { radius: usize, value: f64 },
    /// |start − c| · (opening angle − value), the opening angle measured in the direction `sign` (1
    /// counterclockwise) in [0, 2π), in the plane.
    ArcAngle {
        center: usize,
        start: usize,
        end: usize,
        sign: f64,
        value: f64,
    },
    /// |b − a| = `value` · |d − c|, both lengths of segments ([`Lengths::segment`]): the ratio of two distances, in mm
    /// as the first distance's gap; of equal distances with the value 1.
    DistanceRatio {
        a: usize,
        b: usize,
        c: usize,
        d: usize,
        value: f64,
    },
    /// The coordinates of point − motion(original): a point of an instance of a pattern at its original
    /// moved to the instance, with the points of the step, the axis or the curve as unknowns
    /// ([`InstanceMotion::moved`]). `motion` indexes the motions of the system.
    InInstance {
        point: usize,
        original: usize,
        motion: usize,
    },
    /// A point of an offset on the parallel of one of its sources, run on beyond its end where that is a line or an arc
    /// ([`Parallel::apart`]). `parallel` indexes the parallels of the system.
    OnParallel {
        point: usize,
        parallel: usize,
        near: Option<CurveEnd>,
    },
    /// A point of an offset at the end of the parallel of one of its sources ([`Parallel::end`]).
    AtParallelEnd {
        point: usize,
        parallel: usize,
        end: CurveEnd,
    },
    /// The middle of an arc whose ends are held on the circle about its centre by other equations: on that circle and
    /// as far from the one end as from the other.
    MiddleOfArc(ArcColumns),
    /// The radius of a circle of an offset: that of its source and `by`.
    RadiusApart { radius: usize, of: usize, by: f64 },
    /// Continuity of `order` (1, 2 or 3) of two curves at their common point, by their jets there (`a` and `b` index
    /// the jets of the system), both running to the sides their curves come from: the components across the tangent
    /// of the first of T_a × T_b (order 1), of κB_a + κB_b (order 2; κB changes its sign with the sense
    /// of travel) or of d(κB_a)/ds − d(κB_b)/ds (order 3), times `scale`, the Taylor factor L^order / order! of a
    /// length L, so that a row is the length by which the curves part over L; less where the row would not be known to
    /// the target of a solve then ([`Builder::known_scale`]).
    EndContinuity {
        order: usize,
        a: usize,
        b: usize,
        across: Across,
        scale: f64,
    },
}

impl Equation {
    /// The number of rows in a sketch of `dimension` coordinates per point.
    fn rows(&self, dimension: usize) -> usize {
        match self {
            Equation::Arc { .. } => 3,
            Equation::Parallel { across, .. }
            | Equation::OnLine { across, .. }
            | Equation::OnFixedCurve { across, .. }
            | Equation::OnMovingCurve { across, .. }
            | Equation::EndContinuity { across, .. } => across.count(),
            Equation::Symmetric { across, .. } => across.count() + 1,
            Equation::ArcsTangentInSpace { across_radius, .. } => 1 + usize::from(*across_radius),
            Equation::SamePlace { .. }
            | Equation::Midpoint { .. }
            | Equation::Fix { .. }
            | Equation::OnTurn { .. }
            | Equation::InInstance { .. }
            | Equation::AtParallelEnd { .. }
            | Equation::AtJet { .. } => dimension,
            Equation::MiddleOfArc(_) => 2,
            Equation::Coordinate { .. }
            | Equation::AxisDistance { .. }
            | Equation::HeldRadius { .. }
            | Equation::OnPlane { .. }
            | Equation::Perpendicular { .. }
            | Equation::AcrossArcInSpace { .. }
            | Equation::LineDistance { .. }
            | Equation::GapFromLine { .. }
            | Equation::LineTouchesRound { .. }
            | Equation::RadiusPerpendicular { .. }
            | Equation::InPlaneOfArc { .. }
            | Equation::ArcAngleInSpace { .. }
            | Equation::ArcFraction { .. }
            | Equation::RoundsTouch { .. }
            | Equation::CentersAligned { .. }
            | Equation::EqualLength { .. }
            | Equation::EqualRadius { .. }
            | Equation::OnRound { .. }
            | Equation::EllipseAxes { .. }
            | Equation::OnEllipse { .. }
            | Equation::ShoulderOnMedian(_)
            | Equation::Fullness { .. }
            | Equation::OnConic { .. }
            | Equation::Distance { .. }
            | Equation::Angle { .. }
            | Equation::AngleInSpace { .. }
            | Equation::Radius { .. }
            | Equation::ArcAngle { .. }
            | Equation::OnParallel { .. }
            | Equation::RadiusApart { .. }
            | Equation::DistanceRatio { .. } => 1,
        }
    }

    /// Stage 2: writes the residuals and the rows of the Jacobian at `at`, with `curves` the fixed curves, `jets` the
    /// jets, `motions` the motions of instances, `parallels` the parallels and `moving` the moving curves of the
    /// system; `placed` keeps the curves the motions go along from one equation to the next.
    fn evaluate(
        &self,
        at: At<'_>,
        Shapes {
            curves,
            jets,
            motions,
            parallels,
            moving,
        }: Shapes<'_>,
        placed: &mut PlacedPaths,
        rows: &mut Rows<'_>,
    ) {
        match *self {
            Equation::Arc {
                center,
                start,
                mid,
                end,
            } => {
                let c = at.point(center);
                let (s, m, e) = (at.point(start), at.point(mid), at.point(end));
                let rs = s.minus(&c).length();
                let rm = m.minus(&c).length();
                let re = e.minus(&c).length();
                rows.row(rm.value - rs.value).scalar(1.0, &rm).scalar(-1.0, &rs);
                rows.row(re.value - rs.value).scalar(1.0, &re).scalar(-1.0, &rs);
                let ds = m.minus(&s).length();
                let de = m.minus(&e).length();
                rows.row(ds.value - de.value).scalar(1.0, &ds).scalar(-1.0, &de);
            }
            Equation::Coordinate { a, b, sign, value } => {
                rows.row(sign * (at.x[b] - at.x[a]) - value)
                    .grad(sign, &Grad::unit(b))
                    .grad(-sign, &Grad::unit(a));
            }
            Equation::AxisDistance {
                a,
                b,
                axis,
                sign,
                value,
            } => {
                let l = at.lengths().along_axis(&at.point(a), &at.point(b), axis);
                rows.row(sign * l.value - value).scalar(sign, &l);
            }
            Equation::HeldRadius { radius, value } => {
                rows.row(at.x[radius] - value).grad(1.0, &Grad::unit(radius));
            }
            Equation::OnPlane { point, origin, normal } => {
                let p = at.point(point);
                rows.row(normal.dot(p.value - origin)).spatial(normal, &p);
            }
            Equation::Parallel { a, b, across } => {
                let (da, db) = (a.direction(at, curves), b.direction(at, curves));
                for (r, ga, gb) in across.offset(da.value, db.value) {
                    rows.row(r).spatial(ga, &da).spatial(gb, &db);
                }
            }
            Equation::Perpendicular { a, b } => {
                let (da, db) = (a.direction(at, curves), b.direction(at, curves));
                let (r, ga, gb) = dot_over_length(da.value, db.value);
                rows.row(r).spatial(ga, &da).spatial(gb, &db);
            }
            Equation::AcrossArcInSpace { line, arc, point } => {
                let d = line.direction(at);
                let q = at.point(point).minus(&at.point(arc.center));
                let (a, b, normal) = arc.plane(at);
                let (r, gt, gd) = dot_over_length(normal.value.cross(q.value), d.value);
                let (ga, gb) = normal.back(q.value.cross(gt));
                rows.row(r)
                    .spatial(ga, &a)
                    .spatial(gb, &b)
                    .spatial(gt.cross(normal.value), &q)
                    .spatial(gd, &d);
            }
            Equation::OnLine { line, point, across } => {
                let (s, d) = (line.start(at), line.direction(at));
                let q = at.point(point).minus(&s);
                for (r, gq, gd) in across.offset(q.value, d.value) {
                    rows.row(r).spatial(gq, &q).spatial(gd, &d);
                }
            }
            Equation::OnFixedCurve { foot, across } => {
                // r = w × t with w = p − C(s(p)), t = C′ / |C′|: dr = dp × t + w × (dt/ds) (∇s · dp), as C′ × t = 0.
                // In the plane w and dt/ds are both along the normal, and the second term vanishes.
                let (p, foot) = foot.foot(at, curves);
                let w = p.value - foot.at;
                let (t, turn) = unit_tangent(&foot);
                let bend = w.cross(turn);
                for (r, gr, gt) in across.turn(w.cross(t), t) {
                    rows.row(r)
                        .spatial(t.cross(gr) + foot.rate * (bend.dot(gr) + turn.dot(gt)), &p);
                }
            }
            Equation::OnMovingCurve {
                point,
                curve,
                start,
                across,
            } => {
                let curve = &moving[curve];
                let p = at.point(point);
                let Some(off) = curve.off(p.value, start, |&c| at.point(c).value) else {
                    for _ in 0..across.count() {
                        rows.row(NO_CURVE);
                    }
                    return;
                };
                let columns = curve.geometry.points();
                for (r, by_off, by_tangent) in across.turn(off.off, off.tangent) {
                    let (by_point, by_points) = off.derivatives(by_off, by_tangent);
                    let mut row = rows.row(r);
                    row.spatial(by_point, &p);
                    for (&column, &by) in columns.iter().zip(&by_points) {
                        row.spatial(by, &at.point(column));
                    }
                }
            }
            Equation::LineDistance {
                line,
                point,
                sign,
                value,
            } => {
                let l = at
                    .lengths()
                    .across_line(&at.point(point), &line.start(at), &line.direction(at));
                rows.row(sign * l.value - value).scalar(sign, &l);
            }
            Equation::GapFromLine { line, point, value } => {
                let (s, d) = (line.start(at), line.direction(at));
                let q = at.point(point).minus(&s);
                let (r, gq, gd) = distance_from_line(q.value, d.value);
                rows.row(r - value).spatial(gq, &q).spatial(gd, &d);
            }
            Equation::LineTouchesRound { line, round, sign } => {
                let (s, d) = (line.start(at), line.direction(at));
                let q = round.center(at).minus(&s);
                let radius = round.radius(at);
                let (r, gq, gd) = cross_over_length(q.value, d.value, Axis::Z);
                rows.row(sign * r - radius.value)
                    .spatial(gq * sign, &q)
                    .spatial(gd * sign, &d)
                    .scalar(-1.0, &radius);
            }
            Equation::InPlaneOfArc { direction, arc } => {
                let q = direction.direction(at, curves);
                let (a, b, normal) = arc.plane(at);
                let (ga, gb) = normal.back(q.value);
                rows.row(q.value.dot(normal.value))
                    .spatial(normal.value, &q)
                    .spatial(ga, &a)
                    .spatial(gb, &b);
            }
            Equation::ArcsTangentInSpace {
                point,
                a,
                b,
                across_radius,
            } => {
                let p = at.point(point);
                let ra = p.minus(&at.point(a.center));
                let rb = p.minus(&at.point(b.center));
                let (a1, a2, na) = a.plane(at);
                let (b1, b2, nb) = b.plane(at);
                let t = na.value.cross(ra.value);
                // A row whose derivative by t is `gt`: through t to the normal of a and to its radius.
                let through_t = |gt: Vec3| {
                    let (ga1, ga2) = na.back(ra.value.cross(gt));
                    (ga1, ga2, gt.cross(na.value))
                };
                let (ga1, ga2, gra) = through_t(nb.value);
                let (gb1, gb2) = nb.back(t);
                rows.row(t.dot(nb.value))
                    .spatial(ga1, &a1)
                    .spatial(ga2, &a2)
                    .spatial(gra, &ra)
                    .spatial(gb1, &b1)
                    .spatial(gb2, &b2);
                if across_radius {
                    let (r, gt, grb) = dot_over_length(t, rb.value);
                    let (ga1, ga2, gra) = through_t(gt);
                    rows.row(r)
                        .spatial(ga1, &a1)
                        .spatial(ga2, &a2)
                        .spatial(gra, &ra)
                        .spatial(grb, &rb);
                }
            }
            Equation::RadiusPerpendicular { line, center, point } => {
                let d = line.direction(at, curves);
                let q = at.point(point).minus(&at.point(center));
                let (r, gq, gd) = dot_over_length(q.value, d.value);
                rows.row(r).spatial(gq, &q).spatial(gd, &d);
            }
            Equation::RoundsTouch { a, b, internal, sign } => {
                let distance = a.center(at).minus(&b.center(at)).length();
                let (ra, rb) = (a.radius(at), b.radius(at));
                if internal {
                    rows.row(distance.value - sign * (ra.value - rb.value))
                        .scalar(1.0, &distance)
                        .scalar(-sign, &ra)
                        .scalar(sign, &rb);
                } else {
                    rows.row(distance.value - ra.value - rb.value)
                        .scalar(1.0, &distance)
                        .scalar(-1.0, &ra)
                        .scalar(-1.0, &rb);
                }
            }
            Equation::CentersAligned { point, a, b } => {
                let p = at.point(point);
                let (qa, qb) = (at.point(a).minus(&p), at.point(b).minus(&p));
                let (r, ga, gb) = cross_over_length(qa.value, qb.value, Axis::Z);
                rows.row(r).spatial(ga, &qa).spatial(gb, &qb);
            }
            Equation::OnTurn {
                point,
                original,
                motion,
            } => {
                // motion(o) = (c·ox − s·oy, s·ox + c·oy) + shift.
                let (rotation, o) = (motion.rotation(), Vec2::new(at.x[original], at.x[original + 1]));
                let image = motion.apply(o);
                rows.row(at.x[point] - image.x)
                    .grad(1.0, &Grad::unit(point))
                    .grad(-rotation.x, &Grad::unit(original))
                    .grad(rotation.y, &Grad::unit(original + 1));
                rows.row(at.x[point + 1] - image.y)
                    .grad(1.0, &Grad::unit(point + 1))
                    .grad(-rotation.y, &Grad::unit(original))
                    .grad(-rotation.x, &Grad::unit(original + 1));
            }
            Equation::InInstance {
                point,
                original,
                motion,
            } => {
                let place = |column: usize| at.point(column).value;
                let mut rows = rows.vector(at.dimension);
                rows.by_point(1.0, point, &Mat3::IDENTITY);
                let HeldMotion { instance, motion } = &motions[motion];
                let moved = motion.moved(*instance, place(original), place, placed, |column, derivative| {
                    rows.by_point(-1.0, column, &derivative);
                });
                rows.by_point(-1.0, original, &moved.by_original);
                for k in 0..at.dimension {
                    rows.set_residual(k, at.x[point + k] - moved.place[k]);
                }
            }
            Equation::OnParallel { point, parallel, near } => {
                let parallel = &parallels[parallel];
                let p = at.point(point);
                let Some(apart) = parallel.apart(p.value, near, |&c| at.point(c).value) else {
                    rows.row(NO_CURVE);
                    return;
                };
                let mut row = rows.row(apart.distance);
                row.spatial(apart.by_point, &p);
                for (&column, &by) in parallel.source.geometry.points().iter().zip(&apart.by_source) {
                    row.spatial(by, &at.point(column));
                }
            }
            Equation::AtParallelEnd { point, parallel, end } => {
                let parallel = &parallels[parallel];
                let there = parallel.end(end, |&c| at.point(c).value);
                let mut rows = rows.vector(at.dimension);
                rows.by_point(1.0, point, &Mat3::IDENTITY);
                for k in 0..at.dimension {
                    let off = |end: &ParallelEnd| at.x[point + k] - end.place[k];
                    rows.set_residual(k, there.as_ref().map_or(NO_CURVE, off));
                }
                let by_source = there.iter().flat_map(|end| &end.by_source);
                for (&column, by) in parallel.source.geometry.points().iter().zip(by_source) {
                    rows.by_point(-1.0, column, by);
                }
            }
            Equation::MiddleOfArc(arc) => {
                let (c, m) = (at.point(arc.center), at.point(arc.mid));
                let (s, e) = (at.point(arc.start), at.point(arc.end));
                let (rs, rm) = (s.minus(&c).length(), m.minus(&c).length());
                rows.row(rm.value - rs.value).scalar(1.0, &rm).scalar(-1.0, &rs);
                let (ds, de) = (m.minus(&s).length(), m.minus(&e).length());
                rows.row(ds.value - de.value).scalar(1.0, &ds).scalar(-1.0, &de);
            }
            Equation::RadiusApart { radius, of, by } => {
                rows.row(at.x[radius] - at.x[of] - by)
                    .grad(1.0, &Grad::unit(radius))
                    .grad(-1.0, &Grad::unit(of));
            }
            Equation::SamePlace { a, b } => {
                for k in 0..at.dimension {
                    rows.row(at.x[a + k] - at.x[b + k])
                        .grad(1.0, &Grad::unit(a + k))
                        .grad(-1.0, &Grad::unit(b + k));
                }
            }
            Equation::EqualLength { a, b } => {
                let lengths = at.lengths();
                let la = lengths.segment(&a.start(at), &a.end(at));
                let lb = lengths.segment(&b.start(at), &b.end(at));
                rows.row(la.value - lb.value).scalar(1.0, &la).scalar(-1.0, &lb);
            }
            Equation::EqualRadius { a, b } => {
                let (ra, rb) = (a.held_radius(at), b.held_radius(at));
                rows.row(ra.value - rb.value).scalar(1.0, &ra).scalar(-1.0, &rb);
            }
            Equation::Midpoint { point, line } => {
                let p = at.point(point);
                let m = line.start(at).midpoint(&line.end(at));
                for &axis in &Axis::ALL[..at.dimension] {
                    let k = axis.index();
                    rows.row(p.value[k] - m.value[k])
                        .grad(1.0, p.grad(axis))
                        .grad(-1.0, m.grad(axis));
                }
            }
            Equation::Symmetric { a, b, line, across } => {
                let (pa, pb) = (at.point(a), at.point(b));
                let (s, d) = (line.start(at), line.direction(at));
                let q = pa.midpoint(&pb).minus(&s);
                for (r, gq, gd) in across.offset(q.value, d.value) {
                    rows.row(r).spatial(gq, &q).spatial(gd, &d);
                }
                let w = pb.minus(&pa);
                let (r, gw, gd) = dot_over_length(w.value, d.value);
                rows.row(r).spatial(gw, &w).spatial(gd, &d);
            }
            Equation::OnRound { point, round } => {
                let distance = at.point(point).minus(&round.center(at)).length();
                let radius = round.radius(at);
                rows.row(distance.value - radius.value)
                    .scalar(1.0, &distance)
                    .scalar(-1.0, &radius);
            }
            Equation::ArcFraction { arc, point, value } => {
                let c = at.point(arc.center);
                let u = at.point(arc.start).minus(&c);
                let (wp, we) = (at.point(point).minus(&c), at.point(arc.end).minus(&c));
                let (a, b, normal) = arc.plane(at);
                let (bp, up, gp, np) = angle_about(u.value, wp.value, normal.value);
                let (be, ue, ge, ne) = angle_about(u.value, we.value, normal.value);
                let (ga, gb) = normal.back(np - ne * value);
                let difference = opening(bp) - value * opening(be);
                let radius = u.length();
                let lever = radius.value;
                rows.row(radius.value * difference)
                    .scalar(difference, &radius)
                    .spatial((up - ue * value) * lever, &u)
                    .spatial(gp * lever, &wp)
                    .spatial(ge * (-value * lever), &we)
                    .spatial(ga * lever, &a)
                    .spatial(gb * lever, &b);
            }
            Equation::AtJet { point, jet } => {
                let Jet::Points { columns, weights } = &jets[jet] else {
                    unreachable!("a point is held at a place of a curve linear in its points")
                };
                let p = at.point(point);
                let place = Jet::combined(columns, weights, 0, at);
                for &axis in Axis::ALL.iter().take(at.dimension) {
                    let e = axis.unit();
                    let mut row = rows.row(e.dot(p.value - place));
                    row.spatial(e, &p);
                    for (&column, w) in columns.iter().zip(weights) {
                        row.spatial(e * -w[0], &at.point(column));
                    }
                }
            }
            Equation::ArcAngleInSpace { arc, value } => {
                let c = at.point(arc.center);
                let (u, w) = (at.point(arc.start).minus(&c), at.point(arc.end).minus(&c));
                let (a, b, normal) = arc.plane(at);
                let (beta, gu, gw, gn) = angle_about(u.value, w.value, normal.value);
                let (ga, gb) = normal.back(gn);
                let opening = opening(beta);
                let radius = u.length();
                let lever = radius.value;
                rows.row(radius.value * (opening - value))
                    .scalar(opening - value, &radius)
                    .spatial(gu * lever, &u)
                    .spatial(gw * lever, &w)
                    .spatial(ga * lever, &a)
                    .spatial(gb * lever, &b);
            }
            Equation::EllipseAxes { center, major, minor } => {
                let c = at.point(center);
                let (u, w) = (at.point(major).minus(&c), at.point(minor).minus(&c));
                let (r, gw, gu) = dot_over_length(w.value, u.value);
                rows.row(r).spatial(gw, &w).spatial(gu, &u);
            }
            Equation::OnEllipse {
                point,
                center,
                major,
                minor,
            } => {
                let c = at.point(center);
                let p = at.point(point).minus(&c);
                let u = at.point(major).minus(&c);
                let b = at.point(minor).minus(&c).length();
                let (r, gp, gu, gb) = on_ellipse(p.value.xy(), u.value.xy(), b.value);
                rows.row(r).planar(gp, &p).planar(gu, &u).scalar(gb, &b);
            }
            Equation::ShoulderOnMedian(conic) => {
                let (p, a) = conic.median(at);
                let (r, gp, ga) = cross_over_length(p.value, a.value, Axis::Z);
                rows.row(r).spatial(gp, &p).spatial(ga, &a);
            }
            Equation::Fullness { conic, value, lever } => {
                let (p, a) = conic.median(at);
                let (r, gp, ga) = fraction_along(p.value, a.value);
                rows.row(lever * (r - value))
                    .spatial(gp * lever, &p)
                    .spatial(ga * lever, &a);
            }
            Equation::OnConic { point, conic } => {
                let q = at.point(point);
                let corners = [conic.start, conic.apex, conic.end].map(|corner| at.point(corner));
                let (shoulder, median) = conic.median(at);
                let (w, by_shoulder, by_median) = apex_weight(shoulder.value, median.value);
                let (r, by) = on_conic(q.value.xy(), corners.each_ref().map(|p| p.value.xy()), w);
                let mut row = rows.row(r);
                row.planar(by.point, &q);
                for (by_corner, corner) in by.corners.into_iter().zip(&corners) {
                    row.planar(by_corner, corner);
                }
                row.spatial(by_shoulder * by.weight, &shoulder)
                    .spatial(by_median * by.weight, &median);
            }
            Equation::Fix { point, at: target } => {
                let q = at.point(point).minus(&Spatial::constant(target));
                for &axis in &Axis::ALL[..at.dimension] {
                    rows.row(q.value[axis.index()]).grad(1.0, q.grad(axis));
                }
            }
            Equation::Distance { a, b, value } => {
                let l = at.lengths().segment(&at.point(a), &at.point(b));
                rows.row(l.value - value).scalar(1.0, &l);
            }
            Equation::Angle { a, b, target } => {
                let (da, db) = (a.direction(at), b.direction(at));
                let (angle, ga, gb) = angle_between(da.value.xy(), db.value.xy());
                let w = unroll(angle - target, 0.0, TAU);
                let la = da.length();
                rows.row(la.value * w)
                    .scalar(w, &la)
                    .planar(ga * la.value, &da)
                    .planar(gb * la.value, &db);
            }
            Equation::AngleInSpace { a, b, value } => {
                let (da, db) = (a.direction(at), b.direction(at));
                let (angle, ga, gb) = angle_in_space(da.value, db.value);
                let w = angle - value;
                let la = da.length();
                rows.row(la.value * w)
                    .scalar(w, &la)
                    .spatial(ga * la.value, &da)
                    .spatial(gb * la.value, &db);
            }
            Equation::Radius { round, factor, value } => {
                let radius = round.held_radius(at);
                rows.row(factor * radius.value - value).scalar(factor, &radius);
            }
            Equation::ArcAngle {
                center,
                start,
                end,
                sign,
                value,
            } => {
                let c = at.point(center);
                let (u, w) = (at.point(start).minus(&c), at.point(end).minus(&c));
                let (beta, gu, gw) = angle_between(u.value.xy(), w.value.xy());
                let opening = opening(sign * beta);
                let radius = u.length();
                let lever = sign * radius.value;
                rows.row(radius.value * (opening - value))
                    .scalar(opening - value, &radius)
                    .planar(gu * lever, &u)
                    .planar(gw * lever, &w);
            }
            Equation::DistanceRatio { a, b, c, d, value } => {
                let lengths = at.lengths();
                let measured = lengths.segment(&at.point(a), &at.point(b));
                let reference = lengths.segment(&at.point(c), &at.point(d));
                rows.row(measured.value - value * reference.value)
                    .scalar(1.0, &measured)
                    .scalar(-value, &reference);
            }
            Equation::EndContinuity {
                order,
                a,
                b,
                across,
                scale,
            } => {
                let (a, b) = (&jets[a], &jets[b]);
                let (ca, cb) = (a.derivatives(at), b.derivatives(at));
                let parting = match order {
                    1 => sine(ca[0], cb[0]),
                    2 => binormal_curvature(ca[0], ca[1]) + binormal_curvature(cb[0], cb[1]),
                    _ => {
                        binormal_curvature_change(ca[0], ca[1], ca[2]) - binormal_curvature_change(cb[0], cb[1], cb[2])
                    }
                };
                for (_, e, by_tangent) in across.turn(parting, ca[0]) {
                    let zero = Vec3::ZERO;
                    // The residual and its derivatives by the derivatives of both jets, e held.
                    let (value, mut ga, gb) = match order {
                        1 => {
                            let (r, da, db) = sine_along(ca[0], cb[0], e);
                            (r, [da, zero, zero], [db, zero, zero])
                        }
                        2 => {
                            let (ra, a1, a2) = binormal_curvature_along(ca[0], ca[1], e);
                            let (rb, b1, b2) = binormal_curvature_along(cb[0], cb[1], e);
                            (ra + rb, [a1, a2, zero], [b1, b2, zero])
                        }
                        _ => {
                            let (ra, a1, a2, a3) = binormal_curvature_change_along(ca[0], ca[1], ca[2], e);
                            let (rb, b1, b2, b3) = binormal_curvature_change_along(cb[0], cb[1], cb[2], e);
                            (ra - rb, [a1, a2, a3], [b1 * -1.0, b2 * -1.0, b3 * -1.0])
                        }
                    };
                    ga[0] = ga[0] + by_tangent;
                    let mut row = rows.row(scale * value);
                    a.spread(at, ga.map(|g| g * scale), &mut row);
                    b.spread(at, gb.map(|g| g * scale), &mut row);
                }
            }
        }
    }
}

/// −1 for a negative value, otherwise 1: the side or sense a dimension keeps.
///
/// The value is one of the state the system is built from, and the sign chooses the branch of an equation, not a
/// side of a measurement: the solve starts there, and at 0 both branches lie equally near it.
pub(crate) fn sign_of(value: f64) -> f64 {
    match compare_exact(
        value,
        0.0,
        "a value of the state the system is built from, choosing a branch: at 0 both lie equally near, and 1 is the \
         convention",
    ) {
        Ordering::Less => -1.0,
        Ordering::Equal | Ordering::Greater => 1.0,
    }
}

/// The system of equations of a sketch, built once per solve.
///
/// Invariant: every column of an equation is below `unknowns`; `owners` has one entry per row, the constraint of the
/// row or empty for an implicit equation; `metric` is none in a spatial sketch. Established by [`System::new`].
///
/// # Cost
/// 8 bytes per unknown for the start values, a map entry per point and circle, about 100 bytes per equation, and a
/// shared pointer to the metric of a Surface Sketch.
pub(crate) struct System {
    dimension: usize,
    /// The metric of the sketch, in which the lengths of its dimensions are measured; none for the flat's own.
    metric: Option<Arc<dyn PlaneMetric>>,
    start: Vec<f64>,
    points: BTreeMap<SketchPointId, usize>,
    radii: BTreeMap<EntityId, usize>,
    /// The points of instances without unknowns, ascending by ID, which are placed once the others are.
    followers: BTreeSet<SketchPointId>,
    equations: Vec<Equation>,
    owners: Vec<Option<ConstraintId>>,
    /// The fixed curves the equations hold points on, by the index in their equation.
    curves: Vec<Arc<Curve>>,
    /// The jets of the conditions of continuity, by the index in their equation: two per condition, apart from the
    /// equations, whose other kinds are far smaller.
    jets: Vec<Jet>,
    /// The motions to the instances that something holds, by the index in their equations: one for all points of an
    /// instance.
    motions: Vec<HeldMotion>,
    /// The parallels of sources of offsets of which something holds a point, by the index in their equations.
    parallels: Vec<Parallel<usize>>,
    /// The curves that follow from points and hold one, by the index in their equations.
    moving: Vec<MovingCurve<usize>>,
}

/// What the equations of a system name by an index.
#[derive(Clone, Copy)]
struct Shapes<'a> {
    /// The fixed curves.
    curves: &'a [Arc<Curve>],
    /// The jets of the conditions of continuity.
    jets: &'a [Jet],
    /// The motions to instances.
    motions: &'a [HeldMotion],
    /// The parallels of the sources of offsets.
    parallels: &'a [Parallel<usize>],
    /// The curves that follow from points and hold one.
    moving: &'a [MovingCurve<usize>],
}

/// The motion to an instance of which something holds a point.
struct HeldMotion {
    /// The pattern, and the steps from its seed to the instance.
    instance: (PatternId, Steps),
    /// The motion, by the columns of the points it follows from.
    motion: InstanceMotion<usize>,
}

impl System {
    /// Whether a row uses a length integrated in the metric of the Faces.
    /// Equations of incidence and direction live in the flat even on a
    /// strained Surface Sketch.
    pub(crate) fn measures_lengths(&self) -> bool {
        self.metric.is_some()
            && self.equations.iter().any(|e| {
                matches!(
                    e,
                    Equation::AxisDistance { .. }
                        | Equation::LineDistance { .. }
                        | Equation::EqualLength { .. }
                        | Equation::EqualRadius { .. }
                        | Equation::Distance { .. }
                        | Equation::Radius { .. }
                        | Equation::DistanceRatio { .. }
                )
            })
    }

    /// Whether a row is scaled by a length of the state the system is built from, which its solution may change.
    ///
    /// # Cost
    /// O(equations).
    pub(crate) fn is_scaled_by_state(&self) -> bool {
        self.equations
            .iter()
            .any(|e| matches!(e, Equation::EndContinuity { .. } | Equation::Fullness { .. }))
    }

    /// The first arc in constraint order whose prescribed diameter cannot span its two held ends.
    /// Use the targets of the actual equations, including implicit fixes of derived points. For a Surface
    /// Sketch with its own metric a distance in the plane cannot establish this contradiction.
    ///
    /// # Cost
    /// On a failed solve only, O(e log e) time and O(e) space for e equations.
    pub(crate) fn arc_beyond_diameter(&self, sketch: &Sketch) -> Option<EntityId> {
        use pm_numerics::{Comparison, compare_with_tolerance};

        if self.metric.is_some() {
            return None;
        }
        let fixed: BTreeMap<_, _> = self
            .equations
            .iter()
            .filter_map(|equation| match *equation {
                Equation::Fix { point, at } => Some((point, at)),
                _ => None,
            })
            .collect();
        sketch.constraints().find_map(|(_, condition)| {
            let (id, diameter) = match condition.constraint {
                Constraint::Value(ValueConstraint::Radius { circle, value }) => (circle, 2.0 * value),
                Constraint::Value(ValueConstraint::Diameter { circle, value }) => (circle, value),
                _ => return None,
            };
            let EntityGeometry::Arc(arc) = &sketch.entity(id).geometry else {
                return None;
            };
            let start = fixed.get(&self.point_column(arc.start))?;
            let end = fixed.get(&self.point_column(arc.end))?;
            let endpoint_tolerance = 2.0 * LINEAR_RESOLUTION;
            match compare_with_tolerance(start.dist(*end), diameter, endpoint_tolerance) {
                Comparison::Greater => Some(id),
                Comparison::Less | Comparison::Within => None,
            }
        })
    }

    /// The system of `sketch` as it is, not after a change: [`System::after`] with the sketch itself before it.
    ///
    /// # Preconditions
    /// The invariants of the sketch hold (the kinds of every constraint were checked when it was added).
    ///
    /// # Cost
    /// O(points + entities + constraints · log points).
    pub(crate) fn new(sketch: &Sketch) -> System {
        System::after(sketch, sketch.into(), &[])
    }

    /// The system of `sketch`, its stored state as the start. A fixed point stays at its position in `before`, the
    /// sketch before the change being solved (edits, or derivations brought up to date), so that the change cannot
    /// move it; a point new in `sketch` stays where it was created. Signs are taken from `before` as well, where the
    /// objects existed there (see the module). Every one of `pulled` has unknowns, also a point of an instance that
    /// nothing else holds: what a drag pulls.
    ///
    /// # Preconditions
    /// Those of [`System::new`]; the points of `pulled` exist in the sketch.
    ///
    /// # Cost
    /// That of [`System::new`].
    pub(crate) fn after(sketch: &Sketch, before: Before<'_>, pulled: &[SketchPointId]) -> System {
        let dimension = sketch.dimension();
        let metric = sketch.metric();
        assert!(
            metric.is_none() || dimension == 2,
            "only a Surface Sketch has a metric of its own, and a Surface Sketch is planar"
        );
        let followers = sketch.follower_points(pulled);
        let mut start = Vec::new();
        let mut points = BTreeMap::new();
        for (id, p) in sketch.points().filter(|(id, _)| !followers.contains(id)) {
            points.insert(id, start.len());
            for k in 0..dimension {
                start.push(p.position[k]);
            }
        }
        // A circle on another turn or in an instance shares the radius of its original, which has the lower ID.
        let mut radii = BTreeMap::new();
        for (id, e) in sketch.entities() {
            if let EntityGeometry::Circle(c) = &e.geometry {
                match e.copy.map(|c| c.of).or(e.instance.map(|i| i.of)) {
                    Some(of) => {
                        let column = radii[&of];
                        radii.insert(id, column);
                    }
                    None => {
                        radii.insert(id, start.len());
                        start.push(c.radius);
                    }
                }
            }
        }
        let as_in = |before: &Sketch| {
            let mut values = start.clone();
            for (&id, &c) in &points {
                if let Some(p) = before.try_point(id) {
                    for k in 0..dimension {
                        values[c + k] = p.position[k];
                    }
                }
            }
            for (&id, &c) in &radii {
                if let Some(EntityGeometry::Circle(k)) = before.try_entity(id).map(|e| &e.geometry) {
                    values[c] = k.radius;
                }
            }
            values
        };
        let (mut signs, mut places) = (as_in(before.solved), as_in(before.laid));
        // Signs see the leg the solve starts from.
        for (handle, position) in sketch.handle_starts(before.solved) {
            // An instance without unknowns is placed from the solution.
            let Some(&column) = points.get(&handle) else { continue };
            for k in 0..dimension {
                start[column + k] = position[k];
                signs[column + k] = position[k];
                places[column + k] = position[k];
            }
        }
        let of_steps = sketch.signs_since(before.solved);
        let mut builder = Builder {
            dimension,
            metric: metric.as_deref(),
            sketch,
            before,
            points: &points,
            radii: &radii,
            start: &start,
            signs: &signs,
            places: &places,
            equations: Vec::new(),
            owners: Vec::new(),
            curves: Vec::new(),
            jets: Vec::new(),
            motions: Vec::new(),
            parallels: Vec::new(),
            moving: Vec::new(),
            nodes_of: &of_steps,
        };
        // A rigid motion keeps an arc an arc: an entity of an instance needs no equation of its own. Nor does an edge
        // of the model that is held point by point; on a way that takes the model back it would contradict its points,
        // which go straight where the arc turns. One that was cut back has an end of the sketch, which its equation
        // keeps on it.
        let is_held = |e: &Entity| e.is_taken() && e.geometry.points().into_iter().all(|p| sketch.is_fixed(p));
        let has_equations = |e: &Entity| e.instance.is_none() && !e.follows && !is_held(e);
        for (id, e) in sketch.own_entities().filter(|(_, e)| has_equations(e)) {
            match &e.geometry {
                EntityGeometry::Arc(a) => {
                    builder.push(
                        None,
                        Equation::Arc {
                            center: builder.column(a.center),
                            start: builder.column(a.start),
                            mid: builder.column(a.mid),
                            end: builder.column(a.end),
                        },
                    );
                    let across = sketch.line_across_step(id);
                    if let Some(line) = across {
                        builder.step_across(a, line);
                    }
                    if dimension == 3 && across.is_none() {
                        let arc = builder.arc(id);
                        builder.push(
                            None,
                            Equation::InPlaneOfArc {
                                direction: Straight::Line(LineColumns {
                                    start: arc.start,
                                    end: arc.center,
                                }),
                                arc,
                            },
                        );
                    }
                }
                EntityGeometry::Ellipse(_) | EntityGeometry::EllipticalArc(_) => {
                    let axes = builder.axes(&e.geometry);
                    builder.push(None, axes);
                    if let EntityGeometry::EllipticalArc(a) = &e.geometry {
                        for p in [a.start, a.mid, a.end] {
                            let on = builder.on_ellipse(builder.column(p), &e.geometry);
                            builder.push(None, on);
                        }
                    }
                }
                EntityGeometry::Conic(_) => {
                    let conic = builder.conic(id);
                    builder.push(None, Equation::ShoulderOnMedian(conic));
                }
                EntityGeometry::Point(_)
                | EntityGeometry::Line(_)
                | EntityGeometry::Circle(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::ControlPointSpline(_)
                | EntityGeometry::Text(_)
                | EntityGeometry::FixedCurve(_)
                | EntityGeometry::FixedPlane(_) => {}
            }
        }
        // A copy on another turn lies at its original moved by Rᵗᵘʳⁿ, owned by no constraint: the copy follows the
        // original as the entities of the original's points do.
        for (id, p) in sketch.points() {
            if let Some(copy) = p.copy {
                let motion = sketch
                    .turn_motion()
                    .expect("a sketch with copies on other turns goes around, which the solve checks first")
                    .power(copy.turn);
                builder.push(
                    None,
                    Equation::OnTurn {
                        point: builder.column(id),
                        original: builder.column(copy.of),
                        motion,
                    },
                );
            }
        }
        // A point of an instance lies at its original moved to the instance, owned by no constraint either.
        let mut motion_to: BTreeMap<(PatternId, Steps), usize> = BTreeMap::new();
        for &id in points.keys() {
            let Some(InstanceOf { pattern, of, steps }) = sketch.point(id).instance else {
                continue;
            };
            let instance = (pattern, steps);
            let motion = *motion_to.entry(instance).or_insert_with(|| {
                let motion = sketch.instance_motion(sketch.pattern(pattern), steps, &of_steps);
                let motion = motion.map(|p| builder.column(p));
                builder.motions.push(HeldMotion { instance, motion });
                builder.motions.len() - 1
            });
            builder.push(
                None,
                Equation::InInstance {
                    point: builder.column(id),
                    original: builder.column(of),
                    motion,
                },
            );
        }
        // A point of an offset of entities of the sketch that something holds goes with these, owned by no constraint.
        for (&id, _) in points.iter().filter(|(id, _)| sketch.point(**id).follows) {
            builder.offset_point(id);
        }
        for (circle, source, by) in sketch.offset_circles() {
            builder.push(
                None,
                Equation::RadiusApart {
                    radius: radii[&circle],
                    of: radii[&source],
                    by,
                },
            );
        }
        // The origin stays at (0, 0), owned by no constraint: a constraint that pulls it away is the one in conflict.
        builder.push(
            None,
            Equation::Fix {
                point: builder.column(sketch.origin()),
                at: Vec3::ZERO,
            },
        );
        // What derivations yield stays where they put it, owned by no constraint as the origin: a constraint that
        // contradicts the model is the one in conflict.
        for (id, p) in sketch.points() {
            if p.is_taken() {
                builder.push(
                    None,
                    Equation::Fix {
                        point: builder.column(id),
                        at: p.position,
                    },
                );
            }
        }
        for (id, e) in sketch.entities() {
            if let (true, EntityGeometry::Circle(c)) = (e.is_taken(), &e.geometry) {
                builder.push(
                    None,
                    Equation::HeldRadius {
                        radius: radii[&id],
                        value: c.radius,
                    },
                );
            }
        }
        for (id, c) in sketch.constraints() {
            builder.constraint(id, &c.constraint);
        }
        let (equations, owners) = (builder.equations, builder.owners);
        let (curves, jets) = (builder.curves, builder.jets);
        let (motions, parallels, moving) = (builder.motions, builder.parallels, builder.moving);
        System {
            dimension,
            metric,
            start,
            points,
            radii,
            followers,
            equations,
            owners,
            curves,
            jets,
            motions,
            parallels,
            moving,
        }
    }

    /// The number of coordinates of a point: 2 in a planar sketch, 3 in a spatial one.
    pub(crate) fn dimension(&self) -> usize {
        self.dimension
    }

    /// The number of unknowns.
    pub(crate) fn unknowns(&self) -> usize {
        self.start.len()
    }

    /// The number of rows.
    pub(crate) fn rows(&self) -> usize {
        self.owners.len()
    }

    /// The stored state of the sketch with initial positions for tangent handles.
    pub(crate) fn start(&self) -> Vector {
        Vector::from_values(self.start.clone())
    }

    /// The unknowns as they stand in `sketch`: the places of its points and the radii of its circles.
    ///
    /// # Preconditions
    /// `sketch` has the points and circles of the sketch of the system.
    ///
    /// # Cost
    /// O(unknowns · log(points + entities)).
    pub(crate) fn state_of(&self, sketch: &Sketch) -> Vector {
        let mut state = Vector::zeros(self.unknowns());
        for (point, column) in self.point_columns() {
            let place = sketch.point(point).position;
            for k in 0..self.dimension {
                state[column + k] = place[k];
            }
        }
        for (circle, column) in self.radius_columns() {
            let EntityGeometry::Circle(circle) = &sketch.entity(circle).geometry else {
                unreachable!("only a circle has a radius among the unknowns");
            };
            state[column] = circle.radius;
        }
        state
    }

    /// The unknowns as they stand in `sketch`, those of points it does not have as they stand in `solution`: an offset
    /// of entities of the sketch may have got them in a solve.
    ///
    /// # Preconditions
    /// `solution` has the points and circles of the sketch of the system, `sketch` those of them that are no part of
    /// an offset.
    ///
    /// # Cost
    /// O(unknowns · log(points + entities)).
    pub(crate) fn state_before(&self, sketch: &Sketch, solution: &Sketch) -> Vector {
        let mut state = self.state_of(solution);
        for (point, column) in self.point_columns() {
            if let Some(point) = sketch.try_point(point) {
                for k in 0..self.dimension {
                    state[column + k] = point.position[k];
                }
            }
        }
        for (circle, column) in self.radius_columns() {
            if let Some(EntityGeometry::Circle(circle)) = sketch.try_entity(circle).map(|e| &e.geometry) {
                state[column] = circle.radius;
            }
        }
        state
    }

    /// The start with every point and radius that the model holds in `sketch`, the sketch of the system, where it is in
    /// `was`, the one in which what hangs on them lay with them. The start itself where `was` is that sketch.
    ///
    /// # Cost
    /// O(points + entities).
    pub(crate) fn start_as_it_lay(&self, sketch: &Sketch, was: &Sketch) -> Vector {
        let mut start = self.start();
        for (&id, &c) in self.points.iter().filter(|&(&id, _)| sketch.point(id).is_taken()) {
            if let Some(p) = was.try_point(id) {
                for k in 0..self.dimension {
                    start[c + k] = p.position[k];
                }
            }
        }
        for (&id, &c) in self.radii.iter().filter(|&(&id, _)| sketch.entity(id).is_taken()) {
            if let Some(EntityGeometry::Circle(circle)) = was.try_entity(id).map(|e| &e.geometry) {
                start[c] = circle.radius;
            }
        }
        start
    }

    /// Puts into `state` the points of an entity that it has in the place of others where these are in `was`: `points`
    /// are the points it has in the sketch of the system, each with the one it had there in `was`. Two points that were
    /// merged are apart in it as they were, as far as the entity goes.
    ///
    /// # Preconditions
    /// `was` has the second of each pair.
    ///
    /// # Cost
    /// O(points).
    pub(crate) fn put_where_replaced(
        &self,
        state: &mut Vector,
        points: impl IntoIterator<Item = (SketchPointId, SketchPointId)>,
        was: &Sketch,
    ) {
        let replaced = points.into_iter().filter(|(now, there)| now != there);
        for (point, old) in replaced.filter(|&(point, _)| self.has_unknowns(point)) {
            let (c, place) = (self.point_column(point), was.point(old).position);
            for k in 0..self.dimension {
                state[c + k] = place[k];
            }
        }
    }

    /// The constraint of a row; empty for an implicit equation of an entity.
    pub(crate) fn owner(&self, row: usize) -> Option<ConstraintId> {
        self.owners[row]
    }

    /// The column of the x coordinate of a point; y and, in a spatial sketch, z are the next.
    ///
    /// # Preconditions
    /// The point belongs to the sketch of the system and is none of its [`System::followers`].
    pub(crate) fn point_column(&self, id: SketchPointId) -> usize {
        self.points[&id]
    }

    /// Whether the point has unknowns: none of the [`System::followers`] has.
    pub(crate) fn has_unknowns(&self, id: SketchPointId) -> bool {
        self.points.contains_key(&id)
    }

    /// The column of the radius of a circle; empty for other entities.
    pub(crate) fn radius_column(&self, id: EntityId) -> Option<usize> {
        self.radii.get(&id).copied()
    }

    /// The points of instances that have no unknown, ascending by ID ([`Sketch::follower_points`]).
    pub(crate) fn followers(&self) -> impl Iterator<Item = SketchPointId> + '_ {
        self.followers.iter().copied()
    }

    /// Every point that has unknowns with the column of its x coordinate, ascending by ID.
    pub(crate) fn point_columns(&self) -> impl Iterator<Item = (SketchPointId, usize)> + '_ {
        self.points.iter().map(|(&id, &c)| (id, c))
    }

    /// Every circle with the column of its radius, ascending by ID.
    pub(crate) fn radius_columns(&self) -> impl Iterator<Item = (EntityId, usize)> + '_ {
        self.radii.iter().map(|(&id, &c)| (id, c))
    }

    /// How the condition that `point` lies on `curve`, on all of the straight line or the circle it is a part of,
    /// changes with the unknowns where `sketch` lies: per equation of it the columns it depends on with its derivatives
    /// by them, ascending. The condition need not be one of the sketch.
    ///
    /// # Preconditions
    /// `sketch` is the sketch of the system, solved or not; `curve` is a line, an arc or a circle, and it, its points
    /// and `point` have unknowns.
    ///
    /// # Cost
    /// O(unknowns) per equation, at most two.
    pub(crate) fn derivatives_on_curve(
        &self,
        sketch: &Sketch,
        point: SketchPointId,
        curve: EntityId,
    ) -> Vec<Vec<(usize, f64)>> {
        let state = self.state_of(sketch);
        let mut builder = Builder {
            dimension: self.dimension,
            metric: self.metric.as_deref(),
            sketch,
            before: sketch.into(),
            points: &self.points,
            radii: &self.radii,
            start: state.values(),
            signs: state.values(),
            places: state.values(),
            equations: Vec::new(),
            owners: Vec::new(),
            curves: Vec::new(),
            jets: Vec::new(),
            motions: Vec::new(),
            parallels: Vec::new(),
            moving: Vec::new(),
            nodes_of: sketch,
        };
        builder.on_curve(None, point, curve);
        let (_, jacobian) = self.evaluated(&builder.equations, builder.owners.len(), &state);
        (0..jacobian.rows())
            .map(|row| {
                let derivatives = jacobian.row(row).iter().copied().enumerate();
                derivatives
                    .filter(|&(_, d)| {
                        !equal_exact(
                            &d,
                            &0.0,
                            "a derivative by an unknown the equation does not name is never written",
                        )
                    })
                    .collect()
            })
            .collect()
    }

    /// The residuals and the Jacobian at `x`.
    ///
    /// # Preconditions
    /// `x` has one entry per unknown.
    ///
    /// # Cost
    /// O(rows) evaluations without allocation, plus the two results: m entries and a dense m × n matrix. With a metric,
    /// every row that holds a length integrates it adaptively ([`Lengths`]): 15 evaluations of the metric per piece,
    /// one piece where the metric changes slowly along the segment or the arc, and the queue of the pieces.
    pub(crate) fn evaluate(&self, x: &Vector) -> (Vector, Matrix) {
        self.evaluated(&self.equations, self.owners.len(), x)
    }

    /// The residuals and the Jacobian of `equations`, which have `count` rows, at `x`.
    ///
    /// # Preconditions
    /// `x` has one entry per unknown, and the fixed curves, the jets, the motions, the parallels and the moving curves
    /// the equations name are those of the system.
    fn evaluated(&self, equations: &[Equation], count: usize, x: &Vector) -> (Vector, Matrix) {
        assert_eq!(x.len(), self.unknowns(), "one value per unknown");
        let mut residuals = Vector::zeros(count);
        let mut jacobian = Matrix::zeros(count, self.unknowns());
        let mut rows = Rows::new(&mut residuals, &mut jacobian);
        let at = At {
            x: x.values(),
            dimension: self.dimension,
            metric: self.metric.as_deref(),
        };
        let shapes = Shapes {
            curves: &self.curves,
            jets: &self.jets,
            motions: &self.motions,
            parallels: &self.parallels,
            moving: &self.moving,
        };
        let mut placed = PlacedPaths::default();
        for e in equations {
            e.evaluate(at, shapes, &mut placed, &mut rows);
        }
        assert_eq!(rows.written(), count, "every equation writes its rows");
        (residuals, jacobian)
    }
}

/// Translates constraints into equations.
struct Builder<'a> {
    dimension: usize,
    /// The metric of the sketch; none for the flat's own.
    metric: Option<&'a dyn PlaneMetric>,
    sketch: &'a Sketch,
    before: Before<'a>,
    points: &'a BTreeMap<SketchPointId, usize>,
    radii: &'a BTreeMap<EntityId, usize>,
    /// The values the solve starts from.
    start: &'a [f64],
    /// The values signs are taken from: the start, with the positions and radii of `before` as it was solved where the
    /// objects existed there.
    signs: &'a [f64],
    /// The same of `before` where it lies in the coordinates of the start: what is measured against a fixed curve,
    /// which lies in these coordinates.
    places: &'a [f64],
    equations: Vec<Equation>,
    owners: Vec<Option<ConstraintId>>,
    /// The fixed curves of the equations so far.
    curves: Vec<Arc<Curve>>,
    /// The jets of the equations so far.
    jets: Vec<Jet>,
    /// The motions to the instances of the equations so far.
    motions: Vec<HeldMotion>,
    /// The parallels of the equations so far.
    parallels: Vec<Parallel<usize>>,
    /// The curves of the equations so far that follow from points.
    moving: Vec<MovingCurve<usize>>,
    /// The sketch the nodes of a spline belong to that has its own ([`Sketch::signs_since`]).
    nodes_of: &'a Sketch,
}

impl Builder<'_> {
    fn push(&mut self, owner: Option<ConstraintId>, equation: Equation) {
        for _ in 0..equation.rows(self.dimension) {
            self.owners.push(owner);
        }
        self.equations.push(equation);
    }

    fn column(&self, p: SketchPointId) -> usize {
        self.points[&p]
    }

    fn geometry(&self, e: EntityId) -> &EntityGeometry<SketchPointId> {
        &self.sketch.entity(e).geometry
    }

    /// Takes a parallel into those of the system; its index there.
    fn beside(&mut self, of: Parallel<SketchPointId>) -> usize {
        self.parallels.push(Parallel {
            source: of.source.map(|p| self.points[p]),
            distance: of.distance,
        });
        self.parallels.len() - 1
    }

    /// The equations of a point of an offset of entities of the sketch ([`Sketch::place_in_offset`]).
    fn offset_point(&mut self, id: SketchPointId) {
        let point = self.column(id);
        // One whose place nothing tells is free until the offset is settled anew.
        let Some(place) = self.sketch.place_in_offset(id, self.nodes_of) else {
            return;
        };
        match place {
            OffsetPlace::Corner(sides) => {
                let sides = sides.map(|(of, near)| (self.beside(of), near));
                for (parallel, near) in sides {
                    self.push(None, Equation::OnParallel { point, parallel, near });
                }
            }
            OffsetPlace::End(of, end) => {
                let parallel = self.beside(of);
                self.push(None, Equation::AtParallelEnd { point, parallel, end });
            }
            OffsetPlace::On(other) => {
                let b = self.column(other);
                self.push(None, Equation::SamePlace { a: point, b });
            }
            OffsetPlace::MiddleOf(arc) => {
                let arc = self.arc(arc);
                self.push(None, Equation::MiddleOfArc(arc));
            }
        }
    }

    fn line(&self, e: EntityId) -> LineColumns {
        let l = self.geometry(e).line();
        LineColumns {
            start: self.column(l.start),
            end: self.column(l.end),
        }
    }

    fn arc(&self, e: EntityId) -> ArcColumns {
        let a = self.geometry(e).arc();
        ArcColumns {
            center: self.column(a.center),
            start: self.column(a.start),
            mid: self.column(a.mid),
            end: self.column(a.end),
        }
    }

    /// # Preconditions
    /// The entity is a conic, as the kinds of a constraint are checked when it is added.
    fn conic(&self, e: EntityId) -> ConicColumns {
        let c = self.geometry(e).conic();
        ConicColumns {
            start: self.column(c.start),
            end: self.column(c.end),
            apex: self.column(c.apex),
            shoulder: self.column(c.shoulder),
        }
    }

    /// The column of the centre of a curve that has one, as the kinds of a constraint are checked when it is added.
    fn center(&self, e: EntityId) -> usize {
        let center = self.geometry(e).center();
        self.column(*center.expect("the entity of a relation of centres has a centre"))
    }

    fn round(&self, e: EntityId) -> RoundColumns {
        match self.geometry(e).round() {
            RoundEntity::Circle(c) => RoundColumns::Circle {
                center: self.column(c.center),
                radius: self.radii[&e],
            },
            RoundEntity::Arc(a) => RoundColumns::Arc {
                center: self.column(a.center),
                start: self.column(a.start),
                end: self.column(a.end),
                sense: if self.counterclockwise(e) { 1.0 } else { -1.0 },
            },
        }
    }

    /// The unknowns where signs are taken from.
    fn signs(&self) -> At<'_> {
        At {
            x: self.signs,
            dimension: self.dimension,
            metric: self.metric,
        }
    }

    /// The unknowns where the sketch lay before the change.
    fn places(&self) -> At<'_> {
        At {
            x: self.places,
            dimension: self.dimension,
            metric: self.metric,
        }
    }

    /// The unknowns where the solve starts.
    fn starts(&self) -> At<'_> {
        At {
            x: self.start,
            dimension: self.dimension,
            metric: self.metric,
        }
    }

    /// The point whose x coordinate is in `column`, where signs are taken from.
    fn at(&self, column: usize) -> Vec3 {
        self.signs().point(column).value
    }

    /// A point, of which `point` is the column of the x coordinate, on a fixed curve: on a periodic curve all around,
    /// as a point on an arc lies on its circle; on another over the range of the entity, beyond its ends on the
    /// tangent there, as a point on a line lies on its extension. Its foot where it lay before by the general
    /// projection (over a period of a periodic curve), the range of the search a period around it on a periodic
    /// curve, and the components across the tangent there.
    ///
    /// # Cost
    /// One general projection (see [`GeometricAlgorithmsCurve::project`]).
    fn on_fixed_curve(&mut self, point: usize, f: &FixedCurveEntity<SketchPointId>) -> Equation {
        let foot = self.foot_on(point, f);
        let across = self.across_direction(f.curve.derivatives(foot.start, 1).at(1));
        Equation::OnFixedCurve { foot, across }
    }

    /// The point of column `point` on the spline `curve` ([`Equation::OnMovingCurve`]). Its foot is sought from where
    /// the point lay before by the general projection onto the spline as it lay then.
    ///
    /// # Cost
    /// The curve, built twice, and one general projection (see [`GeometricAlgorithmsCurve::project`]).
    fn on_spline(&mut self, point: usize, curve: EntityId) -> Equation {
        let moving = self.sketch.moving_curve(curve, self.nodes_of).map(|p| self.points[p]);
        let places = self.places();
        let from = places.point(point).value;
        // A spline whose points gave no curve before has no place to start from but its own beginning; every spline
        // runs from 0 to 1.
        let start = moving.nearest(from, |&c| places.point(c).value).unwrap_or(0.0);
        let starts = self.starts();
        let off = moving.off(starts.point(point).value, start, |&c| starts.point(c).value);
        let across = self.across_direction(off.map_or(Vec3::ZERO, |off| off.tangent));
        self.moving.push(moving);
        Equation::OnMovingCurve {
            point,
            curve: self.moving.len() - 1,
            start,
            across,
        }
    }

    /// The foot of the point of column `point` on the fixed curve `f`, as the equations seek it: from where the point
    /// lay before by the general projection (over a period of a periodic curve), and then over a period around it on a
    /// periodic curve, over the range of the entity on another. Takes the curve into the curves of the system.
    ///
    /// # Cost
    /// One general projection (see [`GeometricAlgorithmsCurve::project`]).
    fn foot_on(&mut self, point: usize, f: &FixedCurveEntity<SketchPointId>) -> FootColumns {
        let curve = &f.curve;
        let from = self.places().point(point).value;
        let (start, t0, t1) = match curve.period() {
            Some(period) => {
                let (lo, hi) = curve.defined_range(curve.period_start());
                let (start, _) = curve.project(from, lo, hi);
                (start, start - period / 2.0, start + period / 2.0)
            }
            None => (curve.project(from, f.t0, f.t1).0, f.t0, f.t1),
        };
        self.curves.push(curve.clone());
        FootColumns {
            point,
            curve: self.curves.len() - 1,
            start,
            t0,
            t1,
        }
    }

    /// Holds the arc of the step of a pattern about `line` across that, owned by no constraint: its centre on the line
    /// unless that is one of its ends, and the ways from there to its start, its middle and its end perpendicular to
    /// it. With these the arc lies in a plane at any opening; two of the three would leave it free to tilt where they
    /// lie on one line, at a half turn or near a full one.
    fn step_across(&mut self, arc: &ArcEntity<SketchPointId>, line: EntityId) {
        let axis = self.line(line);
        let center = self.column(arc.center);
        if center != axis.start && center != axis.end {
            self.on_curve(None, arc.center, line);
        }
        for point in [arc.start, arc.mid, arc.end] {
            let way = LineColumns {
                start: center,
                end: self.column(point),
            };
            let (a, b) = (Straight::Line(way), Straight::Line(axis));
            self.push(None, Equation::Perpendicular { a, b });
        }
    }

    /// The directions a condition across `line` is measured along ([`Across`]).
    fn across(&self, line: LineColumns) -> Across {
        self.across_direction(line.direction(self.starts()).value)
    }

    /// The directions a condition across a direction is measured along, `d` where the solve starts ([`Across`]): near
    /// that direction the two hardly turn, so that where a solve moves little, as most do, its last Jacobian is that of
    /// fixed directions.
    fn across_direction(&self, d: Vec3) -> Across {
        match self.dimension {
            2 => Across::Plane,
            _ => Across::in_space(d),
        }
    }

    /// Match the coordinates of two points starting at columns `a` and `b`. A parallel to an axis
    /// leaves that coordinate free. Incidence with a point matches all coordinates.
    fn align(&mut self, owner: ConstraintId, a: usize, b: usize, free: Option<Axis>) {
        for other in Axis::ALL[..self.dimension].iter().filter(|&&k| Some(k) != free) {
            let k = other.index();
            self.push(
                Some(owner),
                Equation::Coordinate {
                    a: a + k,
                    b: b + k,
                    sign: 1.0,
                    value: 0.0,
                },
            );
        }
    }

    /// The point of column `point` on the fixed plane `plane`.
    ///
    /// # Preconditions
    /// `plane` is a fixed plane, as the kinds of a constraint are checked when it is added.
    fn on_plane(&self, point: usize, plane: EntityId) -> Equation {
        let EntityGeometry::FixedPlane(p) = self.geometry(plane) else {
            panic!("a point is put on a plane, as the kinds of a constraint are checked when it is added");
        };
        Equation::OnPlane {
            point,
            origin: p.origin,
            normal: p.normal,
        }
    }

    /// The distance of `b` from `a` along `axis`, in the direction they have where signs are taken from.
    fn axis_distance(&self, a: SketchPointId, b: SketchPointId, axis: Axis, value: f64) -> Equation {
        let (ca, cb) = (self.column(a), self.column(b));
        let k = axis.index();
        Equation::AxisDistance {
            a: ca,
            b: cb,
            axis,
            sign: sign_of(self.signs[cb + k] - self.signs[ca + k]),
            value,
        }
    }

    /// The signed distance of `point` from the straight line through `line` in the plane, where signs are taken from.
    fn side(&self, line: LineColumns, point: Vec3) -> f64 {
        let s = self.at(line.start);
        cross_over_length(point - s, self.at(line.end) - s, Axis::Z).0
    }

    /// Whether the arc runs counterclockwise: (mid − start) × (end − mid) has a positive z.
    fn counterclockwise(&self, e: EntityId) -> bool {
        let a = self.geometry(e).arc();
        arc_counterclockwise(
            self.at(self.column(a.start)).xy(),
            self.at(self.column(a.mid)).xy(),
            self.at(self.column(a.end)).xy(),
        )
    }

    /// The common point of two curves ([`Sketch::common_point`]), at which tangency and continuity are formulated
    /// whenever there is one, not only at a shared end: also at one that the model puts on both as the sketch lies now.
    /// This is no choice among solutions: tangent curves meet only at their point of contact (lines: lie on each other),
    /// so a point on both is that point. Formulated anywhere instead, "distance equal to a radius" would have a double
    /// root there: the distance of the centre from a line through a point of the circle is r·cos θ for the angle θ
    /// between the line and the tangent at that point, so the residual is about −r·θ²/2, never positive, with a
    /// vanishing gradient in θ. Its row equals that of the point on the circle, so the system is singular at the
    /// solution: the analysis counts a degree of freedom too many, and the solver, which sees no first-order effect of
    /// turning the line, lowers the residual by shrinking the radius and stops with the angle still open by about
    /// √(2·target/r). Two circles with a point on both behave the same way. At the common point the conditions have
    /// simple roots and independent rows.
    ///
    /// # Cost
    /// That of [`Sketch::common_point`].
    fn common_point(&self, a: EntityId, b: EntityId) -> Option<SketchPointId> {
        self.sketch.common_point(a, b)
    }

    fn is_line(&self, e: EntityId) -> bool {
        matches!(self.geometry(e), EntityGeometry::Line(_))
    }

    /// The perpendicular semi-axes of an ellipse or an arc of one.
    ///
    /// # Preconditions
    /// The geometry is an ellipse or an arc of one.
    fn axes(&self, geometry: &EntityGeometry<SketchPointId>) -> Equation {
        let [center, major, minor] = geometry.ellipse_axes().expect("an ellipse or an arc of one");
        Equation::EllipseAxes {
            center: self.column(*center),
            major: self.column(*major),
            minor: self.column(*minor),
        }
    }

    /// The point in `point` on the ellipse of an ellipse or an arc of one.
    ///
    /// # Preconditions
    /// The geometry is an ellipse or an arc of one.
    fn on_ellipse(&self, point: usize, geometry: &EntityGeometry<SketchPointId>) -> Equation {
        let [center, major, minor] = geometry.ellipse_axes().expect("an ellipse or an arc of one");
        Equation::OnEllipse {
            point,
            center: self.column(*center),
            major: self.column(*major),
            minor: self.column(*minor),
        }
    }

    /// G1 between two curves: at their common point if they have one (see [`Builder::common_point`]), otherwise
    /// anywhere.
    fn tangent(&mut self, owner: ConstraintId, a: EntityId, b: EntityId) {
        if [a, b]
            .iter()
            .any(|&e| matches!(self.geometry(e), EntityGeometry::ControlPointSpline(_)))
        {
            return self.continuous(owner, a, b, 1);
        }
        let common = self.common_point(a, b);
        let equation = match (self.is_straight(a), self.is_straight(b)) {
            (true, true) => match common {
                Some(_) => self.parallel(a, b, common),
                None => return self.collinear(owner, a, b),
            },
            (true, false) => return self.line_round_tangent(owner, a, b, common),
            (false, true) => return self.line_round_tangent(owner, b, a, common),
            (false, false) => {
                let (ra, rb) = (self.round(a), self.round(b));
                match common {
                    Some(p) if self.dimension == 3 => Equation::ArcsTangentInSpace {
                        point: self.column(p),
                        a: self.arc(a),
                        b: self.arc(b),
                        across_radius: true,
                    },
                    Some(p) => Equation::CentersAligned {
                        point: self.column(p),
                        a: ra.center_column(),
                        b: rb.center_column(),
                    },
                    None => {
                        let distance = (self.at(ra.center_column()) - self.at(rb.center_column())).length();
                        let (va, vb) = (ra.radius(self.signs()).value, rb.radius(self.signs()).value);
                        // Internal if the centre of the smaller round lies inside the larger one in the state the
                        // system is built from: a branch, chosen where the solve starts. At a tie both branches lie
                        // equally near (the touch internally or externally is as far as the smaller radius).
                        let larger = larger_exact(
                            va,
                            vb,
                            "the larger of two radii of the state: at a tie either is the larger, with the same value",
                        );
                        let internal = compare_exact(
                            distance,
                            larger,
                            "values of the state the system is built from, choosing a branch: at a tie both lie \
                             equally near",
                        ) == Ordering::Less;
                        Equation::RoundsTouch {
                            a: ra,
                            b: rb,
                            internal,
                            sign: sign_of(va - vb),
                        }
                    }
                }
            }
        };
        self.push(Some(owner), equation);
    }

    /// A line and a circle or an arc tangent: radius perpendicular to the line at their common point, in space also
    /// the line in the plane of the arc; otherwise the centre at the distance of the radius from the line on the side
    /// it is on.
    fn line_round_tangent(
        &mut self,
        owner: ConstraintId,
        line: EntityId,
        round: EntityId,
        common: Option<SketchPointId>,
    ) {
        let r = self.round(round);
        let equation = match common {
            Some(p) => Equation::RadiusPerpendicular {
                line: self.straight(line, common),
                center: r.center_column(),
                point: self.column(p),
            },
            None => {
                let l = self.line(line);
                Equation::LineTouchesRound {
                    line: l,
                    round: r,
                    sign: sign_of(self.side(l, self.at(r.center_column()))),
                }
            }
        };
        self.push(Some(owner), equation);
        if self.dimension == 3 {
            let arc = self.arc(round);
            let direction = self.straight(line, common);
            self.push(Some(owner), Equation::InPlaneOfArc { direction, arc });
        }
    }

    /// Continuity of `order` (1 for tangency, 2 or 3) at the common point. Two lines continue straight, two arcs share
    /// their centre, in space also their plane (the tangent of the one in the plane of the other); for them G3 is G2,
    /// because their curvature is constant. Every other pair takes every order from 1 on by the rows of
    /// [`Equation::EndContinuity`] from the jets there ([`Builder::jets_at`]), scaled by the length of the shorter curve
    /// ([`Builder::scale_of`], at least the linear resolution) as far as they are known ([`Builder::known_scale`]).
    fn continuous(&mut self, owner: ConstraintId, a: EntityId, b: EntityId, order: usize) {
        let is_alike = matches!(
            (self.geometry(a), self.geometry(b)),
            (EntityGeometry::Line(_), EntityGeometry::Line(_)) | (EntityGeometry::Arc(_), EntityGeometry::Arc(_))
        );
        if !is_alike {
            let (ja, jb) = self.jets_at(a, b);
            let across = self.across_direction(ja.derivatives(self.starts())[0]);
            self.jets.extend([ja, jb]);
            let (ja, jb) = (self.jets.len() - 2, self.jets.len() - 1);
            let length = smaller_exact(
                self.scale_of(a),
                self.scale_of(b),
                "lengths of the state the system is built from, the scale of rows: at a tie either",
            );
            let length = larger_exact(
                length,
                LINEAR_RESOLUTION,
                "a length of the state against its floor, the scale of rows: at a tie either",
            );
            for j in 1..=order {
                let factorial: f64 = (1..=j).map(|k| k as f64).product();
                let scale = (0..j).fold(1.0, |s, _| s * length) / factorial;
                let scaled = |scale: f64| Equation::EndContinuity {
                    order: j,
                    a: ja,
                    b: jb,
                    across,
                    scale,
                };
                let scale = self.known_scale(&scaled(1.0), scale);
                self.push(Some(owner), scaled(scale));
            }
            return;
        }
        let equation = if self.is_line(a) {
            self.parallel(a, b, None)
        } else {
            Equation::SamePlace {
                a: self.round(a).center_column(),
                b: self.round(b).center_column(),
            }
        };
        self.push(Some(owner), equation);
        if self.dimension == 3 && !self.is_line(a) {
            let point = self
                .common_point(a, b)
                .expect("curvature continuous curves share an end, as the kinds of a constraint are checked");
            let equation = Equation::ArcsTangentInSpace {
                point: self.column(point),
                a: self.arc(a),
                b: self.arc(b),
                across_radius: false,
            };
            self.push(Some(owner), equation);
        }
    }

    /// The factor for the rows of `unscaled`, at most `scale`, at which their rounding where the solve starts stays
    /// within the target of a solve ([`CONSTRAINT_TARGET`]). A curvature is a quotient of the points by the square of
    /// the length they lie apart, its change one by the cube. Where a spline has been cut or given a point close to one
    /// of its knots, these are thousands of times shorter than the curve, and its length as the scale would ask for more
    /// than the coordinates say: the solve would move the sketch far for the rounding of a row that holds.
    ///
    /// The rounding of a row is that of the coordinates ([`COORDINATE_ROUNDING`]) times its derivatives by them.
    ///
    /// # Cost
    /// An evaluation of the rows, with a dense Jacobian of theirs.
    fn known_scale(&self, unscaled: &Equation, scale: f64) -> f64 {
        let count = unscaled.rows(self.dimension);
        let mut residuals = Vector::zeros(count);
        let mut jacobian = Matrix::zeros(count, self.start.len());
        let mut rows = Rows::new(&mut residuals, &mut jacobian);
        let placed = &mut PlacedPaths::default();
        let shapes = Shapes {
            curves: &self.curves,
            jets: &self.jets,
            motions: &self.motions,
            parallels: &self.parallels,
            moving: &self.moving,
        };
        unscaled.evaluate(self.starts(), shapes, placed, &mut rows);
        let rounding = (0..count).map(|row| {
            let by_coordinates = (0..self.start.len()).map(|c| (jacobian[(row, c)] * self.start[c]).abs());
            by_coordinates.sum::<f64>() * COORDINATE_ROUNDING * f64::EPSILON
        });
        rounding.fold(scale, |scale, rounding| {
            match compare_exact(
                rounding * scale,
                CONSTRAINT_TARGET,
                "a bound of a rounding against the target it has to stay within; at a tie the scale is the same",
            ) {
                Ordering::Greater => CONSTRAINT_TARGET / rounding,
                Ordering::Less | Ordering::Equal => scale,
            }
        })
    }

    /// Two lines on the same straight line: both points of `b` on the straight line through `a`.
    fn collinear(&mut self, owner: ConstraintId, a: EntityId, b: EntityId) {
        let (la, lb) = (self.line(a), self.line(b));
        let across = self.across(la);
        for point in [lb.start, lb.end] {
            self.push(
                Some(owner),
                Equation::OnLine {
                    line: la,
                    point,
                    across,
                },
            );
        }
    }

    /// Two curves at a right angle, at least one of them a line: a line across a circle or an arc in the plane has the
    /// centre on it, in space it runs across the tangent of the arc at their common point; any other two are straight
    /// directions ([`Builder::straight`]) at a right angle, of a curve that has a direction only at a point of it that
    /// at their common point ([`Builder::common_point`]).
    ///
    /// A line that ends at the centre of the circle runs through it wherever it lies: its row is zero.
    fn perpendicular(&mut self, a: EntityId, b: EntityId) -> Equation {
        // The line first: its row is the length of the line along the other curve.
        let (line, other) = if self.is_line(a) { (a, b) } else { (b, a) };
        match self.geometry(other) {
            EntityGeometry::Arc(_) if self.dimension == 3 => {
                let end = self.common_point(line, other).expect(
                    "a line across an arc in space shares an end with it, as the kinds of a constraint are checked",
                );
                Equation::AcrossArcInSpace {
                    line: self.line(line),
                    arc: self.arc(other),
                    point: self.column(end),
                }
            }
            EntityGeometry::Circle(_) | EntityGeometry::Arc(_) => {
                let line = self.line(line);
                Equation::OnLine {
                    line,
                    point: self.round(other).center_column(),
                    across: self.across(line),
                }
            }
            EntityGeometry::Line(_) => Equation::Perpendicular {
                a: self.straight(line, None),
                b: self.straight(other, None),
            },
            _ => {
                let common = self.common_point(line, other);
                Equation::Perpendicular {
                    a: self.straight(line, None),
                    b: self.straight(other, common),
                }
            }
        }
    }

    /// Two straight directions parallel, the components of da × db / |db| across `b`: of two lines, or of tangents at
    /// the common point `common` ([`Builder::straight`]).
    fn parallel(&mut self, a: EntityId, b: EntityId, common: Option<SketchPointId>) -> Equation {
        let (sa, sb) = (self.straight(a, common), self.straight(b, common));
        let across = match sb {
            Straight::Line(lb) => self.across(lb),
            Straight::Tangent(foot) => self.across_direction(self.curves[foot.curve].derivatives(foot.start, 1).at(1)),
        };
        Equation::Parallel { a: sa, b: sb, across }
    }

    /// The jets of the curves `a` and `b` at their common point ([`Builder::common_point`]): of a curve that ends there
    /// running into it, of one that holds the point at a fraction of its range ([`Builder::sides`]) running to the side
    /// opposite the other's tangent where signs are taken from, against a fixed curve where the sketch lay: the branch
    /// the state decides.
    ///
    /// # Preconditions
    /// Both are lines, arcs, conics, fixed curves or splines by control points with a common point, an end of at least
    /// one of them, as the kinds of a constraint are checked.
    fn jets_at(&self, a: EntityId, b: EntityId) -> (Jet, Jet) {
        let joint = self
            .common_point(a, b)
            .expect("continuous curves have a common point, as the kinds of a constraint are checked");
        let (pa, pb) = (self.sides(a, joint), self.sides(b, joint));
        let is_fixed = |e: EntityId| matches!(self.geometry(e), EntityGeometry::FixedCurve(_));
        let state = match is_fixed(a) || is_fixed(b) {
            true => self.places(),
            false => self.signs(),
        };
        let facing = |e: EntityId, t: f64, other: &Jet| {
            let forward = self.jet_of(e, joint, t, 1.0);
            let along = forward.derivatives(state)[0].dot(other.derivatives(state)[0]);
            self.jet_of(e, joint, t, -sign_of(along))
        };
        match (pa, pb) {
            ((ta, Some(sa)), (tb, Some(sb))) => (self.jet_of(a, joint, ta, sa), self.jet_of(b, joint, tb, sb)),
            ((ta, Some(sa)), (tb, None)) => {
                let ja = self.jet_of(a, joint, ta, sa);
                let jb = facing(b, tb, &ja);
                (ja, jb)
            }
            ((ta, None), (tb, Some(sb))) => {
                let jb = self.jet_of(b, joint, tb, sb);
                (facing(a, ta, &jb), jb)
            }
            ((_, None), (_, None)) => {
                unreachable!("continuity takes an end of one of its curves, as its kinds are checked")
            }
        }
    }

    /// Where the curve `e` meets its point `joint`: at an end the parameter there and the sense into the curve (1 at
    /// its start, −1 at its end); inside it, held at a fraction of its range by a `CurveFraction`, the parameter there
    /// and no sense. The parameter of a line, a conic and a spline by control points runs over [0, 1], that of a fixed
    /// curve over its range; an arc takes its point itself.
    fn sides(&self, e: EntityId, joint: SketchPointId) -> (f64, Option<f64>) {
        let geometry = self.geometry(e);
        let (lo, hi) = match geometry {
            EntityGeometry::FixedCurve(f) => (f.t0, f.t1),
            _ => (0.0, 1.0),
        };
        match geometry.ends() {
            Some((start, _)) if start == joint => (lo, Some(1.0)),
            Some((_, end)) if end == joint => (hi, Some(-1.0)),
            _ => {
                let fraction = self
                    .sketch
                    .constraints()
                    .find_map(|(_, c)| match c.constraint {
                        Constraint::Value(ValueConstraint::CurveFraction { point, curve, value })
                            if point == joint && curve == e =>
                        {
                            Some(value)
                        }
                        _ => None,
                    })
                    .expect(
                        "a point inside a curve of continuity is held at a fraction of it, as its kinds are checked",
                    );
                (lo + fraction * (hi - lo), None)
            }
        }
    }

    /// The jet of the curve `e` at its point `joint`, at its parameter `t` ([`Builder::sides`]), its parameter running
    /// along it (`sense` 1) or against it (−1).
    fn jet_of(&self, e: EntityId, joint: SketchPointId, t: f64, sense: f64) -> Jet {
        match self.geometry(e) {
            EntityGeometry::ControlPointSpline(s) => {
                let basis = s
                    .knot_vector()
                    .expect("a spline of a sketch has valid knots, as its entity is checked")
                    .basis(t, JET_ORDERS - 1);
                let first = usize::try_from(basis.first()).expect("an open spline has no point before its first");
                let degree = s.degree;
                let columns = (0..=degree).map(|r| self.column(s.points[first + r])).collect();
                let weights = (0..=degree)
                    .map(|r| {
                        [
                            basis.at(0, r),
                            sense * basis.at(1, r),
                            basis.at(2, r),
                            sense * basis.at(3, r),
                        ]
                    })
                    .collect();
                Jet::Points { columns, weights }
            }
            EntityGeometry::Line(l) => Jet::Points {
                columns: vec![self.column(l.start), self.column(l.end)],
                weights: vec![[1.0 - t, -sense, 0.0, 0.0], [t, sense, 0.0, 0.0]],
            },
            EntityGeometry::Arc(_) => Jet::Arc {
                arc: self.arc(e),
                point: self.column(joint),
                sense,
            },
            // The point is an end of it, and its parameter runs into it from there.
            EntityGeometry::Conic(c) => {
                let conic = self.conic(e);
                Jet::Conic(if joint == c.start { conic } else { conic.reversed() })
            }
            EntityGeometry::FixedCurve(f) => {
                let d = f.curve.derivatives(t, JET_ORDERS - 1);
                Jet::Constant {
                    derivatives: [d.at(1) * sense, d.at(2), d.at(3) * sense],
                }
            }
            _ => unreachable!("continuity takes lines, arcs, conics, fixed curves and splines by control points"),
        }
    }

    /// The length that scales a row of the curve of `e`: of the chain of the points that give the curve, from its start
    /// to its end (over the middle of an arc, the apex of a conic, the control points of a spline), in the sketch the
    /// system is built from; of a fixed curve that of [`SCALE_CHORDS`] chords. It is of the order of the length of the
    /// curve, and there also where the points give no curve or one whose length no integral reaches: a spline that
    /// turns back in a cusp, a conic whose apex the model moved onto its chord. 0 only where all the points lie on each
    /// other.
    ///
    /// # Preconditions
    /// `e` is a line, an arc, a conic, a fixed curve or a spline by control points, as the kinds of a constraint are
    /// checked.
    ///
    /// # Cost
    /// O(points of the curve), an allocation for them; for a fixed curve [`SCALE_CHORDS`] + 1 evaluations.
    fn scale_of(&self, e: EntityId) -> f64 {
        let at = |p: &SketchPointId| self.sketch.point(*p).position;
        let chain: Vec<Vec3> = match self.geometry(e) {
            EntityGeometry::Line(l) => [l.start, l.end].iter().map(at).collect(),
            EntityGeometry::Arc(a) => [a.start, a.mid, a.end].iter().map(at).collect(),
            EntityGeometry::Conic(c) => [c.start, c.apex, c.end].iter().map(at).collect(),
            EntityGeometry::ControlPointSpline(s) => s.points.iter().map(at).collect(),
            EntityGeometry::FixedCurve(f) => part_bounds(f.t0, f.t1, SCALE_CHORDS).map(|t| f.curve.eval(t)).collect(),
            _ => unreachable!("continuity takes lines, arcs, conics, fixed curves and splines by control points"),
        };
        chain.windows(2).map(|w| w[0].dist(w[1])).sum()
    }

    /// The straight direction of `e` in a condition at the point `common`: of a line its own; of a conic the leg from
    /// that end of it to its apex, of a spline by control points that to the control point next to it; of a fixed curve
    /// its unit tangent at the foot of that point, which the sketch holds on it (an end of the curve among them).
    ///
    /// # Preconditions
    /// `e` is a line, a conic or a spline by control points that ends at `common`, or a fixed curve with that point on
    /// it, as the kinds of a constraint are checked.
    fn straight(&mut self, e: EntityId, common: Option<SketchPointId>) -> Straight {
        match self.geometry(e) {
            EntityGeometry::FixedCurve(f) => {
                let f = f.clone();
                let point = common
                    .expect("a fixed curve has a tangent at a point on it, as the kinds of a constraint are checked");
                Straight::Tangent(self.foot_on(self.column(point), &f))
            }
            geometry @ (EntityGeometry::Conic(_) | EntityGeometry::ControlPointSpline(_)) => {
                let end = common.expect(
                    "a conic and a spline have a direction at an end of them, as the kinds of a constraint are checked",
                );
                let leg = geometry.leg_pairs().into_iter().find(|leg| leg.contains(&end));
                let [a, b] =
                    leg.expect("a conic and an open spline by control points have a leg at each of their ends");
                Straight::Line(LineColumns {
                    start: self.column(end),
                    end: self.column(if a == end { b } else { a }),
                })
            }
            _ => Straight::Line(self.line(e)),
        }
    }

    /// The point of column `point` at the fraction `value` of the arc `arc`, by its angle and so by its length: on its
    /// circle, in space in its plane as well (the chord from the start of the arc to the point lies in it), and at
    /// that fraction of the opening angle from the start. Pushes the first of these equations for `owner` and returns
    /// the last.
    fn at_arc_fraction(&mut self, owner: Option<ConstraintId>, point: usize, arc: EntityId, value: f64) -> Equation {
        let round = self.round(arc);
        let arc = self.arc(arc);
        self.push(owner, Equation::OnRound { point, round });
        if self.dimension == 3 {
            let direction = Straight::Line(LineColumns {
                start: arc.start,
                end: point,
            });
            self.push(owner, Equation::InPlaneOfArc { direction, arc });
        }
        Equation::ArcFraction { arc, point, value }
    }

    /// Whether `e` takes part in tangency as a straight direction ([`Builder::straight`]): a line, a conic at an end of
    /// it, or a fixed curve at a point on it.
    fn is_straight(&self, e: EntityId) -> bool {
        matches!(
            self.geometry(e),
            EntityGeometry::Line(_) | EntityGeometry::Conic(_) | EntityGeometry::FixedCurve(_)
        )
    }

    /// Holds `point` on `curve`, on all of the straight line, the circle or the ellipse it is a part of; on a spline
    /// and a fixed curve, which are part of nothing longer, on the tangent beyond an end.
    ///
    /// # Preconditions
    /// The curve is one a point can be held on: no text and no plane.
    fn on_curve(&mut self, owner: Option<ConstraintId>, point: SketchPointId, curve: EntityId) {
        let equation = match self.geometry(curve) {
            EntityGeometry::Line(_) => Equation::OnLine {
                line: self.line(curve),
                point: self.column(point),
                across: self.across(self.line(curve)),
            },
            EntityGeometry::Ellipse(_) | EntityGeometry::EllipticalArc(_) => {
                self.on_ellipse(self.column(point), self.geometry(curve))
            }
            EntityGeometry::Conic(_) => Equation::OnConic {
                point: self.column(point),
                conic: self.conic(curve),
            },
            EntityGeometry::FixedCurve(f) => {
                let (f, point) = (f.clone(), self.column(point));
                match self.sketch.parallel_along(curve, self.nodes_of) {
                    Some(parallel) => Equation::OnParallel {
                        point,
                        parallel: self.beside(parallel),
                        near: None,
                    },
                    None => self.on_fixed_curve(point, &f),
                }
            }
            EntityGeometry::InterpolatingSpline(_) | EntityGeometry::ControlPointSpline(_) => {
                self.on_spline(self.column(point), curve)
            }
            EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_) => {
                panic!(
                    "no point is held on a text or a plane, as the kinds of a constraint are checked when it is added"
                )
            }
            EntityGeometry::Arc(_) if self.dimension == 3 => {
                let arc = self.arc(curve);
                let p = self.column(point);
                self.push(
                    owner,
                    Equation::OnRound {
                        point: p,
                        round: self.round(curve),
                    },
                );
                Equation::InPlaneOfArc {
                    direction: Straight::Line(LineColumns {
                        start: arc.start,
                        end: p,
                    }),
                    arc,
                }
            }
            EntityGeometry::Circle(_) | EntityGeometry::Arc(_) | EntityGeometry::Point(_) => Equation::OnRound {
                point: self.column(point),
                round: self.round(curve),
            },
        };
        self.push(owner, equation);
    }

    fn constraint(&mut self, id: ConstraintId, constraint: &Constraint<SketchPointId, EntityId>) {
        use GeometricConstraint as G;
        use ValueConstraint as V;
        if let Some((point, entity)) = constraint.held_on_curve()
            && let EntityGeometry::Point(target) = self.geometry(entity)
        {
            return self.align(id, self.column(point), self.column(target.point), None);
        }
        let owner = Some(id);
        let equation = match constraint {
            Constraint::Geometric(g) => match *g {
                G::HorizontalLine { line } => {
                    let l = self.line(line);
                    return self.align(id, l.start, l.end, Some(Axis::X));
                }
                G::HorizontalPoints { a, b } => return self.align(id, self.column(a), self.column(b), Some(Axis::X)),
                G::VerticalLine { line } => {
                    let l = self.line(line);
                    return self.align(id, l.start, l.end, Some(Axis::Y));
                }
                G::VerticalPoints { a, b } => return self.align(id, self.column(a), self.column(b), Some(Axis::Y)),
                G::DepthLine { line } => {
                    let l = self.line(line);
                    return self.align(id, l.start, l.end, Some(Axis::Z));
                }
                G::DepthPoints { a, b } => return self.align(id, self.column(a), self.column(b), Some(Axis::Z)),
                G::PointOnPlane { point, plane } => self.on_plane(self.column(point), plane),
                G::LineOnPlane { line, plane } => {
                    let l = self.line(line);
                    for end in [l.start, l.end] {
                        let on = self.on_plane(end, plane);
                        self.push(Some(id), on);
                    }
                    return;
                }
                G::Parallel { line_a, line_b } => self.parallel(line_a, line_b, None),
                G::Perpendicular { curve_a, curve_b } => self.perpendicular(curve_a, curve_b),
                G::Collinear { line_a, line_b } => return self.collinear(id, line_a, line_b),
                G::Tangent { curve_a, curve_b } => return self.tangent(id, curve_a, curve_b),
                G::CurvatureContinuous { curve_a, curve_b } => return self.continuous(id, curve_a, curve_b, 2),
                G::G3 { curve_a, curve_b } => return self.continuous(id, curve_a, curve_b, 3),
                G::Concentric { a, b } => Equation::SamePlace {
                    a: self.center(a),
                    b: self.center(b),
                },
                G::EqualLength { line_a, line_b } => Equation::EqualLength {
                    a: self.line(line_a),
                    b: self.line(line_b),
                },
                G::EqualDistance { a, b, c, d } => Equation::DistanceRatio {
                    a: self.column(a),
                    b: self.column(b),
                    c: self.column(c),
                    d: self.column(d),
                    value: 1.0,
                },
                G::EqualRadius { a, b } => Equation::EqualRadius {
                    a: self.round(a),
                    b: self.round(b),
                },
                G::Midpoint { point, curve } => {
                    let column = self.column(point);
                    match self.geometry(curve) {
                        EntityGeometry::Line(_) => Equation::Midpoint {
                            point: column,
                            line: self.line(curve),
                        },
                        // An arc has the point in its middle.
                        EntityGeometry::Arc(arc) => Equation::SamePlace {
                            a: column,
                            b: self.column(arc.mid),
                        },
                        EntityGeometry::FixedCurve(f) => {
                            let middle = f.middle().expect(
                                "a fixed curve with a midpoint has a middle, as the constraint is checked when it is \
                                 added and whenever the curve changes",
                            );
                            Equation::Fix {
                                point: column,
                                at: f.curve.eval(middle),
                            }
                        }
                        _ => unreachable!(
                            "a point is held in the middle of a line, an arc or a fixed curve, as its kinds are checked"
                        ),
                    }
                }
                G::Symmetric { a, b, line } => Equation::Symmetric {
                    a: self.column(a),
                    b: self.column(b),
                    line: self.line(line),
                    across: self.across(self.line(line)),
                },
                G::PointOnCurve { point, curve } => return self.on_curve(owner, point, curve),
                G::Fix { point } => {
                    let source = if self.before.laid.has_point(point) {
                        self.before.laid
                    } else {
                        self.sketch
                    };
                    let p = source.point(point).position;
                    Equation::Fix {
                        point: self.column(point),
                        at: p,
                    }
                }
            },
            Constraint::Value(v) => match *v {
                V::PointPointDistance { a, b, value } => Equation::Distance {
                    a: self.column(a),
                    b: self.column(b),
                    value,
                },
                V::CurveFraction { point, curve, value } => {
                    let column = self.column(point);
                    match self.geometry(curve) {
                        EntityGeometry::Line(_) | EntityGeometry::ControlPointSpline(_) => {
                            let jet = self.jet_of(curve, point, value, 1.0);
                            self.jets.push(jet);
                            Equation::AtJet {
                                point: column,
                                jet: self.jets.len() - 1,
                            }
                        }
                        EntityGeometry::Arc(_) => self.at_arc_fraction(owner, column, curve, value),
                        EntityGeometry::FixedCurve(f) => Equation::Fix {
                            point: column,
                            at: f.curve.eval(f.t0 + value * (f.t1 - f.t0)),
                        },
                        _ => unreachable!(
                            "a point is held at a fraction of a line, an arc, a spline by control points or a fixed \
                             curve, as its kinds are checked"
                        ),
                    }
                }
                V::DistanceRatio {
                    a,
                    b,
                    c,
                    d,
                    parts,
                    value,
                } => Equation::DistanceRatio {
                    a: self.column(a),
                    b: self.column(b),
                    c: self.column(c),
                    d: self.column(d),
                    value: value / f64::from(parts),
                },
                V::PointLineDistance { point, line, value } if self.dimension == 3 => Equation::GapFromLine {
                    line: self.line(line),
                    point: self.column(point),
                    value,
                },
                V::LineLineDistance { line_a, line_b, value } if self.dimension == 3 => {
                    let (la, lb) = (self.line(line_a), self.line(line_b));
                    let parallel = self.parallel(line_b, line_a, None);
                    self.push(owner, parallel);
                    Equation::GapFromLine {
                        line: la,
                        point: lb.start,
                        value,
                    }
                }
                V::PointLineDistance { point, line, value } => {
                    let l = self.line(line);
                    let p = self.column(point);
                    Equation::LineDistance {
                        line: l,
                        point: p,
                        sign: sign_of(self.side(l, self.at(p))),
                        value,
                    }
                }
                V::LineLineDistance { line_a, line_b, value } => {
                    let (la, lb) = (self.line(line_a), self.line(line_b));
                    let middle = (self.at(lb.start) + self.at(lb.end)) * 0.5;
                    let sign = sign_of(self.side(la, middle));
                    for point in [lb.start, lb.end] {
                        self.push(
                            owner,
                            Equation::LineDistance {
                                line: la,
                                point,
                                sign,
                                value,
                            },
                        );
                    }
                    return;
                }
                V::HorizontalDistance { a, b, value } => self.axis_distance(a, b, Axis::X, value),
                V::VerticalDistance { a, b, value } => self.axis_distance(a, b, Axis::Y, value),
                V::DepthDistance { a, b, value } => self.axis_distance(a, b, Axis::Z, value),
                V::Angle {
                    line_a,
                    line_b,
                    value,
                    supplementary,
                } => {
                    let (la, lb) = (self.line(line_a), self.line(line_b));
                    // The supplementary angle is the angle to the reverse of the second line.
                    let lb = if supplementary {
                        LineColumns {
                            start: lb.end,
                            end: lb.start,
                        }
                    } else {
                        lb
                    };
                    if self.dimension == 3 {
                        Equation::AngleInSpace { a: la, b: lb, value }
                    } else {
                        let da = self.at(la.end) - self.at(la.start);
                        let db = self.at(lb.end) - self.at(lb.start);
                        Equation::Angle {
                            a: la,
                            b: lb,
                            target: sign_of(da.xy().cross(db.xy())) * value,
                        }
                    }
                }
                V::Radius { circle, value } => Equation::Radius {
                    round: self.round(circle),
                    factor: 1.0,
                    value,
                },
                V::Diameter { circle, value } => Equation::Radius {
                    round: self.round(circle),
                    factor: 2.0,
                    value,
                },
                V::Rho { conic, value } => {
                    let conic = self.conic(conic);
                    let (_, median) = conic.median(self.signs());
                    Equation::Fullness {
                        conic,
                        value,
                        lever: larger_exact(
                            median.value.length(),
                            LINEAR_RESOLUTION,
                            "a length of the state against its floor, the scale of a row: at a tie either",
                        ),
                    }
                }
                V::ArcAngle { arc, value } if self.dimension == 3 => Equation::ArcAngleInSpace {
                    arc: self.arc(arc),
                    value,
                },
                V::ArcAngle { arc, value } => {
                    let a = self.geometry(arc).arc();
                    Equation::ArcAngle {
                        center: self.column(a.center),
                        start: self.column(a.start),
                        end: self.column(a.end),
                        sign: if self.counterclockwise(arc) { 1.0 } else { -1.0 },
                        value,
                    }
                }
            },
        };
        self.push(owner, equation);
    }
}
