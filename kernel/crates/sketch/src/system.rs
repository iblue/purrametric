//! The system of equations of a sketch: unknowns in a fixed order, one equation per implicit condition of an entity
//! and per constraint, with residuals in mm and the Jacobian from the two stages of [`crate::quantity`].
//!
//! **Unknowns**, in this order: x and y of every point ascending by ID, then the radius of every circle ascending by
//! ID. An arc has no radius of its own; it follows from its points, and a spline follows from its fit points.
//!
//! **Rows**, in this order: the implicit equations of the entities ascending by ID (an arc keeps start, mid and end
//! equally far from its centre and mid equally far from start and end; an ellipse keeps its semi-axes perpendicular,
//! an arc of one also its start, mid and end on the ellipse; a spline has none), the held points (the origin at (0, 0), then
//! every point of a derivation where it lies, ascending by ID) and the radii of the circles of derivations, then the
//! constraints ascending by ID, each with its rows in a fixed order. Redundant constraints are thereby found in the order they were added, so the
//! newer of two contradicting constraints is the one reported.
//!
//! **Formulations** avoid gradients that vanish where they matter: tangency at a common point is "radius
//! perpendicular to the line" (line and arc) or "centres and common point on a straight line" (two arcs) instead of a
//! distance equal to a radius. A common point is any point that the structure of the sketch puts on both curves: a
//! shared end, or a point that a constraint puts on one curve and that lies on the other. Every residual is a length,
//! so that "solved" means the same for every constraint: at most the sketch resolution.
//!
//! **Signs** that a distance or an angle keeps (the side of a point, the sense of rotation) are taken when the system
//! is built, so a solve never flips them: from the sketch before the change being solved where an object existed
//! there (before the edits, or before the derivations moved with the model), otherwise from the stored state. A
//! derivation that jumps past a point of the user therefore keeps the side the point was on.

use std::cmp::Ordering;
use std::collections::BTreeMap;
use std::f64::consts::TAU;

use pm_numerics::{Matrix, Vec2, Vector, compare_exact, larger_exact};

use pm_geometry::unroll;

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::entity::{EntityGeometry, RoundEntity};
use crate::id::{ConstraintId, EntityId, SketchPointId};
use crate::quantity::{
    Grad, Planar, Rows, Scalar, angle_between, arc_counterclockwise, cross_over_length, dot_over_length, on_ellipse,
    opening,
};
use crate::sketch::Sketch;

/// The columns of a line: its start and end points.
#[derive(Clone, Copy, Debug)]
struct LineColumns {
    start: usize,
    end: usize,
}

impl LineColumns {
    /// Stage 1 of a line: its start point.
    fn start(&self, x: &[f64]) -> Planar {
        Planar::point(x, self.start)
    }

    /// Stage 1 of a line: its end point.
    fn end(&self, x: &[f64]) -> Planar {
        Planar::point(x, self.end)
    }

    /// Stage 1 of a line: its direction, end − start.
    fn direction(&self, x: &[f64]) -> Planar {
        self.end(x).minus(&self.start(x))
    }
}

/// The columns of a circle or an arc.
#[derive(Clone, Copy, Debug)]
enum RoundColumns {
    /// A circle with its radius as an unknown.
    Circle { center: usize, radius: usize },
    /// An arc, whose radius is the distance of its start from its centre.
    Arc { center: usize, start: usize },
}

impl RoundColumns {
    /// Stage 1 of a circle or an arc: its centre.
    fn center(&self, x: &[f64]) -> Planar {
        match *self {
            RoundColumns::Circle { center, .. } | RoundColumns::Arc { center, .. } => Planar::point(x, center),
        }
    }

    /// The column of the x coordinate of the centre.
    fn center_column(&self) -> usize {
        match *self {
            RoundColumns::Circle { center, .. } | RoundColumns::Arc { center, .. } => center,
        }
    }

    /// Stage 1 of a circle or an arc: its radius, an unknown of a circle, |start − center| of an arc.
    fn radius(&self, x: &[f64]) -> Scalar {
        match *self {
            RoundColumns::Circle { radius, .. } => Scalar::column(x, radius),
            RoundColumns::Arc { center, start } => Planar::point(x, start).minus(&Planar::point(x, center)).length(),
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
    /// sign · (x[b] − x[a]) − value, on single coordinates: horizontal, vertical, distances in x and y.
    Coordinate { a: usize, b: usize, sign: f64, value: f64 },
    /// cross(da, db) / |db|: parallel lines.
    Parallel { a: LineColumns, b: LineColumns },
    /// dot(da, db) / |db|: perpendicular lines.
    Perpendicular { a: LineColumns, b: LineColumns },
    /// sign · (signed distance of each point from the straight line through `line`) − value: a point on a line,
    /// the distance of a point from a line, collinear lines and the distance of lines (both with two points).
    FromLine {
        line: LineColumns,
        points: [usize; 2],
        count: usize,
        sign: f64,
        value: f64,
    },
    /// sign · (signed distance of the centre from the line) − radius: a line tangent to a circle anywhere.
    LineTouchesRound {
        line: LineColumns,
        round: RoundColumns,
        sign: f64,
    },
    /// dot(point − center, d) / |d|: a line and an arc tangent at their common point.
    RadiusPerpendicular {
        line: LineColumns,
        center: usize,
        point: usize,
    },
    /// |ca − cb| − (ra + rb) outside each other, |ca − cb| − sign · (ra − rb) one inside the other: circles tangent
    /// anywhere.
    RoundsTouch {
        a: RoundColumns,
        b: RoundColumns,
        internal: bool,
        sign: f64,
    },
    /// cross(ca − p, cb − p) / |cb − p|: two arcs tangent at their common point p.
    CentersAligned { point: usize, a: usize, b: usize },
    /// x[a] − x[b], y[a] − y[b]: the same centre, and two arcs curvature continuous at a common point.
    SameCenter { a: usize, b: usize },
    /// |da| − |db|.
    EqualLength { a: LineColumns, b: LineColumns },
    /// ra − rb.
    EqualRadius { a: RoundColumns, b: RoundColumns },
    /// point − (start + end) / 2.
    Midpoint { point: usize, line: LineColumns },
    /// The midpoint of a and b on the line, b − a perpendicular to it.
    Symmetric { a: usize, b: usize, line: LineColumns },
    /// |point − c| − r.
    OnRound { point: usize, round: RoundColumns },
    /// (major − c) · (minor − c) / |major − c|: the semi-axes of an ellipse perpendicular.
    EllipseAxes { center: usize, major: usize, minor: usize },
    /// The point on the ellipse, by [`on_ellipse`].
    OnEllipse {
        point: usize,
        center: usize,
        major: usize,
        minor: usize,
    },
    /// point − at.
    Fix { point: usize, at: Vec2 },
    /// |b − a| − value.
    Distance { a: usize, b: usize, value: f64 },
    /// |da| · (angle from da to db − target), the angle difference wrapped into [−π, π].
    Angle {
        a: LineColumns,
        b: LineColumns,
        target: f64,
    },
    /// factor · r − value: radius (factor 1) and diameter (factor 2).
    Radius {
        round: RoundColumns,
        factor: f64,
        value: f64,
    },
    /// |start − c| · (opening angle − value), the opening angle measured in the direction `sign` (1
    /// counterclockwise) in [0, 2π).
    ArcAngle {
        center: usize,
        start: usize,
        end: usize,
        sign: f64,
        value: f64,
    },
}

impl Equation {
    /// The number of rows.
    fn rows(&self) -> usize {
        match self {
            Equation::Arc { .. } => 3,
            Equation::FromLine { count, .. } => *count,
            Equation::SameCenter { .. }
            | Equation::Midpoint { .. }
            | Equation::Symmetric { .. }
            | Equation::Fix { .. } => 2,
            Equation::Coordinate { .. }
            | Equation::Parallel { .. }
            | Equation::Perpendicular { .. }
            | Equation::LineTouchesRound { .. }
            | Equation::RadiusPerpendicular { .. }
            | Equation::RoundsTouch { .. }
            | Equation::CentersAligned { .. }
            | Equation::EqualLength { .. }
            | Equation::EqualRadius { .. }
            | Equation::OnRound { .. }
            | Equation::EllipseAxes { .. }
            | Equation::OnEllipse { .. }
            | Equation::Distance { .. }
            | Equation::Angle { .. }
            | Equation::Radius { .. }
            | Equation::ArcAngle { .. } => 1,
        }
    }

    /// Stage 2: writes the residuals and the rows of the Jacobian at `x`.
    fn evaluate(&self, x: &[f64], rows: &mut Rows<'_>) {
        match *self {
            Equation::Arc {
                center,
                start,
                mid,
                end,
            } => {
                let c = Planar::point(x, center);
                let (s, m, e) = (Planar::point(x, start), Planar::point(x, mid), Planar::point(x, end));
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
                rows.row(sign * (x[b] - x[a]) - value)
                    .grad(sign, &Grad::unit(b))
                    .grad(-sign, &Grad::unit(a));
            }
            Equation::Parallel { a, b } => {
                let (da, db) = (a.direction(x), b.direction(x));
                let (r, ga, gb) = cross_over_length(da.value, db.value);
                rows.row(r).planar(ga, &da).planar(gb, &db);
            }
            Equation::Perpendicular { a, b } => {
                let (da, db) = (a.direction(x), b.direction(x));
                let (r, ga, gb) = dot_over_length(da.value, db.value);
                rows.row(r).planar(ga, &da).planar(gb, &db);
            }
            Equation::FromLine {
                line,
                points,
                count,
                sign,
                value,
            } => {
                let (s, d) = (line.start(x), line.direction(x));
                for &p in &points[..count] {
                    let q = Planar::point(x, p).minus(&s);
                    let (r, gq, gd) = cross_over_length(q.value, d.value);
                    rows.row(sign * r - value).planar(gq * sign, &q).planar(gd * sign, &d);
                }
            }
            Equation::LineTouchesRound { line, round, sign } => {
                let (s, d) = (line.start(x), line.direction(x));
                let q = round.center(x).minus(&s);
                let radius = round.radius(x);
                let (r, gq, gd) = cross_over_length(q.value, d.value);
                rows.row(sign * r - radius.value)
                    .planar(gq * sign, &q)
                    .planar(gd * sign, &d)
                    .scalar(-1.0, &radius);
            }
            Equation::RadiusPerpendicular { line, center, point } => {
                let d = line.direction(x);
                let q = Planar::point(x, point).minus(&Planar::point(x, center));
                let (r, gq, gd) = dot_over_length(q.value, d.value);
                rows.row(r).planar(gq, &q).planar(gd, &d);
            }
            Equation::RoundsTouch { a, b, internal, sign } => {
                let distance = a.center(x).minus(&b.center(x)).length();
                let (ra, rb) = (a.radius(x), b.radius(x));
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
                let p = Planar::point(x, point);
                let (qa, qb) = (Planar::point(x, a).minus(&p), Planar::point(x, b).minus(&p));
                let (r, ga, gb) = cross_over_length(qa.value, qb.value);
                rows.row(r).planar(ga, &qa).planar(gb, &qb);
            }
            Equation::SameCenter { a, b } => {
                for k in 0..2 {
                    rows.row(x[a + k] - x[b + k])
                        .grad(1.0, &Grad::unit(a + k))
                        .grad(-1.0, &Grad::unit(b + k));
                }
            }
            Equation::EqualLength { a, b } => {
                let (la, lb) = (a.direction(x).length(), b.direction(x).length());
                rows.row(la.value - lb.value).scalar(1.0, &la).scalar(-1.0, &lb);
            }
            Equation::EqualRadius { a, b } => {
                let (ra, rb) = (a.radius(x), b.radius(x));
                rows.row(ra.value - rb.value).scalar(1.0, &ra).scalar(-1.0, &rb);
            }
            Equation::Midpoint { point, line } => {
                let p = Planar::point(x, point);
                let m = line.start(x).midpoint(&line.end(x));
                rows.row(p.value.x - m.value.x).grad(1.0, &p.x).grad(-1.0, &m.x);
                rows.row(p.value.y - m.value.y).grad(1.0, &p.y).grad(-1.0, &m.y);
            }
            Equation::Symmetric { a, b, line } => {
                let (pa, pb) = (Planar::point(x, a), Planar::point(x, b));
                let (s, d) = (line.start(x), line.direction(x));
                let q = pa.midpoint(&pb).minus(&s);
                let (r, gq, gd) = cross_over_length(q.value, d.value);
                rows.row(r).planar(gq, &q).planar(gd, &d);
                let w = pb.minus(&pa);
                let (r, gw, gd) = dot_over_length(w.value, d.value);
                rows.row(r).planar(gw, &w).planar(gd, &d);
            }
            Equation::OnRound { point, round } => {
                let distance = Planar::point(x, point).minus(&round.center(x)).length();
                let radius = round.radius(x);
                rows.row(distance.value - radius.value)
                    .scalar(1.0, &distance)
                    .scalar(-1.0, &radius);
            }
            Equation::EllipseAxes { center, major, minor } => {
                let c = Planar::point(x, center);
                let (u, w) = (Planar::point(x, major).minus(&c), Planar::point(x, minor).minus(&c));
                let (r, gw, gu) = dot_over_length(w.value, u.value);
                rows.row(r).planar(gw, &w).planar(gu, &u);
            }
            Equation::OnEllipse {
                point,
                center,
                major,
                minor,
            } => {
                let c = Planar::point(x, center);
                let p = Planar::point(x, point).minus(&c);
                let u = Planar::point(x, major).minus(&c);
                let b = Planar::point(x, minor).minus(&c).length();
                let (r, gp, gu, gb) = on_ellipse(p.value, u.value, b.value);
                rows.row(r).planar(gp, &p).planar(gu, &u).scalar(gb, &b);
            }
            Equation::Fix { point, at } => {
                let q = Planar::point(x, point).minus(&Planar::constant(at));
                rows.row(q.value.x).grad(1.0, &q.x);
                rows.row(q.value.y).grad(1.0, &q.y);
            }
            Equation::Distance { a, b, value } => {
                let l = Planar::point(x, b).minus(&Planar::point(x, a)).length();
                rows.row(l.value - value).scalar(1.0, &l);
            }
            Equation::Angle { a, b, target } => {
                let (da, db) = (a.direction(x), b.direction(x));
                let (angle, ga, gb) = angle_between(da.value, db.value);
                let w = unroll(angle - target, 0.0, TAU);
                let la = da.length();
                rows.row(la.value * w)
                    .scalar(w, &la)
                    .planar(ga * la.value, &da)
                    .planar(gb * la.value, &db);
            }
            Equation::Radius { round, factor, value } => {
                let radius = round.radius(x);
                rows.row(factor * radius.value - value).scalar(factor, &radius);
            }
            Equation::ArcAngle {
                center,
                start,
                end,
                sign,
                value,
            } => {
                let c = Planar::point(x, center);
                let (u, w) = (Planar::point(x, start).minus(&c), Planar::point(x, end).minus(&c));
                let (beta, gu, gw) = angle_between(u.value, w.value);
                let opening = opening(sign * beta);
                let radius = u.length();
                let lever = sign * radius.value;
                rows.row(radius.value * (opening - value))
                    .scalar(opening - value, &radius)
                    .planar(gu * lever, &u)
                    .planar(gw * lever, &w);
            }
        }
    }
}

/// −1 for a negative value, otherwise 1: the side or sense a dimension keeps.
///
/// The value is one of the state the system is built from, and the sign chooses the branch of an equation, not a
/// side of a measurement: the solve starts there, and at 0 both branches lie equally near it.
fn sign_of(value: f64) -> f64 {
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
/// row or empty for an implicit equation. Established by [`System::new`].
///
/// # Cost
/// 8 bytes per unknown for the start values, a map entry per point and circle, about 80 bytes per equation.
pub(crate) struct System {
    start: Vec<f64>,
    points: BTreeMap<SketchPointId, usize>,
    radii: BTreeMap<EntityId, usize>,
    equations: Vec<Equation>,
    owners: Vec<Option<ConstraintId>>,
}

impl System {
    /// The system of `sketch`, its stored state as the start. A fixed point stays at its position in `before`, the
    /// sketch before the change being solved (edits, or derivations brought up to date), so that the change cannot
    /// move it; a point new in `sketch` stays where it was created. Signs are taken from `before` as well, where the
    /// objects existed there (see the module).
    ///
    /// # Preconditions
    /// The invariants of the sketch hold (the kinds of every constraint were checked when it was added).
    ///
    /// # Cost
    /// O(points + entities + constraints · log points).
    pub(crate) fn new(sketch: &Sketch, before: &Sketch) -> System {
        let mut start = Vec::new();
        let mut points = BTreeMap::new();
        for (id, p) in sketch.points() {
            points.insert(id, start.len());
            start.push(p.position.x);
            start.push(p.position.y);
        }
        let mut radii = BTreeMap::new();
        for (id, e) in sketch.entities() {
            if let EntityGeometry::Circle(c) = &e.geometry {
                radii.insert(id, start.len());
                start.push(c.radius);
            }
        }
        let mut on_curve: BTreeMap<EntityId, Vec<SketchPointId>> = BTreeMap::new();
        for (_, c) in sketch.constraints() {
            if let Constraint::Geometric(
                GeometricConstraint::PointOnCurve { point, curve: entity }
                | GeometricConstraint::Midpoint { point, line: entity },
            ) = c.constraint
            {
                on_curve.entry(entity).or_default().push(point);
            }
        }
        let mut signs = start.clone();
        for (&id, &c) in &points {
            if let Some(p) = before.try_point(id) {
                signs[c] = p.position.x;
                signs[c + 1] = p.position.y;
            }
        }
        for (&id, &c) in &radii {
            if let Some(EntityGeometry::Circle(k)) = before.try_entity(id).map(|e| &e.geometry) {
                signs[c] = k.radius;
            }
        }
        let mut builder = Builder {
            sketch,
            before,
            points: &points,
            radii: &radii,
            on_curve: &on_curve,
            signs: &signs,
            equations: Vec::new(),
            owners: Vec::new(),
        };
        for (_, e) in sketch.entities() {
            match &e.geometry {
                EntityGeometry::Arc(a) => builder.push(
                    None,
                    Equation::Arc {
                        center: builder.column(a.center),
                        start: builder.column(a.start),
                        mid: builder.column(a.mid),
                        end: builder.column(a.end),
                    },
                ),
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
                EntityGeometry::Point(_)
                | EntityGeometry::Line(_)
                | EntityGeometry::Circle(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::Text(_) => {}
            }
        }
        // The origin stays at (0, 0), owned by no constraint: a constraint that pulls it away is the one in conflict.
        builder.push(
            None,
            Equation::Fix {
                point: builder.column(sketch.origin()),
                at: Vec2::ZERO,
            },
        );
        // What derivations yield stays where they put it, owned by no constraint as the origin: a constraint that
        // contradicts the model is the one in conflict.
        for (id, p) in sketch.points() {
            if p.derivation.is_some() {
                builder.push(
                    None,
                    Equation::Fix {
                        point: builder.column(id),
                        at: p.position.xy(),
                    },
                );
            }
        }
        for (id, e) in sketch.entities() {
            if let (Some(_), EntityGeometry::Circle(c)) = (e.derivation, &e.geometry) {
                builder.push(
                    None,
                    Equation::Radius {
                        round: builder.round(id),
                        factor: 1.0,
                        value: c.radius,
                    },
                );
            }
        }
        for (id, c) in sketch.constraints() {
            builder.constraint(id, &c.constraint);
        }
        let (equations, owners) = (builder.equations, builder.owners);
        System {
            start,
            points,
            radii,
            equations,
            owners,
        }
    }

    /// The number of unknowns.
    pub(crate) fn unknowns(&self) -> usize {
        self.start.len()
    }

    /// The number of rows.
    pub(crate) fn rows(&self) -> usize {
        self.owners.len()
    }

    /// The start values: the stored state of the sketch.
    pub(crate) fn start(&self) -> Vector {
        Vector::from_values(self.start.clone())
    }

    /// The constraint of a row; empty for an implicit equation of an entity.
    pub(crate) fn owner(&self, row: usize) -> Option<ConstraintId> {
        self.owners[row]
    }

    /// The column of the x coordinate of a point; y is the next.
    ///
    /// # Preconditions
    /// The point belongs to the sketch of the system.
    pub(crate) fn point_column(&self, id: SketchPointId) -> usize {
        self.points[&id]
    }

    /// The column of the radius of a circle; empty for other entities.
    pub(crate) fn radius_column(&self, id: EntityId) -> Option<usize> {
        self.radii.get(&id).copied()
    }

    /// Every point with the column of its x coordinate, ascending by ID.
    pub(crate) fn point_columns(&self) -> impl Iterator<Item = (SketchPointId, usize)> + '_ {
        self.points.iter().map(|(&id, &c)| (id, c))
    }

    /// Every circle with the column of its radius, ascending by ID.
    pub(crate) fn radius_columns(&self) -> impl Iterator<Item = (EntityId, usize)> + '_ {
        self.radii.iter().map(|(&id, &c)| (id, c))
    }

    /// The residuals and the Jacobian at `x`.
    ///
    /// # Preconditions
    /// `x` has one entry per unknown.
    ///
    /// # Cost
    /// O(rows) evaluations without allocation, plus the two results: m entries and a dense m × n matrix.
    pub(crate) fn evaluate(&self, x: &Vector) -> (Vector, Matrix) {
        assert_eq!(x.len(), self.unknowns(), "one value per unknown");
        let mut residuals = Vector::zeros(self.rows());
        let mut jacobian = Matrix::zeros(self.rows(), self.unknowns());
        let mut rows = Rows::new(&mut residuals, &mut jacobian);
        for e in &self.equations {
            e.evaluate(x.values(), &mut rows);
        }
        assert_eq!(rows.written(), self.owners.len(), "every equation writes its rows");
        (residuals, jacobian)
    }
}

/// Translates constraints into equations.
struct Builder<'a> {
    sketch: &'a Sketch,
    before: &'a Sketch,
    points: &'a BTreeMap<SketchPointId, usize>,
    radii: &'a BTreeMap<EntityId, usize>,
    /// The points that constraints put on each entity (`PointOnCurve`, `Midpoint`), ascending by the ID of the
    /// constraint.
    on_curve: &'a BTreeMap<EntityId, Vec<SketchPointId>>,
    /// The values signs are taken from: the start, with the positions and radii of `before` where the objects existed
    /// there.
    signs: &'a [f64],
    equations: Vec<Equation>,
    owners: Vec<Option<ConstraintId>>,
}

impl Builder<'_> {
    fn push(&mut self, owner: Option<ConstraintId>, equation: Equation) {
        for _ in 0..equation.rows() {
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

    fn line(&self, e: EntityId) -> LineColumns {
        let l = self.geometry(e).line();
        LineColumns {
            start: self.column(l.start),
            end: self.column(l.end),
        }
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
            },
        }
    }

    /// The point whose x coordinate is in `column`, where signs are taken from.
    fn at(&self, column: usize) -> Vec2 {
        Vec2::new(self.signs[column], self.signs[column + 1])
    }

    /// The signed distance of `point` from the straight line through `line`, where signs are taken from.
    fn side(&self, line: LineColumns, point: Vec2) -> f64 {
        let s = self.at(line.start);
        cross_over_length(point - s, self.at(line.end) - s).0
    }

    /// Whether the arc runs counterclockwise: (mid − start) × (end − mid) has a positive z.
    fn counterclockwise(&self, e: EntityId) -> bool {
        let a = self.geometry(e).arc();
        arc_counterclockwise(
            self.at(self.column(a.start)),
            self.at(self.column(a.mid)),
            self.at(self.column(a.end)),
        )
    }

    /// The points on the curve of `e`: its own (see [`EntityGeometry::points_on_curve`]), then those that
    /// constraints put on it.
    fn points_on(&self, e: EntityId) -> impl Iterator<Item = SketchPointId> + '_ {
        let constrained = self.on_curve.get(&e).map_or(&[][..], Vec::as_slice);
        self.geometry(e).points_on_curve().chain(constrained.iter().copied())
    }

    /// The common point of two curves: the first point on `a` that is on `b` as well, by the definition of the
    /// curves or by a constraint (see [`Builder::points_on`]). The ends of `a` come first, so a shared end point is
    /// the common point even if a constraint puts another point on both.
    ///
    /// Tangency is formulated at this point whenever there is one, not only at a shared end. This is no choice
    /// among solutions: tangent curves meet only at their point of contact (lines: lie on each other), so a point on
    /// both is that point. Formulated anywhere instead, "distance equal to a radius" would have a double root there:
    /// the distance of the centre from a line through a point of the circle is r·cos θ for the angle θ between the
    /// line and the tangent at that point, so the residual is about −r·θ²/2, never positive, with a vanishing
    /// gradient in θ. Its row equals that of the point on the circle, so the system is singular at the solution: the
    /// analysis counts a degree of freedom too many, and the solver, which sees no first-order effect of turning the
    /// line, lowers the residual by shrinking the radius and stops with the angle still open by about √(2·target/r).
    /// Two circles with a point on both behave the same way. At the common point the conditions have simple roots and
    /// independent rows.
    ///
    /// # Cost
    /// O(p_a · p_b) for p_a and p_b points on the curves, without allocation.
    fn common_point(&self, a: EntityId, b: EntityId) -> Option<SketchPointId> {
        self.points_on(a).find(|&p| self.points_on(b).any(|q| q == p))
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
        let common = self.common_point(a, b);
        let equation = match (self.is_line(a), self.is_line(b)) {
            (true, true) => match common {
                Some(_) => Equation::Parallel {
                    a: self.line(a),
                    b: self.line(b),
                },
                None => {
                    let lb = self.line(b);
                    Equation::FromLine {
                        line: self.line(a),
                        points: [lb.start, lb.end],
                        count: 2,
                        sign: 1.0,
                        value: 0.0,
                    }
                }
            },
            (true, false) => self.line_round_tangent(a, b, common),
            (false, true) => self.line_round_tangent(b, a, common),
            (false, false) => {
                let (ra, rb) = (self.round(a), self.round(b));
                match common {
                    Some(p) => Equation::CentersAligned {
                        point: self.column(p),
                        a: ra.center_column(),
                        b: rb.center_column(),
                    },
                    None => {
                        let distance = (self.at(ra.center_column()) - self.at(rb.center_column())).length();
                        let (va, vb) = (ra.radius(self.signs).value, rb.radius(self.signs).value);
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

    /// A line and a circle or an arc tangent: radius perpendicular to the line at their common point, otherwise the
    /// centre at the distance of the radius from the line on the side it is on.
    fn line_round_tangent(&self, line: EntityId, round: EntityId, common: Option<SketchPointId>) -> Equation {
        let (l, r) = (self.line(line), self.round(round));
        match common {
            Some(p) => Equation::RadiusPerpendicular {
                line: l,
                center: r.center_column(),
                point: self.column(p),
            },
            None => Equation::LineTouchesRound {
                line: l,
                round: r,
                sign: sign_of(self.side(l, self.at(r.center_column()))),
            },
        }
    }

    /// G2 and G3 at the common end point: two lines continue straight, two arcs share their centre. For lines and
    /// arcs G3 is G2, because their curvature is constant.
    fn continuous(&mut self, owner: ConstraintId, a: EntityId, b: EntityId) {
        let equation = if self.is_line(a) {
            Equation::Parallel {
                a: self.line(a),
                b: self.line(b),
            }
        } else {
            Equation::SameCenter {
                a: self.round(a).center_column(),
                b: self.round(b).center_column(),
            }
        };
        self.push(Some(owner), equation);
    }

    fn constraint(&mut self, id: ConstraintId, constraint: &Constraint<SketchPointId, EntityId>) {
        use GeometricConstraint as G;
        use ValueConstraint as V;
        let owner = Some(id);
        let coordinate = |a: usize, b: usize, sign: f64, value: f64| Equation::Coordinate { a, b, sign, value };
        let equation = match constraint {
            Constraint::Geometric(g) => match *g {
                G::HorizontalLine { line } => {
                    let l = self.line(line);
                    coordinate(l.start + 1, l.end + 1, 1.0, 0.0)
                }
                G::HorizontalPoints { a, b } => coordinate(self.column(a) + 1, self.column(b) + 1, 1.0, 0.0),
                G::VerticalLine { line } => {
                    let l = self.line(line);
                    coordinate(l.start, l.end, 1.0, 0.0)
                }
                G::VerticalPoints { a, b } => coordinate(self.column(a), self.column(b), 1.0, 0.0),
                G::Parallel { line_a, line_b } => Equation::Parallel {
                    a: self.line(line_a),
                    b: self.line(line_b),
                },
                G::Perpendicular { line_a, line_b } => Equation::Perpendicular {
                    a: self.line(line_a),
                    b: self.line(line_b),
                },
                G::Collinear { line_a, line_b } => {
                    let lb = self.line(line_b);
                    Equation::FromLine {
                        line: self.line(line_a),
                        points: [lb.start, lb.end],
                        count: 2,
                        sign: 1.0,
                        value: 0.0,
                    }
                }
                G::Tangent { curve_a, curve_b } => return self.tangent(id, curve_a, curve_b),
                G::CurvatureContinuous { curve_a, curve_b } | G::G3 { curve_a, curve_b } => {
                    return self.continuous(id, curve_a, curve_b);
                }
                G::Concentric { a, b } => Equation::SameCenter {
                    a: self.round(a).center_column(),
                    b: self.round(b).center_column(),
                },
                G::EqualLength { line_a, line_b } => Equation::EqualLength {
                    a: self.line(line_a),
                    b: self.line(line_b),
                },
                G::EqualRadius { a, b } => Equation::EqualRadius {
                    a: self.round(a),
                    b: self.round(b),
                },
                G::Midpoint { point, line } => Equation::Midpoint {
                    point: self.column(point),
                    line: self.line(line),
                },
                G::Symmetric { a, b, line } => Equation::Symmetric {
                    a: self.column(a),
                    b: self.column(b),
                    line: self.line(line),
                },
                G::PointOnCurve { point, curve } => match self.geometry(curve) {
                    EntityGeometry::Line(_) => Equation::FromLine {
                        line: self.line(curve),
                        points: [self.column(point); 2],
                        count: 1,
                        sign: 1.0,
                        value: 0.0,
                    },
                    EntityGeometry::Ellipse(_) | EntityGeometry::EllipticalArc(_) => {
                        self.on_ellipse(self.column(point), self.geometry(curve))
                    }
                    EntityGeometry::InterpolatingSpline(_) | EntityGeometry::Text(_) => {
                        panic!(
                            "no point is held on a spline, as the kinds of a constraint are checked when it is added"
                        )
                    }
                    EntityGeometry::Circle(_) | EntityGeometry::Arc(_) | EntityGeometry::Point(_) => {
                        Equation::OnRound {
                            point: self.column(point),
                            round: self.round(curve),
                        }
                    }
                },
                G::Fix { point } => {
                    let source = if self.before.has_point(point) {
                        self.before
                    } else {
                        self.sketch
                    };
                    let p = source.point(point).position;
                    Equation::Fix {
                        point: self.column(point),
                        at: p.xy(),
                    }
                }
            },
            Constraint::Value(v) => match *v {
                V::PointPointDistance { a, b, value } => Equation::Distance {
                    a: self.column(a),
                    b: self.column(b),
                    value,
                },
                V::PointLineDistance { point, line, value } => {
                    let l = self.line(line);
                    let p = self.column(point);
                    Equation::FromLine {
                        line: l,
                        points: [p; 2],
                        count: 1,
                        sign: sign_of(self.side(l, self.at(p))),
                        value,
                    }
                }
                V::LineLineDistance { line_a, line_b, value } => {
                    let (la, lb) = (self.line(line_a), self.line(line_b));
                    let middle = (self.at(lb.start) + self.at(lb.end)) * 0.5;
                    Equation::FromLine {
                        line: la,
                        points: [lb.start, lb.end],
                        count: 2,
                        sign: sign_of(self.side(la, middle)),
                        value,
                    }
                }
                V::HorizontalDistance { a, b, value } => {
                    let (ca, cb) = (self.column(a), self.column(b));
                    coordinate(ca, cb, sign_of(self.signs[cb] - self.signs[ca]), value)
                }
                V::VerticalDistance { a, b, value } => {
                    let (ca, cb) = (self.column(a) + 1, self.column(b) + 1);
                    coordinate(ca, cb, sign_of(self.signs[cb] - self.signs[ca]), value)
                }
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
                    let da = self.at(la.end) - self.at(la.start);
                    let db = self.at(lb.end) - self.at(lb.start);
                    Equation::Angle {
                        a: la,
                        b: lb,
                        target: sign_of(da.cross(db)) * value,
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
