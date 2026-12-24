//! What a dimension of the sketch measures and where it lies: the current value of its quantity in the solved sketch
//! and the points it is drawn between (the two points of a distance, the centre and radius of a circle, the vertex and
//! the sector of an angle), and the dimensions a selection of one or two objects allows, measured. A user interface
//! draws dimensions and offers them from this, without computing geometry of its own.
//!
//! The quantities are measured as the solver's equations measure them (the angle between directions, the opening of an
//! arc in its direction), through the same functions; a length (a distance, a radius) in the metric of the sketch, so
//! that a dimension of a Surface Sketch shows the length on its Faces.

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::Name;
use pm_numerics::{Box3, Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::PARALLEL_SINE;
use crate::constraint::{Constraint, ValueConstraint};
use crate::curve::arc_normal;
use crate::entity::{EntityGeometry, RoundEntity};
use crate::error::SketchError;
use crate::id::{ConstraintId, EntityId, SketchObject, SketchPointId};
use crate::lengths::Lengths;
use crate::quantity::{
    Axis, Scalar, Spatial, angle_about, angle_between, angle_in_space, arc_counterclockwise, distance_from_line,
    guarded_inverse, opening,
};
use crate::sketch::{Sketch, SketchSpace};

/// Where a dimension lies, in the sketch's coordinates: in a planar sketch in its plane (z = 0), in a spatial one in
/// space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DimensionGeometry {
    /// A distance between the points `a` and `b`: along `axis` (the unit x, y or, in space, z axis of the sketch) for a
    /// distance in x, y or z, along the line from `a` to `b` without one. For a distance from a line, `b` is the foot
    /// of `a` on it.
    Linear {
        /// The first point.
        a: Vec3,
        /// The second point.
        b: Vec3,
        /// The axis the distance is measured along, if not along a to b.
        axis: Option<Vec3>,
    },
    /// The radius or diameter of a circle or an arc, in the plane through `center` across `normal`.
    Radial {
        /// The centre.
        center: Vec3,
        /// The radius.
        radius: f64,
        /// Whether the dimension is the diameter.
        diameter: bool,
        /// The unit normal of the plane of the circle or the arc: +z of the sketch in a planar sketch, the normal of
        /// the arc in space.
        normal: Vec3,
    },
    /// An angle at `vertex`: from the unit direction `from`, turning about `normal` by `sweep` (counterclockwise seen
    /// from the normal if positive). The opposite sector, from −`from` by the same sweep, has the same angle. In a
    /// planar sketch the normal is +z of the sketch and the sweep signed; in space the normal is that of the plane of
    /// the angle, in which it turns by a positive sweep.
    Angular {
        /// The vertex: the intersection of two lines (in space, the middle between their nearest points), the centre
        /// of an arc.
        vertex: Vec3,
        /// The direction the sector starts at.
        from: Vec3,
        /// The signed angle of the sector, in rad.
        sweep: f64,
        /// The unit normal the sector turns about.
        normal: Vec3,
    },
}

impl DimensionGeometry {
    /// The point the label of the dimension is placed relative to (see [`crate::SketchConstraint::label`]): the middle
    /// of a distance, the centre of a circle, the vertex of an angle.
    pub fn anchor(&self) -> Vec3 {
        match *self {
            DimensionGeometry::Linear { a, b, .. } => (a + b) * 0.5,
            DimensionGeometry::Radial { center, .. } => center,
            DimensionGeometry::Angular { vertex, .. } => vertex,
        }
    }
}

/// A dimension as the solved sketch has it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredDimension {
    /// The value of its quantity now, in mm or rad: the dimension's value once solved.
    pub value: f64,
    /// Where it lies.
    pub geometry: DimensionGeometry,
}

/// A dimension a selection allows: the constraint with the value it measures now, so that adding it changes no
/// geometry, and where it lies.
#[derive(Clone, Debug, PartialEq)]
pub struct DimensionCandidate {
    /// The dimension, by the names of its objects.
    pub constraint: Constraint<Name, Name>,
    /// What it measures and where it lies.
    pub measured: MeasuredDimension,
}

impl Sketch {
    /// What a constraint measures now and where it lies, if it is a dimension.
    ///
    /// # Preconditions
    /// The constraint exists in this sketch.
    ///
    /// # Cost
    /// O(1); a length in the metric of a Surface Sketch on strained Faces one adaptive integration.
    pub fn measure(&self, id: ConstraintId) -> Option<MeasuredDimension> {
        match &self.constraint(id).constraint {
            Constraint::Value(v) => Some(self.measure_value(v)),
            Constraint::Geometric(_) => None,
        }
    }

    /// How full a conic is, whether a dimension holds it or not: how far its shoulder lies from the middle of its chord
    /// towards its apex, as a fraction of that way ([`ValueConstraint::Rho`]).
    ///
    /// # Parameters
    /// - `id`: the entity.
    ///
    /// # Returns
    /// The fraction; none for an entity that is no conic.
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::Frame;
    /// use pm_naming::{Name, Token};
    /// use pm_numerics::Vec3;
    /// use pm_sketch::{Shape, Sketch, SketchEdit, SketchRef};
    ///
    /// let point = |x: f64, y: f64| SketchEdit::AddPoint { position: Vec3::new(x, y, 0.0) };
    /// let created = |edit: usize| SketchRef::Created { edit, index: 0 };
    /// let conic = SketchEdit::AddShape {
    ///     shape: Shape::Conic {
    ///         start: created(0),
    ///         end: created(1),
    ///         apex: created(2),
    ///         shoulder: Vec3::new(2.0, 2.0, 0.0),
    ///     },
    ///     construction: false,
    /// };
    /// let sketch = Sketch::new(Name::numbered(None, Token::Sketch, 1), Frame::WORLD);
    /// let corners = [point(0.0, 0.0), point(4.0, 0.0), point(2.0, 8.0)];
    /// let (sketch, names) = sketch.edit(&[&corners[..], &[conic]].concat()).expect("a conic");
    /// // Its shoulder lies 2 of the 8 from the chord to the apex; its legs are lines.
    /// let (id, _) = sketch.entities().find(|(_, e)| e.name == names[3][0]).expect("the conic");
    /// assert!((sketch.fullness(id).expect("a conic") - 0.25).abs() < 1e-9);
    /// assert_eq!(sketch.entities().filter(|&(id, _)| sketch.fullness(id).is_none()).count(), 2);
    /// ```
    pub fn fullness(&self, id: EntityId) -> Option<f64> {
        match &self.entity(id).geometry {
            EntityGeometry::Conic(conic) => Some(conic.map(|&p| self.at(p)).fullness()),
            _ => None,
        }
    }

    /// The dimensions a selection of one or two objects allows, each with the value it measures now, so that adding
    /// it changes no geometry:
    ///
    /// - a line: the distance between its ends, aligned, horizontal and vertical;
    /// - a circle or an arc: its diameter and its radius; an arc also its opening angle;
    /// - a conic: its fullness;
    /// - two points (the centre stands for a circle or an arc): their distance, aligned, horizontal and vertical;
    /// - a point (or the centre of a circle or arc) and a line: its distance from the line;
    /// - two lines: their distance if they are parallel (see [`PARALLEL_SINE`]), else their angle and its supplement.
    ///
    /// A line whose ends lie on each other has no direction, and offers nothing together with another object.
    /// A horizontal or vertical distance of no extent, a distance between coinciding points and in space the distance
    /// of a point from a line it lies on are left out.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] for a name of no object of this sketch.
    ///
    /// # Cost
    /// O(1) per candidate.
    pub fn dimension_candidates(&self, picks: &[Name]) -> Result<Vec<DimensionCandidate>, SketchError> {
        let objects = picks.iter().map(|n| self.object(n)).collect::<Result<Vec<_>, _>>()?;
        let candidates = match objects[..] {
            [SketchObject::Entity(e)] => self.single_candidates(e),
            [a, b] => self.pair_candidates(a, b),
            _ => Vec::new(),
        };
        Ok(candidates
            .into_iter()
            .map(|c| {
                let measured = self.measure_value(&c);
                let named = Constraint::Value(c).map(|&p| self.point(p).name.clone(), |&e| self.entity(e).name.clone());
                DimensionCandidate {
                    constraint: named.with_value(measured.value).expect("a candidate is a dimension"),
                    measured,
                }
            })
            .collect())
    }

    /// The candidates of one entity, with placeholder values.
    fn single_candidates(&self, e: EntityId) -> Vec<ValueConstraint<SketchPointId, EntityId>> {
        use ValueConstraint as V;
        match &self.entity(e).geometry {
            EntityGeometry::Line(l) => self.distances(l.start, l.end),
            EntityGeometry::Circle(_) => vec![
                V::Diameter { circle: e, value: 0.0 },
                V::Radius { circle: e, value: 0.0 },
            ],
            EntityGeometry::Arc(_) => vec![
                V::Radius { circle: e, value: 0.0 },
                V::Diameter { circle: e, value: 0.0 },
                V::ArcAngle { arc: e, value: 0.0 },
            ],
            EntityGeometry::Conic(_) => vec![V::Rho { conic: e, value: 0.0 }],
            EntityGeometry::Point(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => Vec::new(),
        }
    }

    /// The candidates of two objects, with placeholder values.
    fn pair_candidates(&self, a: SketchObject, b: SketchObject) -> Vec<ValueConstraint<SketchPointId, EntityId>> {
        use ValueConstraint as V;
        let line = |o: SketchObject| match o {
            SketchObject::Entity(e) if matches!(self.entity(e).geometry, EntityGeometry::Line(_)) => Some(e),
            _ => None,
        };
        if let (Some(la), Some(lb)) = (line(a), line(b)) {
            // A line whose ends lie on each other has no direction: it holds neither an angle nor a distance.
            let (Some(da), Some(db)) = (self.direction(la).normalized(), self.direction(lb).normalized()) else {
                return Vec::new();
            };
            // Lines within the sine a user takes for parallel are offered their distance, not their angle.
            let parallel = match classify(da.cross(db).length(), PARALLEL_SINE) {
                Comparison::Within => true,
                Comparison::Less | Comparison::Greater => false,
            };
            return if parallel {
                vec![V::LineLineDistance {
                    line_a: la,
                    line_b: lb,
                    value: 0.0,
                }]
            } else {
                [false, true]
                    .map(|supplementary| V::Angle {
                        line_a: la,
                        line_b: lb,
                        value: 0.0,
                        supplementary,
                    })
                    .to_vec()
            };
        }
        match (self.point_of(a), self.point_of(b), line(a), line(b)) {
            // A line without a direction has no distance either.
            (Some(_), _, _, Some(line)) | (_, Some(_), Some(line), _)
                if self.direction(line).normalized().is_none() =>
            {
                Vec::new()
            }
            (Some(point), _, _, Some(line)) | (_, Some(point), Some(line), _) => {
                let distance = V::PointLineDistance {
                    point,
                    line,
                    value: 0.0,
                };
                // In space a distance has no side, so at 0 no direction in which it would change.
                let is_held = match classify(self.measure_value(&distance).value, LINEAR_RESOLUTION) {
                    Comparison::Less | Comparison::Within => self.space() == SketchSpace::Planar,
                    Comparison::Greater => true,
                };
                is_held.then_some(distance).into_iter().collect()
            }
            (Some(p), Some(q), _, _) => self.distances(p, q),
            _ => Vec::new(),
        }
    }

    /// The aligned distance between two points and their distances in x, y and z, those of no extent left out (in a
    /// planar sketch the one in z always).
    fn distances(&self, a: SketchPointId, b: SketchPointId) -> Vec<ValueConstraint<SketchPointId, EntityId>> {
        use ValueConstraint as V;
        let (p, q) = (self.at(a), self.at(b));
        let d = q - p;
        // An extent within the linear resolution is none.
        let extends = |extent: f64| match classify(extent, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Greater => true,
            Comparison::Within => false,
        };
        let mut candidates = Vec::new();
        if !p.coincides(q, LINEAR_RESOLUTION) {
            candidates.push(V::PointPointDistance { a, b, value: 0.0 });
        }
        if extends(d.x) {
            candidates.push(V::HorizontalDistance { a, b, value: 0.0 });
        }
        if extends(d.y) {
            candidates.push(V::VerticalDistance { a, b, value: 0.0 });
        }
        if extends(d.z) {
            candidates.push(V::DepthDistance { a, b, value: 0.0 });
        }
        candidates
    }

    /// The point an object stands for in a distance: a point, the point of a point entity, the centre of a circle, an
    /// ellipse or an arc of either; none for a line, a conic, a spline, a constraint or a derivation.
    fn point_of(&self, o: SketchObject) -> Option<SketchPointId> {
        match o {
            SketchObject::Point(p) => Some(p),
            SketchObject::Entity(e) => match &self.entity(e).geometry {
                EntityGeometry::Point(p) => Some(p.point),
                EntityGeometry::Circle(c) => Some(c.center),
                EntityGeometry::Arc(a) => Some(a.center),
                EntityGeometry::Ellipse(e) => Some(e.center),
                EntityGeometry::EllipticalArc(e) => Some(e.center),
                EntityGeometry::Line(_)
                | EntityGeometry::Conic(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::ControlPointSpline(_)
                | EntityGeometry::Text(_)
                | EntityGeometry::FixedCurve(_)
                | EntityGeometry::FixedPlane(_) => None,
            },
            SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => None,
        }
    }

    /// What a dimension measures now and where it lies. A length is measured as the solver holds it ([`Lengths`]), in
    /// the metric of the sketch; the geometry lies in the flat.
    ///
    /// # Preconditions
    /// The points and entities of the dimension exist and have the kinds it needs.
    pub(crate) fn measure_value(&self, v: &ValueConstraint<SketchPointId, EntityId>) -> MeasuredDimension {
        use ValueConstraint as V;
        let metric = self.metric();
        let lengths = Lengths::new(metric.as_deref());
        let point = |p: SketchPointId| Spatial::constant(self.at(p));
        let linear = |value: f64, a: Vec3, b: Vec3, axis: Option<Vec3>| MeasuredDimension {
            value,
            geometry: DimensionGeometry::Linear { a, b, axis },
        };
        // The distance of b from a along an axis, without its side.
        let along = |a: SketchPointId, b: SketchPointId, axis: Axis| {
            let value = lengths.along_axis(&point(a), &point(b), axis).value.abs();
            linear(value, self.at(a), self.at(b), Some(axis.unit()))
        };
        // The distance of a point from a line, without its side, drawn to its foot.
        let from_line = |p: SketchPointId, line: EntityId| {
            let (s, _) = self.line_ends(line);
            let direction = self.direction(line);
            let value = match self.space() {
                SketchSpace::Planar => {
                    let across = lengths.across_line(&point(p), &point(s), &Spatial::constant(direction));
                    across.value.abs()
                }
                SketchSpace::Spatial => distance_from_line(self.at(p) - self.at(s), direction).0,
            };
            linear(value, self.at(p), self.foot(self.at(p), line), None)
        };
        let planar = self.space() == SketchSpace::Planar;
        match *v {
            V::PointPointDistance { a, b, .. } => {
                let value = lengths.segment(&point(a), &point(b)).value;
                linear(value, self.at(a), self.at(b), None)
            }
            // From the start of the curve to the point, with the fraction of the range at the point's foot; the value
            // held where the curve is degenerate.
            V::CurveFraction { point, curve, value } => {
                let p = self.at(point);
                match self.entity_curve(curve).ok().flatten() {
                    Some(c) => {
                        let (t, _) = c.curve.project(p, c.t0, c.t1);
                        MeasuredDimension {
                            value: (t - c.t0) / (c.t1 - c.t0),
                            geometry: DimensionGeometry::Linear {
                                a: c.curve.eval(c.t0),
                                b: p,
                                axis: None,
                            },
                        }
                    }
                    None => MeasuredDimension {
                        value,
                        geometry: DimensionGeometry::Linear { a: p, b: p, axis: None },
                    },
                }
            }
            // Along the measured distance, with the ratio as its value.
            V::DistanceRatio { a, b, c, d, parts, .. } => {
                let part = lengths.segment(&point(c), &point(d)).value / f64::from(parts);
                let value = lengths.segment(&point(a), &point(b)).value * guarded_inverse(part);
                linear(value, self.at(a), self.at(b), None)
            }
            V::HorizontalDistance { a, b, .. } => along(a, b, Axis::X),
            V::VerticalDistance { a, b, .. } => along(a, b, Axis::Y),
            V::DepthDistance { a, b, .. } => along(a, b, Axis::Z),
            V::PointLineDistance { point, line, .. } => from_line(point, line),
            V::LineLineDistance { line_a, line_b, .. } => from_line(self.line_ends(line_b).0, line_a),
            V::Angle {
                line_a,
                line_b,
                supplementary,
                ..
            } => {
                let da = self.direction(line_a);
                let db = self.direction(line_b) * if supplementary { -1.0 } else { 1.0 };
                // A dimension on a line a solve left without a length is drawn along the other line.
                let from = da.normalized().or(db.normalized()).unwrap_or(Vec3::X);
                let vertex = self.vertex(line_a, line_b);
                let (value, sweep, normal) = if planar {
                    let (sweep, _, _) = angle_between(da.xy(), db.xy());
                    (sweep.abs(), sweep, Vec3::Z)
                } else {
                    let (angle, _, _) = angle_in_space(da, db);
                    // Lines along one direction span no plane: any one through the first holds the angle of 0 or π.
                    let normal = da.cross(db).normalized().unwrap_or_else(|| from.any_perpendicular());
                    (angle, angle, normal)
                };
                MeasuredDimension {
                    value,
                    geometry: DimensionGeometry::Angular {
                        vertex,
                        from,
                        sweep,
                        normal,
                    },
                }
            }
            V::Radius { circle, .. } | V::Diameter { circle, .. } => {
                let diameter = matches!(v, V::Diameter { .. });
                let (center, radius, normal) = self.round(circle);
                let measured = self.held_radius(&lengths, circle);
                MeasuredDimension {
                    value: if diameter { 2.0 * measured } else { measured },
                    geometry: DimensionGeometry::Radial {
                        center,
                        radius,
                        diameter,
                        normal,
                    },
                }
            }
            // Along the way from the middle of the chord to the apex, as far as the shoulder.
            V::Rho { conic, .. } => {
                let placed = self.entity(conic).geometry.conic().map(|&p| self.at(p));
                linear(placed.fullness(), placed.middle(), placed.shoulder, None)
            }
            V::ArcAngle { arc, .. } => {
                let a = self.entity(arc).geometry.arc();
                let (c, s, m, e) = (self.at(a.center), self.at(a.start), self.at(a.mid), self.at(a.end));
                let from = (s - c).normalized().unwrap_or(Vec3::X);
                let (open, sweep, normal) = if planar {
                    let sign = if arc_counterclockwise(s.xy(), m.xy(), e.xy()) {
                        1.0
                    } else {
                        -1.0
                    };
                    let (beta, _, _) = angle_between((s - c).xy(), (e - c).xy());
                    let open = opening(sign * beta);
                    (open, sign * open, Vec3::Z)
                } else {
                    // The arc turns about its normal by its opening, from start through mid to end.
                    // Where a solve left its points on one line, about any normal.
                    let normal = arc_normal(s, m, e).unwrap_or_else(|| from.any_perpendicular());
                    let (beta, _, _, _) = angle_about(s - c, e - c, normal);
                    let open = opening(beta);
                    (open, open, normal)
                };
                MeasuredDimension {
                    value: open,
                    geometry: DimensionGeometry::Angular {
                        vertex: c,
                        from,
                        sweep,
                        normal,
                    },
                }
            }
        }
    }

    /// The position of a point.
    fn at(&self, p: SketchPointId) -> Vec3 {
        self.point(p).position
    }

    /// The start and end of a line.
    fn line_ends(&self, e: EntityId) -> (SketchPointId, SketchPointId) {
        let l = self.entity(e).geometry.line();
        (l.start, l.end)
    }

    /// The direction of a line, from its start to its end.
    fn direction(&self, e: EntityId) -> Vec3 {
        let (s, end) = self.line_ends(e);
        self.at(end) - self.at(s)
    }

    /// The foot of a point on the straight line through a line.
    fn foot(&self, p: Vec3, line: EntityId) -> Vec3 {
        crate::quantity::foot_point(p, self.at(self.line_ends(line).0), self.direction(line))
    }

    /// Where the straight lines through two lines meet; in space, where they pass each other, the middle between their
    /// nearest points. For lines without a direction or parallel within the linear resolution over their extent, the
    /// start of the first.
    fn vertex(&self, a: EntityId, b: EntityId) -> Vec3 {
        let (pa, da) = (self.at(self.line_ends(a).0), self.direction(a));
        let (pb, db) = (self.at(self.line_ends(b).0), self.direction(b));
        let (Some(ua), Some(ub)) = (da.normalized(), db.normalized()) else {
            return pa;
        };
        let extent = Box3::from_points([pa, pa + da, pb, pb + db]).diagonal();
        if ua.is_parallel_within(ub, extent, LINEAR_RESOLUTION) {
            return pa;
        }
        let (s, t) = Vec3::nearest_on_lines(pa, da, pb, db);
        (pa + da * s + pb + db * t) * 0.5
    }

    /// The radius of a circle or an arc as a dimension holds it, in the metric of `lengths`
    /// ([`Lengths::circle_radius`], [`Lengths::arc_radius`]), an arc with the sense from its start through its middle
    /// to its end, as the solver takes it.
    fn held_radius(&self, lengths: &Lengths<'_>, e: EntityId) -> f64 {
        let point = |p: SketchPointId| Spatial::constant(self.at(p));
        match self.entity(e).geometry.round() {
            RoundEntity::Circle(c) => {
                lengths
                    .circle_radius(&point(c.center), &Scalar::constant(c.radius))
                    .value
            }
            RoundEntity::Arc(a) => {
                let counterclockwise =
                    arc_counterclockwise(self.at(a.start).xy(), self.at(a.mid).xy(), self.at(a.end).xy());
                let sense = if counterclockwise { 1.0 } else { -1.0 };
                lengths
                    .arc_radius(&point(a.center), &point(a.start), &point(a.end), sense)
                    .value
            }
        }
    }

    /// The centre, the radius and the unit normal of the plane of a circle or an arc: +z of the sketch in a planar
    /// sketch, the normal of an arc in space.
    fn round(&self, e: EntityId) -> (Vec3, f64, Vec3) {
        match self.entity(e).geometry.round() {
            RoundEntity::Circle(c) => (self.at(c.center), c.radius, Vec3::Z),
            RoundEntity::Arc(a) => {
                let center = self.at(a.center);
                let normal = match self.space() {
                    SketchSpace::Planar => Vec3::Z,
                    SketchSpace::Spatial => arc_normal(self.at(a.start), self.at(a.mid), self.at(a.end))
                        .expect("an arc of a solved sketch has three points off one line"),
                };
                (center, (self.at(a.start) - center).length(), normal)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::edit::SketchEdit;
    use crate::test_support::{SOLVED, build, circle_edits, created, line_edits, named, position};
    use pm_numerics::Vec3;

    /// The kinds and values of the candidates of a selection.
    fn offered(s: &Sketch, picks: &[Name]) -> Vec<(&'static str, f64)> {
        s.dimension_candidates(picks)
            .expect("known names")
            .iter()
            .map(|c| {
                let kind = match &c.constraint {
                    Constraint::Value(ValueConstraint::PointPointDistance { .. }) => "aligned",
                    Constraint::Value(ValueConstraint::HorizontalDistance { .. }) => "horizontal",
                    Constraint::Value(ValueConstraint::VerticalDistance { .. }) => "vertical",
                    Constraint::Value(ValueConstraint::DepthDistance { .. }) => "depth",
                    Constraint::Value(ValueConstraint::PointLineDistance { .. }) => "pointLine",
                    Constraint::Value(ValueConstraint::DistanceRatio { .. }) => "ratio",
                    Constraint::Value(ValueConstraint::CurveFraction { .. }) => "fraction",
                    Constraint::Value(ValueConstraint::LineLineDistance { .. }) => "lineLine",
                    Constraint::Value(ValueConstraint::Angle {
                        supplementary: false, ..
                    }) => "angle",
                    Constraint::Value(ValueConstraint::Angle {
                        supplementary: true, ..
                    }) => "supplement",
                    Constraint::Value(ValueConstraint::Radius { .. }) => "radius",
                    Constraint::Value(ValueConstraint::Diameter { .. }) => "diameter",
                    Constraint::Value(ValueConstraint::ArcAngle { .. }) => "arcAngle",
                    Constraint::Value(ValueConstraint::Rho { .. }) => "rho",
                    Constraint::Geometric(_) => "geometric",
                };
                (kind, c.measured.value)
            })
            .collect()
    }

    fn close(a: &[(&str, f64)], b: &[(&str, f64)]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.0 == y.0 && (x.1 - y.1).abs() < 1e-9)
    }

    #[test]
    fn a_line_offers_its_length_aligned_horizontal_and_vertical_and_leaves_out_what_has_no_extent() {
        let mut edits = line_edits(0, 0.0, 0.0, 3.0, 4.0);
        edits.extend(line_edits(3, 0.0, 5.0, 2.0, 5.0));
        let (s, c) = build(&edits);
        let slanted = offered(&s, &[c[2][0].clone()]);
        assert!(
            close(&slanted, &[("aligned", 5.0), ("horizontal", 3.0), ("vertical", 4.0)]),
            "{slanted:?}"
        );
        let level = offered(&s, &[c[5][0].clone()]);
        assert!(close(&level, &[("aligned", 2.0), ("horizontal", 2.0)]), "{level:?}");
    }

    #[test]
    fn a_circle_offers_its_diameter_first_an_arc_its_radius_and_its_opening() {
        let (s, c) = build(&circle_edits(0, 1.0, 1.0, 2.0));
        assert!(close(
            &offered(&s, &[c[1][0].clone()]),
            &[("diameter", 4.0), ("radius", 2.0)]
        ));
        let geometry = s.dimension_candidates(&[c[1][0].clone()]).expect("known")[0]
            .measured
            .geometry;
        assert_eq!(geometry.anchor(), Vec3::new(1.0, 1.0, 0.0));
    }

    #[test]
    fn a_point_and_a_line_offer_the_distance_to_its_foot() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
        edits.push(SketchEdit::AddPoint {
            position: Vec3::new(4.0, 3.0, 0.0),
        });
        let (s, c) = build(&edits);
        let candidates = s
            .dimension_candidates(&[c[3][0].clone(), c[2][0].clone()])
            .expect("known");
        assert_eq!(candidates.len(), 1);
        let DimensionGeometry::Linear { a, b, axis: None } = candidates[0].measured.geometry else {
            panic!(
                "a linear dimension without an axis: {:?}",
                candidates[0].measured.geometry
            )
        };
        // To the foot, within the rounding of its guarded division.
        assert_eq!(a, Vec3::new(4.0, 3.0, 0.0));
        assert!(b.coincides(Vec3::new(4.0, 0.0, 0.0), 1e-12), "{b:?}");
        assert!((candidates[0].measured.value - 3.0).abs() < 1e-12);
    }

    #[test]
    fn two_lines_offer_their_angle_and_its_supplement_and_parallel_ones_their_distance() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
        edits.extend(line_edits(3, 0.0, 0.0, 5.0, 5.0));
        edits.extend(line_edits(6, 0.0, 2.0, 10.0, 2.0));
        let (s, c) = build(&edits);
        let angles = offered(&s, &[c[2][0].clone(), c[5][0].clone()]);
        assert!(
            close(&angles, &[("angle", PI / 4.0), ("supplement", 3.0 * PI / 4.0)]),
            "{angles:?}"
        );
        let candidates = s
            .dimension_candidates(&[c[2][0].clone(), c[5][0].clone()])
            .expect("known");
        let DimensionGeometry::Angular {
            vertex,
            from,
            sweep,
            normal,
        } = candidates[1].measured.geometry
        else {
            panic!("an angle");
        };
        assert_eq!((vertex, from, normal), (Vec3::ZERO, Vec3::X, Vec3::Z));
        // To the reverse of the second line: clockwise by 135°.
        assert!((sweep + 3.0 * PI / 4.0).abs() < 1e-12, "{sweep}");
        assert!(close(
            &offered(&s, &[c[2][0].clone(), c[8][0].clone()]),
            &[("lineLine", 2.0)]
        ));
    }

    #[test]
    fn a_line_without_a_length_offers_nothing_with_another_and_an_angle_on_it_is_still_measured() {
        let mut edits = line_edits(0, 0.0, 0.0, 0.0, 0.0);
        edits.extend(line_edits(3, 0.0, 0.0, 5.0, 5.0));
        let (planar, c) = build(&edits);
        let mut spatial = Sketch::in_space(planar.name().clone(), *planar.frame(), SketchSpace::Spatial);
        spatial = spatial.edit(&edits).expect("two lines").0;
        for s in [planar, spatial] {
            let lines = [&c[2][0], &c[5][0]].map(|n| s.entity_id(n).expect("a line"));
            for [a, b] in [lines, [lines[1], lines[0]]] {
                let picks = [a, b].map(|e| s.entity(e).name.clone());
                assert_eq!(offered(&s, &picks), []);
                assert_eq!(offered(&s, &[c[2][0].clone(), c[4][0].clone()]), []);
                let measured = s.measure_value(&ValueConstraint::Angle {
                    line_a: a,
                    line_b: b,
                    value: 0.0,
                    supplementary: false,
                });
                let DimensionGeometry::Angular { from, normal, .. } = measured.geometry else {
                    panic!("an angle");
                };
                assert!((from.length() - 1.0).abs() < 1e-12 && (normal.length() - 1.0).abs() < 1e-12);
                assert!(measured.value.is_finite());
            }
        }
    }

    #[test]
    fn every_candidate_added_with_its_value_keeps_the_geometry_and_measures_its_value() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 1.0);
        edits.extend(line_edits(3, 1.0, 0.0, 4.0, 6.0));
        edits.extend(circle_edits(6, 20.0, 0.0, 3.0));
        let (s, c) = build(&edits);
        let selections = [
            vec![c[2][0].clone()],
            vec![c[7][0].clone()],
            vec![c[2][0].clone(), c[5][0].clone()],
            vec![c[0][0].clone(), c[5][0].clone()],
            vec![c[7][0].clone(), c[3][0].clone()],
        ];
        for picks in selections {
            for candidate in s.dimension_candidates(&picks).expect("known") {
                let constraint = candidate.constraint.map(named, named);
                let (added, _) = s
                    .edit(&[SketchEdit::AddConstraint { constraint }])
                    .expect("a measured dimension is consistent");
                for name in [&c[0][0], &c[1][0], &c[3][0], &c[4][0], &c[6][0]] {
                    assert!(
                        position(&added, name).coincides(position(&s, name), SOLVED),
                        "{:?}",
                        candidate
                    );
                }
                let (id, _) = added.constraints().last().expect("added");
                let measured = added.measure(id).expect("a dimension");
                assert!((measured.value - candidate.measured.value).abs() < SOLVED);
            }
        }
    }

    #[test]
    fn a_new_supplementary_angle_turns_the_lines_to_it() {
        let mut edits = line_edits(0, 0.0, 0.0, 10.0, 0.0);
        edits.extend(line_edits(3, 0.0, 0.0, 5.0, 5.0));
        edits.push(SketchEdit::AddConstraint {
            constraint: Constraint::Value(ValueConstraint::Angle {
                line_a: created(2, 0),
                line_b: created(5, 0),
                value: PI * 2.0 / 3.0,
                supplementary: true,
            }),
        });
        let (s, c) = build(&edits);
        let (id, _) = s.constraints().last().expect("the angle");
        assert!((s.measure(id).expect("a dimension").value - PI * 2.0 / 3.0).abs() < SOLVED);
        // The supplement of 120° to the reverse direction is 60° between the directions.
        let d = position(&s, &c[4][0]) - position(&s, &c[3][0]);
        let e = position(&s, &c[1][0]) - position(&s, &c[0][0]);
        let between = e.angle(d);
        assert!((between - PI / 3.0).abs() < 1e-6, "{between}");
    }
}
