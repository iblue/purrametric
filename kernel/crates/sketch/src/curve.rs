//! The entities as curves of the geometry, for regions, profiles, trimming and drawing.
//!
//! | Entity | Curve | Range and direction |
//! |---|---|---|
//! | line | `Line` from `start` along (end − start) / \|end − start\| | [0, \|end − start\|] |
//! | circle | `Circle` around `center`, frame with z and x those of the sketch | [0, 2π], counterclockwise: the inside lies to the left |
//! | arc | `Circle` around `center` with radius \|start − center\|, x towards start, z the normal (mid − start) × (end − start) over its length (in a planar sketch ±z of the sketch: +z if start → mid → end turns counterclockwise) | [0, φ], φ the angle from start to end about that z, in (0, 2π) |
//! | ellipse | `Ellipse` around `center`, x along the longer of the semi-axes to `major` and `minor`, z that of the sketch | [0, 2π], counterclockwise |
//! | arc of an ellipse | `Ellipse` as for the ellipse, z as for an arc | [t(start), t(end)] with t the parameter of a point, the end within a period after the start |
//! | conic | `Nurbs`: the rational quadratic of `start`, `apex` and `end` with the weights 1, ρ / (1 − ρ), 1 ([`NurbsCurve::conic`]), ρ its fullness ([`ConicEntity::fullness`]) | [0, 1], from start to end, the shoulder at 0.5 |
//! | spline | `Nurbs`: the cubic B-spline through the fit points at their centripetal nodes ([`NurbsCurve::interpolating`]), its ends as given, or periodic | [0, 1], from the first fit point to the last (of a closed one back to the first) |
//! | spline by control points | `Nurbs`: the B-spline of its degree over the control points and its knots ([`ControlPointSplineEntity::knot_vector`]), clamped or periodic | [0, 1], from the first control point to the last (of a closed one around) |
//! | text | no single curve: one curve per stroke, a `Line` or a quadratic Bézier `Nurbs` (see the texts) | a line over its length, a quadratic piece over [0, 1], in the direction of the outline |
//! | fixed curve | the curve of its source as it is | the range of its source, from its start to its end |
//!
//! A circle of a sketch always runs counterclockwise, however it was drawn, so the side of a region at a circle is
//! unique. A spline runs in the order of its fit points.

use std::cmp::Ordering;
use std::f64::consts::TAU;

use std::sync::Arc;

use pm_geometry::{
    Circle, ConicArc, Curve, CurveEval, Ellipse, Frame, Line, NurbsCurve, centripetal_nodes, representative_from,
    representative_up_to,
};
use pm_naming::{Name, NameBody, Token};
use pm_numerics::{
    CONSTRAINT_RESOLUTION, Comparison, LINEAR_RESOLUTION, Range, Vec2, Vec3, atan2, classify, compare_exact,
    larger_exact, same_parameter,
};

use crate::area_sense;
use crate::entity::{ConicEntity, ControlPointSplineEntity, EntityGeometry, InterpolatingSplineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchObject, SketchPointId};
use crate::sketch::Sketch;
use crate::text::{placed_strokes, placed_strokes_of, stroke_index, stroke_name};

/// An entity as a curve of the geometry, in the coordinates of the sketch (z = 0), running in the direction of the
/// entity; the side of a region refers to this direction.
///
/// Invariant: t0 < t1; for a closed entity t1 − t0 is the period, and `start` and `end` are empty; otherwise
/// `start` is the point of the entity at t0 and `end` the one at t1, within the constraint resolution. Established by
/// [`Sketch::entity_curve`]. A curve placed without points of a sketch (see the snap points) and a stroke of a text,
/// which ends at no point of the sketch, have no `start` and `end`.
#[derive(Clone, Debug, PartialEq)]
pub struct EntityCurve {
    /// The curve.
    pub curve: Curve,
    /// Start of the range.
    pub t0: f64,
    /// End of the range.
    pub t1: f64,
    /// A circle: no end points.
    pub closed: bool,
    /// The point of the entity at t0; empty if closed.
    pub start: Option<SketchPointId>,
    /// The point of the entity at t1; empty if closed.
    pub end: Option<SketchPointId>,
}

impl EntityCurve {
    /// The parameter of the curve at the fraction `at` of its range: t0 at 0, t1 at 1, affine between, e.g. where a
    /// point that names a place on an entity by its fraction lies (a connection of a loft). The fraction follows the
    /// entity as it moves or grows, where a parameter would not.
    ///
    /// # Cost
    /// O(1).
    pub fn parameter_at(&self, at: f64) -> f64 {
        Range::new(self.t0, self.t1).at_fraction(at)
    }

    /// The fraction of the range of the curve at the parameter `t`, the inverse of [`EntityCurve::parameter_at`]. On a
    /// closed curve a parameter whole periods beyond the range gives a fraction as many whole units beyond [0, 1], at
    /// the same point: the fractions stay monotone along a piece of the curve that runs past the end of its range.
    ///
    /// # Cost
    /// O(1).
    pub fn fraction_at(&self, t: f64) -> f64 {
        Range::new(self.t0, self.t1).fraction_of(t)
    }

    /// The parameter of the point nearest to `point` on the straight line or the circle the curve is a part of, within
    /// its range or beyond it, of a circle in (−π, π]; none for a curve of another kind. Of the centre of a circle, from
    /// which all of it is equally far, 0.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn foot_on_carrier(&self, point: Vec3) -> Option<f64> {
        match &self.curve {
            Curve::Line(line) => Some((point - line.origin()).dot(line.direction())),
            Curve::Circle(circle) => Some(circle.frame().local(point).azimuth()),
            Curve::Ellipse(_) | Curve::Nurbs(_) | Curve::Surface(_) => None,
        }
    }

    /// Whether `point` lies on the straight line or the circle the curve is a part of, within its range or beyond it,
    /// up to the linear resolution; false for a curve of another kind.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn carries(&self, point: Vec3) -> bool {
        let foot = self.foot_on_carrier(point).map(|t| self.curve.eval(t));
        foot.is_some_and(|foot| point.coincides(foot, LINEAR_RESOLUTION))
    }

    /// The point of the curve in the middle of its range by parameter, in the coordinates of the sketch: a point that
    /// lies on the entity away from its ends (on a closed entity opposite the start of its range), e.g. where a label
    /// of the entity can stand. By parameter, not by length: on a line and an arc the same, on a spline or an arc of
    /// an ellipse somewhat off the middle by length.
    ///
    /// # Cost
    /// One evaluation of the curve.
    pub fn middle(&self) -> Vec3 {
        self.curve.eval((self.t0 + self.t1) / 2.0)
    }
}

/// A curve of an entity with its name: the name of the entity, or of the stroke of a text it is.
#[derive(Clone, Debug, PartialEq)]
pub struct NamedCurve {
    /// The name of the entity, or of the stroke.
    pub name: Name,
    /// The curve.
    pub curve: EntityCurve,
}

/// A curve of an entity placed at given positions, without the points it came from.
///
/// Invariant: as [`EntityCurve`]. Established by [`placed_curve`].
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct PlacedCurve {
    /// The curve.
    pub(crate) curve: Curve,
    /// Start of the range.
    pub(crate) t0: f64,
    /// End of the range.
    pub(crate) t1: f64,
    /// A circle: no end points.
    pub(crate) closed: bool,
}

/// An entity gives no valid curve at its positions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Degenerate;

/// The curve of an entity whose points lie at the given positions, by the table of the module. Empty for a point
/// entity and a text, which has no single curve but its strokes ([`crate::text`]).
///
/// # Errors
/// [`Degenerate`] for a line or a radius not above the linear resolution, an arc whose start, mid and end lie on a
/// straight line or whose length is not above the linear resolution, a conic without a triangle or whose shoulder does
/// not lie between the chord and the apex, a spline with consecutive fit points within the linear resolution of each
/// other or whose curve is not regular or all but turns back on itself.
///
/// # Cost
/// O(1), a few square roots and one arc tangent; for a spline of n fit points O(n) and the allocations of its
/// interpolation ([`NurbsCurve::interpolating`]).
pub(crate) fn placed_curve(geometry: &EntityGeometry<Vec3>) -> Result<Option<PlacedCurve>, Degenerate> {
    match geometry {
        EntityGeometry::Point(_) | EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_) => Ok(None),
        EntityGeometry::FixedCurve(f) => Ok(Some(PlacedCurve {
            curve: (*f.curve).clone(),
            t0: f.t0,
            t1: f.t1,
            closed: f.ends.is_none(),
        })),
        EntityGeometry::Conic(c) => conic_curve(c).map(Some),
        EntityGeometry::InterpolatingSpline(s) => spline_curve(s).map(Some),
        EntityGeometry::ControlPointSpline(s) => control_point_curve(s).map(Some),
        EntityGeometry::Line(l) => {
            if l.start.coincides(l.end, LINEAR_RESOLUTION) {
                return Err(Degenerate);
            }
            let length = l.start.dist(l.end);
            let direction = (l.end - l.start) * (1.0 / length);
            Ok(Some(PlacedCurve {
                curve: Curve::Line(Line::new(l.start, direction)),
                t0: 0.0,
                t1: length,
                closed: false,
            }))
        }
        EntityGeometry::Circle(c) => {
            if !beyond_resolution(c.radius) {
                return Err(Degenerate);
            }
            let frame = Frame::new(c.center, Vec3::Z, Vec3::X).expect("x is not parallel to z");
            Ok(Some(PlacedCurve {
                curve: Curve::Circle(Circle::new(frame, c.radius)),
                t0: 0.0,
                t1: TAU,
                closed: true,
            }))
        }
        EntityGeometry::Ellipse(e) => {
            let ellipse = ellipse_curve(e.center, e.major, e.minor, Vec3::Z)?;
            Ok(Some(PlacedCurve {
                curve: Curve::Ellipse(ellipse),
                t0: 0.0,
                t1: TAU,
                closed: true,
            }))
        }
        EntityGeometry::EllipticalArc(e) => {
            let z = match arc_sense(e.start.xy(), e.mid.xy(), e.end.xy()) {
                Comparison::Greater => Vec3::Z,
                Comparison::Less => -Vec3::Z,
                Comparison::Within => return Err(Degenerate),
            };
            let ellipse = ellipse_curve(e.center, e.major, e.minor, z)?;
            let parameter = |p: Vec3| {
                let local = ellipse.frame().local(p);
                atan2(local.y / ellipse.minor(), local.x / ellipse.major())
            };
            let t0 = parameter(e.start);
            let t1 = representative_from(parameter(e.end), t0, TAU);
            // An end within the parameter resolution of the start lies a full period after it.
            let t1 = if same_parameter(t1, t0) { t0 + TAU } else { t1 };
            // The minor semi-axis times the angle bounds the length of the arc from below.
            if !beyond_resolution(ellipse.minor() * (t1 - t0)) {
                return Err(Degenerate);
            }
            Ok(Some(PlacedCurve {
                curve: Curve::Ellipse(ellipse),
                t0,
                t1,
                closed: false,
            }))
        }
        EntityGeometry::Arc(a) => {
            let (c, s, m, en) = (a.center, a.start, a.mid, a.end);
            let radius = s.dist(c);
            if !beyond_resolution(radius) {
                return Err(Degenerate);
            }
            let Some(z) = arc_normal(s, m, en) else {
                return Err(Degenerate);
            };
            let frame = Frame::new(c, z, s - c).expect("the start of an arc lies off its centre");
            let phi = representative_up_to(frame.local(en).azimuth(), TAU, TAU);
            if !beyond_resolution(radius * phi) {
                return Err(Degenerate);
            }
            Ok(Some(PlacedCurve {
                curve: Curve::Circle(Circle::new(frame, radius)),
                t0: 0.0,
                t1: phi,
                closed: false,
            }))
        }
    }
}

/// The curve of a conic whose points lie at the given positions, by the table of the module.
///
/// # Errors
/// [`Degenerate`] where two corners of its triangle lie within the linear resolution of each other, the three on a
/// straight line ([`arc_normal`]), or the shoulder not between the chord and the apex
/// ([`ConicEntity::has_shoulder_between`]): there the curve is not told from its chord or from its legs. Also where it
/// turns by more than about a right angle within a thousandth of its parameter, so that it is not proven regular
/// ([`NurbsCurve::conic`]): with an apex beyond an end, a triangle close to flat or a fullness close to 0.
fn conic_curve(conic: &ConicEntity<Vec3>) -> Result<PlacedCurve, Degenerate> {
    let &ConicEntity { start, end, apex, .. } = conic;
    let meets = |a: Vec3, b: Vec3| a.coincides(b, LINEAR_RESOLUTION);
    if meets(start, end) || meets(start, apex) || meets(end, apex) || arc_normal(start, apex, end).is_none() {
        return Err(Degenerate);
    }
    if !conic.has_shoulder_between() {
        return Err(Degenerate);
    }
    let weight = ConicArc::weight_of(conic.fullness());
    let curve = NurbsCurve::conic(start, apex, end, weight).map_err(|_| Degenerate)?;
    Ok(PlacedCurve {
        curve: Curve::Nurbs(Arc::new(curve)),
        t0: 0.0,
        t1: 1.0,
        closed: false,
    })
}

impl ConicEntity<Vec3> {
    /// Whether the places of its points give the conic a curve, by the table of the module.
    ///
    /// # Cost
    /// That of the curve.
    pub(crate) fn has_curve(&self) -> bool {
        conic_curve(self).is_ok()
    }
}

/// The parameters at the fit points of a spline that lie at the given positions: its own nodes, or the centripetal ones;
/// of a closed spline one more, the end of its period.
///
/// # Errors
/// [`Degenerate`] for consecutive fit points (of a closed spline also the last and the first) within the linear
/// resolution of each other, which give no interval of the parameter.
pub(crate) fn spline_nodes(spline: &InterpolatingSplineEntity<Vec3>) -> Result<Vec<f64>, Degenerate> {
    let chain: Vec<Vec3> = spline.chain().copied().collect();
    if chain
        .windows(2)
        .any(|pair| pair[0].coincides(pair[1], LINEAR_RESOLUTION))
    {
        return Err(Degenerate);
    }
    Ok(spline.nodes.clone().unwrap_or_else(|| centripetal_nodes(&chain)))
}

/// The curve of a spline whose fit points lie at the given positions, by the table of the module.
///
/// # Errors
/// [`Degenerate`] for consecutive fit points (of a closed spline also the last and the first) within the linear
/// resolution of each other, which give no interval of the parameter, or a curve that is not regular or all but turns
/// back on itself ([`turns_nowhere_back`]).
fn spline_curve(spline: &InterpolatingSplineEntity<Vec3>) -> Result<PlacedCurve, Degenerate> {
    let nodes = spline_nodes(spline)?;
    let curve = NurbsCurve::interpolating(&nodes, &spline.points, spline.derivatives()).map_err(|_| Degenerate)?;
    turns_nowhere_back(&curve)?;
    Ok(PlacedCurve {
        curve: Curve::Nurbs(Arc::new(curve)),
        t0: 0.0,
        t1: 1.0,
        closed: spline.is_closed(),
    })
}

/// Checks that the curve of a spline has a direction everywhere for all places its points may have in a solved sketch,
/// which knows them within [`CONSTRAINT_RESOLUTION`]. A spline that a relation folds onto a line has two sides that lie
/// a rounding apart, another one after each solve: it would be a curve in one place and none in the next.
///
/// # Errors
/// [`Degenerate`] where it stands still within that ([`NurbsCurve::stands_still_within`]).
fn turns_nowhere_back(curve: &NurbsCurve) -> Result<(), Degenerate> {
    match curve.stands_still_within(CONSTRAINT_RESOLUTION) {
        true => Err(Degenerate),
        false => Ok(()),
    }
}

/// The curve of a spline by control points that lie at the given positions, by the table of the module.
///
/// # Errors
/// [`Degenerate`] for a curve that is not regular, e.g. at an end whose control point lies on the next one, or all but
/// turns back on itself ([`turns_nowhere_back`]), or knots that do not fit its degree and its points, which a spline of
/// a sketch does not have.
fn control_point_curve(spline: &ControlPointSplineEntity<Vec3>) -> Result<PlacedCurve, Degenerate> {
    let knots = spline.knot_vector().map_err(|_| Degenerate)?;
    let curve = NurbsCurve::new(Arc::new(knots), spline.points.clone(), Vec::new()).map_err(|_| Degenerate)?;
    turns_nowhere_back(&curve)?;
    Ok(PlacedCurve {
        curve: Curve::Nurbs(Arc::new(curve)),
        t0: 0.0,
        t1: 1.0,
        closed: spline.closed,
    })
}

/// The ellipse around `center` with the semi-axes to `major` and `minor` (taken as perpendicular), the longer one as
/// its x axis, `z` the side it is seen from.
///
/// # Errors
/// [`Degenerate`] for a semi-axis not longer than the linear resolution.
fn ellipse_curve(center: Vec3, major: Vec3, minor: Vec3, z: Vec3) -> Result<Ellipse, Degenerate> {
    let (a, b) = (major.dist(center), minor.dist(center));
    if !beyond_resolution(a) || !beyond_resolution(b) {
        return Err(Degenerate);
    }
    let (longer, length, shorter) = match compare_exact(
        a,
        b,
        "the longer of two semi-axes as the major one: at a tie the ellipse is a circle, the same either way",
    ) {
        Ordering::Greater | Ordering::Equal => (major, a, b),
        Ordering::Less => (minor, b, a),
    };
    let frame = Frame::new(center, z, longer - center).expect("a semi-axis lies in the plane of the sketch");
    Ok(Ellipse::new(frame, length, shorter))
}

/// True if the length `length` (a radius, a semi-axis, a bound of the length of an arc) lies beyond the linear
/// resolution; a curve that short lies within the resolution of a point and is degenerate.
///
/// # Cost
/// O(1).
pub(crate) fn beyond_resolution(length: f64) -> bool {
    match classify(length, LINEAR_RESOLUTION) {
        Comparison::Greater => true,
        Comparison::Less | Comparison::Within => false,
    }
}

/// The unit normal of the plane of an arc from `start` through `mid` to `end`, about which it runs counterclockwise:
/// (mid − start) × (end − start) over its length; empty if the three points lie on a straight line within the sketch
/// resolution, where the arc has no plane and no curve.
///
/// The length of the cross product is the area of the parallelogram on two sides of the triangle of the points; by the
/// rule for areas of the sketch ([`area_sense`]) over the longest side it is its height over that side, the smallest
/// height of the triangle, against the constraint resolution. A middle that close to the line through the ends (or ends
/// that close to each other) tells no plane. In the plane z = 0 the cross product is (0, 0, double area), so the
/// normal is ±z exactly and the rule is that of the sign of the area ([`arc_sense`]).
///
/// # Cost
/// O(1), four square roots.
pub(crate) fn arc_normal(start: Vec3, mid: Vec3, end: Vec3) -> Option<Vec3> {
    let longest = larger_exact(
        larger_exact(
            (mid - start).length(),
            (end - mid).length(),
            "the longer of two sides of a triangle: at a tie either is as long",
        ),
        (end - start).length(),
        "the longest side of a triangle as the lever of its smallest height: at a tie either is as long",
    );
    let n = (mid - start).cross(end - start);
    let area = n.length();
    match area_sense(area, longest) {
        // Each component divided, so that in the plane z = 0 the normal is ±z bit for bit.
        Comparison::Greater => Some(Vec3::new(n.x / area, n.y / area, n.z / area)),
        // A length is never below 0: within the constraint resolution the points tell no plane.
        Comparison::Less | Comparison::Within => None,
    }
}

/// The sense of an arc in the plane from `start` through `mid` to `end` as a curve: `Greater` if it runs
/// counterclockwise, `Less` if clockwise, `Within` if the three points lie on a straight line within the sketch
/// resolution, where the arc has no curve: the sign of the z of its normal ([`arc_normal`]).
///
/// # Cost
/// O(1), four square roots.
pub(crate) fn arc_sense(start: Vec2, mid: Vec2, end: Vec2) -> Comparison {
    match arc_normal(start.with_z(0.0), mid.with_z(0.0), end.with_z(0.0)) {
        None => Comparison::Within,
        Some(n) => match compare_exact(n.z, 0.0, "the normal of an arc in the plane z = 0 is ±z exactly") {
            Ordering::Greater => Comparison::Greater,
            Ordering::Less | Ordering::Equal => Comparison::Less,
        },
    }
}

impl Sketch {
    /// The entity as a curve of the geometry, by the table of the module. Empty for a point entity and a text, whose
    /// curves are its strokes ([`Sketch::entity_curves`]).
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] if the entity gives no valid curve at its solved position: a line or a radius not
    /// above the linear resolution, an arc whose start, mid and end lie on a straight line or whose length is not
    /// above the linear resolution, a conic or a spline without a curve there (see the table).
    ///
    /// # Cost
    /// O(1), a few square roots and one arc tangent.
    pub fn entity_curve(&self, entity: EntityId) -> Result<Option<EntityCurve>, SketchError> {
        let e = self.entity(entity);
        let placed = e.geometry.map(|&p| self.point(p).position);
        let Some(curve) = placed_curve(&placed).map_err(|Degenerate| SketchError::Degenerate(e.name.clone()))? else {
            return Ok(None);
        };
        let (start, end) = match e.geometry.ends() {
            Some((start, end)) if !curve.closed => (Some(start), Some(end)),
            _ => (None, None),
        };
        Ok(Some(EntityCurve {
            curve: curve.curve,
            t0: curve.t0,
            t1: curve.t1,
            closed: curve.closed,
            start,
            end,
        }))
    }

    /// Every curve of the entity with its name: the curve of the entity named after it, none of a point entity, and
    /// of a text its strokes in their order, each named after its stroke ([`crate::stroke_name`]).
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] if the entity or a stroke of it gives no valid curve at its solved position.
    ///
    /// # Cost
    /// As [`Sketch::entity_curve`]; for a text O(pieces of its outline) and a curve per stroke.
    pub fn entity_curves(&self, entity: EntityId) -> Result<Vec<NamedCurve>, SketchError> {
        let e = self.entity(entity);
        let EntityGeometry::Text(text) = &e.geometry else {
            return Ok(self
                .entity_curve(entity)?
                .map(|curve| NamedCurve {
                    name: e.name.clone(),
                    curve,
                })
                .into_iter()
                .collect());
        };
        let strokes = placed_strokes(
            self.point(text.origin).position,
            self.point(text.top).position,
            text.content.outline(),
        )
        .map_err(|Degenerate| SketchError::Degenerate(e.name.clone()))?;
        Ok(strokes
            .into_iter()
            .enumerate()
            .map(|(i, placed)| NamedCurve {
                name: stroke_name(&e.name, i),
                curve: EntityCurve {
                    curve: placed.curve,
                    t0: placed.t0,
                    t1: placed.t1,
                    closed: placed.closed,
                    start: None,
                    end: None,
                },
            })
            .collect())
    }

    /// The curve of an entity or of a stroke of a text, by its name, as [`Sketch::entity_curves`] gives it. Empty for a
    /// point entity, a text (whose curves are its strokes), and a name that is neither an object nor a stroke of this
    /// sketch.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] as for [`Sketch::entity_curves`].
    ///
    /// # Cost
    /// A lookup of the name; for a stroke O(pieces of the outline) to find its piece, and its curve.
    pub fn named_curve(&self, name: &Name) -> Result<Option<EntityCurve>, SketchError> {
        if let Ok(object) = self.object(name) {
            return match object {
                SketchObject::Entity(id) => self.entity_curve(id),
                SketchObject::Point(_)
                | SketchObject::Constraint(_)
                | SketchObject::Derivation(_)
                | SketchObject::Pattern(_) => Ok(None),
            };
        }
        let NameBody::Numbered {
            owner: Some(owner),
            kind: Token::Stroke,
            ..
        } = name.body()
        else {
            return Ok(None);
        };
        let Ok(SketchObject::Entity(id)) = self.object(owner) else {
            return Ok(None);
        };
        let e = self.entity(id);
        let (EntityGeometry::Text(text), Some(index)) = (&e.geometry, stroke_index(name, &e.name)) else {
            return Ok(None);
        };
        let Some(piece) = text.content.outline().pieces().nth(index) else {
            return Ok(None);
        };
        let placed = placed_strokes_of(
            self.point(text.origin).position,
            self.point(text.top).position,
            std::slice::from_ref(piece),
        )
        .map_err(|Degenerate| SketchError::Degenerate(e.name.clone()))?;
        Ok(placed.into_iter().next().map(|p| EntityCurve {
            curve: p.curve,
            t0: p.t0,
            t1: p.t1,
            closed: p.closed,
            start: None,
            end: None,
        }))
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_numerics::CONSTRAINT_RESOLUTION;

    use super::*;
    use crate::test_support::{arc, circle, empty, entity, line, point};

    #[test]
    fn a_line_runs_from_start_to_end_with_its_length() {
        let mut s = empty();
        let a = point(&mut s, 1.0, 1.0);
        let b = point(&mut s, 4.0, 5.0);
        let l = line(&mut s, a, b);
        let c = s.entity_curve(l).expect("valid").expect("a curve");
        assert_eq!((c.t0, c.t1, c.closed), (0.0, 5.0, false));
        assert!(c.curve.eval(5.0).dist(Vec3::new(4.0, 5.0, 0.0)) < 1e-12);
        assert_eq!((c.start, c.end), (Some(a), Some(b)));
    }

    #[test]
    fn the_foot_on_the_carrier_lies_beyond_the_ends_where_the_point_does() {
        let mut s = empty();
        let [a, b, center, start, mid, end, control] = [
            (1.0, 1.0),
            (4.0, 5.0),
            (0.0, 0.0),
            (5.0, 0.0),
            (4.0, 3.0),
            (1.4, 4.8),
            (3.0, 9.0),
        ]
        .map(|(x, y)| point(&mut s, x, y));
        let l = line(&mut s, a, b);
        let k = arc(&mut s, center, start, mid, end);
        let conic = entity(
            &mut s,
            EntityGeometry::Conic(ConicEntity {
                start,
                end,
                apex: mid,
                shoulder: control,
            }),
        );
        s.set_position(control, Vec3::new(3.6, 2.7, 0.0));
        let curve = |e| s.entity_curve(e).expect("valid").expect("a curve");
        let foot = |e, p: Vec3| {
            let curve = curve(e);
            curve.foot_on_carrier(p).map(|t| (t, curve.curve.eval(t)))
        };
        // 3 beyond the end of the line, 1 beside it.
        let beyond = Vec3::new(4.0, 5.0, 0.0) + Vec3::new(1.8, 2.4, 0.0);
        let (t, at) = foot(l, beyond + Vec3::new(0.8, -0.6, 0.0)).expect("a line");
        assert!((t - 8.0).abs() < 1e-12 && at.dist(beyond) < 1e-12, "{t} {at:?}");
        // On the far side of the circle, twice as far out.
        let (t, at) = foot(k, Vec3::new(-10.0, 0.0, 0.0)).expect("an arc");
        assert!((t - PI).abs() < 1e-12 && at.dist(-Vec3::X * 5.0) < 1e-12, "{t} {at:?}");
        let (_, at) = foot(k, Vec3::new(0.0, -5.0, 0.0)).expect("an arc");
        assert!(at.dist(-Vec3::Y * 5.0) < 1e-12, "{at:?}");
        assert_eq!(foot(k, Vec3::ZERO).map(|(t, _)| t), Some(0.0), "the centre");
        assert_eq!(foot(conic, Vec3::ZERO), None, "a conic");
    }

    #[test]
    fn a_fraction_of_the_range_is_the_parameter_there_and_back() {
        let mut s = empty();
        let a = point(&mut s, 1.0, 1.0);
        let b = point(&mut s, 4.0, 5.0);
        let l = line(&mut s, a, b);
        let c = s.entity_curve(l).expect("valid").expect("a curve");
        assert_eq!(c.parameter_at(0.0), c.t0);
        assert_eq!(c.parameter_at(1.0), c.t1);
        assert!(c.curve.eval(c.parameter_at(0.4)).dist(Vec3::new(2.2, 2.6, 0.0)) < 1e-12);
        assert!((c.fraction_at(c.parameter_at(0.4)) - 0.4).abs() < 1e-15);
        assert!(
            (c.fraction_at(6.0) - 1.2).abs() < 1e-15,
            "beyond the end of an open entity, beyond 1"
        );
    }

    #[test]
    fn a_fraction_of_a_circle_wound_beyond_its_range_lies_beyond_by_whole_units() {
        let mut s = empty();
        let m = point(&mut s, 0.0, 0.0);
        let k = circle(&mut s, m, 2.0);
        let c = s.entity_curve(k).expect("valid").expect("a curve");
        let quarter = c.parameter_at(0.25);
        assert!(c.curve.eval(quarter).dist(Vec3::new(0.0, 2.0, 0.0)) < 1e-12);
        assert!((c.fraction_at(quarter + TAU) - 1.25).abs() < 1e-15);
        assert!(c.curve.eval(c.parameter_at(1.25)).dist(Vec3::new(0.0, 2.0, 0.0)) < 1e-12);
        assert_eq!(c.fraction_at(c.t1), 1.0, "the end of the range");
    }

    #[test]
    fn the_middle_of_a_line_lies_halfway_between_its_ends_and_that_of_an_arc_halfway_along_it() {
        let mut s = empty();
        let a = point(&mut s, 1.0, 1.0);
        let b = point(&mut s, 4.0, 5.0);
        let l = line(&mut s, a, b);
        let c = s.entity_curve(l).expect("valid").expect("a curve");
        assert!(c.middle().dist(Vec3::new(2.5, 3.0, 0.0)) < 1e-12);
        assert!(
            c.middle().dist(c.curve.eval(c.parameter_at(0.5))) < 1e-12,
            "the general case: the fraction 0.5"
        );
        let m = point(&mut s, 0.0, 0.0);
        let start = point(&mut s, 1.0, 0.0);
        let top = point(&mut s, 0.0, 1.0);
        let end = point(&mut s, -1.0, 0.0);
        let upper = arc(&mut s, m, start, top, end);
        let c = s.entity_curve(upper).expect("valid").expect("a curve");
        assert!(c.middle().dist(Vec3::new(0.0, 1.0, 0.0)) < 1e-12);
    }

    #[test]
    fn the_middle_of_a_circle_lies_opposite_the_start_of_its_range() {
        let mut s = empty();
        let m = point(&mut s, 0.0, 0.0);
        let k = circle(&mut s, m, 2.0);
        let c = s.entity_curve(k).expect("valid").expect("a curve");
        assert!(c.middle().dist(-c.curve.eval(c.t0)) < 1e-12);
    }

    #[test]
    fn a_circle_runs_counterclockwise() {
        let mut s = empty();
        let m = point(&mut s, 0.0, 0.0);
        let k = circle(&mut s, m, 2.0);
        let c = s.entity_curve(k).expect("valid").expect("a curve");
        assert!(c.closed && c.start.is_none());
        assert!(c.curve.eval(PI / 2.0).dist(Vec3::new(0.0, 2.0, 0.0)) < 1e-12);
    }

    #[test]
    fn an_arc_runs_from_start_over_mid_to_end_in_either_sense() {
        let mut s = empty();
        let c = point(&mut s, 0.0, 0.0);
        let a = point(&mut s, 1.0, 0.0);
        let top = point(&mut s, 0.0, 1.0);
        let bottom = point(&mut s, 0.0, -1.0);
        let b = point(&mut s, -1.0, 0.0);
        let upper = arc(&mut s, c, a, top, b);
        let curve = s.entity_curve(upper).expect("valid").expect("a curve");
        assert!((curve.t1 - PI).abs() < 1e-12);
        assert!(curve.curve.eval(PI / 2.0).dist(Vec3::new(0.0, 1.0, 0.0)) < 1e-12);
        let lower = arc(&mut s, c, a, bottom, b);
        let curve = s.entity_curve(lower).expect("valid").expect("a curve");
        assert!(curve.curve.eval(PI / 2.0).dist(Vec3::new(0.0, -1.0, 0.0)) < 1e-12);
        assert!(curve.curve.eval(curve.t1).dist(Vec3::new(-1.0, 0.0, 0.0)) < 1e-12);
    }

    #[test]
    fn an_arc_of_an_ellipse_runs_from_start_over_mid_to_end_with_the_longer_axis_as_major() {
        // The ellipse x²/16 + y²/4 = 1, its minor semi-axis named `major`: the curve still takes the longer one.
        let mut s = empty();
        let c = point(&mut s, 0.0, 0.0);
        let short = point(&mut s, 0.0, 2.0);
        let long = point(&mut s, 4.0, 0.0);
        let start = point(&mut s, 4.0, 0.0);
        let mid = point(&mut s, 0.0, -2.0);
        let end = point(&mut s, -4.0, 0.0);
        let arc = crate::test_support::entity(
            &mut s,
            EntityGeometry::EllipticalArc(crate::entity::EllipticalArcEntity {
                center: c,
                major: short,
                minor: long,
                start,
                mid,
                end,
            }),
        );
        let curve = s.entity_curve(arc).expect("valid").expect("a curve");
        let Curve::Ellipse(e) = &curve.curve else {
            panic!("an ellipse");
        };
        assert_eq!((e.major(), e.minor()), (4.0, 2.0));
        assert!((curve.t1 - curve.t0 - PI).abs() < 1e-12);
        assert!(curve.curve.eval(curve.t0).dist(Vec3::new(4.0, 0.0, 0.0)) < 1e-12);
        assert!(
            curve
                .curve
                .eval((curve.t0 + curve.t1) / 2.0)
                .dist(Vec3::new(0.0, -2.0, 0.0))
                < 1e-12
        );
        assert!(curve.curve.eval(curve.t1).dist(Vec3::new(-4.0, 0.0, 0.0)) < 1e-12);
        assert_eq!((curve.start, curve.end), (Some(start), Some(end)));
    }

    #[test]
    fn the_sense_of_an_arc_is_that_of_its_turn_beyond_the_sketch_resolution() {
        use crate::quantity::arc_counterclockwise;
        let (s, e) = (Vec2::new(-1.0, 0.0), Vec2::new(1.0, 0.0));
        // The general case: the sign of the turn, as the solver takes it.
        for (mid, sense) in [(0.5, Comparison::Less), (-0.5, Comparison::Greater)] {
            let m = Vec2::new(0.0, mid);
            assert_eq!(arc_sense(s, m, e), sense);
            assert_eq!(arc_counterclockwise(s, m, e), sense == Comparison::Greater);
        }
        // A middle above the chord by a few constraint resolutions tells the sense, one by half of it does not.
        assert_eq!(
            arc_sense(s, Vec2::new(0.0, -3.0 * CONSTRAINT_RESOLUTION), e),
            Comparison::Greater
        );
        assert_eq!(
            arc_sense(s, Vec2::new(0.0, CONSTRAINT_RESOLUTION / 2.0), e),
            Comparison::Within
        );
        // Ends that lie on each other within the resolution leave no sense either.
        let far = Vec2::new(0.0, 2.0);
        assert_eq!(
            arc_sense(s, far, s + Vec2::new(CONSTRAINT_RESOLUTION / 2.0, 0.0)),
            Comparison::Within
        );
    }

    #[test]
    fn a_length_not_beyond_the_linear_resolution_is_none() {
        assert!(beyond_resolution(2.0 * LINEAR_RESOLUTION));
        assert!(!beyond_resolution(LINEAR_RESOLUTION));
        assert!(!beyond_resolution(0.0));
        assert!(!beyond_resolution(-1.0));
    }

    #[test]
    fn an_arc_whose_points_lie_on_a_line_is_degenerate() {
        let mut s = empty();
        let c = point(&mut s, 0.0, -1.0);
        let a = point(&mut s, -1.0, 0.0);
        let m = point(&mut s, 0.0, CONSTRAINT_RESOLUTION / 2.0);
        let b = point(&mut s, 1.0, 0.0);
        let flat = arc(&mut s, c, a, m, b);
        let name = s.entity(flat).name.clone();
        assert_eq!(s.entity_curve(flat), Err(SketchError::Degenerate(name)));
    }

    #[test]
    fn short_entities_are_degenerate() {
        let mut s = empty();
        let a = point(&mut s, 0.0, 0.0);
        let b = point(&mut s, 0.0, LINEAR_RESOLUTION / 2.0);
        let l = line(&mut s, a, b);
        let name = s.entity(l).name.clone();
        assert_eq!(s.entity_curve(l), Err(SketchError::Degenerate(name)));
    }
}
