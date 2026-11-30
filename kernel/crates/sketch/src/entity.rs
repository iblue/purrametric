//! Points and entities of a sketch.
//!
//! The entity classes carry the suffix `Entity` because they are solver objects that refer to points, not the
//! immutable curves of the geometry (`Line`, `Circle`) into which they are translated for regions and profiles.
//! Different things have different names.

use std::cmp::Ordering;
use std::convert::Infallible;
use std::sync::Arc;

use pm_geometry::{CubicEnds, Curve};
use pm_naming::{Name, Token};
use pm_numerics::{Vec3, compare_exact, equal_exact};

use crate::curve::beyond_resolution;
use crate::id::{DerivationId, SketchPointId};
use crate::text::TextEntity;

/// A point of a sketch: its own object with coordinates. Entities refer to points instead of storing coordinates.
///
/// Invariant: in a planar sketch `position.z` is exactly 0. Established by the sketch, which writes no other z there. A
/// point of a derivation lies where the derivation puts it.
///
/// # Cost
/// 40 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPoint {
    /// Sketch 1 / Point 7, given when the point is created.
    pub name: Name,
    /// The solved coordinates in the coordinate system of the sketch.
    pub position: Vec3,
    /// The derivation the point belongs to, if it is taken from outside the sketch: the solver holds it where the
    /// derivation puts it.
    pub derivation: Option<DerivationId>,
}

/// An entity of a sketch.
///
/// Invariant: the points of `geometry` are points of the sketch, and those that must differ for the kind differ
/// (the two ends of a line; centre, start, mid and end of an arc). Established by the editing methods of the sketch.
#[derive(Clone, Debug, PartialEq)]
pub struct Entity {
    /// Given when the entity is created, e.g. Sketch 1 / Line 4.
    pub name: Name,
    /// The kind and the points.
    pub geometry: EntityGeometry<SketchPointId>,
    /// Construction geometry: solved like everything else, but part of no region.
    pub construction: bool,
    /// The derivation the entity belongs to, if it is taken from outside the sketch: its points and its radius are
    /// held where the derivation puts them.
    pub derivation: Option<DerivationId>,
}

/// The kind of an entity with its points. `P` refers to a point: inside the sketch a [`SketchPointId`], at the
/// interface a [`Name`] or a reference into a batch of edits.
///
/// Only the kinds that exist are present; splines by control points are a new variant when they are added.
#[derive(Clone, Debug, PartialEq)]
pub enum EntityGeometry<P> {
    /// A single point that means something on its own, e.g. the centre of a hole.
    Point(PointEntity<P>),
    /// A line segment.
    Line(LineEntity<P>),
    /// A full circle.
    Circle(CircleEntity<P>),
    /// A circular arc.
    Arc(ArcEntity<P>),
    /// A full ellipse.
    Ellipse(EllipseEntity<P>),
    /// An arc of an ellipse.
    EllipticalArc(EllipticalArcEntity<P>),
    /// A spline through fit points.
    InterpolatingSpline(InterpolatingSplineEntity<P>),
    /// A text set in a font: its curves are the strokes of its outline.
    Text(TextEntity<P>),
    /// A curve taken from outside the sketch as it is, which its points do not define.
    FixedCurve(FixedCurveEntity<P>),
    /// A plane of a spatial sketch, which points and lines are put on: one of the planes of its frame, or one taken
    /// from outside it.
    FixedPlane(FixedPlaneEntity),
}

/// A plane of a spatial sketch: the plane through `origin` across `normal`, in the coordinates of the sketch. It has no
/// points and no curve; the solver has no unknowns of it, and a point or a line is put on it by a constraint.
///
/// Invariant: `normal` is a unit vector and `origin` is finite; the sketch is spatial; it is one of the planes of the
/// frame of the sketch (x = 0, y = 0, z = 0, [`crate::Sketch::frame_plane`]) or belongs to a derivation (the plane of a
/// construction plane or a planar face). Established by the sketch, which makes the planes of its frame with itself, and
/// by the derivation that yields it.
///
/// # Cost
/// 48 bytes inline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedPlaneEntity {
    /// A point of the plane.
    pub origin: Vec3,
    /// Its unit normal.
    pub normal: Vec3,
}

/// A curve taken from outside the sketch as it is: the curve of its source over a range, in the coordinates of the
/// sketch, with the points at its ends (none for a closed curve). Its points do not define it, so the solver has no
/// unknowns and no equations of it; the ends are points of its derivation, held where it puts them.
///
/// Invariant: it belongs to a derivation; its curve is a line, a circle, an ellipse or a NURBS curve, no curve on a
/// surface (which the derivation fits); its range ascends; its ends lie at the ends of the curve over the range.
/// Established by the derivation that yields it (Convert of a curve for which the sketch has no entity built from
/// points).
///
/// # Cost
/// 40 bytes inline and the curve, shared.
#[derive(Clone, Debug, PartialEq)]
pub struct FixedCurveEntity<P> {
    /// The curve, in the coordinates of the sketch.
    pub curve: Arc<Curve>,
    /// The start of the range of its parameter.
    pub t0: f64,
    /// The end of the range of its parameter.
    pub t1: f64,
    /// The points at its start and its end; none if the curve is closed over the range.
    pub ends: Option<[P; 2]>,
}

/// A single point that means something on its own. Points that are only ends or centres of other entities need no
/// point entity.
#[derive(Clone, Debug, PartialEq)]
pub struct PointEntity<P> {
    /// The point.
    pub point: P,
}

/// A line segment from `start` to `end`.
#[derive(Clone, Debug, PartialEq)]
pub struct LineEntity<P> {
    /// The start point.
    pub start: P,
    /// The end point.
    pub end: P,
}

/// A full circle around `center` in the plane of the sketch. Its radius is an unknown of the solver.
#[derive(Clone, Debug, PartialEq)]
pub struct CircleEntity<P> {
    /// The centre point.
    pub center: P,
    /// The solved radius in mm.
    pub radius: f64,
}

/// A circular arc from `start` over `mid` to `end` around `center`.
///
/// The solver keeps `start`, `mid` and `end` equally far from `center` and `mid` equally far from `start` and `end`.
/// `start`, `mid` and `end` never lie on a straight line, not even for an arc over 180°, so they fix the direction
/// of the arc; with a normal instead of `mid` the solver could flip the arc into its complement.
#[derive(Clone, Debug, PartialEq)]
pub struct ArcEntity<P> {
    /// The centre point.
    pub center: P,
    /// The start point; the arc runs from here over `mid` to `end`.
    pub start: P,
    /// A point on the arc, equally far from `start` and `end`.
    pub mid: P,
    /// The end point.
    pub end: P,
}

/// A full ellipse around `center`, given by the ends of its semi-axes: `major` along one axis, `minor` along the other.
///
/// The solver keeps the axes perpendicular. Which semi-axis is the longer one may change while the sketch is solved;
/// its curve takes the longer one as the major axis (see the curves of the entities). Points instead of lengths and an
/// angle as unknowns, so that the axes are dimensioned and constrained like any points.
#[derive(Clone, Debug, PartialEq)]
pub struct EllipseEntity<P> {
    /// The centre point.
    pub center: P,
    /// The end of one semi-axis, on the ellipse.
    pub major: P,
    /// The end of the other semi-axis, on the ellipse.
    pub minor: P,
}

/// An arc of an ellipse from `start` over `mid` to `end`, the ellipse given as by [`EllipseEntity`].
///
/// The solver keeps the axes perpendicular and `start`, `mid` and `end` on the ellipse; as for a circular arc, `mid`
/// fixes the direction of the arc.
#[derive(Clone, Debug, PartialEq)]
pub struct EllipticalArcEntity<P> {
    /// The centre point.
    pub center: P,
    /// The end of one semi-axis.
    pub major: P,
    /// The end of the other semi-axis.
    pub minor: P,
    /// The start point; the arc runs from here over `mid` to `end`.
    pub start: P,
    /// A point on the arc between `start` and `end`.
    pub mid: P,
    /// The end point.
    pub end: P,
}

/// A spline through fit points: the cubic B-spline through `points` in their order at its parameters, C2 everywhere,
/// its ends fixed by `ends` (see the curves of the entities). Its parameter runs from 0 at the first point to 1 at the
/// last, by the centripetal nodes of the points ([`pm_geometry::centripetal_nodes`]) or by nodes of its own: a piece of
/// another spline keeps that one's, as the same curve has no other ones.
///
/// The fit points are points of the sketch like any other, which other entities share and constraints hold; the
/// spline adds no equation of its own to the solver, it follows its points. So does an end with a handle: a point H of
/// the sketch off the curve, where the second control point would lie if the spline were one cubic Bézier span, the
/// derivative by the parameter of the spline 3·(H − P₀) at the start and 3·(Pₙ − H) at the end; it stays where it is
/// while the fit points move. An end without a handle is natural (no second derivative).
///
/// A closed spline returns to its first point after its last one, C2 there as everywhere; its points do not repeat
/// the first.
#[derive(Clone, Debug, PartialEq)]
pub struct InterpolatingSplineEntity<P> {
    /// The fit points in their order along the spline: at least two for an open spline and three for a closed one,
    /// none twice.
    pub points: Vec<P>,
    /// How the ends are fixed: open, with a handle point at an end or a natural end, or closed. A handle is no fit
    /// point and no handle of the other end.
    pub ends: CubicEnds<P>,
    /// The parameters at the fit points, one each, ascending from 0 to 1, of an open spline that has its own; empty for
    /// the centripetal ones, which follow the points as they move.
    pub nodes: Option<Vec<f64>>,
}

impl InterpolatingSplineEntity<Vec3> {
    /// The ends of the curve of a spline whose points lie at these positions: at an end with a handle H the derivative by
    /// its parameter, 3·(H − P₀) at the start and 3·(Pₙ − H) at the end, where the second control point of one cubic
    /// Bézier span would lie; none at a natural end.
    ///
    /// # Cost
    /// O(1).
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CubicEnds;
    /// use pm_numerics::Vec3;
    /// use pm_sketch::InterpolatingSplineEntity;
    ///
    /// let spline = InterpolatingSplineEntity {
    ///     points: vec![Vec3::ZERO, Vec3::new(3.0, 0.0, 0.0)],
    ///     ends: CubicEnds::Open([Some(Vec3::new(0.0, 1.0, 0.0)), None]),
    ///     nodes: None,
    /// };
    /// assert_eq!(spline.derivatives(), CubicEnds::Open([Some(Vec3::new(0.0, 3.0, 0.0)), None]));
    /// ```
    pub fn derivatives(&self) -> CubicEnds<Vec3> {
        match self.ends {
            CubicEnds::Open([start, end]) => {
                let first = self.points.first().expect("an open spline has fit points");
                let last = self.points.last().expect("an open spline has fit points");
                CubicEnds::Open([start.map(|h| (h - *first) * 3.0), end.map(|h| (*last - h) * 3.0)])
            }
            CubicEnds::Closed => CubicEnds::Closed,
        }
    }
}

impl<P> InterpolatingSplineEntity<P> {
    /// True for a closed spline.
    pub fn is_closed(&self) -> bool {
        matches!(self.ends, CubicEnds::Closed)
    }

    /// The handle points at the start and the end of an open spline, none at a natural end; none for a closed spline.
    pub fn handles(&self) -> [Option<&P>; 2] {
        match &self.ends {
            CubicEnds::Open([start, end]) => [start.as_ref(), end.as_ref()],
            CubicEnds::Closed => [None, None],
        }
    }

    /// True if the spline has the centripetal nodes, or nodes of its own as it may have them: open, one per fit point,
    /// ascending from 0 to 1.
    ///
    /// # Cost
    /// O(nodes).
    pub fn has_valid_nodes(&self) -> bool {
        let Some(nodes) = &self.nodes else {
            return true;
        };
        if self.is_closed() || nodes.len() != self.points.len() || !nodes.iter().all(|node| node.is_finite()) {
            return false;
        }
        let ascending = nodes.windows(2).all(|pair| {
            compare_exact(
                pair[0],
                pair[1],
                "nodes as given, checked against the rule that they ascend",
            ) == Ordering::Less
        });
        let spans = |first: &f64, last: &f64| {
            equal_exact(
                first,
                &0.0,
                "a node as given, checked against the rule that the first is 0",
            ) && equal_exact(
                last,
                &1.0,
                "a node as given, checked against the rule that the last is 1",
            )
        };
        ascending && nodes.first().zip(nodes.last()).is_some_and(|(a, b)| spans(a, b))
    }

    /// The fewest fit points of a spline of its kind: [`OPEN_SPLINE_POINTS`] for an open spline,
    /// [`CLOSED_SPLINE_POINTS`] for a closed one.
    pub fn fewest_points(&self) -> usize {
        if self.is_closed() {
            CLOSED_SPLINE_POINTS
        } else {
            OPEN_SPLINE_POINTS
        }
    }
}

/// Parameters of a part of a spline as nodes of a spline of its own, from 0 at the first to 1 at the last, and the size
/// of their range, by which a derivative by the parameters becomes one by the nodes.
///
/// # Preconditions
/// At least two parameters, ascending.
pub(crate) fn unit_nodes(parameters: &[f64]) -> (Vec<f64>, f64) {
    let (Some(&first), Some(&last)) = (parameters.first(), parameters.last()) else {
        panic!("a part of a spline has two ends");
    };
    let size = last - first;
    let mut nodes: Vec<f64> = parameters.iter().map(|t| (t - first) / size).collect();
    let end = nodes.len() - 1;
    nodes[end] = 1.0;
    (nodes, size)
}

/// The fewest fit points of an open spline: its two ends.
pub const OPEN_SPLINE_POINTS: usize = 2;

/// The fewest fit points of a closed spline: three, as a closed curve through two points would run back and forth on
/// the line between them and enclose nothing.
pub const CLOSED_SPLINE_POINTS: usize = 3;

/// A circle or an arc: the entities with a centre and a radius, e.g. what `EqualRadius` or `Concentric` refer to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RoundEntity<'a, P> {
    /// A circle, with a radius of its own.
    Circle(&'a CircleEntity<P>),
    /// An arc, whose radius follows from its points.
    Arc(&'a ArcEntity<P>),
}

impl<P> EntityGeometry<P> {
    /// The line.
    ///
    /// # Preconditions
    /// The entity is a line, e.g. one a constraint refers to as a line: the kinds of a constraint are checked when it
    /// is added.
    pub fn line(&self) -> &LineEntity<P> {
        match self {
            EntityGeometry::Line(l) => l,
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("the entity is a line, as the kinds of a constraint are checked when it is added")
            }
        }
    }

    /// The arc.
    ///
    /// # Preconditions
    /// The entity is an arc, e.g. one a constraint refers to as an arc: the kinds of a constraint are checked when it
    /// is added.
    pub fn arc(&self) -> &ArcEntity<P> {
        match self {
            EntityGeometry::Arc(a) => a,
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("the entity is an arc, as the kinds of a constraint are checked when it is added")
            }
        }
    }

    /// The circle or the arc.
    ///
    /// # Preconditions
    /// The entity is a circle or an arc, e.g. one a constraint refers to as such: the kinds of a constraint are
    /// checked when it is added.
    pub fn round(&self) -> RoundEntity<'_, P> {
        match self {
            EntityGeometry::Circle(c) => RoundEntity::Circle(c),
            EntityGeometry::Arc(a) => RoundEntity::Arc(a),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                panic!("the entity is a circle or an arc, as the kinds of a constraint are checked when it is added")
            }
        }
    }

    /// The centre and the ends of the semi-axes of an ellipse or an arc of one, in this order, or none for another
    /// kind.
    pub fn ellipse_axes(&self) -> Option<[&P; 3]> {
        match self {
            EntityGeometry::Ellipse(e) => Some([&e.center, &e.major, &e.minor]),
            EntityGeometry::EllipticalArc(e) => Some([&e.center, &e.major, &e.minor]),
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }
}

impl<P: Clone> EntityGeometry<P> {
    /// The token of the kind, which names the entity (Sketch 1 / Line 3).
    pub fn token(&self) -> Token {
        match self {
            EntityGeometry::Point(_) => Token::Point,
            EntityGeometry::Line(_) => Token::Line,
            EntityGeometry::Circle(_) => Token::Circle,
            EntityGeometry::Arc(_) => Token::Arc,
            EntityGeometry::Ellipse(_) => Token::Ellipse,
            EntityGeometry::EllipticalArc(_) => Token::EllipticalArc,
            EntityGeometry::InterpolatingSpline(_) => Token::InterpolatingSpline,
            EntityGeometry::Text(_) => Token::Text,
            EntityGeometry::FixedCurve(_) => Token::FixedCurve,
            EntityGeometry::FixedPlane(_) => Token::FixedPlane,
        }
    }

    /// The points the entity refers to, in the order of its fields; the fit points of a spline in their order, then its
    /// handles; the origin and the top of a text.
    ///
    /// # Cost
    /// One allocation of at most six references, or of the fit points and the handles of a spline.
    pub fn points(&self) -> Vec<P> {
        match self {
            EntityGeometry::Point(p) => vec![p.point.clone()],
            EntityGeometry::Line(l) => vec![l.start.clone(), l.end.clone()],
            EntityGeometry::Circle(c) => vec![c.center.clone()],
            EntityGeometry::Arc(a) => vec![a.center.clone(), a.start.clone(), a.mid.clone(), a.end.clone()],
            EntityGeometry::Ellipse(e) => vec![e.center.clone(), e.major.clone(), e.minor.clone()],
            EntityGeometry::EllipticalArc(e) => vec![
                e.center.clone(),
                e.major.clone(),
                e.minor.clone(),
                e.start.clone(),
                e.mid.clone(),
                e.end.clone(),
            ],
            EntityGeometry::InterpolatingSpline(s) => s
                .points
                .iter()
                .chain(s.handles().into_iter().flatten())
                .cloned()
                .collect(),
            EntityGeometry::Text(t) => vec![t.origin.clone(), t.top.clone()],
            EntityGeometry::FixedCurve(f) => f.ends.iter().flatten().cloned().collect(),
            EntityGeometry::FixedPlane(_) => Vec::new(),
        }
    }

    /// The start and end point of a line, an arc of a circle or an ellipse, or an open spline; empty for a closed
    /// curve, a point entity and a text, whose strokes end at no point of the sketch.
    pub fn ends(&self) -> Option<(P, P)> {
        match self {
            EntityGeometry::Line(l) => Some((l.start.clone(), l.end.clone())),
            EntityGeometry::Arc(a) => Some((a.start.clone(), a.end.clone())),
            EntityGeometry::EllipticalArc(e) => Some((e.start.clone(), e.end.clone())),
            EntityGeometry::InterpolatingSpline(s) if !s.is_closed() => {
                Some((s.points.first()?.clone(), s.points.last()?.clone()))
            }
            EntityGeometry::FixedCurve(f) => f.ends.as_ref().map(|[a, b]| (a.clone(), b.clone())),
            EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }

    /// The points of the entity that lie on its curve by its definition, the ends first: start and end of a line;
    /// start, end and mid of an arc of a circle or an ellipse; the ends of the semi-axes of an ellipse; the point of a
    /// point entity; none of a circle, whose only point is its centre, and of a text, whose points lie off its
    /// strokes; the fit points of a spline, of an open one its first and its last before the others.
    ///
    /// # Cost
    /// No allocation; at most three references, or the fit points of a spline.
    pub fn points_on_curve(&self) -> impl Iterator<Item = P> + '_ {
        let none: &[P] = &[];
        let (points, inner) = match self {
            EntityGeometry::Point(p) => ([Some(p.point.clone()), None, None], none),
            EntityGeometry::Line(l) => ([Some(l.start.clone()), Some(l.end.clone()), None], none),
            EntityGeometry::Circle(_) | EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_) => {
                ([None, None, None], none)
            }
            EntityGeometry::Arc(a) => ([Some(a.start.clone()), Some(a.end.clone()), Some(a.mid.clone())], none),
            EntityGeometry::Ellipse(e) => ([Some(e.major.clone()), Some(e.minor.clone()), None], none),
            EntityGeometry::EllipticalArc(e) => {
                ([Some(e.start.clone()), Some(e.end.clone()), Some(e.mid.clone())], none)
            }
            EntityGeometry::InterpolatingSpline(s) => match self.ends() {
                Some((first, last)) => ([Some(first), Some(last), None], &s.points[1..s.points.len() - 1]),
                None => ([None, None, None], &s.points[..]),
            },
            EntityGeometry::FixedCurve(f) => match &f.ends {
                Some([a, b]) => ([Some(a.clone()), Some(b.clone()), None], none),
                None => ([None, None, None], none),
            },
        };
        points.into_iter().flatten().chain(inner.iter().cloned())
    }

    /// The common end point of two lines or arcs: the start of `self` if `other` begins or ends there, otherwise
    /// the end of `self` if it does; empty if they share no end point or one of them has none.
    pub fn shared_end(&self, other: &EntityGeometry<P>) -> Option<P>
    where
        P: PartialEq,
    {
        let (a0, a1) = self.ends()?;
        let (b0, b1) = other.ends()?;
        [a0, a1].into_iter().find(|p| *p == b0 || *p == b1)
    }

    /// The same entity with every point reference translated by `f`, or the first error of `f`.
    pub fn try_map<Q, X>(&self, mut f: impl FnMut(&P) -> Result<Q, X>) -> Result<EntityGeometry<Q>, X> {
        Ok(match self {
            EntityGeometry::Point(p) => EntityGeometry::Point(PointEntity { point: f(&p.point)? }),
            EntityGeometry::Line(l) => EntityGeometry::Line(LineEntity {
                start: f(&l.start)?,
                end: f(&l.end)?,
            }),
            EntityGeometry::Circle(c) => EntityGeometry::Circle(CircleEntity {
                center: f(&c.center)?,
                radius: c.radius,
            }),
            EntityGeometry::Arc(a) => EntityGeometry::Arc(ArcEntity {
                center: f(&a.center)?,
                start: f(&a.start)?,
                mid: f(&a.mid)?,
                end: f(&a.end)?,
            }),
            EntityGeometry::Ellipse(e) => EntityGeometry::Ellipse(EllipseEntity {
                center: f(&e.center)?,
                major: f(&e.major)?,
                minor: f(&e.minor)?,
            }),
            EntityGeometry::EllipticalArc(e) => EntityGeometry::EllipticalArc(EllipticalArcEntity {
                center: f(&e.center)?,
                major: f(&e.major)?,
                minor: f(&e.minor)?,
                start: f(&e.start)?,
                mid: f(&e.mid)?,
                end: f(&e.end)?,
            }),
            EntityGeometry::InterpolatingSpline(s) => EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                points: s.points.iter().map(&mut f).collect::<Result<_, _>>()?,
                ends: match &s.ends {
                    CubicEnds::Open([start, end]) => CubicEnds::Open([
                        start.as_ref().map(&mut f).transpose()?,
                        end.as_ref().map(&mut f).transpose()?,
                    ]),
                    CubicEnds::Closed => CubicEnds::Closed,
                },
                nodes: s.nodes.clone(),
            }),
            EntityGeometry::Text(t) => EntityGeometry::Text(TextEntity {
                origin: f(&t.origin)?,
                top: f(&t.top)?,
                content: t.content.clone(),
            }),
            EntityGeometry::FixedCurve(c) => EntityGeometry::FixedCurve(FixedCurveEntity {
                curve: c.curve.clone(),
                t0: c.t0,
                t1: c.t1,
                ends: match &c.ends {
                    Some([a, b]) => Some([f(a)?, f(b)?]),
                    None => None,
                },
            }),
            EntityGeometry::FixedPlane(p) => EntityGeometry::FixedPlane(*p),
        })
    }

    /// The same entity with every point reference translated by `f`.
    pub fn map<Q>(&self, mut f: impl FnMut(&P) -> Q) -> EntityGeometry<Q> {
        match self.try_map(|p| Ok::<Q, Infallible>(f(p))) {
            Ok(mapped) => mapped,
            Err(never) => match never {},
        }
    }
}

impl<P: Clone + PartialEq> EntityGeometry<P> {
    /// True if two points that must differ for the kind are the same (the ends of a line, any two of centre, start,
    /// mid and end of an arc, the centre and the ends of the semi-axes of an ellipse, or start, mid and end of an arc
    /// of it, any two of the fit points and the handles of a spline, the origin and the top of a text), a spline has
    /// fewer fit points than its kind needs
    /// ([`InterpolatingSplineEntity::fewest_points`]) or nodes it cannot have
    /// ([`InterpolatingSplineEntity::has_valid_nodes`]), or a circle has no radius above the linear resolution.
    ///
    /// # Cost
    /// O(1); for a spline of n fit points O(n²) comparisons of references and one allocation of n + 2 references.
    pub fn is_degenerate(&self) -> bool {
        let repeats = |p: &[&P]| (0..p.len()).any(|i| (i + 1..p.len()).any(|j| p[i] == p[j]));
        match self {
            EntityGeometry::Point(_) | EntityGeometry::FixedPlane(_) => false,
            EntityGeometry::Circle(c) => !beyond_resolution(c.radius),
            EntityGeometry::Line(l) => l.start == l.end,
            EntityGeometry::Text(t) => t.origin == t.top,
            EntityGeometry::FixedCurve(f) => f.ends.as_ref().is_some_and(|[a, b]| a == b),
            EntityGeometry::Arc(a) => repeats(&[&a.center, &a.start, &a.mid, &a.end]),
            EntityGeometry::Ellipse(e) => repeats(&[&e.center, &e.major, &e.minor]),
            EntityGeometry::EllipticalArc(e) => {
                repeats(&[&e.center, &e.major, &e.minor]) || repeats(&[&e.center, &e.start, &e.mid, &e.end])
            }
            EntityGeometry::InterpolatingSpline(s) => {
                s.points.len() < s.fewest_points()
                    || !s.has_valid_nodes()
                    || repeats(
                        &s.points
                            .iter()
                            .chain(s.handles().into_iter().flatten())
                            .collect::<Vec<_>>(),
                    )
            }
        }
    }

    /// The entity that remains when one of its points is taken away: a spline goes on through its other fit points as
    /// long as they are enough for its kind ([`InterpolatingSplineEntity::fewest_points`]), and without a handle with a
    /// natural end there; every other kind needs each of its points. The handle of an end goes with the fit point at
    /// that end: the new end is natural. Nodes of its own the spline keeps at the other points; after an end they run
    /// from 0 to 1 over less of the curve.
    ///
    /// # Parameters
    /// - `point`: the point taken away.
    ///
    /// # Returns
    /// The remaining entity, or none if the entity needs the point.
    ///
    /// # Preconditions
    /// The point is one of the entity.
    ///
    /// # Cost
    /// For a spline of n fit points O(n) and one allocation of n references.
    ///
    /// # Examples
    /// ```
    /// use pm_geometry::CubicEnds;
    /// use pm_sketch::{EntityGeometry, InterpolatingSplineEntity, LineEntity};
    ///
    /// let spline = |points: &[u32]| {
    ///     let (points, ends) = (points.to_vec(), CubicEnds::Open([None, None]));
    ///     EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity { points, ends, nodes: None })
    /// };
    /// assert_eq!(spline(&[1, 2, 3]).without_point(&2), Some(spline(&[1, 3])));
    /// // An open spline needs two fit points, a line both its ends.
    /// assert_eq!(spline(&[1, 3]).without_point(&1), None);
    /// assert_eq!(EntityGeometry::Line(LineEntity { start: 1, end: 2 }).without_point(&2), None);
    /// // Without its handle 9 the start is natural; without its first fit point the handle of the start goes along.
    /// let handled = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
    ///     points: vec![1, 2, 3],
    ///     ends: CubicEnds::Open([Some(9), None]),
    ///     nodes: None,
    /// });
    /// assert_eq!(handled.without_point(&9), Some(spline(&[1, 2, 3])));
    /// assert_eq!(handled.without_point(&1), Some(spline(&[2, 3])));
    /// ```
    pub fn without_point(&self, point: &P) -> Option<EntityGeometry<P>> {
        assert!(
            self.points().contains(point),
            "only a point of an entity can be taken away from it"
        );
        match self {
            EntityGeometry::InterpolatingSpline(s) if !s.points.contains(point) => {
                // A handle: its end becomes natural.
                let CubicEnds::Open([start, end]) = &s.ends else {
                    unreachable!("a point of a closed spline is a fit point")
                };
                let without = |h: &Option<P>| h.clone().filter(|h| h != point);
                Some(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    points: s.points.clone(),
                    ends: CubicEnds::Open([without(start), without(end)]),
                    nodes: s.nodes.clone(),
                }))
            }
            EntityGeometry::InterpolatingSpline(s) => {
                if s.points.len() <= s.fewest_points() {
                    return None;
                }
                let kept = || s.points.iter().enumerate().filter(|(_, p)| *p != point);
                let nodes: Option<Vec<f64>> = s
                    .nodes
                    .as_ref()
                    .map(|nodes| unit_nodes(&kept().map(|(i, _)| nodes[i]).collect::<Vec<_>>()).0);
                // An end point taken away takes the handle of its end along.
                let ends = match &s.ends {
                    CubicEnds::Open([start, end]) => CubicEnds::Open([
                        start.clone().filter(|_| s.points.first() != Some(point)),
                        end.clone().filter(|_| s.points.last() != Some(point)),
                    ]),
                    CubicEnds::Closed => CubicEnds::Closed,
                };
                Some(EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    points: kept().map(|(_, p)| p.clone()).collect(),
                    ends,
                    nodes,
                }))
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_kinds_give_their_entities() {
        let line = EntityGeometry::Line(LineEntity { start: 1, end: 2 });
        assert_eq!(line.line(), &LineEntity { start: 1, end: 2 });
        let arc = ArcEntity {
            center: 1,
            start: 2,
            mid: 3,
            end: 4,
        };
        assert_eq!(EntityGeometry::Arc(arc.clone()).arc(), &arc);
        assert_eq!(EntityGeometry::Arc(arc.clone()).round(), RoundEntity::Arc(&arc));
        let circle = CircleEntity { center: 5, radius: 2.0 };
        assert_eq!(
            EntityGeometry::Circle(circle.clone()).round(),
            RoundEntity::Circle(&circle)
        );
    }

    /// A spline through `points`.
    fn spline(points: &[u32], ends: CubicEnds<u32>) -> EntityGeometry<u32> {
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: points.to_vec(),
            ends,
            nodes: None,
        })
    }

    /// A spline through `points` at `nodes`.
    fn spline_at(points: &[u32], ends: CubicEnds<u32>, nodes: &[f64]) -> EntityGeometry<u32> {
        EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points: points.to_vec(),
            ends,
            nodes: Some(nodes.to_vec()),
        })
    }

    #[test]
    fn nodes_run_from_0_to_1_one_per_point_of_an_open_spline() {
        let natural = CubicEnds::Open([None, None]);
        assert!(!spline_at(&[1, 2, 3], natural, &[0.0, 0.2, 1.0]).is_degenerate());
        for nodes in [
            &[0.0, 1.0][..],
            &[0.0, 0.5, 0.5, 1.0],
            &[0.0, 0.0, 1.0],
            &[0.0, 1.0, 1.0],
            &[0.1, 0.5, 1.0],
            &[0.0, 0.5, 0.9],
            &[0.0, 1.5, 1.0],
            &[0.0, f64::NAN, 1.0],
            &[],
        ] {
            assert!(spline_at(&[1, 2, 3], natural, nodes).is_degenerate(), "{nodes:?}");
        }
        assert!(spline_at(&[1, 2, 3], CubicEnds::Closed, &[0.0, 0.5, 1.0]).is_degenerate());
    }

    #[test]
    fn a_spline_keeps_its_nodes_and_its_other_handle_without_a_point() {
        let given = |start, end| CubicEnds::Open([start, end]);
        let (h, k) = (Some(8), Some(9));
        let s = spline_at(&[1, 2, 3, 4], given(h, k), &[0.0, 0.5, 0.75, 1.0]);
        let without = |point| s.without_point(&point).expect("goes on");
        assert_eq!(without(2), spline_at(&[1, 3, 4], given(h, k), &[0.0, 0.75, 1.0]));
        assert_eq!(without(1), spline_at(&[2, 3, 4], given(None, k), &[0.0, 0.5, 1.0]));
        assert_eq!(
            without(4),
            spline_at(&[1, 2, 3], given(h, None), &[0.0, 0.5 / 0.75, 1.0])
        );
    }

    #[test]
    fn a_spline_goes_on_without_a_point_as_long_as_it_has_enough() {
        let natural = CubicEnds::Open([None, None]);
        let open = spline(&[1, 2, 3, 4], natural);
        for (taken, left) in [(1, [2, 3, 4]), (2, [1, 3, 4]), (4, [1, 2, 3])] {
            assert_eq!(open.without_point(&taken), Some(spline(&left, natural)));
        }
        let closed = spline(&[1, 2, 3, 4], CubicEnds::Closed);
        let left = closed.without_point(&1).expect("three points are enough");
        assert_eq!(left, spline(&[2, 3, 4], CubicEnds::Closed));
        assert_eq!(left.without_point(&3), None);
        assert_eq!(spline(&[1, 2], natural).without_point(&2), None);
    }

    #[test]
    fn a_handle_goes_with_the_point_at_its_end_and_alone_leaves_the_end_natural() {
        let given = |start, end| CubicEnds::Open([start, end]);
        let (h, k) = (Some(8), Some(9));
        let s = spline(&[1, 2, 3], given(h, k));
        assert_eq!(s.points(), vec![1, 2, 3, 8, 9], "the fit points, then the handles");
        assert_eq!(
            s.points_on_curve().collect::<Vec<_>>(),
            vec![1, 3, 2],
            "no handle on the curve"
        );
        assert_eq!(s.without_point(&1), Some(spline(&[2, 3], given(None, k))));
        assert_eq!(s.without_point(&2), Some(spline(&[1, 3], given(h, k))));
        assert_eq!(s.without_point(&3), Some(spline(&[1, 2], given(h, None))));
        assert_eq!(s.without_point(&8), Some(spline(&[1, 2, 3], given(None, k))));
        assert_eq!(s.without_point(&9), Some(spline(&[1, 2, 3], given(h, None))));
        // Mapped, the handles go along.
        assert_eq!(
            s.map(|p| p * 10),
            spline(&[10, 20, 30], given(Some(80), Some(90))).map(|p| *p)
        );
    }

    #[test]
    fn a_handle_that_is_a_fit_point_or_the_other_handle_is_degenerate() {
        let given = |start, end| CubicEnds::Open([start, end]);
        assert!(!spline(&[1, 2, 3], given(Some(8), Some(9))).is_degenerate());
        assert!(spline(&[1, 2, 3], given(Some(2), None)).is_degenerate());
        assert!(spline(&[1, 2, 3], given(Some(8), Some(8))).is_degenerate());
    }

    #[test]
    fn the_derivatives_of_a_placed_spline_are_three_times_the_legs() {
        let at = |x: f64, y: f64| Vec3::new(x, y, 0.0);
        let s = InterpolatingSplineEntity {
            points: vec![at(0.0, 0.0), at(2.0, 1.0), at(4.0, 0.0)],
            ends: CubicEnds::Open([Some(at(1.0, 1.0)), Some(at(3.0, -1.0))]),
            nodes: None,
        };
        assert_eq!(
            s.derivatives(),
            CubicEnds::Open([Some(at(3.0, 3.0)), Some(at(3.0, 3.0))])
        );
        let closed = InterpolatingSplineEntity {
            ends: CubicEnds::Closed,
            ..s
        };
        assert_eq!(closed.derivatives(), CubicEnds::Closed);
    }

    #[test]
    fn every_other_kind_needs_each_of_its_points() {
        let line = EntityGeometry::Line(LineEntity { start: 1, end: 2 });
        let circle = EntityGeometry::Circle(CircleEntity { center: 1, radius: 2.0 });
        let ellipse = EntityGeometry::Ellipse(EllipseEntity {
            center: 1,
            major: 2,
            minor: 3,
        });
        for entity in [line, circle, ellipse] {
            for point in entity.points() {
                assert_eq!(entity.without_point(&point), None);
            }
        }
    }

    #[test]
    #[should_panic(expected = "only a point of an entity")]
    fn a_point_of_another_entity_is_not_taken_away() {
        let _ = EntityGeometry::Line(LineEntity { start: 1, end: 2 }).without_point(&3);
    }

    #[test]
    #[should_panic(expected = "the entity is a line")]
    fn a_circle_is_no_line() {
        EntityGeometry::Circle(CircleEntity { center: 1, radius: 2.0 }).line();
    }

    #[test]
    #[should_panic(expected = "the entity is an arc")]
    fn a_line_is_no_arc() {
        EntityGeometry::Line(LineEntity { start: 1, end: 2 }).arc();
    }

    #[test]
    #[should_panic(expected = "the entity is a circle or an arc")]
    fn a_point_is_not_round() {
        EntityGeometry::Point(PointEntity { point: 1 }).round();
    }

    #[test]
    fn mapping_keeps_the_kind_and_the_radius() {
        let circle = EntityGeometry::Circle(CircleEntity { center: 3, radius: 2.5 });
        assert_eq!(
            circle.map(|p| p * 10),
            EntityGeometry::Circle(CircleEntity {
                center: 30,
                radius: 2.5
            })
        );
        let arc = EntityGeometry::Arc(ArcEntity {
            center: 1,
            start: 2,
            mid: 3,
            end: 4,
        });
        assert_eq!(arc.points(), vec![1, 2, 3, 4]);
        assert_eq!(arc.ends(), Some((2, 4)));
        assert_eq!(arc.token(), Token::Arc);
        let failed: Result<EntityGeometry<i32>, &str> = arc.try_map(|&p| if p == 3 { Err("three") } else { Ok(p) });
        assert_eq!(failed, Err("three"));
    }

    #[test]
    fn the_points_on_a_curve_leave_out_centres() {
        let arc = EntityGeometry::Arc(ArcEntity {
            center: 1,
            start: 2,
            mid: 3,
            end: 4,
        });
        let on = |e: EntityGeometry<i32>| e.points_on_curve().collect::<Vec<_>>();
        assert_eq!(on(arc), vec![2, 4, 3]);
        assert_eq!(on(EntityGeometry::Line(LineEntity { start: 1, end: 2 })), vec![1, 2]);
        assert_eq!(on(EntityGeometry::Point(PointEntity { point: 7 })), vec![7]);
        assert!(on(EntityGeometry::Circle(CircleEntity { center: 1, radius: 1.0 })).is_empty());
    }

    #[test]
    fn degenerate_entities_reuse_a_point() {
        assert!(EntityGeometry::Line(LineEntity { start: 1, end: 1 }).is_degenerate());
        assert!(!EntityGeometry::Line(LineEntity { start: 1, end: 2 }).is_degenerate());
        let arc = |mid| {
            EntityGeometry::Arc(ArcEntity {
                center: 1,
                start: 2,
                mid,
                end: 4,
            })
        };
        assert!(arc(1).is_degenerate());
        assert!(!arc(3).is_degenerate());
        assert!(!EntityGeometry::Point(PointEntity { point: 1 }).is_degenerate());
        assert_eq!(
            EntityGeometry::Circle(CircleEntity { center: 1, radius: 1.0 }).ends(),
            None
        );
    }
}
