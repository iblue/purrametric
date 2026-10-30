//! Points and entities of a sketch.
//!
//! The entity classes carry the suffix `Entity` because they are solver objects that refer to points, not the
//! immutable curves of the geometry (`Line`, `Circle`) into which they are translated for regions and profiles.
//! Different things have different names.

use std::convert::Infallible;

use pm_naming::{Name, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify};

use crate::id::{DerivationId, SketchPointId};

/// A point of a sketch: its own object with coordinates. Entities refer to points instead of storing coordinates.
///
/// Invariant: `position.z` is exactly 0 (every sketch is planar). Established by the sketch, which never writes a
/// different z. A point of a derivation lies where the derivation puts it.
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
/// Only the kinds that exist are present; ellipses and splines are new variants when they are added.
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
            | EntityGeometry::EllipticalArc(_) => {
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
            | EntityGeometry::EllipticalArc(_) => {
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
            | EntityGeometry::EllipticalArc(_) => {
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
            EntityGeometry::Point(_) | EntityGeometry::Line(_) | EntityGeometry::Circle(_) | EntityGeometry::Arc(_) => {
                None
            }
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
        }
    }

    /// The points the entity refers to, in the order of its fields.
    ///
    /// # Cost
    /// One allocation of at most six references.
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
        }
    }

    /// The start and end point of a line or an arc of a circle or an ellipse; empty for a closed curve and a point
    /// entity.
    pub fn ends(&self) -> Option<(P, P)> {
        match self {
            EntityGeometry::Line(l) => Some((l.start.clone(), l.end.clone())),
            EntityGeometry::Arc(a) => Some((a.start.clone(), a.end.clone())),
            EntityGeometry::EllipticalArc(e) => Some((e.start.clone(), e.end.clone())),
            EntityGeometry::Point(_) | EntityGeometry::Circle(_) | EntityGeometry::Ellipse(_) => None,
        }
    }

    /// The points of the entity that lie on its curve by its definition, the ends first: start and end of a line;
    /// start, end and mid of an arc of a circle or an ellipse; the ends of the semi-axes of an ellipse; the point of a
    /// point entity; none of a circle, whose only point is its centre.
    ///
    /// # Cost
    /// No allocation; at most three references.
    pub fn points_on_curve(&self) -> impl Iterator<Item = P> + use<P> {
        let points = match self {
            EntityGeometry::Point(p) => [Some(p.point.clone()), None, None],
            EntityGeometry::Line(l) => [Some(l.start.clone()), Some(l.end.clone()), None],
            EntityGeometry::Circle(_) => [None, None, None],
            EntityGeometry::Arc(a) => [Some(a.start.clone()), Some(a.end.clone()), Some(a.mid.clone())],
            EntityGeometry::Ellipse(e) => [Some(e.major.clone()), Some(e.minor.clone()), None],
            EntityGeometry::EllipticalArc(e) => [Some(e.start.clone()), Some(e.end.clone()), Some(e.mid.clone())],
        };
        points.into_iter().flatten()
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
    /// of it), or a circle has no radius above the linear resolution.
    pub fn is_degenerate(&self) -> bool {
        let repeats = |p: &[&P]| (0..p.len()).any(|i| (i + 1..p.len()).any(|j| p[i] == p[j]));
        match self {
            EntityGeometry::Point(_) => false,
            // A circle within the linear resolution of its centre is a point.
            EntityGeometry::Circle(c) => match classify(c.radius, LINEAR_RESOLUTION) {
                Comparison::Less | Comparison::Within => true,
                Comparison::Greater => false,
            },
            EntityGeometry::Line(l) => l.start == l.end,
            EntityGeometry::Arc(a) => repeats(&[&a.center, &a.start, &a.mid, &a.end]),
            EntityGeometry::Ellipse(e) => repeats(&[&e.center, &e.major, &e.minor]),
            EntityGeometry::EllipticalArc(e) => {
                repeats(&[&e.center, &e.major, &e.minor]) || repeats(&[&e.center, &e.start, &e.mid, &e.end])
            }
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
