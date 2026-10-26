//! Points and entities of a sketch.
//!
//! The entity classes carry the suffix `Entity` because they are solver objects that refer to points, not the
//! immutable curves of the geometry (`Line`, `Circle`) into which they are translated for regions and profiles.
//! Different things have different names.

use std::convert::Infallible;

use pm_naming::{Name, Token};
use pm_numerics::Vec3;

use crate::id::SketchPointId;

/// A point of a sketch: its own object with coordinates. Entities refer to points instead of storing coordinates.
///
/// Invariant: `position.z` is exactly 0 (every sketch is planar). Established by the sketch, which never writes a
/// different z.
///
/// # Cost
/// 32 bytes.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPoint {
    /// Sketch 1 / Point 7, given when the point is created.
    pub name: Name,
    /// The solved coordinates in the coordinate system of the sketch.
    pub position: Vec3,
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

impl<P: Clone> EntityGeometry<P> {
    /// The token of the kind, which names the entity (Sketch 1 / Line 3).
    pub fn token(&self) -> Token {
        match self {
            EntityGeometry::Point(_) => Token::Point,
            EntityGeometry::Line(_) => Token::Line,
            EntityGeometry::Circle(_) => Token::Circle,
            EntityGeometry::Arc(_) => Token::Arc,
        }
    }

    /// The points the entity refers to, in the order of its fields.
    ///
    /// # Cost
    /// One allocation of at most four references.
    pub fn points(&self) -> Vec<P> {
        match self {
            EntityGeometry::Point(p) => vec![p.point.clone()],
            EntityGeometry::Line(l) => vec![l.start.clone(), l.end.clone()],
            EntityGeometry::Circle(c) => vec![c.center.clone()],
            EntityGeometry::Arc(a) => vec![a.center.clone(), a.start.clone(), a.mid.clone(), a.end.clone()],
        }
    }

    /// The start and end point of a line or an arc; empty for a circle (closed) and a point entity.
    pub fn ends(&self) -> Option<(P, P)> {
        match self {
            EntityGeometry::Line(l) => Some((l.start.clone(), l.end.clone())),
            EntityGeometry::Arc(a) => Some((a.start.clone(), a.end.clone())),
            EntityGeometry::Point(_) | EntityGeometry::Circle(_) => None,
        }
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
    /// True if two points that must differ for the kind are the same: the ends of a line, or any two of centre,
    /// start, mid and end of an arc.
    pub fn is_degenerate(&self) -> bool {
        match self {
            EntityGeometry::Point(_) | EntityGeometry::Circle(_) => false,
            EntityGeometry::Line(l) => l.start == l.end,
            EntityGeometry::Arc(a) => {
                let p = [&a.center, &a.start, &a.mid, &a.end];
                (0..p.len()).any(|i| (i + 1..p.len()).any(|j| p[i] == p[j]))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
