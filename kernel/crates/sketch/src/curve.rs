//! The entities as curves of the geometry, for regions, profiles, trimming and drawing.
//!
//! | Entity | Curve | Range and direction |
//! |---|---|---|
//! | line | `Line` from `start` along (end − start) / \|end − start\| | [0, \|end − start\|] |
//! | circle | `Circle` around `center`, frame with z and x those of the sketch | [0, 2π], counterclockwise: the inside lies to the left |
//! | arc | `Circle` around `center` with radius \|start − center\|, x towards start, z = +z of the sketch if start → mid → end turns counterclockwise, otherwise −z | [0, φ], φ the angle from start to end about that z, in (0, 2π) |
//!
//! A circle of a sketch always runs counterclockwise, however it was drawn, so the side of a region at a circle is
//! unique.

use std::f64::consts::TAU;

use pm_geometry::{Circle, Curve, Frame, Line};
use pm_numerics::{LINEAR_RESOLUTION, Vec3, atan2};

use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// An entity as a curve of the geometry, in the coordinates of the sketch (z = 0), running in the direction of the
/// entity; the side of a region refers to this direction.
///
/// Invariant: t0 < t1; for a closed entity t1 − t0 is the period, and `start` and `end` are empty; otherwise
/// `start` is the point of the entity at t0 and `end` the one at t1, within the sketch resolution. Established by
/// [`Sketch::entity_curve`].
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

impl Sketch {
    /// The entity as a curve of the geometry, by the table of the module. Empty for a point entity.
    ///
    /// # Preconditions
    /// The entity exists in this sketch.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] if the entity gives no valid curve at its solved position: a line or a radius not
    /// above the linear resolution, an arc whose start, mid and end lie on a straight line or whose length is not
    /// above the linear resolution.
    ///
    /// # Cost
    /// O(1), a few square roots and one arc tangent.
    pub fn entity_curve(&self, entity: EntityId) -> Result<Option<EntityCurve>, SketchError> {
        let e = self.entity(entity);
        let degenerate = || SketchError::Degenerate(e.name.clone());
        let at = |p: SketchPointId| self.point(p).position;
        match &e.geometry {
            EntityGeometry::Point(_) => Ok(None),
            EntityGeometry::Line(l) => {
                let (s, en) = (at(l.start), at(l.end));
                let length = s.dist(en);
                if length <= LINEAR_RESOLUTION {
                    return Err(degenerate());
                }
                let direction = (en - s) * (1.0 / length);
                Ok(Some(EntityCurve {
                    curve: Curve::Line(Line::new(s, direction)),
                    t0: 0.0,
                    t1: length,
                    closed: false,
                    start: Some(l.start),
                    end: Some(l.end),
                }))
            }
            EntityGeometry::Circle(c) => {
                if c.radius <= LINEAR_RESOLUTION {
                    return Err(degenerate());
                }
                let frame = Frame::new(at(c.center), Vec3::Z, Vec3::X).expect("x is not parallel to z");
                Ok(Some(EntityCurve {
                    curve: Curve::Circle(Circle::new(frame, c.radius)),
                    t0: 0.0,
                    t1: TAU,
                    closed: true,
                    start: None,
                    end: None,
                }))
            }
            EntityGeometry::Arc(a) => {
                let (c, s, m, en) = (at(a.center), at(a.start), at(a.mid), at(a.end));
                let radius = s.dist(c);
                let turn = (m - s).cross(en - m).z;
                if radius <= LINEAR_RESOLUTION || turn == 0.0 {
                    return Err(degenerate());
                }
                let z = if turn > 0.0 { Vec3::Z } else { -Vec3::Z };
                let frame = Frame::new(c, z, s - c).expect("the start of an arc lies off its centre");
                let local = frame.local(en);
                let mut phi = atan2(local.y, local.x);
                if phi <= 0.0 {
                    phi += TAU;
                }
                if radius * phi <= LINEAR_RESOLUTION {
                    return Err(degenerate());
                }
                Ok(Some(EntityCurve {
                    curve: Curve::Circle(Circle::new(frame, radius)),
                    t0: 0.0,
                    t1: phi,
                    closed: false,
                    start: Some(a.start),
                    end: Some(a.end),
                }))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use pm_geometry::CurveEval;

    use super::*;
    use crate::test_support::{arc, circle, empty, line, point};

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
    fn short_entities_are_degenerate() {
        let mut s = empty();
        let a = point(&mut s, 0.0, 0.0);
        let b = point(&mut s, 0.0, LINEAR_RESOLUTION / 2.0);
        let l = line(&mut s, a, b);
        let name = s.entity(l).name.clone();
        assert_eq!(s.entity_curve(l), Err(SketchError::Degenerate(name)));
    }
}
