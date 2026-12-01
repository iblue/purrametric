//! The bridge: a spline by control points that joins two ends of curves with a continuity and a tension at each.
//!
//! An end of continuity Gk sets k + 1 control points, its end point and k more along the derivatives of the curve it
//! continues there, so the bridge has (k₀ + 1) + (k₁ + 1) control points and the degree k₀ + k₁ + 1, one Bézier span:
//! G0/G0 a line, G1/G1 a cubic, G2/G2 a quintic, G3/G3 one of degree 7. The control points of an end come from the
//! derivatives the bridge must have there to continue its curve: its tangent T, its curvature vector K and the change
//! of that X₃ (by arc length, running from the end into the bridge), at the speed v = n·a of a Bézier span of degree n
//! whose first leg is a long (with v′ = v″ = 0): Q₁ = Q₀ + a·T, Q₂ = Q₀ + 2a·T + n·a² / (n − 1) · K,
//! Q₃ = Q₀ − 3Q₁ + 3Q₂ + v³ / (n (n − 1)(n − 2)) · X₃. The leg a is the tension times the chord between the ends over
//! the degree, so that a tension of 1 spreads the control points of a straight bridge evenly along its chord.
//!
//! The bridge is held by constraints of the sketch, which it follows on every solve: its end points are those of the
//! curves; per end of G1 or more the constraint of its level with the curve (`Tangent`, `CurvatureContinuous`, `G3`)
//! and its tension as the length of the first leg over the chord in as many parts as its degree (`DistanceRatio`).

use pm_geometry::{Continuity, CurveEval};
use pm_naming::{Name, Token};
use pm_numerics::Vec3;

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::curve::beyond_resolution;
use crate::entity::{ControlPointSplineEntity, EntityGeometry};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// One end of a bridge (see the module).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BridgeEnd<E, P> {
    /// The curve the bridge continues there.
    pub curve: E,
    /// The end point of the curve the bridge starts at.
    pub end: P,
    /// The continuity of the bridge with the curve there.
    pub continuity: Continuity,
    /// The tension of an end of G1 or more: its first leg over the chord between the ends of the bridge, times its
    /// degree; above 0. A G0 end takes none.
    pub tension: f64,
}

impl Sketch {
    /// Builds a bridge between the two ends `ends` (see the module): its new control points, the spline with its
    /// control polygon, and per end of G1 or more the constraint of its continuity and that of its tension. Returns the
    /// name of the spline, then of its new points, of its legs and of its constraints.
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] for a tension not above 0 and finite; [`SketchError::NotOnEntity`] for a point that
    /// is no end of its curve; [`SketchError::WrongEntityKind`] for a curve without a curve where it was solved, or one
    /// that does not take the continuity asked (as the constraint checks it); [`SketchError::Degenerate`] with the name
    /// the bridge would have where its ends coincide or a curve does not run on at its end.
    pub(crate) fn bridge(&mut self, ends: [BridgeEnd<EntityId, SketchPointId>; 2]) -> Result<Vec<Name>, SketchError> {
        if ends.iter().any(|end| !ValueRange::Positive.contains(end.tension)) {
            return Err(SketchError::OutOfRange(ValueRange::Positive));
        }
        // The name the bridge would have, for a refusal: the edit is then undone with its counters.
        let refused = |s: &mut Sketch| SketchError::Degenerate(s.new_entity_name(Token::ControlPointSpline));
        let [j0, j1] = ends.map(|end| self.point(end.end).position);
        let chord = j0.dist(j1);
        if !beyond_resolution(chord) {
            return Err(refused(self));
        }
        let degree = ends[0].continuity.order() + ends[1].continuity.order() + 1;
        let mut set: [Vec<Vec3>; 2] = [Vec::new(), Vec::new()];
        for (k, end) in ends.iter().enumerate() {
            let Some(jet) = self.continued(end)? else {
                return Err(refused(self));
            };
            set[k] = bridge_points(self.point(end.end).position, jet, end, chord, degree);
        }
        // The control points: the first end, the points it sets, those the other sets in the order of the spline, the
        // other end.
        let mut names = Vec::new();
        let mut points = vec![ends[0].end];
        let mut legs = [ends[0].end, ends[1].end];
        for (k, positions) in set.iter().enumerate() {
            let mut made: Vec<SketchPointId> = positions
                .iter()
                .skip(1)
                .map(|&at| {
                    let (point, point_name) = self.insert_point(at);
                    names.push(point_name);
                    point
                })
                .collect();
            if let Some(&first) = made.first() {
                legs[k] = first;
            }
            if k == 1 {
                made.reverse();
            }
            points.extend(made);
        }
        points.push(ends[1].end);
        let spline = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree,
            closed: false,
            knots: None,
        });
        let mut made = self.add_checked_entity(spline, false)?;
        let id = self.entity_id(&made[0])?;
        for (k, end) in ends.iter().enumerate() {
            let level = match end.continuity {
                Continuity::G0 => continue,
                Continuity::G1 => GeometricConstraint::Tangent {
                    curve_a: id,
                    curve_b: end.curve,
                },
                Continuity::G2 => GeometricConstraint::CurvatureContinuous {
                    curve_a: id,
                    curve_b: end.curve,
                },
                Continuity::G3 => GeometricConstraint::G3 {
                    curve_a: id,
                    curve_b: end.curve,
                },
            };
            let tension = ValueConstraint::DistanceRatio {
                a: end.end,
                b: legs[k],
                c: ends[0].end,
                d: ends[1].end,
                parts: u32::try_from(degree).expect("the degree of a bridge is at most 7"),
                value: end.tension,
            };
            for constraint in [Constraint::Geometric(level), Constraint::Value(tension)] {
                self.check_constraint(&constraint)?;
                made.push(self.insert_constraint(constraint).1);
            }
        }
        // The spline, its points, its legs and its constraints.
        let spline_name = made.remove(0);
        let mut all = vec![spline_name];
        all.extend(names);
        all.extend(made);
        Ok(all)
    }

    /// The derivatives of the curve of `end` at its end point there, by arc length, running from that end into the
    /// curve: its tangent, its curvature vector and the change of that; none where the curve does not run on there.
    ///
    /// # Errors
    /// As [`Sketch::bridge`]: [`SketchError::NotOnEntity`] and [`SketchError::WrongEntityKind`].
    fn continued(&self, end: &BridgeEnd<EntityId, SketchPointId>) -> Result<Option<[Vec3; 3]>, SketchError> {
        let e = self.entity(end.curve);
        let not_on = || SketchError::NotOnEntity {
            point: self.point(end.end).name.clone(),
            entity: e.name.clone(),
        };
        let (first, last) = e.geometry.ends().ok_or_else(not_on)?;
        if end.end != first && end.end != last {
            return Err(not_on());
        }
        let curve = self
            .entity_curve(end.curve)?
            .ok_or_else(|| SketchError::WrongEntityKind(e.name.clone()))?;
        let (t, sign) = if end.end == first {
            (curve.t0, 1.0)
        } else {
            (curve.t1, -1.0)
        };
        let d = curve.curve.derivatives(t, 3);
        let (c1, c2, c3) = (d.at(1) * sign, d.at(2), d.at(3) * sign);
        let v = c1.length();
        if !beyond_resolution(v) {
            return Ok(None);
        }
        // With the speed v = |c₁|, its changes v′ and v″, and x‴ = v″T + 3vv′K + v³X₃.
        let t_unit = c1 * (1.0 / v);
        let v1 = c1.dot(c2) / v;
        let k = (c2 - t_unit * v1) * (1.0 / (v * v));
        let v2 = (c2.dot(c2) + c1.dot(c3)) / v - v1 * v1 / v;
        let x3 = (c3 - t_unit * v2 - k * (3.0 * v * v1)) * (1.0 / (v * v * v));
        Ok(Some([t_unit, k, x3]))
    }
}

/// The control points an end of a bridge of `degree` sets (see the module), from the end point `at` on: as many as its
/// continuity has orders and one; `jet` the derivatives of its curve there running into that curve, which the bridge
/// continues backwards (its tangent and the change of its curvature vector turned, its curvature vector the same).
fn bridge_points(
    at: Vec3,
    [t, k, x3]: [Vec3; 3],
    end: &BridgeEnd<EntityId, SketchPointId>,
    chord: f64,
    degree: usize,
) -> Vec<Vec3> {
    let n = degree as f64;
    let a = end.tension * chord / n;
    let (t, x3) = (t * -1.0, x3 * -1.0);
    let q1 = at + t * a;
    let mut points = vec![at, q1];
    if end.continuity.order() >= 2 {
        points.push(at + t * (2.0 * a) + k * (n * a * a / (n - 1.0)));
    }
    if end.continuity.order() >= 3 {
        let v = n * a;
        let q2 = points[2];
        points.push(at - q1 * 3.0 + q2 * 3.0 + x3 * (v * v * v / (n * (n - 1.0) * (n - 2.0))));
    }
    points.truncate(end.continuity.order() + 1);
    points
}
