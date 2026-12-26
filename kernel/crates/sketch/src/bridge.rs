//! The bridge, and the start a continuity gives its spline (principles 4 and 10 of the space curves).
//!
//! A spline that continues a curve at its end gets the points the continuity sets from the derivatives its end must
//! have there: C′ = v·T, C″ = v²·K, C‴ = v³·X₃, with T, K and X₃ the tangent, the curvature vector and its change by
//! arc length of the curve it continues, turned to run into the spline (T and X₃ change their sign, K stays), at the
//! speed v of the spline there, plus any vector along T from the second derivative on: how the speed changes says
//! nothing about the shape. Through the weights of its basis at that end the k-th derivative is a sum of its first
//! k + 1 points, solved one after the other for P₁ … P_k ([`continuing_points`]).
//!
//! The bridge is one Bézier span: an end of continuity Gk sets k + 1 control points, so the bridge has
//! (k₀ + 1) + (k₁ + 1) control points and the degree k₀ + k₁ + 1 (G0/G0 a line, G1/G1 a cubic, G2/G2 a quintic,
//! G3/G3 one of degree 7). It takes its speed from its tension, v = tension · chord, so that its first leg is the
//! tension times the chord over the degree and a tension of 1 spreads the control points of a straight bridge evenly;
//! the speed does not change at its ends, v′ = v″ = 0.
//! It touches a curve at an end point or inside it; inside, at the point nearest to where the user pointed, held there
//! at its fraction of the range (`CurveFraction`), it leaves towards the other contact, against it when flipped.
//!
//! The bridge is held by constraints of the sketch, which it follows on every solve: its ends on the curves, per end of
//! G1 or more the constraint of its level with the curve (`Tangent`, `CurvatureContinuous`, `G3`) and its tension as
//! the length of the first leg over the chord in as many parts as its degree (`DistanceRatio`). A spline through points
//! takes part by the leg of its end, as in every relation of direction, so with G0 and G1. A continuity added to
//! a spline by control points starts the spline the same way, with the legs of its control polygon as long as they are
//! ([`Sketch::start_continuity`]), so that the solve begins on the smooth continuation and not on the cusp that
//! tangency alone cannot tell from it, and a spline that is smooth there already stays as it is.

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{Continuity, CurveEval, KnotVector};
use pm_naming::{Name, Token};
use pm_numerics::{
    ANGULAR_RESOLUTION, Comparison, LINEAR_RESOLUTION, Vec3, compare_with_tolerance, equal_exact, larger_exact,
    smaller_exact, sqrt,
};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint, ValueRange};
use crate::curve::{EntityCurve, beyond_resolution};
use crate::cut::same_place;
use crate::entity::{ControlPointSplineEntity, EntityGeometry};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::system::sign_of;

/// How often the bent legs of a control polygon are shortened at most for the curvature it is to have at its end
/// ([`bent_polygon`]): once for a G2, whose part across goes with the square of their lengths, a few times for a G3.
const SHORTENINGS: usize = 6;

/// The sine and the cosine of the angle by which a control polygon that is bent at an end turns at most at each of the
/// points that are placed ([`bent_polygon`]), 45°: the polygon of a cubic along a quarter of a circle has corners of
/// that size, and around a right angle at one corner a spline runs as in a hook.
const CORNER: f64 = std::f64::consts::FRAC_1_SQRT_2;

/// Where a bridge touches a curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BridgeContact<P> {
    /// At an end point of the curve.
    End(P),
    /// Inside the curve, at its point nearest to `near` (in the sketch's coordinates, taken into the plane of a planar
    /// sketch), which a `CurveFraction` holds there; the bridge leaves towards the other contact, against it if `flip`.
    /// A place within the linear resolution of an end of the curve is that end.
    Near {
        /// Where the user pointed.
        near: Vec3,
        /// Whether the bridge leaves against the other contact.
        flip: bool,
    },
}

/// One end of a bridge (see the module).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BridgeEnd<E, P> {
    /// The curve the bridge continues there.
    pub curve: E,
    /// Where it touches the curve.
    pub contact: BridgeContact<P>,
    /// The continuity of the bridge with the curve there.
    pub continuity: Continuity,
    /// The tension of an end of G1 or more: its first leg over the chord between the ends of the bridge, times its
    /// degree; above 0. A G0 end takes none.
    pub tension: f64,
}

/// A contact of a bridge found on its curve.
struct Touch {
    /// The place.
    at: Vec3,
    /// The parameter of the curve there.
    t: f64,
    /// The end point of the curve there, if the contact is an end.
    end: Option<SketchPointId>,
    /// The fraction of the range of the curve there, for a contact inside it.
    fraction: f64,
    /// The sense into the curve at an end (1 at its start, −1 at its end); inside it, the flip asked.
    sense: f64,
    /// Whether the bridge leaves against the other contact (inside a curve only).
    flip: bool,
}

impl Sketch {
    /// Builds a bridge between the two ends `ends` (see the module): its new points (the contacts inside curves, then
    /// its control points), the spline with its control polygon, and per end the constraint that holds a contact inside
    /// its curve, and of G1 or more the constraint of its continuity and that of its tension. Returns the name of the
    /// spline, then of its new points, of its legs and of its constraints, then of the handles and legs shown at the
    /// ends of splines through points.
    ///
    /// # Errors
    /// [`SketchError::OutOfRange`] for a tension not above 0 and finite; [`SketchError::NotOnEntity`] for a point that
    /// is no end of its curve; [`SketchError::WrongEntityKind`] for a curve without a curve where it was solved, a
    /// contact inside a curve that holds no point at a fraction, or a curve that does not take the continuity asked (as
    /// the constraint checks it); [`SketchError::OnlyTangent`] for more than G1 with a spline through points;
    /// [`SketchError::MeetsTwice`] with a curve that has both contacts, for more than G1 at one that no constraint can
    /// name ([`Sketch::joined_at`]); [`SketchError::Degenerate`] with the name the bridge would have where its contacts
    /// coincide or a curve does not run on at its contact; those of [`Sketch::leg_at`].
    pub(crate) fn bridge(&mut self, ends: [BridgeEnd<EntityId, SketchPointId>; 2]) -> Result<Vec<Name>, SketchError> {
        if ends.iter().any(|end| !ValueRange::Positive.contains(end.tension)) {
            return Err(SketchError::OutOfRange(ValueRange::Positive));
        }
        // The name the bridge would have, for a refusal: the edit is then undone with its counters.
        let refused = |s: &mut Sketch| SketchError::Degenerate(s.new_entity_name(Token::ControlPointSpline));
        let touches = [self.touch(&ends[0])?, self.touch(&ends[1])?];
        let chord = touches[0].at.dist(touches[1].at);
        if !beyond_resolution(chord) {
            return Err(refused(self));
        }
        let degree = ends[0].continuity.order() + ends[1].continuity.order() + 1;
        let bezier = KnotVector::new(degree, [vec![0.0; degree + 1], vec![1.0; degree + 1]].concat(), false)
            .expect("a Bézier span of a degree of at most 7 has valid knots");
        let mut set: [Vec<Vec3>; 2] = [Vec::new(), Vec::new()];
        for k in 0..2 {
            let (touch, other) = (&touches[k], touches[1 - k].at);
            let curve = self.contact_curve(ends[k].curve)?;
            // Inside a curve the bridge leaves towards the other contact, so the curve runs away from it.
            let sense = match touch.end {
                Some(_) => touch.sense,
                None => {
                    let forward = curve.curve.derivative(touch.t);
                    let away = -sign_of(forward.dot(other - touch.at));
                    if touch.flip { -away } else { away }
                }
            };
            let order = ends[k].continuity.order();
            let Some(jet) = arc_length_jet(&curve, touch.t, sense).map(continued) else {
                return Err(refused(self));
            };
            let weights = end_basis(&bezier, k == 0);
            let speed = ends[k].tension * chord;
            set[k] = continuing_points(touch.at, jet, speed, &weights, order, |_, leg| leg.dot(jet[0]));
        }
        // The contacts: the end points of the curves, or new points inside them.
        let mut names = Vec::new();
        let mut placed = Vec::with_capacity(touches.len());
        for touch in &touches {
            placed.push(match touch.end {
                Some(end) => end,
                None => {
                    let (point, name) = self.insert_point(touch.at);
                    names.push(name);
                    point
                }
            });
        }
        let contacts = [placed[0], placed[1]];
        // The control points: the first contact, the points it sets, those the other sets in the order of the
        // spline, the other contact.
        let mut points = vec![contacts[0]];
        let mut legs = contacts;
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
        points.push(contacts[1]);
        if self.runs_from_its_second_contact(&ends, contacts) {
            points.reverse();
        }
        let spline = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree,
            closed: false,
            knots: None,
        });
        let mut made = self.add_checked_entity(spline, false)?;
        let id = self.entity_id(&made[0])?;
        let mut shown = Vec::new();
        for (k, end) in ends.iter().enumerate() {
            let mut hold = |sketch: &mut Sketch, constraint: Constraint<SketchPointId, EntityId>| {
                sketch.check_constraint(&constraint)?;
                made.push(sketch.insert_constraint(constraint).1);
                Ok::<(), SketchError>(())
            };
            if touches[k].end.is_none() {
                let at_fraction = ValueConstraint::CurveFraction {
                    point: contacts[k],
                    curve: end.curve,
                    value: touches[k].fraction,
                };
                hold(self, Constraint::Value(at_fraction))?;
            }
            let partner = match end.continuity {
                Continuity::G0 => continue,
                Continuity::G1 => {
                    let (partner, names) = self.leg_at(end.curve, contacts[k])?;
                    shown.extend(names);
                    partner
                }
                Continuity::G2 | Continuity::G3 => end.curve,
            };
            let level = self
                .joined_at([id, partner], [contacts[k], legs[k]], end.continuity)
                .ok_or_else(|| SketchError::MeetsTwice(self.entity(end.curve).name.clone()))?;
            hold(self, Constraint::Geometric(level))?;
            let tension = ValueConstraint::DistanceRatio {
                a: contacts[k],
                b: legs[k],
                c: contacts[0],
                d: contacts[1],
                parts: u32::try_from(degree).expect("the degree of a bridge is at most 7"),
                value: end.tension,
            };
            hold(self, Constraint::Value(tension))?;
        }
        // The spline, its points, its legs and its constraints.
        let spline_name = made.remove(0);
        let mut all = vec![spline_name];
        all.extend(names);
        all.extend(made);
        all.extend(shown);
        Ok(all)
    }

    /// Whether a bridge between the contacts `contacts` has to run from the second to the first, so that the constraint
    /// of a G2 or G3 can name its contact ([`Sketch::joined_at`]) with a curve that ends at both: it can where the
    /// bridge or that curve starts there. From the first to the second where both ways do or neither does.
    fn runs_from_its_second_contact(
        &self,
        ends: &[BridgeEnd<EntityId, SketchPointId>; 2],
        contacts: [SketchPointId; 2],
    ) -> bool {
        let names_all = |first: usize| {
            ends.iter().enumerate().all(|(k, end)| {
                let runs_to_it = self.entity(end.curve).geometry.ends() == Some((contacts[1 - k], contacts[k]));
                k == first || end.continuity.order() < 2 || !runs_to_it
            })
        };
        !names_all(0) && names_all(1)
    }

    /// The constraint that holds the bridge `bridge` and the curve `partner` at the contact `joint` with the continuity
    /// `level`. It names two curves and holds them at their common point ([`Sketch::common_point`]), of two shared ends
    /// the first along the curve it names first. So the curves are named in the order that gives the contact; where
    /// neither does, a G1 holds the leg of the bridge there instead, which has no other point on the partner.
    ///
    /// # Parameters
    /// - `next`: the control point of the bridge after the contact.
    ///
    /// # Returns
    /// None for a G2 or a G3 whose contact neither order gives.
    ///
    /// # Preconditions
    /// `level` is G1 or more; a contact inside the partner is held there; the bridge has its legs.
    ///
    /// # Cost
    /// That of [`Sketch::common_point`].
    fn joined_at(
        &self,
        [bridge, partner]: [EntityId; 2],
        [joint, next]: [SketchPointId; 2],
        level: Continuity,
    ) -> Option<GeometricConstraint<SketchPointId, EntityId>> {
        let told = [[bridge, partner], [partner, bridge]]
            .into_iter()
            .find(|&[a, b]| self.common_point(a, b) == Some(joint));
        match level {
            Continuity::G0 => unreachable!("a G0 holds the contact alone"),
            Continuity::G1 => {
                let by_leg = || [self.leg([joint, next]).expect("a bridge has its legs"), partner];
                let [curve_a, curve_b] = told.unwrap_or_else(by_leg);
                Some(GeometricConstraint::Tangent { curve_a, curve_b })
            }
            Continuity::G2 => {
                told.map(|[curve_a, curve_b]| GeometricConstraint::CurvatureContinuous { curve_a, curve_b })
            }
            Continuity::G3 => told.map(|[curve_a, curve_b]| GeometricConstraint::G3 { curve_a, curve_b }),
        }
    }

    /// Starts the spline of a continuity about to be added (principle 10): where `constraint` is a tangency, G2 or G3
    /// with a spline by control points that ends at the common point, the points of that spline the continuity sets,
    /// its first k after that end (of the first of the constraint where both are), go where the derivatives of the
    /// other curve put them with the first k legs of the control polygon as long as they are ([`bent_polygon`]):
    /// the polygon is bent into the direction asked for, as the leg of a spline through points is turned into it. So a
    /// spline that continues the other curve already stays as it is. A point a derivation or the origin holds stays, as
    /// does the other end of the spline; nothing happens for any other constraint, or where a curve has no curve or
    /// does not run on there.
    ///
    /// A continuity of order k sets k points after the end. Where the spline has fewer than k besides its two ends, or
    /// a degree below k, those would reach its other end or be too few: its degree is raised first, the curve the
    /// same ([`Sketch::raise_spline_degree`]), until they are not, or no higher degree is left.
    ///
    /// # Returns
    /// The names of the points and legs a raise of the degree made, in that order per raise; empty without a raise.
    ///
    /// # Preconditions
    /// The constraint passed [`Sketch::check_constraint`].
    pub(crate) fn start_continuity(&mut self, constraint: &Constraint<SketchPointId, EntityId>) -> Vec<Name> {
        let Some(([a, b], order)) = constraint.smooth_joint() else {
            return Vec::new();
        };
        let Some(joint) = self.common_point(a, b) else {
            return Vec::new();
        };
        let ends_there = |&(spline, _): &(EntityId, EntityId)| match &self.entity(spline).geometry {
            geometry @ EntityGeometry::ControlPointSpline(_) => geometry.ends_at(&joint),
            _ => false,
        };
        let Some((spline, partner)) = [(a, b), (b, a)].into_iter().find(ends_there) else {
            return Vec::new();
        };
        let placed = |s: &Sketch| match &s.entity(spline).geometry {
            EntityGeometry::ControlPointSpline(c) => order.min(c.degree).min(c.points.len().saturating_sub(2)),
            _ => unreachable!("the spline of a continuity is one by control points"),
        };
        let mut raised = Vec::new();
        while placed(self) < order {
            // A raise keeps the ends of the spline, the joint among them.
            match self.raise_spline_degree(spline) {
                Ok(names) => raised.extend(names),
                Err(_) => break,
            }
        }
        let legs = self.legs_from(spline, joint);
        if let Some(leaving) = self.leaves_its_end(spline, joint) {
            self.run_on([spline, partner], joint, order, leaving, &legs);
        }
        raised
    }

    /// The legs of the control polygon of `spline` from its end `joint` on, each from a point to the next.
    ///
    /// # Preconditions
    /// `spline` is an open spline by control points that ends at `joint`.
    ///
    /// # Cost
    /// O(control points).
    pub(crate) fn legs_from(&self, spline: EntityId, joint: SketchPointId) -> Vec<Vec3> {
        let polygon = self.control_points_from(spline, joint);
        let legs = polygon.windows(2);
        legs.map(|leg| self.point(leg[1]).position - self.point(leg[0]).position)
            .collect()
    }

    /// The control points of `spline` from its end `joint` on. Preconditions as [`Sketch::legs_from`].
    pub(crate) fn control_points_from(&self, spline: EntityId, joint: SketchPointId) -> Vec<SketchPointId> {
        let mut points = self.entity(spline).geometry.points();
        if points[0] != joint {
            points.reverse();
        }
        points
    }

    /// The derivative of `spline` at its end `joint`, running into it; none where it has no curve.
    fn leaves_its_end(&self, spline: EntityId, joint: SketchPointId) -> Option<Vec3> {
        let own = self.entity_curve(spline).ok().flatten()?;
        Some(match own.start == Some(joint) {
            true => own.curve.derivative(own.t0),
            false => -own.curve.derivative(own.t1),
        })
    }

    /// Bends the end `joint` of the spline by control points `spline` so that it runs on from the curve `partner` with
    /// a continuity of order `order`: its first `order` points after that end go where the derivatives of the other
    /// curve put them ([`bent_polygon`]), as many as the spline has besides its two ends. A point that is held stays.
    ///
    /// # Parameters
    /// - `leaving`: a direction on the side to which the spline is to leave a partner that does not end at `joint`; one
    ///   that ends there is run on from.
    /// - `legs`: the legs of the control polygon from that end on as they lie before the bend, which keeps their
    ///   lengths.
    ///
    /// # Returns
    /// Those points; empty where the partner has no curve or does not run on there.
    ///
    /// # Preconditions
    /// `spline` is an open one that ends at `joint`, which lies on `partner`; `legs` has a length per leg.
    ///
    /// # Cost
    /// The curve of the partner, and O(degree²) for the basis of the spline at that end.
    pub(crate) fn run_on(
        &mut self,
        [spline, partner]: [EntityId; 2],
        joint: SketchPointId,
        order: usize,
        leaving: Vec3,
        legs: &[Vec3],
    ) -> Vec<SketchPointId> {
        let EntityGeometry::ControlPointSpline(entity) = &self.entity(spline).geometry else {
            unreachable!("the spline of a continuity is one by control points")
        };
        let Some(jet) = self.running_on(partner, joint, leaving) else {
            return Vec::new();
        };
        let knots = entity
            .knot_vector()
            .expect("a spline of a sketch has valid knots, as its entity is checked");
        let weights = end_basis(&knots, entity.points[0] == joint);
        // The other end of the spline stays where it is: it is the joint of its own other end.
        let k = order.min(entity.degree).min(entity.points.len().saturating_sub(2));
        let positions = bent_polygon(self.point(joint).position, jet, legs, &weights, k);
        let polygon = self.control_points_from(spline, joint);
        let bent: Vec<SketchPointId> = polygon.into_iter().skip(1).take(k).collect();
        for (&point, position) in bent.iter().zip(positions.into_iter().skip(1)) {
            if !self.is_held(point) {
                self.set_position(point, position);
            }
        }
        bent
    }

    /// The jet at `joint` of a curve that runs on from `partner` there: its tangent, its curvature vector and the change
    /// of that by the length, as those of `partner` ([`arc_length_jet`]) go on.
    ///
    /// # Parameters
    /// - `leaving`: a direction on the side to which the curve is to leave a partner that does not end at `joint`; one
    ///   that ends there is run on from.
    ///
    /// # Returns
    /// None where the partner has no curve, or neither ends at `joint` nor has it at a fraction of its range.
    pub(crate) fn running_on(&self, partner: EntityId, joint: SketchPointId, leaving: Vec3) -> Option<[Vec3; 3]> {
        let other = self.entity_curve(partner).ok().flatten()?;
        let (t, sense) = match other.start.zip(other.end) {
            Some((start, _)) if start == joint => (other.t0, 1.0),
            Some((_, end)) if end == joint => (other.t1, -1.0),
            _ => {
                let t = other.t0 + self.fraction_of(joint, partner)? * (other.t1 - other.t0);
                // The other curve runs to the side opposite the one that leaves it.
                (t, -sign_of(other.curve.derivative(t).dot(leaving)))
            }
        };
        arc_length_jet(&other, t, sense).map(continued)
    }

    /// The fraction at which a `CurveFraction` holds `point` on `curve`, if one does.
    pub(crate) fn fraction_of(&self, point: SketchPointId, curve: EntityId) -> Option<f64> {
        self.constraints().find_map(|(_, c)| match c.constraint {
            Constraint::Value(ValueConstraint::CurveFraction {
                point: p,
                curve: e,
                value,
            }) if p == point && e == curve => Some(value),
            _ => None,
        })
    }

    /// The curve of an entity a bridge touches.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for one without a curve where it was solved.
    fn contact_curve(&self, curve: EntityId) -> Result<EntityCurve, SketchError> {
        self.entity_curve(curve)?
            .ok_or_else(|| SketchError::WrongEntityKind(self.entity(curve).name.clone()))
    }

    /// Where the end `end` of a bridge touches its curve; the sense into the curve at an end, the flip inside it.
    ///
    /// # Errors
    /// As [`Sketch::bridge`]: [`SketchError::NotOnEntity`] for a point that is no end of the curve,
    /// [`SketchError::WrongEntityKind`] for a curve without a curve, or with a contact inside it where it holds no
    /// point at a fraction (a curve without ends, a spline through points).
    fn touch(&self, end: &BridgeEnd<EntityId, SketchPointId>) -> Result<Touch, SketchError> {
        let e = self.entity(end.curve);
        let curve = self.contact_curve(end.curve)?;
        let at_end = |point: SketchPointId| -> Result<Touch, SketchError> {
            let not_on = || SketchError::NotOnEntity {
                point: self.point(point).name.clone(),
                entity: e.name.clone(),
            };
            let (first, last) = e.geometry.ends().ok_or_else(not_on)?;
            let (t, sense) = if point == first {
                (curve.t0, 1.0)
            } else if point == last {
                (curve.t1, -1.0)
            } else {
                return Err(not_on());
            };
            Ok(Touch {
                at: self.point(point).position,
                t,
                end: Some(point),
                fraction: 0.0,
                sense,
                flip: false,
            })
        };
        match end.contact {
            BridgeContact::End(point) => at_end(point),
            BridgeContact::Near { near, flip } => {
                let (t, _) = curve.curve.project(self.placed(near), curve.t0, curve.t1);
                if let Some((first, last)) = e.geometry.ends() {
                    if same_place(&curve, t, curve.t0) {
                        return at_end(first);
                    }
                    if same_place(&curve, t, curve.t1) {
                        return at_end(last);
                    }
                }
                let takes = match &e.geometry {
                    EntityGeometry::Line(_) | EntityGeometry::Arc(_) => true,
                    EntityGeometry::ControlPointSpline(s) => !s.closed,
                    EntityGeometry::FixedCurve(f) => f.ends.is_some(),
                    _ => false,
                };
                if !takes {
                    return Err(SketchError::WrongEntityKind(e.name.clone()));
                }
                Ok(Touch {
                    at: curve.curve.eval(t),
                    t,
                    end: None,
                    fraction: (t - curve.t0) / (curve.t1 - curve.t0),
                    sense: 0.0,
                    flip,
                })
            }
        }
    }
}

/// The tangent, the curvature vector and its change by arc length of `curve` at its parameter `t`, running along it
/// (`sense` 1) or against it (−1); none where its derivative vanishes within the linear resolution.
fn arc_length_jet(curve: &EntityCurve, t: f64, sense: f64) -> Option<[Vec3; 3]> {
    let d = curve.curve.derivatives(t, 3);
    let (c1, c2, c3) = (d.at(1) * sense, d.at(2), d.at(3) * sense);
    let v = c1.length();
    if !beyond_resolution(v) {
        return None;
    }
    // With the speed v = |c₁|, its changes v′ and v″, and x‴ = v″T + 3vv′K + v³X₃.
    let t_unit = c1 * (1.0 / v);
    let v1 = c1.dot(c2) / v;
    let k = (c2 - t_unit * v1) * (1.0 / (v * v));
    let v2 = (c2.dot(c2) + c1.dot(c3)) / v - v1 * v1 / v;
    let x3 = (c3 - t_unit * v2 - k * (3.0 * v * v1)) * (1.0 / (v * v * v));
    Some([t_unit, k, x3])
}

/// The jet of a spline that continues a curve with the jet `jet` (running into that curve), running into the spline:
/// the tangent and the change of the curvature change their sign.
fn continued([t, k, x3]: [Vec3; 3]) -> [Vec3; 3] {
    [-t, k, -x3]
}

/// The weights of the basis at an end of an open curve over `knots`, per control point counted from that end: weight
/// k of point r is the k-th derivative (0 the value) of its basis function there, by the parameter running into the
/// curve.
fn end_basis(knots: &KnotVector, at_start: bool) -> Vec<[f64; 4]> {
    let (lo, hi) = knots.range();
    let basis = knots.basis(if at_start { lo } else { hi }, 3);
    let p = knots.degree();
    let sense = if at_start { 1.0 } else { -1.0 };
    (0..=p)
        .map(|r| {
            let i = if at_start { r } else { p - r };
            [
                basis.at(0, i),
                sense * basis.at(1, i),
                basis.at(2, i),
                sense * basis.at(3, i),
            ]
        })
        .collect()
}

/// The points P₀ = `at`, P₁ … P_k of a spline's end that has the jet `jet` there, running into the spline, at the speed
/// `speed`, through the weights of its basis there (`weights[r][j]`, derivative j of the function of the r-th point
/// from that end): at a clamped end the j-th derivative D_j takes the first j + 1 points, so
/// P_j = (D_j − Σ_{r<j} w_rj P_r) / w_jj. With T, K and X₃ of the jet and the speed v, D₁ = v·T, D₂ = v²·K + v′·T and
/// D₃ = v³·X₃ + 3v·v′·K + v″·T: from the second one on the point may lie anywhere along T.
///
/// # Parameters
/// - `ahead`: how far P_j runs ahead of P_{j−1} along T, from j and the vector from P_{j−1} to P_j for a speed that
///   does not change.
///
/// # Preconditions
/// `k` ≤ the degree of the spline (so w_jj is not 0) and ≤ 3.
///
/// # Cost
/// O(k²) and the vector of the points.
fn continuing_points(
    at: Vec3,
    [tangent, curvature, change]: [Vec3; 3],
    speed: f64,
    weights: &[[f64; 4]],
    k: usize,
    ahead: impl Fn(usize, Vec3) -> f64,
) -> Vec<Vec3> {
    let mut points = vec![at];
    // v′, which the place of P₂ along the tangent sets.
    let mut gain = 0.0;
    for j in 1..=k {
        let derivative = match j {
            1 => tangent * speed,
            2 => curvature * (speed * speed),
            _ => change * (speed * speed * speed) + curvature * (3.0 * speed * gain),
        };
        let known = (0..j).fold(Vec3::ZERO, |sum, r| sum + points[r] * weights[r][j]);
        let even = (derivative - known) * (1.0 / weights[j][j]);
        let leg = even - points[j - 1];
        let shift = match j {
            1 => 0.0,
            _ => ahead(j, leg) - leg.dot(tangent),
        };
        if j == 2 {
            gain = shift * weights[2][2];
        }
        points.push(even + tangent * shift);
    }
    points
}

/// [`continuing_points`] of a spline whose control polygon has the legs `legs` from that end on: each leg keeps its
/// length and runs ahead along the tangent as far as its part across it leaves. Where the curvature asks for a sharper
/// corner than [`CORNER`], and for more across than the leg lies to that side already, the first `k` legs are shortened
/// together until it does not, as the part across grows with the square of their lengths: a sharp bend stays at the
/// end, and neither throws the points behind it far off nor makes the spline run around a corner.
///
/// # Preconditions
/// Those of [`continuing_points`]; `legs` has at least `k` legs.
///
/// # Cost
/// That of [`continuing_points`], at most [`SHORTENINGS`] + 1 times.
fn bent_polygon(at: Vec3, jet: [Vec3; 3], legs: &[Vec3], weights: &[[f64; 4]], k: usize) -> Vec<Vec3> {
    let tangent = jet[0];
    let bent = |size: f64| {
        let ahead = |j: usize, leg: Vec3| {
            let across = leg.perpendicular_to(tangent);
            let left = larger_exact(
                size * size * legs[j - 1].dot(legs[j - 1]) - across.dot(across),
                0.0,
                "what the part across leaves of a squared length, and 0 where it leaves none; a tie changes nothing",
            );
            sqrt(left)
        };
        let speed = legs.first().map_or(0.0, |leg| size * leg.length() * weights[1][1]);
        continuing_points(at, jet, speed, weights, k, ahead)
    };
    // The share of the part across of leg j, asked for by `points`, that it has room for.
    let share_of = |points: &[Vec3], size: f64, j: usize| {
        let across = (points[j] - points[j - 1]).perpendicular_to(tangent);
        let (Some(side), Some(last)) = (across.normalized(), (points[j - 1] - points[j - 2]).normalized()) else {
            return 1.0;
        };
        // The sine of the angle to the tangent after the corner: 1 where that is more than a right one.
        let (sine, cosine) = (last.perpendicular_to(tangent).length(), last.dot(tangent));
        let corner = match compare_with_tolerance(sine, cosine, ANGULAR_RESOLUTION) {
            Comparison::Less => (sine + cosine) * CORNER,
            Comparison::Within | Comparison::Greater => 1.0,
        };
        let room = larger_exact(
            legs[j - 1].length() * corner,
            legs[j - 1].dot(side),
            "the room of a leg to a side and how far it lies there already; a tie changes nothing",
        ) * size;
        match compare_with_tolerance(across.length(), room, LINEAR_RESOLUTION) {
            Comparison::Less | Comparison::Within => 1.0,
            Comparison::Greater => room / across.length(),
        }
    };
    let mut size = 1.0;
    let mut points = bent(size);
    for _ in 0..SHORTENINGS {
        let share = (2..=k).map(|j| share_of(&points, size, j)).fold(1.0, |least, share| {
            smaller_exact(
                least,
                share,
                "shares of the legs of a polygon, the smallest of which is taken; a tie changes nothing",
            )
        });
        if equal_exact(&share, &1.0, "a share as set where every leg has room") {
            break;
        }
        size *= share;
        points = bent(size);
    }
    points
}
