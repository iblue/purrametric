//! Split, trim and extend: how an entity is cut into pieces and what becomes of its constraints.
//!
//! - **A piece is the entity of the same curve over a part of its range** ([`Sketch::piece`]): cutting decides which parts
//!   of a curve stay, whatever kind it is, and changes the shape of none.
//! - **The original is deleted, its pieces are new entities** named after it with a link `Piece` and a stored
//!   number, so references to faces from the original still find the faces from its pieces.
//! - **Every point a piece has stays.** The others (a trimmed end, the mid point of an arc, whose pieces get new mid
//!   points) are deleted like those of a deleted entity, unless they are needed as told below.
//! - **The pieces stay on the same carrier:** two pieces of a line get `Collinear`; two pieces of an arc or a circle
//!   share the centre point, and if they share no end point they get `EqualRadius`. In a spatial sketch the plane of an
//!   arc is that of its points, so two pieces also have to stay in one: they get `Tangent` at the end they share, else
//!   the start and the middle of the second lie on the first (`PointOnCurve`), which gives it the radius as well. Two
//!   pieces of a conic have a triangle each and stay `Tangent` where they meet.
//! - **Constraints on the carrier** (direction, radius, centre, distances to the straight line or circle, tangency
//!   anywhere, a point on the curve) go to the first piece; on the same carrier they mean the same for every piece. A
//!   piece of a conic can be so short that its points do not say any more where the conic runs at a point on it, and a
//!   piece of a spline says nothing beyond its ends ([`Sketch::tells_carrier_at`]): a point on the curve goes to the
//!   first piece that says where it runs there, and its constraint if none does.
//! - **Constraints at a common point** (tangency and continuity at the point the two curves have in common, see
//!   [`Sketch::common_point`]) go to the piece that ends at the point; if that piece was trimmed away, the condition
//!   has nothing left to hold and goes with it. Where only the model puts the point on the other curve, nothing but
//!   the carrier was held there, and the condition goes to the first piece. So it does at a common point inside the
//!   original that no cut falls on: the point stays on the carrier with the constraint that holds it. The middle of an
//!   arc has none, as the arc is built on it, and no piece is: where the condition has no form without its point
//!   ([`Sketch::has_contact`]), as the tangency with a conic that starts there, the point is held on the first piece.
//! - **A right angle** goes to the piece that ends at the common point as well, else to the first piece: on a line, a
//!   circle and an arc it holds wherever the piece lies, and with any other curve it goes with its contact.
//! - **A point on the curve that becomes an end of a piece** holds by construction; the constraint goes.
//! - **A point of the original that no piece has** goes with its relations, unless something else ends on it or it
//!   holds the carrier: the piece then keeps the freedom the original had ([`crate::cut_off`]).
//! - **Constraints on the extent of the original** (`EqualLength`, `Midpoint`, `ArcAngle`, `Rho`) refer to a length or
//!   a share no piece has; they go.
//! - **On every turn:** a constraint on the copy of the original on another turn of a Surface Sketch goes to the copy
//!   of the piece there by the same rules; an operand on another turn of the same original lies on the same carrier.
//!
//! Every curve of the sketch cuts, construction geometry as well, but not the legs of the curve itself: they are how it
//! is shaped.
//!
//! A cut that falls within the linear resolution of a point that exists uses that point instead of a new one, the same
//! tolerance at which `regions` joins points into one node: a point of the curve at the parameter of the cut (a fit point
//! of a spline), an end point of the cutting entity, or the point of another cut of the same operation (where a spline
//! crosses itself).
//!
//! An end at a cut follows from nothing that follows from the curve: it uses no point of an instance whose pattern would
//! then follow from itself ([`Sketch::can_end_on`]), but gets a point of its own there. Of a curve that a pattern goes
//! along or lies about, an instance moves with the end, so the end is not held on it either
//! ([`Sketch::follows_from_extent`]).
//!
//! Places on one curve are told apart by their parameters, not by their positions: a spline that crosses itself passes
//! one position at two parameters.
//!
//! **An extension goes on where the curve goes on** beyond its end, up to the other curve: a line on its straight line,
//! an arc on its circle, with the same end point at its new place. A spline goes on by the prolongation of its curve
//! ([`pm_geometry::Nurbs::prolonged`]): straight on from a natural end, and from any other with the curvature there
//! fading out until it runs straight. It keeps its shape up to its old end, so it gets a new end point where it ends
//! then, as at a cut, and what was said of the old one stays true ([`Sketch::extend_spline`]).

use std::f64::consts::TAU;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{ConicArc, CubicEnds, Curve, CurveEval, NurbsCurve, representative_from};
use pm_naming::Name;
use std::cmp::Ordering;

use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Vec3, classify, compare_exact, compare_with_tolerance,
    consecutive_stops, smaller_exact, sqrt,
};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::curve::{EntityCurve, NamedCurve, spline_nodes};
use crate::edit::SplitPlace;
use crate::entity::{
    ArcEntity, CircleEntity, ConicEntity, ControlPointSplineEntity, EllipseEntity, EllipticalArcEntity, EntityGeometry,
    InterpolatingSplineEntity, LineEntity, unit_nodes,
};
use crate::error::SketchError;
use crate::graph::{intersect_in, intersections};
use crate::id::{ConstraintId, EntityId, SketchPointId};
use crate::sketch::{Sketch, SketchSpace};

/// Factor of the reach of an extension over [`MODEL_EXTENT`]: two points of the model space lie at most 2·√3 ≈ 3.5
/// times the extent apart, so an extension over 4 times the extent meets every target in the model space.
const EXTEND_REACH_FACTOR: f64 = 4.0;

/// How far a line is extended at most in the search for its target, in mm.
const EXTEND_REACH: f64 = EXTEND_REACH_FACTOR * MODEL_EXTENT;

/// A point where another entity cuts the entity being trimmed.
#[derive(Clone, Copy, Debug)]
struct Cut {
    /// The parameter on the trimmed entity.
    t: f64,
    /// The point.
    position: Vec3,
    /// The entity that cuts there, the entity itself where it crosses itself or meets a copy of itself.
    other: EntityId,
    /// The turn of the copy of `other` that cuts there: 0 where it cuts in the flat itself.
    turn: i32,
    /// Whether `other` follows from the trimmed entity ([`Sketch::moves_with_extent`]).
    follows: bool,
}

impl Cut {
    /// The order of the entities that cut at one place, of which the first gives the end there: those that follow from
    /// the trimmed entity last.
    fn rank(&self) -> (bool, EntityId, i32) {
        (self.follows, self.other, self.turn)
    }
}

/// An end of a piece.
#[derive(Clone, Copy, Debug)]
struct PieceEnd {
    /// The parameter on the original.
    t: f64,
    /// The point there.
    point: SketchPointId,
    /// Whether the original was cut there; else it ends there.
    cut: bool,
}

/// The names an operation creates, kept apart so they come out pieces first, then points, then constraints.
#[derive(Default)]
struct Created {
    points: Vec<Name>,
    /// The legs at the cuts, of new handles and of the control polygons at their ends, with the end point each starts
    /// at and the parameter of the original there.
    legs: Vec<(SketchPointId, f64, EntityId, Name)>,
    constraints: Vec<Name>,
    /// The points of the cuts so far, new and existing ones.
    cuts: Vec<SketchPointId>,
}

/// An entity that is split, where it is: the original itself, its copy on another turn of a Surface Sketch, or what
/// repeats it in an instance of a pattern.
struct TurnView {
    /// The entity there.
    entity: EntityId,
    /// Its geometry before the split.
    geometry: EntityGeometry<SketchPointId>,
    /// The pieces there, in the order along it, with their geometry.
    pieces: Vec<(EntityId, EntityGeometry<SketchPointId>)>,
}

impl Sketch {
    /// Splits a curve with two ends at `at` (see the module for the constraints) and returns the names of the pieces, then
    /// the new point between them if there is one, then the new mid points of arc pieces, then the new constraints.
    pub(crate) fn split_entity(
        &mut self,
        entity: EntityId,
        at: SplitPlace<SketchPointId>,
    ) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let curve = self.curve_of(entity)?;
        let Some([start, end]) = self.curve_ends(&e.geometry, &curve) else {
            return Err(SketchError::WrongEntityKind(e.name));
        };
        if let SplitPlace::At(at) = at
            && (at == start.point || at == end.point)
        {
            return Err(SketchError::Degenerate(e.name));
        }
        let position = match at {
            SplitPlace::At(at) => self.point(at).position,
            SplitPlace::Nearest(position) => self.placed(position),
        };
        // A fit point lies at its parameter, also where the spline passes it at another one again.
        let node = match at {
            SplitPlace::At(at) => self.fit_points(&e.geometry).into_iter().find(|&(_, p)| p == at),
            SplitPlace::Nearest(_) => None,
        };
        let (t, distance) = match node {
            Some((node, _)) => (node, 0.0),
            None => curve.curve.project(position, curve.t0, curve.t1),
        };
        // A distance is never less than 0; within the linear resolution the point lies on the entity.
        if let SplitPlace::At(at) = at
            && classify(distance, LINEAR_RESOLUTION) == Comparison::Greater
        {
            return Err(SketchError::NotOnEntity {
                point: self.point(at).name.clone(),
                entity: e.name,
            });
        }
        if same_place(&curve, t, curve.t0) || same_place(&curve, t, curve.t1) {
            return Err(SketchError::Degenerate(e.name));
        }
        let mut created = Created::default();
        let own = self.own_point(&e.geometry, &curve, t);
        let shared = match at {
            SplitPlace::At(point) => self.can_end_on(entity, point).then_some(point),
            SplitPlace::Nearest(_) => None,
        };
        let middle = match (shared, own) {
            (Some(point), own) => PieceEnd {
                t: own.map_or(t, |own| own.t),
                point,
                cut: true,
            },
            (None, Some(own)) => own,
            (None, None) => {
                let (point, name) = self.insert_point(curve.curve.eval(t));
                created.points.push(name);
                PieceEnd { t, point, cut: true }
            }
        };
        let first = self.piece(entity, &curve, [start, middle], &mut created)?;
        let second = self.piece(entity, &curve, [middle, end], &mut created)?;
        self.replace_with_pieces(entity, vec![first, second], created)
    }

    /// Trims a curve: cuts it at its intersections with every other entity (construction geometry included, point
    /// entities not) and with itself, and deletes the piece nearest to `pick`. Of the rest of a curve with ends, at most
    /// the piece before and the piece after the deleted one remain, uncut; of a closed one, the piece around the other
    /// way. Returns the names of the remaining pieces, then the new points, then the new constraints.
    pub(crate) fn trim_entity(&mut self, entity: EntityId, pick: Vec3) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let curve = self.curve_of(entity)?;
        let cuts = self.cuts(entity, &curve)?;
        let enough = if curve.closed {
            cuts.len() >= 2
        } else {
            !cuts.is_empty()
        };
        if !enough {
            return Err(SketchError::NoIntersection(e.name));
        }
        let period = curve.t1 - curve.t0;
        // The pieces: between consecutive cuts, and from the ends to the first and last cut of an open curve.
        let mut stops: Vec<(f64, ())> = cuts.iter().map(|c| (c.t, ())).collect();
        if !curve.closed {
            stops.insert(0, (curve.t0, ()));
            stops.push((curve.t1, ()));
        }
        let ranges: Vec<(f64, f64)> = consecutive_stops(&stops, curve.closed.then_some(period))
            .into_iter()
            .map(|[(a, ()), (b, ())]| (a, b))
            .collect();
        let pick = self.placed(pick);
        let mut picked = 0;
        let mut nearest = f64::INFINITY;
        for (i, &(a, b)) in ranges.iter().enumerate() {
            let (_, d) = curve.curve.project(pick, a, b);
            if compare_exact(
                d,
                nearest,
                "distances of a pick, made in pixels far above any rounding: of pieces as near (a pick at a cut) the \
                 first is deleted",
            ) == Ordering::Less
            {
                (picked, nearest) = (i, d);
            }
        }
        let mut created = Created::default();
        let mut pieces = Vec::new();
        match self.curve_ends(&e.geometry, &curve) {
            Some([start, end]) => {
                if picked > 0 {
                    let cut = self.cut_end(entity, &curve, &cuts[picked - 1], &mut created);
                    pieces.push(self.piece(entity, &curve, [start, cut], &mut created)?);
                }
                if picked < cuts.len() {
                    let cut = self.cut_end(entity, &curve, &cuts[picked], &mut created);
                    pieces.push(self.piece(entity, &curve, [cut, end], &mut created)?);
                }
            }
            None => {
                let (before, after) = (&cuts[picked], &cuts[(picked + 1) % cuts.len()]);
                let from = self.cut_end(entity, &curve, after, &mut created);
                // The ends of one piece are two points, also where they meet (one loop of an eight).
                created.cuts.clear();
                let mut to = self.cut_end(entity, &curve, before, &mut created);
                // The parameters of the cuts are sorted exactly and lie apart: the piece from the cut after the deleted
                // one to the one before it wraps past t0 unless the deleted piece is the last one.
                if compare_exact(
                    to.t,
                    from.t,
                    "parameters of the cuts of one curve, sorted exactly and apart",
                ) != Ordering::Greater
                {
                    to.t += period;
                }
                pieces.push(self.piece(entity, &curve, [from, to], &mut created)?);
            }
        }
        self.replace_with_pieces(entity, pieces, created)
    }

    /// Extends a line, an arc or an open spline at `end` to its nearest intersection with `target` beyond that end and
    /// keeps the end there with `PointOnCurve` if the target takes it ([`Sketch::hold_on`]) and does not move with it
    /// ([`Sketch::moves_with_extent`]). A line and an arc keep their end point, which moves: other entities that share it
    /// move with it, and so do the images of the end about lines ([`Sketch::carry_images`]). An arc keeps its centre and
    /// grows around it, short of closing on its other end; its mid point moves to the middle or, where something else
    /// holds it, gives way to a new one ([`Sketch::move_middle`]). A spline gets a new end
    /// ([`Sketch::extend_spline`]). Returns the names of what a new middle brings after the one of the new constraint, if
    /// there is one, and for a spline those of its new points, of its new legs and of the constraint.
    ///
    /// # Preconditions
    /// The end of a line or an arc is not held ([`Sketch::refuse_held`]).
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for an entity of another kind, a closed spline, and a target without a curve or
    /// the entity itself; [`SketchError::NotOnEntity`] for a point that is no end of the entity;
    /// [`SketchError::NoIntersection`] where nothing beyond the end meets the target;
    /// [`SketchError::IntersectionFailed`]; those of [`Sketch::extend_spline`] and [`Sketch::move_middle`].
    ///
    /// # Cost
    /// One intersection of two curves, and that of the edit of the entity.
    pub(crate) fn extend_entity(
        &mut self,
        entity: EntityId,
        end: SketchPointId,
        target: EntityId,
    ) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let target_entity = self.entity(target).clone();
        let grows = matches!(e.geometry, EntityGeometry::Line(_) | EntityGeometry::Arc(_)) || e.geometry.is_spline();
        let Some((first, last)) = e.geometry.ends().filter(|_| grows) else {
            return Err(SketchError::WrongEntityKind(e.name));
        };
        if target == entity
            || matches!(
                target_entity.geometry,
                EntityGeometry::Point(_) | EntityGeometry::Text(_)
            )
        {
            return Err(SketchError::WrongEntityKind(target_entity.name));
        }
        let at_end = if end == last {
            true
        } else if end == first {
            false
        } else {
            return Err(SketchError::NotOnEntity {
                point: self.point(end).name.clone(),
                entity: e.name,
            });
        };
        let curve = self.curve_of(entity)?;
        let curve = match &curve.curve {
            Curve::Nurbs(nurbs) => {
                let longer = nurbs.prolonged(at_end, EXTEND_REACH);
                let longer = longer.map_err(|_| SketchError::Degenerate(e.name.clone()))?;
                EntityCurve {
                    curve: Curve::Nurbs(Arc::new(longer)),
                    ..curve
                }
            }
            _ => curve,
        };
        let other = self.curve_of(target)?;
        let (lo, hi, margin) = range_beyond(&curve, at_end);
        let intersection = intersect_in(self.space(), &curve.curve, (lo, hi), &other.curve, (other.t0, other.t1))
            .map_err(|_| SketchError::IntersectionFailed {
                a: e.name.clone(),
                b: target_entity.name.clone(),
            })?;
        let mut candidates: Vec<f64> = intersection.points.iter().map(|p| p.t).collect();
        for o in &intersection.overlaps {
            candidates.push(o.t0);
            candidates.push(o.t1);
        }
        // A candidate within the margin of an end of the range would put the new end on the old one (or an arc on
        // its other end): it lies beyond the margin from both, or does not count.
        let inside = |t: f64| {
            compare_with_tolerance(t, lo, margin) == Comparison::Greater
                && compare_with_tolerance(t, hi, margin) == Comparison::Less
        };
        let order = |a: &f64, b: &f64| {
            compare_exact(
                *a,
                *b,
                "parameters on one curve from one intersection: the nearest beyond the end, a tie is one point",
            )
        };
        let reach = if at_end {
            candidates.into_iter().filter(|&t| inside(t)).min_by(order)
        } else {
            candidates.into_iter().filter(|&t| inside(t)).max_by(order)
        };
        let Some(t) = reach else {
            return Err(SketchError::NoIntersection(e.name));
        };
        let follows = self.moves_with_extent(target, entity);
        if e.geometry.is_spline() {
            let cut = Cut {
                t,
                position: curve.curve.eval(t),
                other: target,
                turn: 0,
                follows,
            };
            return self.extend_spline(entity, &curve, at_end, &cut);
        }
        self.set_position(end, curve.curve.eval(t));
        let mut of_middle = Vec::new();
        if matches!(e.geometry, EntityGeometry::Arc(_)) {
            let (from, to) = if at_end { (curve.t0, t) } else { (t, curve.t1) };
            of_middle = self.move_middle(entity, curve.curve.eval((from + to) / 2.0))?;
        }
        self.carry_images(end);
        let held = if follows { None } else { self.hold_on(end, target) };
        Ok(held.into_iter().chain(of_middle).collect())
    }

    /// Lets the open spline `entity` go on beyond an end up to `cut`, a place on the prolongation of its curve: what it
    /// was up to its old end stays its shape. It becomes the piece of the longer curve up to there ([`Sketch::piece`]),
    /// with an end like that at a cut ([`Sketch::cut_end`]).
    ///
    /// | Spline | It goes on |
    /// |---|---|
    /// | through points | through its old end as a fit point like the others, with its nodes as its own; where it ends beyond the transition of a curved end, with a fit point where it becomes straight as well |
    /// | through points, a natural end | with a natural end again: its prolongation is straight |
    /// | through points, a handle at its end | with a new handle at its new end, where its derivative there puts it; the old one goes with its leg |
    /// | by control points | by the control points of the same curve up to there ([`Sketch::control_point_piece`]), a line of two points as a line, and one of a degree below the cubic as a cubic; the old end goes, unless something else is on it |
    ///
    /// What was said of the leg at the old end, and of the spline at it, says something of an end the spline does not
    /// have any more, and goes with it.
    ///
    /// # Parameters
    /// - `curve`: the curve of the spline prolonged beyond that end ([`pm_geometry::Nurbs::prolonged`]), over the range
    ///   of the spline.
    /// - `at_end`: whether it goes on beyond its last point, else before its first one.
    ///
    /// # Returns
    /// The names of the new points, then of the new legs, then of the new constraints.
    ///
    /// # Preconditions
    /// The spline is open; the place lies in the range of the knots of the longer curve, beyond that end by more than the
    /// linear resolution.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the spline where its longer curve cannot be proven regular; those of
    /// [`Sketch::reshape`].
    ///
    /// # Cost
    /// O(points + knots), the curve built twice, and that of [`Sketch::reshape`].
    fn extend_spline(
        &mut self,
        entity: EntityId,
        curve: &EntityCurve,
        at_end: bool,
        cut: &Cut,
    ) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let degenerate = || SketchError::Degenerate(e.name.clone());
        let Curve::Nurbs(nurbs) = &curve.curve else {
            unreachable!("the curve of a spline is a NURBS curve")
        };
        let [start, stop] = self
            .curve_ends(&e.geometry, curve)
            .expect("an open spline has two ends");
        let mut created = Created::default();
        let mut new = self.cut_end(entity, curve, cut, &mut created);
        let new = match &e.geometry {
            EntityGeometry::InterpolatingSpline(spline) => {
                // A natural end goes on as one, as if the curve ended there; an end with a handle gets one again.
                new.cut = spline.handles()[usize::from(at_end)].is_some();
                let ends = if at_end { [start, new] } else { [new, stop] };
                let mut fit = self.fit_points(&e.geometry);
                let beyond = if at_end { (curve.t1, new.t) } else { (new.t, curve.t0) };
                if let Some(knot) = knot_between(curve, nurbs, beyond) {
                    let (point, name) = self.insert_point(nurbs.eval(knot));
                    created.points.push(name);
                    fit.insert(if at_end { fit.len() } else { 0 }, (knot, point));
                }
                EntityGeometry::InterpolatingSpline(self.fitted_piece(entity, spline, &fit, curve, ends, &mut created))
            }
            EntityGeometry::ControlPointSpline(spline) => {
                // Its legs come with its new form.
                new.cut = false;
                let ends = if at_end { [start, new] } else { [new, stop] };
                let longer = self.control_point_piece(spline, curve, ends, &mut created);
                EntityGeometry::ControlPointSpline(longer.map_err(|_| degenerate())?)
            }
            _ => unreachable!("only a spline goes on as one"),
        };
        if new.is_degenerate() {
            return Err(degenerate());
        }
        let mut names = created.points;
        names.extend(created.legs.into_iter().map(|(_, _, _, leg)| leg));
        names.extend(self.reshape(entity, &e.geometry, new)?);
        self.drop_refused_relations(entity);
        if self.entity_curve(entity).is_err() {
            return Err(degenerate());
        }
        names.extend(created.constraints);
        Ok(names)
    }

    /// Gives an arc whose extent changed its middle at `position`. The point that is its middle goes there if it is
    /// that and nothing else ([`Sketch::is_middle_alone`]) and not held. Otherwise the arc gets a new one, and the old
    /// one stays, held on the circle, for what is said of it; one of an instance that is alone goes with it.
    ///
    /// # Returns
    /// The names of the new middle, if there is one, and of the constraint that holds the old one, if it stays.
    ///
    /// # Preconditions
    /// `arc` is an arc.
    ///
    /// # Errors
    /// Those of [`Sketch::check_constraint`].
    ///
    /// # Cost
    /// That of [`Sketch::is_middle_alone`].
    pub(crate) fn move_middle(&mut self, arc: EntityId, position: Vec3) -> Result<Vec<Name>, SketchError> {
        let middle = self.entity(arc).geometry.arc().mid;
        let is_alone = self.is_middle_alone(middle);
        if is_alone && !self.is_held(middle) {
            self.set_position(middle, position);
            return Ok(Vec::new());
        }
        let (new, name) = self.insert_point(position);
        self.replace_in(arc, middle, new);
        if is_alone && self.point(middle).instance.is_some() {
            return Ok(vec![name]);
        }
        let on_circle = Constraint::Geometric(GeometricConstraint::PointOnCurve {
            point: middle,
            curve: arc,
        });
        self.check_constraint(&on_circle)?;
        Ok(vec![name, self.insert_constraint(on_circle).1])
    }

    /// True if a point is the middle of one arc and nothing else: no other entity and no constraint uses it, nor one
    /// of the points that repeat it in an instance or on another turn, beyond the arc each of these is the middle of.
    ///
    /// # Preconditions
    /// The point is the middle of an arc.
    ///
    /// # Cost
    /// O(points), and O(entities + constraints) per point that repeats it.
    pub(crate) fn is_middle_alone(&self, middle: SketchPointId) -> bool {
        self.points()
            .filter(|&(id, _)| self.origins_of(id).any(|origin| origin == middle))
            .all(|(id, _)| self.entities_on_point(id).len() <= 1 && self.constraints_on_point(id).is_empty())
    }

    /// Keeps a point of an edit on a curve with `PointOnCurve` if the curve takes that constraint
    /// ([`Sketch::check_constraint`]); on a text, which takes none, the point is free. Returns the name of the new
    /// constraint, if there is one.
    pub(crate) fn hold_on(&mut self, point: SketchPointId, curve: EntityId) -> Option<Name> {
        let on = Constraint::Geometric(GeometricConstraint::PointOnCurve { point, curve });
        self.check_constraint(&on).ok()?;
        Some(self.insert_constraint(on).1)
    }

    /// The curve of an entity.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for a point entity, which has none, and a text, which has many;
    /// [`SketchError::Degenerate`] as for [`Sketch::entity_curve`].
    fn curve_of(&self, entity: EntityId) -> Result<EntityCurve, SketchError> {
        self.entity_curve(entity)?
            .ok_or_else(|| SketchError::WrongEntityKind(self.entity(entity).name.clone()))
    }

    /// Whether the points of an entity give a curve of its kind as they lie: one that is not degenerate, and of a conic
    /// one whose shoulder lies between the chord and the apex.
    fn has_curve_of_its_kind(&self, entity: EntityId) -> bool {
        let is_whole = match &self.entity(entity).geometry {
            EntityGeometry::Conic(conic) => conic.map(|&p| self.point(p).position).has_shoulder_between(),
            _ => true,
        };
        is_whole && self.entity_curve(entity).is_ok()
    }

    /// The two ends of a curve; none for a closed one.
    fn curve_ends(&self, geometry: &EntityGeometry<SketchPointId>, curve: &EntityCurve) -> Option<[PieceEnd; 2]> {
        let (start, end) = geometry.ends()?;
        let at = |t, point| PieceEnd { t, point, cut: false };
        Some([at(curve.t0, start), at(curve.t1, end)])
    }

    /// The fit points of a spline with their parameters; none for any other kind, whose points mark no place along it.
    ///
    /// # Preconditions
    /// The entity has a curve at the positions of its points.
    pub(crate) fn fit_points(&self, geometry: &EntityGeometry<SketchPointId>) -> Vec<(f64, SketchPointId)> {
        let EntityGeometry::InterpolatingSpline(spline) = geometry else {
            return Vec::new();
        };
        let EntityGeometry::InterpolatingSpline(placed) = geometry.map(|&p| self.point(p).position) else {
            unreachable!("a spline placed is a spline")
        };
        let nodes = spline_nodes(&placed).expect("the curve of the spline was built from its nodes");
        nodes.into_iter().zip(spline.points.iter().copied()).collect()
    }

    /// The fit point of the curve at the parameter `t` within the linear resolution along it, as the end of a piece cut
    /// there.
    fn own_point(&self, geometry: &EntityGeometry<SketchPointId>, curve: &EntityCurve, t: f64) -> Option<PieceEnd> {
        let mut points = self.fit_points(geometry).into_iter();
        let (t, point) = points.find(|&(node, _)| same_place(curve, node, t))?;
        Some(PieceEnd { t, point, cut: true })
    }

    /// The piece of a curve from one place on it to another: the entity of the same curve over that part of its range.
    ///
    /// | Curve | Piece |
    /// |---|---|
    /// | line | a line |
    /// | arc, circle | an arc around the same centre, with a new point in its middle |
    /// | ellipse, arc of one | an arc of the ellipse on the same centre and ends of its semi-axes, with a new point in its middle |
    /// | conic | a conic on its own apex and shoulder ([`Sketch::conic_piece`]) |
    /// | spline | an open spline through the ends and the fit points between them, at the parameters they have |
    /// | spline by control points | an open spline of the same curve over that part ([`Sketch::control_point_piece`]) |
    ///
    /// A clamped cubic spline is the only one through its points at its nodes with its derivatives at the ends, and the
    /// piece has those of the original: so it is the original there. At a cut the piece gets a handle with its leg
    /// where its derivative there puts it ([`Sketch::put_handle`]); where the original ends, the end stays as it was: a
    /// natural end natural, and a handle moved towards its end by the share of the parameter of the original the piece
    /// takes, as the parameter of the piece runs over it from 0 to 1 again, and its instances with it. A handle
    /// something else is on or holds ([`Sketch::is_of_leg_alone`]), e.g. that of an instance, stays where it is, and
    /// the piece gets one of its own.
    ///
    /// # Preconditions
    /// `from` lies before `to` on the curve, of a closed curve at most a period before it.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the entity where the piece of a spline by control points cannot be proven
    /// regular.
    fn piece(
        &mut self,
        original: EntityId,
        curve: &EntityCurve,
        [from, to]: [PieceEnd; 2],
        created: &mut Created,
    ) -> Result<EntityGeometry<SketchPointId>, SketchError> {
        let entity = self.entity(original).clone();
        let geometry = &entity.geometry;
        let (start, end) = (from.point, to.point);
        Ok(match geometry {
            EntityGeometry::Line(_) => EntityGeometry::Line(LineEntity { start, end }),
            EntityGeometry::Arc(ArcEntity { center, .. }) | EntityGeometry::Circle(CircleEntity { center, .. }) => {
                EntityGeometry::Arc(ArcEntity {
                    center: *center,
                    start,
                    mid: self.mid_point(curve, from.t, to.t, created),
                    end,
                })
            }
            EntityGeometry::Ellipse(EllipseEntity { center, major, minor })
            | EntityGeometry::EllipticalArc(EllipticalArcEntity {
                center, major, minor, ..
            }) => EntityGeometry::EllipticalArc(EllipticalArcEntity {
                center: *center,
                major: *major,
                minor: *minor,
                start,
                mid: self.mid_point(curve, from.t, to.t, created),
                end,
            }),
            EntityGeometry::Conic(conic) => {
                let piece = self.conic_piece(conic, &curve.curve, [from, to].map(|end| (end.t, end.point)));
                let (piece, names) = piece.map_err(|_| SketchError::Degenerate(entity.name.clone()))?;
                created.points.extend(names);
                EntityGeometry::Conic(piece)
            }
            EntityGeometry::InterpolatingSpline(spline) => {
                let fit = self.fit_points(geometry);
                EntityGeometry::InterpolatingSpline(self.fitted_piece(
                    original,
                    spline,
                    &fit,
                    curve,
                    [from, to],
                    created,
                ))
            }
            EntityGeometry::ControlPointSpline(spline) => {
                let piece = self.control_point_piece(spline, curve, [from, to], created);
                EntityGeometry::ControlPointSpline(piece.map_err(|_| SketchError::Degenerate(entity.name.clone()))?)
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Text(_)
            | EntityGeometry::FixedCurve(_)
            | EntityGeometry::FixedPlane(_) => {
                unreachable!(
                    "a point entity, a text and a plane have no curve to cut, and a fixed curve is never cut on its own"
                )
            }
        })
    }

    /// The piece of the spline through points `spline` from `from` to `to` ([`Sketch::piece`]), through its ends and those
    /// of the points `fit` that lie between them.
    ///
    /// # Parameters
    /// - `original`: the entity of the spline.
    /// - `fit`: the fit points of the spline with their parameters ([`Sketch::fit_points`]), and where the piece goes on
    ///   beyond an end of the spline the points its curve needs there, in their order.
    ///
    /// # Preconditions
    /// The curve is that of the spline; `from` lies before `to` on it, as for [`Sketch::piece`].
    fn fitted_piece(
        &mut self,
        original: EntityId,
        spline: &InterpolatingSplineEntity<SketchPointId>,
        fit: &[(f64, SketchPointId)],
        curve: &EntityCurve,
        [from, to]: [PieceEnd; 2],
        created: &mut Created,
    ) -> InterpolatingSplineEntity<SketchPointId> {
        let (mut piece, size) = spline_piece(fit, curve, [from, to]);
        let mut handles = [None, None];
        for (k, end) in [from, to].into_iter().enumerate() {
            let at = self.point(end.point).position;
            let (own, place) = if end.cut {
                // The derivative by the parameter of the piece.
                let d = self.placed(curve.curve.derivative(end.t)) * size;
                (None, InterpolatingSplineEntity::handle_place(k, at, d))
            } else if let Some(&h) = spline.handles()[k] {
                let place = at + (self.point(h).position - at) * size;
                (self.is_of_leg_alone(original, [end.point, h]).then_some(h), place)
            } else {
                continue;
            };
            handles[k] = Some(match own {
                Some(handle) => {
                    self.set_position(handle, place);
                    let signs = self.clone();
                    self.place_images(self.instances_behind(handle), &signs);
                    self.carry_leg(original, [end.point, handle], handle);
                    handle
                }
                None if end.cut => {
                    let (handle, leg, [point, name]) = self.put_handle(end.point, place);
                    created.points.push(point);
                    created.legs.push((end.point, end.t, leg, name));
                    handle
                }
                // The leg the original has there goes on to it.
                None => {
                    let (handle, name) = self.insert_point(place);
                    created.points.push(name);
                    handle
                }
            });
        }
        piece.ends = CubicEnds::Open(handles);
        piece
    }

    /// The piece of a conic from `from` to `to`, each a parameter of its curve and the point there ([`Sketch::piece`]),
    /// with the names of its new points: the same curve over that part. A part of a
    /// rational quadratic of the control points S, A, E is one again, of control points S′, A′, E′ and weights w₀, w₁,
    /// w₂: the conic of the apex A′ and the weight w₁ / √(w₀ w₂). The apex and the shoulder are points of the original
    /// where they lie (within the linear resolution), and new points elsewhere.
    ///
    /// # Errors
    /// The error of the piece of the curve where it cannot be proven regular.
    ///
    /// # Preconditions
    /// The curve is that of the conic; `from` lies before `to` on it, as for [`Sketch::piece`].
    pub(crate) fn conic_piece(
        &mut self,
        conic: &ConicEntity<SketchPointId>,
        curve: &Curve,
        [from, to]: [(f64, SketchPointId); 2],
    ) -> Result<(ConicEntity<SketchPointId>, Vec<Name>), pm_geometry::NurbsError> {
        let Curve::Nurbs(nurbs) = curve else {
            unreachable!("the curve of a conic is a NURBS curve")
        };
        let part = nurbs.piece(from.0, to.0)?;
        let rho = ConicArc::rho_of(part.weight(1) / sqrt(part.weight(0) * part.weight(2)));
        let (start, apex, end) = (part.points()[0], part.points()[1], part.points()[2]);
        let middle = (start + end) * 0.5;
        let (points, names) = self.points_at(&[conic.apex, conic.shoulder], &[apex, middle + (apex - middle) * rho]);
        let piece = ConicEntity {
            start: from.1,
            end: to.1,
            apex: points[0],
            shoulder: points[1],
        };
        Ok((piece, names))
    }

    /// The piece of a spline by control points from `from` to `to` ([`Sketch::piece`]): the same curve over that part
    /// ([`pm_geometry::NurbsCurve::piece`]), its knots scaled to [0, 1], its control points the points of its ends and
    /// between them a control point of the spline where one lies (within the linear resolution) and a new point
    /// elsewhere. At a cut the piece gets its leg there, from the end to its neighbour, for the tie of two pieces.
    ///
    /// # Errors
    /// The error of the piece of the curve where it cannot be proven regular.
    ///
    /// # Preconditions
    /// The curve is that of the spline; `from` lies before `to` on it, as for [`Sketch::piece`].
    fn control_point_piece(
        &mut self,
        spline: &ControlPointSplineEntity<SketchPointId>,
        curve: &EntityCurve,
        [from, to]: [PieceEnd; 2],
        created: &mut Created,
    ) -> Result<ControlPointSplineEntity<SketchPointId>, pm_geometry::NurbsError> {
        let Curve::Nurbs(nurbs) = &curve.curve else {
            unreachable!("the curve of a spline by control points is a NURBS curve")
        };
        let part = nurbs.piece(from.t, to.t)?;
        let degree = part.knots().degree();
        let all = part.knots().knots();
        let size = to.t - from.t;
        // The clamped ends exactly at 0 and 1, the knots between scaled.
        let knots: Vec<f64> = all
            .iter()
            .enumerate()
            .map(|(i, k)| match (i <= degree, i + degree + 1 >= all.len()) {
                (true, _) => 0.0,
                (false, true) => 1.0,
                (false, false) => (k - from.t) / size,
            })
            .collect();
        let last = part.points().len() - 1;
        let mut points: Vec<SketchPointId> = Vec::with_capacity(last + 1);
        for (i, &at) in part.points().iter().enumerate() {
            let point = if i == 0 {
                from.point
            } else if i == last {
                to.point
            } else {
                let lying = spline.points.iter().copied().find(|&q| {
                    ![from.point, to.point].contains(&q)
                        && !points.contains(&q)
                        && self.point(q).position.coincides(at, LINEAR_RESOLUTION)
                });
                lying.unwrap_or_else(|| {
                    let (q, name) = self.insert_point(at);
                    created.points.push(name);
                    q
                })
            };
            points.push(point);
        }
        // In the order of the polygon, as every leg of it.
        for (end, pair) in [(from, [from.point, points[1]]), (to, [points[last - 1], to.point])] {
            if end.cut {
                let (leg, name) = self.insert_leg(pair);
                created.legs.push((end.point, end.t, leg, name));
            }
        }
        Ok(ControlPointSplineEntity {
            points,
            degree,
            closed: false,
            knots: Some(knots),
        })
    }

    /// The points where every other curve entity cuts `entity`, ascending by parameter (for a closed curve within
    /// one period from t0), without those at the ends of an open curve, and without duplicates within the linear
    /// resolution (the cutting entity with the smaller ID wins, one that follows from `entity` only where no other cuts).
    /// Its own legs, the control polygon or the handles that shape a spline, cut it nowhere, though it crosses them
    /// where it turns the other way.
    fn cuts(&self, entity: EntityId, curve: &EntityCurve) -> Result<Vec<Cut>, SketchError> {
        // The entity first, then every other curve entity but its legs, also construction geometry: it cuts as well.
        let legs = self.legs_of(entity);
        let mut ids = vec![entity];
        let mut curves = vec![NamedCurve {
            name: self.entity(entity).name.clone(),
            curve: curve.clone(),
        }];
        for (other, _) in self.own_entities() {
            if other != entity && !legs.contains(&other) {
                for curve in self.entity_curves(other)? {
                    ids.push(other);
                    curves.push(curve);
                }
            }
        }
        let (hits, _) = intersections(&curves, 1, self.space(), self.turns())?;
        let mut cuts = Vec::with_capacity(hits.len());
        for h in &hits {
            let follows = self.moves_with_extent(ids[h.b], entity);
            cuts.push(Cut {
                t: h.t,
                position: h.position,
                other: ids[h.b],
                turn: h.turn,
                follows,
            });
            if h.b == h.a {
                // Where the curve crosses itself, or meets its copy, it is cut at both parameters: at s it passes the
                // point moved back to its own turn, on its copy the other way.
                let position = match h.turn {
                    0 => h.position,
                    turn => self.turns().power(-turn).apply(h.position.xy()).with_z(0.0),
                };
                cuts.push(Cut {
                    t: h.s,
                    position,
                    other: ids[h.b],
                    turn: -h.turn,
                    follows,
                });
            }
        }
        if curve.closed {
            for c in &mut cuts {
                c.t = representative_from(c.t, curve.t0, curve.t1 - curve.t0);
            }
        } else {
            cuts.retain(|c| !same_place(curve, c.t, curve.t0) && !same_place(curve, c.t, curve.t1));
        }
        cuts.sort_by(|a, b| {
            compare_exact(
                a.t,
                b.t,
                "parameters on one curve sorted exactly, an order with a tolerance would not be transitive",
            )
            .then(a.rank().cmp(&b.rank()))
        });
        let mut unique: Vec<Cut> = Vec::with_capacity(cuts.len());
        for c in cuts {
            match unique.last_mut() {
                Some(last) if same_place(curve, last.t, c.t) => {
                    if c.rank() < last.rank() {
                        *last = Cut {
                            t: last.t,
                            position: last.position,
                            ..c
                        };
                    }
                }
                _ => unique.push(c),
            }
        }
        if curve.closed && unique.len() > 1 && same_place(curve, unique[0].t, unique[unique.len() - 1].t) {
            unique.pop();
        }
        Ok(unique)
    }

    /// The end a cut becomes, at an existing point within the linear resolution if there is one (see the module): a fit
    /// point of the curve there, the point of another cut, or an end point of the cutting entity; otherwise at a new
    /// point kept on the cutting entity ([`Sketch::hold_on`]), where it cuts on another turn on its copy there (made
    /// for it; a text, which has no copies, holds no point anyway), unless the curve crosses itself there: a piece that
    /// ends at a point is not held through it as well. Those points lie within the resolution of each
    /// other, so which one it is makes no difference to the shape. No pattern comes to follow from itself (see the
    /// module).
    fn cut_end(&mut self, entity: EntityId, curve: &EntityCurve, cut: &Cut, created: &mut Created) -> PieceEnd {
        let geometry = &self.entity(entity).geometry;
        let end = match self.own_point(geometry, curve, cut.t) {
            Some(own) => own,
            None => {
                // A fit point of the curve at this position lies at another parameter, where it passes it again, and a
                // spline has no point twice, its control points and handles among them.
                let own = if geometry.is_spline() {
                    geometry.points()
                } else {
                    Vec::new()
                };
                // A cut on another turn has its turn: the flat goes around, so only a text has no copy.
                let cutting = self.entity_on_turn(cut.other, cut.turn).ok();
                let holder = cutting.filter(|&c| !cut.follows && c != entity);
                let ends = cutting.and_then(|c| self.entity(c).geometry.ends());
                let existing = ends
                    .into_iter()
                    .flat_map(|(a, b)| [a, b])
                    .filter(|&p| !own.contains(&p) && self.can_end_on(entity, p))
                    .chain(created.cuts.iter().copied())
                    .find(|&p| self.point(p).position.coincides(cut.position, LINEAR_RESOLUTION));
                let point = existing.unwrap_or_else(|| {
                    let (point, name) = self.insert_point(cut.position);
                    created.points.push(name);
                    created.constraints.extend(holder.and_then(|h| self.hold_on(point, h)));
                    point
                });
                PieceEnd {
                    t: cut.t,
                    point,
                    cut: true,
                }
            }
        };
        created.cuts.push(end.point);
        end
    }

    /// Whether a point of `other` follows from how far `entity` reaches ([`Sketch::follows_from_extent`]), as those of
    /// the instances of a pattern along it do, and the end of a line that starts at one.
    fn moves_with_extent(&self, other: EntityId, entity: EntityId) -> bool {
        let points = self.entity(other).geometry.points();
        points.into_iter().any(|p| self.follows_from_extent(p, entity))
    }

    /// A new point on `curve` in the middle of [a, b], the mid point of an arc piece.
    fn mid_point(&mut self, curve: &EntityCurve, a: f64, b: f64, created: &mut Created) -> SketchPointId {
        let (p, name) = self.insert_point(curve.curve.eval((a + b) / 2.0));
        created.points.push(name);
        p
    }

    /// Replaces `original` by `pieces` (in the order along it): names the pieces, ties them to the same carrier,
    /// carries the constraints over by the rules of the module, deletes the original and its points that nothing uses
    /// any more. Returns the names of the pieces, then of the new points, then of the new constraints.
    ///
    /// # Preconditions
    /// The pieces lie on the carrier of the original; there are one or two.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the original if a piece uses one point twice where it needs two, or is so short
    /// that its points give no curve of its kind: an arc or a conic that is straight within the resolution;
    /// [`SketchError::Lost`] if the sketch has copies on other turns and does not go around any more.
    fn replace_with_pieces(
        &mut self,
        original: EntityId,
        pieces: Vec<EntityGeometry<SketchPointId>>,
        mut created: Created,
    ) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(original).clone();
        let curve = self.curve_of(original)?;
        if pieces.iter().any(EntityGeometry::is_degenerate) {
            return Err(SketchError::Degenerate(e.name));
        }
        let mut ids = Vec::with_capacity(pieces.len());
        let mut names = Vec::with_capacity(pieces.len());
        let mut legs = Vec::new();
        for geometry in pieces.iter().cloned() {
            legs.extend(self.carry_end_legs(original, &geometry));
            let name = self.piece_name(&e.name);
            let id = self.insert_entity(name.clone(), geometry, e.construction);
            if !self.has_curve_of_its_kind(id) {
                return Err(SketchError::Degenerate(e.name));
            }
            legs.extend(self.add_legs(id));
            ids.push(id);
            names.push(name);
        }
        if let [a, b] = ids[..] {
            let ties = match (&pieces[0], &pieces[1]) {
                (EntityGeometry::Line(_), _) => vec![GeometricConstraint::Collinear { line_a: a, line_b: b }],
                (EntityGeometry::Arc(_), EntityGeometry::Arc(second)) => {
                    match (self.space(), pieces[0].shared_end(&pieces[1])) {
                        (SketchSpace::Planar, Some(_)) => Vec::new(),
                        (SketchSpace::Planar, None) => vec![GeometricConstraint::EqualRadius { a, b }],
                        (SketchSpace::Spatial, Some(_)) => {
                            vec![GeometricConstraint::Tangent { curve_a: a, curve_b: b }]
                        }
                        // Half of the arc apart seen from the centre, never opposite each other: they give its plane.
                        (SketchSpace::Spatial, None) => [second.start, second.mid]
                            .map(|point| GeometricConstraint::PointOnCurve { point, curve: a })
                            .to_vec(),
                    }
                }
                // Two pieces of a spline that meet at one cut, where the curve runs on through their common point,
                // stay smooth there: by control points curvature continuous, through points tangent by their legs at
                // the cut, as continuity of higher order does not take them. Two that meet where the curve crosses
                // itself are not tied.
                (EntityGeometry::InterpolatingSpline(_) | EntityGeometry::ControlPointSpline(_), _) => {
                    let smooth = pieces[0].shared_end(&pieces[1]).and_then(|at| {
                        let mut legs = created.legs.iter().filter(|(end, _, _, _)| *end == at);
                        match (legs.next(), legs.next()) {
                            (Some(&(_, s, leg_a, _)), Some(&(_, t, leg_b, _))) if same_place(&curve, s, t) => {
                                Some(match &pieces[0] {
                                    EntityGeometry::ControlPointSpline(_) => {
                                        GeometricConstraint::CurvatureContinuous { curve_a: a, curve_b: b }
                                    }
                                    _ => GeometricConstraint::Collinear {
                                        line_a: leg_a,
                                        line_b: leg_b,
                                    },
                                })
                            }
                            _ => None,
                        }
                    });
                    smooth.into_iter().collect()
                }
                // At the point both end at; a conic does not cross itself, so none is where they do not meet.
                (EntityGeometry::Conic(_), _) if pieces[0].shared_end(&pieces[1]).is_some() => {
                    vec![GeometricConstraint::Tangent { curve_a: a, curve_b: b }]
                }
                (
                    EntityGeometry::Arc(_)
                    | EntityGeometry::Point(_)
                    | EntityGeometry::Circle(_)
                    | EntityGeometry::Ellipse(_)
                    | EntityGeometry::EllipticalArc(_)
                    | EntityGeometry::Conic(_)
                    | EntityGeometry::Text(_)
                    | EntityGeometry::FixedCurve(_)
                    | EntityGeometry::FixedPlane(_),
                    _,
                ) => Vec::new(),
            };
            for tie in ties {
                let (_, name) = self.insert_constraint(Constraint::Geometric(tie));
                created.constraints.push(name);
            }
        }
        // The original on every turn: itself with the pieces, and each copy of it on another turn with the copies of
        // the pieces there. A constraint goes to the pieces on the turn of each operand by the same rules.
        let mut views = vec![TurnView {
            entity: original,
            geometry: e.geometry.clone(),
            pieces: ids.iter().copied().zip(pieces.iter().cloned()).collect(),
        }];
        for copy in self.copies_of_entity(original) {
            let turn = self.entity(copy).copy.expect("a copy of the original is a copy").turn;
            let mut copied = Vec::with_capacity(ids.len());
            for &id in &ids {
                let piece = self.entity_on_turn(id, turn)?;
                copied.push((piece, self.entity(piece).geometry.clone()));
            }
            views.push(TurnView {
                entity: copy,
                geometry: self.entity(copy).geometry.clone(),
                pieces: copied,
            });
        }
        // The pieces of a seed are seeds in its place, and a pattern about an axis or along a curve follows one of its
        // pieces. An offset has the pieces as sources in its place. Where a relation is on an instance of it, or a
        // later pattern repeats that or lies about it, or an offset is taken from it, the entities of the pieces there
        // take its place by the same rules, and so on through the patterns; the other instances follow when the
        // patterns are settled.
        self.replace_in_patterns(original, &ids);
        self.replace_in_offsets(original, &ids);
        self.replace_seed_legs(&e.geometry, &ids)?;
        let mut cut = vec![(original, ids.clone())];
        while let Some((seed, seed_pieces)) = cut.pop() {
            for (copy, instance) in self.instances_of_entity(seed) {
                if self.constraints_on_entity(copy).is_empty() && !self.is_followed(copy) {
                    continue;
                }
                let mut repeated = Vec::with_capacity(seed_pieces.len());
                for &piece in &seed_pieces {
                    repeated.extend(self.entity_in_instance(instance.pattern, piece, instance.steps)?);
                }
                if repeated.len() < seed_pieces.len() {
                    continue;
                }
                let geometry = self.entity(copy).geometry.clone();
                self.replace_in_patterns(copy, &repeated);
                self.replace_in_offsets(copy, &repeated);
                self.replace_seed_legs(&geometry, &repeated)?;
                let pieces = repeated
                    .iter()
                    .map(|&piece| (piece, self.entity(piece).geometry.clone()));
                views.push(TurnView {
                    entity: copy,
                    geometry,
                    pieces: pieces.collect(),
                });
                cut.push((copy, repeated));
            }
        }
        let mut constraints: Vec<ConstraintId> = views
            .iter()
            .flat_map(|v| self.constraints_on_entity(v.entity))
            .collect();
        constraints.sort_unstable();
        constraints.dedup();
        // Where every constraint goes is decided on the sketch as it is, before any of them moves: a relation at a
        // point of the original goes by the constraint that holds the point there.
        let moves: Vec<(ConstraintId, Option<Constraint<SketchPointId, EntityId>>)> = constraints
            .into_iter()
            .map(|c| {
                let constraint = self.constraint(c).constraint.clone();
                let operands = constraint.entities();
                let targets: Option<Vec<(EntityId, EntityId)>> = views
                    .iter()
                    .filter(|v| operands.contains(&v.entity))
                    .map(|view| self.piece_for(&constraint, view, &views).map(|to| (view.entity, to)))
                    .collect();
                let moved = targets.map(|targets| {
                    constraint.map(
                        |p| *p,
                        |x| targets.iter().find(|(from, _)| from == x).map_or(*x, |&(_, to)| to),
                    )
                });
                (c, moved)
            })
            .collect();
        for (c, moved) in moves {
            match moved {
                Some(moved) => self.set_constraint(c, moved),
                None => self.delete_constraint(c),
            }
        }
        let (contacts, held) = self.hold_contacts(&views);
        created.constraints.extend(held);
        for view in &views[1..] {
            self.delete_entity(view.entity);
        }
        self.remove_entity_only(original);
        self.retire_legs(original, &e.geometry, &pieces);
        let had = e.geometry.points();
        let kept: Vec<SketchPointId> = pieces.iter().flat_map(EntityGeometry::points).collect();
        // Some went with the legs of a spline already.
        let cut_off: Vec<SketchPointId> = had
            .iter()
            .copied()
            .filter(|&p| self.has_point(p) && !kept.contains(&p))
            .filter(|&p| self.on_every_turn(p).iter().all(|(there, _)| !contacts.contains(there)))
            .collect();
        let end = pieces[0]
            .ends()
            .and_then(|(a, b)| [a, b].into_iter().find(|p| !had.contains(p)));
        created
            .constraints
            .extend(self.settle_cut_off(&cut_off, &e.geometry, ids[0], end)?);
        self.remove_unused(&had);
        names.extend(created.points);
        names.extend(created.legs.into_iter().map(|(_, _, _, leg)| leg));
        names.extend(legs);
        names.extend(created.constraints);
        Ok(names)
    }

    /// Holds the points of the original that no piece has on the first piece where a relation that went to it is
    /// formulated at them and has no other form (module doc), on every turn and in every instance of `views`.
    ///
    /// # Returns
    /// The points, and the names of the constraints that hold them.
    ///
    /// # Cost
    /// O(points of the original · constraints) per view with a relation that lost its point, else O(constraints).
    fn hold_contacts(&mut self, views: &[TurnView]) -> (Vec<SketchPointId>, Vec<Name>) {
        let (mut contacts, mut names) = (Vec::new(), Vec::new());
        for view in views {
            let piece = view.pieces[0].0;
            let others: Vec<EntityId> = self
                .constraints_on_entity(piece)
                .into_iter()
                .map(|c| &self.constraint(c).constraint)
                .filter(|constraint| !self.has_contact(constraint))
                .flat_map(|constraint| constraint.entities())
                .filter(|&other| other != piece)
                .collect();
            for point in view.geometry.points_on_curve() {
                if others.iter().any(|&other| self.is_on_curve(point, other))
                    && let Some(name) = self.hold_on_carrier(point, piece)
                {
                    contacts.push(point);
                    names.push(name);
                }
            }
        }
        (contacts, names)
    }

    /// The piece of `view` that a constraint on the entity of `view` goes to when the entity is split (module doc),
    /// none if the constraint goes. `views` are the entity on every turn of the split: an operand on another turn of
    /// the same original lies on the same carrier.
    fn piece_for(
        &self,
        constraint: &Constraint<SketchPointId, EntityId>,
        view: &TurnView,
        views: &[TurnView],
    ) -> Option<EntityId> {
        let first = view.pieces[0].0;
        match constraint {
            Constraint::Geometric(GeometricConstraint::EqualLength { .. } | GeometricConstraint::Midpoint { .. })
            | Constraint::Value(ValueConstraint::ArcAngle { .. } | ValueConstraint::Rho { .. }) => None,
            Constraint::Geometric(GeometricConstraint::PointOnCurve { point, .. }) => {
                let at_end = view
                    .pieces
                    .iter()
                    .filter_map(|(_, g)| g.ends())
                    .any(|(a, b)| a == *point || b == *point);
                let mut telling = view.pieces.iter().map(|&(piece, _)| piece);
                let telling = telling.find(|&piece| self.tells_carrier_at(piece, *point));
                telling.filter(|_| !at_end)
            }
            Constraint::Geometric(
                GeometricConstraint::Tangent { curve_a, curve_b }
                | GeometricConstraint::CurvatureContinuous { curve_a, curve_b }
                | GeometricConstraint::G3 { curve_a, curve_b },
            ) => {
                let other = if *curve_a == view.entity { *curve_b } else { *curve_a };
                if views.iter().any(|v| v.entity == other) {
                    return Some(first);
                }
                // At the common point of the two, where the solver formulates the relation: the piece that ends there.
                // Two curves that share both ends have it at the one that comes first in the relation. An end of the
                // original that no piece has was trimmed away, and the relation goes with it, unless the other curve
                // only lies there as the model puts it: the relation is one of the whole carrier then. A point inside
                // the original stays on the carrier, on whose first piece its constraint holds it.
                let Some(p) = self.common_point(*curve_a, *curve_b) else {
                    return Some(first);
                };
                match view.pieces.iter().find(|(_, g)| g.ends_at(&p)) {
                    Some(&(id, _)) => Some(id),
                    None if view.geometry.ends_at(&p) && self.is_on_curve(p, other) => None,
                    None => Some(first),
                }
            }
            // A curve that turns has another direction at every place: the piece that ends where the two meet.
            Constraint::Geometric(GeometricConstraint::Perpendicular { curve_a, curve_b }) => {
                let meeting = self.common_point(*curve_a, *curve_b);
                let there = meeting.and_then(|p| view.pieces.iter().find(|(_, g)| g.ends_at(&p)));
                Some(there.map_or(first, |&(piece, _)| piece))
            }
            Constraint::Geometric(_) | Constraint::Value(_) => Some(first),
        }
    }
}

/// The range of the parameter of `curve` beyond one of its ends in which an extension looks for its target, the end itself
/// among it, and the margin that keeps the new end off the old one (and an arc off its other end): a straight line over
/// [`EXTEND_REACH`], a circle up to the other end, a spline prolonged beforehand as far as it was
/// ([`pm_geometry::Nurbs::prolonged`]).
///
/// # Parameters
/// - `at_end`: whether the curve goes on beyond its end, else before its start.
///
/// # Preconditions
/// The curve is that of a line, an arc of a circle or an open spline, that of the spline prolonged at that end.
fn range_beyond(curve: &EntityCurve, at_end: bool) -> (f64, f64, f64) {
    let end = if at_end { curve.t1 } else { curve.t0 };
    let far = match &curve.curve {
        Curve::Line(_) if at_end => end + EXTEND_REACH,
        Curve::Line(_) => end - EXTEND_REACH,
        Curve::Circle(_) if at_end => curve.t0 + TAU,
        Curve::Circle(_) => curve.t1 - TAU,
        Curve::Nurbs(nurbs) if at_end => nurbs.knots().range().1,
        Curve::Nurbs(nurbs) => nurbs.knots().range().0,
        Curve::Ellipse(_) | Curve::Surface(_) => unreachable!("only lines, arcs of circles and splines are extended"),
    };
    let margin = curve.curve.parameter_reach(end, LINEAR_RESOLUTION);
    if at_end { (end, far, margin) } else { (far, end, margin) }
}

/// The first knot of `nurbs`, the curve of `curve`, inside [`from`, `to`], further from both than the linear resolution
/// along it, e.g. where the prolongation of a spline becomes straight.
///
/// # Cost
/// O(knots).
fn knot_between(curve: &EntityCurve, nurbs: &NurbsCurve, (from, to): (f64, f64)) -> Option<f64> {
    let reach = |t: f64| curve.curve.parameter_reach(t, LINEAR_RESOLUTION);
    let mut knots = nurbs.knots().knots().iter().copied();
    knots.find(|&knot| {
        compare_with_tolerance(knot, from, reach(from)) == Comparison::Greater
            && compare_with_tolerance(knot, to, reach(to)) == Comparison::Less
    })
}

/// Whether two parameters of a curve are one place on it: they differ by at most what the linear resolution covers along
/// it, around a closed curve the shorter way.
pub(crate) fn same_place(curve: &EntityCurve, a: f64, b: f64) -> bool {
    let apart = (a - b).abs();
    let apart = if curve.closed {
        smaller_exact(
            apart,
            curve.t1 - curve.t0 - apart,
            "the two ways around a closed curve: the shorter one",
        )
    } else {
        apart
    };
    match compare_with_tolerance(apart, 0.0, curve.curve.parameter_reach(a, LINEAR_RESOLUTION)) {
        Comparison::Less | Comparison::Within => true,
        Comparison::Greater => false,
    }
}

/// The piece of a spline with the fit points `fit` at their parameters (see [`Sketch::piece`]), with natural ends
/// for the caller to give their handles, and the share of the parameter of the original it takes.
fn spline_piece(
    fit: &[(f64, SketchPointId)],
    curve: &EntityCurve,
    [from, to]: [PieceEnd; 2],
) -> (InterpolatingSplineEntity<SketchPointId>, f64) {
    let period = curve.t1 - curve.t0;
    // A closed spline passes its fit points again in the next period, into which a piece over its start reaches.
    let again: &[(f64, SketchPointId)] = if curve.closed { fit } else { &[] };
    let passed = fit.iter().copied().chain(again.iter().map(|&(t, p)| (t + period, p)));
    let reach = |end: PieceEnd| curve.curve.parameter_reach(end.t, LINEAR_RESOLUTION);
    let between = |t: f64| {
        // A fit point at an end of the piece is that end.
        compare_with_tolerance(t, from.t, reach(from)) == Comparison::Greater
            && compare_with_tolerance(t, to.t, reach(to)) == Comparison::Less
    };
    let mut stops = vec![(from.t, from.point)];
    stops.extend(passed.filter(|&(t, _)| between(t)));
    stops.push((to.t, to.point));
    let (parameters, points): (Vec<f64>, Vec<SketchPointId>) = stops.into_iter().unzip();
    let (nodes, size) = unit_nodes(&parameters);
    let piece = InterpolatingSplineEntity {
        points,
        ends: CubicEnds::Open([None, None]),
        nodes: Some(nodes),
    };
    (piece, size)
}
