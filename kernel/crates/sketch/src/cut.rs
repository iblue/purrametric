//! Split, trim and extend: how an entity is cut into pieces and what becomes of its constraints.
//!
//! - **The original is deleted, its pieces are new entities** named after it with a link `Piece` and a stored
//!   number, so references to faces from the original still find the faces from its pieces.
//! - **Every point stays.** Points of the original that no entity and no constraint uses afterwards (a trimmed end,
//!   the mid point of an arc, whose pieces get new mid points) are deleted like those of a deleted entity.
//! - **The pieces stay on the same carrier:** two pieces of a line get `Collinear`; two pieces of an arc or a circle
//!   share the centre point, and if they share no end point they get `EqualRadius`.
//! - **Constraints on the carrier** (direction, radius, centre, distances to the straight line or circle, tangency
//!   anywhere, a point on the curve) go to the first piece; on the same carrier they mean the same for every piece.
//! - **Constraints at an end point** (tangency and continuity at a common end point) go to the piece that has the
//!   point; if that piece was trimmed away, the condition has nothing left to hold and goes with it.
//! - **A point on the curve that becomes an end of a piece** holds by construction; the constraint goes.
//! - **Constraints on the extent of the original** (`EqualLength`, `Midpoint`, `ArcAngle`) refer to a length no
//!   piece has; they go.
//!
//! A cut that falls within the linear resolution of an end point of the cutting entity uses that point instead of a
//! new one, the same tolerance at which `regions` joins points into one node.

use std::f64::consts::TAU;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, representative_from};
use pm_naming::Name;
use std::cmp::Ordering;

use pm_numerics::{
    Comparison, LINEAR_RESOLUTION, MODEL_EXTENT, Vec3, classify, compare_exact, compare_with_tolerance,
    consecutive_stops,
};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::curve::{EntityCurve, NamedCurve};
use crate::edit::SplitPlace;
use crate::entity::{ArcEntity, EntityGeometry, LineEntity};
use crate::error::SketchError;
use crate::graph::intersections;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::{Sketch, in_plane};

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
    /// The entity that cuts there.
    other: EntityId,
}

/// The names an operation creates, kept apart so they come out pieces first, then points, then constraints.
#[derive(Default)]
struct Created {
    points: Vec<Name>,
    constraints: Vec<Name>,
}

impl Sketch {
    /// Splits a line or an arc at `at` (see the module for the constraints) and returns the names of the pieces,
    /// then the new point between them if there is one, then the new mid points of arc pieces, then the new
    /// constraints. An ellipse, an arc of one and a spline are not split (yet).
    pub(crate) fn split_entity(
        &mut self,
        entity: EntityId,
        at: SplitPlace<SketchPointId>,
    ) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let (Some((start, end)), false) = (
            e.geometry.ends(),
            matches!(
                e.geometry,
                EntityGeometry::EllipticalArc(_) | EntityGeometry::InterpolatingSpline(_) | EntityGeometry::Text(_)
            ),
        ) else {
            return Err(SketchError::WrongEntityKind(e.name));
        };
        if let SplitPlace::At(at) = at
            && (at == start || at == end)
        {
            return Err(SketchError::Degenerate(e.name));
        }
        let curve = self.curve_of(entity)?;
        let position = match at {
            SplitPlace::At(at) => self.point(at).position,
            SplitPlace::Nearest(position) => in_plane(position),
        };
        let (t, distance) = curve.curve.project(position, curve.t0, curve.t1);
        // A distance is never less than 0; within the linear resolution the point lies on the entity.
        if let SplitPlace::At(at) = at
            && classify(distance, LINEAR_RESOLUTION) == Comparison::Greater
        {
            return Err(SketchError::NotOnEntity {
                point: self.point(at).name.clone(),
                entity: e.name,
            });
        }
        let q = curve.curve.eval(t);
        if q.coincides(self.point(start).position, LINEAR_RESOLUTION)
            || q.coincides(self.point(end).position, LINEAR_RESOLUTION)
        {
            return Err(SketchError::Degenerate(e.name));
        }
        let mut created = Created::default();
        let at = match at {
            SplitPlace::At(at) => at,
            SplitPlace::Nearest(_) => {
                let (point, name) = self.insert_point(q);
                created.points.push(name);
                point
            }
        };
        let pieces = match &e.geometry {
            EntityGeometry::Line(_) => vec![line(start, at), line(at, end)],
            EntityGeometry::Arc(a) => {
                let first = self.mid_point(&curve, curve.t0, t, &mut created);
                let second = self.mid_point(&curve, t, curve.t1, &mut created);
                vec![arc(a.center, start, first, at), arc(a.center, at, second, end)]
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_) => unreachable!("only lines and arcs are split"),
        };
        let names = self.replace_with_pieces(entity, pieces, &mut created);
        Ok(output(names, created))
    }

    /// Trims a line, an arc or a circle: cuts it at its intersections with every other entity (construction
    /// geometry included, point entities not) and deletes the piece nearest to `pick`. Of the rest of a line or an
    /// arc, at most the piece before and the piece after the deleted one remain, uncut; of a circle, the arc around
    /// the other way. Returns the names of the remaining pieces, then the new points, then the new constraints. An
    /// ellipse, an arc of one or a spline is not trimmed (yet); it cuts others as any curve.
    pub(crate) fn trim_entity(&mut self, entity: EntityId, pick: Vec3) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        if matches!(
            e.geometry,
            EntityGeometry::Point(_)
                | EntityGeometry::Ellipse(_)
                | EntityGeometry::EllipticalArc(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::Text(_)
        ) {
            return Err(SketchError::WrongEntityKind(e.name));
        }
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
        let pick = in_plane(pick);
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
        let pieces = match &e.geometry {
            EntityGeometry::Line(l) => {
                let mut pieces = Vec::new();
                if picked > 0 {
                    let c = self.cut_point(&cuts[picked - 1], &mut created);
                    pieces.push(line(l.start, c));
                }
                if picked < cuts.len() {
                    let c = self.cut_point(&cuts[picked], &mut created);
                    pieces.push(line(c, l.end));
                }
                pieces
            }
            EntityGeometry::Arc(a) => {
                let mut pieces = Vec::new();
                if picked > 0 {
                    let cut = &cuts[picked - 1];
                    let c = self.cut_point(cut, &mut created);
                    let mid = self.mid_point(&curve, curve.t0, cut.t, &mut created);
                    pieces.push(arc(a.center, a.start, mid, c));
                }
                if picked < cuts.len() {
                    let cut = &cuts[picked];
                    let c = self.cut_point(cut, &mut created);
                    let mid = self.mid_point(&curve, cut.t, curve.t1, &mut created);
                    pieces.push(arc(a.center, c, mid, a.end));
                }
                pieces
            }
            EntityGeometry::Circle(c) => {
                let (before, after) = (&cuts[picked], &cuts[(picked + 1) % cuts.len()]);
                let (from, mut to) = (after.t, before.t);
                // The parameters of the cuts are sorted exactly and lie apart: the arc from the cut after the deleted
                // piece to the one before it wraps past t0 unless the deleted piece is the last one.
                if compare_exact(
                    to,
                    from,
                    "parameters of the cuts of one curve, sorted exactly and apart",
                ) != Ordering::Greater
                {
                    to += period;
                }
                let start = self.cut_point(after, &mut created);
                let end = self.cut_point(before, &mut created);
                let mid = self.mid_point(&curve, from, to, &mut created);
                vec![arc(c.center, start, mid, end)]
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_) => {
                unreachable!("point entities, ellipses and splines were rejected above")
            }
        };
        let names = self.replace_with_pieces(entity, pieces, &mut created);
        Ok(output(names, created))
    }

    /// Extends a line or an arc at `end` to its nearest intersection with `target` beyond that end and keeps the end
    /// there with `PointOnCurve` if the target takes it ([`Sketch::hold_on`]). An arc keeps its centre and grows around
    /// it, short of closing on its other end; its mid point moves to the middle. Other entities that share the end
    /// point move with it. Returns the name of the new constraint, if there is one.
    ///
    /// # Preconditions
    /// The end is not held ([`Sketch::refuse_held`]).
    pub(crate) fn extend_entity(
        &mut self,
        entity: EntityId,
        end: SketchPointId,
        target: EntityId,
    ) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let target_entity = self.entity(target).clone();
        let (Some((first, last)), false) = (
            e.geometry.ends(),
            matches!(
                e.geometry,
                EntityGeometry::EllipticalArc(_) | EntityGeometry::InterpolatingSpline(_) | EntityGeometry::Text(_)
            ),
        ) else {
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
        let other = self.curve_of(target)?;
        // The range beyond the end, and the margin in the parameter that keeps the new end off the old one (and an
        // arc off its other end).
        let (lo, hi, margin) = match &e.geometry {
            EntityGeometry::Line(_) => {
                let range = if at_end {
                    (curve.t1, curve.t1 + EXTEND_REACH)
                } else {
                    (curve.t0 - EXTEND_REACH, curve.t0)
                };
                (range.0, range.1, LINEAR_RESOLUTION)
            }
            EntityGeometry::Arc(a) => {
                let radius = self.point(a.start).position.dist(self.point(a.center).position);
                let range = if at_end {
                    (curve.t1, TAU)
                } else {
                    (curve.t1 - TAU, curve.t0)
                };
                (range.0, range.1, LINEAR_RESOLUTION / radius)
            }
            EntityGeometry::Point(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::Text(_) => unreachable!("only lines and arcs are extended"),
        };
        let intersection = curve
            .curve
            .intersect_curve_in_plane(&other.curve, (lo, hi), (other.t0, other.t1), LINEAR_RESOLUTION, Vec3::Z)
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
        self.set_position(end, curve.curve.eval(t));
        if let EntityGeometry::Arc(a) = &e.geometry {
            let (from, to) = if at_end { (curve.t0, t) } else { (t, curve.t1) };
            self.set_position(a.mid, curve.curve.eval((from + to) / 2.0));
        }
        Ok(self.hold_on(end, target).into_iter().collect())
    }

    /// Keeps a point of an edit on a curve with `PointOnCurve` if the curve takes that constraint
    /// ([`Sketch::check_constraint`]); on a spline or a text, which take none, the point is free. Returns the name of
    /// the new constraint, if there is one.
    fn hold_on(&mut self, point: SketchPointId, curve: EntityId) -> Option<Name> {
        let on = Constraint::Geometric(GeometricConstraint::PointOnCurve { point, curve });
        self.check_constraint(&on).ok()?;
        Some(self.insert_constraint(on).1)
    }

    /// The curve of a line, circle or arc.
    fn curve_of(&self, entity: EntityId) -> Result<EntityCurve, SketchError> {
        Ok(self
            .entity_curve(entity)?
            .expect("lines, circles and arcs have curves; point entities and texts are rejected before"))
    }

    /// The points where every other curve entity cuts `entity`, ascending by parameter (for a closed curve within
    /// one period from t0), without those at the ends of an open curve, and without duplicates within the linear
    /// resolution (the cutting entity with the smaller ID wins).
    fn cuts(&self, entity: EntityId, curve: &EntityCurve) -> Result<Vec<Cut>, SketchError> {
        // The entity first, then every other curve entity, also construction geometry: it cuts as well.
        let mut ids = vec![entity];
        let mut curves = vec![NamedCurve {
            name: self.entity(entity).name.clone(),
            curve: curve.clone(),
        }];
        for (other, _) in self.entities() {
            if other != entity {
                for curve in self.entity_curves(other)? {
                    ids.push(other);
                    curves.push(curve);
                }
            }
        }
        let (hits, _) = intersections(&curves, 1)?;
        let mut cuts: Vec<Cut> = hits
            .iter()
            .map(|h| Cut {
                t: h.t,
                position: h.position,
                other: ids[h.b],
            })
            .collect();
        let period = curve.t1 - curve.t0;
        if curve.closed {
            for c in &mut cuts {
                c.t = representative_from(c.t, curve.t0, period);
            }
        } else {
            let (s, e) = (curve.curve.eval(curve.t0), curve.curve.eval(curve.t1));
            cuts.retain(|c| !c.position.coincides(s, LINEAR_RESOLUTION) && !c.position.coincides(e, LINEAR_RESOLUTION));
        }
        cuts.sort_by(|a, b| {
            compare_exact(
                a.t,
                b.t,
                "parameters on one curve sorted exactly, an order with a tolerance would not be transitive",
            )
            .then(a.other.cmp(&b.other))
        });
        let mut unique: Vec<Cut> = Vec::with_capacity(cuts.len());
        for c in cuts {
            match unique.last_mut() {
                Some(last) if last.position.coincides(c.position, LINEAR_RESOLUTION) => {
                    if c.other < last.other {
                        last.other = c.other;
                    }
                }
                _ => unique.push(c),
            }
        }
        if curve.closed
            && unique.len() > 1
            && unique[0]
                .position
                .coincides(unique[unique.len() - 1].position, LINEAR_RESOLUTION)
        {
            unique.pop();
        }
        Ok(unique)
    }

    /// The point a cut becomes: an end point of the cutting entity within the linear resolution, otherwise a new point
    /// kept on the cutting entity ([`Sketch::hold_on`]).
    fn cut_point(&mut self, cut: &Cut, created: &mut Created) -> SketchPointId {
        let existing = self
            .entity(cut.other)
            .geometry
            .ends()
            .into_iter()
            .flat_map(|(a, b)| [a, b])
            .find(|&p| self.point(p).position.coincides(cut.position, LINEAR_RESOLUTION));
        if let Some(p) = existing {
            return p;
        }
        let (point, name) = self.insert_point(cut.position);
        created.points.push(name);
        created.constraints.extend(self.hold_on(point, cut.other));
        point
    }

    /// A new point on `curve` in the middle of [a, b], the mid point of an arc piece.
    fn mid_point(&mut self, curve: &EntityCurve, a: f64, b: f64, created: &mut Created) -> SketchPointId {
        let (p, name) = self.insert_point(curve.curve.eval((a + b) / 2.0));
        created.points.push(name);
        p
    }

    /// Replaces `original` by `pieces` (in the order along it): names the pieces, ties them to the same carrier,
    /// carries the constraints over by the rules of the module, deletes the original and its points that nothing uses
    /// any more. Returns the names of the pieces.
    ///
    /// # Preconditions
    /// The pieces lie on the carrier of the original and are not degenerate; there are one or two.
    fn replace_with_pieces(
        &mut self,
        original: EntityId,
        pieces: Vec<EntityGeometry<SketchPointId>>,
        created: &mut Created,
    ) -> Vec<Name> {
        let e = self.entity(original).clone();
        let mut ids = Vec::with_capacity(pieces.len());
        let mut names = Vec::with_capacity(pieces.len());
        for geometry in pieces.iter().cloned() {
            let name = self.piece_name(&e.name);
            ids.push(self.insert_entity(name.clone(), geometry, e.construction));
            names.push(name);
        }
        if let [a, b] = ids[..] {
            let tie = match &pieces[0] {
                EntityGeometry::Line(_) => Some(GeometricConstraint::Collinear { line_a: a, line_b: b }),
                EntityGeometry::Arc(_) if pieces[0].shared_end(&pieces[1]).is_none() => {
                    Some(GeometricConstraint::EqualRadius { a, b })
                }
                EntityGeometry::Arc(_)
                | EntityGeometry::Point(_)
                | EntityGeometry::Circle(_)
                | EntityGeometry::Ellipse(_)
                | EntityGeometry::EllipticalArc(_)
                | EntityGeometry::InterpolatingSpline(_)
                | EntityGeometry::Text(_) => None,
            };
            if let Some(tie) = tie {
                let (_, name) = self.insert_constraint(Constraint::Geometric(tie));
                created.constraints.push(name);
            }
        }
        let first = ids[0];
        let ends: Vec<SketchPointId> = pieces
            .iter()
            .filter_map(EntityGeometry::ends)
            .flat_map(|(a, b)| [a, b])
            .collect();
        let with_end = |p: SketchPointId| {
            pieces
                .iter()
                .zip(&ids)
                .find(|(g, _)| g.ends().is_some_and(|(a, b)| a == p || b == p))
                .map(|(_, &id)| id)
        };
        for c in self.constraints_on_entity(original) {
            let constraint = self.constraint(c).constraint.clone();
            let target = match &constraint {
                Constraint::Geometric(
                    GeometricConstraint::EqualLength { .. } | GeometricConstraint::Midpoint { .. },
                )
                | Constraint::Value(ValueConstraint::ArcAngle { .. }) => None,
                Constraint::Geometric(GeometricConstraint::PointOnCurve { point, .. }) => {
                    (!ends.contains(point)).then_some(first)
                }
                Constraint::Geometric(
                    GeometricConstraint::Tangent { curve_a, curve_b }
                    | GeometricConstraint::CurvatureContinuous { curve_a, curve_b }
                    | GeometricConstraint::G3 { curve_a, curve_b },
                ) => {
                    let other = if *curve_a == original { *curve_b } else { *curve_a };
                    if other == original {
                        Some(first)
                    } else {
                        match e.geometry.shared_end(&self.entity(other).geometry) {
                            Some(p) => with_end(p),
                            None => Some(first),
                        }
                    }
                }
                Constraint::Geometric(_) | Constraint::Value(_) => Some(first),
            };
            match target {
                Some(t) => {
                    let moved = constraint.map(|p| *p, |x| if *x == original { t } else { *x });
                    self.set_constraint(c, moved);
                }
                None => self.delete_constraint(c),
            }
        }
        let points = e.geometry.points();
        self.remove_entity_only(original);
        self.remove_unused(&points);
        names
    }
}

/// The names in the order an edit returns them: pieces, points, constraints.
fn output(pieces: Vec<Name>, created: Created) -> Vec<Name> {
    let mut names = pieces;
    names.extend(created.points);
    names.extend(created.constraints);
    names
}

fn line(start: SketchPointId, end: SketchPointId) -> EntityGeometry<SketchPointId> {
    EntityGeometry::Line(LineEntity { start, end })
}

fn arc(
    center: SketchPointId,
    start: SketchPointId,
    mid: SketchPointId,
    end: SketchPointId,
) -> EntityGeometry<SketchPointId> {
    EntityGeometry::Arc(ArcEntity {
        center,
        start,
        mid,
        end,
    })
}
