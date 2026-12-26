//! The edits that give a spline another form of the same curve: a point inserted into it, its degree raised, its kind
//! converted between a spline through points and one by control points. Each keeps the curve or is refused; a spline
//! whose parameters followed its points (centripetal nodes, uniform knots) takes them as its own for that, as the pieces
//! of a cut do.
//!
//! A spline takes the points of its new form by one rule ([`Sketch::points_at`]): a point of its old form where one lies
//! within the linear resolution, with its constraints, and a new point elsewhere. Its old form is retired by one rule
//! as well ([`Sketch::retire`]), which the cut of a spline into pieces follows too: its legs on pairs the new form does
//! not have go, then its points that nothing uses; the new form gets the legs it lacks.

use std::cmp::Ordering;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CubicEnds, Curve, CurveEval, NurbsCurve, NurbsError};
use pm_naming::Name;
use pm_numerics::{LINEAR_RESOLUTION, Vec3, compare_exact};

use crate::curve::{EntityCurve, placed_curve};
use crate::cut::same_place;
use crate::entity::{ControlPointSplineEntity, Entity, EntityGeometry, InterpolatingSplineEntity};
use crate::error::SketchError;
use crate::id::{EntityId, SketchPointId};
use crate::sketch::Sketch;

/// The degree of a spline through points: cubic, and the only degree of a spline by control points that converts.
const CUBIC: usize = 3;

impl Sketch {
    /// Inserts a point into the spline `entity` at the point of its curve nearest to `near` (taken into the plane of a
    /// planar sketch), its curve kept: into a spline through points a fit point there between its neighbours, its nodes
    /// (centripetal ones too) as its own with the parameter there, as the cubic through one more point of itself is
    /// itself; into a spline by control points a knot there, which gives it one control point more
    /// ([`pm_geometry::Nurbs::refined`]). Returns the names of the new points, then of the new legs.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for an entity that is no spline; [`SketchError::Degenerate`] for a spline
    /// without a curve where it was solved, or a place at a fit point or at an end of an open spline;
    /// [`SketchError::KnotMultiplicity`] where the knot would be more often than the degree less two allows.
    pub(crate) fn insert_spline_point(&mut self, entity: EntityId, near: Vec3) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let curve = self.spline_curve_of(&e, entity)?;
        let (t, _) = curve.curve.project(self.placed(near), curve.t0, curve.t1);
        match &e.geometry {
            EntityGeometry::InterpolatingSpline(spline) => self.insert_fit_point(entity, &e, spline, &curve, t),
            EntityGeometry::ControlPointSpline(spline) => {
                let knots = spline
                    .knot_vector()
                    .and_then(|k| k.with_knot(t))
                    .map_err(|error| match error {
                        NurbsError::Multiplicity(..) => SketchError::KnotMultiplicity(e.name.clone()),
                        _ => SketchError::Degenerate(e.name.clone()),
                    })?;
                self.refine(entity, &e, spline, &curve, knots)
            }
            _ => Err(SketchError::WrongEntityKind(e.name)),
        }
    }

    /// Raises the degree of the spline by control points `entity` by one: every knot once more, the curve the same
    /// ([`pm_geometry::Nurbs::refined`]). Returns the names of the new points, then of the new legs.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for an entity that is no spline by control points; [`SketchError::Degenerate`]
    /// for one without a curve where it was solved; [`SketchError::DegreeLimit`] at the highest degree of a curve of the
    /// kernel.
    pub(crate) fn raise_spline_degree(&mut self, entity: EntityId) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        let EntityGeometry::ControlPointSpline(spline) = &e.geometry else {
            return Err(SketchError::WrongEntityKind(e.name));
        };
        let curve = self.spline_curve_of(&e, entity)?;
        let knots = spline
            .knot_vector()
            .and_then(|k| k.elevated())
            .map_err(|_| SketchError::DegreeLimit(e.name.clone()))?;
        self.refine(entity, &e, spline, &curve, knots)
    }

    /// Converts the spline `entity` into the other kind with the same curve: a spline through points into the cubic by
    /// control points it is, its knots its nodes; a cubic spline by control points (whose inner knots are simple, as it
    /// is C2) into the spline through its points at its knots with its knots as nodes and, if open, the derivatives at
    /// its ends as handles. Returns the names of the new points, then of the new legs.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for an entity that is no spline; [`SketchError::Degenerate`] for a spline
    /// without a curve where it was solved, or a spline through points that its points at its knots would not give;
    /// [`SketchError::NotCubic`] for a spline by control points of another degree.
    pub(crate) fn convert_spline(&mut self, entity: EntityId) -> Result<Vec<Name>, SketchError> {
        let e = self.entity(entity).clone();
        if !e.geometry.is_spline() {
            return Err(SketchError::WrongEntityKind(e.name));
        }
        let curve = self.spline_curve_of(&e, entity)?;
        let Curve::Nurbs(nurbs) = &curve.curve else {
            unreachable!("the curve of a spline is a NURBS curve")
        };
        match &e.geometry {
            EntityGeometry::InterpolatingSpline(spline) => {
                let old = e.geometry.points();
                let (points, mut names) = self.points_at(&old, nurbs.points());
                let new = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
                    points,
                    degree: CUBIC,
                    closed: spline.is_closed(),
                    knots: Some(nurbs.knots().knots().to_vec()),
                });
                names.extend(self.reshape(entity, &e.geometry, new)?);
                Ok(names)
            }
            EntityGeometry::ControlPointSpline(spline) => {
                if spline.degree != CUBIC {
                    return Err(SketchError::NotCubic(e.name));
                }
                // The knots of one range, those at the ends of an open one once; each is simple, as a cubic is C2.
                let all = nurbs.knots().knots();
                let nodes = if spline.closed {
                    all.to_vec()
                } else {
                    all[CUBIC..all.len() - CUBIC].to_vec()
                };
                let at: Vec<Vec3> = nodes[..nodes.len() - usize::from(spline.closed)]
                    .iter()
                    .map(|&t| nurbs.eval(t))
                    .collect();
                let ends = if spline.closed {
                    CubicEnds::Closed
                } else {
                    let (first, last) = (at[0], at[at.len() - 1]);
                    let third = |t: f64| nurbs.derivative(t) * (1.0 / 3.0);
                    CubicEnds::Open([Some(first + third(0.0)), Some(last - third(1.0))])
                };
                // The spline through these points must be the curve: refused before any point is made otherwise.
                let placed = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    points: at.clone(),
                    ends,
                    nodes: Some(nodes.clone()),
                });
                if placed_curve(&placed).is_err() {
                    return Err(SketchError::Degenerate(e.name));
                }
                // The fit points, then the handles.
                let positions = placed.points();
                let (points, mut names) = self.points_at(&spline.points, &positions);
                let new = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
                    ends: match ends {
                        CubicEnds::Open(_) => CubicEnds::Open([Some(points[at.len()]), Some(points[at.len() + 1])]),
                        CubicEnds::Closed => CubicEnds::Closed,
                    },
                    points: points[..at.len()].to_vec(),
                    nodes: Some(nodes),
                });
                let joints = self.smooth_joints_of(entity);
                names.extend(self.reshape(entity, &e.geometry, new)?);
                self.relate_by_legs(entity, &joints);
                Ok(names)
            }
            _ => Err(SketchError::WrongEntityKind(e.name)),
        }
    }

    /// The points of a new form of a spline at `positions`: a point of `old` where one lies within the linear
    /// resolution, each at most once, and a new point elsewhere. Returns them, and the names of the new points.
    ///
    /// # Cost
    /// O(positions · old).
    pub(crate) fn points_at(&mut self, old: &[SketchPointId], positions: &[Vec3]) -> (Vec<SketchPointId>, Vec<Name>) {
        let mut points: Vec<SketchPointId> = Vec::with_capacity(positions.len());
        let mut names = Vec::new();
        for &at in positions {
            let lying = old
                .iter()
                .copied()
                .find(|&q| !points.contains(&q) && self.point(q).position.coincides(at, LINEAR_RESOLUTION));
            points.push(lying.unwrap_or_else(|| {
                let (q, name) = self.insert_point(at);
                names.push(name);
                q
            }));
        }
        (points, names)
    }

    /// Deletes the legs of the old form `old` of the spline `entity` on pairs of points that none of its new forms `new`
    /// has (the spline itself with another form, or its pieces), but for one that another curve has a leg on
    /// ([`Sketch::delete_legs`]); nothing for an entity without legs.
    pub(crate) fn retire_legs(
        &mut self,
        entity: EntityId,
        old: &EntityGeometry<SketchPointId>,
        new: &[EntityGeometry<SketchPointId>],
    ) {
        let kept: Vec<[SketchPointId; 2]> = new.iter().flat_map(EntityGeometry::leg_pairs).collect();
        let gone: Vec<[SketchPointId; 2]> = old
            .leg_pairs()
            .into_iter()
            .filter(|&[a, b]| !kept.iter().any(|&k| k == [a, b] || k == [b, a]))
            .collect();
        self.delete_legs(entity, &gone);
    }

    /// Gives the spline or conic `entity` its new form `new` in place of `old`, of the same curve or a part of it: the
    /// legs at its ends go on ([`Sketch::carry_end_legs`]), it gets those it lacks, and the old form is retired, its
    /// points with their relations as those a cut takes off a curve ([`Sketch::settle_cut_off`]). Returns the names of
    /// the new legs and of the constraints that hold a point of the old form on the curve.
    ///
    /// # Errors
    /// Those of [`Sketch::settle_cut_off`].
    pub(crate) fn reshape(
        &mut self,
        entity: EntityId,
        old: &EntityGeometry<SketchPointId>,
        new: EntityGeometry<SketchPointId>,
    ) -> Result<Vec<Name>, SketchError> {
        let mut names = self.carry_end_legs(entity, &new);
        self.set_geometry(entity, new.clone());
        names.extend(self.add_legs(entity));
        let kept = new.points();
        self.retire_legs(entity, old, &[new]);
        let had = old.points();
        let gone = had.iter().copied().filter(|&p| self.has_point(p) && !kept.contains(&p));
        let gone: Vec<SketchPointId> = gone.collect();
        names.extend(self.settle_cut_off(&gone, old, entity, None)?);
        self.remove_unused(&had);
        Ok(names)
    }

    /// The curve of the spline `e` with the ID `entity` where it was solved.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for an entity without a curve; [`SketchError::Degenerate`] for one whose curve
    /// is degenerate there.
    fn spline_curve_of(&self, e: &Entity, entity: EntityId) -> Result<EntityCurve, SketchError> {
        self.entity_curve(entity)?
            .ok_or_else(|| SketchError::WrongEntityKind(e.name.clone()))
    }

    /// The spline by control points `spline` of `entity` with the knots `knots`, a larger space of its curve `curve`:
    /// the same curve there, with its points by [`Sketch::points_at`].
    fn refine(
        &mut self,
        entity: EntityId,
        e: &Entity,
        spline: &ControlPointSplineEntity<SketchPointId>,
        curve: &EntityCurve,
        knots: pm_geometry::KnotVector,
    ) -> Result<Vec<Name>, SketchError> {
        let Curve::Nurbs(nurbs) = &curve.curve else {
            unreachable!("the curve of a spline by control points is a NURBS curve")
        };
        let refined: NurbsCurve = nurbs
            .refined(Arc::new(knots))
            .map_err(|_| SketchError::Degenerate(e.name.clone()))?;
        let (points, mut names) = self.points_at(&spline.points, refined.points());
        let new = EntityGeometry::ControlPointSpline(ControlPointSplineEntity {
            points,
            degree: refined.knots().degree(),
            closed: spline.closed,
            knots: Some(refined.knots().knots().to_vec()),
        });
        names.extend(self.reshape(entity, &e.geometry, new)?);
        Ok(names)
    }

    /// Inserts a fit point into the spline through points `spline` of `entity` at the parameter `t` of its curve
    /// ([`Sketch::insert_spline_point`]).
    fn insert_fit_point(
        &mut self,
        entity: EntityId,
        e: &Entity,
        spline: &InterpolatingSplineEntity<SketchPointId>,
        curve: &EntityCurve,
        t: f64,
    ) -> Result<Vec<Name>, SketchError> {
        let fit = self.fit_points(&e.geometry);
        // At a fit point (an end of an open spline among them) the point would be there twice.
        if fit.iter().any(|&(node, _)| same_place(curve, node, t)) {
            return Err(SketchError::Degenerate(e.name.clone()));
        }
        let place = fit.partition_point(|&(node, _)| {
            compare_exact(
                node,
                t,
                "nodes against a parameter off every node by more than the resolution",
            ) == Ordering::Less
        });
        let (point, name) = self.insert_point(curve.curve.eval(t));
        let mut points = spline.points.clone();
        points.insert(place, point);
        // Its nodes as its own with the new one: the cubic through one more point of itself at its parameter there is
        // itself. A closed spline returns to its first point at the end of its range.
        let mut nodes: Vec<f64> = fit.iter().map(|&(node, _)| node).collect();
        nodes.insert(place, t);
        if spline.is_closed() {
            nodes.push(curve.t1);
        }
        let new = EntityGeometry::InterpolatingSpline(InterpolatingSplineEntity {
            points,
            ends: spline.ends,
            nodes: Some(nodes),
        });
        let mut names = vec![name];
        names.extend(self.reshape(entity, &e.geometry, new)?);
        Ok(names)
    }
}
