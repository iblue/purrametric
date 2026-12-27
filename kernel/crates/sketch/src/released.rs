//! What the user takes over from an offset.
//!
//! What an offset yields follows its sources ([`DerivationKind::Offset`]), so an entity of it cannot get another extent
//! or another shape and still follow. An edit that gives it one, a cut, an extension, a corner or another form of a
//! spline, takes the entity over first ([`Sketch::own_entity`]): it is one of the user from then on, as an entity of an
//! instance of a pattern that is cut. The rest of the offset goes on following, and its distance can still be changed.
//!
//! | Of the offset | It becomes |
//! |---|---|
//! | a line, an arc, a circle | the same of the user, with its relations |
//! | the parallel of a freeform curve | a spline by control points along it, with the relations a spline takes |
//! | a point no other entity of the offset is on | a point of the user at its place, with its relations |
//! | a point another one is on as well, e.g. a corner | stays a point of the offset, which the entity follows there |
//! | the last entity | the offset goes with it |
//!
//! The parallel is a fixed curve ([`crate::FixedCurveEntity`]) and the spline a fit of it ([`Sketch::spline_along`]).
//! It does not lie exactly where the parallel did, but near enough that nobody sees it, and it passes exactly
//! through its ends and through every point of the sketch that lies on the parallel: a line that ended on the curve
//! ends on it still, and an area it closed stays closed.
//!
//! The entity and the points keep their IDs. The entity is named as a piece of what it was, so that references find it,
//! and a point as a new one.
//!
//! **What was taken over is not yielded again.** The offset still yields it, whenever its sources or its distance
//! change, and the derivation keeps what it was ([`Derivation::released`]) to leave it out ([`Sketch::still_yielded`]),
//! with the points nothing else of the offset is on. It is found among what is yielded now as the entities of the
//! sketch are, together with them ([`crate::tracking`]); where its source is in several pieces now, all of them were
//! taken over.

use std::borrow::Cow;

use pm_geometric_algorithms::prelude::*;
use pm_geometric_algorithms::{Rebuild, RebuildMethod};
use pm_geometry::{ChainPiece, CurveChain, CurveEval};
use pm_naming::{Name, Relation};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, clamp_exact, classify, compare_with_tolerance};

use crate::constraint::Constraint;
use crate::derivation::{DerivationKind, Derived};
use crate::entity::{ControlPointSplineEntity, EntityGeometry, FixedCurveEntity};
use crate::error::SketchError;
use crate::id::{DerivationId, EntityId, SketchPointId};
use crate::sketch::Sketch;
use crate::tracking::{Image, Place, Tracked, tracked};

/// The degree of the spline that takes the place of a parallel: the lowest that is C2 over any number of control
/// points, and the one that converts into a spline through points ([`Sketch::convert_spline`]).
const DEGREE: usize = 3;

/// How far the spline that takes the place of a parallel may lie from it, as a share of its length: a tenth of a pixel
/// where the whole curve fills a screen of a thousand pixels, so nobody sees it move. The curve as an offset has it
/// lies within a tenth of the linear resolution of the exact parallel, and has a hundred control points and more for
/// it, with which nobody shapes a curve; this share leaves about ten to thirty.
const DEVIATION_SHARE: f64 = 1e-4;

/// The most the spline that takes the place of a parallel lies from it, however long it is, in mm: a hundredth, below
/// what parts are commonly made to.
const LARGEST_DEVIATION: f64 = 1e-2;

/// The share of the deviation that is left to the fit; the rest is for the move onto the points on the parallel, which
/// lie from the fit by at most what the fit deviates. Half: the move is about as large as that.
const FIT_SHARE: f64 = 0.5;

/// The least deviation that is asked of the spline that takes the place of a parallel, however short it is: four times
/// the linear resolution, so that the share of the fit is twice that, as a rebuild takes a tolerance above it.
const LEAST_DEVIATION: f64 = 2.0 / FIT_SHARE * LINEAR_RESOLUTION;

/// By how much the deviation is lowered where the control points of the fit are too few to pass through every point on
/// the parallel: a quarter, which a cubic fit, whose error falls with the fourth power of its spans, meets with about
/// 1.4 times as many.
const NEXT_DEVIATION: f64 = 0.25;

/// How many control points at an end of a spline say where it ends and in which direction.
const END_CONTROLS: usize = 2;

/// An entity of an offset that the user took over: what the offset goes by to leave it out (module doc).
///
/// Invariant: `name` is one the derivation that keeps it gives ([`crate::Derivation::yielded_name`]). Established by
/// the edit that takes the entity over and by the update of the derivation.
///
/// # Cost
/// 72 bytes and a shared name.
#[derive(Clone, Debug, PartialEq)]
pub struct ReleasedEntity {
    /// The name the offset yielded it under.
    pub name: Name,
    /// Where the offset yielded it, in the coordinates of the sketch: a curve at its start, its middle and its end, a
    /// circle at the ends of a diameter and its centre.
    pub place: [Vec3; 3],
}

impl Sketch {
    /// Makes an entity of an offset one of the user (module doc). Nothing for an entity of no offset.
    ///
    /// # Returns
    /// The names of the points and the legs of a spline that takes the place of a parallel, in this order.
    ///
    /// # Errors
    /// Those of [`Sketch::spline_along`].
    ///
    /// # Cost
    /// O(entities + constraints) per point of the offset, and that of [`Sketch::spline_along`].
    pub(crate) fn own_offset_entity(&mut self, id: EntityId) -> Result<Vec<Name>, SketchError> {
        let Some(offset) = self.offset_of(id) else {
            return Ok(Vec::new());
        };
        let entity = self.entity(id).clone();
        let released = ReleasedEntity {
            name: entity.name.clone(),
            place: self.place_of(id).0,
        };
        self.derivations_arena_mut().get_mut(offset).released.push(released);
        self.free_taken_entity(id);
        self.leave_bare_points(offset);
        if self.derived_entities(offset).is_empty() {
            self.remove_derivation(offset);
        }
        let EntityGeometry::FixedCurve(parallel) = &entity.geometry else {
            return Ok(Vec::new());
        };
        // The points at its ends keep their IDs, whether they are its own now or not.
        let (spline, mut names) = self.spline_along(&entity.name, parallel)?;
        names.extend(self.reshape(id, &entity.geometry, EntityGeometry::ControlPointSpline(spline))?);
        self.drop_what_no_spline_takes(id)?;
        Ok(names)
    }

    /// The offset the entity belongs to; none for one of the user, of an instance, of another turn or of another kind
    /// of derivation, whose entities are the images of their sources and never the user's own.
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn offset_of(&self, id: EntityId) -> Option<DerivationId> {
        self.offset_among(&self.entity(id).derivations)
    }

    /// Whether the point belongs to an offset, so that the end of an entity that is on it can be let go of it
    /// ([`Sketch::detach_end`]).
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn is_of_offset(&self, id: SketchPointId) -> bool {
        self.offset_among(&self.point(id).derivations).is_some()
    }

    /// The offset among `derivations`, those of one object.
    fn offset_among(&self, derivations: &[DerivationId]) -> Option<DerivationId> {
        let is_offset = |id: &&DerivationId| matches!(self.derivation(**id).kind, DerivationKind::Offset { .. });
        derivations.iter().find(is_offset).copied()
    }

    /// The spline by control points along `parallel`, the curve of an offset called `name`: the cubic over even knots
    /// with a small number of control points that lies within [`DEVIATION_SHARE`] of its length of it, at most
    /// [`LARGEST_DEVIATION`], with the same ends and the same tangents there, or periodic for a closed curve, and
    /// passes through every point of the sketch on it. Where many points lie on it, it lies nearer, as it needs more
    /// control points for them. A curve that ends where it starts with a corner gets two points there, as a spline has
    /// no point twice.
    ///
    /// # Returns
    /// The spline, on new points between its ends, with their names.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] with the curve where no such spline is found.
    ///
    /// # Cost
    /// A projection per point of the sketch near the curve, and per deviation tried, mostly one, that of a rebuild by a
    /// tolerance ([`GeometricAlgorithmsChain::rebuilt`]), about ten fits.
    fn spline_along(
        &mut self,
        name: &Name,
        parallel: &FixedCurveEntity<SketchPointId>,
    ) -> Result<(ControlPointSplineEntity<SketchPointId>, Vec<Name>), SketchError> {
        let degenerate = || SketchError::Degenerate(name.clone());
        let (curve, t0, t1) = (&*parallel.curve, parallel.t0, parallel.t1);
        let length = curve.length(t0, t1).map_err(|_| degenerate())?;
        let mut deviation = clamp_exact(
            length * DEVIATION_SHARE,
            LEAST_DEVIATION,
            LARGEST_DEVIATION,
            "a tolerance chosen between two bounds: at a tie it is that bound either way",
        );
        let closed = parallel.ends.is_none();
        let chain = CurveChain::new(vec![ChainPiece::new(curve.clone(), t0, t1, false)], closed);
        let on_it = self.places_on(parallel);
        let at = loop {
            if let Some(controls) = controls_along(&chain, &on_it, deviation) {
                break controls;
            }
            let next = deviation * NEXT_DEVIATION;
            deviation = match compare_with_tolerance(next, LEAST_DEVIATION, LINEAR_RESOLUTION) {
                Comparison::Less => return Err(degenerate()),
                Comparison::Within | Comparison::Greater => next,
            };
        };
        let mut names = Vec::new();
        let mut new = |sketch: &mut Sketch, position: Vec3| {
            let (point, name) = sketch.insert_point(position);
            names.push(name);
            point
        };
        let points = match parallel.ends {
            None => at.iter().map(|&position| new(self, position)).collect(),
            Some([start, end]) => {
                let mut points = vec![start];
                points.extend(at[1..at.len() - 1].iter().map(|&position| new(self, position)));
                points.push(if start == end { new(self, curve.eval(t1)) } else { end });
                points
            }
        };
        let spline = ControlPointSplineEntity {
            points,
            degree: DEGREE,
            closed,
            knots: None,
        };
        Ok((spline, names))
    }

    /// The places of the points of the sketch that lie on `parallel` between its ends, each once.
    ///
    /// # Cost
    /// O(points), and a projection for each within the box of the curve.
    fn places_on(&self, parallel: &FixedCurveEntity<SketchPointId>) -> Vec<Vec3> {
        let (curve, t0, t1) = (&*parallel.curve, parallel.t0, parallel.t1);
        let near = curve.bounding_box(t0, t1).expanded(LINEAR_RESOLUTION);
        let ends = parallel.ends.iter().flat_map(|_| [t0, t1]).map(|t| curve.eval(t));
        let mut known: Vec<Vec3> = ends.collect();
        let at_ends = known.len();
        for (_, point) in self.points() {
            let place = point.position;
            if near.contains(place)
                && !known.iter().any(|&other| place.coincides(other, LINEAR_RESOLUTION))
                && classify(curve.project(place, t0, t1).1, LINEAR_RESOLUTION) != Comparison::Greater
            {
                known.push(place);
            }
        }
        known.split_off(at_ends)
    }

    /// Deletes the constraints of `id`, a fixed curve until now and a spline since, that no spline takes
    /// ([`Sketch::check_constraint`]), e.g. a point held on it; those of its copies on other turns as well, which
    /// become splines with it. No pattern repeats a fixed curve, so it has no instances.
    ///
    /// # Errors
    /// Those of [`Sketch::recopy`].
    ///
    /// # Cost
    /// O(constraints + entities) per copy.
    fn drop_what_no_spline_takes(&mut self, id: EntityId) -> Result<(), SketchError> {
        self.drop_refused_relations(id);
        for copy in self.copies_of_entity(id) {
            for c in self.constraints_on_entity(copy) {
                let of_original = |e: &EntityId| if *e == copy { id } else { *e };
                let same: Constraint<_, _> = self.constraint(c).constraint.map(|p| *p, of_original);
                if self.check_constraint(&same).is_err() {
                    self.delete_constraint(c);
                }
            }
            self.recopy(copy)?;
        }
        Ok(())
    }

    /// What `derived`, everything the sources of the derivation `id` give now, leaves of it to yield: all but what the
    /// user took over (module doc), and the points only that is on.
    ///
    /// # Parameters
    /// - `derived`: the whole yield.
    /// - `relate`: how the object of today with the second name relates to the one the sketch knows by the first.
    ///
    /// # Returns
    /// What is left, `derived` itself where nothing was taken over, and what was taken over as it is called and lies
    /// now, in its order, followed by the further pieces it is in now.
    ///
    /// # Cost
    /// O(1) where nothing was taken over; else that of [`tracked`] and O(entities · points) of the yield.
    pub(crate) fn still_yielded<'a>(
        &self,
        id: DerivationId,
        derived: &'a Derived,
        relate: &impl Fn(&Name, &Name) -> Relation,
    ) -> (Cow<'a, Derived>, Vec<ReleasedEntity>) {
        let derivation = self.derivation(id);
        let mut released = derivation.released.clone();
        if released.is_empty() {
            return (Cow::Borrowed(derived), released);
        }
        let now = self.entity_images(id, derived);
        let image = |r: &ReleasedEntity| self.named_image(id, &r.name, Place(r.place));
        let had_released: Vec<Option<Image>> = released.iter().map(image).collect();
        let mut had: Vec<Option<Image>> = self
            .derived_entities(id)
            .into_iter()
            .map(|e| self.entity_image(id, e))
            .collect();
        let living = had.len();
        had.extend(had_released.iter().cloned());
        let as_yielded = |at: usize| ReleasedEntity {
            name: derivation.yielded_name(&derived.entities[at].key),
            place: now[at].place.0,
        };
        let mut goes_on = vec![false; now.len()];
        let mut is_out = vec![false; now.len()];
        for (i, went) in tracked(&had, &now, relate).into_iter().enumerate() {
            let Tracked::At { at, .. } = went else { continue };
            match i.checked_sub(living) {
                None => goes_on[at] = true,
                Some(k) => {
                    is_out[at] = true;
                    released[k] = as_yielded(at);
                }
            }
        }
        for at in 0..now.len() {
            let is_piece_of = |image: &Image| {
                let relations = now[at].stems.iter().map(|stem| relate(&image.stems[0], stem));
                matches!(
                    relations.fold(Relation::Disjoint, Relation::better),
                    Relation::Same | Relation::Inside
                )
            };
            if !goes_on[at] && !is_out[at] && had_released.iter().flatten().any(is_piece_of) {
                is_out[at] = true;
                released.push(as_yielded(at));
            }
        }
        (Cow::Owned(derived.without_entities(&is_out)), released)
    }

    /// Where the entity lies ([`Place`]).
    ///
    /// # Preconditions
    /// The entity is of a kind a derivation yields.
    fn place_of(&self, id: EntityId) -> Place {
        crate::taken::place(&self.entity(id).geometry, |&p| self.point(p).position)
    }

    /// Lets go of the points of the derivation `id` that no entity of it is on any more ([`Sketch::leave_point`]).
    ///
    /// # Cost
    /// O(points · entities), and that of [`Sketch::leave_point`] per such point.
    pub(crate) fn leave_bare_points(&mut self, id: DerivationId) {
        for point in self.derived_points(id) {
            let mut on = self.entities_on_point(point).into_iter();
            if !on.any(|e| self.entity(e).derivations.contains(&id)) {
                self.leave_point(point, id);
            }
        }
    }

    /// Makes a point of the derivation `id` that nothing of it is on any more one of the user, at its place and with a
    /// new name, where something uses it, and removes it otherwise. One that other derivations yield as well stays
    /// theirs.
    ///
    /// # Cost
    /// O(entities + constraints + points).
    pub(crate) fn leave_point(&mut self, point: SketchPointId, id: DerivationId) {
        let others = crate::taken::without(&self.point(point).derivations, id);
        if !others.is_empty() {
            self.set_point_derivations(point, others);
        } else if self.is_point_used(point) {
            self.free_taken_point(point);
        } else {
            self.remove_point(point);
        }
    }
}

/// The control points of a cubic over even knots that lies within `deviation` of the one curve of `chain`, with its
/// ends and its tangents there, and passes through `on_it`; none where it is not found with that deviation.
///
/// # Preconditions
/// The share of the fit in the deviation lies above the linear resolution; the places lie on the curve, none at an end
/// and no two at one place.
///
/// # Cost
/// That of a rebuild by a tolerance, a projection per place and [`pm_geometry::SplineData::through`].
fn controls_along(chain: &CurveChain, on_it: &[Vec3], deviation: f64) -> Option<Vec<Vec3>> {
    let rebuild = Rebuild {
        degree: DEGREE as u32,
        method: RebuildMethod::Tolerance(deviation * FIT_SHARE),
        hold_ends: true,
        hold_tangents: true,
        keep_corners: false,
    };
    let rebuilt = chain.rebuilt(&[], &rebuild).ok().filter(|rebuilt| rebuilt.reached())?;
    let data = rebuilt.data();
    let fit = data.chain().ok()?;
    let [piece] = fit.pieces() else {
        unreachable!("a cubic with simple knots is one piece");
    };
    let feet = on_it.iter().map(|&p| (piece.curve.project(p, piece.t0, piece.t1).0, p));
    let through = data.through(&feet.collect::<Vec<_>>(), END_CONTROLS).ok()?;
    let moved = data.points().iter().zip(through.points()).map(|(a, b)| a.dist(*b));
    let is_near = |by: f64| {
        let left = deviation * (1.0 - FIT_SHARE);
        compare_with_tolerance(by, left, LINEAR_RESOLUTION) != Comparison::Greater
    };
    moved.into_iter().all(is_near).then(|| through.points().to_vec())
}
