//! Offsets of entities of the sketch itself (Offset Entities on what is drawn in the open sketch): derivations whose
//! sources are entities of the same sketch ([`Derivation::own`]).
//!
//! **What it is.** The sketch computes what such an offset yields from its entities as they lie, by the rules every
//! offset has ([`crate::offset`]): the parallel at the distance, in closed form for lines, arcs and circles, a fixed
//! Curve for every other kind. It is geometry of a derivation: an edit of it goes to its entities or its distance.
//!
//! **How it follows.** An offset is no given but a consequence, so the solver has its points and radii as unknowns,
//! held by equations to the entities they follow from ([`OffsetCondition`]): a relation between an entity and its own
//! offset, or a line that joins the two, moves both. The curve between the points is computed anew where a solve ends,
//! and the solve goes on from there until everything in the sketch holds on it ([`crate::solve`]). A curve that holds
//! something but by its ends, a point on the offset of a spline say, lies still while a solve runs.
//!
//! **What holds a point of an offset:**
//!
//! | Point | Condition |
//! |---|---|
//! | the moved end of an entity: free, at a tangent or a rounded corner | its end, the distance along the normal |
//! | an inner corner, where two parallels cross | the distance from the one entity, and that from the other |
//! | the centre of an arc or a circle, of a rounded corner | the centre of the entity, the corner |
//! | the middle of an arc | half way along the arc between its ends |
//! | the radius of a circle | that of the entity and the distance |
//!
//! **The side** is that of the entity, not of the chain: it is found when the offset is made and kept with every entity
//! ([`OffsetSource::is_left`]). A chain that is opened or cut goes on on its side.
//!
//! **No circle.** An entity of an offset may end on another offset, or be one of its curves; one that ends on its own
//! offset, straight or through others, is refused ([`Sketch::offsets_in_order`]).
//!
//! **Edits of the entities.** Pieces of an entity that is split or trimmed take its place; a fillet or a chamfer
//! between two entities of an offset joins it. An entity that goes leaves the offset, and with the last one the offset
//! goes.
//!
//! **Edits of the offset.** An edit of a curve of the offset makes it one of the user ([`crate::released`]), as with an
//! offset of objects outside. The corner it had with a neighbour that goes on following stays where the offset has it:
//! at the distance from both entities, that of the neighbour and that of the curve taken over.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::{CurveEval, PointChange};
use pm_naming::{Name, NameBody, Relation, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Mat3, Vec3, compare_exact, compare_with_tolerance, equal_exact};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::curve::placed_curve;
use crate::curve_change::{CurveChange, LaidCurve};
use crate::derivation::{Derivation, DerivationKind, Derived, DerivedKey, OffsetSides, OffsetSource};
use crate::entity::EntityGeometry;
use crate::error::SketchError;
use crate::id::{DerivationId, EntityId, SketchObject, SketchPointId};
use crate::sketch::Sketch;
use crate::solve::{Diagnosis, solve};
use crate::taken::TakenName;

/// A place on an entity from which an offset is measured; `K` names a point.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct OffsetFoot<K> {
    /// The curve of the entity.
    pub curve: LaidCurve<K>,
    /// The place on it, as a share of its range from its start: it stays there while the entity moves. What is measured
    /// from it across the curve is exact to the first order, whatever the share is off by.
    pub share: f64,
}

/// An [`OffsetFoot`] as it lies.
pub(crate) struct LaidFoot<K> {
    /// The place on the curve.
    pub place: Vec3,
    /// The unit tangent there.
    pub tangent: Vec3,
    /// How the place (`place`) and the unit tangent (`rate`) change with each point of the curve.
    pub changes: Vec<(K, PointChange)>,
}

impl<K: Copy> OffsetFoot<K> {
    /// The foot where the points of the curve lie `at`; none where they give no curve or one without a tangent there.
    ///
    /// # Cost
    /// That of the curve, and O(points) with an allocation for each.
    pub fn laid(&self, at: impl Fn(K) -> Vec3) -> Option<LaidFoot<K>> {
        let geometry = self.curve.lying(at);
        let placed = placed_curve(&geometry).ok().flatten()?;
        let t = placed.t0 + (placed.t1 - placed.t0) * self.share;
        let rate = placed.curve.derivative(t);
        let tangent = rate.normalized()?;
        let across = (Mat3::IDENTITY - Mat3::outer_product(tangent, tangent)) * (1.0 / rate.length());
        let changes = CurveChange::of(&geometry, &placed)?.at(t);
        let turned = |change: PointChange| PointChange {
            place: change.place,
            rate: across * change.rate,
        };
        Some(LaidFoot {
            place: placed.curve.eval(t),
            tangent,
            changes: self
                .curve
                .points()
                .into_iter()
                .zip(changes.into_iter().map(turned))
                .collect(),
        })
    }

    /// The same foot with every point named by `f`.
    pub fn map<Q>(&self, f: impl Fn(K) -> Q) -> OffsetFoot<Q> {
        OffsetFoot {
            curve: self.curve.map(f),
            share: self.share,
        }
    }
}

/// What holds a point or a radius of an offset to the entities it follows from (see the module).
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum OffsetCondition {
    /// The point lies `across` to the left of the entity from its end `end`, and `along` it.
    End {
        point: SketchPointId,
        end: SketchPointId,
        foot: OffsetFoot<SketchPointId>,
        along: f64,
        across: f64,
    },
    /// The point lies `across` to the left of the entity.
    Beside {
        point: SketchPointId,
        foot: OffsetFoot<SketchPointId>,
        across: f64,
    },
    /// The point lies at another one.
    At { point: SketchPointId, of: SketchPointId },
    /// The middle of the arc lies half way between its ends.
    Middle { arc: EntityId },
    /// The radius of the circle is `by` more than that of the circle `of`.
    Radius { circle: EntityId, of: EntityId, by: f64 },
}

/// `wanted`, or `measured` where the two are one within the linear resolution. What an offset yields is a fit, or half
/// way between two points that coincide: the condition holds what is there, and a solved sketch stays to the last
/// digit.
fn as_yielded(measured: f64, wanted: f64) -> f64 {
    match compare_with_tolerance(measured, wanted, LINEAR_RESOLUTION) {
        Comparison::Within => measured,
        Comparison::Less | Comparison::Greater => wanted,
    }
}

/// Whether what is called `name` is `whole`, a piece cut off it, or made of a piece as `whole` is of the whole, e.g. its
/// image in the same instance of a pattern.
///
/// # Cost
/// O(nodes of the names).
fn is_cut_off(name: &Name, whole: &Name) -> bool {
    if name == whole {
        return true;
    }
    match (name.body(), whole.body()) {
        (NameBody::Linked { base, .. }, _) => is_cut_off(base, whole),
        (
            NameBody::Created { creator, role, sources },
            NameBody::Created {
                creator: of,
                role: as_role,
                sources: wholes,
            },
        ) => {
            (creator, role, sources.len()) == (of, as_role, wholes.len())
                && sources.iter().zip(wholes).all(|(name, whole)| is_cut_off(name, whole))
        }
        _ => false,
    }
}

/// How the entity of today called `now` relates to the one a derivation knows as `had`, by the names alone: a piece is
/// inside what it was cut off.
fn relation_of_pieces(had: &Name, now: &Name) -> Relation {
    match (had == now, is_cut_off(now, had), is_cut_off(had, now)) {
        (true, _, _) => Relation::Same,
        (false, true, _) => Relation::Inside,
        (false, false, true) => Relation::Contains,
        (false, false, false) => Relation::Disjoint,
    }
}

/// The key of the image of an object of the sketch.
fn key_of(name: &Name) -> DerivedKey {
    DerivedKey::new(Token::Projected, vec![name.clone()])
}

impl Sketch {
    /// The offsets of entities of this sketch, ascending by ID.
    pub(crate) fn own_offsets(&self) -> impl Iterator<Item = (DerivationId, &Derivation)> + '_ {
        self.derivations().filter(|(_, d)| !d.own.is_empty())
    }

    /// The offsets of entities of this sketch, each after those whose curves or points its entities have, from which
    /// they follow; else ascending by ID.
    ///
    /// # Errors
    /// [`SketchError::OffsetOfItself`] with the first offset that follows from itself.
    ///
    /// # Cost
    /// O(offsets · points of their entities · log).
    pub(crate) fn offsets_in_order(&self) -> Result<Vec<DerivationId>, SketchError> {
        let ids: BTreeSet<DerivationId> = self.own_offsets().map(|(id, _)| id).collect();
        let mut needs: BTreeMap<DerivationId, BTreeSet<DerivationId>> = BTreeMap::new();
        for &id in &ids {
            let own = &self.derivation(id).own;
            let entities = own.iter().filter(|s| self.try_entity(s.entity).is_some());
            let from = entities.flat_map(|s| self.derivations_behind(s.entity));
            needs.insert(id, from.filter(|d| ids.contains(d)).collect());
        }
        let mut order = Vec::with_capacity(ids.len());
        while let Some((&first, _)) = needs.first_key_value() {
            let is_ready = |(_, needs): &(&DerivationId, &BTreeSet<DerivationId>)| needs.is_empty();
            let Some((&next, _)) = needs.iter().find(is_ready) else {
                // Going back from any of them ends in a circle: every one left needs another one left.
                let mut seen = BTreeSet::new();
                let mut at = first;
                while seen.insert(at) {
                    at = *needs[&at].first().expect("no offset that is left is ready");
                }
                return Err(SketchError::OffsetOfItself(self.derivation(at).name.clone()));
            };
            needs.remove(&next);
            for others in needs.values_mut() {
                others.remove(&next);
            }
            order.push(next);
        }
        Ok(order)
    }

    /// The derivations that yield the entity, or a point of it, or what these are instances or copies of.
    fn derivations_behind(&self, entity: EntityId) -> Vec<DerivationId> {
        let mut behind = Vec::new();
        let mut next = Some(entity);
        while let Some(id) = next {
            let entity = self.entity(id);
            behind.extend(&entity.derivations);
            for p in entity.geometry.points() {
                let mut next = Some(p);
                while let Some(id) = next {
                    let point = self.point(id);
                    behind.extend(&point.derivations);
                    next = point.instance.map(|i| i.of).or(point.copy.map(|copy| copy.of));
                }
            }
            next = entity.instance.map(|i| i.of).or(entity.copy.map(|copy| copy.of));
        }
        behind
    }

    /// Whether something that belongs to `derivations` follows entities of this sketch.
    pub(crate) fn follows_own(&self, derivations: &[DerivationId]) -> bool {
        derivations.iter().any(|&d| !self.derivation(d).own.is_empty())
    }

    /// Whether the sketch has an offset of the entity.
    ///
    /// # Cost
    /// O(entities of the offsets).
    pub(crate) fn is_offset(&self, entity: EntityId) -> bool {
        self.own_offsets()
            .any(|(_, d)| d.own.iter().any(|s| s.entity == entity))
    }

    /// Makes an offset of entities of this sketch by `distance`, outward of a closed chain and to the left of an open
    /// one, and returns the names of its objects: the derivation, its entities, its points. A copy on another turn of a
    /// Surface Sketch stands for its original, and an entity named twice counts once.
    ///
    /// # Preconditions
    /// There is an entity; `distance` is finite and not zero; the sketch is planar.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] with an entity that has no parallel at the distance ([`Derived::offset`]), or
    /// that is a point, a plane or a text.
    ///
    /// # Cost
    /// That of [`Derived::offset`].
    pub(crate) fn offset_entities(
        &mut self,
        distance: f64,
        entities: &[EntityId],
        construction: bool,
    ) -> Result<Vec<Name>, SketchError> {
        assert!(!entities.is_empty(), "something is offset");
        let kind = DerivationKind::offset(distance, OffsetSides::LeftOfOrder)
            .expect("an offset has a finite distance not zero");
        let mut seen = BTreeSet::new();
        let mut own = Vec::with_capacity(entities.len());
        for &entity in entities {
            let entity = self.entity(entity).copy.map_or(entity, |copy| copy.of);
            if !has_parallel(&self.entity(entity).geometry) {
                return Err(SketchError::NotOffsettable(self.entity(entity).name.clone()));
            }
            if seen.insert(entity) {
                own.push(OffsetSource { entity, is_left: false });
            }
        }
        let sides = self.taken_as_is(&own).sides()?;
        for (source, is_left) in own.iter_mut().zip(sides) {
            source.is_left = is_left;
        }
        let name = self.new_entity_name(kind.token());
        let id = self.insert_derivation(Derivation {
            name,
            kind,
            sources: Vec::new(),
            own,
            construction,
            held: false,
            released: Vec::new(),
        });
        let derived = self.yield_of_own(id)?;
        self.first_yield(id, &derived)
    }

    /// Changes the distance of an offset of entities of this sketch. What it still yields keeps its name, its ID and
    /// the constraints on it. The entities stay where they are if the constraints allow it
    /// ([`Sketch::with_offsets_moved_alone`]).
    ///
    /// # Preconditions
    /// `distance` is finite and not zero.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] for a derivation from outside the sketch; [`SketchError::NotOffsettable`] as
    /// [`Sketch::offset_entities`]; those of [`Sketch::bring_up_to_date`].
    ///
    /// # Cost
    /// That of [`Sketch::bring_up_to_date`] and of [`Derived::offset`].
    pub(crate) fn set_offset_distance(&mut self, id: DerivationId, distance: f64) -> Result<(), SketchError> {
        let derivation = self.derivation(id);
        if derivation.own.is_empty() {
            return Err(SketchError::WrongEntityKind(derivation.name.clone()));
        }
        let kind = DerivationKind::offset(distance, OffsetSides::LeftOfOrder)
            .expect("an offset has a finite distance not zero");
        self.derivations_arena_mut().get_mut(id).kind = kind;
        let derived = self.yield_of_own(id)?;
        self.bring_up_to_date(&[(id, &derived)], &relation_of_pieces)?;
        Ok(())
    }

    /// This sketch with the offsets whose distance is another than in `before` moved, and with them what hangs on them,
    /// while the entities they are of stay where they are; the sketch as it is where the constraints do not allow that,
    /// and where no distance changed.
    ///
    /// A solve moves everything as little as possible, and would share a new distance out between what hangs on the
    /// offset, e.g. a curve of it that the user took over, and the entities it is of. From the sketch this returns it
    /// has nothing left to move.
    ///
    /// # Cost
    /// O(derivations + points); with a changed distance, a solve and the copy of the sketch.
    pub(crate) fn with_offsets_moved_alone(self, before: &Sketch) -> Sketch {
        let was: BTreeMap<DerivationId, DerivationKind> = before.derivations().map(|(id, d)| (id, d.kind)).collect();
        let is_changed = |id: DerivationId, d: &Derivation| was.get(&id).is_some_and(|kind| *kind != d.kind);
        let changed = self.derivations().filter(|&(id, d)| is_changed(id, d));
        let sources: BTreeSet<EntityId> = changed.flat_map(|(_, d)| d.own.iter().map(|s| s.entity)).collect();
        if sources.is_empty() {
            return self;
        }
        let mut held = self.clone();
        let mut points = BTreeSet::new();
        for source in sources {
            let geometry = &self.entity(source).geometry;
            points.extend(geometry.points());
            if let EntityGeometry::Circle(circle) = geometry {
                held.insert_constraint(Constraint::Value(ValueConstraint::Radius {
                    circle: source,
                    value: circle.radius,
                }));
            }
        }
        for point in points {
            held.insert_constraint(Constraint::Geometric(GeometricConstraint::Fix { point }));
        }
        let Ok(solved) = solve(&held, before.into(), &[], Diagnosis::Worst) else {
            return self;
        };
        let mut moved = self;
        // Only what moved is written, the rest stays shared with the sketch before.
        for (id, point) in solved.sketch.points() {
            if !equal_exact(
                &moved.point(id).position,
                &point.position,
                "a position against the copy taken before the solve: moved or not",
            ) {
                moved.set_position(id, point.position);
            }
        }
        for (id, entity) in solved.sketch.entities() {
            if let EntityGeometry::Circle(circle) = &entity.geometry
                && !equal_exact(
                    &moved.entity(id).geometry,
                    &entity.geometry,
                    "a circle against the copy taken before the solve: changed or not",
                )
            {
                moved.set_radius(id, circle.radius);
            }
        }
        moved
    }

    /// Gives the offset `id` of a content the entities it is of, all of which are in the sketch already.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for an entity the content lacks or has as an object
    /// of another class, or that has no parallel.
    ///
    /// # Cost
    /// O(entities · log).
    pub(crate) fn restore_offset(&mut self, id: DerivationId, own: Vec<OffsetSource<Name>>) -> Result<(), SketchError> {
        let mut restored = Vec::with_capacity(own.len());
        for OffsetSource { entity: name, is_left } in own {
            let entity = self.entity_id(&name)?;
            let there = self.entity(entity);
            if !has_parallel(&there.geometry) {
                return Err(SketchError::WrongEntityKind(name));
            }
            restored.push(OffsetSource { entity, is_left });
        }
        self.derivations_arena_mut().get_mut(id).own = restored;
        Ok(())
    }

    /// The entities `own` as a derivation would take them where they lie, each named after itself.
    ///
    /// # Cost
    /// O(points²) to find the shared ones.
    fn taken_as_is(&self, own: &[OffsetSource<EntityId>]) -> Derived {
        let mut taken = Derived::default();
        for source in own {
            let entity = self.entity(source.entity);
            let mut at: BTreeMap<SketchPointId, usize> = BTreeMap::new();
            for p in entity.geometry.points() {
                let point = self.point(p);
                at.insert(p, taken.point(key_of(&point.name), point.position));
            }
            taken.entity(key_of(&entity.name), entity.geometry.map(|p| at[p]));
        }
        taken
    }

    /// What the offset `id` of entities of this sketch yields as they lie.
    ///
    /// # Preconditions
    /// The derivation is one, and its entities exist.
    ///
    /// # Errors
    /// Those of [`Derived::offset`].
    ///
    /// # Cost
    /// That of [`Derived::offset`].
    fn yield_of_own(&self, id: DerivationId) -> Result<Derived, SketchError> {
        let derivation = self.derivation(id);
        let is_left: Vec<bool> = derivation.own.iter().map(|s| s.is_left).collect();
        self.taken_as_is(&derivation.own)
            .offset_to_sides(distance_of(derivation), &is_left)
    }

    /// Brings the offsets of entities of this sketch up to date with them, and the patterns and copies with what that
    /// adds or removes.
    ///
    /// # Returns
    /// Whether anything of them changed.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] with an entity that has no parallel at the distance where it lies now; those of
    /// [`Sketch::offsets_in_order`], of [`Sketch::bring_up_to_date`], of [`Sketch::settle_patterns`] and of
    /// [`Sketch::settle_copies`].
    ///
    /// # Cost
    /// Nothing in a sketch without such an offset; else that of [`Derived::offset`] per offset, and that of
    /// [`Sketch::bring_up_to_date`] for one that lies elsewhere.
    pub(crate) fn bring_offsets(&mut self) -> Result<bool, SketchError> {
        self.settle_offsets();
        let ids = self.offsets_in_order()?;
        let (mut moved, mut is_other) = (false, false);
        for id in ids {
            let derived = self.yield_of_own(id)?;
            let (left, released) = self.still_yielded(id, &derived, &relation_of_pieces);
            if left.entities.is_empty() {
                self.remove_derivation(id);
                (moved, is_other) = (true, true);
                continue;
            }
            if self.has_exactly(id, &left) {
                self.derivations_arena_mut().get_mut(id).released = released;
                continue;
            }
            let (_, update) = self.bring_up_to_date(&[(id, &derived)], &relation_of_pieces)?;
            is_other |= update.changed;
            is_other |= self.let_go_unused(&update.accompanying);
            moved = true;
        }
        if is_other {
            self.release_relations();
            self.settle_patterns()?;
            self.settle_copies()?;
        }
        Ok(moved)
    }

    /// Whether what the derivation `id` has is `derived`, what is left of its yield, to the last digit and under its
    /// names.
    ///
    /// # Cost
    /// O(points + entities) of the sketch, and a name per yielded object.
    fn has_exactly(&self, id: DerivationId, derived: &Derived) -> bool {
        let derivation = self.derivation(id);
        let object = |key: &DerivedKey| self.object(&derivation.yielded_name(key)).ok();
        let same_point = |p: &crate::derivation::DerivedPoint| match object(&p.key) {
            Some(SketchObject::Point(point)) => equal_exact(
                &self.point(point).position,
                &p.position,
                "a place against the one computed again from the same entities: they are the same where nothing moved",
            ),
            _ => false,
        };
        let same_entity = |e: &crate::derivation::DerivedEntity| match object(&e.key) {
            Some(SketchObject::Entity(entity)) => equal_exact(
                &self.entity(entity).geometry.map(|&p| self.point(p).position),
                &e.geometry.map(|&p| derived.points[p].position),
                "a curve against the one computed again from the same entities: they are the same where nothing moved",
            ),
            _ => false,
        };
        self.derived_points(id).len() == derived.points.len()
            && self.derived_entities(id).len() == derived.entities.len()
            && derived.points.iter().all(same_point)
            && derived.entities.iter().all(same_entity)
    }

    /// Lets the offsets forget entities that are gone; one with none left goes.
    fn settle_offsets(&mut self) {
        let ids: Vec<DerivationId> = self.own_offsets().map(|(id, _)| id).collect();
        for id in ids {
            let there: Vec<OffsetSource<EntityId>> = self.derivation(id).own.clone();
            let kept: Vec<_> = there.iter().filter(|s| self.has_entity(s.entity)).cloned().collect();
            if kept.is_empty() {
                self.remove_derivation(id);
            } else if kept.len() < there.len() {
                self.derivations_arena_mut().get_mut(id).own = kept;
            }
        }
    }

    /// Takes the entity out of every offset, before it is removed: what an offset has of it alone goes with the
    /// constraints on it, and an offset of nothing else goes. A curve of its offset that the user took over stays.
    ///
    /// # Preconditions
    /// The entity exists.
    ///
    /// # Cost
    /// O(offsets of it · (entities + constraints + points)).
    pub(crate) fn let_go_of_offsets(&mut self, entity: EntityId) {
        let of_it = |(id, d): (DerivationId, &Derivation)| d.own.iter().any(|s| s.entity == entity).then_some(id);
        let ids: Vec<DerivationId> = self.own_offsets().filter_map(of_it).collect();
        let name = self.entity(entity).name.clone();
        for id in ids {
            // One that hangs on another one of them has gone with it.
            if self.derivations_arena().try_get(id).is_none() {
                continue;
            }
            let own = &mut self.derivations_arena_mut().get_mut(id).own;
            own.retain(|s| s.entity != entity);
            if own.is_empty() {
                self.remove_derivation(id);
                continue;
            }
            let is_of_it = |image: &Name| TakenName::of(image).is_some_and(|taken| taken.sources.contains(&name));
            let released = &mut self.derivations_arena_mut().get_mut(id).released;
            released.retain(|r| !is_of_it(&r.name));
            for image in self.derived_entities(id) {
                if is_of_it(&self.entity(image).name) {
                    self.remove_taken_entity(image);
                }
            }
        }
    }

    /// Puts `pieces` in the place of the entity `old` in every offset, on its side.
    ///
    /// # Preconditions
    /// Every piece runs along `old` in its direction.
    ///
    /// # Cost
    /// O(entities of the offsets).
    pub(crate) fn replace_in_offsets(&mut self, old: EntityId, pieces: &[EntityId]) {
        let ids: Vec<DerivationId> = self.own_offsets().map(|(id, _)| id).collect();
        for id in ids {
            let Some(at) = self.derivation(id).own.iter().position(|s| s.entity == old) else {
                continue;
            };
            let own = &mut self.derivations_arena_mut().get_mut(id).own;
            let is_left = own[at].is_left;
            let pieces = pieces.iter().map(|&entity| OffsetSource { entity, is_left });
            own.splice(at..=at, pieces);
        }
    }

    /// Takes `joint`, which an edit put between the entities `between`, into every offset of both.
    ///
    /// # Preconditions
    /// The joint ends where the first of them does.
    ///
    /// # Cost
    /// O(entities of the offsets).
    pub(crate) fn join_in_offsets(&mut self, between: [EntityId; 2], joint: EntityId) {
        let [first, joining] = [between[0], joint].map(|e| self.entity(e).geometry.ends());
        let (Some(first), Some(joining)) = (first, joining) else {
            return;
        };
        // They run on in one direction where the one starts where the other ends.
        let runs_on = first.1 == joining.0 || first.0 == joining.1;
        let ids: Vec<DerivationId> = self.own_offsets().map(|(id, _)| id).collect();
        for id in ids {
            let own = &self.derivation(id).own;
            let [Some(at), Some(_)] = between.map(|e| own.iter().position(|s| s.entity == e)) else {
                continue;
            };
            let is_left = own[at].is_left == runs_on;
            let own = &mut self.derivations_arena_mut().get_mut(id).own;
            own.insert(at + 1, OffsetSource { entity: joint, is_left });
        }
    }

    /// The names that what offsets of entities of this sketch yield has after `renamed`: it is named after these.
    ///
    /// # Cost
    /// O(points + entities) names where there is such an offset, else nothing.
    pub(crate) fn names_in_offsets(&self, renamed: &[(SketchObject, Name)]) -> Vec<(SketchObject, Name)> {
        if self.own_offsets().next().is_none() {
            return Vec::new();
        }
        let old_name = |object: &SketchObject| match *object {
            SketchObject::Point(p) => self.point(p).name.clone(),
            SketchObject::Entity(e) => self.entity(e).name.clone(),
            SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => {
                unreachable!("only points and entities are named after something that changes its name")
            }
        };
        let now: BTreeMap<Name, &Name> = renamed.iter().map(|(object, name)| (old_name(object), name)).collect();
        let points = self.points().filter(|(_, p)| self.follows_own(&p.derivations));
        let points = points.map(|(id, p)| (SketchObject::Point(id), &p.name));
        let entities = self.entities().filter(|(_, e)| self.follows_own(&e.derivations));
        let entities = entities.map(|(id, e)| (SketchObject::Entity(id), &e.name));
        points
            .chain(entities)
            .filter_map(|(object, name)| {
                // One that is renamed itself still gets its name by what it is named after.
                let after = name.substituted(&mut |part| match part == name {
                    true => None,
                    false => now.get(part).map(|&name| name.clone()),
                });
                (after != *name).then_some((object, after))
            })
            .collect()
    }

    /// `names` with the names that what is named after these objects gets with them: instances of patterns and what
    /// offsets of entities of this sketch yield, also of each other.
    ///
    /// # Preconditions
    /// Those of [`Sketch::rename`].
    ///
    /// # Cost
    /// That of [`Sketch::names_of_instances`] and of [`Sketch::names_in_offsets`], once more than patterns and offsets
    /// follow each other.
    pub(crate) fn with_dependent_names(&self, names: Vec<(SketchObject, Name)>) -> Vec<(SketchObject, Name)> {
        let given: BTreeSet<SketchObject> = names.iter().map(|(object, _)| *object).collect();
        let mut all: BTreeMap<SketchObject, Name> = names.into_iter().collect();
        loop {
            let renamed: Vec<(SketchObject, Name)> = all.iter().map(|(object, name)| (*object, name.clone())).collect();
            let mut dependent = self.names_of_instances(&renamed);
            dependent.extend(self.names_in_offsets(&renamed));
            dependent.retain(|(object, name)| !given.contains(object) && all.get(object) != Some(name));
            if dependent.is_empty() {
                return renamed;
            }
            all.extend(dependent);
        }
    }

    /// Names what the user took over of offsets of entities of this sketch after `renamed`, the new name of every old
    /// one: what an offset yielded is named after its entities. It stays named after the whole of one that has the name
    /// of a piece now, as every piece of that was taken over.
    ///
    /// # Cost
    /// A name per entity taken over of such an offset.
    pub(crate) fn rename_released(&mut self, renamed: &BTreeMap<Name, Name>) {
        let of_own = |(id, d): (DerivationId, &Derivation)| (!d.released.is_empty()).then_some(id);
        let ids: Vec<DerivationId> = self.own_offsets().filter_map(of_own).collect();
        for id in ids {
            for released in &mut self.derivations_arena_mut().get_mut(id).released {
                let had = released.name.clone();
                // The entity that was taken over has another name now; the offset yields it under the old one still.
                released.name = had.substituted(&mut |part| match part == &had {
                    true => None,
                    false => renamed.get(part).filter(|now| !is_cut_off(now, part)).cloned(),
                });
            }
        }
    }

    /// What holds the points and radii of the offsets of entities of this sketch (see the module), the offsets
    /// ascending by ID. The conditions of an offset that is up to date hold as it lies.
    ///
    /// # Parameters
    /// - `laid`: where the nodes of splines through points are taken from that have their own
    ///   ([`Sketch::path_with_nodes`]).
    ///
    /// # Cost
    /// O(entities · log) and per point of an offset the curves it lies beside, with a projection onto each.
    pub(crate) fn offset_conditions(&self, laid: &Sketch) -> Vec<OffsetCondition> {
        let mut conditions = Vec::new();
        for (id, derivation) in self.own_offsets() {
            let distance = distance_of(derivation);
            let sources: BTreeMap<Name, &OffsetSource<EntityId>> = derivation
                .own
                .iter()
                .filter_map(|s| Some((self.try_entity(s.entity)?.name.clone(), s)))
                .collect();
            // The entities every end of a yielded curve lies beside, each with the end of the yielded curve it is.
            let mut beside: BTreeMap<SketchPointId, Vec<(&OffsetSource<EntityId>, usize)>> = BTreeMap::new();
            for image in self.derived_entities(id) {
                let geometry = &self.entity(image).geometry;
                if let Some(center) = geometry.center() {
                    conditions.extend(self.center_condition(*center));
                }
                if let EntityGeometry::Arc(_) = geometry {
                    conditions.push(OffsetCondition::Middle { arc: image });
                }
                let Some(&source) = projected(&self.entity(image).name).and_then(|of| sources.get(&of)) else {
                    continue;
                };
                if let EntityGeometry::Circle(_) = geometry {
                    conditions.push(OffsetCondition::Radius {
                        circle: image,
                        of: source.entity,
                        by: distance,
                    });
                }
                if let Some((start, end)) = geometry.ends() {
                    beside.entry(start).or_default().push((source, 0));
                    beside.entry(end).or_default().push((source, 1));
                }
            }
            // A corner with a curve the user took over is where the two parallels cross, as before.
            for released in &derivation.released {
                let Some(&source) = projected(&released.name).and_then(|of| sources.get(&of)) else {
                    continue;
                };
                for (end, at) in [released.place[0], released.place[2]].into_iter().enumerate() {
                    let is_there = |p: &SketchPointId| self.point(*p).position.coincides(at, LINEAR_RESOLUTION);
                    for (_, there) in beside.iter_mut().filter(|(p, _)| is_there(p)) {
                        there.push((source, end));
                    }
                }
            }
            for (point, sources) in beside {
                let end = sources
                    .iter()
                    .find_map(|(source, _)| self.end_condition(point, source, distance, laid));
                match end {
                    Some(end) => conditions.push(end),
                    None => conditions.extend(
                        sources
                            .iter()
                            .filter_map(|&(source, end)| self.beside_condition(point, source, end, distance, laid)),
                    ),
                }
            }
        }
        conditions
    }

    /// The condition of the centre of an arc or a circle of an offset: at the point it is named after.
    fn center_condition(&self, center: SketchPointId) -> Option<OffsetCondition> {
        let taken = TakenName::of(&self.point(center).name)?;
        let [of] = &taken.sources[..] else { return None };
        match self.object(of) {
            Ok(SketchObject::Point(of)) => Some(OffsetCondition::At { point: center, of }),
            _ => None,
        }
    }

    /// The foot at the `share` of the range of the entity.
    fn offset_foot(&self, entity: EntityId, share: f64, laid: &Sketch) -> OffsetFoot<SketchPointId> {
        let (geometry, nodes) = self.path_with_nodes(entity, laid);
        OffsetFoot {
            curve: LaidCurve {
                geometry: Arc::new(geometry),
                laid: nodes.map(Arc::new),
            },
            share,
        }
    }

    /// The condition of `point` if it is a moved end of the entity.
    fn end_condition(
        &self,
        point: SketchPointId,
        source: &OffsetSource<EntityId>,
        distance: f64,
        laid: &Sketch,
    ) -> Option<OffsetCondition> {
        let at = |p: SketchPointId| self.point(p).position;
        let (start, end) = self.entity(source.entity).geometry.ends()?;
        let wanted = if source.is_left { distance } else { -distance };
        [(start, 0.0), (end, 1.0)].into_iter().find_map(|(end, share)| {
            let foot = self.offset_foot(source.entity, share, laid);
            let tangent = foot.laid(at)?.tangent;
            let normal = Vec3::Z.cross(tangent);
            at(point)
                .coincides(at(end) + normal * wanted, LINEAR_RESOLUTION)
                .then(|| {
                    let way = at(point) - at(end);
                    OffsetCondition::End {
                        point,
                        end,
                        foot,
                        along: as_yielded(way.dot(tangent), 0.0),
                        across: as_yielded(way.dot(normal), wanted),
                    }
                })
        })
    }

    /// The condition of `point`, the `end` (0 the start) of a parallel of the entity that was cut at another one: the
    /// distance from the entity across it.
    fn beside_condition(
        &self,
        point: SketchPointId,
        source: &OffsetSource<EntityId>,
        end: usize,
        distance: f64,
        laid: &Sketch,
    ) -> Option<OffsetCondition> {
        let at = |p: SketchPointId| self.point(p).position;
        let geometry = &self.entity(source.entity).geometry;
        let placed = self.entity_curve(source.entity).ok().flatten()?;
        // A chain of one entity that closes at a corner meets itself there, with its start and with its end.
        let middle = (placed.t0 + placed.t1) * 0.5;
        let range = match (geometry.ends(), end) {
            (Some((a, b)), 0) if a == b => (placed.t0, middle),
            (Some((a, b)), _) if a == b => (middle, placed.t1),
            _ => (placed.t0, placed.t1),
        };
        let (t, _) = placed.curve.project(at(point), range.0, range.1);
        let foot = self.offset_foot(source.entity, (t - placed.t0) / (placed.t1 - placed.t0), laid);
        let there = foot.laid(at)?;
        let normal = Vec3::Z.cross(there.tangent);
        let wanted = if source.is_left { distance } else { -distance };
        Some(OffsetCondition::Beside {
            point,
            foot,
            across: as_yielded((at(point) - there.place).dot(normal), wanted),
        })
    }
}

/// The name of the one entity whose parallel is called `name`; none for what lies between two, the arc of a corner.
fn projected(name: &Name) -> Option<Name> {
    let taken = TakenName::of(name)?;
    match &taken.sources[..] {
        [source] if taken.role == Token::Projected => Some(source.clone()),
        _ => None,
    }
}

/// Whether an entity of this kind is a curve that can be moved sideways.
fn has_parallel(geometry: &EntityGeometry<SketchPointId>) -> bool {
    match geometry {
        EntityGeometry::Point(_) | EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_) => false,
        EntityGeometry::Line(_)
        | EntityGeometry::Circle(_)
        | EntityGeometry::Arc(_)
        | EntityGeometry::Ellipse(_)
        | EntityGeometry::EllipticalArc(_)
        | EntityGeometry::Conic(_)
        | EntityGeometry::InterpolatingSpline(_)
        | EntityGeometry::ControlPointSpline(_)
        | EntityGeometry::FixedCurve(_) => true,
    }
}

/// The distance of an offset.
fn distance_of(derivation: &Derivation) -> f64 {
    let DerivationKind::Offset { distance, .. } = derivation.kind else {
        unreachable!("only an offset takes entities of its own sketch")
    };
    assert!(
        compare_exact(
            distance,
            0.0,
            "the distance of an offset, checked against its invariant"
        ) != Ordering::Equal,
        "an offset has a distance"
    );
    distance
}
