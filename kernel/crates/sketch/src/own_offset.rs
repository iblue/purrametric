//! Offsets of entities of the sketch itself.
//!
//! An offset whose sources are entities of its own sketch ([`Derivation::own`]) yields what every offset does
//! ([`Derived::offset`]), under names after these entities, but nothing holds it: it goes with its sources.
//!
//! **Settling.** After an edit, and after a solve that changed what an offset consists of, the yields are taken anew and
//! the objects of the sketch brought up to date with them ([`Sketch::settle_followers`]): what a source goes on in keeps
//! its objects, what is new is added, what is yielded no more goes. The patterns are settled in turn with the offsets,
//! as each may follow from the other.
//!
//! **Placing.** A point nothing else of the sketch holds has no unknowns ([`Sketch::follower_points`]). After a solve it
//! lies where the solved sources put it, and so do the parallels of freeform curves ([`Sketch::place_own_offsets`]).
//!
//! **Held points.** A point that something holds, e.g. a relation, has unknowns, and equations that hold it where the
//! offset has it ([`Sketch::place_in_offset`]), so that what is asked of it moves the sources:
//!
//! | The point | Its place |
//! |---|---|
//! | a corner cut back between two sources | on the parallels of both |
//! | a free end, an end at an arc that joins two pieces, a corner without an angle | at the end of the parallel of its source |
//! | the centre of an arc or a circle | that of the source, of a joining arc the corner |
//! | the middle of an arc | halfway between its ends |
//!
//! **The parallel of a freeform curve** is a fixed curve, which its points do not define. A relation holds a point on it as
//! on the parallel it is ([`Sketch::parallel_along`]). Nothing else takes it: it would be another curve in the solution
//! than the one the equations had ([`Sketch::refuse_linked_parallel`]).
//!
//! **Side.** A closed chain grows by a positive distance. An open one goes to the side of its first source, which the
//! source keeps ([`OffsetSource::right`]): to the left at first, and where a closed chain is opened to the side it lay on.
//!
//! | What happens to a source | In the offset |
//! |---|---|
//! | it is cut into pieces | they are sources in its place, on its side |
//! | an arc or a line joins it to another source at a corner | that is a source too |
//! | it goes | so does its curve, or the user takes it over where something of the user uses it |
//! | the last one goes | the offset goes |

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::Arc;

use pm_geometric_algorithms::prelude::*;
use pm_geometry::CurveEval;
use pm_naming::{LinkKind, Name, Relation, Token};
use pm_numerics::{Comparison, LINEAR_RESOLUTION, Vec3, classify, compare_exact, equal_exact};

use crate::constraint::{Constraint, GeometricConstraint, ValueConstraint};
use crate::curve::placed_curve;
use crate::derivation::{Derivation, DerivationKind, Derived, DerivedKey};
use crate::entity::{ArcEntity, CircleEntity, Entity, EntityGeometry};
use crate::error::SketchError;
use crate::id::{DerivationId, EntityId, SketchObject, SketchPointId};
use crate::offset::AreaBeside;
use crate::parallel::{CurveEnd, Parallel};
use crate::sketch::Sketch;
use crate::solve::{Diagnosis, solve};
use crate::taken::TakenName;

/// An entity of the sketch an offset is taken from.
///
/// # Cost
/// 8 bytes with an ID.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OffsetSource<E> {
    /// The entity.
    pub entity: E,
    /// Whether a positive distance moves it to the right of its direction, where it is in an open chain; to the left
    /// otherwise.
    pub right: bool,
}

impl<E> OffsetSource<E> {
    /// The source on the same side by what `f` gives for its entity.
    pub(crate) fn map<F>(&self, f: impl FnOnce(&E) -> F) -> OffsetSource<F> {
        OffsetSource {
            entity: f(&self.entity),
            right: self.right,
        }
    }
}

/// What an offset of entities of the sketch yielded last with what it was computed from, so that it is not computed anew
/// where these stay ([`Sketch::own_yield_again`]). It follows from the rest of the sketch, so that two of them never tell
/// two derivations apart: they are always equal.
///
/// # Cost
/// 8 bytes inline; on the heap the sources and what they yield, shared by the clones of a sketch.
#[derive(Clone, Debug, Default)]
pub(crate) struct LastYield(Option<Arc<KnownYield>>);

/// See [`LastYield`].
#[derive(Debug)]
struct KnownYield {
    /// The kind of the offset, with its distance.
    kind: DerivationKind,
    /// On which side of each source it lies.
    sides: Vec<bool>,
    /// The sources where they lay.
    sources: Derived,
    yielded: Arc<Derived>,
}

impl PartialEq for LastYield {
    fn eq(&self, _: &LastYield) -> bool {
        true
    }
}

/// How the object `now` relates to the one a sketch knew as `had`, both of the sketch itself: the same, or a piece of it
/// that a cut made. What a derivation yields relates as its sources do, all together.
///
/// # Cost
/// O(links of the names and of the sources in them).
pub(crate) fn own_relation(had: &Name, now: &Name) -> Relation {
    if had == now {
        return Relation::Same;
    }
    let (before, after) = (had.links(), now.links());
    if !after.starts_with(&before) {
        return Relation::Disjoint;
    }
    let added = &after[before.len()..];
    let by_links = match added.iter().all(|link| link.kind() == LinkKind::Piece) {
        true if added.is_empty() => Relation::Same,
        true => Relation::Inside,
        false => return Relation::Disjoint,
    };
    if had.stem() == now.stem() {
        return by_links;
    }
    let (Some(had), Some(now)) = (TakenName::of(had), TakenName::of(now)) else {
        return Relation::Disjoint;
    };
    if !had.is_like(&now) {
        return Relation::Disjoint;
    }
    let sources = had.sources.iter().zip(&now.sources);
    sources.fold(by_links, |all, (had, now)| all.combine(own_relation(had, now)))
}

/// Whether the middle of the curve `moved` lies to the right of the curve `source`; none where it lies on it, or where
/// one of the two is no curve.
fn lies_right(source: &EntityGeometry<Vec3>, moved: &EntityGeometry<Vec3>) -> Option<bool> {
    let curve_of = |geometry| placed_curve(geometry).ok().flatten();
    let (source, moved) = (curve_of(source)?, curve_of(moved)?);
    let middle = moved.curve.eval((moved.t0 + moved.t1) / 2.0);
    let (t, _) = source.curve.project(middle, source.t0, source.t1);
    let along = source.curve.derivative(t).normalized()?;
    match classify(along.cross(middle - source.curve.eval(t)).z, LINEAR_RESOLUTION) {
        Comparison::Less => Some(true),
        Comparison::Greater => Some(false),
        Comparison::Within => None,
    }
}

impl Derivation {
    /// The distance of an offset of entities of the sketch itself; none for every other derivation.
    pub(crate) fn own_distance(&self) -> Option<f64> {
        match self.kind {
            DerivationKind::Offset { distance, .. } if !self.own.is_empty() => Some(distance),
            _ => None,
        }
    }
}

impl Sketch {
    /// The offsets of entities of the sketch itself, in the order they were made, so that one an offset is taken from
    /// comes before it.
    ///
    /// # Cost
    /// O(derivations).
    pub(crate) fn own_offsets(&self) -> Vec<DerivationId> {
        let own = self.derivations().filter(|(_, d)| !d.own.is_empty());
        own.map(|(id, _)| id).collect()
    }

    /// Whether `derivations`, those of one object, are an offset of entities of the sketch itself.
    pub(crate) fn is_of_own_offset(&self, derivations: &[DerivationId]) -> bool {
        derivations.iter().any(|&d| !self.derivation(d).own.is_empty())
    }

    /// Adds an offset of `sources` by `distance` with what it yields.
    ///
    /// # Returns
    /// The names of the offset, its entities and its points, as [`Sketch::add_derivation`].
    ///
    /// # Preconditions
    /// `kind` is an offset; `sources` are entities of the sketch, at least one. One given twice counts once, and a copy
    /// on another turn of a Surface Sketch stands for its original.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with a source that is no curve; [`SketchError::NotOffsettable`] with one that
    /// has no parallel at the distance.
    ///
    /// # Cost
    /// That of [`Derived::offset`] and O(yielded objects · (entities + constraints)).
    pub(crate) fn add_own_offset(
        &mut self,
        kind: DerivationKind,
        sources: &[EntityId],
        construction: bool,
    ) -> Result<Vec<Name>, SketchError> {
        assert!(
            matches!(kind, DerivationKind::Offset { .. }) && !sources.is_empty(),
            "only an offset is taken from entities of its sketch, from at least one"
        );
        let mut own: Vec<OffsetSource<EntityId>> = Vec::with_capacity(sources.len());
        for &source in sources {
            let entity = self.entity(source).copy.map_or(source, |copy| copy.of);
            self.refuse_no_curve(entity)?;
            if !own.iter().any(|known| known.entity == entity) {
                own.push(OffsetSource { entity, right: false });
            }
        }
        let name = self.new_entity_name(kind.token());
        let id = self.insert_derivation(Derivation {
            name: name.clone(),
            kind,
            sources: Vec::new(),
            own,
            construction,
            held: false,
            released: Vec::new(),
            last: LastYield::default(),
        });
        let derived = self.own_yield_again(id)?;
        self.settle_own_offset(id, &derived)?;
        let mut names = vec![name];
        names.extend(self.derived_entities(id).iter().map(|&e| self.entity(e).name.clone()));
        names.extend(self.derived_points(id).iter().map(|&p| self.point(p).name.clone()));
        Ok(names)
    }

    /// Refuses an entity that is no curve as the source of an offset.
    ///
    /// # Errors
    /// [`SketchError::WrongEntityKind`] with the entity.
    fn refuse_no_curve(&self, source: EntityId) -> Result<(), SketchError> {
        let entity = self.entity(source);
        match entity.geometry {
            EntityGeometry::Point(_) | EntityGeometry::Text(_) | EntityGeometry::FixedPlane(_) => {
                Err(SketchError::WrongEntityKind(entity.name.clone()))
            }
            EntityGeometry::Line(_)
            | EntityGeometry::Circle(_)
            | EntityGeometry::Arc(_)
            | EntityGeometry::Ellipse(_)
            | EntityGeometry::EllipticalArc(_)
            | EntityGeometry::Conic(_)
            | EntityGeometry::InterpolatingSpline(_)
            | EntityGeometry::ControlPointSpline(_)
            | EntityGeometry::FixedCurve(_) => Ok(()),
        }
    }

    /// Changes the distance of an offset of entities of the sketch.
    ///
    /// # Preconditions
    /// `id` is such an offset, `kind` one with its rule for the sides ([`DerivationKind::in_place_of`]).
    ///
    /// # Errors
    /// Those of [`Sketch::set_derivation_kind`]; [`SketchError::NotOffsettable`] with a source that has no parallel at
    /// the distance.
    pub(crate) fn set_own_offset(&mut self, id: DerivationId, kind: DerivationKind) -> Result<(), SketchError> {
        self.derivations_arena_mut().get_mut(id).kind = kind;
        let derived = self.own_yield_again(id)?;
        self.settle_own_offset(id, &derived).map(|_| ())
    }

    /// Moves what hangs on the offsets of entities of the sketch whose distance is another than in `before`, e.g. a
    /// curve of one that the user took over, to where it lies with these entities held where they are. Nothing where no
    /// distance changed, and where the constraints do not let it move alone, as with a dimension on the offset.
    ///
    /// A solve moves all of a sketch as little as it can: it would share a new distance out between what hangs on the
    /// offset and the entities this is taken from. From here it has nothing left to move.
    ///
    /// # Cost
    /// O(derivations); with a changed distance a copy of the sketch and a solve.
    pub(crate) fn move_offsets_alone(&mut self, before: &Sketch) {
        let mut sources: BTreeSet<EntityId> = BTreeSet::new();
        for id in self.own_offsets() {
            let offset = self.derivation(id);
            let is_moved = before
                .derivations_arena()
                .try_get(id)
                .is_some_and(|had| had.kind != offset.kind);
            if is_moved {
                sources.extend(offset.own.iter().map(|source| source.entity));
            }
        }
        if sources.is_empty() {
            return;
        }
        let mut held = self.clone();
        let mut points: BTreeSet<SketchPointId> = BTreeSet::new();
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
            return;
        };
        for (id, point) in solved.sketch.points() {
            if self.has_point(id) {
                self.set_position(id, point.position);
            }
        }
        for (id, entity) in solved.sketch.entities() {
            if let EntityGeometry::Circle(circle) = &entity.geometry
                && self.try_entity(id).is_some()
            {
                self.set_radius(id, circle.radius);
            }
        }
    }

    /// Makes everything an offset of entities of the sketch yields the user's ([`Sketch::own_offset_entity`]), and the
    /// offset goes.
    ///
    /// # Errors
    /// Those of [`Sketch::own_offset_entity`].
    pub(crate) fn own_whole_offset(&mut self, id: DerivationId) -> Result<(), SketchError> {
        for entity in self.derived_entities(id) {
            self.own_offset_entity(entity)?;
        }
        Ok(())
    }

    /// What the sources of an offset of entities of the sketch are, as a yield: the entities and their points, each in
    /// the role `Projected` after its name.
    pub(crate) fn own_sources(&self, id: DerivationId) -> Derived {
        let key = |name: &Name| DerivedKey::new(Token::Projected, vec![name.clone()]);
        let mut sources = Derived::default();
        for source in &self.derivation(id).own {
            let entity = self.entity(source.entity);
            let geometry = entity.geometry.map(|&p| {
                let point = self.point(p);
                sources.point(key(&point.name), point.position)
            });
            sources.entity(key(&entity.name), geometry);
        }
        sources
    }

    /// What an offset of entities of the sketch yields now ([`Sketch::own_yield`]), kept in the offset: the one computed
    /// last where the sources lie as they did then.
    ///
    /// # Errors
    /// Those of [`Sketch::own_yield`].
    ///
    /// # Cost
    /// O(points of the sources) where nothing changed, else that of [`Derived::offset`].
    fn own_yield_again(&mut self, id: DerivationId) -> Result<Arc<Derived>, SketchError> {
        let sources = self.own_sources(id);
        let offset = self.derivation(id);
        let sides: Vec<bool> = offset.own.iter().map(|source| source.right).collect();
        if let Some(known) = &offset.last.0
            && equal_exact(
                &(&known.kind, &known.sides, &known.sources),
                &(&offset.kind, &sides, &sources),
                "what an offset was computed from against what it would be computed from now: anything else is another",
            )
        {
            return Ok(known.yielded.clone());
        }
        let yielded = Arc::new(self.own_yield(id, &sources)?);
        let known = KnownYield {
            kind: offset.kind,
            sides,
            sources,
            yielded: yielded.clone(),
        };
        self.derivations_arena_mut().get_mut(id).last = LastYield(Some(Arc::new(known)));
        Ok(yielded)
    }

    /// What an offset of entities of the sketch yields from `sources`, these where they lie now
    /// ([`Sketch::own_sources`]).
    ///
    /// # Preconditions
    /// `id` is such an offset, and its sources are there.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] with a source that has no parallel at the distance.
    ///
    /// # Cost
    /// That of [`Derived::offset`].
    pub(crate) fn own_yield(&self, id: DerivationId, sources: &Derived) -> Result<Derived, SketchError> {
        let offset = self.derivation(id);
        let distance = offset.own_distance().expect("an offset of entities of the sketch");
        // An area on the other side of each source: an open chain moves away from the first of them.
        let beside = sources.entities.iter().zip(&offset.own).enumerate();
        let beside = beside.filter_map(|(area, (entity, source))| {
            let curve = placed_curve(&entity.geometry.map(|&p| sources.points[p].position)).ok()??;
            let t = (curve.t0 + curve.t1) / 2.0;
            let left = Vec3::Z.cross(curve.curve.derivative(t).normalized()?);
            Some(AreaBeside {
                area,
                key: entity.key.clone(),
                at: curve.curve.eval(t),
                into: if source.right { left } else { -left },
                reach: f64::INFINITY,
            })
        });
        let beside: Vec<AreaBeside> = beside.collect();
        sources.offset(distance, &beside)
    }

    /// Brings the objects of an offset of entities of the sketch up to date with `derived`, what it yields now, and
    /// notes on which side of its sources they lie.
    ///
    /// # Returns
    /// True if an object was made or went.
    ///
    /// # Errors
    /// Those of [`Sketch::set_derivation_kind`].
    fn settle_own_offset(&mut self, id: DerivationId, derived: &Derived) -> Result<bool, SketchError> {
        let changed = self.bring_one_up_to_date(id, derived, &own_relation)?;
        let distance = self
            .derivation(id)
            .own_distance()
            .expect("an offset of entities of the sketch");
        let is_outward = classify(distance, LINEAR_RESOLUTION) != Comparison::Less;
        let sources = self.own_sources(id);
        let sides = sources.entities.iter().map(|source| {
            let moved = derived.entities.iter().find(|e| e.key == source.key)?;
            let at = |of: &Derived, geometry: &EntityGeometry<usize>| geometry.map(|&p| of.points[p].position);
            let right = lies_right(&at(&sources, &source.geometry), &at(derived, &moved.geometry))?;
            Some(right == is_outward)
        });
        let sides: Vec<Option<bool>> = sides.collect();
        for (source, right) in self.derivations_arena_mut().get_mut(id).own.iter_mut().zip(sides) {
            source.right = right.unwrap_or(source.right);
        }
        Ok(changed)
    }

    /// Brings what follows from other entities of the sketch up to date with them: the patterns
    /// ([`Sketch::settle_patterns`]) and the offsets of entities of the sketch, in turn until nothing changes any more.
    ///
    /// An offset that has no curve where its sources lie now stays as it is: before a solve they lie where nothing says
    /// that they stay, and after it [`Sketch::place_own_offsets`] refuses.
    ///
    /// # Returns
    /// True if an object, a pattern or an offset was made, went or changed what it stands on.
    ///
    /// # Errors
    /// Those of [`Sketch::settle_patterns`] and [`Sketch::refuse_offset_of_itself`]; [`SketchError::Lost`] with an object of an offset that is yielded no more
    /// although a source of it is there and something of the user uses it.
    ///
    /// # Cost
    /// That of [`Sketch::settle_patterns`] and per offset that of [`Derived::offset`], at least once; once more per
    /// pass that changed something.
    pub(crate) fn settle_followers(&mut self) -> Result<bool, SketchError> {
        let mut any = self.settle_patterns()?;
        if self.own_offsets().is_empty() {
            return Ok(any);
        }
        while self.settle_own_offsets()? {
            any = true;
            if !self.settle_patterns()? {
                // An offset that comes later was settled after those it is taken from.
                break;
            }
        }
        Ok(any)
    }

    /// Whether an offset has just the objects of `derived`, what it yields now, and its points lie there within the linear
    /// resolution, as in a solved sketch: such a one stays to the last digit, however often it is settled.
    ///
    /// # Cost
    /// That of [`Sketch::as_yielded`].
    fn is_as_yielded(&self, id: DerivationId, derived: &Derived) -> bool {
        let (derived, _) = self.still_yielded(id, derived, &own_relation);
        self.as_yielded(id, &derived).is_some_and(|(points, _)| {
            let mut places = points.iter().zip(&derived.points);
            places.all(|(&p, now)| self.point(p).position.coincides(now.position, LINEAR_RESOLUTION))
        })
    }

    /// One pass of [`Sketch::settle_followers`] over the offsets.
    fn settle_own_offsets(&mut self) -> Result<bool, SketchError> {
        let mut changed = false;
        for id in self.own_offsets() {
            changed |= self.drop_lost_sources(id)?;
            if self.derivations_arena().try_get(id).is_none() {
                continue;
            }
            self.refuse_offset_of_itself(id)?;
            match self.own_yield_again(id) {
                Ok(derived) if self.is_as_yielded(id, &derived) => {}
                Ok(derived) => changed |= self.settle_own_offset(id, &derived)?,
                Err(SketchError::NotOffsettable(_)) => {}
                Err(refusal) => return Err(refusal),
            }
        }
        Ok(changed)
    }

    /// Takes the sources that are gone out of an offset, and the curves it had from them: one that something of the user
    /// uses, or a point of it, is the user's then. Without a source the offset goes.
    ///
    /// # Returns
    /// True if a source was gone.
    ///
    /// # Errors
    /// Those of [`Sketch::own_offset_entity`].
    fn drop_lost_sources(&mut self, id: DerivationId) -> Result<bool, SketchError> {
        let own = &self.derivation(id).own;
        let left: Vec<OffsetSource<EntityId>> = own
            .iter()
            .filter(|s| self.try_entity(s.entity).is_some())
            .copied()
            .collect();
        if left.len() == own.len() {
            return Ok(false);
        }
        let is_there = |name: &Name| {
            left.iter()
                .any(|s| own_relation(name, &self.entity(s.entity).name) != Relation::Disjoint)
        };
        let goes_on =
            |e: EntityId| TakenName::of(&self.entity(e).name).is_some_and(|name| name.sources.iter().all(is_there));
        let orphans: Vec<EntityId> = self.derived_entities(id).into_iter().filter(|&e| !goes_on(e)).collect();
        for orphan in orphans {
            match self.is_entity_used(orphan) {
                true => {
                    self.own_offset_entity(orphan)?;
                }
                false => {
                    self.remove_entity_only(orphan);
                    self.leave_bare_points(id);
                }
            }
        }
        if self.derivations_arena().try_get(id).is_some() {
            match left.is_empty() {
                true => self.remove_derivation(id),
                false => self.derivations_arena_mut().get_mut(id).own = left,
            }
        }
        Ok(true)
    }

    /// Puts what the offsets of entities of the sketch yield where the solved sources have it: the points of
    /// `followers`, which have no unknown, and the parallels. The other points and the radii of the circles are solved.
    ///
    /// # Returns
    /// False if an offset consists of something else now or lies on another side, so that it has to be settled and
    /// solved once more.
    ///
    /// # Errors
    /// [`SketchError::NotOffsettable`] with a source that has no parallel at the distance any more.
    ///
    /// # Cost
    /// That of [`Derived::offset`] per offset; nothing without one.
    pub(crate) fn place_own_offsets(
        &mut self,
        followers: &[SketchPointId],
        signs: &Sketch,
    ) -> Result<bool, SketchError> {
        for id in self.own_offsets() {
            let derived = self.own_yield_again(id)?;
            let (derived, _) = self.still_yielded(id, &derived, &own_relation);
            let Some((points, entities)) = self.as_yielded(id, &derived) else {
                return Ok(false);
            };
            for (&point, now) in points.iter().zip(&derived.points) {
                let had = self.point(point).position;
                if followers.binary_search(&point).is_err() {
                    // The equations hold it on the side the source had. A closed chain that turned over has another.
                    if !had.coincides(now.position, LINEAR_RESOLUTION) {
                        return Ok(false);
                    }
                } else if !equal_exact(
                    &had,
                    &now.position,
                    "a position against the place just computed for it: only a changed one is written",
                ) {
                    self.set_position(point, now.position);
                }
            }
            for (&entity, now) in entities.iter().zip(&derived.entities) {
                if let EntityGeometry::FixedCurve(_) = &now.geometry {
                    self.set_geometry(entity, now.geometry.map(|&p| points[p]));
                }
            }
            // The instances of a pattern that repeats the offset, and an offset of these, come after it.
            self.place_images(followers.iter().copied(), signs);
        }
        Ok(true)
    }

    /// The points and the entities of the derivation `id` that are those of `derived`, in its order; none unless they
    /// are the same objects, on the same points.
    ///
    /// # Cost
    /// O(points + entities) and O(log) per object of `derived`.
    pub(crate) fn as_yielded(
        &self,
        id: DerivationId,
        derived: &Derived,
    ) -> Option<(Vec<SketchPointId>, Vec<EntityId>)> {
        let derivation = self.derivation(id);
        let points: Option<Vec<SketchPointId>> = derived
            .points
            .iter()
            .map(|p| match self.object(&derivation.yielded_name(&p.key)) {
                Ok(SketchObject::Point(point)) => Some(point),
                _ => None,
            })
            .collect();
        let points = points?;
        let entities: Option<Vec<EntityId>> = derived
            .entities
            .iter()
            .map(|e| match self.object(&derivation.yielded_name(&e.key)) {
                Ok(SketchObject::Entity(entity)) => {
                    let had = &self.entity(entity).geometry;
                    let on: Vec<SketchPointId> = e.geometry.points().iter().map(|&p| points[p]).collect();
                    (had.token() == e.geometry.token() && had.points() == on).then_some(entity)
                }
                _ => None,
            })
            .collect();
        let entities = entities?;
        let is_all = self.derived_points(id).len() == points.len() && self.derived_entities(id).len() == entities.len();
        is_all.then_some((points, entities))
    }

    /// Gives an offset of a stored sketch the sources it has in the sketch, once the entities of that are there.
    ///
    /// # Preconditions
    /// The offset is in the sketch with what it yields, and has no source yet.
    ///
    /// # Errors
    /// [`SketchError::Unknown`] or [`SketchError::WrongEntityKind`] for a name that is no curve of the sketch.
    ///
    /// # Cost
    /// O(points + entities).
    pub(crate) fn restore_own_sources(
        &mut self,
        id: DerivationId,
        own: &[OffsetSource<Name>],
    ) -> Result<(), SketchError> {
        let resolved = own.iter().map(|source| {
            let entity = self.entity_id(&source.entity)?;
            self.refuse_no_curve(entity)?;
            Ok(source.map(|_| entity))
        });
        let resolved = resolved.collect::<Result<Vec<OffsetSource<EntityId>>, SketchError>>()?;
        self.derivations_arena_mut().get_mut(id).own = resolved;
        self.mark_followers(id);
        Ok(())
    }

    /// Marks what the derivation yields as what follows entities of the sketch, or as what does not, by the sources it
    /// has now ([`crate::SketchPoint::follows`], [`Entity::follows`]).
    ///
    /// # Cost
    /// O(points + entities).
    fn mark_followers(&mut self, id: DerivationId) {
        for point in self.derived_points(id) {
            let derivations = self.point(point).derivations.clone();
            self.set_point_derivations(point, derivations);
        }
        for entity in self.derived_entities(id) {
            let Entity {
                derivations,
                construction,
                ..
            } = self.entity(entity).clone();
            self.set_entity_derivations(entity, derivations, construction);
        }
    }

    /// Puts `pieces` in the place of the entity `old` among the sources of every offset taken from it, on its side.
    ///
    /// # Preconditions
    /// Every piece runs along `old` in its direction.
    ///
    /// # Cost
    /// O(sources of the offsets).
    pub(crate) fn replace_in_offsets(&mut self, old: EntityId, pieces: &[EntityId]) {
        for id in self.own_offsets() {
            let own = &mut self.derivations_arena_mut().get_mut(id).own;
            if let Some(at) = own.iter().position(|s| s.entity == old) {
                let right = own[at].right;
                own.splice(at..=at, pieces.iter().map(|&entity| OffsetSource { entity, right }));
            }
        }
    }

    /// Makes `joint`, which an edit put between the entities `between`, a source of every offset taken from both.
    ///
    /// # Cost
    /// O(sources of the offsets).
    pub(crate) fn join_in_offsets(&mut self, between: [EntityId; 2], joint: EntityId) {
        for id in self.own_offsets() {
            let own = &mut self.derivations_arena_mut().get_mut(id).own;
            let at = between.map(|e| own.iter().position(|s| s.entity == e));
            if let [Some(a), Some(b)] = at {
                // After the first of the two, which goes on giving the chain its side.
                let first = a.min(b);
                let right = own[first].right;
                own.insert(first + 1, OffsetSource { entity: joint, right });
            }
        }
    }

    /// Where a point of an offset of entities of the sketch lies by their points.
    ///
    /// # Parameters
    /// - `signs`: the sketch the nodes of a spline belong to that has its own ([`Sketch::path_with_nodes`]).
    ///
    /// # Returns
    /// Its place; none for one the offset would not yield from its sources as they are, until it is settled.
    ///
    /// # Preconditions
    /// The point belongs to such an offset.
    ///
    /// # Cost
    /// O(points and entities of the offset), and the ends of the sources at a corner.
    pub(crate) fn place_in_offset(&self, id: SketchPointId, signs: &Sketch) -> Option<OffsetPlace> {
        let point = self.point(id);
        let offset = point.derivations[0];
        let name = TakenName::of(&point.name)?;
        let source = self.object(name.sources.first()?).ok()?;
        for entity in self.derived_entities(offset) {
            match (&self.entity(entity).geometry, source) {
                (EntityGeometry::Arc(arc), _) if arc.mid == id => return Some(OffsetPlace::MiddleOf(entity)),
                (EntityGeometry::Arc(ArcEntity { center, .. }), SketchObject::Point(of))
                | (EntityGeometry::Circle(CircleEntity { center, .. }), SketchObject::Point(of))
                    if *center == id =>
                {
                    return Some(OffsetPlace::On(of));
                }
                (EntityGeometry::Arc(ArcEntity { center, .. }), SketchObject::Entity(of))
                | (EntityGeometry::Circle(CircleEntity { center, .. }), SketchObject::Entity(of))
                    if *center == id =>
                {
                    return self.entity(of).geometry.center().copied().map(OffsetPlace::On);
                }
                _ => {}
            }
        }
        let parallel = |source: &OffsetSource<EntityId>| self.parallel_of(offset, source, signs);
        let own = &self.derivation(offset).own;
        match source {
            SketchObject::Point(corner) => {
                let ends = own
                    .iter()
                    .filter_map(|s| Some((s, self.try_entity(s.entity)?.geometry.ends()?)));
                let at: Vec<(&OffsetSource<EntityId>, CurveEnd)> = ends
                    .flat_map(|(s, (start, end))| [(s, start, CurveEnd::Start), (s, end, CurveEnd::End)])
                    .filter(|&(_, p, _)| p == corner)
                    .map(|(s, _, end)| (s, end))
                    .collect();
                match at[..] {
                    [(source, end)] => Some(OffsetPlace::End(parallel(source), end)),
                    [(a, at_a), (b, at_b)] => {
                        let sides = [(parallel(a), at_a), (parallel(b), at_b)];
                        let [first, second] = [&sides[0], &sides[1]].map(|(of, end)| self.end_of_parallel(of, *end));
                        let [(a, at_a), (b, at_b)] = sides;
                        Some(match first?.coincides(second?, LINEAR_RESOLUTION) {
                            true => OffsetPlace::End(a, at_a),
                            false => {
                                let near = |end| (own.len() == 1).then_some(end);
                                OffsetPlace::Corner([(a, near(at_a)), (b, near(at_b))])
                            }
                        })
                    }
                    _ => None,
                }
            }
            SketchObject::Entity(entity) => {
                let source = own.iter().find(|s| s.entity == entity)?;
                let of = parallel(source);
                // It is called after the way its chain runs, which may be against the source.
                let [start, end] = [CurveEnd::Start, CurveEnd::End].map(|end| self.end_of_parallel(&of, end));
                let end = nearer(point.position, start?, end?);
                Some(OffsetPlace::End(of, end))
            }
            SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => None,
        }
    }

    /// The parallel of a source of the offset `id`, on the side the offset lies.
    fn parallel_of(
        &self,
        id: DerivationId,
        source: &OffsetSource<EntityId>,
        signs: &Sketch,
    ) -> Parallel<SketchPointId> {
        let distance = self
            .derivation(id)
            .own_distance()
            .expect("an offset of entities of the sketch");
        let apart = if source.right { -distance } else { distance };
        match self.parallel_along(source.entity, signs) {
            Some(of) => Parallel {
                distance: of.distance + apart,
                ..of
            },
            None => {
                let (geometry, laid) = self.path_with_nodes(source.entity, signs);
                Parallel {
                    source: geometry,
                    laid: laid.map(Arc::new),
                    distance: apart,
                }
            }
        }
    }

    /// Whether the entity is the parallel of a freeform curve of the sketch, a curve that its points do not define and
    /// that goes with its source.
    fn is_linked_parallel(&self, id: EntityId) -> bool {
        let entity = self.entity(id);
        entity.follows && matches!(entity.geometry, EntityGeometry::FixedCurve(_))
    }

    /// Refuses the parallel of a freeform curve of the sketch for what an entity is taken for by its points: these do
    /// not define it (module doc).
    ///
    /// # Errors
    /// [`SketchError::FollowsSource`] with the entity.
    pub(crate) fn refuse_linked_parallel(&self, id: EntityId) -> Result<(), SketchError> {
        match self.is_linked_parallel(id) {
            true => Err(SketchError::FollowsSource(self.entity(id).name.clone())),
            false => Ok(()),
        }
    }

    /// The parallels of freeform curves of the sketch that `constraint` takes by their points: all it is about, but for
    /// a point on a curve, which it holds at its distance from the source ([`Sketch::parallel_along`]).
    ///
    /// # Cost
    /// O(1).
    pub(crate) fn parallels_by_points(
        &self,
        constraint: &Constraint<SketchPointId, EntityId>,
    ) -> impl Iterator<Item = EntityId> + '_ {
        let entities = match constraint {
            Constraint::Geometric(GeometricConstraint::PointOnCurve { .. }) => Vec::new(),
            other => other.entities(),
        };
        entities.into_iter().filter(|&e| self.is_linked_parallel(e))
    }

    /// Holds the offsets for good that have a parallel of a freeform curve which a constraint or a pattern takes by its
    /// points ([`Sketch::hold_derivation`]): all of it stays where it is, with what is on it, and follows no more. No
    /// edit lets a parallel be taken so ([`Sketch::refuse_linked_parallel`]); the content of a stored sketch can say
    /// it.
    ///
    /// # Cost
    /// O(constraints + patterns), and per offset held that of [`Sketch::hold_derivation`].
    pub(crate) fn hold_offsets_taken_by_points(&mut self) {
        let guides = self.patterns().filter_map(|(_, pattern)| pattern.layout.guide());
        let guides = guides.copied().filter(|&e| self.is_linked_parallel(e));
        let constraints = self.constraints();
        let taken = guides.chain(constraints.flat_map(|(_, c)| self.parallels_by_points(&c.constraint)));
        for id in taken
            .filter_map(|e| self.offset_of(e))
            .collect::<BTreeSet<DerivationId>>()
        {
            self.derivations_arena_mut().get_mut(id).own.clear();
            self.mark_followers(id);
            self.hold_derivation(id);
        }
    }

    /// What the parallel of a freeform curve of the sketch is the parallel of, by the points it follows from: a parallel
    /// of a parallel is one of the first curve, by both distances. None for every other entity, and for one whose
    /// source is not told until the offset is settled.
    ///
    /// # Parameters
    /// - `signs`: as for [`Sketch::place_in_offset`].
    ///
    /// # Cost
    /// O(sources) per offset it comes through.
    pub(crate) fn parallel_along(&self, id: EntityId, signs: &Sketch) -> Option<Parallel<SketchPointId>> {
        if !self.is_linked_parallel(id) {
            return None;
        }
        let Entity { name, derivations, .. } = self.entity(id);
        let offset = derivations[0];
        let source = self.entity_id(TakenName::of(name)?.sources.first()?).ok()?;
        let source = self.derivation(offset).own.iter().find(|s| s.entity == source)?;
        Some(self.parallel_of(offset, source, signs))
    }

    /// Where the `end` of a parallel lies; none where its source is no curve.
    fn end_of_parallel(&self, parallel: &Parallel<SketchPointId>, end: CurveEnd) -> Option<Vec3> {
        Some(parallel.end(end, |&p| self.point(p).position)?.place)
    }

    /// The circles of the offsets of entities of the sketch, each with the circle it is taken from and by how much its
    /// radius is larger.
    ///
    /// # Cost
    /// O(entities of the offsets).
    pub(crate) fn offset_circles(&self) -> Vec<(EntityId, EntityId, f64)> {
        let mut circles = Vec::new();
        for id in self.own_offsets() {
            let distance = self
                .derivation(id)
                .own_distance()
                .expect("an offset of entities of the sketch");
            for entity in self.derived_entities(id) {
                let Entity { name, geometry, .. } = self.entity(entity);
                let source = TakenName::of(name).and_then(|name| self.object(name.sources.first()?).ok());
                if let (EntityGeometry::Circle(_), Some(SketchObject::Entity(source))) = (geometry, source)
                    && let EntityGeometry::Circle(_) = self.entity(source).geometry
                {
                    circles.push((entity, source, distance));
                }
            }
        }
        circles
    }

    /// Takes out of `followers`, the points without unknowns, those the places of the other points of the offsets of
    /// entities of the sketch follow from ([`Sketch::place_in_offset`]), and the parallels a relation holds a point on
    /// ([`Sketch::parallel_along`]).
    ///
    /// # Cost
    /// That of [`Sketch::place_in_offset`] per point of an offset that is no follower, and O(constraints).
    pub(crate) fn hold_what_offsets_need(&self, followers: &mut BTreeSet<SketchPointId>) {
        let of_offsets = self.points().filter(|(id, p)| p.follows && !followers.contains(id));
        let mut held: Vec<SketchPointId> = of_offsets.map(|(id, _)| id).collect();
        for (_, c) in self.constraints() {
            for of in c.constraint.entities() {
                let parallel = self.parallel_along(of, self);
                for point in parallel.map_or(Vec::new(), |parallel| parallel.source.points()) {
                    if followers.remove(&point) && self.point(point).follows {
                        held.push(point);
                    }
                }
            }
        }
        while let Some(point) = held.pop() {
            let needed = self
                .place_in_offset(point, self)
                .map_or(Vec::new(), |place| place.points(self));
            for of in needed {
                if followers.remove(&of) && self.point(of).follows {
                    held.push(of);
                }
            }
        }
    }
}

/// The end of a curve whose place, `start` or `end`, lies nearer to `point`.
fn nearer(point: Vec3, start: Vec3, end: Vec3) -> CurveEnd {
    match compare_exact(
        point.dist(start),
        point.dist(end),
        "the nearer of the two ends of a curve, on one of which the point lies; at a tie the ends lie on each other",
    ) {
        Ordering::Greater => CurveEnd::End,
        Ordering::Less | Ordering::Equal => CurveEnd::Start,
    }
}

/// Where a point of an offset of entities of the sketch lies, by what it follows from.
pub(crate) enum OffsetPlace {
    /// On the parallels of two sources, where they are cut back to each other; for a source both ends of which meet in
    /// one corner with the end near which it lies.
    Corner([(Parallel<SketchPointId>, Option<CurveEnd>); 2]),
    /// At this end of the parallel of a source.
    End(Parallel<SketchPointId>, CurveEnd),
    /// On another point: a centre.
    On(SketchPointId),
    /// In the middle of this arc of the offset.
    MiddleOf(EntityId),
}

impl OffsetPlace {
    /// The points the place follows from.
    ///
    /// # Cost
    /// O(points).
    pub(crate) fn points(&self, sketch: &Sketch) -> Vec<SketchPointId> {
        match self {
            OffsetPlace::Corner(sides) => sides.iter().flat_map(|(of, _)| of.source.points()).collect(),
            OffsetPlace::End(of, _) => of.source.points(),
            OffsetPlace::On(other) => vec![*other],
            OffsetPlace::MiddleOf(arc) => {
                let arc = sketch.entity(*arc).geometry.arc();
                vec![arc.center, arc.start, arc.end]
            }
        }
    }
}
