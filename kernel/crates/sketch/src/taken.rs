//! What a sketch has taken from outside: its derivations with the points and entities they yield, added, removed and
//! brought up to date with what they yield now.
//!
//! **An object is taken once.** Whatever asks for it, a vertex alone, an edge that ends at it or the face around it, a
//! sketch has one point of the vertex: a derivation that yields what the sketch has already at the same place, from the
//! same object in the same role, shares it ([`crate::SketchPoint::derivations`]) instead of adding it again. So curves
//! that meet at a vertex of the model meet at a point of the sketch, in whichever order they were taken. What several
//! derivations yield goes when the last of them goes, and an entity bounds regions if one of them yields it as more
//! than construction geometry. An offset is geometry of its own, which no other derivation yields, and shares nothing,
//! nor does a held derivation, whose objects stay while those of the others move ([`crate::linked`]).
//!
//! **An object goes on** as long as what it was taken from exists, whatever that is called now: [`tracked`] finds for
//! every object the one the derivation yields for it now. It keeps its ID, and with it the constraints on it and the
//! entities of the user on it, and is named after its source as that is called now, by the derivation that took it
//! first and with the rank it was given then. An object nothing goes on in is removed, or is lost where something of
//! the user uses it. Four things a source can become besides something else:
//!
//! - **Several pieces.** A curve something uses goes on as the whole from the first piece to the last
//!   ([`Derived::wholes`]), next to the pieces, so that what lies in its middle or is as long as it stays where it is
//!   when a slot is cut across the edge. The whole is construction geometry: it runs across the gaps. It belongs to the
//!   derivations that offer it; one that yields only some of the pieces, e.g. a face on one side of the slot, has
//!   those. Where the pieces lie on no common curve, the curve goes on in the nearest of them, and is lost where a
//!   constraint needs the whole ([`Constraint::needs_whole`](crate::Constraint)).
//! - **A part of something larger**, e.g. two edges that became one. The first object goes on in the larger one; every
//!   further one something uses lies on it as well, as construction geometry under its own name. So do two points that
//!   fall together ([`Derived::double`]).
//! - **Another kind of curve**, e.g. a circle seen from the side. The entity takes the kind, and a constraint that
//!   needs the old one fails with it.
//! - **A curve that ends elsewhere**, e.g. an edge whose corner was cut off. The entity goes on between other points,
//!   and its end goes on with it: a point something of the user uses that no derivation yields any more goes on in the
//!   end its curve has there now. A curve seen end on is one point, which goes on with it likewise. A point that was
//!   taken for itself, as the image of a vertex, is lost with the vertex.
//!
//! What several derivations yield as one object goes on in one object for all of them, also where each has another one
//! that could: the one that has the name already, else the one the first of them finds. The others go on with it, as
//! parts of something larger do. Only what was the same object before, which the sketch of a file may have twice, each
//! of a derivation of its own, stays two.

use std::collections::{BTreeMap, BTreeSet};

use pm_geometric_algorithms::Turns;
use pm_geometry::CurveEval;
use pm_naming::{FIRST_NUMBER, Locator, NO_RANK, Name, NameBody, Reference, Relation, Token};
use pm_numerics::{LINEAR_RESOLUTION, Vec2, Vec3};

use crate::before::Before;
use crate::derivation::{
    Derivation, DerivationKind, Derived, DerivedEntity, DerivedKey, DerivedPoint, Wholes, ranked_name,
};
use crate::entity::{Entity, EntityGeometry};
use crate::error::SketchError;
use crate::id::{DerivationId, EntityId, SketchObject, SketchPointId};
use crate::own_offset::LastYield;
use crate::released::ReleasedEntity;
use crate::sketch::Sketch;
use crate::solve::{Diagnosis, solve};
use crate::tracking::{Image, Place, Tracked, nearest, tracked};

/// A source of a derivation of the sketch some object of it is named after alone, as [`Sketch::sources_in_use`] gives
/// it.
///
/// # Cost
/// A shared name and a flag, 16 bytes.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SourceInUse {
    /// The object outside the sketch, as the sketch knows it.
    pub name: Name,
    /// Whether the object of the sketch is one of several from this source, which its rank tells apart.
    pub ranked: bool,
}

impl Sketch {
    /// The sketch with every derivation that is not held brought up to date with what it yields now, solved: `derived`
    /// has one entry per such derivation, in the order of [`Sketch::live_derivations`]; a held derivation keeps what it
    /// yields. What the sketch has of a source goes on in what is yielded for it now, moves or changes its geometry and
    /// keeps its ID (see the module); what is new is added, what no derivation yields any more removed. Used by the
    /// sketch feature at every regeneration instead of [`Sketch::solve`]; without derivations it is that solve.
    ///
    /// The solve treats the sketch as it was before as the state before the change: fixed points stay where they were
    /// and signs keep the sides of the points (see the system of equations), so that a derivation that moves with the
    /// model takes what is dimensioned to it along. Adding a Point entity for an existing point extends
    /// the analysis directly. Other additions and removals require a new analysis.
    ///
    /// # Parameters
    /// - `derived`: what every derivation that is not held yields now.
    /// - `locator`: the state the derivations yield from, to relate the names the sketch knows to those of today.
    ///
    /// # Returns
    /// The sketch, up to date and solved.
    ///
    /// # Preconditions
    /// `derived` has one entry per derivation that is not held, each with the invariants of [`Derived`].
    ///
    /// # Errors
    /// [`SketchError::Lost`] with the objects the derivations no longer yield although constraints or entities of the
    /// user still use them; [`SketchError::Degenerate`] for a yielded entity that is degenerate;
    /// [`SketchError::WrongEntityKind`] if an entity changed its kind and a constraint on it, or a pattern about it,
    /// needs the old one; those of the solve ([`Sketch::solve`]); [`SketchError::Overconstrained`] or
    /// [`SketchError::NoDirection`] where a line loses its length whose direction a constraint takes
    /// ([`Sketch::lost_direction`]).
    ///
    /// # Cost
    /// O(yielded objects · (entities + constraints)) for the checks of what is removed and changed, a relation of names
    /// per object whose source changed its name and object it may go on in, the solve, and a QR decomposition if the
    /// structure changed.
    pub fn with_derived(&self, derived: &[Derived], locator: &impl Locator) -> Result<Sketch, SketchError> {
        self.with_derived_after(self, derived, locator)
    }

    /// This sketch, which is `solved` laid on its Faces as they are now ([`Sketch::laid_on`]), with its derivations
    /// brought up to date and solved, as [`Sketch::with_derived`]; but the sides are those of `solved`: on which side
    /// of a line a point lay, in which sense an arc ran, whether a curve ran on from another one, which way the step of
    /// a pattern went. Two points of different Faces may lie the other way round here before the solve, where a Face
    /// between them became shorter.
    ///
    /// # Parameters
    /// - `solved`: the sketch as it was solved last, from which this one was laid.
    /// - `derived`, `locator`: as for [`Sketch::with_derived`].
    ///
    /// # Returns
    /// The sketch, up to date and solved.
    ///
    /// # Preconditions
    /// Those of [`Sketch::with_derived`]; this sketch has the objects of `solved`, with the same IDs.
    ///
    /// # Errors
    /// Those of [`Sketch::with_derived`].
    ///
    /// # Cost
    /// That of [`Sketch::with_derived`].
    pub fn with_derived_after(
        &self,
        solved: &Sketch,
        derived: &[Derived],
        locator: &impl Locator,
    ) -> Result<Sketch, SketchError> {
        let ids: Vec<DerivationId> = self.live_derivations().map(|(id, _)| id).collect();
        assert_eq!(
            ids.len(),
            derived.len(),
            "one yield per derivation of the sketch that is not held"
        );
        let yields: Vec<(DerivationId, &Derived)> = ids.into_iter().zip(derived).collect();
        let relate = |had: &Name, now: &Name| had.relate(now, locator).relation;
        self.brought_up_to_date(solved, &yields, &relate)
    }

    /// This sketch with the derivations of `yields` brought up to date with what they yield now and solved, the sides
    /// those of `solved` ([`Sketch::with_derived_after`]); every other derivation keeps what it yields.
    ///
    /// # Parameters
    /// - `solved`: the sketch as it was solved last.
    /// - `yields`: the derivations to bring up to date, in their order, each with what it yields now.
    /// - `relate`: how the object of today with the second name relates to the one the sketch knows by the first.
    ///
    /// # Errors
    /// Those of [`Sketch::with_derived`].
    pub(crate) fn brought_up_to_date(
        &self,
        solved: &Sketch,
        yields: &[(DerivationId, &Derived)],
        relate: &impl Fn(&Name, &Name) -> Relation,
    ) -> Result<Sketch, SketchError> {
        let mut work = self.clone();
        let (_, update) = work.bring_up_to_date(yields, relate)?;
        let mut changed = update.changed;
        let moved = work.moved_since(self);
        work.lay_out_steps(solved);
        if work.settle_followers()? {
            work.release_relations();
            changed = true;
        }
        changed |= work.settle_copies()?;
        changed |= work.let_go_unused(&update.accompanying);
        work.lay_out_followers(&moved, solved);
        let before = Before { solved, laid: self };
        let was = solved;
        let solved = solve(&work, before, &[], Diagnosis::Conflicts)?;
        if let Some(error) = work.lost_direction(was, &solved) {
            return Err(error);
        }
        Ok(if changed { solved.analyzed() } else { solved.settled() })
    }

    /// The sources of the derivation `id` after which, each alone, the objects are named that something of the sketch
    /// uses: constraints, entities of the user, copies on other turns or patterns. For those that came into pieces
    /// since, whoever derives says what they are as a whole ([`Derived::wholes`]).
    ///
    /// # Parameters
    /// - `id`: the derivation.
    ///
    /// # Returns
    /// The sources, sorted, each once with every way it is told from others.
    ///
    /// # Preconditions
    /// The derivation exists in this sketch.
    ///
    /// # Cost
    /// O(objects of the derivation · (entities + constraints + points)).
    pub fn sources_in_use(&self, id: DerivationId) -> Vec<SourceInUse> {
        let points = self
            .derived_points(id)
            .into_iter()
            .filter(|&p| self.is_point_used_by_user(p))
            .map(|p| &self.point(p).name);
        let entities = self
            .derived_entities(id)
            .into_iter()
            .filter(|&e| self.is_entity_used(e))
            .map(|e| &self.entity(e).name);
        let mut found: Vec<SourceInUse> = points
            .chain(entities)
            .filter_map(|name| {
                let taken = TakenName::of(name)?;
                let [source] = &taken.sources[..] else {
                    return None;
                };
                Some(SourceInUse {
                    name: source.clone(),
                    ranked: taken.rank != NO_RANK,
                })
            })
            .collect();
        found.sort();
        found.dedup();
        found
    }

    /// The sources of a yield that lie on another turn of the flat of this Surface Sketch than the main one, each with
    /// its turn: the turn nearest to where the sketch has what it took from the source, counted in turns
    /// ([`Turns::turn_nearest`]). A derivation lays an object on the main turn, the one its middle lies on, and an
    /// object near an end of that turn would jump by a whole turn when the model moves its middle across. So whoever
    /// derives for a sketch lays these sources on their turns.
    ///
    /// The turn follows from the sketch as it is stored and from the yield alone. What the sketch has of a source is
    /// what the derivation yielded from it alone before, else its image, which is there for a first offset too, else
    /// what is there from an object the source is now or is a piece of. A source several things are yielded from or
    /// the sketch has several things of, one the sketch knows nothing of, and one whose copy there would lie beyond the
    /// reach stay on the main turn. Where one object is several now, the sketch knows the one it goes on in alone: the
    /// one called as it was, else the one whose copy lies nearest to it. That one alone has its name afterwards
    /// ([`Sketch::refreshed`]), and the turns are the same from the sketch with the names of before and of after.
    ///
    /// # Parameters
    /// - `derivation`: the derivation that yields; none for one the sketch has not yet.
    /// - `derived`: what it yields with every source on the main turn.
    /// - `turns`: the turns of the flat it is laid in.
    /// - `locator`: the state the derivation yields from, to relate the names the sketch knows to those of today.
    ///
    /// # Returns
    /// The sources that do not lie on the main turn, each once, with their turns; none where the flat does not go
    /// around.
    ///
    /// # Cost
    /// O(yielded objects · objects of the derivations), with a relation of names for a source the sketch does not know
    /// by its name.
    ///
    /// # Preconditions
    /// The derivation exists in this sketch.
    pub fn turned_sources(
        &self,
        derivation: Option<DerivationId>,
        derived: &Derived,
        turns: &Turns,
        locator: &impl Locator,
    ) -> Vec<(Name, i32)> {
        if turns.motion().is_none() {
            return Vec::new();
        }
        let (was, _) = self.kept_turns().counted(turns);
        let own = derivation.map_or(Vec::new(), |id| self.taken_alone(|d| d == id));
        let images = self.taken_alone(|d| {
            let of = self.derivation(d);
            of.kind.shares() && !of.held
        });
        let relation = |had: &Name, now: &Name| had.relate(now, locator).relation;
        let yielded = yielded_alone(derived);
        let turn_of = |now: &Alone, had: &Alone| turns.turn_nearest(now.middle, was.coordinate(had.middle));
        let is_what_it_goes_on_in = |now: &Alone, had: &Alone| {
            let is_it =
                |other: &&Alone| other.role == had.role && relation(&had.source, &other.source) == Relation::Same;
            let several: Vec<&Alone> = yielded.iter().filter(is_it).collect();
            let copy = |other: &&Alone| point_place(turns.power(turn_of(other, had)).apply(other.middle));
            let copies: Vec<Place> = several.iter().map(copy).collect();
            let is_called_so = |other: &Alone| other.role == had.role && other.source == had.source;
            !yielded.iter().any(is_called_so)
                && several[nearest(&point_place(had.middle), copies.iter())].source == now.source
        };
        let mut turned: Vec<(Name, i32)> = Vec::new();
        for now in &yielded {
            let is_it = |had: &Alone| had.role == now.role && had.source == now.source;
            let is_it_or_its_whole = |had: &Alone| {
                had.role == now.role
                    && match relation(&had.source, &now.source) {
                        Relation::Same => is_what_it_goes_on_in(now, had),
                        Relation::Inside | Relation::Overlaps => true,
                        Relation::Contains | Relation::Unclear | Relation::Disjoint => false,
                    }
            };
            let had = only(&own, is_it)
                .or_else(|| only(&images, is_it))
                .or_else(|| only(&own, is_it_or_its_whole))
                .or_else(|| only(&images, is_it_or_its_whole));
            let Some(had) = had else { continue };
            let turn = turn_of(now, had);
            if turn != 0
                && turns.copy_reaches(now.middle, turn)
                && turned.iter().all(|(source, _)| *source != now.source)
            {
                turned.push((now.source.clone(), turn));
            }
        }
        turned
    }

    /// The entities of the derivations `of` takes that are named after one source alone, and the points that are the
    /// image of one, with their role, that source and the point in their middle; of several in one role from one source
    /// none.
    fn taken_alone(&self, of: impl Fn(DerivationId) -> bool) -> Vec<Alone> {
        let entities = self
            .entities()
            .filter(|(_, entity)| entity.derivations.iter().any(|&d| of(d)))
            .map(|(_, entity)| (&entity.name, place(&entity.geometry, |&p| self.point(p).position)));
        let points = self
            .points()
            .filter(|(_, point)| {
                let is_image = TakenName::of(&point.name).is_some_and(|had| had.role == Token::Projected);
                is_image && point.derivations.iter().any(|&d| of(d))
            })
            .map(|(_, point)| (&point.name, Place([point.position; 3])));
        let named = entities.chain(points).filter_map(|(name, place)| {
            let TakenName { role, sources, .. } = TakenName::of(name)?;
            let [source] = <[Name; 1]>::try_from(sources).ok()?;
            Some(Alone::at(role, source, &place))
        });
        alone(named)
    }

    /// The object of the sketch the derivation `id` yields in the role `role` from `source` alone, whichever derivation
    /// took it first: what an operation means that names the source, e.g. the line in the role `Projected` for an edge
    /// that is converted. The first entity, else the first point, where it yields several.
    ///
    /// # Parameters
    /// - `id`: the derivation.
    /// - `role`: what the object is of its source.
    /// - `source`: the object outside the sketch.
    ///
    /// # Returns
    /// The object; none if the derivation yields none such.
    ///
    /// # Preconditions
    /// The derivation exists in this sketch.
    ///
    /// # Cost
    /// O(points + entities).
    pub fn image_of(&self, id: DerivationId, role: Token, source: &Name) -> Option<SketchObject> {
        self.images_of(id, role, source).next()
    }

    /// The objects of the sketch the derivation `id` yields in the role `role` from `source` alone, as
    /// [`Sketch::image_of`]: its entities, then its points, each ascending by ID; e.g. the points where a curve crosses
    /// the plane, in the role `Pierce`.
    ///
    /// # Preconditions
    /// The derivation exists in this sketch.
    ///
    /// # Cost
    /// O(points + entities).
    pub fn images_of<'a>(
        &'a self,
        id: DerivationId,
        role: Token,
        source: &'a Name,
    ) -> impl Iterator<Item = SketchObject> + 'a {
        let is_image = move |name: &Name| {
            TakenName::of(name).is_some_and(|had| had.role == role && had.sources.iter().eq(std::iter::once(source)))
        };
        let entities = self
            .entities()
            .filter(move |(_, e)| e.derivations.contains(&id))
            .map(|(e, entity)| (SketchObject::Entity(e), &entity.name));
        let points = self
            .points()
            .filter(move |(_, p)| p.derivations.contains(&id))
            .map(|(p, point)| (SketchObject::Point(p), &point.name));
        entities
            .chain(points)
            .filter(move |(_, name)| is_image(name))
            .map(|(object, _)| object)
    }

    /// The derivation that stands for all that yield an object where only one can be named, e.g. to delete the object:
    /// the first that takes just what the object is the image of, else the one that took the object first. A vertex
    /// taken alone goes without the edge that ends at it.
    ///
    /// # Parameters
    /// - `object`: a point or an entity of the sketch.
    ///
    /// # Returns
    /// The derivation; none for an object of the sketch itself.
    ///
    /// # Cost
    /// O(derivations of the object).
    pub fn derivation_of(&self, object: SketchObject) -> Option<DerivationId> {
        let (name, derivations) = match object {
            SketchObject::Point(p) => (&self.point(p).name, &self.point(p).derivations),
            SketchObject::Entity(e) => (&self.entity(e).name, &self.entity(e).derivations),
            SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => return None,
        };
        let sources = TakenName::of(name).map(|had| had.sources);
        let takes_just_it = |d: &DerivationId| {
            let own = self.derivation(*d).sources.iter().map(Reference::name);
            sources.as_ref().is_some_and(|sources| own.eq(sources))
        };
        let alone = derivations.iter().find(|d| derivations.len() > 1 && takes_just_it(d));
        alone.or(derivations.first()).copied()
    }

    /// This sketch with the objects of its derivations named as `solved` names them, the same sketch after a
    /// regeneration, where `is_refreshed` says that the new name may take the place of the old one; as the references
    /// of a feature are refreshed, so that the names the sketch knows stay close to the model over many small changes.
    /// An equal name takes the place as well where it holds other evidence ([`Name::tells_the_same_as`]).
    ///
    /// # Parameters
    /// - `solved`: this sketch brought up to date ([`Sketch::with_derived`]), whose objects have the same IDs.
    /// - `is_refreshed`: called with the name of an object in this sketch and the one it has in `solved`.
    ///
    /// # Returns
    /// The sketch with the new names; none if every name stays.
    ///
    /// # Cost
    /// O(points + entities + nodes of their names); a clone of the sketch where a name changes.
    pub fn refreshed(&self, solved: &Sketch, is_refreshed: impl Fn(&Name, &Name) -> bool) -> Option<Sketch> {
        let points = self.points().filter(|(_, p)| p.is_derived()).filter_map(|(id, p)| {
            let now = solved.try_point(id).filter(|now| now.is_derived())?;
            Some((SketchObject::Point(id), &p.name, &now.name))
        });
        let entities = self.entities().filter(|(_, e)| e.is_derived()).filter_map(|(id, e)| {
            let now = solved.try_entity(id).filter(|now| now.is_derived())?;
            Some((SketchObject::Entity(id), &e.name, &now.name))
        });
        let mut names: Vec<(SketchObject, Name)> = Vec::new();
        for (object, had, now) in points.chain(entities) {
            let is_other = match had == now {
                true => !had.tells_the_same_as(now),
                false => self.object(now).is_err(),
            };
            if is_other && is_refreshed(had, now) {
                names.push((object, now.clone()));
            }
        }
        // What the user took over, where every name of it may be taken as well: with the pieces it is in now.
        let released: Vec<(DerivationId, &Vec<ReleasedEntity>)> = self
            .derivations()
            .filter_map(|(id, d)| {
                let now = &solved.derivations_arena().try_get(id)?.released;
                let named = || d.released.iter().zip(now);
                let is_other = d.released.len() != now.len() || named().any(|(had, now)| had.name != now.name);
                let is_taken =
                    is_other && named().all(|(had, now)| had.name == now.name || is_refreshed(&had.name, &now.name));
                is_taken.then_some((id, now))
            })
            .collect();
        if names.is_empty() && released.is_empty() {
            return None;
        }
        let mut refreshed = self.clone();
        refreshed.rename(names);
        for (id, now) in released {
            refreshed.derivations_arena_mut().get_mut(id).released.clone_from(now);
        }
        Some(refreshed)
    }

    /// Adds a derivation with what it yields and returns the names of its objects: the derivation, its entities, its
    /// points, each in the order of `derived`; for one the sketch has already, which the derivation shares, the name it
    /// has.
    ///
    /// # Preconditions
    /// `sources` is empty for the boundary and only for it; `derived` has the invariants of [`Derived`].
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a yielded entity that is degenerate.
    pub(crate) fn add_derivation(
        &mut self,
        kind: DerivationKind,
        sources: Vec<Reference>,
        construction: bool,
        derived: &Derived,
    ) -> Result<Vec<Name>, SketchError> {
        assert_eq!(
            sources.is_empty(),
            kind == DerivationKind::Boundary,
            "a derivation takes geometry from at least one source, the boundary from the Faces of the sketch"
        );
        let name = self.new_entity_name(kind.token());
        let id = self.insert_derivation(Derivation {
            name: name.clone(),
            kind,
            sources,
            own: Vec::new(),
            construction,
            held: false,
            released: Vec::new(),
            last: LastYield::default(),
        });
        let (taken, _) = self.bring_up_to_date(&[(id, derived)], &unrelated)?;
        let taken = &taken[0];
        let mut names = vec![name];
        names.extend(taken.entities.iter().map(|&e| self.entity(e).name.clone()));
        names.extend(taken.points.iter().map(|&p| self.point(p).name.clone()));
        Ok(names)
    }

    /// Removes a derivation with what only it yields: its entities, their copies on other turns and the constraints on
    /// them. A point only it yields that something of the user still uses (e.g. the end of a line drawn onto a vertex
    /// of the model) becomes a point of the user at its place, with a new name, and keeps its copies; the others go.
    /// What other derivations yield as well stays theirs.
    pub(crate) fn remove_derivation(&mut self, id: DerivationId) {
        for e in self.derived_entities(id) {
            let others = without(&self.entity(e).derivations, id);
            if !others.is_empty() {
                let construction = self.is_construction_of(&others);
                self.set_entity_derivations(e, others, construction);
                continue;
            }
            for copy in self.copies_of_entity(e) {
                self.delete_entity(copy);
            }
            for c in self.constraints_on_entity(e) {
                self.delete_constraint(c);
            }
            self.remove_entity_only(e);
        }
        for p in self.derived_points(id) {
            self.leave_point(p, id);
        }
        self.remove_derivation_only(id);
    }

    /// Changes what a derivation does within its kind (e.g. the distance of an offset) and brings it up to date with
    /// what it yields then. What it still yields keeps its name, its ID and the constraints on it.
    ///
    /// # Preconditions
    /// The derivation exists; `kind` has the token of its kind and, for an offset, its rule for the sides
    /// ([`DerivationKind::in_place_of`]); `derived` has the invariants of [`Derived`].
    ///
    /// # Errors
    /// [`SketchError::Lost`] with the objects it no longer yields although constraints or entities of the user still
    /// use them; [`SketchError::Degenerate`] for a yielded entity that is degenerate; [`SketchError::WrongEntityKind`]
    /// if an entity changed its kind and a constraint on it needs the old one.
    ///
    /// # Cost
    /// O(yielded objects · (entities + constraints)), as [`Sketch::with_derived`] for one derivation.
    pub(crate) fn set_derivation_kind(
        &mut self,
        id: DerivationId,
        kind: DerivationKind,
        derived: &Derived,
    ) -> Result<(), SketchError> {
        let derivation = self.derivations_arena_mut().get_mut(id);
        assert_eq!(
            derivation.kind.token(),
            kind.token(),
            "a derivation keeps its kind, which names it"
        );
        assert_eq!(
            kind,
            kind.in_place_of(derivation.kind),
            "an offset keeps the rule for its sides"
        );
        derivation.kind = kind;
        self.bring_up_to_date(&[(id, derived)], &unrelated)?;
        Ok(())
    }
}

/// What an update of derivations has done so far.
#[derive(Default)]
struct Update {
    /// The points that lie where a derivation puts them now.
    points: BTreeSet<SketchPointId>,
    /// The entities that are up to date, and whether a derivation yields them as they are: an entity that is there only
    /// for what uses it, a whole or a part of something larger, is construction geometry.
    entities: BTreeMap<EntityId, bool>,
    /// The names objects had before that have another one now.
    renamed: BTreeMap<SketchObject, Name>,
    /// The names of what is lost.
    lost: Vec<Name>,
    /// What no derivation yields any more and is there only for what uses it, next to the object it goes on with.
    accompanying: Vec<SketchObject>,
    /// Whether an object was added or removed.
    changed: bool,
}

impl Update {
    /// Notes that an entity is up to date, and whether as a derivation yields it.
    fn brought(&mut self, entity: EntityId, yielded: bool) {
        *self.entities.entry(entity).or_default() |= yielded;
    }
}

/// What a derivation has in the sketch and in what of its yield each of it goes on.
struct Plan<'a> {
    id: DerivationId,
    derived: &'a Derived,
    /// What the points yielded now are found by.
    points_now: Vec<Image>,
    /// What the entities yielded now are found by.
    entities_now: Vec<Image>,
    /// The points of the derivation before the update.
    had_points: Vec<SketchPointId>,
    /// The entities of the derivation before the update.
    had_entities: Vec<EntityId>,
    /// Per point yielded now the one of the sketch that goes on in it.
    point_of: Vec<Option<SketchPointId>>,
    /// Per entity yielded now the one of the sketch that goes on in it.
    entity_of: Vec<Option<EntityId>>,
    /// The points that go on with another one in the point yielded at the position.
    points_with: Vec<(SketchPointId, usize)>,
    /// The entities that go on with another one in the entity yielded at the position.
    entities_with: Vec<(EntityId, usize)>,
    /// The entities that go on as a whole, with its position in [`Derived::wholes`].
    whole_of: Vec<(EntityId, usize)>,
    /// The points only wholes have that the sketch asks for, by their position in [`Derived::wholes`], with the one of
    /// the sketch that goes on in it.
    whole_points: Vec<(usize, Option<SketchPointId>)>,
}

/// What goes on as a whole in an update, whichever derivation offers it.
struct GoingOnWhole {
    /// The entities.
    entities: BTreeSet<EntityId>,
    /// The points only wholes have, e.g. the middle of an arc.
    points: BTreeSet<SketchPointId>,
}

impl GoingOnWhole {
    /// What goes on as a whole in one of the `plans`.
    fn of(plans: &[Plan<'_>]) -> GoingOnWhole {
        let entities = plans.iter().flat_map(|plan| &plan.whole_of).map(|&(e, _)| e);
        let points = plans.iter().flat_map(|plan| &plan.whole_points).filter_map(|&(_, p)| p);
        GoingOnWhole {
            entities: entities.collect(),
            points: points.collect(),
        }
    }
}

impl Plan<'_> {
    /// Whether the point goes on in something the derivation yields.
    fn has_place_for(&self, point: SketchPointId) -> bool {
        self.point_of.contains(&Some(point))
            || self.points_with.iter().any(|&(p, _)| p == point)
            || self.whole_points.iter().any(|&(_, had)| had == Some(point))
    }

    /// The points at the ends of what an entity goes on in ([`ends_seen`]), by their positions in the points yielded
    /// now: of the curve itself, of the larger one it is a part of, or of the whole from its first piece to its last.
    /// None for an entity that goes on in nothing, or in a closed curve.
    fn ends_of(&self, entity: EntityId) -> Option<(usize, usize)> {
        let itself = self.entity_of.iter().position(|&e| e == Some(entity));
        let larger = || {
            self.entities_with
                .iter()
                .find(|&&(e, _)| e == entity)
                .map(|&(_, at)| at)
        };
        if let Some(at) = itself.or_else(larger) {
            return ends_seen(&self.derived.entities[at].geometry);
        }
        let &(_, whole) = self.whole_of.iter().find(|&&(e, _)| e == entity)?;
        let wholes = &self.derived.wholes.as_deref()?.derived;
        let (start, end) = ends_seen(&wholes.entities[whole].geometry)?;
        let yielded = |end: usize| self.derived.points.iter().position(|p| p.key == wholes.points[end].key);
        yielded(start).zip(yielded(end))
    }
}

/// The points at the ends of an image: those of the curve it is, or twice its only point where the curve is seen end
/// on. None for a closed curve.
fn ends_seen<P: Clone>(geometry: &EntityGeometry<P>) -> Option<(P, P)> {
    match geometry {
        EntityGeometry::Point(image) => Some((image.point.clone(), image.point.clone())),
        curve => curve.ends(),
    }
}

/// The objects of the sketch that are what a derivation yields, in the order in which it yields them.
struct Taken {
    points: Vec<SketchPointId>,
    entities: Vec<EntityId>,
}

/// The name of an object of a derivation, taken apart.
pub(crate) struct TakenName {
    /// The derivation that took it first.
    creator: Name,
    /// What it is of its sources.
    pub role: Token,
    /// What it is named after.
    pub sources: Vec<Name>,
    rank: u32,
}

impl TakenName {
    /// The parts of `name`; none for a name no derivation gives.
    pub(crate) fn of(name: &Name) -> Option<TakenName> {
        let NameBody::Created { creator, role, sources } = name.stem().body().clone() else {
            return None;
        };
        let rank = rank_of(name);
        Some(TakenName {
            creator,
            role,
            sources,
            rank,
        })
    }

    /// Whether `other` names an object of the same derivation in the same role, of as many sources.
    pub(crate) fn is_like(&self, other: &TakenName) -> bool {
        self.creator == other.creator && self.role == other.role && self.sources.len() == other.sources.len()
    }
}

/// Whether an object with this name is named after what the key names, in the same role, whichever derivation took it.
pub(crate) fn is_named_after(name: &Name, key: &DerivedKey) -> bool {
    TakenName::of(name).is_some_and(|had| key.is_of(had.role, &had.sources))
}

/// The rank of `name` among those of one stem.
fn rank_of(name: &Name) -> u32 {
    name.links().last().map_or(NO_RANK, |link| link.key().rank)
}

/// The one object in its role that a sketch has, or a derivation yields, from one source alone.
#[derive(Clone, Debug)]
struct Alone {
    role: Token,
    source: Name,
    /// The point in its middle.
    middle: Vec2,
}

impl Alone {
    fn at(role: Token, source: Name, place: &Place) -> Alone {
        Alone {
            role,
            source,
            middle: place.0[1].xy(),
        }
    }
}

/// The entities of a yield that are named after one source alone, and the points that are the image of one, with their
/// role, that source and the point in their middle; of several in one role from one source none. A point on a curve in
/// another role, e.g. its centre, says nothing of where the curve lies: that of a ring on a cone is the point the flat
/// turns about.
fn yielded_alone(derived: &Derived) -> Vec<Alone> {
    let entities = derived
        .entities
        .iter()
        .map(|entity| (&entity.key, place(&entity.geometry, |&p| derived.points[p].position)));
    let points = derived
        .points
        .iter()
        .filter(|point| point.key.role == Token::Projected)
        .map(|point| (&point.key, Place([point.position; 3])));
    let named = entities
        .chain(points)
        .filter_map(|(key, place)| match &key.sources[..] {
            [source] => Some(Alone::at(key.role, source.clone(), &place)),
            _ => None,
        });
    alone(named)
}

/// `named` without those that share their role and their source with another one.
fn alone(named: impl Iterator<Item = Alone>) -> Vec<Alone> {
    let named: Vec<Alone> = named.collect();
    let is_alone = |one: &&Alone| {
        let same = |other: &&Alone| other.role == one.role && other.source == one.source;
        named.iter().filter(same).count() == 1
    };
    named.iter().filter(is_alone).cloned().collect()
}

/// The one object of `had` that is `asked` for; none where it is none or several.
fn only(had: &[Alone], asked: impl Fn(&Alone) -> bool) -> Option<&Alone> {
    let mut found = had.iter().filter(|one| asked(one));
    let one = found.next()?;
    found.next().is_none().then_some(one)
}

/// The place of the point `at` of the plane.
fn point_place(at: Vec2) -> Place {
    Place([at.with_z(0.0); 3])
}

/// Where a geometry lies whose points lie where `at` says.
///
/// # Preconditions
/// The geometry is of a kind a derivation yields: no conic, no spline and no text.
pub(crate) fn place<P>(geometry: &EntityGeometry<P>, at: impl Fn(&P) -> Vec3) -> Place {
    Place(match geometry {
        EntityGeometry::Point(p) => [at(&p.point); 3],
        EntityGeometry::Line(l) => [at(&l.start), (at(&l.start) + at(&l.end)) * 0.5, at(&l.end)],
        EntityGeometry::Circle(c) => {
            let (center, out) = (at(&c.center), Vec3::X * c.radius);
            [center - out, center, center + out]
        }
        EntityGeometry::Ellipse(e) => {
            let (center, major) = (at(&e.center), at(&e.major));
            [center - (major - center), center, major]
        }
        EntityGeometry::Arc(a) => [at(&a.start), at(&a.mid), at(&a.end)],
        EntityGeometry::EllipticalArc(a) => [at(&a.start), at(&a.mid), at(&a.end)],
        EntityGeometry::FixedCurve(f) => [f.t0, (f.t0 + f.t1) / 2.0, f.t1].map(|t| f.curve.eval(t)),
        EntityGeometry::FixedPlane(p) => [p.origin, p.origin, p.origin + p.normal],
        EntityGeometry::Conic(_)
        | EntityGeometry::InterpolatingSpline(_)
        | EntityGeometry::ControlPointSpline(_)
        | EntityGeometry::Text(_) => {
            panic!("no derivation yields a conic, a spline or a text")
        }
    })
}

/// `derivations` with `id` in its place in their order; somewhere among them where they are in another one, as a file
/// may have them.
fn with(derivations: &[DerivationId], id: DerivationId) -> Vec<DerivationId> {
    let mut all = derivations.to_vec();
    all.insert(all.partition_point(|&d| d < id), id);
    all
}

/// `derivations` without `id`.
pub(crate) fn without(derivations: &[DerivationId], id: DerivationId) -> Vec<DerivationId> {
    derivations.iter().copied().filter(|&d| d != id).collect()
}

/// No object is another one under another name: how names relate where what is yielded is named as the sketch knows it,
/// while the sketch is edited.
pub(crate) fn unrelated(_: &Name, _: &Name) -> Relation {
    Relation::Disjoint
}

impl Sketch {
    /// Whether an entity all of `derivations` yield is construction geometry: if each of them yields such.
    pub(crate) fn is_construction_of(&self, derivations: &[DerivationId]) -> bool {
        derivations.iter().all(|&d| self.derivation(d).construction)
    }

    /// True if a constraint, an entity of the user, a copy on another turn or a pattern uses the point; what
    /// derivations build on it does not count.
    ///
    /// # Cost
    /// O(entities + constraints + points).
    fn is_point_used_by_user(&self, p: SketchPointId) -> bool {
        !self.constraints_on_point(p).is_empty()
            || !self.copies_of_point(p).is_empty()
            || self.is_center_of_pattern(p)
            || self.is_repeated_point(p)
            || self
                .entities_on_point(p)
                .into_iter()
                .any(|e| !self.entity(e).is_derived())
    }

    /// Brings what the derivations have in the sketch up to date with what they yield now (see the module): finds in
    /// what every object goes on, then puts everything yielded in its place, then lets go of what is left.
    ///
    /// # Parameters
    /// - `yields`: every derivation to bring up to date with what it yields now, in their order.
    /// - `relate`: how the object of today with the second name relates to the one the sketch knows by the first.
    ///
    /// # Returns
    /// Per derivation the objects of the sketch that are what it yields, and what the update has done.
    ///
    /// # Errors
    /// [`SketchError::Lost`] with what is lost; [`SketchError::Degenerate`] for a yielded entity that is degenerate;
    /// [`SketchError::WrongEntityKind`] if an entity changed its kind and a constraint on it, or a pattern about it,
    /// needs the old one.
    fn bring_up_to_date(
        &mut self,
        yields: &[(DerivationId, &Derived)],
        relate: &impl Fn(&Name, &Name) -> Relation,
    ) -> Result<(Vec<Taken>, Update), SketchError> {
        let mut update = Update::default();
        let mut left = Vec::with_capacity(yields.len());
        for &(id, derived) in yields {
            let (derived, released) = self.still_yielded(id, derived, relate);
            self.derivations_arena_mut().get_mut(id).released = released;
            left.push((id, derived));
        }
        let mut plans: Vec<Plan<'_>> = left
            .iter()
            .map(|(id, derived)| self.plan_wholes(*id, derived))
            .collect();
        let wholes = GoingOnWhole::of(&plans);
        for n in 0..plans.len() {
            self.plan_rest(&mut plans[n], &wholes, relate, &mut update);
            self.agree(&mut plans, n, n, &update);
            self.follow(&plans[n], &mut update);
        }
        // What a derivation has nothing for may have got its name from a later one.
        for n in 0..plans.len() {
            self.agree(&mut plans, n, yields.len(), &update);
        }
        for n in self.ends_go_on(&mut plans) {
            self.follow(&plans[n], &mut update);
        }
        for plan in &mut plans {
            self.lead_by_rank(plan);
        }
        let mut taken = Vec::with_capacity(plans.len());
        for plan in &plans {
            taken.push(self.put(plan, &mut update)?);
        }
        for (plan, taken) in plans.iter().zip(&taken) {
            self.let_go(plan, taken, &mut update);
        }
        if !update.lost.is_empty() {
            update.lost.sort();
            update.lost.dedup();
            return Err(SketchError::Lost(update.lost));
        }
        for (&entity, &yielded) in &update.entities {
            let derivations = self.entity(entity).derivations.clone();
            let construction = !yielded || self.is_construction_of(&derivations);
            self.set_entity_derivations(entity, derivations, construction);
            for c in self.constraints_on_entity(entity) {
                self.check_constraint(&self.constraint(c).constraint)?;
            }
            self.check_guide(entity)?;
        }
        Ok((taken, update))
    }

    /// Brings what one derivation has in the sketch up to date with `derived`, what it yields now, while the sketch is
    /// edited or settled ([`Sketch::bring_up_to_date`]).
    ///
    /// # Parameters
    /// - `relate`: how the object of today with the second name relates to the one the sketch knows by the first.
    ///
    /// # Returns
    /// True if an object was made or went.
    ///
    /// # Errors
    /// Those of [`Sketch::set_derivation_kind`].
    pub(crate) fn bring_one_up_to_date(
        &mut self,
        id: DerivationId,
        derived: &Derived,
        relate: &impl Fn(&Name, &Name) -> Relation,
    ) -> Result<bool, SketchError> {
        let (_, update) = self.bring_up_to_date(&[(id, derived)], relate)?;
        let went = self.let_go_unused(&update.accompanying);
        Ok(update.changed || went)
    }

    /// Removes those of `accompanying` ([`Update::accompanying`]) that nothing uses any more, once the copies on other
    /// turns that used them stand on what they go on with.
    ///
    /// # Returns
    /// True if one went.
    ///
    /// # Cost
    /// O(`accompanying` · (entities + constraints + points)).
    fn let_go_unused(&mut self, accompanying: &[SketchObject]) -> bool {
        let mut changed = false;
        for &object in accompanying {
            match object {
                SketchObject::Entity(entity) if !self.is_entity_used(entity) => self.remove_entity_only(entity),
                SketchObject::Point(point) if !self.is_point_used(point) => self.remove_point(point),
                _ => continue,
            }
            changed = true;
        }
        changed
    }

    /// What the derivation `id`, which yields `derived` now, has in the sketch, and which of it goes on in the wholes
    /// it offers; the rest goes on in nothing yet ([`Sketch::plan_rest`]).
    ///
    /// # Preconditions
    /// `derived` is for the space of the sketch.
    fn plan_wholes<'a>(&self, id: DerivationId, derived: &'a Derived) -> Plan<'a> {
        assert_eq!(
            derived.space,
            self.space(),
            "a derivation yields for the space of its sketch"
        );
        // Of several points of one source at one place, the first by its rank is the one the curves run to.
        let mut had_points = self.derived_points(id);
        had_points.sort_by_key(|&p| rank_of(&self.point(p).name));
        let mut plan = Plan {
            id,
            derived,
            points_now: self.point_images(id, derived),
            entities_now: self.entity_images(id, derived),
            had_points,
            had_entities: self.derived_entities(id),
            point_of: vec![None; derived.points.len()],
            entity_of: vec![None; derived.entities.len()],
            points_with: Vec::new(),
            entities_with: Vec::new(),
            whole_of: Vec::new(),
            whole_points: Vec::new(),
        };
        if let Some(wholes) = derived.wholes.as_deref() {
            let had: Vec<Option<Image>> = plan.had_entities.iter().map(|&e| self.entity_image(id, e)).collect();
            plan.whole_of = self.entities_of_wholes(&plan, wholes, &had);
            let had: Vec<Option<Image>> = plan.had_points.iter().map(|&p| self.point_image(id, p)).collect();
            plan.whole_points = self.points_of_wholes(&plan, &wholes.derived, &had);
        }
        plan
    }

    /// In what of its yield each object of the derivation of `plan` goes on that does not go on as a whole. An entity
    /// that would go on in one of several pieces although a constraint needs the whole is noted as lost.
    ///
    /// # Parameters
    /// - `wholes`: what goes on as a whole for any derivation of the update. This one may yield a piece of it under its
    ///   name; it is not looked for there.
    fn plan_rest(
        &self,
        plan: &mut Plan<'_>,
        wholes: &GoingOnWhole,
        relate: &impl Fn(&Name, &Name) -> Relation,
        update: &mut Update,
    ) {
        let (id, derived) = (plan.id, plan.derived);
        let looked_for = |&e: &EntityId| self.entity_image(id, e).filter(|_| !wholes.entities.contains(&e));
        let had: Vec<Option<Image>> = plan.had_entities.iter().map(looked_for).collect();
        for (&entity, went) in plan.had_entities.iter().zip(tracked(&had, &plan.entities_now, relate)) {
            match went {
                Tracked::At { at, one_of_pieces } => {
                    plan.entity_of[at] = Some(entity);
                    let runs_on = !matches!(derived.entities[at].geometry, EntityGeometry::FixedCurve(_));
                    let needs_whole = |c| self.constraint(c).constraint.needs_whole(&entity, runs_on);
                    if one_of_pieces && self.constraints_on_entity(entity).into_iter().any(needs_whole) {
                        update.lost.push(self.entity(entity).name.clone());
                    }
                }
                Tracked::With(at) => plan.entities_with.push((entity, at)),
                Tracked::Gone => {}
            }
        }
        let looked_for = |&p: &SketchPointId| self.point_image(id, p).filter(|_| !wholes.points.contains(&p));
        let had: Vec<Option<Image>> = plan.had_points.iter().map(looked_for).collect();
        for (&point, went) in plan.had_points.iter().zip(tracked(&had, &plan.points_now, relate)) {
            match went {
                Tracked::At { at, .. } => plan.point_of[at] = Some(point),
                // Two points of the user's become one only where they fall together, not where what they lie on does.
                Tracked::With(at)
                    if derived.double.contains(&at)
                        || is_named_after(&self.point(point).name, &derived.points[at].key) =>
                {
                    plan.points_with.push((point, at));
                }
                Tracked::With(_) | Tracked::Gone => {}
            }
        }
    }

    /// Lets the derivation of the plan at `n` go on in the objects of others where they yield the same as it does (see
    /// the module): for everything it yields that nothing of its own goes on in, or something that has another name
    /// yet, the object of that name of another derivation that yields it at the same place. What it had for it goes on
    /// with that one, unless both were taken from the same object before.
    ///
    /// # Parameters
    /// - `followed`: how many of the plans have been followed ([`Sketch::follow`]), so that what goes on by them has
    ///   the name of what it goes on in.
    ///
    /// # Cost
    /// O(yields) where everything has its name; else an index of the objects of the sketch, and O(yields) of the other
    /// derivation per object found by its name.
    fn agree(&self, plans: &mut [Plan<'_>], n: usize, followed: usize, update: &Update) {
        let id = plans[n].id;
        let mut shared = None;
        let mut of_others =
            |image: &Image, own: Option<SketchObject>, plans: &[Plan<'_>], is_asked: fn(&SketchObject) -> bool| {
                self.shareable(id, image, &mut shared)
                    .filter(is_asked)
                    .filter(|&theirs| own.is_none_or(|own| !self.were_one(own, theirs, update)))
                    .find(|&theirs| self.goes_on_at(theirs, &image.place, plans, followed))
            };
        for k in 0..plans[n].entity_of.len() {
            let own = plans[n].entity_of[k];
            let key = &plans[n].derived.entities[k].key;
            if own.is_some_and(|e| n < followed || is_named_after(&self.entity(e).name, key)) {
                continue;
            }
            let image = &plans[n].entities_now[k];
            let is_entity = |object: &SketchObject| matches!(object, SketchObject::Entity(_));
            if let Some(SketchObject::Entity(theirs)) =
                of_others(image, own.map(SketchObject::Entity), plans, is_entity)
            {
                plans[n].entity_of[k] = Some(theirs);
                plans[n].entities_with.extend(own.map(|own| (own, k)));
            }
        }
        for k in 0..plans[n].point_of.len() {
            let own = plans[n].point_of[k];
            let key = &plans[n].derived.points[k].key;
            if own.is_some_and(|p| n < followed || is_named_after(&self.point(p).name, key)) {
                continue;
            }
            let image = &plans[n].points_now[k];
            let is_point = |object: &SketchObject| matches!(object, SketchObject::Point(_));
            if let Some(SketchObject::Point(theirs)) = of_others(image, own.map(SketchObject::Point), plans, is_point) {
                plans[n].point_of[k] = Some(theirs);
                plans[n].points_with.extend(own.map(|own| (own, k)));
            }
        }
    }

    /// Whether two points or two entities were taken from the same object in the same role before the update.
    fn were_one(&self, a: SketchObject, b: SketchObject, update: &Update) -> bool {
        let taken_from = |object: SketchObject| {
            let name = update.renamed.get(&object).or(match object {
                SketchObject::Point(p) => Some(&self.point(p).name),
                SketchObject::Entity(e) => Some(&self.entity(e).name),
                SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => None,
            });
            name.and_then(TakenName::of).map(|had| (had.role, had.sources))
        };
        taken_from(a) == taken_from(b)
    }

    /// Whether a point or an entity goes on at `place` by a plan of a derivation it belongs to. By a plan that is not
    /// followed yet it goes on in what has its name and its rank.
    ///
    /// # Parameters
    /// - `followed`: how many of the plans have been followed.
    fn goes_on_at(&self, object: SketchObject, place: &Place, plans: &[Plan<'_>], followed: usize) -> bool {
        let (name, derivations) = match object {
            SketchObject::Point(p) => (&self.point(p).name, &self.point(p).derivations),
            SketchObject::Entity(e) => (&self.entity(e).name, &self.entity(e).derivations),
            SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => return false,
        };
        let is_yielded_as = |key: &DerivedKey| rank_of(name) == key.rank && is_named_after(name, key);
        let place_by = |m: usize, plan: &Plan<'_>| {
            let found = match (object, m < followed) {
                (SketchObject::Point(p), true) => plan.point_of.iter().position(|&of| of == Some(p)),
                (SketchObject::Point(_), false) => plan.derived.points.iter().position(|p| is_yielded_as(&p.key)),
                (SketchObject::Entity(e), true) => plan.entity_of.iter().position(|&of| of == Some(e)),
                (_, _) => plan.derived.entities.iter().position(|e| is_yielded_as(&e.key)),
            };
            let now = match object {
                SketchObject::Point(_) => &plan.points_now,
                _ => &plan.entities_now,
            };
            found.map(|at| now[at].place)
        };
        plans
            .iter()
            .enumerate()
            .filter(|(_, plan)| derivations.contains(&plan.id))
            .any(|(m, plan)| place_by(m, plan).is_some_and(|there| there.coincides(place, LINEAR_RESOLUTION)))
    }

    /// Lets the ends of curves go on with them (see the module): a point something of the user uses that goes on in
    /// nothing any derivation yields, the end of a curve that goes on, goes on in the end that curve has there now, by
    /// every derivation it belongs to that yields that end.
    ///
    /// # Returns
    /// The positions in `plans` of those in which a point goes on by it.
    ///
    /// # Cost
    /// O(points · derivations) to find the points left, and O(entities + constraints + points) and the points of the
    /// derivations it belongs to for each of them.
    fn ends_go_on(&self, plans: &mut [Plan<'_>]) -> BTreeSet<usize> {
        let planned: BTreeSet<DerivationId> = plans.iter().map(|plan| plan.id).collect();
        let mut changed = BTreeSet::new();
        for n in 0..plans.len() {
            for i in 0..plans[n].had_points.len() {
                let point = plans[n].had_points[i];
                let is_left = !plans.iter().any(|plan| plan.has_place_for(point))
                    && self.point(point).derivations.iter().all(|d| planned.contains(d))
                    && self.is_point_used_by_user(point);
                if !is_left {
                    continue;
                }
                let Some(at) = self.end_now(&plans[n], point) else {
                    continue;
                };
                let (key, place) = (&plans[n].derived.points[at].key, plans[n].points_now[at].place);
                for (m, plan) in plans.iter_mut().enumerate() {
                    let is_end = |j: &usize| {
                        let is_named_so = plan.derived.points[*j].key.is_of(key.role, &key.sources);
                        is_named_so && plan.points_now[*j].place.coincides(&place, LINEAR_RESOLUTION)
                    };
                    let there = match plan.had_points.contains(&point) {
                        true => (0..plan.points_now.len()).find(is_end),
                        false => None,
                    };
                    let Some(there) = there else { continue };
                    match plan.point_of[there] {
                        None => plan.point_of[there] = Some(point),
                        Some(_) => plan.points_with.push((point, there)),
                    }
                    changed.insert(m);
                }
            }
        }
        changed
    }

    /// Of several points of one source that go on in one, lets the first by its rank go on in it and the others with
    /// it, now that they have their names: the one the curves run to, as the next update finds it
    /// ([`Sketch::plan_wholes`]). An end that goes on in another vertex ([`Sketch::ends_go_on`]) may come to a point of
    /// that one so.
    ///
    /// # Cost
    /// O(points that go on with another).
    fn lead_by_rank(&self, plan: &mut Plan<'_>) {
        for (point, at) in &mut plan.points_with {
            let Some(leads) = &mut plan.point_of[*at] else { continue };
            let key = &plan.derived.points[*at].key;
            let [other, first] = [*point, *leads].map(|p| &self.point(p).name);
            if is_named_after(other, key) && is_named_after(first, key) && rank_of(other) < rank_of(first) {
                std::mem::swap(point, leads);
            }
        }
    }

    /// The end in which the end `point` of a curve of the derivation goes on, by its position in what the derivation
    /// yields now: of the first curve with this end that goes on, the end its other end does not go on in; the one on
    /// the same side where the other is gone as well. None for a point that ends no such curve.
    fn end_now(&self, plan: &Plan<'_>, point: SketchPointId) -> Option<usize> {
        plan.had_entities.iter().find_map(|&entity| {
            let (first, last) = ends_seen(&self.entity(entity).geometry)?;
            let other = match (first == point, last == point) {
                (true, _) => last,
                (false, true) => first,
                (false, false) => return None,
            };
            let (start, end) = plan.ends_of(entity)?;
            let other_now = plan.point_of.iter().position(|&p| p == Some(other));
            Some(match other_now {
                Some(at) if at == start => end,
                Some(at) if at == end => start,
                Some(_) | None if point == first => start,
                Some(_) | None => end,
            })
        })
    }

    /// The entities of the derivation that go on in one of its `wholes`: those something uses that are what the sketch
    /// knows of the source of the whole, not one of several pieces of that name it knows already. Each with the
    /// position of its whole, no whole twice; where a source has several, on curves of their own, the places decide
    /// ([`tracked`]).
    ///
    /// # Parameters
    /// - `had`: what the entities of the derivation before the update are found by.
    fn entities_of_wholes(&self, plan: &Plan<'_>, wholes: &Wholes, had: &[Option<Image>]) -> Vec<(EntityId, usize)> {
        let asks = |entity: EntityId| {
            let had = TakenName::of(&self.entity(entity).name);
            self.is_entity_used(entity)
                && had.is_some_and(|had| {
                    let is_of = |key: &DerivedKey| key.is_of(had.role, &had.sources);
                    had.rank == NO_RANK || !wholes.pieces.iter().flatten().any(is_of)
                })
        };
        let asking: Vec<Option<Image>> = plan
            .had_entities
            .iter()
            .zip(had)
            .map(|(&entity, image)| image.clone().filter(|_| asks(entity)))
            .collect();
        let images = self.entity_images(plan.id, &wholes.derived);
        plan.had_entities
            .iter()
            .zip(tracked(&asking, &images, &unrelated))
            .filter_map(|(&entity, went)| match went {
                Tracked::At { at, .. } => Some((entity, at)),
                Tracked::With(_) | Tracked::Gone => None,
            })
            .collect()
    }

    /// The points only the `wholes` have, e.g. the middle of an arc, that the sketch asks for: those of the wholes in
    /// which its entities go on, and those something of the user uses alone. By their positions in `wholes`, each with
    /// the point of the sketch that goes on in it.
    ///
    /// # Parameters
    /// - `had`: what the points of the derivation before the update are found by.
    fn points_of_wholes(
        &self,
        plan: &Plan<'_>,
        wholes: &Derived,
        had: &[Option<Image>],
    ) -> Vec<(usize, Option<SketchPointId>)> {
        let needed: BTreeSet<usize> = plan
            .whole_of
            .iter()
            .flat_map(|&(_, at)| wholes.entities[at].geometry.points())
            .collect();
        // The points at the ends are those of the pieces, yielded anyway.
        let own: Vec<usize> = (0..wholes.points.len())
            .filter(|&k| plan.derived.point_with(&wholes.points[k].key).is_none())
            .collect();
        let images = self.point_images(plan.id, wholes);
        let images: Vec<Image> = own.iter().map(|&k| images[k].clone()).collect();
        // As for an entity: one of several points of one name the sketch knows already goes on as such.
        let asks = |point: SketchPointId, image: &Image| {
            TakenName::of(&self.point(point).name).is_some_and(|had| had.rank == NO_RANK)
                || !plan
                    .points_now
                    .iter()
                    .any(|other| other.stems.contains(&image.stems[0]))
        };
        let asking: Vec<Option<Image>> = plan
            .had_points
            .iter()
            .zip(had)
            .map(|(&point, image)| image.clone().filter(|image| asks(point, image)))
            .collect();
        let mut found: Vec<Option<SketchPointId>> = vec![None; own.len()];
        for (&point, went) in plan.had_points.iter().zip(tracked(&asking, &images, &unrelated)) {
            if let Tracked::At { at, .. } = went
                && (needed.contains(&own[at]) || self.is_point_used_by_user(point))
            {
                found[at] = Some(point);
            }
        }
        own.into_iter()
            .zip(found)
            .filter(|(k, had)| had.is_some() || needed.contains(k))
            .collect()
    }

    /// Names every object of a derivation that goes on under another name of its source after the source as it is
    /// called now: by the derivation that took it first, with the rank of what is yielded, or the next one that is
    /// free. A point that goes on with another in one is named after that one's source as well, by which it is found
    /// again. What gets another name is noted in `update` with the one it had. An object whose source is called as
    /// before keeps its name, with the evidence the source has now.
    fn follow(&mut self, plan: &Plan<'_>, update: &mut Update) {
        let itself = plan.point_of.iter().enumerate().filter_map(|(at, &p)| Some((p?, at)));
        let points = itself.chain(plan.points_with.iter().copied()).map(|(p, at)| {
            (
                SketchObject::Point(p),
                &self.point(p).name,
                &plan.derived.points[at].key,
            )
        });
        let entities = plan.entity_of.iter().zip(&plan.derived.entities);
        let entities =
            entities.filter_map(|(e, now)| e.map(|e| (SketchObject::Entity(e), &self.entity(e).name, &now.key)));
        let mut names: Vec<(SketchObject, Name)> = Vec::new();
        let mut leaving: BTreeSet<Name> = BTreeSet::new();
        let mut moved: Vec<(SketchObject, Name, u32)> = Vec::new();
        for (object, name, key) in points.chain(entities) {
            let had = TakenName::of(name).expect("an object goes on by its name");
            if let Some(sources) = key.sources_of(had.role, &had.sources) {
                let mut then_and_now = had.sources.iter().zip(sources);
                if !then_and_now.all(|(then, now)| then.tells_the_same_as(now)) {
                    let stem = Name::created(had.creator, had.role, sources.to_vec());
                    names.push((object, ranked_name(stem, self.name(), had.rank)));
                }
                continue;
            }
            leaving.insert(name.clone());
            update.renamed.entry(object).or_insert_with(|| name.clone());
            let stem = Name::created(had.creator, key.role, key.sources.clone());
            moved.push((object, stem, key.rank));
        }
        let mut given: BTreeSet<Name> = BTreeSet::new();
        for (object, stem, rank) in moved {
            let is_free = |name: &Name| !given.contains(name) && (leaving.contains(name) || self.object(name).is_err());
            let name = free_name(&stem, self.name(), rank, is_free);
            given.insert(name.clone());
            names.push((object, name));
        }
        self.rename(names);
    }

    /// Puts what a derivation yields in its place: what goes on moves there, what another derivation has already is
    /// shared, the rest is added; then the wholes the sketch asks for.
    ///
    /// # Returns
    /// The objects of the sketch that are what the derivation yields.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a yielded entity that is degenerate.
    fn put(&mut self, plan: &Plan<'_>, update: &mut Update) -> Result<Taken, SketchError> {
        let (id, derived) = (plan.id, plan.derived);
        let mut shared = None;
        let mut taken = Taken {
            points: Vec::with_capacity(derived.points.len()),
            entities: Vec::with_capacity(derived.entities.len()),
        };
        for (j, p) in derived.points.iter().enumerate() {
            // Where another derivation has put it elsewhere in this update, it is another point for this one.
            let is_here = |&point: &SketchPointId| {
                !update.points.contains(&point) || self.point(point).position.coincides(p.position, LINEAR_RESOLUTION)
            };
            let had = plan.point_of[j].filter(is_here);
            let point = match had.or_else(|| self.shared_point(id, &plan.points_now[j], &mut shared)) {
                Some(point) => {
                    let derivations = &self.point(point).derivations;
                    if !derivations.contains(&id) {
                        self.set_point_derivations(point, with(derivations, id));
                    }
                    if update.points.insert(point) {
                        self.set_position(point, p.position);
                    }
                    point
                }
                None => self.add_point_of(id, &p.key, p.position, update),
            };
            taken.points.push(point);
        }
        for (j, e) in derived.entities.iter().enumerate() {
            let geometry = e.geometry.map(|&i| taken.points[i]);
            let is_here = |&entity: &EntityId| {
                !update.entities.contains_key(&entity) || {
                    let at = |p: &SketchPointId| self.point(*p).position;
                    place(&self.entity(entity).geometry, at).coincides(&plan.entities_now[j].place, LINEAR_RESOLUTION)
                }
            };
            let had = plan.entity_of[j].filter(is_here);
            let entity = match had.or_else(|| self.shared_entity(id, &plan.entities_now[j], &mut shared)) {
                Some(entity) => {
                    if geometry.is_degenerate() {
                        return Err(SketchError::Degenerate(self.entity(entity).name.clone()));
                    }
                    self.set_geometry(entity, geometry);
                    let Entity {
                        derivations,
                        construction,
                        ..
                    } = self.entity(entity);
                    if !derivations.contains(&id) {
                        self.set_entity_derivations(entity, with(derivations, id), *construction);
                    }
                    entity
                }
                None => {
                    let name = self.free_name_of(id, &e.key);
                    if let EntityGeometry::Point(target) = &geometry {
                        self.analyze_point_entity(&name, target.point);
                    } else {
                        update.changed = true;
                    }
                    let construction = self.derivation(id).construction;
                    let entity = self.insert_checked_entity(name, geometry, construction)?;
                    self.set_entity_derivations(entity, vec![id], construction);
                    entity
                }
            };
            update.brought(entity, true);
            taken.entities.push(entity);
        }
        self.put_wholes(plan, &taken, update)?;
        Ok(taken)
    }

    /// Puts the wholes the sketch asks for in their place, on the points of the pieces at their ends and on points of
    /// their own (the middle and the centre of an arc). A pattern that repeats a whole repeats its pieces next to it.
    ///
    /// # Errors
    /// [`SketchError::Degenerate`] for a whole that is degenerate.
    fn put_wholes(&mut self, plan: &Plan<'_>, taken: &Taken, update: &mut Update) -> Result<(), SketchError> {
        let Some(offered) = plan.derived.wholes.as_deref() else {
            return Ok(());
        };
        let wholes = &offered.derived;
        let mut ids: Vec<Option<SketchPointId>> = wholes
            .points
            .iter()
            .map(|p| plan.derived.point_with(&p.key).map(|j| taken.points[j]))
            .collect();
        for &(k, had) in &plan.whole_points {
            let p = &wholes.points[k];
            let point = match had {
                Some(point) => {
                    self.set_position(point, p.position);
                    point
                }
                None => self.add_point_of(plan.id, &p.key, p.position, update),
            };
            update.points.insert(point);
            ids[k] = Some(point);
        }
        for &(entity, at) in &plan.whole_of {
            let geometry = wholes.entities[at]
                .geometry
                .map(|&k| ids[k].expect("a whole that is asked for has its points"));
            if geometry.is_degenerate() {
                return Err(SketchError::Degenerate(self.entity(entity).name.clone()));
            }
            self.set_geometry(entity, geometry);
            update.brought(entity, false);
            let yielded = plan.derived.entities.iter().zip(&taken.entities);
            let pieces = yielded.filter(|(e, _)| offered.pieces[at].contains(&e.key));
            let pieces: Vec<EntityId> = pieces.map(|(_, &piece)| piece).collect();
            self.repeat_pieces(entity, &pieces);
        }
        Ok(())
    }

    /// Takes the derivation from what it had and no longer yields: what others yield stays theirs, what goes on with
    /// another object lies where that one lies if something uses it, the rest is removed, or lost where something uses
    /// it.
    fn let_go(&mut self, plan: &Plan<'_>, taken: &Taken, update: &mut Update) {
        let id = plan.id;
        let kept: BTreeSet<EntityId> = taken
            .entities
            .iter()
            .copied()
            .chain(plan.whole_of.iter().map(|&(entity, _)| entity))
            .collect();
        for &entity in plan.had_entities.iter().filter(|e| !kept.contains(e)) {
            let others = without(&self.entity(entity).derivations, id);
            let with = plan.entities_with.iter().find(|&&(e, _)| e == entity);
            if !others.is_empty() {
                let construction = self.is_construction_of(&others);
                self.set_entity_derivations(entity, others, construction);
            } else if !self.is_entity_used(entity) {
                update.changed = true;
                self.remove_entity_only(entity);
            } else if let Some(&(_, at)) = with {
                let geometry = self.entity(taken.entities[at]).geometry.clone();
                self.set_geometry(entity, geometry);
                update.brought(entity, false);
                update.accompanying.push(SketchObject::Entity(entity));
            } else {
                update.lost.push(self.entity(entity).name.clone());
            }
        }
        let kept: BTreeSet<SketchPointId> = taken
            .points
            .iter()
            .copied()
            .chain(plan.whole_points.iter().filter_map(|&(_, had)| had))
            .collect();
        for &point in plan.had_points.iter().filter(|p| !kept.contains(p)) {
            let others = without(&self.point(point).derivations, id);
            let with = plan.points_with.iter().find(|&&(p, _)| p == point);
            if !others.is_empty() {
                self.set_point_derivations(point, others);
            } else if !self.is_point_used(point) {
                update.changed = true;
                self.remove_point(point);
            } else if let Some(&(_, at)) = with {
                self.set_position(point, plan.derived.points[at].position);
                update.accompanying.push(SketchObject::Point(point));
            } else {
                update.lost.push(self.point(point).name.clone());
            }
        }
    }

    /// Adds a point the derivation `id` yields under `key`, under its name or the next free one.
    fn add_point_of(&mut self, id: DerivationId, key: &DerivedKey, at: Vec3, update: &mut Update) -> SketchPointId {
        update.changed = true;
        let name = self.free_name_of(id, key);
        let point = self.insert_derived_point(name, at, vec![id]);
        update.points.insert(point);
        point
    }

    /// The name of a new object the derivation `id` yields under `key`: that after the derivation, with the rank of the
    /// key, or the next one that is free where an object of the sketch has it.
    fn free_name_of(&self, id: DerivationId, key: &DerivedKey) -> Name {
        let stem = Name::created(self.derivation(id).name.clone(), key.role, key.sources.clone());
        free_name(&stem, self.name(), key.rank, |name| self.object(name).is_err())
    }

    /// The name after the derivation `id` of another object at the place of the one of a derivation named `name`: in
    /// the role, from the sources and with the rank that one has, or the next rank that is free.
    ///
    /// # Preconditions
    /// A derivation gave the name.
    pub(crate) fn name_after(&self, id: DerivationId, name: &Name) -> Name {
        let had = TakenName::of(name).expect("an object of a derivation has the name a derivation gave it");
        self.free_name_of(id, &DerivedKey::of_rank(had.role, had.sources, had.rank))
    }

    /// What the points `derived` yields are found by, named after the derivation `id`.
    fn point_images(&self, id: DerivationId, derived: &Derived) -> Vec<Image> {
        let of = |(j, p): (usize, &DerivedPoint)| Image {
            double: derived.double.contains(&j),
            ..self.image(id, &p.key, Place([p.position; 3]))
        };
        derived.points.iter().enumerate().map(of).collect()
    }

    /// What the entities `derived` yields are found by, named after the derivation `id`.
    pub(crate) fn entity_images(&self, id: DerivationId, derived: &Derived) -> Vec<Image> {
        let of = |e: &DerivedEntity| self.image(id, &e.key, place(&e.geometry, |&i| derived.points[i].position));
        derived.entities.iter().map(of).collect()
    }

    /// What an object yielded under `key` at `place` is found by.
    fn image(&self, id: DerivationId, key: &DerivedKey, place: Place) -> Image {
        let creator = &self.derivation(id).name;
        let further = key.also.iter().map(|alias| &alias.sources);
        let stems = std::iter::once(&key.sources).chain(further);
        Image {
            stems: stems
                .map(|sources| Name::created(creator.clone(), key.role, sources.clone()))
                .collect(),
            place,
            double: false,
        }
    }

    /// What a point of the sketch is found by among what the derivation `id` yields; none for one no derivation named.
    fn point_image(&self, id: DerivationId, point: SketchPointId) -> Option<Image> {
        let p = self.point(point);
        self.named_image(id, &p.name, Place([p.position; 3]))
    }

    /// What an entity of the sketch is found by among what the derivation `id` yields; none for one no derivation
    /// named.
    pub(crate) fn entity_image(&self, id: DerivationId, entity: EntityId) -> Option<Image> {
        let e = self.entity(entity);
        self.named_image(id, &e.name, place(&e.geometry, |&p| self.point(p).position))
    }

    /// What an object of the derivation `id` called `name` that lies at `at` is found by among what it yields; none for
    /// a name no derivation gives.
    pub(crate) fn named_image(&self, id: DerivationId, name: &Name, at: Place) -> Option<Image> {
        let had = TakenName::of(name)?;
        let key = DerivedKey::new(had.role, had.sources);
        Some(self.image(id, &key, at))
    }

    /// The point of another derivation that is the one `image` is found by, if the derivation `id` may share it: from
    /// the same source in the same role at the same place.
    fn shared_point(&self, id: DerivationId, image: &Image, shared: &mut Option<Shareable>) -> Option<SketchPointId> {
        self.shareable(id, image, shared).find_map(|object| match object {
            SketchObject::Point(p) => {
                let at = Place([self.point(p).position; 3]);
                at.coincides(&image.place, LINEAR_RESOLUTION).then_some(p)
            }
            SketchObject::Entity(_)
            | SketchObject::Constraint(_)
            | SketchObject::Derivation(_)
            | SketchObject::Pattern(_) => None,
        })
    }

    /// The entity of another derivation that is the one `image` is found by, if the derivation `id` may share it: from
    /// the same source in the same role at the same place.
    fn shared_entity(&self, id: DerivationId, image: &Image, shared: &mut Option<Shareable>) -> Option<EntityId> {
        self.shareable(id, image, shared).find_map(|object| match object {
            SketchObject::Entity(e) => {
                let at = |p: &SketchPointId| self.point(*p).position;
                let there = place(&self.entity(e).geometry, at);
                there.coincides(&image.place, LINEAR_RESOLUTION).then_some(e)
            }
            SketchObject::Point(_)
            | SketchObject::Constraint(_)
            | SketchObject::Derivation(_)
            | SketchObject::Pattern(_) => None,
        })
    }

    /// The objects of other derivations from the source and in the role of `image`, if the derivation `id` shares:
    /// those a derivation yields that shares as well. `shared` keeps them by their names, collected when first asked
    /// for.
    fn shareable<'s>(
        &self,
        id: DerivationId,
        image: &Image,
        shared: &'s mut Option<Shareable>,
    ) -> impl Iterator<Item = SketchObject> + use<'s, '_> {
        let shares = |d: DerivationId| {
            let derivation = self.derivation(d);
            derivation.kind.shares() && !derivation.held
        };
        let found = shares(id).then(|| {
            shared.get_or_insert_with(|| {
                let creator = &self.derivation(id).name;
                let mut objects: Shareable = BTreeMap::new();
                let points = self
                    .points()
                    .map(|(p, point)| (SketchObject::Point(p), &point.name, &point.derivations));
                let entities = self
                    .entities()
                    .map(|(e, entity)| (SketchObject::Entity(e), &entity.name, &entity.derivations));
                for (object, name, derivations) in points.chain(entities) {
                    if derivations.contains(&id) || !derivations.iter().any(|&d| shares(d)) {
                        continue;
                    }
                    if let Some(TakenName { role, sources, .. }) = TakenName::of(name) {
                        let stem = Name::created(creator.clone(), role, sources);
                        objects.entry(stem).or_default().push(object);
                    }
                }
                objects
            })
        });
        let stems = image.stems.iter();
        let found: Vec<SketchObject> = found
            .into_iter()
            .flat_map(|objects| stems.clone().filter_map(|stem| objects.get(stem)))
            .flatten()
            .copied()
            .collect();
        found.into_iter()
    }
}

/// The objects a derivation may share by the names they would have under it, without their ranks.
type Shareable = BTreeMap<Name, Vec<SketchObject>>;

/// The first free name of an object with the stem `stem` in the sketch `sketch`: with the rank `rank`, else with the
/// lowest one that is free.
fn free_name(stem: &Name, sketch: &Name, rank: u32, is_free: impl Fn(&Name) -> bool) -> Name {
    std::iter::once(rank)
        .chain(FIRST_NUMBER..)
        .map(|rank| ranked_name(stem.clone(), sketch, rank))
        .find(is_free)
        .expect("a sketch has fewer objects than ranks")
}
