//! What a derivation follows, let go of and taken up again: a live derivation has its sources and is brought up to date
//! with them, a held one keeps what it yielded ([`crate::derivation`]).
//!
//! - **Held for good.** The user breaks the link of a derivation
//!   ([`SketchEdit::HoldDerivation`](crate::SketchEdit::HoldDerivation)): what it yields stays where it is.
//! - **Held for a time.** Where the sources lie outside the part of the sketch, e.g. in another component of the
//!   assembly the part is edited in, the part keeps the derivation held, so that it stands on its own, and whoever
//!   knows the sources keeps them beside it: [`Sketch::held_where`] takes them out, [`Sketch::following`] gives them
//!   back.
//!
//! **An object belongs to live derivations or to held ones, never to both**, as it would have to follow and to stay.
//! The two meet where one of two derivations that share an object ([`crate::taken`]) is held alone: the object goes on
//! with the live ones, with everything the user hung on it, and the held ones get one of their own at its place.

use std::collections::BTreeMap;

use pm_naming::{Name, Reference, Relation};
use pm_numerics::LINEAR_RESOLUTION;

use crate::derivation::{Derivation, Derived, DerivedKey};
use crate::error::SketchError;
use crate::id::{DerivationId, SketchPointId};
use crate::sketch::Sketch;
use crate::taken::{is_named_after, place, unrelated};
use crate::tracking::Place;

/// A derivation by its name with the sources it follows: what [`Sketch::held_where`] takes out of a sketch and
/// [`Sketch::following`] gives back.
#[derive(Clone, Debug, PartialEq)]
pub struct Followed {
    /// The derivation.
    pub derivation: Name,
    /// The objects outside the sketch, in their order; at least one.
    pub sources: Vec<Reference>,
}

impl Sketch {
    /// This sketch with every live derivation that `is_held` says held, all at once, so that what they share they share
    /// further; with their sources, in the order of the derivations.
    ///
    /// # Preconditions
    /// `is_held` is false for the boundary of a Surface Sketch, which has no sources.
    ///
    /// # Cost
    /// A clone of the sketch where a derivation is held, and O(points + entities).
    pub fn held_where(&self, is_held: impl Fn(&Derivation) -> bool) -> (Sketch, Vec<Followed>) {
        let ids: Vec<DerivationId> = self
            .live_derivations()
            .filter(|(_, d)| is_held(d))
            .map(|(id, _)| id)
            .collect();
        let mut work = self.clone();
        let followed = ids
            .into_iter()
            .map(|id| Followed {
                derivation: self.derivation(id).name.clone(),
                sources: work.release_sources(id),
            })
            .collect();
        work.separate_held();
        (work, followed)
    }

    /// This sketch with the derivations of `followed` live again, on their sources: the inverse of
    /// [`Sketch::held_where`]. What they yield stays where it is until they are brought up to date
    /// ([`Sketch::with_yields`]). A derivation the sketch no longer has, or that is live, stays as it is.
    ///
    /// # Preconditions
    /// Every derivation of `followed` has at least one source, of a kind it takes
    /// ([`crate::DerivationKind::accepts`]).
    ///
    /// # Cost
    /// A clone of the sketch and O(points + entities).
    pub fn following(&self, followed: &[Followed]) -> Sketch {
        let mut work = self.clone();
        for Followed { derivation, sources } in followed {
            assert!(!sources.is_empty(), "a derivation follows at least one source");
            let Some(id) = work.held_derivation(derivation) else {
                continue;
            };
            let derivation = work.derivations_arena_mut().get_mut(id);
            derivation.sources.clone_from(sources);
            derivation.held = false;
        }
        work.separate_held();
        work
    }

    /// This sketch with the derivations of `yields` brought up to date with what they yield now, solved, as
    /// [`Sketch::with_derived`] does with all of them; every other derivation keeps what it yields.
    ///
    /// # Parameters
    /// - `yields`: the derivations with what each yields now.
    /// - `relate`: how the object of today with the second name relates to the one the sketch knows by the first.
    ///
    /// # Preconditions
    /// The derivations are live, in their order, each once; what each yields has the invariants of [`Derived`]; no
    /// other derivation has an object of one of them.
    ///
    /// # Errors
    /// Those of [`Sketch::with_derived`].
    ///
    /// # Cost
    /// That of [`Sketch::with_derived`] for the derivations of `yields`.
    pub fn with_yields(
        &self,
        yields: &[(DerivationId, Derived)],
        relate: &impl Fn(&Name, &Name) -> Relation,
    ) -> Result<Sketch, SketchError> {
        let yields: Vec<(DerivationId, &Derived)> = yields.iter().map(|(id, derived)| (*id, derived)).collect();
        self.brought_up_to_date(self, &yields, relate)
    }

    /// Whether what the derivation `id` has in this sketch is what it yields now but for what the user took over
    /// ([`crate::released`]), everything of it at its place. A
    /// derivation that is brought up to date only when asked for may lag behind its sources; what an operation takes
    /// of them then is not what the sketch has.
    ///
    /// # Parameters
    /// - `derived`: what the derivation yields now, under the names the sketch knows the sources by.
    ///
    /// # Preconditions
    /// The derivation exists in this sketch.
    ///
    /// # Cost
    /// O(points + entities) of the sketch and O(yielded objects · objects of the derivation).
    pub fn is_in_place(&self, id: DerivationId, derived: &Derived) -> bool {
        let derived = &*self.still_yielded(id, derived, &unrelated).0;
        let points: Vec<(&Name, Place)> = self
            .derived_points(id)
            .into_iter()
            .map(|p| (&self.point(p).name, Place([self.point(p).position; 3])))
            .collect();
        let entities: Vec<(&Name, Place)> = self
            .derived_entities(id)
            .into_iter()
            .map(|e| (&self.entity(e).name, self.entity(e)))
            .map(|(name, e)| (name, place(&e.geometry, |&p| self.point(p).position)))
            .collect();
        let has = |had: &[(&Name, Place)], key: &DerivedKey, now: Place| {
            had.iter()
                .any(|(name, there)| is_named_after(name, key) && there.coincides(&now, LINEAR_RESOLUTION))
        };
        points.len() == derived.points.len()
            && entities.len() == derived.entities.len()
            && derived
                .points
                .iter()
                .all(|p| has(&points, &p.key, Place([p.position; 3])))
            && derived
                .entities
                .iter()
                .all(|e| has(&entities, &e.key, place(&e.geometry, |&p| derived.points[p].position)))
    }

    /// Holds a derivation for good (see the module).
    ///
    /// # Preconditions
    /// The derivation exists and is live, and is not the boundary.
    pub(crate) fn hold_derivation(&mut self, id: DerivationId) {
        self.release_sources(id);
        self.separate_held();
    }

    /// Takes the sources out of a derivation, which is held from then on.
    ///
    /// # Returns
    /// The sources.
    pub(crate) fn release_sources(&mut self, id: DerivationId) -> Vec<Reference> {
        let derivation = self.derivations_arena_mut().get_mut(id);
        derivation.held = true;
        derivation.own.clear();
        std::mem::take(&mut derivation.sources)
    }

    /// The derivation of this name if it is held.
    fn held_derivation(&self, name: &Name) -> Option<DerivationId> {
        let found = self.derivations().find(|(_, d)| d.held && d.name == *name);
        found.map(|(id, _)| id)
    }

    /// Gives the held derivations objects of their own where they share one with live ones (see the module), at its
    /// place and named after the first of them; a curve of theirs that stood on a shared point stands on theirs.
    fn separate_held(&mut self) {
        let mut own: BTreeMap<SketchPointId, SketchPointId> = BTreeMap::new();
        let points: Vec<SketchPointId> = self.points().filter(|(_, p)| p.is_taken()).map(|(id, _)| id).collect();
        for p in points {
            let point = self.point(p);
            let (held, live) = self.held_and_live(&point.derivations);
            if held.is_empty() || live.is_empty() {
                continue;
            }
            let (name, position) = (self.name_after(held[0], &point.name), point.position);
            self.set_point_derivations(p, live);
            own.insert(p, self.insert_derived_point(name, position, held));
        }
        let entities: Vec<_> = self
            .entities()
            .filter(|(_, e)| e.is_taken())
            .map(|(id, _)| id)
            .collect();
        for e in entities {
            let entity = self.entity(e);
            let (held, live) = self.held_and_live(&entity.derivations);
            if held.is_empty() {
                continue;
            }
            let geometry = entity.geometry.map(|p| own.get(p).copied().unwrap_or(*p));
            if live.is_empty() {
                self.set_geometry(e, geometry);
                continue;
            }
            let name = self.name_after(held[0], &entity.name);
            let construction = self.is_construction_of(&live);
            self.set_entity_derivations(e, live, construction);
            let construction = self.is_construction_of(&held);
            let id = self
                .insert_checked_entity(name, geometry, construction)
                .expect("a copy at the place of an entity of the sketch is as little degenerate as that one");
            self.set_entity_derivations(id, held, construction);
        }
    }

    /// The held ones and the live ones of some derivations, each in their order.
    fn held_and_live(&self, derivations: &[DerivationId]) -> (Vec<DerivationId>, Vec<DerivationId>) {
        derivations.iter().partition(|&&d| self.derivation(d).held)
    }
}
