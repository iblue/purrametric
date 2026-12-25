//! Values a part takes from the assembly around it while it is edited in context: they enter the part as values, never
//! as references, so that the part stands on its own; the root assembly records where each came from
//! ([`InContextLink`]) and refreshes them when asked ([`AssemblyDocument::update_in_context`]).
//!
//! - **A plane** on a face of another occurrence enters the part as a fixed construction plane.
//! - **What a sketch takes** from edges, vertices and faces of another occurrence ([`crate::Surroundings`]) enters the
//!   part as held derivations ([`pm_sketch::Derivation::held`]), fixed in the coordinates of the sketch. While the
//!   sketch is edited in context, its derivations are live on the names of the objects around
//!   ([`AssemblyDocument::followed`]); when the edit ends the part gets them held and the assembly their sources
//!   ([`AssemblyDocument::set_edited_sketch`]).
//!
//! **What cannot be brought up to date** keeps the value it has and is told by what of the part holds it. A derivation
//! follows all its sources or none. Where the sketch cannot follow all of its links, those it lost an object by stay as
//! they were and the others follow; where it cannot tell which one is at fault, as with contradicting constraints, all
//! of them stay.

use std::collections::BTreeMap;
use std::sync::Arc;

use pm_features::{
    Feature, FeatureError, FeaturesReference, Need, Part, PlaneChoice, PlaneDefinition, PlaneFeature, ReferenceError,
};
use pm_naming::{Name, Reference, Relation, Token};
use pm_numerics::Vec3;
use pm_sketch::{Derivation, DerivationId, Derived, Followed, Sketch, SketchError, SketchObject};

use crate::assembly::InContextLink;
use crate::definition::{Content, DefinitionId};
use crate::derive::First;
use crate::document::AssemblyDocument;
use crate::error::AssemblyError;
use crate::occurrence::{OccurrencePath, OccurrenceReference};
use crate::pose::Pose;
use crate::surroundings::{Neighbour, Surroundings};

/// A link with its position among those of the root assembly.
type Numbered = (usize, InContextLink);

/// A derivation of a sketch that is brought up to date from a component around its part.
struct Follower<'a> {
    id: DerivationId,
    followed: Followed,
    neighbour: Neighbour<'a>,
    /// The positions of its links, one per source.
    links: Vec<usize>,
}

/// What an update in context has found so far.
#[derive(Default)]
struct Found {
    /// What could not be brought up to date.
    lost: Vec<AssemblyError>,
    /// The sources that have another name now, by the positions of their links.
    renamed: Vec<(usize, Reference)>,
}

impl Found {
    fn lose(&mut self, feature: &Name, error: AssemblyError) {
        self.lost.push(AssemblyError::InContextLost {
            feature: feature.clone(),
            error: Box::new(error),
        });
    }
}

impl AssemblyDocument {
    /// The part definition at the end of `path` from the root and its pose: the occurrence a part is edited in
    /// context from.
    ///
    /// # Errors
    /// Those of the walk ([`AssemblyDocument::resolve`]); [`AssemblyError::NotAPart`] for an assembly or a mirror
    /// image.
    pub fn part_occurrence(&self, path: &OccurrencePath) -> Result<(DefinitionId, Pose), AssemblyError> {
        let (definition, pose) = self.walk(self.root(), path, First::Member)?;
        match self.definition(definition).content {
            Content::Part(_) => Ok((definition, pose)),
            Content::Assembly(_) | Content::Mirror { .. } => Err(AssemblyError::NotAPart { path: path.clone() }),
        }
    }

    /// The plane of `source` in the frame of the occurrence `edited` (pose `pose`): a point and the unit normal.
    fn plane_value(&self, source: &OccurrenceReference, pose: &Pose) -> Result<(Vec3, Vec3), AssemblyError> {
        let reference = source.reference.clone().ok_or_else(|| AssemblyError::Reference {
            path: source.path.clone(),
            error: ReferenceError::WrongKind,
        })?;
        let resolved = self.resolve(
            &OccurrenceReference {
                path: source.path.clone(),
                reference: None,
            },
            Need::One,
        )?;
        let state = resolved.state.ok_or_else(|| AssemblyError::NotAPart {
            path: source.path.clone(),
        })?;
        let resolve = |r: &Reference| r.resolve(state, Need::One).map_err(|e| FeatureError::Reference(0, e));
        let chosen = PlaneChoice::On(reference)
            .chosen(state, resolve)
            .map_err(|error| AssemblyError::Reference {
                path: source.path.clone(),
                error: match error {
                    FeatureError::Reference(_, error) => error,
                    _ => ReferenceError::WrongKind,
                },
            })?;
        let into = pose.inverse();
        let point = into.apply_point(resolved.pose.apply_point(chosen.origin));
        let normal = into.apply_direction(resolved.pose.apply_direction(chosen.normal));
        Ok((point, normal))
    }

    /// Adds to the part edited from the occurrence `edited`, at its rollback marker, a fixed construction plane with
    /// the plane of `source` (a planar face or a construction plane of another occurrence) in the part's frame, and
    /// records the link in the root assembly. A sketch drawn on it lies where the face lies.
    ///
    /// # Returns
    /// The name of the plane feature.
    ///
    /// # Errors
    /// [`AssemblyError::InContextItself`] if `source` lies in the edited occurrence; those of
    /// [`AssemblyDocument::part_occurrence`] for `edited`; those of [`AssemblyDocument::resolve`] for `source`, and
    /// [`AssemblyError::Reference`] with [`ReferenceError::WrongKind`] for an object that gives no plane.
    pub fn add_in_context_plane(
        &mut self,
        edited: &OccurrencePath,
        source: &OccurrenceReference,
    ) -> Result<Name, AssemblyError> {
        if source.path.starts_with(edited) {
            return Err(AssemblyError::InContextItself);
        }
        let (definition, pose) = self.part_occurrence(edited)?;
        let (point, normal) = self.plane_value(source, &pose)?;
        let mut part = self.definition(definition).part().expect("checked above").clone();
        let name = part.new_feature_name(Token::Plane);
        let plane = PlaneFeature::new(name.clone(), PlaneDefinition::Fixed { point, normal }, false);
        part.insert(Feature::Plane(plane));
        self.set_part(definition, part)?;
        self.root_mut().links_mut().push(InContextLink {
            definition,
            feature: name.clone(),
            source: source.clone(),
            edited_from: edited.clone(),
        });
        Ok(name)
    }

    /// What the derivations of `sketch`, a sketch of the part `definition`, took from the assembly around while the
    /// part was edited from the occurrence `edited`: with it the sketch follows its sources again
    /// ([`Sketch::following`]).
    ///
    /// # Returns
    /// Per held derivation with links its sources, by the names the sketch knows them by.
    ///
    /// # Cost
    /// O(derivations · links).
    pub fn followed(&self, definition: DefinitionId, sketch: &Sketch, edited: &OccurrencePath) -> Vec<Followed> {
        let held = sketch.derivations().filter(|(_, d)| d.held);
        held.filter_map(|(_, derivation)| {
            let links = self.links_held_by(definition, &derivation.name);
            let sources: Vec<Reference> = links
                .filter(|l| l.edited_from == *edited)
                .filter_map(|l| l.source.known())
                .collect();
            (!sources.is_empty()).then(|| Followed {
                derivation: derivation.name.clone(),
                sources,
            })
        })
        .collect()
    }

    /// The links of what `holder` of the part `definition` holds, in the order of their sources.
    pub fn links_held_by<'a>(
        &'a self,
        definition: DefinitionId,
        holder: &'a Name,
    ) -> impl Iterator<Item = &'a InContextLink> {
        let links = self.root_assembly().links().iter();
        links.filter(move |l| l.definition == definition && l.feature == *holder)
    }

    /// The part `part` with the sketch `sketch` in place of the one its feature `at` edits, as it was edited in the
    /// context of an assembly: what it takes from other components is held in the part.
    ///
    /// # Returns
    /// What the held derivations follow, for [`AssemblyDocument::follow`].
    ///
    /// # Preconditions
    /// The feature edits a sketch, of the name and the space of `sketch`.
    pub fn set_edited_sketch(part: &mut Part, at: usize, sketch: &Sketch) -> Vec<Followed> {
        let (held, followed) = sketch.held_where(is_in_context);
        let mut feature = part.features()[at].clone();
        feature.set_edited_sketch(Arc::new(held));
        part.replace(at, feature);
        followed
    }

    /// Records in the root assembly what the derivations of `sketch`, a sketch of the part `definition` edited from the
    /// occurrence `edited`, follow from now on, in place of what they followed as seen from there.
    ///
    /// # Preconditions
    /// The part holds the derivations of `followed`; their sources are objects of other components, by the names the
    /// sketch knows ([`Name::of_component`]).
    ///
    /// # Cost
    /// O(links · derivations of the sketch).
    pub fn follow(
        &mut self,
        definition: DefinitionId,
        sketch: &Sketch,
        followed: &[Followed],
        edited: &OccurrencePath,
    ) {
        let is_of_sketch = |holder: &Name| sketch.derivations().any(|(_, d)| d.name == *holder);
        let links = self.root_mut().links_mut();
        links.retain(|l| !(l.definition == definition && l.edited_from == *edited && is_of_sketch(&l.feature)));
        for Followed { derivation, sources } in followed {
            links.extend(sources.iter().map(|source| InContextLink {
                definition,
                feature: derivation.clone(),
                source: OccurrenceReference::of_known(source).expect("a link leads to an object of a component"),
                edited_from: edited.clone(),
            }));
        }
    }

    /// Drops the links that hold nothing any more: of a definition the document no longer has, of a feature or a
    /// derivation the part no longer has, and those taken for an occurrence that places another definition now.
    pub(crate) fn settle_links(&mut self) {
        let is_kept = |link: &InContextLink| {
            let holds = |part: &Part| holder(part, &link.feature).is_some();
            let is_held = self.find(link.definition).and_then(|d| d.part()).is_some_and(holds);
            let placed = self.walk(self.root(), &link.edited_from, First::Member);
            // An occurrence that is suppressed or missing may come back.
            is_held && placed.map_or(true, |(definition, _)| definition == link.definition)
        };
        let links = self.root_assembly().links();
        let kept: Vec<InContextLink> = links.iter().filter(|l| is_kept(l)).cloned().collect();
        if kept.len() != links.len() {
            *self.root_mut().links_mut() = kept;
        }
    }

    /// Takes the value of every in-context link of the part `definition` again from its source at the current
    /// poses, in the frame of the occurrence it was edited from, and writes the new values into the part as one edit,
    /// which every occurrence of the part shares: features first to last, so that a sketch on a plane taken in context
    /// takes its geometry where the plane lies now. A link whose source has another name now goes on with that one.
    ///
    /// # Returns
    /// [`AssemblyError::InContextLost`] for everything that keeps its value (see the module): per plane or derivation
    /// whose source or occurrence no longer resolves or gives what is needed, that the part no longer has, or whose
    /// objects the sketch lost; per sketch that cannot follow its links.
    ///
    /// # Errors
    /// [`AssemblyError::NotAPartDefinition`] if `definition` is no part of the document.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// Per plane a resolution; per sketch with links a regeneration of the part up to it, a derivation per link and a
    /// solve, one more solve where an object is lost.
    pub fn update_in_context(&mut self, definition: DefinitionId) -> Result<Vec<AssemblyError>, AssemblyError> {
        let mut part: Part = self
            .find(definition)
            .and_then(|d| d.part())
            .ok_or(AssemblyError::NotAPartDefinition { definition })?
            .clone();
        let mut found = Found::default();
        let mut by_feature: BTreeMap<usize, Vec<Numbered>> = BTreeMap::new();
        for (n, link) in self.root_assembly().links().iter().enumerate() {
            if link.definition != definition {
                continue;
            }
            match holder(&part, &link.feature) {
                Some(at) => by_feature.entry(at).or_default().push((n, link.clone())),
                None => found.lose(
                    &link.feature,
                    AssemblyError::UnknownName {
                        name: link.feature.clone(),
                    },
                ),
            }
        }
        let mut changed = false;
        for (at, links) in by_feature {
            let feature = part.features()[at].clone();
            changed |= match &feature {
                Feature::Plane(plane) => self.update_plane(&mut part, at, plane, &links, &mut found),
                _ => self.update_sketch(&mut part, at, &links, &mut found),
            };
        }
        if !found.renamed.is_empty() {
            let links = self.root_mut().links_mut();
            for (n, known) in &found.renamed {
                links[*n].source =
                    OccurrenceReference::of_known(known).expect("a link leads to an object of a component");
            }
        }
        if changed {
            self.set_part(definition, part)?;
        }
        Ok(found.lost)
    }

    /// Takes the plane of the fixed construction plane `plane`, the feature `at` of `part`, again by its link.
    ///
    /// # Returns
    /// Whether the part changed.
    fn update_plane(
        &self,
        part: &mut Part,
        at: usize,
        plane: &PlaneFeature,
        links: &[Numbered],
        found: &mut Found,
    ) -> bool {
        let mut changed = false;
        for (_, link) in links {
            let value = self
                .part_occurrence(&link.edited_from)
                .and_then(|(_, pose)| self.plane_value(&link.source, &pose));
            let (point, normal) = match value {
                Ok(value) => value,
                Err(error) => {
                    found.lose(&link.feature, error);
                    continue;
                }
            };
            let mut new = Feature::Plane(PlaneFeature::new(
                link.feature.clone(),
                PlaneDefinition::Fixed { point, normal },
                plane.flip(),
            ));
            new.adopt_settings(&part.features()[at]);
            part.replace(at, new);
            changed = true;
        }
        changed
    }

    /// Brings the derivations of the sketch the feature `at` of `part` edits up to date by their links, where the
    /// sketch lies now.
    ///
    /// # Returns
    /// Whether the part changed.
    fn update_sketch(&self, part: &mut Part, at: usize, links: &[Numbered], found: &mut Found) -> bool {
        // A feature that fails is told by the part; what the sketch lies on is computed or not.
        let _ = part.update();
        let feature = part.features()[at].name().clone();
        let Some(Ok((sketch, faces))) = part.edited_sketch_in_place(at) else {
            found.lose(
                &feature,
                AssemblyError::NotComputed {
                    feature: feature.clone(),
                },
            );
            return false;
        };
        let mut around: BTreeMap<OccurrencePath, Result<Surroundings, AssemblyError>> = BTreeMap::new();
        for (_, link) in links {
            let edited = &link.edited_from;
            around
                .entry(edited.clone())
                .or_insert_with(|| Surroundings::new(self, edited));
        }
        let (mut followers, mut yields) = (Vec::new(), Vec::new());
        for (id, derivation) in sketch.derivations().filter(|(_, d)| d.held) {
            let own: Vec<&Numbered> = links.iter().filter(|(_, l)| l.feature == derivation.name).collect();
            let Some((_, first)) = own.first() else {
                continue;
            };
            let sources: Vec<Reference> = own.iter().filter_map(|(_, l)| l.source.known()).collect();
            let derived = match &around[&first.edited_from] {
                Err(error) => Err(error.clone()),
                Ok(around) => around
                    .neighbour_of(sources.iter().map(Reference::name))
                    .and_then(|neighbour| {
                        if faces.is_some() {
                            let error = SketchError::NotOnFaces(sources[0].name().clone());
                            return Err(AssemblyError::Sketch(Box::new(error)));
                        }
                        let derived = neighbour.derived(derivation.kind, &sources, &sketch, Some(id))?;
                        Ok((neighbour, derived))
                    }),
            };
            match derived {
                Err(error) => found.lose(&derivation.name, error),
                Ok((neighbour, derived)) => {
                    followers.push(Follower {
                        id,
                        followed: Followed {
                            derivation: derivation.name.clone(),
                            sources,
                        },
                        neighbour,
                        links: own.iter().map(|(n, _)| *n).collect(),
                    });
                    yields.push((id, derived));
                }
            }
        }
        let Some(updated) = brought_along(&sketch, &feature, &mut followers, yields, found) else {
            return false;
        };
        for follower in &followers {
            for (n, source) in follower.links.iter().zip(&follower.followed.sources) {
                let now = follower.neighbour.refreshed(source);
                found.renamed.extend(now.map(|now| (*n, now)));
            }
        }
        Self::set_edited_sketch(part, at, &updated);
        true
    }

    /// The in-context links whose source no longer resolves, each as [`AssemblyError::InContextLost`] of what holds the
    /// value: what the user is told as long as it is so.
    ///
    /// # Preconditions
    /// The document is regenerated.
    ///
    /// # Cost
    /// A resolution per link.
    pub fn lost_links(&self) -> Vec<AssemblyError> {
        let mut found = Found::default();
        for link in self.root_assembly().links() {
            let part = self.find(link.definition).and_then(|d| d.part());
            let is_plane = part.is_some_and(|part| part.position(&link.feature).is_some());
            // A plane is one; a derivation takes all the pieces its object is in now.
            let need = if is_plane { Need::One } else { Need::Many };
            if let Err(error) = self.resolve(&link.source, need) {
                found.lose(&link.feature, error);
            }
        }
        found.lost
    }
}

/// Whether a derivation takes something from another component than the part of its sketch.
fn is_in_context(derivation: &Derivation) -> bool {
    derivation.sources.iter().any(|s| s.name().is_component_object())
}

/// The position of the feature of `part` that holds the value of an in-context link: the plane of the name `name`, or
/// the feature that edits the sketch with the derivation of that name.
fn holder(part: &Part, name: &Name) -> Option<usize> {
    let has_derivation = |sketch: &Sketch| sketch.derivations().any(|(_, d)| d.name == *name);
    part.position(name).or_else(|| {
        let features = part.features().iter();
        features
            .map(|f| f.edited_sketch())
            .position(|sketch| sketch.is_some_and(has_derivation))
    })
}

/// `sketch` with its derivations `followers` live and brought up to date with `yields`, what each yields now; those the
/// sketch lost an object by are left out, as they were, and told in `found`.
///
/// # Parameters
/// - `feature`: the feature that edits the sketch.
///
/// # Returns
/// The sketch; none if nothing follows. Only those that follow are left in `followers`.
fn brought_along(
    sketch: &Sketch,
    feature: &Name,
    followers: &mut Vec<Follower<'_>>,
    mut yields: Vec<(DerivationId, Derived)>,
    found: &mut Found,
) -> Option<Sketch> {
    while !followers.is_empty() {
        let followed: Vec<Followed> = followers.iter().map(|f| f.followed.clone()).collect();
        let live = sketch.following(&followed);
        let relate = |had: &Name, now: &Name| {
            let (path, other) = (had.component_within(), now.component_within());
            let is_of = |f: &&Follower<'_>| path.as_deref() == Some(f.neighbour.path().names());
            let neighbour = followers.iter().find(is_of).filter(|_| path == other);
            neighbour.map_or(Relation::Disjoint, |f| f.neighbour.relate(had, now))
        };
        let error = match live.with_yields(&yields, &relate) {
            Ok(solved) => {
                // As the references of a feature, a name gives way to the one of today only where that one knows as
                // much.
                let stays = |now: &Name, had: &Name| relate(had, now) != Relation::Same || !had.has_links_of(now);
                return Some(solved.refreshed(&live, stays).unwrap_or(solved));
            }
            Err(error) => error,
        };
        let at_fault = derivations_at_fault(&live, &error);
        let (lost, left): (Vec<_>, Vec<_>) = followers.drain(..).partition(|f| at_fault.contains(&f.id));
        if lost.is_empty() {
            found.lose(feature, AssemblyError::Sketch(Box::new(error)));
            return None;
        }
        for follower in lost {
            let error = AssemblyError::Sketch(Box::new(error.clone()));
            found.lose(&follower.followed.derivation, error);
            yields.retain(|(id, _)| *id != follower.id);
        }
        *followers = left;
    }
    None
}

/// The derivations of `sketch` whose objects `error` names, where it names what a derivation could not bring along.
fn derivations_at_fault(sketch: &Sketch, error: &SketchError) -> Vec<DerivationId> {
    let names = match error {
        SketchError::Lost(names) => &names[..],
        SketchError::WrongEntityKind(name) | SketchError::Degenerate(name) => std::slice::from_ref(name),
        _ => &[],
    };
    let derivations = names.iter().filter_map(|name| match sketch.object(name).ok()? {
        SketchObject::Point(p) => Some(&sketch.point(p).derivations),
        SketchObject::Entity(e) => Some(&sketch.entity(e).derivations),
        SketchObject::Constraint(_) | SketchObject::Derivation(_) | SketchObject::Pattern(_) => None,
    });
    derivations.flatten().copied().collect()
}
