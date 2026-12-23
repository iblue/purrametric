//! The regeneration of a document: the final state of every part definition, independent of the position of its
//! rollback marker, and of every mirror image of a part, each built once per revision of its content.

use std::sync::{Arc, OnceLock};

use pm_features::{CopyOf, FeatureFailure, Part, State};
use pm_naming::{FIRST_NUMBER, Name, Token};
use pm_numerics::{Box3, Transform};
use pm_topology::ImageError;
use pm_trace::{Module, map_slots};

use crate::definition::{Content, DefinitionId};
use crate::derive::bodies_box;
use crate::document::AssemblyDocument;

/// Why a definition does not build all it should.
#[derive(Clone, Debug)]
pub enum BuildFailure {
    /// A feature of the part failed; the state holds what the features before it and the others built.
    Feature(FeatureFailure),
    /// A body of the original has no mirror image; the state holds the images made before it.
    Image(ImageError),
}

/// What a definition built: its final state, for the revision of the content it was built from.
///
/// Invariant: `state` is the final state of the content at `revision`: a part's state after all its features; a
/// mirror image's the original's bodies reflected in its Right plane and named under [`Token::MirroredDefinition`].
#[derive(Clone, Debug)]
pub struct Built {
    /// The revision of the content: the definition's own, the original's for a mirror image.
    pub revision: u64,
    /// The final state.
    pub state: State,
    /// What failed, none if everything built.
    pub failure: Option<BuildFailure>,
    /// The box of the bodies of `state` in the coordinates of the definition, once it was asked for.
    bounds: OnceLock<Box3>,
}

impl Built {
    /// What the content at `revision` built: `state`, and what failed.
    pub(crate) fn new(revision: u64, state: State, failure: Option<BuildFailure>) -> Built {
        Built {
            revision,
            state,
            failure,
            bounds: OnceLock::new(),
        }
    }

    /// The box of the bodies in the coordinates of the definition; empty without bodies.
    ///
    /// # Cost
    /// The box of every body on the first call, then O(1): the levers of the mates ask for it at every solve.
    pub(crate) fn bounds(&self) -> Box3 {
        *self
            .bounds
            .get_or_init(|| bodies_box(&self.state, &Transform::IDENTITY))
    }
}

/// The copy under which a mirror image names the objects of its original: `Mirrored Definition 1 · Copy(name)`.
pub fn mirrored_copy() -> CopyOf {
    CopyOf {
        owner: Name::numbered(None, Token::MirroredDefinition, FIRST_NUMBER),
        instance: None,
    }
}

impl AssemblyDocument {
    /// Builds what the last edits left unbuilt: every part definition whose content changed, all of them in parallel
    /// on the kernel's pool, then the mirror images of those parts; then places the components of every assembly
    /// whose definitions changed by its mates, an assembly after the assemblies it places. A part whose rollback marker
    /// stands at its end is regenerated in place, so that editing it goes on from its computed states; one with an
    /// earlier marker is regenerated to its end on a copy, the editing state staying as it is.
    ///
    /// # Cost
    /// The regeneration of each changed part from its first uncomputed feature, in parallel; a mirror image the
    /// copy and reflection of every body of its original; the solve of the mates of each changed assembly.
    pub fn regenerate(&mut self) {
        let stale: Vec<(DefinitionId, u64, Part)> = self
            .table
            .iter()
            .filter_map(|e| match &e.definition.content {
                Content::Part(part) if e.built.as_ref().is_none_or(|b| b.revision != e.definition.revision) => {
                    Some((e.id, e.definition.revision, (**part).clone()))
                }
                _ => None,
            })
            .collect();
        let results = map_slots(Module::Features, &stale, |(_, _, part)| final_state(part));
        let table = Arc::make_mut(&mut self.table);
        for ((id, revision, _), (computed, built)) in stale.iter().zip(results) {
            let at = table.binary_search_by_key(id, |e| e.id).expect("taken from the table");
            let entry = &mut table[at];
            if let Some(computed) = computed {
                Arc::make_mut(&mut entry.definition).content = Content::Part(Box::new(computed));
            }
            let (state, failure) = built;
            entry.built = Some(Arc::new(Built::new(
                *revision,
                state,
                failure.map(BuildFailure::Feature),
            )));
        }
        for at in 0..self.table.len() {
            let Content::Mirror { of } = self.table[at].definition.content else {
                continue;
            };
            let Some(original) = self.entry(of) else {
                continue;
            };
            let (Some(source), Content::Part(_)) = (&original.built, &original.definition.content) else {
                continue;
            };
            if self.table[at]
                .built
                .as_ref()
                .is_some_and(|b| b.revision == source.revision)
            {
                continue;
            }
            let built = match source.state.mirror_image(&mirrored_copy()) {
                Ok(state) => Built::new(source.revision, state, source.failure.clone()),
                Err(error) => Built::new(source.revision, State::empty(), Some(BuildFailure::Image(error))),
            };
            Arc::make_mut(&mut self.table)[at].built = Some(Arc::new(built));
        }
        self.place_by_mates();
    }

    /// What the definition `id` built: for a part or the mirror image of a part, after a regeneration; none for an
    /// assembly, the mirror image of one, and before the first regeneration. Shared by the clones of the document
    /// that did not build it again, so that whoever keeps it can tell by identity ([`Arc::ptr_eq`]) whether it changed.
    pub fn built(&self, id: DefinitionId) -> Option<&Arc<Built>> {
        self.entry(id).and_then(|e| e.built.as_ref())
    }

    /// The final state of the definition `id`, as [`AssemblyDocument::built`].
    pub fn state(&self, id: DefinitionId) -> Option<&State> {
        self.built(id).map(|b| &b.state)
    }

    /// The revision of what `id` shows: its own, or the original's for a mirror image, whose content follows it.
    ///
    /// # Preconditions
    /// `id` is a definition of the document.
    pub fn shown_revision(&self, id: DefinitionId) -> u64 {
        let definition = self.definition(id);
        match definition.content {
            Content::Mirror { of } => self.definition(of).revision,
            Content::Part(_) | Content::Assembly(_) => definition.revision,
        }
    }
}

/// The final state of `part` and its first failure, and the part itself computed where its marker stands at its end.
fn final_state(part: &Part) -> (Option<Part>, (State, Option<FeatureFailure>)) {
    let mut computed = part.clone();
    let end = computed.features().len();
    let at_end = computed.rollback() == end;
    if !at_end {
        computed.set_rollback(end);
    }
    let failure = computed.update().err();
    let state = computed.current().clone();
    (at_end.then_some(computed), (state, failure))
}
