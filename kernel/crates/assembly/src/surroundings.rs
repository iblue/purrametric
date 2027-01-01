//! The components around a part that is edited in context, as a sketch of the part sees them.
//!
//! **Names.** A sketch knows an object of another component by the name [`Name::of_component`] gives it with the path
//! of the component, and everything here takes and gives those names. The part of the component knows the object by its
//! own name; [`Neighbour`] is the one place where one becomes the other.
//!
//! **Places.** What the sketch takes lies where the component lies as the edited part sees it: the frame of the sketch
//! is carried into the coordinates of the other part, and there the object is taken as a sketch of that part would take
//! it. So a sketch takes the same from an edge, a face or a vertex wherever it lies.

use pm_features::{FeaturesReference, Located, Need, ReferenceError, Resolution, State};
use pm_geometry::Frame;
use pm_naming::{Name, Reference, Relation, Token};
use pm_sketch::{
    Derivation, DerivationId, DerivationKind, Derived, DerivedKey, Sketch, SketchSpace, SnapCurve, SourceInUse,
};

use crate::definition::DefinitionId;
use crate::derive::First;
use crate::document::AssemblyDocument;
use crate::error::AssemblyError;
use crate::occurrence::{OccurrencePath, OccurrenceReference};
use crate::pose::Pose;

/// The assembly around the occurrence a part is edited from.
///
/// Invariant: `edited` places the part `definition`, and `into` carries the root into its coordinates; established by
/// [`Surroundings::new`]. The document is the one of that moment: it is a clone, which later changes do not touch.
///
/// # Cost
/// O(1) to clone: the document is shared.
#[derive(Clone, Debug)]
pub struct Surroundings {
    document: AssemblyDocument,
    edited: OccurrencePath,
    definition: DefinitionId,
    into: Pose,
}

/// The link of a derivation to a component around, as a sketch of the edited part has it.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchLink {
    /// The component the derivation takes its objects from.
    pub component: OccurrencePath,
    /// The occurrence the part was edited from when the link was made, where it is another one than now; the
    /// derivation is held in the sketch then, as its geometry lies where the component lies as seen from there.
    pub from: Option<OccurrencePath>,
}

/// A part around the edited one: another component of the assembly, at any depth.
///
/// Invariant: `state` is the final state of the part `path` places; `into` carries the coordinates of the edited part
/// into its own. Established by [`Surroundings::neighbour`].
#[derive(Clone, Debug)]
pub struct Neighbour<'a> {
    path: OccurrencePath,
    state: &'a State,
    into: Pose,
}

impl Surroundings {
    /// What surrounds the part edited from the occurrence `edited` of `document`.
    ///
    /// # Errors
    /// Those of [`AssemblyDocument::part_occurrence`].
    ///
    /// # Cost
    /// The members of each assembly on the path.
    pub fn new(document: &AssemblyDocument, edited: &OccurrencePath) -> Result<Surroundings, AssemblyError> {
        let (definition, pose) = document.part_occurrence(edited)?;
        Ok(Surroundings {
            document: document.clone(),
            edited: edited.clone(),
            definition,
            into: pose.inverse(),
        })
    }

    /// The occurrence the part is edited from.
    pub fn edited(&self) -> &OccurrencePath {
        &self.edited
    }

    /// `sketch`, a sketch of the edited part, as it is edited here: what it took from the components around while the
    /// part was edited from this occurrence follows its sources again ([`AssemblyDocument::followed`]).
    ///
    /// # Cost
    /// That of [`AssemblyDocument::followed`] and [`Sketch::following`].
    pub fn sketch_in_context(&self, sketch: &Sketch) -> Sketch {
        sketch.following(&self.document.followed(self.definition, sketch, &self.edited))
    }

    /// The link of `derivation`, one of a sketch as it is edited here ([`Surroundings::sketch_in_context`]), to a
    /// component around; none for one that takes nothing from there or whose link is broken.
    ///
    /// # Cost
    /// O(links) for a held derivation.
    pub fn link_of(&self, derivation: &Derivation) -> Option<SketchLink> {
        if let Some(source) = derivation.sources.first() {
            let (path, _) = source.name().component_object()?;
            return Some(SketchLink {
                component: OccurrencePath::new(path),
                from: None,
            });
        }
        let mut links = self.document.links_held_by(self.definition, &derivation.name);
        // One made from here is live, or it was broken since.
        let link = links.find(|link| link.edited_from != self.edited)?;
        Some(SketchLink {
            component: link.source.path.clone(),
            from: Some(link.edited_from.clone()),
        })
    }

    /// The part at the end of `path`.
    ///
    /// # Errors
    /// [`AssemblyError::InContextItself`] for the edited occurrence itself; [`AssemblyError::ComponentLost`] and
    /// [`AssemblyError::Suppressed`] from the walk along the path; [`AssemblyError::NotAPart`] for an assembly, which
    /// has no objects of its own.
    ///
    /// # Cost
    /// The members of each assembly on the path.
    pub fn neighbour(&self, path: &OccurrencePath) -> Result<Neighbour<'_>, AssemblyError> {
        if path.starts_with(&self.edited) {
            return Err(AssemblyError::InContextItself);
        }
        let (definition, pose) = self.document.walk(self.document.root(), path, First::Member)?;
        let state = self
            .document
            .state(definition)
            .ok_or_else(|| AssemblyError::NotAPart { path: path.clone() })?;
        Ok(Neighbour {
            path: path.clone(),
            state,
            into: pose.then(&self.into).inverse(),
        })
    }

    /// The part the objects named `sources` are of, all of them.
    ///
    /// # Errors
    /// [`AssemblyError::InContextMixed`] if one of them is of another component than the first, or of the edited part
    /// itself; those of [`Surroundings::neighbour`].
    ///
    /// # Preconditions
    /// `sources` is not empty.
    ///
    /// # Cost
    /// That of [`Surroundings::neighbour`] and O(sources).
    pub fn neighbour_of<'n>(
        &self,
        sources: impl IntoIterator<Item = &'n Name>,
    ) -> Result<Neighbour<'_>, AssemblyError> {
        let mut paths = sources
            .into_iter()
            .map(|source| source.component_object().map(|(path, _)| path));
        let first = paths.next().expect("something is taken from at least one object");
        match first {
            Some(path) if paths.all(|other| other.as_ref() == Some(&path)) => {
                self.neighbour(&OccurrencePath::new(path))
            }
            _ => Err(AssemblyError::InContextMixed),
        }
    }
}

impl<'a> Neighbour<'a> {
    /// Where the part lies: the path of its component from the root.
    pub fn path(&self) -> &OccurrencePath {
        &self.path
    }

    /// The final state of the part, in its own coordinates and under its own names.
    pub fn state(&self) -> &'a State {
        self.state
    }

    /// The name by which the edited part knows the object this part names `own`.
    pub fn known(&self, own: &Name) -> Name {
        own.of_component(self.path.names())
    }

    /// The name this part has for the object the edited part knows by `known`; none for an object of another part.
    pub fn own(&self, known: &Name) -> Option<Name> {
        let (path, own) = known.component_object()?;
        (path == self.path.names()).then_some(own)
    }

    /// The names of the faces, the edges and the vertices of this part, each with the name by which the edited part
    /// knows it.
    ///
    /// # Cost
    /// O(objects), a node per component of the path for each.
    pub fn objects(&self) -> Vec<(Name, Name)> {
        let world = self.state.world();
        let faces = world.faces().iter().map(|(id, _)| Located::Face(id));
        let edges = world.edges().iter().map(|(id, _)| Located::Edge(id));
        let vertices = world.vertices().iter().map(|(id, _)| Located::Vertex(id));
        let own = faces
            .chain(edges)
            .chain(vertices)
            .map(|object| self.state.name_of(object));
        own.map(|own| (own.clone(), self.known(&own))).collect()
    }

    /// The object of this part the edited part knows by `known`; none for a name of no object of it.
    ///
    /// # Cost
    /// A lookup.
    pub fn locate(&self, known: &Name) -> Option<Located> {
        self.state.locate(&self.own(known)?)
    }

    /// A reference to the object the edited part knows by `known`, under its current name.
    ///
    /// # Errors
    /// [`AssemblyError::Reference`] with the error of [`FeaturesReference::new`] in this part, [`ReferenceError::Lost`]
    /// for an object of another part.
    ///
    /// # Cost
    /// A lookup.
    pub fn reference(&self, known: &Name) -> Result<Reference, AssemblyError> {
        let own = self.own(known).unwrap_or_else(|| known.clone());
        let reference = <Reference as FeaturesReference>::new(self.state, own).map_err(|e| self.unresolved(e))?;
        Ok(Reference::restore(reference.kind(), self.known(reference.name())))
    }

    /// The reference `known` after its object was found again, where the object has another name now that may take the
    /// place of the old one ([`FeaturesReference::refreshed`]); none where the reference stays.
    ///
    /// # Cost
    /// A resolution.
    pub fn refreshed(&self, known: &Reference) -> Option<Reference> {
        let own = self.own_reference(known);
        let resolution = own.resolve(self.state, Need::Many).ok()?;
        let now = own.refreshed(self.state, &resolution)?;
        Some(Reference::restore(now.kind(), self.known(now.name())))
    }

    /// How far the objects `sources` lie beside the plane of `sketch`, a sketch of the edited part
    /// ([`State::beside_plane`]).
    ///
    /// # Parameters
    /// - `sources`: the objects, all of this part, by the names the sketch knows.
    /// - `sketch`: the sketch as it lies in the edited part.
    ///
    /// # Errors
    /// [`AssemblyError::Reference`] if a source does not resolve; [`AssemblyError::InContextTaken`] with the error of
    /// [`State::beside_plane`].
    ///
    /// # Cost
    /// A resolution per source and that of [`State::beside_plane`].
    pub fn beside_plane(&self, sources: &[Reference], sketch: &Sketch) -> Result<Option<[f64; 2]>, AssemblyError> {
        let mut hits = Vec::new();
        for source in sources {
            hits.extend(self.resolve(source)?.hits);
        }
        self.state
            .beside_plane(&hits, &self.frame(sketch.frame()))
            .map_err(|error| AssemblyError::InContextTaken {
                path: self.path.clone(),
                error: Box::new(error),
            })
    }

    /// What a derivation of kind `kind` from `sources` yields now for `sketch`, a sketch of the edited part, under the
    /// names the sketch knows: as a derivation from objects of the edited part ([`State::derived_for`]).
    ///
    /// # Parameters
    /// - `sources`: the objects, all of this part, by the names the sketch knows.
    /// - `sketch`: the sketch as it lies in the edited part.
    /// - `derivation`: the derivation; none for one the sketch has not yet.
    ///
    /// # Preconditions
    /// The derivation exists in the sketch. The sketch does not lie on Faces: nothing of another component lies on
    /// them.
    ///
    /// # Errors
    /// [`AssemblyError::Reference`] if a source does not resolve, with [`ReferenceError::WrongKind`] for a kind the
    /// derivation does not take; [`AssemblyError::InContextTaken`] with the error of [`State::derived_using`].
    ///
    /// # Cost
    /// A resolution per source and that of [`State::derived_using`].
    pub fn derived(
        &self,
        kind: DerivationKind,
        sources: &[Reference],
        sketch: &Sketch,
        derivation: Option<DerivationId>,
    ) -> Result<Derived, AssemblyError> {
        let mut hits = Vec::new();
        for source in sources {
            if !kind.accepts(source.kind()) {
                return Err(self.unresolved(ReferenceError::WrongKind));
            }
            let found = self.resolve(source)?.hits;
            hits.extend(self.state.taken_of(found, None));
        }
        let mut in_use: Vec<SourceInUse> = derivation
            .map_or(Vec::new(), |id| sketch.sources_in_use(id))
            .into_iter()
            .filter_map(|used| {
                Some(SourceInUse {
                    name: self.own(&used.name)?,
                    ..used
                })
            })
            .collect();
        in_use.sort();
        let frame = self.frame(sketch.frame());
        let derived = self
            .state
            .derived_using(kind, &hits, &frame, sketch.space(), &in_use)
            .map_err(|error| AssemblyError::InContextTaken {
                path: self.path.clone(),
                error: Box::new(error),
            })?;
        Ok(derived.with_sources_named(&|own| self.known(own)))
    }

    /// The curves of this part a pointer in a sketch of the edited part snaps to, a sketch in `frame` of that part and
    /// of the kind `space`, as [`State::snap_curves`] gives those of the edited part: its edges, as an assembly shows
    /// no sketches of its parts.
    ///
    /// # Cost
    /// That of [`State::snap_curves`] without sketches.
    pub fn snap_curves(&self, frame: &Frame, space: SketchSpace) -> Vec<SnapCurve> {
        let hidden: Vec<&Name> = self.state.sketches().map(|entry| &entry.name).collect();
        let curves = self.state.snap_curves(&self.frame(frame), space, &hidden);
        let known = |curve: SnapCurve| {
            let name = self.known(&curve.name);
            curve.named(&name)
        };
        curves.into_iter().map(known).collect()
    }

    /// The point of the curve the edited part knows by `known` in the role `role` among what `derived` yields from it
    /// ([`State::point_in_role`]); none for a curve without one and for an object of another part.
    ///
    /// # Preconditions
    /// The object has a curve; `role` is [`Token::Center`] or [`Token::Mid`].
    pub fn point_in_role(&self, known: &Name, role: Token, derived: &Derived) -> Option<usize> {
        let object = self.locate(known)?;
        let own = derived
            .clone()
            .with_sources_named(&|name| self.own(name).unwrap_or_else(|| name.clone()));
        self.state.point_in_role(object, role, None, &own)
    }

    /// The key of that point where it is no point the curve is built on ([`State::point_key_in_role`]); none for an
    /// object of another part.
    ///
    /// # Preconditions
    /// Those of [`Neighbour::point_in_role`].
    pub fn point_key_in_role(&self, known: &Name, role: Token) -> Option<DerivedKey> {
        let key = self.state.point_key_in_role(self.locate(known)?, role, None);
        let sources = key.sources.iter().map(|own| self.known(own)).collect();
        Some(DerivedKey::new(key.role, sources))
    }

    /// How the object of this part that `now` names today relates to the one a sketch knows by `had`
    /// ([`Name::relate`]); both may be names of what the sketch took from the objects.
    ///
    /// # Cost
    /// That of [`Name::relate`].
    pub fn relate(&self, had: &Name, now: &Name) -> Relation {
        let own = |name: &Name| name.seen_from_component(self.path.names());
        own(had).relate(&own(now), self.state).relation
    }

    /// Resolves the reference `known` in this part.
    fn resolve(&self, known: &Reference) -> Result<Resolution, AssemblyError> {
        self.own_reference(known)
            .resolve(self.state, Need::Many)
            .map_err(|e| self.unresolved(e))
    }

    /// The reference of this part the edited part has as `known`; one to an object of another part finds nothing here.
    fn own_reference(&self, known: &Reference) -> Reference {
        let own = self.own(known.name()).unwrap_or_else(|| known.name().clone());
        Reference::restore(known.kind(), own)
    }

    /// The frame of the edited part in the coordinates of this one.
    fn frame(&self, frame: &Frame) -> Frame {
        frame.transformed(self.into.motion())
    }

    fn unresolved(&self, error: ReferenceError) -> AssemblyError {
        AssemblyError::Reference {
            path: self.path.clone(),
            error,
        }
    }
}

impl OccurrenceReference {
    /// The reference to an object of another component by the name the edited part knows it by, as a sketch has it.
    /// None for an occurrence as a whole.
    ///
    /// # Examples
    /// ```
    /// use pm_assembly::{OccurrencePath, OccurrenceReference};
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    ///
    /// let edge = Reference::restore(EntityKind::Edge, Name::numbered(None, Token::Import, 4));
    /// let path = OccurrencePath::top(Name::numbered(None, Token::Component, 2));
    /// let source = OccurrenceReference { path, reference: Some(edge.clone()) };
    /// let known = source.known().expect("an object");
    /// assert_eq!(known.name(), &edge.name().of_component(source.path.names()));
    /// assert_eq!(OccurrenceReference::of_known(&known), Some(source));
    /// assert_eq!(OccurrenceReference::of_known(&edge), None);
    /// ```
    pub fn known(&self) -> Option<Reference> {
        let own = self.reference.as_ref()?;
        let name = own.name().of_component(self.path.names());
        Some(Reference::restore(own.kind(), name))
    }

    /// The inverse of [`OccurrenceReference::known`]; none for a reference to an object of the edited part itself.
    pub fn of_known(known: &Reference) -> Option<OccurrenceReference> {
        let (path, own) = known.name().component_object()?;
        Some(OccurrenceReference {
            path: OccurrencePath::new(path),
            reference: Some(Reference::restore(known.kind(), own)),
        })
    }
}
