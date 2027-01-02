//! The context of one feature while it regenerates: its input, the state it builds, what its references
//! became, and the end of every feature (naming and the check of the result).

use std::cell::Cell;
use std::ops::Range;
use std::sync::Arc;

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_cache::Scope;
use pm_errors::{Bug, BugKind};
use pm_face_algorithms::SelfContact;
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_operations::prelude::*;
use pm_operations::{BoolOp, BooleanResult};
use pm_topology::{BodyId, EdgeId, FaceId, World};
use pm_trace::Module;

use crate::copies::Creator;
use crate::error::{
    CheckError, CheckFailure, FeatureError, FeatureWarning, OperationError, OperationFailure, OperationKind,
};
use crate::feature::Feature;
use crate::import::ImportFailure;
use crate::namer::Namer;
use crate::reference::{FeaturesReference, Located, Need, ReferenceError, Resolution};
use crate::state::State;

/// What a feature works with while it regenerates: the input, the state it builds, the references of the feature and
/// a cell in which it notes the operation that is running, so that the boundary can name it if a bug aborts the
/// feature.
///
/// Invariants: `state` starts as a clone of `input` (O(1)), so the input is never written; `refreshed` has one slot
/// per reference of the feature; the world of `state` has the scope of the feature while it runs, which the context
/// that began it ends ([`Regeneration::into_parts`]), and the contexts of a copy share it; `inputs` is empty or holds
/// the input of every feature of `earlier`, in their order. Established by the part, which creates the context for
/// every feature and hands it the inputs of the features before it when it regenerates the feature.
pub struct Regeneration<'a> {
    feature: Name,
    creator: Creator,
    earlier: &'a [Feature],
    /// The state every feature of `earlier` was regenerated on, in their order; empty where the context only asks the
    /// feature where something lies (e.g. [`Feature::parameter_locations`]).
    inputs: &'a [State],
    input: &'a State,
    state: State,
    references: Vec<&'a Reference>,
    refreshed: Vec<Option<Reference>>,
    operation: &'a Cell<Option<OperationKind>>,
    /// True for the context that began the scope of the feature in the world of its state.
    owns_scope: bool,
    /// The bodies the feature read from a file, in the order of the file ([`Regeneration::read_from_file`]).
    read: Vec<BodyId>,
    /// The tools the feature handed to its operation, kept in the state instead of applied, where the context only
    /// builds them ([`Regeneration::keeping_tools`]); none where the feature regenerates.
    kept: Option<Vec<BodyId>>,
    /// Whether the naming at the end of the feature had to tell objects of one name apart
    /// ([`Regeneration::told_apart`]).
    told_apart: bool,
}

/// What a feature leaves when it is done ([`Regeneration::into_parts`]).
pub(crate) struct Regenerated {
    /// The state after the feature.
    pub(crate) state: State,
    /// Per reference of the feature the one that replaces it after this regeneration
    /// ([`FeaturesReference::refreshed`]), none where it stays.
    pub(crate) refreshed: Vec<Option<Reference>>,
    /// The scope of the feature, for the feature run after it ([`Regeneration::following`]); none for a context that
    /// works in the scope of another one.
    pub(crate) kept: Option<Arc<Scope>>,
}

impl<'a> Regeneration<'a> {
    /// The context of `feature` on `input`; `earlier` are the features before it in the part, which a pattern or a
    /// mirror of features regenerates again, and `inputs` the states they were regenerated on, in their order, from
    /// which a Geometry pattern takes the tools of its seed features ([`Regeneration::of_earlier`]); empty where the
    /// context only asks the feature where something lies.
    ///
    /// # Preconditions
    /// `inputs` is empty or as long as `earlier`.
    pub(crate) fn new(
        feature: &'a Feature,
        input: &'a State,
        earlier: &'a [Feature],
        inputs: &'a [State],
        operation: &'a Cell<Option<OperationKind>>,
    ) -> Regeneration<'a> {
        assert!(
            inputs.is_empty() || inputs.len() == earlier.len(),
            "a context has the input of every feature before it or none, got {} inputs of {} features",
            inputs.len(),
            earlier.len()
        );
        let creator = Creator::of(feature.name().clone());
        let mut ctx = Regeneration::with_creator(feature, input, earlier, inputs, operation, creator);
        // What the operations of the feature keep while they run, as the answers of the intersections that the
        // second boolean asks again; dropped with the feature.
        ctx.state.world_mut().begin_scope(None);
        ctx.owns_scope = true;
        ctx
    }

    /// This context with a scope that starts with what the feature before it kept in the scope `before`
    /// ([`pm_cache::Scope::after`]): the features of a part work on the bodies the ones before them left, and ask much
    /// of the same.
    ///
    /// # Preconditions
    /// The context began its scope and has not used it yet.
    pub(crate) fn following(mut self, before: Option<&Scope>) -> Regeneration<'a> {
        assert!(
            self.owns_scope,
            "only the context of a feature of its own begins a scope"
        );
        self.state.world_mut().begin_scope(before);
        self
    }

    /// The context of `feature`, a seed feature of the feature of this context (a pattern or a mirror), on `input`,
    /// regenerating as a copy: it names what it creates with `creator` (e.g. [`Creator::copying`]); its operations are
    /// noted where this context notes them.
    pub(crate) fn copying<'b>(&'b self, feature: &'b Feature, input: &'b State, creator: Creator) -> Regeneration<'b> {
        Regeneration::with_creator(feature, input, self.earlier, self.inputs, self.operation, creator)
    }

    /// The context of the feature at `index` of the features before this one, on its own input after the features
    /// before it, as the part regenerated it: for what a Geometry pattern takes from its seed features. With `tools`
    /// the feature keeps the tools it hands to its operation in its state instead of applying them
    /// ([`Regeneration::keep`], [`Regeneration::into_tools`]).
    ///
    /// # Preconditions
    /// The context regenerates its feature (the part handed it the inputs of the features before it), and `index` is
    /// below the number of those features.
    pub(crate) fn of_earlier(&self, index: usize, tools: bool) -> Regeneration<'a> {
        assert!(
            index < self.inputs.len(),
            "the context of an earlier feature needs its input: index {index}, {} inputs",
            self.inputs.len()
        );
        let ctx = Regeneration::new(
            &self.earlier[index],
            &self.inputs[index],
            &self.earlier[..index],
            &self.inputs[..index],
            self.operation,
        );
        if tools { ctx.keeping_tools() } else { ctx }
    }

    /// This context, which only builds the tools of its feature: the feature keeps the tools it hands to its operation
    /// in its state instead of applying them ([`Regeneration::keep`], [`Regeneration::into_tools`]).
    ///
    /// # Preconditions
    /// The feature builds tools ([`Feature::tool_operation`]) and has not regenerated yet.
    pub(crate) fn keeping_tools(mut self) -> Regeneration<'a> {
        self.kept = Some(Vec::new());
        self
    }

    /// The context of `feature` on `input`, naming with `creator`.
    fn with_creator(
        feature: &'a Feature,
        input: &'a State,
        earlier: &'a [Feature],
        inputs: &'a [State],
        operation: &'a Cell<Option<OperationKind>>,
        creator: Creator,
    ) -> Regeneration<'a> {
        let references = feature.references();
        let mut state = input.clone();
        state.start_feature(feature.name());
        Regeneration {
            feature: feature.name().clone(),
            creator,
            earlier,
            inputs,
            input,
            state,
            refreshed: vec![None; references.len()],
            references,
            operation,
            owns_scope: false,
            read: Vec::new(),
            kept: None,
            told_apart: false,
        }
    }

    /// The features before this one in the part, in their order.
    pub(crate) fn earlier(&self) -> &'a [Feature] {
        self.earlier
    }

    /// Keeps `tools`, the tool bodies the feature hands to its operation, where the context only builds them
    /// ([`Regeneration::keeping_tools`]): they stay bodies of the state, untouched, and the operation is not
    /// applied. Returns whether it kept them; false where the feature regenerates, whose operation applies them.
    ///
    /// # Cost
    /// A body ID per tool.
    pub(crate) fn keep(&mut self, tools: &[BodyId]) -> bool {
        match &mut self.kept {
            Some(kept) => {
                kept.extend_from_slice(tools);
                true
            }
            None => false,
        }
    }

    /// The state and the tools the feature handed to its operation ([`Regeneration::keep`]), in the order it handed
    /// them over, when the feature is done; the scope of the feature ends with it, if this context began it.
    ///
    /// # Preconditions
    /// The context only builds the tools of its feature ([`Regeneration::keeping_tools`]).
    pub(crate) fn into_tools(mut self) -> (State, Vec<BodyId>) {
        let kept = self
            .kept
            .take()
            .expect("a context keeps tools only where it was made to build them");
        (self.into_parts().state, kept)
    }

    /// Notes that the naming had to tell objects of one name apart.
    pub(crate) fn note_told_apart(&mut self) {
        self.told_apart = true;
    }

    /// Whether the naming at the end of the feature had to tell objects of one name apart, the pieces of an object the
    /// feature divided or several objects that arose with one name: their names say which feature or copy divided them
    /// and what lay around them then, so they depend on the steps in which the feature was made.
    pub(crate) fn told_apart(&self) -> bool {
        self.told_apart
    }

    /// Records what the feature has to say about its result.
    pub(crate) fn warn(&mut self, warning: FeatureWarning) {
        self.state.warn(warning);
    }

    /// The name of the feature that regenerates, e.g. Extrude 1.
    pub fn feature(&self) -> &Name {
        &self.feature
    }

    /// The state before the feature; it is never changed.
    pub fn input(&self) -> &'a State {
        self.input
    }

    /// The state the feature builds.
    pub fn state(&self) -> &State {
        &self.state
    }

    /// The state the feature builds, to write into.
    pub(crate) fn state_mut(&mut self) -> &mut State {
        &mut self.state
    }

    /// Resolves reference number `index` of the feature against the input and notes the result for refreshing.
    ///
    /// # Preconditions
    /// `index` is below the number of references of the feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with [`ReferenceError::WrongKind`] if the reference has another kind, otherwise
    /// with the error of [`Reference::resolve`].
    pub fn resolve(&mut self, index: usize, kind: EntityKind, need: Need) -> Result<Resolution, FeatureError> {
        self.resolve_among(index, &[kind], need)
    }

    /// Resolves reference number `index` as [`Regeneration::resolve`] does, for a place that takes objects of any of
    /// the kinds `kinds`, e.g. the plane of a sketch, which is a face or a construction plane. Fills a gap: the
    /// documentation checks exactly one kind.
    ///
    /// # Preconditions
    /// `index` is below the number of references of the feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with [`ReferenceError::WrongKind`] if the reference has none of the kinds,
    /// otherwise with the error of [`Reference::resolve`].
    pub fn resolve_among(
        &mut self,
        index: usize,
        kinds: &[EntityKind],
        need: Need,
    ) -> Result<Resolution, FeatureError> {
        let input = self.input;
        self.resolve_in(index, kinds, input, need)
    }

    /// Resolves reference number `index` as [`Regeneration::resolve_among`] does, against `state` instead of the input:
    /// for a reference to what the feature itself makes on its way, e.g. a piece of a sheet it divides, of which the
    /// result keeps only some.
    ///
    /// # Preconditions
    /// `index` is below the number of references of the feature.
    ///
    /// # Errors
    /// Those of [`Regeneration::resolve_among`].
    pub(crate) fn resolve_in(
        &mut self,
        index: usize,
        kinds: &[EntityKind],
        state: &State,
        need: Need,
    ) -> Result<Resolution, FeatureError> {
        let reference = self.references[index];
        let resolution = resolve_parameter(reference, index, kinds, state, need)?;
        self.refreshed[index] = reference.refreshed(state, &resolution);
        Ok(resolution)
    }

    /// The name of an object this feature creates in the role `role` from `sources` ([`Creator::created`]).
    pub fn created(&self, role: Token, sources: Vec<Name>) -> Name {
        self.creator.created(role, sources)
    }

    /// How this feature names what it creates; cloned where a name is given inside an operation that borrows the
    /// context.
    pub fn creator(&self) -> &Creator {
        &self.creator
    }

    /// Runs an operation on the world of the state and notes it as the running operation meanwhile, so that a bug
    /// in it is reported with the operation.
    pub(crate) fn operation<T>(&mut self, kind: OperationKind, call: impl FnOnce(&mut World) -> T) -> T {
        self.operation.set(Some(kind));
        let result = call(self.state.world_mut());
        self.operation.set(None);
        result
    }

    /// The bodies the references at `indices` resolve to, each with [`Need::Many`], double hits removed, ordered by
    /// their names (not by the order of the references: the first is e.g. the target of a union and keeps its name,
    /// which must not depend on the order the user clicked).
    ///
    /// # Preconditions
    /// The references at `indices` are references to bodies.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve.
    pub(crate) fn resolve_bodies(&mut self, indices: Range<usize>) -> Result<Vec<(Name, BodyId)>, FeatureError> {
        let mut bodies: Vec<(Name, BodyId)> = Vec::new();
        for index in indices {
            for hit in self.resolve(index, EntityKind::Body, Need::Many)?.hits {
                let Located::Body(body) = hit else {
                    panic!("a reference to a body resolves to bodies");
                };
                if !bodies.iter().any(|&(_, b)| b == body) {
                    bodies.push((self.input().name_of(hit), body));
                }
            }
        }
        bodies.sort();
        Ok(bodies)
    }

    /// The faces the references at `indices` resolve to, each with [`Need::Many`], double hits removed, in the order
    /// of the references and of their hits: the faces a feature chose.
    ///
    /// # Preconditions
    /// The references at `indices` are references to faces.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve.
    pub(crate) fn resolve_faces(&mut self, indices: Range<usize>) -> Result<Vec<FaceId>, FeatureError> {
        let mut faces: Vec<FaceId> = Vec::new();
        let mut seen = std::collections::BTreeSet::new();
        for index in indices {
            for hit in self.resolve(index, EntityKind::Face, Need::Many)?.hits {
                let Located::Face(face) = hit else {
                    panic!("a reference to a face resolves to faces");
                };
                if seen.insert(face) {
                    faces.push(face);
                }
            }
        }
        Ok(faces)
    }

    /// The edges the references at `indices` resolve to, each with [`Need::Many`], in the order of the references and
    /// of their hits, double hits removed: the edges a feature chose.
    ///
    /// # Preconditions
    /// The references at `indices` are references to edges.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] for a reference that does not resolve.
    pub(crate) fn resolve_edges(&mut self, indices: Range<usize>) -> Result<Vec<EdgeId>, FeatureError> {
        let mut edges: Vec<EdgeId> = Vec::new();
        for index in indices {
            for hit in self.resolve(index, EntityKind::Edge, Need::Many)?.hits {
                let Located::Edge(edge) = hit else {
                    panic!("a reference to an edge resolves to edges");
                };
                if !edges.contains(&edge) {
                    edges.push(edge);
                }
            }
        }
        Ok(edges)
    }

    /// A boolean on the world of the state, followed by merging the faces it left side by side on one surface
    /// across [`BooleanResult::edges`] ([`OperationsWorld::merge_faces_along`]), of which the result keeps those that the
    /// merging left; its error translated into the error of the
    /// feature: the IDs it names become names where the objects have one (objects new in this feature, such as the
    /// edges of a tool, have none yet), and the place it names becomes the position.
    ///
    /// # Errors
    /// [`FeatureError::Operation`] with the error of the boolean.
    pub(crate) fn boolean(
        &mut self,
        target: BodyId,
        tools: &[BodyId],
        op: BoolOp,
    ) -> Result<BooleanResult, FeatureError> {
        let mut result = self.operation(OperationKind::Boolean, |world| world.boolean(target, tools, op));
        if let Ok(done) = &mut result {
            self.operation(OperationKind::MergeFaces, |world| world.merge_faces_along(&done.edges));
            let world = self.state().world();
            done.edges.retain(|&edge| world.edges().try_get(edge).is_some());
        }
        result.map_err(|error| {
            let (objects, position) = error.objects(self.state().world());
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::Boolean,
                error: OperationError::Boolean(Box::new(error)),
                objects,
                position,
            })
        })
    }

    /// Merges the faces of `body`, a new body of a sweep (extrude, revolve or sweep along a path), that lie side by
    /// side on one surface across one of its edges ([`OperationsWorld::merge_faces_along`] along all its edges): the
    /// side faces of two segments of the profile on one line or one circle, e.g. two lines of a sketch drawn in a
    /// row, or two arcs of one circle, of which the sweep makes a face each. The merged face joins the names of both.
    ///
    /// # Cost
    /// One pair of faces per edge of the body and a closed form per pair: the body is new, so this is proportional
    /// to the size of the profile times that of the path.
    pub(crate) fn merge_swept(&mut self, body: BodyId) {
        self.operation(OperationKind::MergeFaces, |world| {
            let edges: Vec<EdgeId> = world.body(body).edges().map(|e| e.id()).collect();
            world.merge_faces_along(&edges);
        });
    }

    /// Merges the new faces of a blend with their neighbours on one surface ([`OperationsWorld::merge_blended`]).
    ///
    /// # Cost
    /// That of the merge.
    pub(crate) fn merge_blended(&mut self, faces: &[FaceId]) {
        self.operation(OperationKind::MergeFaces, |world| world.merge_blended(faces));
    }

    /// Notes that the feature read `bodies` from a file, in the order of the file. The kernel does not build them, so a
    /// finding of the check at the end of the feature on one of them is a defect of the file
    /// ([`ImportFailure::Invalid`]), not a bug of an operation.
    pub(crate) fn read_from_file(&mut self, bodies: Vec<BodyId>) {
        self.read = bodies;
    }

    /// The end of every feature: the naming (see [`Namer::finish`]), then the full check of every body that differs
    /// from the input in any of its objects ([`World::changed_bodies`]), repeated for the objects whose check reads
    /// what the feature changed ([`AnalysisWorld::deep_check_since`] after the input, which passed it). The part
    /// calls it after every feature; a feature does not call it itself.
    ///
    /// # Errors
    /// [`FeatureError::Import`] with [`ImportFailure::Invalid`] for the first body read from a file with any finding,
    /// whose maker is the file; [`FeatureError::Check`] for the first other body with edges below the minimum size,
    /// with loops that coincide or cross, or that meets itself where it is not joined. Every other finding of the check
    /// on a body the kernel built is a bug of the operation that left it ([`BugKind::Check`]).
    pub(crate) fn finish(&mut self) -> Result<(), FeatureError> {
        Namer::finish(self);
        let touched = self.state.world().changed_bodies(self.input.world());
        for body in touched {
            pm_trace::Trace::span(pm_trace::Span::FeatureCheck, Module::Features, || self.check(body))?;
        }
        Ok(())
    }

    /// What the feature leaves when it is done; its scope ends with it, if this context began it.
    pub(crate) fn into_parts(mut self) -> Regenerated {
        let kept = if self.owns_scope {
            self.state.world_mut().end_scope()
        } else {
            None
        };
        Regenerated {
            state: self.state,
            refreshed: self.refreshed,
            kept,
        }
    }

    /// The full check of one body of the result after the input ([`AnalysisWorld::deep_check_since`]).
    ///
    /// # Cost
    /// O(objects of the world) for the topology, the genus of the shells of the body, plus a few evaluations per edge
    /// whose check reads an object the feature changed.
    fn check(&self, body: BodyId) -> Result<(), FeatureError> {
        let world = self.state.world();
        let findings = world.deep_check_since(self.input.world(), Some(body));
        #[cfg(any(test, feature = "verify-special-cases"))]
        self.verify_check(body, &findings);
        if let Some(index) = self.read.iter().position(|&read| read == body)
            && !findings.is_empty()
        {
            return Err(FeatureError::Import(ImportFailure::Invalid { body: index, findings }));
        }
        let mut violations = Vec::new();
        let mut bugs = Vec::new();
        for error in findings {
            match error {
                DeepCheckError::EdgeTooShort { edge, length } => violations.push(CheckError::EdgeTooShort {
                    edge: self.state.name_of(Located::Edge(edge)),
                    length,
                }),
                DeepCheckError::LoopsCoincide { face, edges } => violations.push(CheckError::LoopsCoincide {
                    face: self.state.name_of(Located::Face(face)),
                    edges: edges.map(|e| self.state.name_of(Located::Edge(e))),
                }),
                DeepCheckError::LoopsCross { face, edges } => violations.push(CheckError::LoopsCross {
                    face: self.state.name_of(Located::Face(face)),
                    edges: edges.map(|e| self.state.name_of(Located::Edge(e))),
                }),
                DeepCheckError::EdgeCrossesItself { edge, .. } => violations.push(CheckError::RunsThroughItself {
                    object: self.state.name_of(Located::Edge(edge)),
                }),
                DeepCheckError::MeetsItself(contact) => violations.push(self.met(contact)),
                other => bugs.push(other),
            }
        }
        let name = world.body(body).name().clone();
        if !bugs.is_empty() {
            Bug::raise(
                BugKind::Check,
                Module::Analysis,
                vec![name],
                format!("the full check of the result found {bugs:?}"),
            );
        }
        if violations.is_empty() {
            Ok(())
        } else {
            Err(FeatureError::Check(CheckFailure {
                body: name,
                errors: violations,
            }))
        }
    }

    /// The violation of a place where the result meets itself, with the names of the two objects, or of the one that
    /// meets itself.
    fn met(&self, contact: SelfContact) -> CheckError {
        let (objects, decided) = match contact {
            SelfContact::Vertices([v, w]) => ([Located::Vertex(v), Located::Vertex(w)], true),
            SelfContact::VertexOnEdge(v, e) => ([Located::Vertex(v), Located::Edge(e)], true),
            SelfContact::VertexInFace(v, f) => ([Located::Vertex(v), Located::Face(f)], true),
            SelfContact::Edges(edges, _) => (edges.map(Located::Edge), true),
            SelfContact::EdgeInFace(e, f, _) => ([Located::Edge(e), Located::Face(f)], true),
            SelfContact::Faces(faces) => (faces.map(Located::Face), true),
            SelfContact::EdgesUndecided(edges, _) => (edges.map(Located::Edge), false),
            SelfContact::EdgeInFaceUndecided(e, f, _) => ([Located::Edge(e), Located::Face(f)], false),
            SelfContact::FacesUndecided(faces, _) => (faces.map(Located::Face), false),
            SelfContact::EdgeWithItself(e, _) => return self.met_alone(Located::Edge(e), true),
            SelfContact::FaceWithItself(f) => return self.met_alone(Located::Face(f), true),
            SelfContact::EdgeWithItselfUndecided(e, _) => return self.met_alone(Located::Edge(e), false),
            SelfContact::FaceWithItselfUndecided(f, _) => return self.met_alone(Located::Face(f), false),
        };
        let objects = objects.map(|object| self.state.name_of(object));
        if decided {
            CheckError::MeetsItself { objects }
        } else {
            CheckError::MeetingUndecided { objects }
        }
    }

    /// The violation of one object that meets itself, or of which that is not `decided`, with its name.
    fn met_alone(&self, object: Located, decided: bool) -> CheckError {
        let object = self.state.name_of(object);
        if decided {
            CheckError::RunsThroughItself { object }
        } else {
            CheckError::SelfMeetingUndecided { object }
        }
    }

    /// The special case of the check at the end of the feature against its general case: the full check of `body`
    /// over all its objects ([`AnalysisWorld::deep_check`]) must find exactly `findings`, those of the check repeated
    /// after the input. Unrecorded ([`pm_trace::Trace::unrecorded`]): the full check is no work of the feature, whose
    /// record and counters stay those of the special case.
    ///
    /// Raises [`BugKind::Inconsistent`], with the body, where the findings differ: the input held a violation that the
    /// check at the end of an earlier feature did not report, or the check after the input missed an object whose
    /// check reads what the feature changed.
    ///
    /// # Cost
    /// That of the full check of the body.
    #[cfg(any(test, feature = "verify-special-cases"))]
    fn verify_check(&self, body: BodyId, findings: &[DeepCheckError]) {
        let world = self.state.world();
        let full = pm_trace::Trace::unrecorded(|| world.deep_check(Some(body)));
        if full.as_slice() != findings {
            Bug::raise(
                BugKind::Inconsistent,
                Module::Analysis,
                vec![world.body(body).name().clone()],
                format!(
                    "the check of the objects the feature changed found {findings:?}, the full check of the body \
                     {full:?}"
                ),
            );
        }
    }
}

/// Raises [`BugKind::ImpossibleFailure`]: an operation reported a failure the calling feature rules out by its
/// invariants.
#[cold]
#[track_caller]
pub(crate) fn impossible(error: OperationError) -> ! {
    Bug::raise(
        BugKind::ImpossibleFailure,
        Module::Features,
        Vec::new(),
        format!("an operation reported a failure the feature rules out: {error:?}"),
    )
}

/// Resolves `reference`, number `index` of a feature, against `input` as the feature needs it at this place: of one
/// of the kinds `kinds`, with `need`. Outside a regeneration for what the application asks of a feature that did not
/// regenerate (e.g. the frame of a failed sketch, [`crate::SketchFeature::frame`]); inside through
/// [`Regeneration::resolve`] and [`Regeneration::resolve_among`].
///
/// # Errors
/// [`FeatureError::Reference`] with `index` and [`ReferenceError::WrongKind`] if the reference has none of the kinds,
/// otherwise with the error of [`Reference::resolve`]; for a reference to a piece of a curve of a sketch whose pieces
/// cannot be formed, [`FeatureError::Sketch`] with the reason ([`State::piece_failure`]).
///
/// # Cost
/// That of [`Reference::resolve`], plus O(kinds).
pub(crate) fn resolve_parameter(
    reference: &Reference,
    index: usize,
    kinds: &[EntityKind],
    input: &State,
    need: Need,
) -> Result<Resolution, FeatureError> {
    if !kinds.contains(&reference.kind()) {
        return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
    }
    if reference.kind() == EntityKind::SketchPiece
        && let Some(failure) = input.piece_failure(reference.name())
    {
        return Err(FeatureError::Sketch(failure));
    }
    reference
        .resolve(input, need)
        .map_err(|e| FeatureError::Reference(index, e))
}
