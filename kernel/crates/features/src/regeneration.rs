//! The context of one feature while it regenerates: its input, the state it builds, the resolutions of its
//! references, and the end of every feature (naming and the check of the result).

use std::cell::Cell;
use std::ops::Range;

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_errors::{Bug, BugKind};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_numerics::Vec3;
use pm_operations::prelude::*;
use pm_operations::{BoolOp, BooleanError, BooleanResult, CandidatePair};
use pm_topology::{BodyId, EdgeId, FaceId, World};
use pm_trace::Module;

use crate::copies::{CopyOf, Creator};
use crate::error::{
    CheckError, CheckFailure, FeatureError, FeatureWarning, OperationError, OperationFailure, OperationKind,
};
use crate::feature::Feature;
use crate::namer::Namer;
use crate::reference::{FeaturesReference, Located, Need, ReferenceError, Resolution};
use crate::state::State;

/// What a feature works with while it regenerates: the input, the state it builds, the references of the feature and
/// a cell in which it notes the operation that is running, so that the boundary can name it if a bug aborts the
/// feature.
///
/// Invariants: `state` starts as a clone of `input` (O(1)), so the input is never written; `resolutions` has one slot
/// per reference of the feature; the world of `state` has the scope of the feature while it runs, which the context
/// that began it ends ([`Regeneration::into_parts`]), and the contexts of a copy share it. Established by the part,
/// which creates the context for every feature.
pub struct Regeneration<'a> {
    feature: Name,
    creator: Creator,
    earlier: &'a [Feature],
    input: &'a State,
    state: State,
    references: Vec<&'a Reference>,
    resolutions: Vec<Option<Resolution>>,
    operation: &'a Cell<Option<OperationKind>>,
    /// True for the context that began the scope of the feature in the world of its state.
    owns_scope: bool,
}

impl<'a> Regeneration<'a> {
    /// The context of `feature` on `input`; `earlier` are the features before it in the part, which a pattern or a
    /// mirror of features regenerates again.
    pub(crate) fn new(
        feature: &'a Feature,
        input: &'a State,
        earlier: &'a [Feature],
        operation: &'a Cell<Option<OperationKind>>,
    ) -> Regeneration<'a> {
        let mut ctx =
            Regeneration::with_creator(feature, input, earlier, operation, Creator::of(feature.name().clone()));
        // What the operations of the feature keep while they run, as the answers of the intersections that the
        // second boolean asks again; dropped with the feature.
        ctx.state.world_mut().begin_scope();
        ctx.owns_scope = true;
        ctx
    }

    /// The context of `feature`, a seed feature of the feature of this context (a pattern or a mirror), on `input`,
    /// regenerating as the copy `copy`: it names what it creates as that copy ([`Creator::copying`]); its operations
    /// are noted where this context notes them.
    pub(crate) fn copying<'b>(&'b self, feature: &'b Feature, input: &'b State, copy: CopyOf) -> Regeneration<'b> {
        let creator = Creator::copying(feature.name().clone(), copy);
        Regeneration::with_creator(feature, input, self.earlier, self.operation, creator)
    }

    /// The context of `feature` on `input`, naming with `creator`.
    fn with_creator(
        feature: &'a Feature,
        input: &'a State,
        earlier: &'a [Feature],
        operation: &'a Cell<Option<OperationKind>>,
        creator: Creator,
    ) -> Regeneration<'a> {
        let references = feature.references();
        let mut state = input.clone();
        state.clear_warnings();
        Regeneration {
            feature: feature.name().clone(),
            creator,
            earlier,
            input,
            state,
            resolutions: vec![None; references.len()],
            references,
            operation,
            owns_scope: false,
        }
    }

    /// The features before this one in the part, in their order.
    pub(crate) fn earlier(&self) -> &'a [Feature] {
        self.earlier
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
        let resolution = resolve_parameter(self.references[index], index, kinds, self.input, need)?;
        self.resolutions[index] = Some(resolution.clone());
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
        for index in indices {
            for hit in self.resolve(index, EntityKind::Face, Need::Many)?.hits {
                let Located::Face(face) = hit else {
                    panic!("a reference to a face resolves to faces");
                };
                if !faces.contains(&face) {
                    faces.push(face);
                }
            }
        }
        Ok(faces)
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
            let world = self.state().world();
            let (objects, position): (Vec<Option<Name>>, Option<Vec3>) = match &error {
                BooleanError::OpenOperand(b) | BooleanError::SheetOperands(b) | BooleanError::NotDividing(b) => {
                    (vec![world.body_name(*b)], None)
                }
                BooleanError::ToleranceExceeded(p, _) => (Vec::new(), Some(*p)),
                BooleanError::BelowMinimumSize(a, b) => (vec![world.vertex_name(*a), world.vertex_name(*b)], None),
                BooleanError::NotManifold(edges) => (edges.iter().map(|&e| world.edge_name(e)).collect(), None),
                BooleanError::SeamedRing(e) => (vec![world.edge_name(*e)], None),
                BooleanError::Unresolved(f) => (vec![world.face_name(*f)], None),
                BooleanError::Touching(a, b) => (vec![world.face_name(*a), world.face_name(*b)], None),
                BooleanError::IntersectionFailed(pair, why) => (pair_names(world, *pair), Some(why.near())),
            };
            FeatureError::Operation(OperationFailure {
                operation: OperationKind::Boolean,
                error: OperationError::Boolean(Box::new(error)),
                objects: objects.into_iter().flatten().collect(),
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

    /// Merges the new faces of a blend with their neighbours that lie side by side with them on one surface across
    /// one of their edges ([`OperationsWorld::merge_faces_along`] along the edges of `faces`): the two rounds of a full
    /// round whose radius is half the width of the face between them roll about one axis, and their pieces lie on
    /// one cylinder. The merged face joins the names of both. A face that the round left with no area goes first
    /// ([`OperationsWorld::close_empty_faces`]).
    ///
    /// # Cost
    /// One pair of faces per edge of `faces` and a closed form per pair.
    pub(crate) fn merge_blended(&mut self, faces: &[FaceId]) {
        self.operation(OperationKind::MergeFaces, |world| {
            let mut edges: Vec<EdgeId> = faces
                .iter()
                .flat_map(|&f| world.face(f).edges().map(|e| e.id()))
                .collect();
            edges.sort_unstable();
            edges.dedup();
            let closed = world.close_empty_faces(&edges);
            edges.extend(closed);
            world.merge_faces_along(&edges);
        });
    }

    /// The end of every feature: the naming (see [`Namer::finish`]), then the full check of every body that differs
    /// from the input in any of its objects ([`World::changed_bodies`]), repeated for the objects whose check reads
    /// what the feature changed ([`AnalysisWorld::deep_check_since`] after the input, which passed it). The part
    /// calls it after every feature; a feature does not call it itself.
    ///
    /// # Errors
    /// [`FeatureError::Check`] for the first body with edges below the minimum size. Every other finding of the check
    /// is a bug of the operation that left it ([`BugKind::Check`]).
    pub(crate) fn finish(&mut self) -> Result<(), FeatureError> {
        Namer::finish(self);
        let touched = self.state.world().changed_bodies(self.input.world());
        for body in touched {
            pm_trace::Trace::span(pm_trace::Span::FeatureCheck, Module::Features, || self.check(body))?;
        }
        Ok(())
    }

    /// The state and the resolutions, when the feature is done; the scope of the feature ends with it, if this context
    /// began it.
    pub(crate) fn into_parts(mut self) -> (State, Vec<Option<Resolution>>) {
        if self.owns_scope {
            self.state.world_mut().end_scope();
        }
        (self.state, self.resolutions)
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

/// The names of the two or three objects of a pair an arrangement asked about, in the order of the pair: what a
/// failure of the question names. Empty for an object that has no name yet.
///
/// # Cost
/// A lookup per object.
pub(crate) fn pair_names(world: &World, pair: CandidatePair) -> Vec<Option<Name>> {
    match pair {
        CandidatePair::VertexVertex(a, b) => vec![world.vertex_name(a), world.vertex_name(b)],
        CandidatePair::VertexEdge(v, e) => vec![world.vertex_name(v), world.edge_name(e)],
        CandidatePair::EdgeEdge(a, b) => vec![world.edge_name(a), world.edge_name(b)],
        CandidatePair::VertexFace(v, f) => vec![world.vertex_name(v), world.face_name(f)],
        CandidatePair::EdgeFace(e, f) => vec![world.edge_name(e), world.face_name(f)],
        CandidatePair::FaceFace(a, b) => vec![world.face_name(a), world.face_name(b)],
        CandidatePair::CutFace([a, b], c) => vec![world.face_name(a), world.face_name(b), world.face_name(c)],
    }
}
