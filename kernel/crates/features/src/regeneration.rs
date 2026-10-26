//! The context of one feature while it regenerates: its input, the state it builds, the resolutions of its
//! references, and the end of every feature (naming and the check of the result).

use std::cell::Cell;

use pm_analysis::DeepCheckError;
use pm_analysis::prelude::*;
use pm_errors::{Bug, BugKind};
use pm_naming::{EntityKind, Name, Reference, Token};
use pm_topology::{BodyId, World};
use pm_trace::Module;

use crate::error::{CheckError, CheckFailure, FeatureError, OperationError, OperationKind};
use crate::feature::Feature;
use crate::namer::Namer;
use crate::reference::{FeaturesReference, Located, Need, ReferenceError, Resolution};
use crate::state::State;

/// What a feature works with while it regenerates.
///
/// Deviation: instead of a borrowed part it borrows what it needs of it, the references of the feature, and a cell
/// in which it notes the operation that is running, so that the boundary can name it if a bug aborts the feature.
///
/// Invariants: `state` starts as a clone of `input` (O(1)), so the input is never written; `resolutions` has one slot
/// per reference of the feature. Established by the part, which creates the context for every feature.
pub struct Regeneration<'a> {
    feature: Name,
    input: &'a State,
    state: State,
    references: Vec<&'a Reference>,
    resolutions: Vec<Option<Resolution>>,
    operation: &'a Cell<Option<OperationKind>>,
}

impl<'a> Regeneration<'a> {
    /// The context of `feature` on `input`.
    pub(crate) fn new(
        feature: &'a Feature,
        input: &'a State,
        operation: &'a Cell<Option<OperationKind>>,
    ) -> Regeneration<'a> {
        let references = feature.references();
        Regeneration {
            feature: feature.name().clone(),
            input,
            state: input.clone(),
            resolutions: vec![None; references.len()],
            references,
            operation,
        }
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
    /// Deviation: takes the kind the feature needs at this place and checks it, because every feature checks it the
    /// same way; and returns the error of the feature with the index of the reference.
    ///
    /// # Preconditions
    /// `index` is below the number of references of the feature.
    ///
    /// # Errors
    /// [`FeatureError::Reference`] with [`ReferenceError::WrongKind`] if the reference has another kind, otherwise
    /// with the error of [`Reference::resolve`].
    pub fn resolve(&mut self, index: usize, kind: EntityKind, need: Need) -> Result<Resolution, FeatureError> {
        let reference = self.references[index];
        if reference.kind() != kind {
            return Err(FeatureError::Reference(index, ReferenceError::WrongKind));
        }
        let resolution = reference
            .resolve(self.input, need)
            .map_err(|e| FeatureError::Reference(index, e))?;
        self.resolutions[index] = Some(resolution.clone());
        Ok(resolution)
    }

    /// The name of an object this feature creates in the role `role` from `sources`.
    pub fn created(&self, role: Token, sources: Vec<Name>) -> Name {
        Name::created(self.feature.clone(), role, sources)
    }

    /// Runs an operation on the world of the state and notes it as the running operation meanwhile, so that a bug
    /// in it is reported with the operation.
    pub(crate) fn operation<T>(&mut self, kind: OperationKind, call: impl FnOnce(&mut World) -> T) -> T {
        self.operation.set(Some(kind));
        let result = call(self.state.world_mut());
        self.operation.set(None);
        result
    }

    /// The end of every feature: the naming (see [`Namer::finish`]), then the full check of every body the feature
    /// created or changed.
    ///
    /// Deviation: the part calls this after the feature, instead of every feature calling it as its last step; then
    /// no feature can forget it.
    ///
    /// # Errors
    /// [`FeatureError::Check`] for the first body with edges below the minimum size. Every other finding of the check
    /// is a bug of the operation that left it ([`BugKind::Check`]).
    pub(crate) fn finish(&mut self) -> Result<(), FeatureError> {
        let touched = Namer::finish(self);
        for body in touched {
            self.check(body)?;
        }
        Ok(())
    }

    /// The state and the resolutions, when the feature is done.
    pub(crate) fn into_parts(self) -> (State, Vec<Option<Resolution>>) {
        (self.state, self.resolutions)
    }

    /// The full check of one body of the result.
    ///
    /// # Cost
    /// O(objects of the world) for the topology plus a few evaluations per edge of the body.
    fn check(&self, body: BodyId) -> Result<(), FeatureError> {
        let world = self.state.world();
        let mut too_short = Vec::new();
        let mut bugs = Vec::new();
        for error in world.deep_check(Some(body)) {
            match error {
                DeepCheckError::EdgeTooShort { edge, length } => too_short.push(CheckError::EdgeTooShort {
                    edge: self.state.name_of(Located::Edge(edge)),
                    length,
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
        if too_short.is_empty() {
            Ok(())
        } else {
            Err(FeatureError::Check(CheckFailure {
                body: name,
                errors: too_short,
            }))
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
