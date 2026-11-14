//! The part: a linear list of features, the states after them as a cache, and the boundary around every feature.

use std::cell::Cell;
use std::sync::{Arc, Mutex, PoisonError};

use pm_arena::ID_REBUILD_THRESHOLD;
use pm_errors::{Bug, BugPayload};
use pm_naming::{Name, NameBody, NameCounters, Token};
use pm_trace::{Clock, Module, Span, Trace, TraceLevel, TraceRecord, TraceSink, monotonic_clock};

use crate::KERNEL_VERSION;
use crate::appearance::{Appearance, AppearanceTarget, Look, LookError};
use crate::error::{BugFile, BugReport, BugSink, FeatureError, FeatureFailure, FeatureWarning, OperationKind};
use crate::feature::Feature;
use crate::reference::{FeaturesReference, Resolution};
use crate::regeneration::Regeneration;
use crate::state::State;

/// Why a feature cannot be moved.
#[derive(Clone, Debug, PartialEq)]
pub enum ReorderError {
    /// The moved feature refers to this feature, which would stand behind it afterwards; or this feature refers to
    /// the moved one and would stand before it afterwards.
    DependsOn(Name),
}

/// A part: a linear list of features and the states after them.
///
/// - **The truth is the list of features.** The states are a cache and can be computed again at any time.
/// - **Every feature has a name** of kind and number. Numbers are counted per part and kind from `FIRST_NUMBER` and
///   never reused: if Extrude 2 is deleted, the next extrusion is Extrude 3, otherwise it would silently take over
///   the references of the deleted one.
/// - **Every feature has exactly one input**, the state after its predecessor; the first one the empty state.
/// - **The rollback marker:** features behind it are not computed. New features are inserted at the marker.
///
/// A part is a value and cheap to clone: the list of features and the cache are shared until one of the clones
/// changes. A session keeps its history for undo and redo as clones, and previews a draft on a clone, which leaves
/// the cache of the original untouched.
///
/// Invariants: `states` has one slot per feature; `states[i]` is set only if `i < rollback` and `states[i − 1]` is
/// set (or `i` is 0), and then it is the state after `features[i]` on the input `states[i − 1]` (or `empty`); the
/// names of the features are unique; `empty` is the empty state of the family of all states. Established by
/// [`Part::new`] and kept by every method, which empties the cache from the first feature it changes.
///
/// # Cost
/// Clone O(1): a few counts of `Arc`s plus the counters, [`pm_naming::TOKEN_SLOTS`] × 4 bytes inline. A change of a
/// shared clone copies the list of features (each a few pointers; a sketch is cloned in O(1)) or the list of states
/// (O(bodies + sketches) per state).
#[derive(Clone)]
pub struct Part {
    features: Arc<Vec<Feature>>,
    rollback: usize,
    counters: NameCounters,
    states: Arc<Vec<Option<State>>>,
    empty: State,
    sink: Arc<dyn BugSink>,
    trace_level: TraceLevel,
    trace_sink: Option<Arc<Mutex<dyn TraceSink>>>,
    clock: Clock,
    revision: u64,
    appearance: Arc<Appearance>,
}

impl Part {
    /// An empty part without features, whose states will lie in a new family of IDs, writing the reproduction files
    /// of bugs into `sink`. The trace is off.
    pub fn new(sink: Arc<dyn BugSink>) -> Part {
        Part {
            features: Arc::new(Vec::new()),
            rollback: 0,
            counters: NameCounters::new(),
            states: Arc::new(Vec::new()),
            empty: State::empty(),
            sink,
            trace_level: TraceLevel::Off,
            trace_sink: None,
            clock: monotonic_clock,
            revision: 0,
            appearance: Arc::new(Appearance::default()),
        }
    }

    /// A part with these features, the rollback marker before `features[rollback]` and the counters the numbers of
    /// its features were drawn from; nothing is computed yet, and the states will lie in a new family. The trace is
    /// off. Fills a gap: a part is opened from a file, and the application regenerates it afterwards.
    ///
    /// # Preconditions
    /// The names of the features are unique and each lies below the counter of its kind (it was drawn from
    /// `counters`); `rollback` is at most the number of features.
    ///
    /// # Cost
    /// O(features²) comparisons of names for the check of uniqueness, a few per feature in practice.
    pub fn restore(sink: Arc<dyn BugSink>, features: Vec<Feature>, rollback: usize, counters: NameCounters) -> Part {
        assert!(
            rollback <= features.len(),
            "the marker lies within the list, got {rollback}"
        );
        for (i, feature) in features.iter().enumerate() {
            assert!(
                features[..i].iter().all(|f| f.name() != feature.name()),
                "the name {} is unique in the part",
                feature.name().to_text()
            );
            if let NameBody::Numbered { kind, number, .. } = feature.name().body() {
                assert!(
                    *number < counters.peek(*kind),
                    "the number of {} was drawn from the counters",
                    feature.name().to_text()
                );
            }
        }
        let states = vec![None; features.len()];
        Part {
            features: Arc::new(features),
            rollback,
            counters,
            states: Arc::new(states),
            ..Part::new(sink)
        }
    }

    /// The counters the numbers of the features are drawn from. Fills a gap: a file stores them, so that a part
    /// opened again never reuses the number of a deleted feature.
    pub fn counters(&self) -> &NameCounters {
        &self.counters
    }

    /// Records every feature at `level` and hands the recording to `sink`, on success, failure and bug alike;
    /// without a sink nothing is recorded. `clock` is the clock of the application (e.g. one of the host in
    /// WebAssembly, where the standard library has none).
    pub fn set_trace(&mut self, level: TraceLevel, sink: Option<Arc<Mutex<dyn TraceSink>>>, clock: Clock) {
        self.trace_level = level;
        self.trace_sink = sink;
        self.clock = clock;
    }

    /// The features in the order of regeneration.
    pub fn features(&self) -> &[Feature] {
        &self.features
    }

    /// The number of features before the rollback marker.
    pub fn rollback(&self) -> usize {
        self.rollback
    }

    /// Counts every change of the features and of the rollback marker, so that a rebuild that ran in the background
    /// is only swapped in if nothing changed meanwhile.
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// The index of the feature with this name.
    ///
    /// # Cost
    /// O(features).
    pub fn position(&self, name: &Name) -> Option<usize> {
        self.features.iter().position(|f| f.name() == name)
    }

    /// The cached state after `features[at]`; empty if it is not computed. Fills a gap: the application shows the
    /// state of a feature and resolves the names it shows in it.
    pub fn state_after(&self, at: usize) -> Option<&State> {
        self.states.get(at).and_then(Option::as_ref)
    }

    /// What `features[at]` said about its result at its last regeneration; nothing if it is not computed or
    /// suppressed, where its state is the one before it.
    pub fn warnings(&self, at: usize) -> &[FeatureWarning] {
        match self.state_after(at) {
            Some(state) if !self.features[at].is_suppressed() => state.warnings(),
            _ => &[],
        }
    }

    /// The state before `features[at]`, its input: the empty state for the first feature; empty if the feature
    /// before is not computed.
    pub fn state_before(&self, at: usize) -> Option<&State> {
        if at == 0 {
            Some(&self.empty)
        } else {
            self.state_after(at - 1)
        }
    }

    /// The first feature before the rollback marker that is not computed; empty if all are.
    pub fn first_uncomputed(&self) -> Option<usize> {
        (0..self.rollback).find(|&i| self.states[i].is_none())
    }

    /// The state the user sees: after the last computed feature before the rollback marker, the empty state if there
    /// is none.
    pub fn current(&self) -> &State {
        let computed = self.first_uncomputed().unwrap_or(self.rollback);
        self.state_before(computed)
            .expect("the feature before the first uncomputed one is computed")
    }

    /// Draws the next number of the kind and returns the name of a new feature, e.g. Extrude 4.
    pub fn new_feature_name(&mut self, kind: Token) -> Name {
        Name::numbered(None, kind, self.counters.next(kind))
    }

    /// Inserts a feature at the rollback marker; the marker moves behind it. Returns its index.
    ///
    /// Deviation: always at the marker instead of at a given position up to it. The rule is unique, and inserting
    /// elsewhere is moving the marker first, as the user does in the tree.
    ///
    /// # Preconditions
    /// No feature of the part has the name of `feature`, which was drawn with [`Part::new_feature_name`].
    pub fn insert(&mut self, feature: Feature) -> usize {
        assert!(
            self.position(feature.name()).is_none(),
            "the name {} is new in the part",
            feature.name().to_text()
        );
        let at = self.rollback;
        Arc::make_mut(&mut self.features).insert(at, feature);
        Arc::make_mut(&mut self.states).insert(at, None);
        self.rollback += 1;
        self.changed(at);
        at
    }

    /// Replaces the parameters of `features[at]`; its name stays. Fills a gap: changing a dimension of a feature is
    /// the most frequent edit.
    ///
    /// # Preconditions
    /// `at` is a feature; `feature` has its name and kind.
    pub fn replace(&mut self, at: usize, feature: Feature) {
        let old = &self.features[at];
        assert!(
            old.name() == feature.name() && old.kind() == feature.kind(),
            "a replacement keeps the name and kind of {}",
            old.name().to_text()
        );
        Arc::make_mut(&mut self.features)[at] = feature;
        self.changed(at);
    }

    /// Moves `features[from]` to the position `to`, counted in the list without it. The rollback marker keeps its
    /// number of features before it.
    ///
    /// # Preconditions
    /// `from` is a feature; `to` is at most the number of the other features.
    ///
    /// # Errors
    /// [`ReorderError::DependsOn`] if the feature would stand before a feature its references name
    /// ([`Name::features`]), or a feature whose references name it would stand before it. Checked without evaluating
    /// anything.
    ///
    /// # Cost
    /// O(features · nodes of the names of their references).
    pub fn move_feature(&mut self, from: usize, to: usize) -> Result<(), ReorderError> {
        assert!(from < self.features.len(), "feature {from} exists");
        assert!(
            to < self.features.len(),
            "position {to} lies in the list without the moved feature"
        );
        let moved = &self.features[from];
        let others: Vec<&Feature> = self
            .features
            .iter()
            .enumerate()
            .filter(|&(i, _)| i != from)
            .map(|(_, f)| f)
            .collect();
        let needs = moved.depends_on();
        if let Some(behind) = others[to..].iter().find(|f| needs.contains(f.name())) {
            return Err(ReorderError::DependsOn(behind.name().clone()));
        }
        if let Some(before) = others[..to].iter().find(|f| f.depends_on().contains(moved.name())) {
            return Err(ReorderError::DependsOn(before.name().clone()));
        }
        let features = Arc::make_mut(&mut self.features);
        let feature = features.remove(from);
        features.insert(to, feature);
        self.changed(from.min(to));
        Ok(())
    }

    /// Deletes `features[at]`. References to its objects fail when the features behind it regenerate, and the user
    /// repairs them.
    ///
    /// # Preconditions
    /// `at` is a feature.
    pub fn remove(&mut self, at: usize) {
        let removed = Arc::make_mut(&mut self.features).remove(at);
        if self
            .appearance
            .features()
            .iter()
            .any(|(name, _)| name == removed.name())
        {
            Arc::make_mut(&mut self.appearance).forget_feature(removed.name());
        }
        Arc::make_mut(&mut self.states).remove(at);
        if at < self.rollback {
            self.rollback -= 1;
        }
        self.changed(at);
    }

    /// Suppresses `features[at]` or brings it back. A suppressed feature acts like a feature that does nothing.
    ///
    /// # Preconditions
    /// `at` is a feature.
    pub fn suppress(&mut self, at: usize, suppressed: bool) {
        if self.features[at].is_suppressed() != suppressed {
            Arc::make_mut(&mut self.features)[at].set_suppressed(suppressed);
            self.changed(at);
        }
    }

    /// Hides the sketch or the construction plane of `features[at]` or shows it again. No state changes, so the cache
    /// stays; the revision counts, because the features changed. Fills a gap: the user hides sketches and planes in
    /// the tree.
    ///
    /// # Preconditions
    /// `features[at]` can be hidden ([`Feature::is_hideable`]): a sketch or a plane feature.
    pub fn hide(&mut self, at: usize, hidden: bool) {
        let feature = &self.features[at];
        assert!(
            feature.is_hideable(),
            "{} is a sketch or a plane feature, which can be hidden",
            feature.name().to_text()
        );
        if feature.is_hidden() != hidden {
            Arc::make_mut(&mut self.features)[at].set_hidden(hidden);
            self.revision += 1;
        }
    }

    /// The looks of the part, its features and its faces.
    pub fn appearance(&self) -> &Appearance {
        &self.appearance
    }

    /// Sets `look` for `target`, or clears the looks of `target` where `look` is none ([`Appearance::set`]). No state
    /// changes, so the cache stays; the revision counts, because the part changed. Fills a gap: the user gives the
    /// part, features and faces a look, which the views show and the file keeps.
    ///
    /// # Errors
    /// [`LookError`] if the look is not valid ([`Look::check`]); nothing changes then.
    ///
    /// # Cost
    /// O(looks) to find the entries of the target; a copy of the looks if a clone of the part shares them.
    pub fn set_appearance(&mut self, target: &AppearanceTarget, look: Option<&Look>) -> Result<(), LookError> {
        if let Some(look) = look {
            look.check()?;
        }
        Arc::make_mut(&mut self.appearance).set(target, look);
        self.revision += 1;
        Ok(())
    }

    /// Replaces every look of the part by `appearance`: none for a reset, the stored looks for a part read from a
    /// file. The cache stays; the revision counts.
    pub fn replace_appearance(&mut self, appearance: Appearance) {
        self.appearance = Arc::new(appearance);
        self.revision += 1;
    }

    /// The names of the features whose sketches or planes are hidden, in the order of the features.
    ///
    /// # Cost
    /// O(features).
    pub fn hidden(&self) -> Vec<&Name> {
        self.features
            .iter()
            .filter(|f| f.is_hidden())
            .map(Feature::name)
            .collect()
    }

    /// Per feature, in the order of the features, the index of the feature that consumes it ([`Feature::consumes`]):
    /// the first feature after it that consumes its name. None for a sketch or construction plane no later feature
    /// consumes, and for every other kind, which nothing consumes.
    ///
    /// Decision: a sketch that several features use belongs to the first of them, so that it stays in one place when
    /// a later feature takes it up too. Suppressed features and those behind the rollback marker consume as the others
    /// do: what a feature consumes follows from its parameters, not from its result.
    ///
    /// # Returns
    /// One entry per feature; an index is always above the index of its entry.
    ///
    /// # Cost
    /// O(features · consumed names · log features): a sorted list of the names of the sketches and planes, searched per
    /// consumed name; one allocation per consumed name.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_features::{
    ///     BasePlane, BugFile, BugSink, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, Part, PlaneChoice,
    ///     SketchFeature, ToolOperation,
    /// };
    /// use pm_naming::{EntityKind, Name, Reference, Token};
    /// use pm_sketch::Sketch;
    /// # struct NoBugs;
    /// # impl BugSink for NoBugs {
    /// #     fn write(&self, _file: BugFile) -> pm_errors::BugId {
    /// #         unreachable!("nothing regenerates")
    /// #     }
    /// # }
    ///
    /// let mut part = Part::new(Arc::new(NoBugs));
    /// let sketch = Name::numbered(None, Token::Sketch, 1);
    /// let drawn = Sketch::new(sketch.clone(), BasePlane::Top.frame(false));
    /// let top = PlaneChoice::Base(BasePlane::Top);
    /// part.insert(Feature::Sketch(SketchFeature::new(sketch.clone(), top, false, drawn)));
    /// let region = Reference::restore(EntityKind::Region, Name::created(sketch, Token::Region, vec![]));
    /// let blind = ExtrudeExtent::OneSide(EndCondition::Blind(5.0));
    /// let name = Name::numbered(None, Token::Extrude, 1);
    /// let extrusion = ExtrudeFeature::new(name, vec![region], blind, false, ToolOperation::NewBody);
    /// part.insert(Feature::Extrude(extrusion));
    /// // The extrusion at index 1 consumes the sketch at index 0; nothing consumes the extrusion.
    /// assert_eq!(part.consumers(), [Some(1), None]);
    /// ```
    pub fn consumers(&self) -> Vec<Option<usize>> {
        let mut consumers = vec![None; self.features.len()];
        // The sketches and planes by name, each name once in a part.
        let mut hideable: Vec<(&Name, usize)> = self
            .features
            .iter()
            .enumerate()
            .filter(|(_, f)| f.is_hideable())
            .map(|(at, f)| (f.name(), at))
            .collect();
        hideable.sort();
        for (at, feature) in self.features.iter().enumerate() {
            for name in feature.consumes() {
                let Ok(found) = hideable.binary_search_by(|(n, _)| (*n).cmp(&name)) else {
                    continue;
                };
                let consumed = hideable[found].1;
                if consumed < at && consumers[consumed].is_none() {
                    consumers[consumed] = Some(at);
                }
            }
        }
        consumers
    }

    /// Moves the rollback marker: `position` features before it. The states behind it are dropped; moving it
    /// forward, the features that come before it are computed by the next regeneration. Fills a gap: the marker is
    /// set by the user.
    ///
    /// # Preconditions
    /// `position` is at most the number of features.
    pub fn set_rollback(&mut self, position: usize) {
        assert!(
            position <= self.features.len(),
            "the marker lies within the list, got {position}"
        );
        if position != self.rollback {
            self.rollback = position;
            self.changed(position);
        }
    }

    /// Notes a change from `at` on: the cache from there is dropped, the revision counts.
    fn changed(&mut self, at: usize) {
        self.drop_cache(at);
        self.revision += 1;
    }

    /// Computes `features[from]` up to the rollback marker again, replaces the cache and refreshes the references of
    /// every feature that succeeded (see [`crate::Reference::refreshed`]). Stops at the first failure; the states from
    /// the failed feature on stay empty, those before it are new and valid.
    ///
    /// Every feature runs inside the boundary: a bug of the kernel is caught, the reproduction file is written to the
    /// sink, and the feature fails with [`FeatureError::Internal`]; the state before it is intact, because the feature
    /// worked on a clone. Every feature is recorded at the trace level and handed to the trace sink.
    ///
    /// Refreshing the references of a feature does not wait for the whole regeneration: its input is final once it
    /// succeeded, whatever happens behind it.
    ///
    /// # Preconditions
    /// `from` is at most the rollback marker, and the feature before it is computed.
    ///
    /// # Errors
    /// The failure of the first feature that failed.
    ///
    /// # Cost
    /// The features from `from` to the marker; per feature its operations, the naming of what it changed and the
    /// check of the bodies it changed.
    pub fn regenerate(&mut self, from: usize) -> Result<(), FeatureFailure> {
        let mut input = self.start(from).clone();
        self.drop_cache(from);
        for at in from..self.rollback {
            let (state, resolutions) = self.run(at, &input)?;
            self.refresh(at, &input, &resolutions);
            Arc::make_mut(&mut self.states)[at] = Some(state.clone());
            input = state;
        }
        Ok(())
    }

    /// Like [`Part::regenerate`], but changes neither the cache nor a reference: returns the state before the rollback
    /// marker. A discarded preview frees its memory through the arena when it is dropped. To preview a draft (e.g. a
    /// changed length while dragging), change a clone of the part and preview or regenerate the clone.
    ///
    /// # Preconditions
    /// As [`Part::regenerate`].
    ///
    /// # Errors
    /// The failure of the first feature that failed.
    pub fn preview(&self, from: usize) -> Result<State, FeatureFailure> {
        let mut input = self.start(from).clone();
        for at in from..self.rollback {
            input = self.run(at, &input)?.0;
        }
        Ok(input)
    }

    /// True if an arena of the current state has used more than [`ID_REBUILD_THRESHOLD`] IDs: then the part should
    /// be rebuilt into a new family ([`Part::rebuild`]). Every regeneration uses IDs, also a discarded preview, and a
    /// family never assigns an ID twice.
    ///
    /// Deviation: the part says that a rebuild is due instead of starting a thread itself; the session decides when
    /// it runs (e.g. on a clone in a thread of its own) and swaps the rebuilt clone in at a quiet moment if
    /// [`Part::revision`] has not changed since it started.
    pub fn needs_rebuild(&self) -> bool {
        let world = self.current().world();
        [
            world.bodies().id_count(),
            world.shells().id_count(),
            world.faces().id_count(),
            world.loops().id_count(),
            world.lanes().id_count(),
            world.edges().id_count(),
            world.vertices().id_count(),
        ]
        .into_iter()
        .any(|count| count > ID_REBUILD_THRESHOLD)
    }

    /// Regenerates every feature from the start into a new family of IDs, without a trace, because it computes the
    /// same results again. Thanks to determinism the model and its names come out bit for bit the same.
    ///
    /// # Errors
    /// The failure of the first feature that failed.
    pub fn rebuild(&mut self) -> Result<(), FeatureFailure> {
        self.empty = State::empty();
        let level = std::mem::replace(&mut self.trace_level, TraceLevel::Off);
        let result = self.regenerate(0);
        self.trace_level = level;
        result
    }

    /// The input of `features[from]`, checking the preconditions of a regeneration from there.
    fn start(&self, from: usize) -> &State {
        assert!(
            from <= self.rollback,
            "a regeneration starts at most at the rollback marker, got {from}"
        );
        self.state_before(from)
            .expect("a regeneration starts behind a computed feature")
    }

    /// Drops the cache from `at` on, without counting a revision: regenerating changes no feature.
    fn drop_cache(&mut self, at: usize) {
        let states = Arc::make_mut(&mut self.states);
        for state in states.iter_mut().skip(at) {
            *state = None;
        }
    }

    /// Replaces the references of `features[at]` that its resolutions on `input` refresh.
    fn refresh(&mut self, at: usize, input: &State, resolutions: &[Option<Resolution>]) {
        let refreshed: Vec<_> = self.features[at]
            .references()
            .into_iter()
            .zip(resolutions)
            .enumerate()
            .filter_map(|(i, (reference, resolution))| {
                resolution
                    .as_ref()
                    .and_then(|r| reference.refreshed(input, r))
                    .map(|r| (i, r))
            })
            .collect();
        if refreshed.is_empty() {
            return;
        }
        let feature = &mut Arc::make_mut(&mut self.features)[at];
        for (i, reference) in refreshed {
            feature.set_reference(i, reference);
        }
    }

    /// Runs `features[at]` on `input` inside the boundary and the trace (see [`Part::regenerate`]).
    fn run(&self, at: usize, input: &State) -> Result<(State, Vec<Option<Resolution>>), FeatureFailure> {
        let feature = &self.features[at];
        if feature.is_suppressed() {
            return Ok((input.clone(), vec![None; feature.references().len()]));
        }
        let operation = Cell::new(None);
        let level = if self.trace_sink.is_some() {
            self.trace_level
        } else {
            TraceLevel::Off
        };
        let (outcome, record) = Trace::record(level, feature.name().to_text(), self.clock, || {
            Trace::span(Span::Feature, Module::Features, || {
                Bug::guard(|| {
                    let mut ctx = Regeneration::new(feature, input, &operation);
                    feature.regenerate(&mut ctx)?;
                    ctx.finish()?;
                    Ok(ctx.into_parts())
                })
            })
        });
        let failure = |error| FeatureFailure {
            feature: at,
            feature_name: feature.name().clone(),
            error,
        };
        match outcome {
            Ok(result) => {
                self.deliver(record);
                result.map_err(failure)
            }
            Err(payload) => {
                let report = self.report(at, input, payload, operation.get());
                self.deliver(record);
                Err(failure(FeatureError::Internal(report)))
            }
        }
    }

    /// Writes the reproduction file of a bug, first, before anything else can go wrong, and returns the report.
    fn report(&self, at: usize, input: &State, payload: BugPayload, operation: Option<OperationKind>) -> BugReport {
        let (kind, module, objects) = (payload.kind, payload.module, payload.objects.clone());
        let id = self.sink.write(BugFile {
            version: KERNEL_VERSION.to_string(),
            features: self.features.to_vec(),
            feature: at,
            input: input.clone(),
            payload,
        });
        BugReport {
            id,
            version: KERNEL_VERSION.to_string(),
            kind,
            module,
            feature: at,
            operation,
            objects,
        }
    }

    /// Hands a recording to the trace sink, if there is one.
    fn deliver(&self, record: Option<TraceRecord>) {
        if let (Some(record), Some(sink)) = (record, &self.trace_sink) {
            sink.lock().unwrap_or_else(PoisonError::into_inner).write(record);
        }
    }
}
