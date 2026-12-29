//! The part: a linear list of features, the states after them as a cache, and the boundary around every feature.

use std::cell::Cell;
use std::sync::{Arc, Mutex, PoisonError};

use pm_arena::ID_REBUILD_THRESHOLD;
use pm_cache::Scope;
use pm_errors::{Bug, BugPayload};
use pm_expression::{VariableTable, VariableValues};
use pm_naming::{Name, NameBody, NameCounters, Reference, Relation, Token};
use pm_trace::{Clock, Module, Span, Trace, TraceLevel, TraceRecord, TraceSink, monotonic_clock};

use crate::KERNEL_VERSION;
use crate::appearance::{Appearance, AppearanceTarget, Look, LookError};
use crate::drivers::VariableRefusal;
use crate::error::{BugFile, BugReport, BugSink, FeatureError, FeatureFailure, FeatureWarning, OperationKind};
use crate::feature::Feature;
use crate::optimization::OptimizationRun;
use crate::regeneration::{Regenerated, Regeneration};
use crate::state::{PlacedSketch, State};

/// The features `feature(0)` … `feature(count − 1)` that change with the values of their drivers and dimensions under
/// `values` ([`Feature::driven`]), each with its index, in their order.
///
/// # Errors
/// [`VariableRefusal::Feature`] for the first feature that cannot take its values.
fn driven_features<'f>(
    feature: impl Fn(usize) -> &'f Feature,
    count: usize,
    values: &VariableValues,
) -> Result<Vec<(usize, Feature)>, VariableRefusal> {
    let mut driven = Vec::new();
    for at in 0..count {
        let f = feature(at);
        match f.driven(values) {
            Ok(Some(new)) => driven.push((at, new)),
            Ok(None) => {}
            Err(refusal) => {
                return Err(VariableRefusal::Feature {
                    feature: f.name().clone(),
                    refusal,
                });
            }
        }
    }
    Ok(driven)
}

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
/// - **The variables** are a table of named expressions; a driven number of a feature or a dimension of a sketch holds
///   the value of its expression under the table ([`Part::set_variables`]).
///
/// A part is a value and cheap to clone: the list of features and the cache are shared until one of the clones
/// changes. A session keeps its history for undo and redo as clones, and previews a draft on a clone, which leaves
/// the cache of the original untouched.
///
/// Invariants: `states` has one slot per feature; `states[i]` is set only if `i < rollback` and `states[i − 1]` is
/// set (or `i` is 0), and then it is the state after `features[i]` on the input `states[i − 1]` (or `empty`); the
/// names of the features are unique; `empty` is the empty state of the family of all states; the table of variables
/// is valid, its values are its evaluation, and every driven number and dimension holds the value of its expression
/// under them, identical to the last bit. Established by [`Part::new`] and [`Part::restore`] and kept by every method,
/// which empties the cache from the first feature it changes; the edits that set a driver set its value with it
/// ([`Feature::driven`]).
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
    variables: Arc<PartVariables>,
}

/// The variables of a part: the table as the user gives it and the values of its variables.
///
/// Invariant: `values` is the evaluation of `table`, which is valid. Established by [`Part::set_variables`] and
/// [`Part::restore`].
#[derive(Debug, Default)]
struct PartVariables {
    table: VariableTable,
    values: VariableValues,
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
            variables: Arc::new(PartVariables::default()),
        }
    }

    /// A part with these features, the rollback marker before `features[rollback]`, the counters the numbers of its
    /// features were drawn from and the table of variables `variables`, whose values are applied to the drivers of
    /// the features and the expressions of the dimensions of their sketches as [`Part::set_variables`] applies them,
    /// without a rename; nothing is computed yet, and the states will lie in a new family. The trace is off. Fills a
    /// gap: a part is opened from a file, and the application regenerates it afterwards. For a part whose numbers
    /// hold the values of their expressions already, as every part the kernel wrote, no number changes.
    ///
    /// # Parameters
    /// - `sink`: where the reproduction files of bugs go.
    /// - `features`: the features in their order.
    /// - `rollback`: the number of features before the rollback marker.
    /// - `counters`: the counters the numbers of the features were drawn from.
    /// - `variables`: the table of variables.
    ///
    /// # Returns
    /// The part.
    ///
    /// # Preconditions
    /// The names of the features are unique and each lies below the counter of its kind (it was drawn from
    /// `counters`); `rollback` is at most the number of features.
    ///
    /// # Errors
    /// [`VariableRefusal::Table`] for a table with errors; [`VariableRefusal::Feature`] for a feature that cannot take
    /// the values of its drivers or dimensions ([`Feature::driven`]).
    ///
    /// # Cost
    /// O(features²) comparisons of names for the check of uniqueness, a few per feature in practice; the evaluation
    /// of the table and of every driver and driven dimension.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_expression::{Variable, VariableTable};
    /// use pm_features::{BugFile, BugSink, Part, VariableRefusal};
    /// use pm_naming::NameCounters;
    /// # struct NoBugs;
    /// # impl BugSink for NoBugs {
    /// #     fn write(&self, _file: BugFile) -> pm_errors::BugId {
    /// #         unreachable!("nothing regenerates")
    /// #     }
    /// # }
    ///
    /// let table = VariableTable::new(vec![Variable { name: "w".into(), expression: "40".into() }]);
    /// let part = Part::restore(Arc::new(NoBugs), Vec::new(), 0, NameCounters::new(), table)?;
    /// assert_eq!(part.variable_values().get("w").map(|v| v.value), Some(40.0));
    /// # Ok::<(), VariableRefusal>(())
    /// ```
    pub fn restore(
        sink: Arc<dyn BugSink>,
        features: Vec<Feature>,
        rollback: usize,
        counters: NameCounters,
        variables: VariableTable,
    ) -> Result<Part, VariableRefusal> {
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
        let values = variables.evaluate().map_err(VariableRefusal::Table)?;
        let mut features = features;
        for (at, feature) in driven_features(|at| &features[at], features.len(), &values)? {
            features[at] = feature;
        }
        let states = vec![None; features.len()];
        Ok(Part {
            features: Arc::new(features),
            rollback,
            counters,
            states: Arc::new(states),
            variables: Arc::new(PartVariables {
                table: variables,
                values,
            }),
            ..Part::new(sink)
        })
    }

    /// The table of variables, in the order the user gave it.
    pub fn variables(&self) -> &VariableTable {
        &self.variables.table
    }

    /// The values of the variables.
    pub fn variable_values(&self) -> &VariableValues {
        &self.variables.values
    }

    /// Replaces the table of variables by `table` and applies its values, in this order:
    ///
    /// 1. **Check the table:** it is evaluated ([`VariableTable::evaluate`]), which refuses a name no expression can
    ///    hold before any expression takes it.
    /// 2. **Rename:** `renames`, pairs of an old and a new name, are applied at once to every driver and every
    ///    expression of a dimension ([`pm_expression::Expression::renamed`]), in the features and in the sketches of
    ///    the computed states; no value changes, and a feature changed only so keeps its state.
    /// 3. **Check deletions:** a variable missing from `table` must be named by no driver or dimension.
    /// 4. **Collect the changes:** every feature, suppressed or not, on either side of the rollback marker, takes the
    ///    values of its drivers and dimensions ([`Feature::driven`]); one whose values do not change is left alone.
    /// 5. **Set the numbers** of the changed features, which solves no sketch and computes nothing.
    /// 6. **Replace** them, dropping the cache from the first changed one.
    ///
    /// A refusal at any step leaves the part as it was. Regenerating is the caller's next step, as after every edit.
    ///
    /// # Parameters
    /// - `table`: the new table, its expressions in the new names.
    /// - `renames`: pairs (old name, new name) of variables renamed from the table before to `table`.
    ///
    /// # Preconditions
    /// Every old name of `renames` is a variable of the table before, every new name one of `table`.
    ///
    /// # Errors
    /// [`VariableRefusal::Table`] for a table with errors; [`VariableRefusal::InUse`] for a variable missing from the
    /// table that a driver or a dimension names, the first in the order of the table before;
    /// [`VariableRefusal::Feature`] for the first feature that cannot take its new values ([`Feature::driven`]).
    ///
    /// # Cost
    /// The evaluation of the table and of every driver and driven dimension; a clone of every changed feature, and of
    /// the list of features where any changes; where a rename reaches a sketch, O(sketches) per computed state.
    /// Computes no state; counts one revision.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_expression::{Variable, VariableTable};
    /// use pm_features::{BugFile, BugSink, Part, VariableRefusal};
    /// # struct NoBugs;
    /// # impl BugSink for NoBugs {
    /// #     fn write(&self, _file: BugFile) -> pm_errors::BugId {
    /// #         unreachable!("nothing regenerates")
    /// #     }
    /// # }
    ///
    /// let row = |name: &str, expression: &str| Variable { name: name.into(), expression: expression.into() };
    /// let mut part = Part::new(Arc::new(NoBugs));
    /// part.set_variables(VariableTable::new(vec![row("w", "40"), row("h", "w/2")]), &[])?;
    /// assert_eq!(part.variable_values().get("h").map(|v| v.value), Some(20.0));
    /// // A table with an error is refused, and the part keeps its table.
    /// let cycle = VariableTable::new(vec![row("w", "h"), row("h", "w/2")]);
    /// assert!(matches!(part.set_variables(cycle, &[]), Err(VariableRefusal::Table(_))));
    /// assert_eq!(part.variables().rows().len(), 2);
    /// # Ok::<(), VariableRefusal>(())
    /// ```
    pub fn set_variables(&mut self, table: VariableTable, renames: &[(String, String)]) -> Result<(), VariableRefusal> {
        let pairs: Vec<(&str, &str)> = renames.iter().map(|(old, new)| (old.as_str(), new.as_str())).collect();
        for (old, new) in &pairs {
            assert!(
                self.variables.table.rows().iter().any(|row| row.name == *old)
                    && table.rows().iter().any(|row| row.name == *new),
                "a rename names a variable of the table before ({old}) and one of the new table ({new})"
            );
        }
        // A table that evaluates has no reserved name, which an expression could not be renamed to.
        let values = table.evaluate().map_err(VariableRefusal::Table)?;
        let renamed: Vec<Option<Feature>> = self.features.iter().map(|f| f.renamed(&pairs)).collect();
        let current = |at: usize| renamed[at].as_ref().unwrap_or(&self.features[at]);
        for (row, variable) in self.variables.table.rows().iter().enumerate() {
            if values.get(&variable.name).is_some() {
                continue;
            }
            let users: Vec<Name> = (0..self.features.len())
                .map(current)
                .filter(|f| f.variables_named().contains(&variable.name.as_str()))
                .map(|f| f.name().clone())
                .collect();
            if !users.is_empty() {
                return Err(VariableRefusal::InUse { row, users });
            }
        }
        let driven = driven_features(current, self.features.len(), &values)?;
        let renames_in_sketch = renamed.iter().flatten().any(|f| f.edited_sketch().is_some());
        let first = driven.first().map(|(at, _)| *at);
        let mut changed: Vec<Option<Feature>> = renamed;
        for (at, feature) in driven {
            changed[at] = Some(feature);
        }
        if changed.iter().any(Option::is_some) {
            let features = Arc::make_mut(&mut self.features);
            for (at, feature) in changed.into_iter().enumerate() {
                if let Some(feature) = feature {
                    features[at] = feature;
                }
            }
        }
        self.variables = Arc::new(PartVariables { table, values });
        if let Some(first) = first {
            self.defer_optimizations(first);
            self.drop_cache(first);
        }
        if renames_in_sketch {
            let mut in_states = Vec::new();
            for state in Arc::make_mut(&mut self.states).iter_mut().flatten() {
                state.rename_variables(&pairs, &mut in_states);
            }
        }
        self.revision += 1;
        Ok(())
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

    /// Turns the check of the index of names on or off ([`State::set_index_check`]) for the features from `from` on and
    /// leaves these to be computed again with it. For tests: every lookup of a face, an edge or a vertex then relates the
    /// reference to every object of that kind.
    ///
    /// # Preconditions
    /// `from` is at most the number of features, and the feature before it is computed.
    pub fn set_index_check(&mut self, from: usize, on: bool) {
        self.drop_cache(from);
        match from.checked_sub(1) {
            None => self.empty.set_index_check(on),
            Some(before) => Arc::make_mut(&mut self.states)[before]
                .as_mut()
                .expect("the check begins behind a computed feature")
                .set_index_check(on),
        }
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

    /// The sketch `features[at]` edits ([`Feature::edited_sketch`]) as it lies on its input now, with the Faces laid
    /// flat that place it, if it lies on Faces: solved, with its derivations up to date, as the last regeneration left
    /// it; where that did not compute the feature, as it is stored and where the feature places it
    /// ([`Feature::edited_sketch_placed`]).
    ///
    /// # Returns
    /// None if the feature before is not computed.
    ///
    /// # Errors
    /// Those of [`Feature::edited_sketch_placed`].
    ///
    /// # Preconditions
    /// The feature edits a sketch.
    ///
    /// # Cost
    /// A clone of the sketch, and that of [`Feature::edited_sketch_placed`] where it was not computed.
    pub fn edited_sketch_in_place(&self, at: usize) -> Option<Result<PlacedSketch, FeatureError>> {
        let input = self.state_before(at)?;
        let feature = &self.features[at];
        let solved = self.state_after(at).and_then(|state| state.sketch(feature.name()));
        Some(match solved {
            Some(entry) => Ok((entry.sketch.clone(), entry.faces_shared())),
            None => feature.edited_sketch_placed(input),
        })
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
    /// # Preconditions
    /// No feature of the part has the name of `feature`, which was drawn with [`Part::new_feature_name`]; its driven
    /// numbers and dimensions hold the values of their expressions under the variables of the part
    /// ([`Feature::driven`] changes nothing).
    ///
    /// # Cost
    /// O(features) for the name; one evaluation per driver and driven dimension.
    pub fn insert(&mut self, feature: Feature) -> usize {
        assert!(
            self.position(feature.name()).is_none(),
            "the name {} is new in the part",
            feature.name().to_text()
        );
        self.assert_driven(&feature);
        let at = self.rollback;
        Arc::make_mut(&mut self.features).insert(at, feature);
        Arc::make_mut(&mut self.states).insert(at, None);
        self.rollback += 1;
        self.defer_optimizations(at + 1);
        self.changed(at);
        at
    }

    /// Replaces the parameters of `features[at]`; its name stays. Fills a gap: changing a dimension of a feature is
    /// the most frequent edit.
    ///
    /// # Preconditions
    /// `at` is a feature; `feature` has its name and kind; its driven numbers and dimensions hold the values of their
    /// expressions under the variables of the part ([`Feature::driven`] changes nothing).
    ///
    /// # Cost
    /// One evaluation per driver and driven dimension.
    pub fn replace(&mut self, at: usize, feature: Feature) {
        let old = &self.features[at];
        assert!(
            old.name() == feature.name() && old.kind() == feature.kind(),
            "a replacement keeps the name and kind of {}",
            old.name().to_text()
        );
        self.assert_driven(&feature);
        Arc::make_mut(&mut self.features)[at] = feature;
        self.defer_optimizations(at + 1);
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
        self.defer_optimizations(from.min(to));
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
        self.defer_optimizations(at);
        self.changed(at);
    }

    /// Suppresses `features[at]` or brings it back. A suppressed feature acts like a feature that does nothing.
    ///
    /// # Preconditions
    /// `at` is a feature.
    pub fn suppress(&mut self, at: usize, suppressed: bool) {
        if self.features[at].is_suppressed() != suppressed {
            Arc::make_mut(&mut self.features)[at].set_suppressed(suppressed);
            self.defer_optimizations(at + 1);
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
    /// the first feature after it that consumes its name. None if no later feature consumes it.
    /// Suppressed features and those behind the rollback marker consume as the others do: what a
    /// feature consumes follows from its parameters, not from its result.
    ///
    /// # Returns
    /// One entry per feature; an index is always above the index of its entry.
    ///
    /// # Cost
    /// O(features · consumed names · log features): a sorted list of the names of hideable features, searched per
    /// consumed name; one allocation per consumed name.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_features::{
    ///     BasePlane, BugFile, BugSink, EndCondition, ExtrudeExtent, ExtrudeFeature, Feature, Part, PlaneChoice,
    ///     ProfileResult, SketchFeature, ToolOperation,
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
    /// let result = ProfileResult::Solid(ToolOperation::NewBody);
    /// let extrusion = ExtrudeFeature::new(name, vec![region], blind, false, result);
    /// part.insert(Feature::Extrude(extrusion));
    /// // The extrusion at index 1 consumes the sketch at index 0; nothing consumes the extrusion.
    /// assert_eq!(part.consumers(), [Some(1), None]);
    /// ```
    pub fn consumers(&self) -> Vec<Option<usize>> {
        let mut consumers = vec![None; self.features.len()];
        // The hideable features by name, each name once in a part.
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

    /// Checks the precondition of an edit that the driven numbers and dimensions of `feature` hold the values of their
    /// expressions under the variables of the part, the invariant of the part.
    fn assert_driven(&self, feature: &Feature) {
        match feature.driven(&self.variables.values) {
            Ok(None) => {}
            Ok(Some(_)) => panic!(
                "the driven numbers of {} hold the values of their expressions",
                feature.name().to_text()
            ),
            Err(refusal) => panic!(
                "the drivers of {} have values of their numbers, got {refusal:?}",
                feature.name().to_text()
            ),
        }
    }

    /// True if both parts are one version of a part: the same features, computed states, rollback marker, counters,
    /// variables and looks, shared by clones that nothing has changed since. Parts that only hold equal contents are
    /// not one version. An edit of the one then gives what the same edit of the other gives.
    ///
    /// # Cost
    /// A comparison of pointers and of the counters.
    ///
    /// # Examples
    /// ```
    /// use std::sync::Arc;
    ///
    /// use pm_features::{BugFile, BugSink, Part};
    /// # struct NoBugs;
    /// # impl BugSink for NoBugs {
    /// #     fn write(&self, _file: BugFile) -> pm_errors::BugId {
    /// #         unreachable!("nothing regenerates")
    /// #     }
    /// # }
    ///
    /// let part = Part::new(Arc::new(NoBugs));
    /// assert!(part.same_version(&part.clone()));
    /// assert!(!part.same_version(&Part::new(Arc::new(NoBugs))), "two parts, both empty");
    /// ```
    pub fn same_version(&self, other: &Part) -> bool {
        Arc::ptr_eq(&self.features, &other.features)
            && Arc::ptr_eq(&self.states, &other.states)
            && self.rollback == other.rollback
            && self.counters == other.counters
            && Arc::ptr_eq(&self.variables, &other.variables)
            && Arc::ptr_eq(&self.appearance, &other.appearance)
    }

    /// History edits can change the material domain without changing a
    /// referenced name. Invalidate downstream studies before resolving
    /// references or meshing. Rollback and cache rebuilds leave them intact.
    fn defer_optimizations(&mut self, from: usize) {
        let Some(offset) = self.features[from..]
            .iter()
            .position(|f| matches!(f, Feature::OptimizeTopology(_)))
        else {
            return;
        };
        for feature in &mut Arc::make_mut(&mut self.features)[from + offset..] {
            if let Feature::OptimizeTopology(study) = feature {
                study.defer();
            }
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
        self.regenerate_with(from, None)
    }

    /// As in [`Self::regenerate`], offering the first feature a matching partial solve.
    fn regenerate_with(&mut self, from: usize, mut solve: Option<OptimizationRun>) -> Result<(), FeatureFailure> {
        let mut input = self.start(from).clone();
        let mut inputs = self.inputs_before(from);
        self.drop_cache(from);
        let mut kept = None;
        for at in from..self.rollback {
            let run = self.run(at, &input, &inputs, kept.as_ref(), solve.take())?;
            let state = run.state;
            kept = run.kept;
            self.refresh(at, &input, &state, run.refreshed);
            Arc::make_mut(&mut self.states)[at] = Some(state.clone());
            inputs.push(std::mem::replace(&mut input, state));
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
        let mut inputs = self.inputs_before(from);
        let mut kept = None;
        for at in from..self.rollback {
            let run = self.run(at, &input, &inputs, kept.as_ref(), None)?;
            let state = run.state;
            kept = run.kept;
            inputs.push(std::mem::replace(&mut input, state));
        }
        Ok(input)
    }

    /// True if an arena of the current state has used more than [`ID_REBUILD_THRESHOLD`] IDs: then the part should
    /// be rebuilt into a new family ([`Part::rebuild`]). Every regeneration uses IDs, also a discarded preview, and a
    /// family never assigns an ID twice. The part only says that a rebuild is due; the session decides when it runs
    /// and swaps the rebuilt clone in if [`Part::revision`] has not changed since it started.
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
    /// same results again. Thanks to determinism the model and its names come out the same.
    ///
    /// # Errors
    /// The failure of the first feature that failed.
    pub fn rebuild(&mut self) -> Result<(), FeatureFailure> {
        let checks_index = self.empty.checks_index();
        self.empty = State::empty();
        self.empty.set_index_check(checks_index);
        let level = std::mem::replace(&mut self.trace_level, TraceLevel::Off);
        let result = self.regenerate(0);
        self.trace_level = level;
        result
    }

    /// Regenerates what the last change left uncomputed up to the rollback marker ([`Part::regenerate`] from the first
    /// uncomputed feature), and rebuilds the part into a new family when its IDs run out ([`Part::needs_rebuild`],
    /// [`Part::rebuild`]). What a holder of a part calls after every change of it.
    ///
    /// # Errors
    /// The failure of the first feature that failed, of the rebuild where one ran.
    ///
    /// # Cost
    /// The features from the first uncomputed one to the rollback marker; a rebuild regenerates every feature.
    pub fn update(&mut self) -> Result<(), FeatureFailure> {
        self.update_with_optimization(None)
    }

    /// Updates the part, resuming a partial solve if it belongs to the first uncomputed
    /// feature and its resolved study and input World still agree.
    ///
    /// # Preconditions
    /// None. A stale run is discarded.
    ///
    /// # Errors
    /// As for [`Self::update`].
    ///
    /// # Cost
    /// As for [`Self::update`], less the steps already solved.
    pub fn update_with_optimization(&mut self, solve: Option<OptimizationRun>) -> Result<(), FeatureFailure> {
        let failure = self
            .first_uncomputed()
            .map_or(Ok(()), |from| self.regenerate_with(from, solve));
        if self.needs_rebuild() {
            return self.rebuild();
        }
        failure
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

    /// The input of every feature before `from`, in their order: what a regeneration from `from` hands each feature,
    /// so that a Geometry pattern builds the tools of its seed features in their own input.
    ///
    /// # Preconditions
    /// The feature before `from` is computed, and with it every feature before it.
    ///
    /// # Cost
    /// A clone of a state per feature before `from`, each O(1) in the world and O(sketches, planes, threads) pointers.
    fn inputs_before(&self, from: usize) -> Vec<State> {
        (0..from)
            .map(|at| {
                self.state_before(at)
                    .expect("the features before a computed feature are computed")
                    .clone()
            })
            .collect()
    }

    /// Drops the cache from `at` on, without counting a revision: regenerating changes no feature.
    fn drop_cache(&mut self, at: usize) {
        let states = Arc::make_mut(&mut self.states);
        for state in states.iter_mut().skip(at) {
            *state = None;
        }
    }

    /// Replaces the references of `features[at]` by those its regeneration on `input` refreshed, per reference one or
    /// none, and the names its sketch knows what it takes from outside by that have changed as those of the references
    /// have ([`Sketch::refreshed`]): `state` is the state after the feature, which holds the sketch as it is now.
    fn refresh(&mut self, at: usize, input: &State, state: &State, refreshed: Vec<Option<Reference>>) {
        let feature = &self.features[at];
        let sketch = feature
            .edited_sketch()
            .zip(state.sketch(feature.name()))
            .and_then(|(stored, entry)| {
                stored.refreshed(&entry.sketch, |had, now| {
                    had.relate(now, input).relation == Relation::Same && had.has_links_of(now)
                })
            });
        if let Some(sketch) = sketch {
            Arc::make_mut(&mut self.features)[at].set_edited_sketch(Arc::new(sketch));
        }
        if matches!(self.features[at], Feature::OptimizeTopology(_))
            && !self.features[at].is_suppressed()
            && let Feature::OptimizeTopology(study) = &mut Arc::make_mut(&mut self.features)[at]
        {
            if let Some(report) = state.optimization().filter(|r| &r.feature == study.header().name()) {
                study.set_checkpoint(report.solution.checkpoint.clone());
            } else {
                study.defer();
            }
        }
        if refreshed.iter().all(Option::is_none) {
            return;
        }
        let feature = &mut Arc::make_mut(&mut self.features)[at];
        for (i, reference) in refreshed.into_iter().enumerate() {
            if let Some(reference) = reference {
                feature.set_reference(i, reference);
            }
        }
    }

    /// Runs `features[at]` on `input` inside the boundary and the trace (see [`Part::regenerate`]); `inputs` are the
    /// inputs of the features before it, in their order, and `kept` is what the feature run before it kept, none for
    /// the first one ([`Regeneration::following`]).
    fn run(
        &self,
        at: usize,
        input: &State,
        inputs: &[State],
        kept: Option<&Arc<Scope>>,
        solve: Option<OptimizationRun>,
    ) -> Result<Regenerated, FeatureFailure> {
        let feature = &self.features[at];
        if feature.is_suppressed() {
            return Ok(Regenerated {
                state: input.clone(),
                refreshed: vec![None; feature.references().len()],
                kept: kept.cloned(),
            });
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
                    let mut ctx = Regeneration::new(feature, input, &self.features[..at], inputs, &operation)
                        .following(kept.map(Arc::as_ref));
                    match (feature, solve) {
                        (Feature::OptimizeTopology(study), Some(run)) => study.resume(&mut ctx, Some(run))?,
                        _ => feature.regenerate(&mut ctx)?,
                    }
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
            variables: self.variables.table.clone(),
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
