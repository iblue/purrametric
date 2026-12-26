//! The results of the last previews of a session: an edit that is confirmed as it was previewed takes over what the
//! preview computed, and so does a preview the user comes back to.

use std::sync::Arc;

use pm_features::Part;
use pm_protocol::FeatureEdit;

use super::Step;

/// How many results of previews are kept: 4. The one the page shows is confirmed as a rule; three more let the user
/// compare the choices of an option without waiting for each again. Each result holds what the edited feature changed,
/// the rest of the part is shared with the applied one. A choice.
const KEPT_PREVIEWS: usize = 4;

/// The part with an edit applied, regenerated up to the feature the edit is about.
pub(super) struct Preview {
    /// The edit.
    pub edit: FeatureEdit,
    /// The part with the edit and the failure of its regeneration, its rollback marker behind the edited feature.
    pub step: Step,
    /// Where the edit leaves the rollback marker of the part: at least behind the edited feature, unless the feature
    /// lies behind the marker.
    pub marker: usize,
}

impl Preview {
    /// The edit as it is applied: the previewed part with its rollback marker back where the edit leaves it, and the
    /// features between the edited one and the marker computed. What the preview computed stays; a failure of the
    /// preview is that of the edit unless its feature lies behind the marker, where the part does not compute it.
    ///
    /// # Cost
    /// The features behind the edited one up to the marker ([`Part::update`]); O(features) without any.
    pub fn applied(&self) -> Step {
        let Step { mut part, failure } = self.step.clone();
        part.set_rollback(self.marker);
        let failure = failure
            .filter(|failure| failure.feature < self.marker)
            .or_else(|| part.update().err());
        Step { part, failure }
    }
}

/// The last previews of the applied part.
///
/// Invariants: every preview was computed from `over` ([`Part::same_version`]); no two have the same edit; the newest
/// comes last; at most [`KEPT_PREVIEWS`]. Established by [`Previews::keep`].
///
/// # Cost
/// A clone copies a part (O(1)) and a pointer per preview.
#[derive(Clone, Default)]
pub(super) struct Previews {
    over: Option<Part>,
    kept: Vec<Arc<Preview>>,
}

impl Previews {
    /// The preview of `edit` on the part `applied`; none if it was not previewed, was dropped for newer ones, or was
    /// computed from another version of the part.
    ///
    /// # Cost
    /// A comparison of the edit with each kept one.
    pub fn of(&self, applied: &Part, edit: &FeatureEdit) -> Option<&Preview> {
        if !self.over.as_ref().is_some_and(|over| over.same_version(applied)) {
            return None;
        }
        self.kept
            .iter()
            .find(|preview| preview.edit == *edit)
            .map(|preview| &**preview)
    }

    /// Keeps `preview`, computed from the part `applied`. The previews of another version of the part are dropped, and
    /// the oldest one where there are more than [`KEPT_PREVIEWS`].
    ///
    /// # Preconditions
    /// The edit is not kept yet for this part ([`Previews::of`]).
    pub fn keep(&mut self, applied: &Part, preview: Preview) {
        assert!(
            self.of(applied, &preview.edit).is_none(),
            "a preview that is kept is not computed again"
        );
        if !self.over.as_ref().is_some_and(|over| over.same_version(applied)) {
            *self = Previews {
                over: Some(applied.clone()),
                kept: Vec::new(),
            };
        }
        if self.kept.len() == KEPT_PREVIEWS {
            self.kept.remove(0);
        }
        self.kept.push(Arc::new(preview));
    }
}

#[cfg(test)]
mod tests {
    use pm_features::{BugFile, BugSink};
    use pm_protocol::NameId;
    use pm_protocol::feature::{BasePlane, FeatureSpec, PlaneChoice, PlaneDefinition};

    use super::super::{RegenerationScope, Session, SessionConfig, SessionState};
    use super::*;

    struct NoBugs;

    impl BugSink for NoBugs {
        fn write(&self, file: BugFile) -> pm_errors::BugId {
            panic!("a bug in the feature {}", file.feature)
        }
    }

    /// The state of a session with an empty part.
    fn session() -> SessionState {
        Session::new(SessionConfig::new(Arc::new(NoBugs))).state
    }

    fn plane(base: PlaneChoice, distance: f64) -> FeatureSpec {
        FeatureSpec::Plane {
            definition: PlaneDefinition::Offset {
                base,
                distance,
                reverse: false,
            },
            flip: false,
        }
    }

    const TOP: PlaneChoice = PlaneChoice::Base { plane: BasePlane::Top };

    /// A new plane at `distance` above Top.
    fn insert(distance: f64) -> FeatureEdit {
        FeatureEdit::Insert {
            spec: plane(TOP, distance),
            expressions: Vec::new(),
        }
    }

    fn preview(session: &mut SessionState, edit: &FeatureEdit) -> Step {
        session.edited(edit, RegenerationScope::EditedFeature).expect("an edit")
    }

    fn confirm(session: &mut SessionState, edit: &FeatureEdit) -> Step {
        session.edited(edit, RegenerationScope::Part).expect("an edit")
    }

    /// The heights of the planes of the state the part shows.
    fn heights(step: &Step) -> Vec<f64> {
        let planes = step.part.current().planes();
        planes.map(|plane| plane.frame.origin().z).collect()
    }

    /// Two planes, the second 5 above the first, which lies 10 above Top; and the name of the first.
    fn two_planes() -> (SessionState, NameId) {
        let mut session = session();
        let step = confirm(&mut session, &insert(10.0));
        let first = session.names.id(step.part.features()[0].name());
        session.push_step(step);
        let above = FeatureEdit::Insert {
            spec: plane(PlaneChoice::On { reference: first }, 5.0),
            expressions: Vec::new(),
        };
        let step = confirm(&mut session, &above);
        assert_eq!(heights(&step), [10.0, 15.0]);
        session.push_step(step);
        (session, first)
    }

    #[test]
    fn a_confirmed_edit_takes_over_what_its_preview_computed() {
        let mut session = session();
        let edit = insert(10.0);
        let previewed = preview(&mut session, &edit);
        let confirmed = confirm(&mut session, &edit);
        assert!(confirmed.part.same_version(&previewed.part));
        assert!(confirmed.failure.is_none());
        assert_eq!(heights(&confirmed), [10.0]);
        let other = confirm(&mut session, &insert(11.0));
        assert!(!other.part.same_version(&previewed.part), "another edit is computed");
        assert_eq!(heights(&other), [11.0]);
    }

    #[test]
    fn a_preview_the_user_comes_back_to_is_taken_over() {
        let mut session = session();
        let first = preview(&mut session, &insert(10.0));
        preview(&mut session, &insert(20.0));
        assert!(preview(&mut session, &insert(10.0)).part.same_version(&first.part));
    }

    #[test]
    fn only_the_last_previews_are_kept() {
        let mut session = session();
        let steps: Vec<Step> = (0..=KEPT_PREVIEWS)
            .map(|i| preview(&mut session, &insert(i as f64)))
            .collect();
        assert_eq!(session.previews.kept.len(), KEPT_PREVIEWS);
        for (i, step) in steps.iter().enumerate().skip(1) {
            let again = confirm(&mut session, &insert(i as f64));
            assert!(again.part.same_version(&step.part), "the preview {i} is kept");
        }
        let first = confirm(&mut session, &insert(0.0));
        assert!(!first.part.same_version(&steps[0].part), "the oldest one is dropped");
    }

    #[test]
    fn a_preview_of_the_part_before_a_change_is_not_taken_over() {
        let mut session = session();
        let edit = insert(10.0);
        preview(&mut session, &edit);
        let step = confirm(&mut session, &insert(20.0));
        session.push_step(step);
        let confirmed = confirm(&mut session, &edit);
        assert_eq!(heights(&confirmed), [20.0, 10.0]);
        preview(&mut session, &edit);
        assert_eq!(session.previews.kept.len(), 1, "that of the part before is dropped");
    }

    #[test]
    fn a_confirmed_edit_of_an_earlier_feature_computes_the_ones_behind_it() {
        let (mut session, first) = two_planes();
        let edit = FeatureEdit::Replace {
            feature: first,
            spec: plane(TOP, 30.0),
            expressions: Vec::new(),
        };
        let previewed = preview(&mut session, &edit);
        assert_eq!((previewed.part.rollback(), heights(&previewed)), (1, vec![30.0]));
        let confirmed = confirm(&mut session, &edit);
        assert_eq!((confirmed.part.rollback(), heights(&confirmed)), (2, vec![30.0, 35.0]));
        assert!(confirmed.failure.is_none());
    }

    #[test]
    fn a_confirmed_edit_behind_the_marker_leaves_the_feature_uncomputed() {
        let (mut session, _) = two_planes();
        let mut step = session.step();
        let second = session.names.id(step.part.features()[1].name());
        step.part.set_rollback(1);
        session.push_step(step);
        let edit = FeatureEdit::Replace {
            feature: second,
            spec: plane(TOP, 7.0),
            expressions: Vec::new(),
        };
        assert_eq!(heights(&preview(&mut session, &edit)), [10.0, 7.0]);
        let confirmed = confirm(&mut session, &edit);
        assert_eq!((confirmed.part.rollback(), heights(&confirmed)), (1, vec![10.0]));
        assert!(confirmed.part.state_after(1).is_none());
    }
}
