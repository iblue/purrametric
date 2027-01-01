//! Incremental optimization previews. The applied part and exact draft are the key.
//! Cancelling a step discards its copy of the design, cancelling a preview drops the run.

use pm_features::optimization::OptimizationRun;
use pm_features::optimization::solver::Section;
use pm_protocol::feature::FeatureSpec;

use super::*;

/// A run belongs to one edit on one revision. It never advances the model's undo history.
#[derive(Clone)]
pub(super) struct Pending {
    applied: Part,
    edit: FeatureEdit,
    run: OptimizationRun,
    complete: bool,
}

impl Pending {
    /// Whether this partial result still belongs to the proposed preview.
    pub(super) fn matches(&self, applied: &Part, edit: &FeatureEdit) -> bool {
        self.applied.same_version(applied) && self.edit == *edit
    }

    /// The matching work, possibly still incomplete.
    pub(super) fn into_run(self) -> OptimizationRun {
        self.run
    }
}

impl SessionState {
    /// The two requests act on an inserted or edited study only.
    fn require_optimization(edit: &FeatureEdit) -> Result<(), Refusal> {
        if !matches!(
            edit,
            FeatureEdit::Insert {
                spec: FeatureSpec::OptimizeTopology { .. },
                ..
            } | FeatureEdit::Replace {
                spec: FeatureSpec::OptimizeTopology { .. },
                ..
            }
        ) {
            return Err(Refusal::BadRequest("expected an optimization feature edit".into()));
        }
        Ok(())
    }

    /// Resolves choices in the same input as a preview. The part stays uncomputed.
    pub(super) fn optimization_guides(&mut self, edit: &FeatureEdit) -> Result<ReplyBody, Refusal> {
        Self::require_optimization(edit)?;
        let (part, _) = self.prepare_edit(&self.step().part, edit, RegenerationScope::EditedFeature)?;
        let at = crate::features::edited_at(&part, edit, &self.names)
            .ok_or_else(|| Refusal::BadRequest("missing optimization feature".into()))?;
        let input = part.state_before(at).ok_or(Refusal::WrongState("InputComputed"))?;
        let (guides, error) = match part.features()[at].optimization_guides(input) {
            Ok(guides) => (guides.map(crate::optimization::guides), None),
            Err(error) => (None, Some(error_view(&error, &mut self.names))),
        };
        Ok(ReplyBody::OptimizationGuides { guides, error })
    }

    /// Computes one step or publishes the ordinary preview when an error or the final step is reached.
    /// The preview path constructs the Body and records failures inside the feature boundary.
    pub(super) fn advance_optimization(
        &mut self,
        edit: &FeatureEdit,
        quality: MeshQuality,
        section: Option<Section>,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        Self::require_optimization(edit)?;
        let applied = self.step().part;
        if self.previews.of(&applied, edit).is_some() {
            self.optimizing = None;
            return self.preview(edit, quality, writer);
        }
        let prior = self.optimizing.take().filter(|p| p.matches(&applied, edit));
        let mut pending = match prior {
            Some(pending) => Arc::unwrap_or_clone(pending),
            None => {
                let (part, _) = self.prepare_edit(&applied, edit, RegenerationScope::EditedFeature)?;
                let Some(at) = crate::features::edited_at(&part, edit, &self.names) else {
                    return Err(Refusal::BadRequest("missing optimization feature".into()));
                };
                let feature = &part.features()[at];
                let Some(input) = part.state_before(at).filter(|_| !feature.is_suppressed()) else {
                    return self.preview(edit, quality, writer);
                };
                let Ok(Some(run)) = feature.start_optimization(input) else {
                    return self.preview(edit, quality, writer);
                };
                Pending {
                    applied,
                    edit: edit.clone(),
                    run,
                    complete: false,
                }
            }
        };
        if !pending.complete
            && let Ok(p) = pending.run.advance()
        {
            pending.complete = p.done;
            let mesh = pending
                .run
                .preview_mesh()
                .map(|m| crate::views::region_mesh(&m.positions, &m.normals, m.triangles.as_flattened(), writer));
            let (stage, net) = crate::optimization::stage(&pending.run);
            let elements = crate::optimization::elements(&pending.run, section, writer);
            self.optimizing = Some(Arc::new(pending));
            return Ok(ReplyBody::OptimizationProgress {
                progress: crate::optimization::progress(p),
                stage,
                net,
                elements,
                mesh,
            });
        }
        self.optimizing = Some(Arc::new(pending));
        self.preview(edit, quality, writer)
    }

    /// Reads the fields on the exact tessellation held by the client. A later feature that
    /// changes the Body invalidates its plot in the main view.
    pub(super) fn optimization_map(
        &mut self,
        view: ViewKind,
        feature: NameId,
        writer: &mut EnvelopeWriter,
    ) -> Result<ReplyBody, Refusal> {
        let (shown, cache) = self.shown(view)?;
        let result = match view {
            ViewKind::Main => {
                let part = self.step().part;
                let at = feature_at(&part, feature, &self.names)?;
                part.state_after(at)
                    .cloned()
                    .ok_or(Refusal::WrongState("InputComputed"))?
            }
            ViewKind::Preview => shown.clone(),
            ViewKind::Base | ViewKind::Reference => return Err(Refusal::Unsupported("Evaluate.View")),
        };
        let report = result
            .optimization()
            .filter(|r| self.names.name(feature) == Some(&r.feature))
            .ok_or(Refusal::WrongState("OptimizationResult"))?;
        if !shown.bodies().contains(&report.body)
            || !shown.world().bodies().same_family(result.world().bodies())
            || shown.world().changed_bodies(result.world()).contains(&report.body)
        {
            return Err(Refusal::WrongState("OptimizationResult"));
        }
        let faces =
            crate::evaluate::optimization_map_view(&shown, cache.held(shown.world()), report, &mut self.names, writer)?;
        Ok(ReplyBody::OptimizationMap { faces })
    }
}
