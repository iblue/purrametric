// The optimization page. A run is explicit. Editing an input discards its solution.
// Until the solved preview is accepted the study and its solid belong only to the draft.

import { useState } from 'react';
import { type FeatureDraft, shownAnswer } from '@purrametric/store';

import { command, entriesTaken, hasSolid, inModel } from '../../commands/command';
import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { Icon } from '../../icons';
import { type FeatureModule, fullPreview, noNumbers, ON_FEATURES_TAB, openPage } from '../feature-module';
import { Fixtures, Limits, Loads, Regions, Shapes } from './constraints';
import { complete, newOptimization } from './definition';
import { GuideKey, useGuides } from './guides';
import type { Editor } from './inputs';
import { Progress, Results } from './results';
import { fields, hiddenBodies } from './selection';
import { MaterialEditor, Setup } from './setup';
import { type Section, StudyTree, useGroups } from './tree';

function Page(props: Editor) {
  const draft = useAppState((state) => (state.mode.kind === 'editFeature' ? state.mode.draft : null));
  return draft && <StudyPage {...props} draft={draft} />;
}

function StudyPage({ draft, ...editor }: Editor & { readonly draft: FeatureDraft }) {
  const { spec } = editor;
  const { app, ui } = useUiContext();
  const t = useTranslate();
  const groups = useGroups(spec);
  const section = useUi((state) => state.featureSection ?? 'setup');
  const ready = useUi(entriesTaken);
  const existing = useAppState((state) => state.part?.features.find((f) => f.name === draft.target));
  const replacesResult = !!existing?.optimization || !!existing?.optimizationCages;
  const { preview } = draft;
  const answer = shownAnswer(preview);
  const shown = answer?.status === 'shown' && draft.spec === draft.accepted ? answer.feature : null;
  const result = shown?.optimization;
  const editing = !result || draft.compared;
  const steps = preview.status === 'shown' && !editing ? preview.cageSteps : undefined;
  const [step, setStep] = useState<number | null>(null);
  const review = step !== null ? steps?.[step] : undefined;
  const { guides, error } = useGuides(spec, draft, review);
  const run = async () => {
    setStep(null);
    ui.setState({ activeField: null, featureSection: '' });
    app.actions.setCompared(false);
    await app.actions.runOptimization();
    const { mode, documentNumber } = app.store.getState();
    if (mode.kind !== 'editFeature' || mode.draft.spec !== spec || mode.draft.preview.status !== 'shown') return;
    const feature = mode.draft.preview.feature;
    if (feature?.optimization) {
      ui.setState({
        faceAnalysis: 'structural',
        structuralPlot: { document: documentNumber, feature: feature.name, quantity: 'stress' },
      });
    }
  };
  const page = (id: Section) => {
    switch (id) {
      case 'setup':
        return <Setup {...editor} guides={guides} />;
      case 'material':
        return <MaterialEditor {...editor} />;
      case 'regions':
        return <Regions {...editor} />;
      case 'shapes':
        return <Shapes {...editor} />;
      case 'fixtures':
        return <Fixtures {...editor} />;
      case 'loads':
        return <Loads {...editor} />;
      case 'limits':
        return <Limits {...editor} />;
    }
  };
  const incomplete = groups.find((group) => group.missing);
  return (
    <div className="opt-study">
      {preview.status === 'pending' && preview.optimization ? (
        <Progress pending={preview} />
      ) : (
        <>
          {result && (
            <>
              {steps && (
                <div className="opt-review">
                  <label className="opt-auto">
                    <input
                      type="checkbox"
                      checked={!!review}
                      onChange={(e) => setStep(e.target.checked ? steps.length - 1 : null)}
                    />
                    {t('opt.showCage')}
                  </label>
                  {review && step !== null && (
                    <>
                      <span>
                        {t('opt.cageStep', { current: step + 1, total: steps.length, count: review.net.points.length })}
                      </span>
                      {steps.length > 1 && (
                        <input
                          type="range"
                          min={0}
                          max={steps.length - 1}
                          value={step}
                          onChange={(e) => setStep(e.target.valueAsNumber)}
                          aria-label={t('opt.cageReview')}
                        />
                      )}
                      <span className="pm-note">
                        {step === steps.length - 1 ? t('opt.finalNet') : t('opt.trialNet')}
                      </span>
                    </>
                  )}
                </div>
              )}
              {!editing && <Results report={result} feature={shown.name} voxels={guides?.dimensions} />}
              <button
                type="button"
                className="pm-btn opt-compare"
                onClick={() => {
                  ui.setState({ featureSection: 'setup', activeField: null });
                  app.actions.setCompared(!draft.compared);
                }}
              >
                <Icon name={editing ? 'subd' : 'edit'} />
                {t(editing ? 'opt.showResult' : 'opt.editInputs')}
              </button>
            </>
          )}
          {editing && (
            <>
              <header className="opt-launch">
                <button
                  type="button"
                  className="opt-run"
                  disabled={!ready || !complete(spec) || !!result || !!error}
                  onClick={() => void run()}
                >
                  <Icon name="continue" />
                  {t('opt.run')}
                </button>
                {!result && (
                  <button
                    type="button"
                    className="pm-btn opt-save"
                    disabled={!ready}
                    onClick={() => void app.actions.commitFeature('setup')}
                  >
                    <Icon name="save" />
                    {t(replacesResult ? 'opt.replaceWithSetup' : 'opt.saveSetup')}
                  </button>
                )}
                {existing?.optimizationCages?.edited && !result && (
                  <span className="pm-note">{t('opt.replacesEdit')}</span>
                )}
                {error ? (
                  <div className="pm-error" role="alert">
                    {error}
                  </div>
                ) : incomplete ? (
                  <span className="pm-note">{t('opt.required', { section: t(`opt.${incomplete.id}`) })}</span>
                ) : null}
                {guides && <GuideKey guides={guides} />}
              </header>
              {groups.map(({ id, summary, icon, items, missing }) => {
                const open = section === id;
                const title = t(`opt.${id}`);
                const first = items.find((item) => item.field !== undefined)?.field ?? null;
                return (
                  <section key={id} className={open ? 'pm-sec' : 'pm-sec collapsed'} aria-label={title}>
                    <button
                      type="button"
                      className="pm-sec-head"
                      aria-expanded={open}
                      onClick={() => {
                        ui.setState({ featureSection: open ? '' : id, activeField: open ? null : first });
                      }}
                    >
                      <span className="pm-sec-icon">
                        <Icon name={icon} />
                      </span>
                      <span>{title}</span>
                      <span className={missing ? 'opt-summary missing' : 'opt-summary'} title={summary}>
                        {summary}
                      </span>
                    </button>
                    <div className="pm-sec-body">{page(id)}</div>
                  </section>
                );
              })}
            </>
          )}
        </>
      )}
    </div>
  );
}

/** Registry entry for the study, its explicit solve and the editable groups under its result. */
export const OPTIMIZE_TOPOLOGY_FEATURE: FeatureModule<'optimizeTopology'> = {
  kind: 'optimizeTopology',
  icon: 'optimizeTopology',
  label: 'token.OptimizeTopology',
  numbers: noNumbers,
  fields,
  hiddenBodies,
  previewable: () => false,
  requiresResult: true,
  previewModes: false,
  kernelDecides: false,
  focus: null,
  complete,
  Page,
  TreeDetails: StudyTree,
  measures: null,
  markers: null,
  manipulator: null,
  commands: [
    command({
      id: 'optimizeTopology',
      icon: 'optimizeTopology',
      label: 'token.OptimizeTopology',
      tip: 'tip.optimizeTopology',
      enabled: (context) => inModel(context) && hasSolid(context.state),
      run: ({ app, ui, state }) => openPage(app, ui, OPTIMIZE_TOPOLOGY_FEATURE, newOptimization(state), null),
    }),
  ],
  defaultPreview: fullPreview,
  toolbar: ['optimizeTopology'],
  group: 'design',
  tabs: ON_FEATURES_TAB,
  treeMenu: ['editSubd'],
  placement: null,
  open: null,
};
