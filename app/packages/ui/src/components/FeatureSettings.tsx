// The feature settings: the page of the feature being edited, or the page of the open sketch, or the page of a value a
// command of the sketch asks for (e.g. the distance of Offset Entities), or a hint when none is open.
import type { FeatureDraft } from '@purrametric/store';
import { named, shownAnswer, sketchStatus } from '@purrametric/store';

import { commandById } from '../commands/registry';
import { useAppState, useNameText, useTranslate, useUi, useUiContext } from '../context';
import { changeDraft, draftComplete } from '../features/pages';
import { withFeature } from '../features/registry';
import { errorText, requestErrorText } from '../i18n/errors';
import { formatNumber, listText } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import type { DimensionEditing } from '../ui-store';
import { CONSTRAINT_KINDS } from '../modes/sketch/constraints';
import { existingOffsetDraft, isDimension, OFFSET_PAGE } from '../modes/sketch/dimensions';
import { constrainedNames } from '../modes/sketch/sketch-model';
import { DRAWING_TOOLS } from '../modes/sketch/tool-registry';
import { CheckField, Section } from '../features/fields';
import { useValueEntry } from './DimensionEditor';
import { useCommandContext } from './use-commands';

interface HeaderProps {
  readonly icon: IconName;
  readonly title: string;
  readonly ok: { readonly enabled: boolean; readonly run: () => void; readonly label: string };
  readonly cancel: { readonly run: () => void; readonly label: string };
}

function Header({ icon, title, ok, cancel }: HeaderProps) {
  return (
    <div className="pm-top">
      <div className="pm-head">
        <span className="pm-head-icon">
          <Icon name={icon} />
        </span>
        <span className="pm-title">{title}</span>
      </div>
      <div className="pm-actions">
        <button className="pm-ok" title={ok.label} aria-label={ok.label} disabled={!ok.enabled} onClick={ok.run}>
          <Icon name="ok" />
        </button>
        <button className="pm-cancel" title={cancel.label} aria-label={cancel.label} onClick={cancel.run}>
          <Icon name="cancel" />
        </button>
      </div>
    </div>
  );
}

/**
 * The error of the preview the page shows: the kernel refused it, or the previewed feature failed. It stays while the
 * next preview is pending, like the preview itself.
 */
function useDraftError(draft: FeatureDraft): string | null {
  const nameText = useNameText();
  const locale = useUi((state) => state.locale);
  const answer = shownAnswer(draft.preview);
  if (answer?.status === 'refused') {
    return requestErrorText(locale, answer.error, nameText);
  }
  if (answer?.status === 'shown' && answer.feature?.status.type === 'failed') {
    return errorText(locale, answer.feature.status.error, nameText);
  }
  return null;
}

function ErrorBox({ text }: { readonly text: string }) {
  return (
    <div className="pm-error" role="alert">
      <Icon name="error" />
      <span>{text}</span>
    </div>
  );
}

function FeaturePage({ draft }: { readonly draft: FeatureDraft }) {
  const t = useTranslate();
  const nameText = useNameText();
  const { app } = useUiContext();
  const error = useDraftError(draft);
  return withFeature(draft.spec, (module, spec) => (
    <>
      <Header
        icon={module.icon}
        title={draft.target === null ? t(module.label) : nameText(draft.target)}
        ok={{ enabled: draftComplete(draft), run: () => void app.actions.commitFeature(), label: t('common.ok') }}
        cancel={{ run: () => void app.actions.cancelFeature(), label: t('common.cancel') }}
      />
      {error && <ErrorBox text={error} />}
      <module.Page
        spec={spec}
        awaiting={draft.awaiting}
        change={(next, awaiting) => changeDraft(app, next, awaiting)}
      />
    </>
  ));
}

function SketchPage() {
  const t = useTranslate();
  const nameText = useNameText();
  const context = useCommandContext();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const { state, uiState } = context;
  const sketch = state.sketch;
  if (!sketch) {
    return null;
  }
  const status = sketchStatus(sketch);
  const tool = uiState.sketchTool;
  const selected = new Set(state.selection);
  const derivationsOfSelection = sketch.derivations.filter(
    (derivation) =>
      selected.has(derivation.name) ||
      sketch.entities.some((entity) => entity.derivation === derivation.name && selected.has(entity.name)) ||
      sketch.points.some((point) => point.derivation === derivation.name && selected.has(point.name)),
  );
  const constraintsOfSelection = sketch.constraints.filter(
    (constraint) =>
      selected.has(constraint.name) || constrainedNames(constraint.constraint).some((name) => selected.has(name)),
  );
  const applicable = CONSTRAINT_KINDS.map((kind) => commandById(`constraint.${kind}`)).filter((command) =>
    command.enabled(context),
  );
  return (
    <>
      <Header
        icon="sketch"
        title={nameText(sketch.feature)}
        ok={{ enabled: true, run: () => void app.actions.finishSketch(), label: t('command.finishSketch') }}
        cancel={{ run: () => void app.actions.cancelSketch(), label: t('command.cancelSketch') }}
      />
      <Section title="sketch.status" icon="sketch">
        <div className={`pm-note status-${status}`}>{t(`sketch.status.${status}`)}</div>
        {status === 'over' && (
          <div className="pm-note">
            {t('sketch.conflicting', { constraints: listText(locale, sketch.conflicting.map(nameText)) })}
          </div>
        )}
      </Section>
      <Section title={`tool.${tool}`} icon={commandById(`tool.${tool}`).icon}>
        <div className="pm-note">{t(`hint.tool.${tool}`)}</div>
        {DRAWING_TOOLS.has(tool) && (
          <CheckField
            label="command.construction"
            checked={uiState.construction}
            change={(construction) => ui.setState({ construction })}
          />
        )}
      </Section>
      {state.selection.length > 0 && (
        <Section title="sketch.selection" icon="select">
          <ul className="pm-list">
            {state.selection.map((name) => (
              <li key={name}>{nameText(name)}</li>
            ))}
          </ul>
          {applicable.length > 0 && (
            <div className="pm-buttons">
              {applicable.map((command) => (
                <button key={command.id} className="pm-btn" onClick={() => command.run(context)}>
                  <Icon name={command.icon} />
                  {t(command.label)}
                </button>
              ))}
            </div>
          )}
        </Section>
      )}
      {derivationsOfSelection.length > 0 && (
        <Section title="sketch.derivations" icon="convert">
          <ul className="pm-list">
            {derivationsOfSelection.map((derivation) => {
              const offset = existingOffsetDraft(derivation);
              return (
                <li key={derivation.name}>
                  <span>
                    {nameText(derivation.name)}
                    {derivation.kind.type === 'offset' && (
                      <span className="pm-li-value">
                        {t('sketch.offsetDistance', { distance: formatNumber(locale, derivation.kind.distance) })}
                      </span>
                    )}
                  </span>
                  {offset && (
                    <button
                      className="pm-li-btn"
                      title={t('sketch.editOffset')}
                      aria-label={t('sketch.editOffset')}
                      onClick={() => ui.setState({ dimension: { draft: offset, place: OFFSET_PAGE } })}
                    >
                      <Icon name="edit" />
                    </button>
                  )}
                </li>
              );
            })}
          </ul>
        </Section>
      )}
      {constraintsOfSelection.length > 0 && (
        <Section title="sketch.constraints" icon="horizontal">
          <ul className="pm-list">
            {constraintsOfSelection.map((constraint) => (
              <li key={constraint.name}>
                <span>
                  {t(isDimension(constraint.constraint) ? 'sketch.dimensionNamed' : 'sketch.relationNamed', {
                    name: nameText(constraint.name),
                  })}
                </span>
                <button
                  className="pm-x"
                  title={t('sketch.removeConstraint')}
                  aria-label={t('sketch.removeConstraint')}
                  onClick={() =>
                    void app.actions.editSketch([{ type: 'removeConstraint', constraint: named(constraint.name) }])
                  }
                >
                  {t('pm.removeSymbol')}
                </button>
              </li>
            ))}
          </ul>
        </Section>
      )}
    </>
  );
}

/**
 * The page of a value a command of the open sketch asks for, under the command: the sketch previews every valid value
 * as it is typed; OK applies it, as Enter in the field does; Cancel and Escape drop it. A value with a side offers to
 * reverse it.
 */
function ValuePage({ editing, command }: { readonly editing: DimensionEditing; readonly command: string }) {
  const t = useTranslate();
  const nameText = useNameText();
  const locale = useUi((state) => state.locale);
  const entry = useValueEntry(editing, true);
  const asking = commandById(command);
  return (
    <>
      <Header
        icon={asking.icon}
        title={t(asking.label)}
        ok={{ enabled: entry.batch !== null && entry.refused === null, run: entry.commit, label: t('common.ok') }}
        cancel={{ run: entry.close, label: t('common.cancel') }}
      />
      {entry.refused && <ErrorBox text={requestErrorText(locale, entry.refused, nameText)} />}
      <Section title="pm.parameters" icon={asking.icon}>
        <label className="pm-row">
          <span className="pm-label">{entry.title}</span>
          <span className="pm-field">
            <input
              autoFocus
              className={`pm-input${entry.batch ? '' : ' invalid'}`}
              inputMode="decimal"
              value={entry.text}
              onChange={(event) => entry.setText(event.target.value)}
              onKeyDown={(event) => {
                if (event.key === 'Enter') {
                  entry.commit();
                } else if (event.key === 'Escape') {
                  entry.close();
                }
              }}
            />
          </span>
        </label>
        {entry.signed && <CheckField label="pm.reverse" checked={entry.reversed} change={entry.setReversed} />}
      </Section>
    </>
  );
}

/** The page of the open sketch, or of the value a command of it asks for. */
function SketchColumn() {
  const editing = useUi((state) => state.dimension);
  if (editing?.place.kind !== 'page') {
    return <SketchPage />;
  }
  // A new page for every value, so that its text starts with the value of the draft.
  return <ValuePage key={JSON.stringify(editing.draft)} editing={editing} command={editing.place.command} />;
}

/** The feature settings. */
export function FeatureSettings() {
  const t = useTranslate();
  const mode = useAppState((state) => state.mode);
  return (
    <div className="pm">
      {mode.kind === 'editFeature' && <FeaturePage draft={mode.draft} />}
      {mode.kind === 'sketch' && <SketchColumn />}
      {mode.kind === 'model' && <div className="pm-empty">{t('pm.empty')}</div>}
    </div>
  );
}
