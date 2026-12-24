// The page of the feature settings while a sketch is open: its status, the hint of the active tool, the selection with
// the relations it allows, the derivations and constraints of the selection, and the commands that close the sketch;
// or the page of a pattern of the sketch, or of a value a command of it asks for (e.g. the distance of Offset
// Entities).
import type { NameId } from '@purrametric/protocol';
import { named, sketchStatus, viewObjects } from '@purrametric/store';

import { commandById } from '../../commands/registry';
import { useValueEntry } from '../../components/DimensionEditor';
import { commandAction, ErrorBox, PageHeader } from '../../components/PageHeader';
import { useCommandContext } from '../../components/use-commands';
import { useNameLabel, useOwnNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { CONTINUITY_OPTIONS } from '../../evaluate/settings';
import { CheckField, ChoiceField, MeasureField, Section, ValueRow, WholeNumberField } from '../../features/fields';
import { requestErrorMessage } from '../../i18n/errors';
import { formatNumber, type MessageKey } from '../../i18n/i18n';
import { Icon } from '../../icons';
import type { DimensionEditing } from '../../ui-store';
import type { ModeConfirmation, ModePageProps } from '../mode';
import { CONSTRAINT_KINDS } from './constraints';
import { existingOffsetDraft, OFFSET_PAGE } from './dimensions';
import { ChamferFields } from './chamfer-fields';
import { editInTurn } from './edit-in-turn';
import { constraintLabel } from './labels';
import { MirrorFields } from './mirror-fields';
import { PatternList, PatternPage } from './pattern-page';
import { patternOnPage } from './pattern-tool';
import { constrainedNames, lookupSketch, previewedFullness, selectedText } from './sketch-model';
import { SelectedTextFields, TextDraftFields } from './text-section';
import { DRAWING_TOOLS } from './tool-registry';
import {
  type BridgeEndOptions,
  MAX_POLYGON_SIDES,
  MAX_SPLINE_DEGREE,
  MIN_POLYGON_SIDES,
  MIN_SPLINE_DEGREE,
} from './tools';

/** The labels of the fields of one end of the bridge. */
interface BridgeEndLabels {
  readonly continuity: MessageKey;
  readonly tension: MessageKey;
  readonly flip: MessageKey;
}

/** The labels of the fields of the first and the second end of the bridge. */
const BRIDGE_END_LABELS: readonly [BridgeEndLabels, BridgeEndLabels] = [
  { continuity: 'sketch.bridgeContinuity1', tension: 'sketch.bridgeTension1', flip: 'sketch.bridgeFlip1' },
  { continuity: 'sketch.bridgeContinuity2', tension: 'sketch.bridgeTension2', flip: 'sketch.bridgeFlip2' },
];

/** Properties of the fields of one end of the bridge. */
interface BridgeEndFieldsProps {
  readonly labels: BridgeEndLabels;
  readonly value: BridgeEndOptions;
  readonly change: (value: BridgeEndOptions) => void;
}

/**
 * The continuity of an end of the bridge, its tension, which only an end of G1 or more has, and whether it leaves a curve
 * it touches inside against the other end.
 */
function BridgeEndFields({ labels, value, change }: BridgeEndFieldsProps) {
  return (
    <>
      <ChoiceField
        label={labels.continuity}
        value={value.continuity}
        options={CONTINUITY_OPTIONS}
        change={(continuity) => change({ ...value, continuity })}
      />
      {value.continuity !== 'G0' && (
        <MeasureField
          label={labels.tension}
          unit="factor"
          value={value.tension}
          change={(tension) => change({ ...value, tension })}
        />
      )}
      <CheckField label={labels.flip} checked={value.flip} change={(flip) => change({ ...value, flip })} />
    </>
  );
}

function SketchPage({ confirmation }: { readonly confirmation: ModeConfirmation }) {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  const ownNameLabel = useOwnNameLabel();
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
  const lookup = lookupSketch(sketch, viewObjects(state.views.Base));
  const text = selectedText(state.selection, lookup);
  const fullness = tool === 'conic' ? previewedFullness(lookup) : null;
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
  // A constraint by its kind and its own name, as the list of the sketch makes its sketch clear: `Tangent Constraint 2`.
  const constraints = new Map(sketch.constraints.map((constraint) => [constraint.name, constraint.constraint]));
  const label = (name: NameId) => {
    const constraint = constraints.get(name);
    return constraint === undefined ? nameLabel(name) : constraintLabel(locale, constraint, ownNameLabel(name));
  };
  const applicable = CONSTRAINT_KINDS.map((kind) => commandById(`constraint.${kind}`)).filter((command) =>
    command.enabled(context),
  );
  return (
    <>
      <PageHeader
        icon="sketch"
        title={nameLabel(sketch.feature)}
        ok={commandAction(context, confirmation.ok)}
        cancel={commandAction(context, confirmation.cancel)}
      />
      <Section title="sketch.status" icon="sketch">
        <div className={`pm-note status-${status}`}>{t(`sketch.status.${status}`)}</div>
      </Section>
      <Section title={`tool.${tool}`} icon={commandById(`tool.${tool}`).icon}>
        <div className="pm-note">{t(`hint.tool.${tool}`)}</div>
        {tool === 'text' && text === null && <TextDraftFields />}
        {tool === 'polygon' && (
          <WholeNumberField
            label="sketch.polygonSides"
            value={uiState.polygonSides}
            min={MIN_POLYGON_SIDES}
            max={MAX_POLYGON_SIDES}
            change={(polygonSides) => ui.setState({ polygonSides })}
          />
        )}
        {tool === 'controlPointSpline' && (
          <WholeNumberField
            label="sketch.splineDegree"
            value={uiState.splineDegree}
            min={MIN_SPLINE_DEGREE}
            max={MAX_SPLINE_DEGREE}
            change={(splineDegree) => ui.setState({ splineDegree })}
          />
        )}
        {fullness !== null && <ValueRow label="constraint.rho" value={formatNumber(locale, fullness)} />}
        {tool === 'fillet' && (
          <MeasureField
            label="sketch.filletRadius"
            unit="length"
            value={uiState.filletRadius}
            change={(filletRadius) => ui.setState({ filletRadius })}
          />
        )}
        {tool === 'chamfer' && <ChamferFields />}
        {tool === 'mirror' && <MirrorFields lookup={lookup} selection={state.selection} />}
        {tool === 'bridge' && (
          <>
            <BridgeEndFields
              labels={BRIDGE_END_LABELS[0]}
              value={uiState.bridgeEnds[0]}
              change={(end) => ui.setState({ bridgeEnds: [end, uiState.bridgeEnds[1]] })}
            />
            <BridgeEndFields
              labels={BRIDGE_END_LABELS[1]}
              value={uiState.bridgeEnds[1]}
              change={(end) => ui.setState({ bridgeEnds: [uiState.bridgeEnds[0], end] })}
            />
          </>
        )}
        {DRAWING_TOOLS.has(tool) && (
          <CheckField
            label="command.construction"
            checked={uiState.construction}
            change={(construction) => ui.setState({ construction })}
          />
        )}
      </Section>
      {text !== null && (
        <Section title="tool.text" icon="sketchText">
          <SelectedTextFields key={text.name} text={text} />
        </Section>
      )}
      <Section title="sketch.snapSection" icon="grid">
        <div className="pm-note">{t('sketch.snapHint')}</div>
        <CheckField
          label="sketch.grid"
          checked={uiState.gridShown}
          change={(gridShown) => ui.setState({ gridShown })}
        />
        <CheckField
          label="sketch.gridSnap"
          checked={uiState.gridSnap}
          change={(gridSnap) => ui.setState({ gridSnap })}
        />
        <CheckField
          label="sketch.angleRaster"
          checked={uiState.angleRaster}
          change={(angleRaster) => ui.setState({ angleRaster })}
        />
      </Section>
      {state.selection.length > 0 && (
        <Section title="sketch.selection" icon="select">
          <ul className="pm-list">
            {state.selection.map((name) => (
              <li key={name}>{label(name)}</li>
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
                    {nameLabel(derivation.name)}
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
      <PatternList sketch={sketch} selection={state.selection} />
      {constraintsOfSelection.length > 0 && (
        <Section title="sketch.constraints" icon="horizontal">
          <ul className="pm-list">
            {constraintsOfSelection.map((constraint) => (
              <li
                key={constraint.name}
                onPointerEnter={() => app.actions.setHover(constraint.name)}
                onPointerLeave={() => app.actions.setHover(null)}
              >
                <span>{label(constraint.name)}</span>
                <button
                  className="pm-x"
                  title={t('sketch.removeConstraint')}
                  aria-label={t('sketch.removeConstraint')}
                  onClick={() => {
                    // The row under the pointer goes, and with it the hover it set.
                    app.actions.setHover(null);
                    editInTurn(app, ui, [{ type: 'removeConstraint', constraint: named(constraint.name) }]);
                  }}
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
  const nameLabel = useNameLabel();
  const locale = useUi((state) => state.locale);
  const entry = useValueEntry(editing, true);
  const asking = commandById(command);
  return (
    <>
      <PageHeader
        icon={asking.icon}
        title={t(asking.label)}
        ok={{
          enabled: entry.batch !== null && entry.refused === null,
          run: entry.commit,
          label: t('common.ok'),
          icon: 'ok',
        }}
        cancel={{ enabled: true, run: entry.close, label: t('common.cancel'), icon: 'cancel' }}
      />
      {entry.refused && <ErrorBox message={requestErrorMessage(locale, entry.refused, nameLabel)} />}
      <Section title="pm.parameters" icon={asking.icon}>
        <label className="pm-row">
          <span className="pm-label">{entry.title}</span>
          <span className="pm-field">
            <input {...entry.input} className={`pm-input${entry.batch ? '' : ' invalid'}`} />
          </span>
        </label>
        {entry.signed && <CheckField label="pm.reverse" checked={entry.reversed} change={entry.setReversed} />}
      </Section>
    </>
  );
}

/** The page of the open sketch, or of the pattern or the value a command of it asks for. */
export function SketchColumn({ confirmation }: ModePageProps) {
  const editing = useUi((state) => state.dimension);
  const pattern = useUi(patternOnPage);
  if (confirmation === null) {
    return null;
  }
  if (pattern !== null) {
    return <PatternPage draft={pattern} />;
  }
  if (editing?.place.kind !== 'page') {
    return <SketchPage confirmation={confirmation} />;
  }
  // A new page for every value, so that its text starts with the value of the draft.
  return <ValuePage key={JSON.stringify(editing.draft)} editing={editing} command={editing.place.command} />;
}
