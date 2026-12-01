// Curvature comb: teeth along the selected edges, sketch curves and isolines of selected faces, each as long as the
// curvature where it stands, with the envelope through their tips. A jump of the envelope shows a jump of curvature,
// a dent a change of its sign. The panel holds the settings; asking and drawing are shared with the sketch's comb.
import type { EvaluationQuery } from '@purrametric/store';
import { useMemo } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { changeEvaluateSettings } from '../../ui-store';
import { CheckField, CountField, FactorField, Section } from '../../features/fields';
import { requestErrorMessage } from '../../i18n/errors';
import { COMB_DENSITY, COMB_LINES, type CombSettings, SCALE_LIMITS } from '../../evaluate/settings';
import { MessageText } from '../MessageText';
import { combQuery, useCombDisplay, useCombEvaluation } from './comb-display';
import { EvaluateFrame, SegmentedField, SelectHint } from './EvaluateFrame';

/** The panel of the curvature comb. */
export function CombPanel() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  const viewer = useUi((state) => state.viewer);
  const settings = useUi((state) => state.evaluateSettings.comb);
  const selection = useAppState((state) => state.selection);
  const mode = useAppState((state) => state.mode);
  const part = useAppState((state) => state.part);
  const ready = useAppState((state) => state.connection.status === 'ready');
  const change = (patch: Partial<CombSettings>) => changeEvaluateSettings(ui, 'comb', patch);
  // Asked again when the part or the preview changes, so that the combs follow the state shown.
  const query = useMemo(
    (): EvaluationQuery<'comb'> | null =>
      !ready || part === null || selection.length === 0
        ? null
        : combQuery(mode, selection, {
            density: settings.density,
            lines: settings.lines,
            directions: settings.directions,
          }),
    [ready, part, selection, mode, settings.density, settings.lines, settings.directions],
  );
  const { evaluation, combs } = useCombEvaluation(query);
  useCombDisplay(viewer, combs, settings);
  return (
    <EvaluateFrame icon="comb" title="command.comb">
      {selection.length === 0 && <SelectHint text="comb.hint" />}
      <Section title="comb.teeth">
        <CountField
          label="comb.density"
          value={settings.density}
          min={COMB_DENSITY.min}
          max={COMB_DENSITY.max}
          change={(density) => change({ density })}
        />
        <FactorField
          label="comb.scale"
          value={settings.scale}
          min={SCALE_LIMITS.min}
          max={SCALE_LIMITS.max}
          change={(scale) => change({ scale })}
        />
        <CheckField label="comb.flip" checked={settings.flipped} change={(flipped) => change({ flipped })} />
        <CheckField label="comb.label" checked={settings.label} change={(label) => change({ label })} />
      </Section>
      <Section title="comb.faces">
        <SegmentedField
          label="comb.directions"
          value={settings.directions}
          options={[
            { value: 'u', label: 'comb.u' },
            { value: 'v', label: 'comb.v' },
            { value: 'both', label: 'comb.both' },
          ]}
          change={(directions) => change({ directions })}
        />
        <CountField
          label="comb.lines"
          value={settings.lines}
          min={COMB_LINES.min}
          max={COMB_LINES.max}
          change={(lines) => change({ lines })}
        />
      </Section>
      {evaluation?.pending === true && <p className="evaluate-hint">{t('comb.pending')}</p>}
      {evaluation?.error && (
        <p className="evaluate-problem" role="alert">
          <MessageText message={requestErrorMessage(locale, evaluation.error, nameOf)} />
        </p>
      )}
    </EvaluateFrame>
  );
}
