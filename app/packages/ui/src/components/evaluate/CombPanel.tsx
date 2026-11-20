// Curvature comb: teeth along the selected edges, sketch curves and isolines of selected faces, each as long as the
// curvature where it stands, with the envelope through their tips. A jump of the envelope shows a jump of curvature,
// a dent a change of its sign. The kernel samples the curves; the panel scales the teeth to the view.
import type { CombView, Revived } from '@purrametric/protocol';
import { type EvaluationQuery } from '@purrametric/store';
import type { AnalysisMarks, MarkLine, MarkStyle, Viewer } from '@purrametric/viewer/api';
import { useEffect, useMemo } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { changeEvaluateSettings } from '../../ui-store';
import { CheckField, CountField, FactorField, Section } from '../../features/fields';
import { requestErrorMessage } from '../../i18n/errors';
import { formatMeasures } from '../../i18n/i18n';
import { COMB_DENSITY, COMB_LINES, type CombSettings, SCALE_LIMITS } from '../../evaluate/settings';
import { evaluatedView } from '../../evaluate/views';
import { MessageText } from '../MessageText';
import { EvaluateFrame, SegmentedField, SelectHint } from './EvaluateFrame';
import { along, pointAt, usePixelSize } from './marks';

/** The share of the view's height the longest tooth of all combs shown takes at the factor 1. */
const LONGEST_TOOTH_SHARE = 0.2;

/**
 * The teeth: a thin, half transparent blue, so that dense teeth read as a surface; faint behind faces, so that a comb on
 * the back of the model is still found.
 */
const TOOTH_STYLE: MarkStyle = { color: [0.145, 0.388, 0.667, 0.75], width: 1, behind: 'faint' };

/** The envelope through the tips: a strong red, the line the eye follows; faint behind faces as the teeth. */
const ENVELOPE_STYLE: MarkStyle = { color: [0.878, 0.251, 0.18, 1], width: 1.6, behind: 'faint' };

/** The colour of the label of the smallest radius. */
const LABEL_CSS = '#e0402e';

/** The font of the label of the smallest radius. */
const LABEL_FONT = '12px system-ui, sans-serif';

/** The distance of the label from its tooth's tip, in CSS pixels. */
const LABEL_OFFSET_PX = 6;

/**
 * The marks of the combs: one line per tooth from the curve against its curvature vector (outwards, away from the centre
 * of curvature; towards it if flipped), and the envelope through the tips of each run.
 */
function combMarks(combs: readonly Revived<CombView>[], length: number, flipped: boolean): AnalysisMarks {
  const lines: MarkLine[] = [];
  const sign = flipped ? length : -length;
  for (const comb of combs) {
    for (const run of comb.runs) {
      const tips = [];
      for (let i = 0; i < run.points.length / 3; i++) {
        const foot = pointAt(run.points, i);
        const tip = along(foot, pointAt(run.curvatures, i), sign);
        lines.push({ points: [foot, tip], style: TOOTH_STYLE });
        tips.push(tip);
      }
      lines.push({ points: tips, style: ENVELOPE_STYLE });
    }
  }
  return { lines, points: [] };
}

/** The largest curvature of all combs, for the length of the teeth; none without a curved tooth. */
function largestCurvature(combs: readonly Revived<CombView>[]): number | null {
  const peaks = combs.flatMap((comb) => (comb.peak === null ? [] : [comb.peak.curvature]));
  return peaks.length === 0 ? null : Math.max(...peaks);
}

/** Draws the combs and labels the smallest radius of each while the panel is open. */
function useCombDisplay(viewer: Viewer | null, combs: readonly Revived<CombView>[], settings: CombSettings): void {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const pixel = usePixelSize(viewer);
  const largest = largestCurvature(combs);
  // The world length per unit of curvature: the longest tooth takes its share of the view's height.
  const length = useMemo(() => {
    if (viewer === null || pixel === null || largest === null) {
      return null;
    }
    return (settings.scale * LONGEST_TOOTH_SHARE * viewer.camera().height) / largest;
  }, [viewer, pixel, largest, settings.scale]);
  useEffect(() => {
    if (viewer === null || length === null) {
      return;
    }
    viewer.setAnalysisMarks(combMarks(combs, length, settings.flipped));
    return () => viewer.setAnalysisMarks(null);
  }, [viewer, combs, length, settings.flipped]);
  useEffect(() => {
    if (viewer === null || !settings.label) {
      return;
    }
    return viewer.addOverlay((overlay) => {
      const context = overlay.context;
      context.fillStyle = LABEL_CSS;
      context.font = LABEL_FONT;
      for (const comb of combs) {
        const at = comb.peak === null ? null : overlay.project(comb.peak.at);
        if (comb.peak !== null && at !== null) {
          const radius = formatMeasures(locale, [1 / comb.peak.curvature]).join('');
          context.fillText(t('comb.radiusLabel', { radius }), at.x + LABEL_OFFSET_PX, at.y - LABEL_OFFSET_PX);
        }
      }
    });
  }, [viewer, combs, settings.label, t, locale]);
}

/** The panel of the curvature comb. */
export function CombPanel() {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  const viewer = useUi((state) => state.viewer);
  const settings = useUi((state) => state.evaluateSettings.comb);
  const selection = useAppState((state) => state.selection);
  const mode = useAppState((state) => state.mode);
  const part = useAppState((state) => state.part);
  const ready = useAppState((state) => state.connection.status === 'ready');
  const evaluation = useAppState((state) => state.evaluations.comb);
  const change = (patch: Partial<CombSettings>) => changeEvaluateSettings(ui, 'comb', patch);
  // Asked again when the part or the preview changes, so that the combs follow the state shown.
  const query = useMemo((): EvaluationQuery<'comb'> | null => {
    return !ready || part === null || selection.length === 0
      ? null
      : {
          type: 'comb',
          view: evaluatedView(mode),
          objects: [...selection],
          density: settings.density,
          lines: settings.lines,
          directions: settings.directions,
        };
  }, [ready, part, selection, mode, settings.density, settings.lines, settings.directions]);
  useEffect(() => {
    void app.actions.evaluate('comb', query);
  }, [app, query]);
  useEffect(() => () => void app.actions.evaluate('comb', null), [app]);
  const combs = useMemo(() => evaluation?.value?.combs ?? [], [evaluation]);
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
