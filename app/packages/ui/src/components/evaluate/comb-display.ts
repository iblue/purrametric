// The curvature comb as the Evaluate panel and the open sketch both show it: the question to the kernel, kept asked
// while its owner is shown, and the teeth with their envelope and the label of the smallest radius drawn in the view.
// The kernel samples the curves; the teeth are scaled to the view here.
import type { CombView, NameId, Revived } from '@purrametric/protocol';
import type { Evaluation, EvaluationQuery, Mode } from '@purrametric/store';
import type { AnalysisMarks, MarkLine, MarkStyle, Theme, Viewer } from '@purrametric/viewer/api';
import { useEffect, useMemo } from 'react';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { formatMeasures } from '../../i18n/i18n';
import type { CombSettings } from '../../evaluate/settings';
import { evaluatedView } from '../../evaluate/views';
import { shownTheme } from '../../theme';
import { along, pointAt, usePixelSize } from './marks';

/** The share of the view's height the longest tooth of all combs shown takes at the factor 1. */
const LONGEST_TOOTH_SHARE = 0.2;

/** How a comb is drawn in a theme. */
interface CombStyle {
  /**
   * The teeth: a thin, half transparent blue, so that dense teeth read as a surface; faint behind faces, so that a comb
   * on the back of the model is still found.
   */
  readonly tooth: MarkStyle;
  /** The envelope through the tips: a strong red, the line the eye follows; faint behind faces as the teeth. */
  readonly envelope: MarkStyle;
  /** The CSS colour of the label of the smallest radius: that of the envelope, whose peak it names. */
  readonly label: string;
}

/** How a comb is drawn by theme. */
const COMB_STYLES: Readonly<Record<Theme, CombStyle>> = {
  light: {
    tooth: { color: [0.145, 0.388, 0.667, 0.75], width: 1, behind: 'faint' },
    envelope: { color: [0.878, 0.251, 0.18, 1], width: 1.6, behind: 'faint' },
    label: '#e0402e',
  },
  dark: {
    tooth: { color: [0.44, 0.67, 0.96, 0.75], width: 1, behind: 'faint' },
    envelope: { color: [1, 0.42, 0.34, 1], width: 1.6, behind: 'faint' },
    label: '#ff6b57',
  },
};

/** The font of the label of the smallest radius. */
const LABEL_FONT = '12px system-ui, sans-serif';

/** The distance of the label from its tooth's tip, in CSS pixels. */
const LABEL_OFFSET_PX = 6;

/** No combs, before an answer or without one. */
const NO_COMBS: readonly Revived<CombView>[] = [];

/**
 * The question of the combs of `objects` (edges, faces, entities of sketches, also of the open sketch, construction
 * curves) of the state the mode shows, with the teeth and lines of `settings`.
 *
 * # Preconditions
 * None; the kernel refuses a name that is no such object.
 */
export function combQuery(
  mode: Mode,
  objects: readonly NameId[],
  settings: Pick<CombSettings, 'density' | 'lines' | 'directions'>,
): EvaluationQuery<'comb'> {
  return {
    type: 'comb',
    view: evaluatedView(mode),
    objects: [...objects],
    density: settings.density,
    lines: settings.lines,
    directions: settings.directions,
  };
}

/**
 * Keeps the combs of `query` asked of the kernel: again whenever the query changes, none while it is none, and none
 * once the caller is gone. There is one comb evaluation, so one caller at a time owns it.
 *
 * # Returns
 * The evaluation as the store keeps it, and its combs (none before the answer or without one).
 */
export function useCombEvaluation(query: EvaluationQuery<'comb'> | null): {
  readonly evaluation: Evaluation<'comb'> | null;
  readonly combs: readonly Revived<CombView>[];
} {
  const { app } = useUiContext();
  const evaluation = useAppState((state) => state.evaluations.comb);
  useEffect(() => {
    void app.actions.evaluate('comb', query);
  }, [app, query]);
  useEffect(() => () => void app.actions.evaluate('comb', null), [app]);
  const combs = useMemo(() => evaluation?.value?.combs ?? NO_COMBS, [evaluation]);
  return { evaluation, combs };
}

/**
 * The marks of the combs in `style`: one line per tooth from the curve against its curvature vector (outwards, away from the centre
 * of curvature; towards it if flipped), and the envelope through the tips of each run.
 */
function combMarks(
  combs: readonly Revived<CombView>[],
  length: number,
  flipped: boolean,
  style: CombStyle,
): AnalysisMarks {
  const lines: MarkLine[] = [];
  const sign = flipped ? length : -length;
  for (const comb of combs) {
    for (const run of comb.runs) {
      const tips = [];
      for (let i = 0; i < run.points.length / 3; i++) {
        const foot = pointAt(run.points, i);
        const tip = along(foot, pointAt(run.curvatures, i), sign);
        lines.push({ points: [foot, tip], style: style.tooth });
        tips.push(tip);
      }
      lines.push({ points: tips, style: style.envelope });
    }
  }
  return { lines, points: [] };
}

/** The largest curvature of all combs, for the length of the teeth; none without a curved tooth. */
function largestCurvature(combs: readonly Revived<CombView>[]): number | null {
  const peaks = combs.flatMap((comb) => (comb.peak === null ? [] : [comb.peak.curvature]));
  return peaks.length === 0 ? null : Math.max(...peaks);
}

/**
 * Draws the combs in the view while the caller is shown: the longest tooth of all takes a share of the view's height
 * times `settings.scale`, pointing the other way if `settings.flipped`; the smallest radius of each comb is labelled if
 * `settings.label`.
 */
export function useCombDisplay(
  viewer: Viewer | null,
  combs: readonly Revived<CombView>[],
  settings: Pick<CombSettings, 'scale' | 'flipped' | 'label'>,
): void {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const style = COMB_STYLES[useUi(shownTheme)];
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
    viewer.setAnalysisMarks(combMarks(combs, length, settings.flipped, style));
    return () => viewer.setAnalysisMarks(null);
  }, [viewer, combs, length, settings.flipped, style]);
  useEffect(() => {
    if (viewer === null || !settings.label) {
      return;
    }
    return viewer.addOverlay((overlay) => {
      const context = overlay.context;
      context.fillStyle = style.label;
      context.font = LABEL_FONT;
      for (const comb of combs) {
        const at = comb.peak === null ? null : overlay.project(comb.peak.at);
        if (comb.peak !== null && at !== null) {
          const radius = formatMeasures(locale, [1 / comb.peak.curvature]).join('');
          context.fillText(t('comb.radiusLabel', { radius }), at.x + LABEL_OFFSET_PX, at.y - LABEL_OFFSET_PX);
        }
      }
    });
  }, [viewer, combs, settings.label, style, t, locale]);
}
