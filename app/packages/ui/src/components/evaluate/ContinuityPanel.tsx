// Continuity check: how well the faces at edges join, level by level (G0 position, G1 tangent, G2 curvature, G3 rate of
// curvature), judged against tolerances. The kernel samples and judges every edge; the panel lists the edges with
// their largest deviations, colours them in the view and plots the deviations along them if asked.
import type { ContinuityStatus, EdgeContinuityView, Revived } from '@purrametric/protocol';
import { type EvaluationQuery } from '@purrametric/store';
import type { AnalysisMarks, MarkLine, MarkPoint, MarkStyle, Rgba, Viewer } from '@purrametric/viewer/api';
import { useEffect, useMemo, useState } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../../context';
import { changeEvaluateSettings } from '../../ui-store';
import { CheckField, CountField, FactorField, MeasureField, Section } from '../../features/fields';
import { displayValue, type ExpressionUnit } from '../../features/expression';
import { requestErrorMessage } from '../../i18n/errors';
import { type Locale, type MessageKey, type Translate } from '../../i18n/i18n';
import {
  CONTINUITY_LEVELS,
  CONTINUITY_SEGMENTS,
  type ContinuitySettings,
  DEFAULT_EVALUATE_SETTINGS,
  SCALE_LIMITS,
} from '../../evaluate/settings';
import { evaluatedView } from '../../evaluate/views';
import { MessageText } from '../MessageText';
import { EvaluateFrame, SegmentedField, SelectHint } from './EvaluateFrame';
import { Icon } from '../../icons';
import { along, usePixelSize } from './marks';

/** What an edge is to the check, as the table and the view show it: its judgement, or why it is not judged. */
type EdgeState = ContinuityStatus | 'corner' | 'open';

/** The colours of the states: green, amber, red, and grey for edges that are not judged. */
const STATE_COLORS: Readonly<Record<EdgeState, Rgba>> = {
  // #16a34a
  ok: [0.086, 0.639, 0.29, 1],
  // #e0a800
  warn: [0.878, 0.659, 0, 1],
  // #d0342c
  fail: [0.816, 0.204, 0.173, 1],
  // #8a8f98
  corner: [0.541, 0.561, 0.596, 1],
  open: [0.541, 0.561, 0.596, 1],
};

/** The width of an edge drawn in its state, in CSS pixels: thick enough to read its colour over the model's edge. */
const EDGE_WIDTH_PX = 3.5;

/** The length of the dashes and gaps of an open edge, in CSS pixels. */
const OPEN_DASH: readonly [number, number] = [6, 4];

/** The diameter of the mark of the worst place of the selected edge, in CSS pixels. */
const WORST_MARK_PX = 9;

/** The longest bar of the plot, in CSS pixels: long enough to compare, short enough not to cover the model. */
const PLOT_MAX_PX = 90;

/** The length of a bar per tolerance of deviation at the factor 1, in CSS pixels. */
const PLOT_PX_PER_TOLERANCE = 8;

/** The width of the bars and their envelope, in CSS pixels. */
const PLOT_WIDTH_PX = 1;

/** The order of the states from good to bad, for the worse of two. */
const STATE_ORDER: readonly EdgeState[] = ['ok', 'warn', 'fail'];

/** The levels' columns of the table: the unit each is shown in. */
const LEVEL_UNITS: readonly ExpressionUnit[] = ['length', 'angle', 'percent', 'percent'];

/** Stands behind the number of an open edge that is checked against one of another sheet: two edges side by side. */
const BESIDE_SIGN = ' ∥';

/** The state of an edge. */
function edgeState(edge: Revived<EdgeContinuityView>): EdgeState {
  return edge.kind === 'judged' ? (edge.status ?? 'ok') : edge.kind;
}

/** The worse of two judgements of samples. */
function worse(a: ContinuityStatus | null, b: ContinuityStatus | null): EdgeState {
  return STATE_ORDER[Math.max(STATE_ORDER.indexOf(a ?? 'ok'), STATE_ORDER.indexOf(b ?? 'ok'))] ?? 'ok';
}

/** The marks of a style per state, so that the view draws each state in one batch. */
function stateStyle(state: EdgeState): MarkStyle {
  return {
    color: STATE_COLORS[state],
    width: EDGE_WIDTH_PX,
    behind: 'faint',
    ...(state === 'open' ? { dash: OPEN_DASH } : {}),
  };
}

/**
 * The deviation of a sample relative to the tolerance of the level that decides it: the largest ratio of the levels up
 * to the required one.
 */
function sampleRatio(sample: Revived<EdgeContinuityView>['samples'][number], settings: ContinuitySettings): number {
  const t = settings.tolerances;
  const ratios = [
    sample.gap / t.gap,
    sample.angle / t.angle,
    (sample.g2 ?? 0) / t.curvature,
    (sample.g3 ?? 0) / t.rate,
  ];
  return Math.max(...ratios.slice(0, CONTINUITY_LEVELS.indexOf(settings.required) + 1));
}

/**
 * The marks of the check: every edge in segments between its samples, each in the worse state of its ends (judged), or
 * whole in grey (a corner) or dashed grey (open); the worst place of the selected edge; and the plot of the deviations
 * along the mean normals, its bars joined at their tips.
 */
function continuityMarks(
  edges: readonly Revived<EdgeContinuityView>[],
  settings: ContinuitySettings,
  plotLength: number | null,
  selected: ReadonlySet<number>,
): AnalysisMarks {
  const lines: MarkLine[] = [];
  const points: MarkPoint[] = [];
  for (const edge of edges) {
    const state = edgeState(edge);
    const samples = edge.samples;
    if (edge.kind !== 'judged') {
      lines.push({ points: samples.map((s) => s.at), style: stateStyle(state) });
    } else {
      for (let i = 1; i < samples.length; i++) {
        const a = samples[i - 1];
        const b = samples[i];
        if (a !== undefined && b !== undefined) {
          lines.push({ points: [a.at, b.at], style: stateStyle(worse(a.status, b.status)) });
        }
      }
    }
    if (edge.worst !== null && selected.has(edge.edge)) {
      points.push({ point: edge.worst.at, style: { color: STATE_COLORS[state], width: WORST_MARK_PX } });
    }
    if (plotLength !== null && edge.kind === 'judged') {
      const tips = samples.map((sample) => {
        const px = Math.min(PLOT_MAX_PX, sampleRatio(sample, settings) * PLOT_PX_PER_TOLERANCE * settings.plotScale);
        const tip = along(sample.at, sample.normal, px * plotLength);
        lines.push({ points: [sample.at, tip], style: { color: STATE_COLORS[state], width: PLOT_WIDTH_PX } });
        return tip;
      });
      lines.push({ points: tips, style: { color: STATE_COLORS[state], width: PLOT_WIDTH_PX } });
    }
  }
  return { lines, points };
}

/**
 * The decimals each level is shown with in its unit: a ten-thousandth of a millimetre, a thousandth of a degree, a
 * tenth of a percent; each a hundredth of the default tolerance of its level, so that a value at the tolerance reads
 * with two digits and smaller deviations are not shown as noise of many digits.
 */
const LEVEL_DECIMALS: readonly number[] = [4, 3, 1, 1];

/** The value of a level in its unit with its decimals, or a dash where there is none. */
function levelText(locale: Locale, value: number | null, level: number): string {
  const unit = LEVEL_UNITS[level] ?? 'length';
  const decimals = LEVEL_DECIMALS[level] ?? 0;
  return value === null
    ? '–'
    : new Intl.NumberFormat(locale, { minimumFractionDigits: decimals, maximumFractionDigits: decimals }).format(
        displayValue(unit, value),
      );
}

/** The labels of the levels, which are codes every language writes alike. */
const LEVEL_LABELS: Readonly<Record<(typeof CONTINUITY_LEVELS)[number], MessageKey>> = {
  G0: 'continuity.level.G0',
  G1: 'continuity.level.G1',
  G2: 'continuity.level.G2',
  G3: 'continuity.level.G3',
};

/** The labels of the states. */
const STATE_LABELS: Readonly<Record<EdgeState, MessageKey>> = {
  ok: 'continuity.ok',
  warn: 'continuity.warn',
  fail: 'continuity.fail',
  corner: 'continuity.corner',
  open: 'continuity.open',
};

/** The table as tab-separated text: the tolerances first, then a line per edge as the table shows it. */
function tableText(
  edges: readonly Revived<EdgeContinuityView>[],
  settings: ContinuitySettings,
  locale: Locale,
  t: Translate,
): string {
  const tol = settings.tolerances;
  const tolerances = [tol.gap, tol.angle, tol.curvature, tol.rate].map((value, i) => levelText(locale, value, i));
  const head = [t('continuity.tolerances'), ...tolerances].join('\t');
  const rows = edges.map((edge, i) =>
    [
      String(i + 1),
      ...edge.max.map((value, level) => levelText(locale, value, level)),
      t(STATE_LABELS[edgeState(edge)]),
    ].join('\t'),
  );
  return [head, ...rows].join('\n');
}

/** The columns the table sorts by: the number, a level, or the state. */
type SortKey = 'number' | 0 | 1 | 2 | 3 | 'state';

/** The order of the states for sorting: the worst first when sorted downwards. */
const STATE_RANK: Readonly<Record<EdgeState, number>> = { ok: 0, corner: 1, open: 2, warn: 3, fail: 4 };

/** The edges with their numbers, sorted by a column. */
function sorted(
  edges: readonly Revived<EdgeContinuityView>[],
  key: SortKey,
  descending: boolean,
): readonly (readonly [number, Revived<EdgeContinuityView>])[] {
  const value = ([n, edge]: readonly [number, Revived<EdgeContinuityView>]): number =>
    key === 'number' ? n : key === 'state' ? STATE_RANK[edgeState(edge)] : (edge.max[key] ?? Number.NEGATIVE_INFINITY);
  const numbered = edges.map((edge, i) => [i + 1, edge] as const);
  return numbered.toSorted((a, b) => (descending ? value(b) - value(a) : value(a) - value(b)));
}

/** Draws the check in the view while the panel is open. */
function useContinuityDisplay(
  viewer: Viewer | null,
  edges: readonly Revived<EdgeContinuityView>[],
  settings: ContinuitySettings,
): void {
  const pixel = usePixelSize(viewer);
  const selection = useAppState((state) => state.selection);
  const marks = useMemo(
    () => continuityMarks(edges, settings, settings.plot ? pixel : null, new Set(selection)),
    [edges, settings, pixel, selection],
  );
  useEffect(() => {
    if (viewer === null) {
      return;
    }
    viewer.setAnalysisMarks(marks);
    return () => viewer.setAnalysisMarks(null);
  }, [viewer, marks]);
}

/** The fields of the tolerances, with the button that resets them. */
function ToleranceFields({ settings }: { readonly settings: ContinuitySettings }) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const tolerances = settings.tolerances;
  const set = (patch: Partial<ContinuitySettings['tolerances']>) =>
    changeEvaluateSettings(ui, 'continuity', { tolerances: { ...tolerances, ...patch } });
  return (
    <>
      <MeasureField label="continuity.g0" unit="length" value={tolerances.gap} change={(gap) => set({ gap })} />
      <MeasureField label="continuity.g1" unit="angle" value={tolerances.angle} change={(angle) => set({ angle })} />
      <MeasureField
        label="continuity.g2"
        unit="percent"
        value={tolerances.curvature}
        change={(curvature) => set({ curvature })}
      />
      <MeasureField label="continuity.g3" unit="percent" value={tolerances.rate} change={(rate) => set({ rate })} />
      <div className="pm-buttons">
        <button
          type="button"
          className="pm-btn"
          onClick={() =>
            changeEvaluateSettings(ui, 'continuity', { tolerances: DEFAULT_EVALUATE_SETTINGS.continuity.tolerances })
          }
        >
          {t('continuity.resetTolerances')}
        </button>
      </div>
    </>
  );
}

/** The headers of the table's columns that sort. */
const COLUMNS: readonly (readonly [SortKey, MessageKey])[] = [
  ['number', 'continuity.number'],
  [0, 'continuity.g0Column'],
  [1, 'continuity.g1Column'],
  [2, 'continuity.g2Column'],
  [3, 'continuity.g3Column'],
  ['state', 'continuity.state'],
];

/** The table of the edges: sortable, a row hovered emphasizes its edge, a click selects it. */
function EdgeTable({ edges }: { readonly edges: readonly Revived<EdgeContinuityView>[] }) {
  const t = useTranslate();
  const { app } = useUiContext();
  const locale = useUi((state) => state.locale);
  const selection = useAppState((state) => state.selection);
  const [sort, setSort] = useState<{ readonly key: SortKey; readonly descending: boolean }>({
    key: 'number',
    descending: false,
  });
  return (
    <table className="continuity-table" aria-label={t('continuity.edges')}>
      <thead>
        <tr>
          {COLUMNS.map(([key, label]) => (
            <th
              key={String(key)}
              scope="col"
              aria-sort={sort.key === key ? (sort.descending ? 'descending' : 'ascending') : 'none'}
            >
              <button
                type="button"
                onClick={() => setSort({ key, descending: sort.key === key ? !sort.descending : key !== 'number' })}
              >
                {t(label)}
              </button>
            </th>
          ))}
        </tr>
      </thead>
      <tbody>
        {sorted(edges, sort.key, sort.descending).map(([n, edge]) => (
          <tr
            key={edge.edge}
            className={selection.includes(edge.edge) ? 'selected' : undefined}
            onPointerEnter={() => app.actions.setHover(edge.edge)}
            onPointerLeave={() => app.actions.setHover(null)}
            onClick={() => app.actions.select([edge.edge])}
          >
            <td title={edge.beside === null ? undefined : t('continuity.beside')}>
              {n}
              {edge.beside === null ? '' : BESIDE_SIGN}
            </td>
            {edge.max.map((value, level) => (
              <td key={CONTINUITY_LEVELS[level]}>{levelText(locale, value, level)}</td>
            ))}
            <td>
              <span
                className={`continuity-dot continuity-${edgeState(edge)}`}
                role="img"
                aria-label={t(STATE_LABELS[edgeState(edge)])}
                title={t(STATE_LABELS[edgeState(edge)])}
              />
            </td>
          </tr>
        ))}
      </tbody>
    </table>
  );
}

/** The panel of the continuity check. */
export function ContinuityPanel() {
  const t = useTranslate();
  const { app, ui, environment } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  const viewer = useUi((state) => state.viewer);
  const settings = useUi((state) => state.evaluateSettings.continuity);
  const ready = useAppState((state) => state.connection.status === 'ready');
  const part = useAppState((state) => state.part);
  const mode = useAppState((state) => state.mode);
  const selection = useAppState((state) => state.selection);
  const evaluation = useAppState((state) => state.evaluations.continuity);
  const change = (patch: Partial<ContinuitySettings>) => changeEvaluateSettings(ui, 'continuity', patch);
  // The check follows the settings and the state shown; the objects only where the whole model is not checked.
  const objects = settings.whole ? null : selection;
  const query = useMemo((): EvaluationQuery<'continuity'> | null => {
    if (!ready || part === null || (objects !== null && objects.length === 0)) {
      return null;
    }
    return {
      type: 'continuity',
      view: evaluatedView(mode),
      scope: objects === null ? { type: 'whole' } : { type: 'objects', objects: [...objects] },
      required: settings.required,
      tolerances: { ...settings.tolerances },
      segments: settings.segments,
    };
  }, [ready, part, mode, objects, settings.required, settings.tolerances, settings.segments]);
  useEffect(() => {
    void app.actions.evaluate('continuity', query);
  }, [app, query]);
  useEffect(() => () => void app.actions.evaluate('continuity', null), [app]);
  const edges = useMemo(() => evaluation?.value?.continuity.edges ?? [], [evaluation]);
  useContinuityDisplay(viewer, edges, settings);
  const counts = new Map<EdgeState, number>();
  for (const edge of edges) {
    counts.set(edgeState(edge), (counts.get(edgeState(edge)) ?? 0) + 1);
  }
  return (
    <EvaluateFrame icon="continuity" title="command.continuity">
      <Section title="continuity.check">
        <CheckField label="continuity.whole" checked={settings.whole} change={(whole) => change({ whole })} />
        {!settings.whole && objects?.length === 0 && <SelectHint text="continuity.hint" />}
        <SegmentedField
          label="continuity.required"
          value={settings.required}
          options={CONTINUITY_LEVELS.map((level) => ({ value: level, label: LEVEL_LABELS[level] }))}
          change={(required) => change({ required })}
        />
        <CountField
          label="continuity.segments"
          value={settings.segments}
          min={CONTINUITY_SEGMENTS.min}
          max={CONTINUITY_SEGMENTS.max}
          change={(segments) => change({ segments })}
        />
      </Section>
      <Section title="continuity.tolerances">
        <ToleranceFields settings={settings} />
      </Section>
      <Section title="continuity.display">
        <CheckField label="continuity.plot" checked={settings.plot} change={(plot) => change({ plot })} />
        {settings.plot && (
          <FactorField
            label="continuity.plotScale"
            value={settings.plotScale}
            min={SCALE_LIMITS.min}
            max={SCALE_LIMITS.max}
            change={(plotScale) => change({ plotScale })}
          />
        )}
      </Section>
      {evaluation?.pending === true && <p className="evaluate-hint">{t('continuity.pending')}</p>}
      {evaluation?.error && (
        <p className="evaluate-problem" role="alert">
          <MessageText message={requestErrorMessage(locale, evaluation.error, nameOf)} />
        </p>
      )}
      {evaluation?.value && (
        <div className="continuity-results">
          <div className="continuity-summary" aria-live="polite">
            {edges.length === 0 && t('continuity.none')}
            {(['ok', 'warn', 'fail', 'corner', 'open'] as const)
              .filter((state) => counts.has(state))
              .map((state) => (
                <span key={state} className="continuity-count">
                  <span className={`continuity-dot continuity-${state}`} />
                  {t('continuity.count', { state: t(STATE_LABELS[state]), count: counts.get(state) ?? 0 })}
                </span>
              ))}
            <button
              type="button"
              className="pm-toggle continuity-copy"
              title={t('continuity.copy')}
              aria-label={t('continuity.copy')}
              disabled={edges.length === 0}
              onClick={() => void environment.copyText(tableText(edges, settings, locale, t))}
            >
              <Icon name="text" />
            </button>
          </div>
          <EdgeTable edges={edges} />
        </div>
      )}
    </EvaluateFrame>
  );
}
