// Actual solve measurements, the iteration history and the estimate of remaining equilibrium time.

import { useEffect, useState } from 'react';
import type { NameId, OptimizationProgress, OptimizationReportView, Revived } from '@purrametric/protocol';
import type { FeatureDraft } from '@purrametric/store';

import { useTranslate, useUi, useUiContext } from '../../context';
import { FieldChoices, fieldNumber } from '../../evaluate/structural';
import { type Locale, formatNumber } from '../../i18n/i18n';
import { ValueRow } from '../fields';

type Step = Revived<OptimizationProgress>;
type Report = Revived<OptimizationReportView>;
type Pending = Extract<FeatureDraft['preview'], { status: 'pending' }>;

/** Milliseconds in a second and seconds in a minute for the page clock. */
const SECOND = 1000;
const MINUTE = 60;
/** Fraction digits of the displayed mass percentage. */
const SHARE_DIGITS = 1;

/** Share of source mass, rounded only for display. */
export function massShare(locale: Locale, kg: number, source: number): string {
  const fraction = kg / source;
  return new Intl.NumberFormat(locale, { style: 'percent', maximumFractionDigits: SHARE_DIGITS }).format(fraction);
}

/** Physical mass with a precision suitable for light parts and full-size solids. */
export function Mass({ kg }: { readonly kg: number }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  return t('opt.value', { value: fieldNumber(locale, kg), unit: t('opt.unit.kilogram') });
}

/** Milliseconds remaining at the observed mean wall time per step. No estimate during reconstruction. */
export function remainingTime(elapsed: number, last: Step): number | null {
  return last.done ? null : (elapsed * (last.total - last.iteration)) / last.iteration;
}

/** Percent change from the preceding equilibrium. A missing or zero reference has no relative change. */
export function complianceChange(history: readonly Step[]): number | null {
  const prior = history.at(-2);
  const last = history.at(-1);
  if (!prior || !last || prior.compliance === 0) return null;
  const change = (last.compliance - prior.compliance) / prior.compliance;
  return Number.isFinite(change) ? change : null;
}

/** Three fractional percentage digits distinguish small changes as the solver settles. */
const CHANGE_DIGITS = 3;

/** Across the measured steps, independent of changes in the estimated number of steps. */
function series(values: readonly number[], peak: number): string {
  return values
    .map((value, i) => {
      const x = i / (values.length - 1);
      const y = peak === 0 ? 1 : 1 - value / peak;
      return `${x * CHART_WIDTH},${y * CHART_HEIGHT}`;
    })
    .join(' ');
}

/** Logical plot dimensions before stretching the horizontal axis to the panel. */
const CHART_WIDTH = 200;
const CHART_HEIGHT = 72;

/** Compliance in work units on the left axis and share of the source mass on the right. */
function History({ history }: { readonly history: readonly Step[] }) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const first = history.at(0);
  const last = history.at(-1);
  if (!first || !last || first === last) return null;
  const work = history.map((step) => step.compliance);
  const mass = history.map((step) => step.mass / step.originalMass);
  const peak = Math.max(...work);
  const full = Math.max(1, ...mass);
  return (
    <figure className="opt-chart">
      <figcaption>
        <span>{t('opt.value', { value: t('opt.compliance'), unit: t('opt.unit.newtonMillimetre') })}</span>
        <span>{t('opt.mass')}</span>
      </figcaption>
      <div className="opt-traces">
        <div className="opt-scale">
          <span>{fieldNumber(locale, peak)}</span>
          <span>{fieldNumber(locale, peak / 2)}</span>
          <span>{formatNumber(locale, 0)}</span>
        </div>
        <svg
          viewBox={`0 0 ${CHART_WIDTH} ${CHART_HEIGHT}`}
          preserveAspectRatio="none"
          role="img"
          aria-label={t('opt.chart')}
        >
          <line x1={0} y1={CHART_HEIGHT / 2} x2={CHART_WIDTH} y2={CHART_HEIGHT / 2} />
          <polyline className="opt-work" points={series(work, peak)} />
          <polyline className="opt-mass" points={series(mass, full)} />
        </svg>
        <div className="opt-scale">
          <span>{massShare(locale, full, 1)}</span>
          <span>{massShare(locale, full / 2, 1)}</span>
          <span>{massShare(locale, 0, 1)}</span>
        </div>
        <div className="opt-steps">
          <span>{formatNumber(locale, first.iteration)}</span>
          <span>{t('opt.iterationAxis')}</span>
          <span>{formatNumber(locale, last.iteration)}</span>
        </div>
      </div>
    </figure>
  );
}

/** Starts with grid preparation, advances on every measured equilibrium and ends with the surface step. */
export function Progress({ pending }: { readonly pending: Pending }) {
  const { app } = useUiContext();
  const locale = useUi((s) => s.locale);
  const t = useTranslate();
  const { history, elapsed } = pending.optimization ?? { history: [], elapsed: 0 };
  const [secondsSoFar, setSecondsSoFar] = useState(0);
  useEffect(() => {
    const start = performance.now();
    const timer = setInterval(() => setSecondsSoFar(Math.floor((performance.now() - start) / SECOND)), SECOND);
    return () => clearInterval(timer);
  }, []);
  const duration = (seconds: number) => t('opt.duration', { min: Math.floor(seconds / MINUTE), sec: seconds % MINUTE });
  const last = history.at(-1);
  const change = complianceChange(history);
  const verifying = last !== undefined && last.iteration + 1 === last.total;
  const remaining = last && !verifying ? remainingTime(elapsed, last) : null;
  const seconds = remaining === null ? null : Math.ceil(remaining / SECOND);
  return (
    <div className="opt-progress" aria-live="polite">
      <strong>
        {!last
          ? t('opt.preparing')
          : last.done
            ? t('opt.reconstructing')
            : verifying
              ? t('opt.verifying')
              : t('opt.iteration', { current: last.iteration })}
      </strong>
      <progress aria-label={t('opt.progress')} max={last?.total ?? 1} value={last?.iteration} />
      <ValueRow label="opt.elapsed" value={duration(secondsSoFar)} />
      {last && (
        <>
          <ValueRow label="opt.remaining" value={seconds === null ? t('opt.finishing') : duration(seconds)} />
          <ValueRow label="opt.mass" value={massShare(locale, last.mass, last.originalMass)} />
          <ValueRow
            label="opt.compliance"
            value={t('opt.value', {
              value: fieldNumber(locale, last.compliance),
              unit: t('opt.unit.newtonMillimetre'),
            })}
          />
          {change !== null && (
            <ValueRow
              label="opt.complianceChange"
              value={new Intl.NumberFormat(locale, {
                style: 'percent',
                maximumFractionDigits: CHANGE_DIGITS,
                signDisplay: 'exceptZero',
              }).format(change)}
            />
          )}
          <ValueRow
            label="opt.stress"
            value={t('opt.value', { value: fieldNumber(locale, last.stress), unit: t('opt.unit.megapascal') })}
          />
          <ValueRow
            label="opt.displacement"
            value={t('opt.value', { value: fieldNumber(locale, last.displacement), unit: t('unit.mm') })}
          />
          <ValueRow label="opt.elements" value={formatNumber(locale, last.cells)} />
          <History history={history} />
        </>
      )}
      <button className="pm-btn" type="button" onClick={() => app.actions.stopOptimization()}>
        {t('opt.stop')}
      </button>
    </div>
  );
}

/** The accepted iterate and the independently measured mass of its reconstructed solid. */
export function Results({
  report,
  feature,
  voxels,
}: {
  readonly report: Report;
  readonly feature: NameId;
  readonly voxels: Report['dimensions'] | undefined;
}) {
  const t = useTranslate();
  const locale = useUi((s) => s.locale);
  const { best, history, mass, dimensions } = report;
  const graded = voxels?.some((n, i) => n > (dimensions[i] ?? n));
  const size = ([x, y, z]: Report['dimensions']) => t('opt.dimensions', { x, y, z });
  const value = (x: number, unit: string) => t('opt.value', { value: fieldNumber(locale, x), unit });
  return (
    <div className="opt-results">
      <div className="opt-yield">
        <strong>{massShare(locale, mass, best.originalMass)}</strong>
        <span>{t('opt.sourceMass')}</span>
      </div>
      <ValueRow label="opt.mass" value={<Mass kg={mass} />} />
      <ValueRow label="opt.stress" value={value(best.stress, t('opt.unit.megapascal'))} />
      <ValueRow label="opt.displacement" value={value(best.displacement, t('unit.mm'))} />
      <FieldChoices feature={feature} />
      {voxels && <ValueRow label="opt.grid" value={size(voxels)} />}
      <ValueRow label="opt.femGrid" value={size(dimensions)} />
      {graded && <span className="pm-note">{t('opt.graded')}</span>}
      <details>
        <summary>{t('opt.report', { steps: history.length })}</summary>
        <History history={history} />
        <ValueRow label="opt.accepted" value={formatNumber(locale, best.iteration)} />
        <ValueRow label="opt.elements" value={formatNumber(locale, best.cells)} />
        <ValueRow label="opt.compliance" value={value(best.compliance, t('opt.unit.newtonMillimetre'))} />
        <ValueRow label="opt.original" value={<Mass kg={best.originalMass} />} />
      </details>
      <span className="pm-note">{t('opt.analysisNote')}</span>
    </div>
  );
}
