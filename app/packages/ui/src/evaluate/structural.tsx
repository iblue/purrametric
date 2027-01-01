// The selected structural field and the legend of the displayed optimization mesh.

import type { NameId, OptimizationReportView, Revived } from '@purrametric/protocol';
import { activeView, type AppState, shownAnswer } from '@purrametric/store';
import { CURVATURE_RAMP_CSS } from '@purrametric/viewer/api';
import { useMemo } from 'react';

import { useAppState, useTranslate, useUi, useUiContext } from '../context';
import { formatNumber, type Locale } from '../i18n/i18n';
import { Icon } from '../icons';
import type { UiState } from '../ui-store';

type Plot = NonNullable<UiState['structuralPlot']>;
export type StructuralQuantity = Plot['quantity'];

/** Retrieves the result associated with the visible state, excluding stale or suppressed studies. */
function reportOf(state: AppState, plot: Plot | null): Revived<OptimizationReportView> | null {
  if (!plot || plot.document !== state.documentNumber) return null;
  const mode = state.mode;
  if (mode.kind === 'editFeature' && activeView(mode) === 'Preview') {
    const answer = shownAnswer(mode.draft.preview);
    return answer?.status === 'shown' && answer.feature?.name === plot.feature
      ? (answer.feature.optimization ?? null)
      : null;
  }
  if (mode.kind !== 'model') return null;
  return state.part?.features.find((f) => f.name === plot.feature)?.optimization ?? null;
}

/** Colour range of the active field. The peak comes from the structural solve, independent of display resolution. */
export function useStructuralResult() {
  const plot = useUi((state) => (state.faceAnalysis === 'structural' ? state.structuralPlot : null));
  const report = useAppState((state) => reportOf(state, plot));
  return useMemo(() => (plot && report ? { ...plot, peak: report.best[plot.quantity] } : null), [plot, report]);
}

/** A field menu on a result, usable from both the page and the history. */
export function FieldChoices({ feature }: { readonly feature: NameId }) {
  const { ui } = useUiContext();
  const t = useTranslate();
  const document = useAppState((s) => s.documentNumber);
  const selected = useStructuralResult();
  const active = selected?.feature === feature ? selected.quantity : null;
  return (
    <div className="opt-fields" role="group" aria-label={t('opt.fields')}>
      {(['stress', 'displacement'] as const).map((quantity) => (
        <button
          key={quantity}
          type="button"
          aria-pressed={active === quantity}
          onClick={() =>
            ui.setState(
              active === quantity
                ? { faceAnalysis: null }
                : { faceAnalysis: 'structural', structuralPlot: { document, feature, quantity } },
            )
          }
        >
          {t(`opt.${quantity}`)}
        </button>
      ))}
    </div>
  );
}

/** Retain significant figures of small displacements even when smaller than the normal display precision. */
export function fieldNumber(locale: Locale, value: number): string {
  const text = formatNumber(locale, value);
  if (value === 0 || text !== formatNumber(locale, 0)) return text;
  return new Intl.NumberFormat(locale, { notation: 'scientific', maximumSignificantDigits: FIELD_DIGITS }).format(
    value,
  );
}

/** Four digits make small increments readable within the width of the legend. */
const FIELD_DIGITS = 4;

/** On-Body colour scale. Dismissing it restores the normal surface shading. */
export function StructuralLegend() {
  const { ui } = useUiContext();
  const locale = useUi((s) => s.locale);
  const t = useTranslate();
  const field = useStructuralResult();
  const error = useAppState((s) => s.evaluations.optimizationMap?.error);
  if (!field) return null;
  const { peak, quantity } = field;
  return (
    <aside className="opt-legend" aria-label={t('opt.fields')}>
      <div>
        <strong>{t(quantity === 'stress' ? 'opt.vonMises' : 'opt.totalDisplacement')}</strong>
        <button
          type="button"
          aria-label={t('evaluate.switchOff')}
          title={t('evaluate.switchOff')}
          onClick={() => ui.setState({ faceAnalysis: null })}
        >
          <Icon name="cancel" />
        </button>
      </div>
      {error ? (
        <span>{t('opt.stale')}</span>
      ) : (
        <>
          <div
            className="opt-ramp"
            style={{ background: `linear-gradient(to right, ${CURVATURE_RAMP_CSS.join(', ')})` }}
          />
          <div>
            <span>{fieldNumber(locale, 0)}</span>
            <span>{fieldNumber(locale, peak / 2)}</span>
            <span>
              {fieldNumber(locale, peak)} {t(quantity === 'stress' ? 'opt.unit.megapascal' : 'unit.mm')}
            </span>
          </div>
        </>
      )}
      <FieldChoices feature={field.feature} />
    </aside>
  );
}
