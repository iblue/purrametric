// What the kernel reports of the curve of a curve feature with its preview (a projection, an Edit Curve), and the
// section of a page that shows it: the pieces, the corners, the length and whether the curve closes, and for a curve
// rebuilt as B-splines the number of their control points and their deviation from what they were rebuilt from.
import type { CurvePreviewView, Revived } from '@purrametric/protocol';
import { type AppState, shownAnswer } from '@purrametric/store';
import type { ReactNode } from 'react';

import { useAppState, useTranslate, useUi } from '../context';
import { formatMeasures, formatNumber, type Locale, type MessageKey, translate } from '../i18n/i18n';
import type { IconName } from '../icons';
import { Section, ValueRow } from './fields';

/**
 * What the kernel reported of the curve with the preview shown (or the one still in view while the next is pending);
 * none without a page, a preview or a curve feature.
 *
 * # Preconditions
 * None.
 */
export function curveReportOf(state: Pick<AppState, 'mode'>): Revived<CurvePreviewView> | null {
  const { mode } = state;
  const answer = mode.kind === 'editFeature' ? shownAnswer(mode.draft.preview) : null;
  return answer?.status === 'shown' ? answer.curve : null;
}

/**
 * The text of a deviation of the report in millimetres, to the significant digits of a measure (see `formatMeasures`),
 * so that a small deviation does not show as 0.
 *
 * # Preconditions
 * `deviation` is finite.
 */
export function deviationText(locale: Locale, deviation: number): string {
  const [shown = ''] = formatMeasures(locale, [deviation]);
  return translate(locale, 'curve.lengthValue', { n0: shown });
}

/** Properties of the section of the report. */
export interface CurveReportRowsProps {
  /** The icon of the section: that of the feature. */
  readonly icon: IconName;
  /** The label of the deviation of a rebuilt curve from what it was rebuilt from. */
  readonly deviation: MessageKey;
  /** Rows of the feature's own after the common ones, e.g. the deviation of an edited curve. */
  readonly children?: ReactNode;
}

/**
 * The section of what the kernel reports of the curve: its pieces, corners and length, whether it closes, and for a
 * rebuilt curve its control points and deviation; nothing while no curve is reported.
 */
export function CurveReportRows({ icon, deviation, children }: CurveReportRowsProps) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const report = useAppState(curveReportOf);
  if (report === null || report.pieces === 0) {
    return null;
  }
  return (
    <Section title="curve.resultSection" icon={icon}>
      <ValueRow label="curve.pieces" value={formatNumber(locale, report.pieces)} />
      <ValueRow label="curve.corners" value={formatNumber(locale, report.corners)} />
      {report.length !== null && (
        <ValueRow label="curve.length" value={t('curve.lengthValue', { n0: formatNumber(locale, report.length) })} />
      )}
      <ValueRow label="curve.closed" value={t(report.closed ? 'curve.closedYes' : 'curve.closedNo')} />
      {report.fit !== null && (
        <>
          <ValueRow label="curve.count" value={formatNumber(locale, report.fit.count)} />
          <ValueRow label={deviation} value={deviationText(locale, report.fit.deviation)} />
        </>
      )}
      {children}
    </Section>
  );
}
