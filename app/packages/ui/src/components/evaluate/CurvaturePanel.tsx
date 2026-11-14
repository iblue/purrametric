// Curvature map: the faces coloured by a quantity of their principal curvatures (the kernel computes them at the points
// of the meshes shown, and the automatic range), with the legend of the ramp, a fixed range if the user sets one, and
// the curvature under the pointer with its principal directions.
import type { CurvatureAtView, Revived } from '@purrametric/protocol';
import { type EvaluationQuery } from '@purrametric/store';
import { CURVATURE_FLAT_CSS, CURVATURE_RAMP_CSS, type CurvatureQuantity, type Viewer } from '@purrametric/viewer/api';
import { useEffect, useMemo, useState } from 'react';

import { useAppState, useTranslate, useUi, useUiContext } from '../../context';
import { changeEvaluateSettings } from '../../ui-store';
import { CheckField, ChoiceField, MeasureField, Section, UNIT_LABELS } from '../../features/fields';
import type { ExpressionUnit } from '../../features/expression';
import { displayValue } from '../../features/expression';
import { formatMeasures, type MessageKey } from '../../i18n/i18n';
import { CURVATURE_QUANTITIES, type CurvatureSettings, type FixedRange } from '../../evaluate/settings';
import { curvatureRange } from '../../evaluate/use-evaluate-display';
import { evaluatedView } from '../../evaluate/views';
import { EvaluateFrame } from './EvaluateFrame';

/** The unit each quantity is entered and shown in. */
const QUANTITY_UNITS: Readonly<Record<CurvatureQuantity, ExpressionUnit>> = {
  gaussian: 'gaussianCurvature',
  mean: 'curvature',
  max: 'curvature',
  min: 'curvature',
  radius: 'length',
};

/** The colour of the first principal direction under the pointer, the larger curvature: red. */
const FIRST_DIRECTION_CSS = '#d0342c';

/** The colour of the second principal direction under the pointer, the smaller curvature: blue. */
const SECOND_DIRECTION_CSS = '#2a5bd7';

/** Half the length of the cross of the principal directions under the pointer, in CSS pixels. */
const CROSS_HALF_LENGTH_PX = 22;

/** The width of the lines of the cross, in CSS pixels. */
const CROSS_LINE_WIDTH_PX = 2;

/** The places of the marks of the legend, as keys. */
const LEGEND_PLACES = ['start', 'middle', 'end'] as const;

/** Whether the quantity's range is signed, so that a range across 0 shows 0 in the middle of the legend. */
function signed(quantity: CurvatureQuantity): boolean {
  return quantity !== 'radius';
}

/** The marks of the legend: the ends of the range and its middle (0 where a signed range spans it). */
function legendMarks(quantity: CurvatureQuantity, range: FixedRange): readonly number[] {
  const middle = signed(quantity) && range.min < 0 && range.max > 0 ? 0 : (range.min + range.max) / 2;
  // The radius runs from small radii at the red end to large ones at the blue end.
  return quantity === 'radius' ? [range.max, middle, range.min] : [range.min, middle, range.max];
}

/**
 * Keeps the curvature under the pointer asked of the kernel while the map is on, and draws its principal directions as
 * a cross. Returns the answer, or none while the pointer is not over a face.
 */
function useCurvatureUnderPointer(viewer: Viewer | null): Revived<CurvatureAtView> | null {
  const { app } = useUiContext();
  const at = useUi((state) => state.pointerAt);
  const mode = useAppState((state) => state.mode);
  const answer = useAppState((state) => state.evaluations.curvatureAt);
  const query = useMemo((): EvaluationQuery<'curvatureAt'> | null => {
    const hit = at === null ? null : (viewer?.pick(at) ?? null);
    return hit?.kind === 'face'
      ? { type: 'curvatureAt', view: evaluatedView(mode), face: hit.name, point: [...hit.point] }
      : null;
  }, [viewer, at, mode]);
  useEffect(() => {
    void app.actions.evaluate('curvatureAt', query);
  }, [app, query]);
  useEffect(() => () => void app.actions.evaluate('curvatureAt', null), [app]);
  // The last answer stays until the next is there, so that the cross and the values do not blink while the pointer
  // moves over the faces; it goes when the pointer leaves them.
  const [last, setLast] = useState<Revived<CurvatureAtView> | null>(null);
  const answered = answer?.value?.curvature ?? null;
  if (answered !== null && answered !== last) {
    setLast(answered);
  }
  const value = query === null ? null : (answered ?? last);
  useEffect(() => {
    if (viewer === null || value === null) {
      return;
    }
    return viewer.addOverlay((overlay) => {
      const context = overlay.context;
      const reach = CROSS_HALF_LENGTH_PX * overlay.pixel;
      const [px, py, pz] = value.point;
      for (const [direction, color] of [
        [value.d1, FIRST_DIRECTION_CSS],
        [value.d2, SECOND_DIRECTION_CSS],
      ] as const) {
        const [dx, dy, dz] = direction;
        const from = overlay.project([px - dx * reach, py - dy * reach, pz - dz * reach]);
        const to = overlay.project([px + dx * reach, py + dy * reach, pz + dz * reach]);
        if (from === null || to === null) {
          continue;
        }
        context.strokeStyle = color;
        context.lineWidth = CROSS_LINE_WIDTH_PX;
        context.beginPath();
        context.moveTo(from.x, from.y);
        context.lineTo(to.x, to.y);
        context.stroke();
      }
    });
  }, [viewer, value]);
  return value;
}

/** The fields of a fixed range of the quantity shown. */
function FixedRangeFields({ settings, range }: { readonly settings: CurvatureSettings; readonly range: FixedRange }) {
  const { ui } = useUiContext();
  const unit = QUANTITY_UNITS[settings.quantity];
  const set = (fixed: FixedRange) => {
    if (fixed.min < fixed.max) {
      changeEvaluateSettings(ui, 'curvature', { fixed: { ...settings.fixed, [settings.quantity]: fixed } });
    }
  };
  return (
    <>
      <MeasureField
        label="curvature.min"
        unit={unit}
        range="any"
        value={range.min}
        invalid={range.min >= range.max}
        change={(min) => set({ ...range, min })}
      />
      <MeasureField
        label="curvature.max"
        unit={unit}
        range="any"
        value={range.max}
        invalid={range.min >= range.max}
        change={(max) => set({ ...range, max })}
      />
    </>
  );
}

/** The labels of the quantities. */
const QUANTITY_LABELS: Readonly<Record<CurvatureQuantity, MessageKey>> = {
  gaussian: 'curvature.gaussian',
  mean: 'curvature.mean',
  max: 'curvature.k1',
  min: 'curvature.k2',
  radius: 'curvature.radius',
};

/** The panel of the curvature map. */
export function CurvaturePanel() {
  const t = useTranslate();
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const viewer = useUi((state) => state.viewer);
  const on = useUi((state) => state.faceAnalysis === 'curvature');
  const settings = useUi((state) => state.evaluateSettings.curvature);
  const map = useAppState((state) => state.evaluations.curvatureMap);
  const auto = map?.value?.map.ranges ?? null;
  const range = curvatureRange(settings, auto);
  const under = useCurvatureUnderPointer(on ? viewer : null);
  const unit = QUANTITY_UNITS[settings.quantity];
  const shown = (value: number, shownUnit: ExpressionUnit) =>
    `${formatMeasures(locale, [displayValue(shownUnit, value)]).join('')} ${t(UNIT_LABELS[shownUnit])}`;
  const change = (patch: Partial<CurvatureSettings>) => changeEvaluateSettings(ui, 'curvature', patch);
  const fixAuto = (fixed: boolean) => {
    // Leaving the automatic range starts the fixed one from it, unless the quantity has one already.
    const seeded = settings.fixed[settings.quantity] ?? range;
    change({
      auto: !fixed,
      ...(fixed && seeded !== null ? { fixed: { ...settings.fixed, [settings.quantity]: seeded } } : {}),
    });
  };
  const fixedRange = settings.auto ? null : (settings.fixed[settings.quantity] ?? range);
  return (
    <EvaluateFrame
      icon="curvature"
      title="command.curvature"
      shown={{ shown: on, change: (next) => ui.setState({ faceAnalysis: next ? 'curvature' : null }) }}
    >
      <ChoiceField
        label="curvature.quantity"
        value={settings.quantity}
        options={CURVATURE_QUANTITIES.map((quantity) => ({ value: quantity, label: QUANTITY_LABELS[quantity] }))}
        change={(quantity) => change({ quantity })}
      />
      {on && map?.pending === true && <p className="evaluate-hint">{t('curvature.pending')}</p>}
      {on && range !== null && (
        <figure className="evaluate-ramp" aria-label={t('curvature.legend')}>
          <div
            className="evaluate-ramp-bar"
            style={{
              background: `linear-gradient(to right, ${CURVATURE_RAMP_CSS.join(', ')})`,
            }}
          />
          <figcaption className="evaluate-ramp-marks">
            {legendMarks(settings.quantity, range).map((mark, i) => (
              <span key={LEGEND_PLACES[i]}>{shown(mark, unit)}</span>
            ))}
          </figcaption>
          {settings.quantity === 'radius' && (
            <p className="evaluate-legend">
              <span className="evaluate-swatch" style={{ background: CURVATURE_FLAT_CSS }} />
              {t('curvature.flat')}
            </p>
          )}
        </figure>
      )}
      {on && (
        // Always in its place, with dashes beside the faces, so that the panel does not jump as the pointer moves.
        <table className="mass-table curvature-under">
          <caption>{t('curvature.underPointer')}</caption>
          <tbody>
            {(
              [
                ['curvature.k1', under?.k1, 'curvature'],
                ['curvature.k2', under?.k2, 'curvature'],
                ['curvature.gaussian', under?.gaussian, 'gaussianCurvature'],
                ['curvature.mean', under?.mean, 'curvature'],
              ] as const
            ).map(([label, value, valueUnit]) => (
              <tr key={label}>
                <th scope="row">{t(label)}</th>
                <td>{value === undefined ? '–' : shown(value, valueUnit)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      )}
      <Section title="curvature.range">
        <CheckField label="curvature.auto" checked={settings.auto} change={(checked) => fixAuto(!checked)} />
        {fixedRange !== null && <FixedRangeFields settings={settings} range={fixedRange} />}
      </Section>
      <Section title="curvature.options">
        <CheckField
          label="curvature.onlySelected"
          checked={settings.onlySelected}
          change={(onlySelected) => change({ onlySelected })}
        />
        <CheckField label="curvature.banded" checked={settings.banded} change={(banded) => change({ banded })} />
      </Section>
    </EvaluateFrame>
  );
}
