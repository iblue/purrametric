// The mass properties of the applied part or of the bodies owning the selection. The kernel measures; this panel
// chooses the bodies, requests the measurement and formats the answer.
import type { MassPropertiesView, Revived } from '@purrametric/protocol';
import { bodiesOf, type EvaluationQuery } from '@purrametric/store';
import { useEffect, useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { displayValue } from '../features/expression';
import { MeasureField } from '../features/fields';
import { requestErrorMessage } from '../i18n/errors';
import { formatMeasures, listText, type Locale, type Translate } from '../i18n/i18n';
import { Icon } from '../icons';
import { MessageText } from './MessageText';

/** One group of measured values, each row headed by its translated label. */
interface MeasureGroup {
  readonly title: string;
  readonly rows: readonly (readonly [string, string])[];
}

/** The formatted answer, grouped in the order in which it is read. */
function measureGroups(value: Revived<MassPropertiesView>, locale: Locale, t: Translate): MeasureGroup[] {
  const scalar = (number: number, unit: string) => `${formatMeasures(locale, [number]).join('')} ${unit}`;
  const vector = (numbers: readonly number[], labels: readonly string[], unit: string) =>
    formatMeasures(locale, numbers).map(
      (number, i) => [labels[i] ?? '', `${number}${unit ? ` ${unit}` : ''}`] as const,
    );
  const coordinates = [t('axis.x'), t('axis.y'), t('axis.z')];
  const moments = [t('mass.xx'), t('mass.yy'), t('mass.zz')];
  const products = [t('mass.xy'), t('mass.yz'), t('mass.zx')];
  const summary: [string, string][] = [
    [t('mass.density'), scalar(displayValue('density', value.density), t('unit.gPerCm3'))],
    [t('mass.area'), scalar(value.area, t('unit.mm2'))],
  ];
  const groups: MeasureGroup[] = [{ title: t('mass.summary'), rows: summary }];
  const solid = value.solids;
  if (solid !== null) {
    summary.push(
      [t('mass.volume'), scalar(solid.volume, t('unit.mm3'))],
      [t('mass.mass'), scalar(solid.mass, t('unit.g'))],
    );
    groups.push(
      { title: t('mass.center'), rows: vector(solid.center, coordinates, t('unit.mm')) },
      {
        title: t('mass.principalMoments'),
        rows: vector(solid.principalMoments, [t('mass.p1'), t('mass.p2'), t('mass.p3')], t('unit.gMm2')),
      },
      ...solid.principalAxes.map((axis, i) => ({
        title: t('mass.principalAxis', { number: i + 1 }),
        rows: vector(axis, coordinates, ''),
      })),
      {
        title: t('mass.centerInertia'),
        rows: vector([...solid.centerMoments, ...solid.centerProducts], [...moments, ...products], t('unit.gMm2')),
      },
      {
        title: t('mass.originInertia'),
        rows: vector([...solid.originMoments, ...solid.originProducts], [...moments, ...products], t('unit.gMm2')),
      },
    );
  }
  return groups;
}

/**
 * The Evaluate tool for area, volume, mass, centre of mass and inertia. With no selection it measures every body;
 * otherwise the bodies owning the selected topology, once each. Unsupported selections ask for a body instead.
 * Changes to the applied part or the density start a fresh measurement; closing the panel discards it.
 */
export function MassPropertiesPanel() {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const nameOf = useNameLabel();
  const { app, ui } = useUiContext();
  const hasSelection = useAppState((state) => state.selection.length !== 0);
  const hasBodies = useAppState((state) => state.views.Main.bodies.length !== 0);
  // Mesh refreshes and picking another face of the same body do not change the integral to ask for.
  const bodies = useAppState(
    useShallow((state) => {
      const chosen = new Set(state.selection.flatMap((name) => [...bodiesOf(state.views.Main, name)]));
      return state.views.Main.bodies.filter((body) => chosen.has(body.name)).map((body) => body.name);
    }),
  );
  const part = useAppState((state) => state.part);
  const ready = useAppState((state) => state.connection.status === 'ready' && state.mode.kind === 'model');
  const measurement = useAppState((state) => state.evaluations.massProperties);
  const density = useUi((state) => state.massDensity);
  const query = useMemo((): EvaluationQuery<'massProperties'> | null => {
    return !ready || part === null || !hasBodies || (hasSelection && bodies.length === 0)
      ? null
      : { type: 'massProperties', bodies, density };
  }, [bodies, hasBodies, hasSelection, part, ready, density]);
  useEffect(() => {
    void app.actions.evaluate('massProperties', query);
    return () => void app.actions.evaluate('massProperties', null);
  }, [app, query]);
  // The first render after a changed selection must not show the preceding measurement before its effect runs.
  const current = measurement?.query === query ? measurement : null;
  const value = current?.value?.properties ?? null;
  const groups = value === null ? [] : measureGroups(value, locale, t);
  const scope =
    query === null
      ? t('mass.pickBodies')
      : query.bodies.length === 0
        ? t('mass.allBodies')
        : listText(locale, query.bodies.map(nameOf));
  return (
    <div className="mass-panel">
      <div className="debug-title">
        <Icon name="massProperties" />
        <div className="debug-state">{t('command.massProperties')}</div>
      </div>
      <div className="mass-content">
        <MeasureField
          label="mass.density"
          unit="density"
          value={density}
          change={(massDensity) => ui.setState({ massDensity })}
        />
        <p className="mass-scope">{scope}</p>
        <div aria-live="polite" aria-busy={current?.pending ?? (query !== null && current === null)}>
          {query !== null && (current === null || current.pending) && <p>{t('mass.pending')}</p>}
          {current?.error && (
            <p role="alert">
              <MessageText message={requestErrorMessage(locale, current.error, nameOf)} />
            </p>
          )}
          {current !== null && !current.pending && current.error === null && value === null && (
            <p>{t('mass.unavailable')}</p>
          )}
          {groups.map((group) => (
            <table className="mass-table" key={group.title}>
              <caption>{group.title}</caption>
              <tbody>
                {group.rows.map(([label, number]) => (
                  <tr key={label}>
                    <th scope="row">{label}</th>
                    <td>{number}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          ))}
          {value !== null && value.solids === null && <p>{t('mass.sheetsOnly')}</p>}
        </div>
      </div>
    </div>
  );
}
