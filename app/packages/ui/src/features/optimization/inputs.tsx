// Shared inputs of the study page. Engineering values retain the number and chosen unit.
// Model directions use dimensionless components, with the physical magnitude entered separately.

import type { EngineeringUnit } from '@purrametric/protocol';
import type { ReactNode } from 'react';

import { useTranslate, useUiContext } from '../../context';
import type { MessageKey } from '../../i18n/i18n';
import { Icon } from '../../icons';
import { MeasureField } from '../fields';
import type { FeaturePageProps } from '../feature-module';
import type { Magnitude, Triple } from './definition';

export type Editor = Pick<FeaturePageProps<'optimizeTopology'>, 'spec' | 'change'>;

/** One component per direction. The same row edits properties on principal material axes. */
export function Components({
  label,
  values,
  pair = false,
  positive = false,
  change,
}: {
  readonly label: MessageKey;
  readonly values: Triple;
  readonly pair?: boolean;
  readonly positive?: boolean;
  readonly change: (values: Triple) => void;
}) {
  const t = useTranslate();
  const labels = pair ? (['opt.xy', 'opt.yz', 'opt.zx'] as const) : (['axis.x', 'axis.y', 'axis.z'] as const);
  return (
    <fieldset className="opt-components">
      <legend>{t(label)}</legend>
      {labels.map((axis, i) => (
        <MeasureField
          key={axis}
          label={axis}
          unit="factor"
          suffix={null}
          value={values[i] ?? 0}
          range={positive ? 'positive' : 'any'}
          change={(value) => {
            const next: [number, number, number] = [...values];
            next[i] = value;
            change(next);
          }}
        />
      ))}
    </fieldset>
  );
}

/** A measured quantity and its unit. Changing the unit assigns it to the displayed number. */
export function Quantity({
  label,
  measure,
  units,
  signed = false,
  invalid = false,
  change,
}: {
  readonly label: MessageKey;
  readonly measure: Magnitude;
  readonly units: readonly EngineeringUnit[];
  readonly signed?: boolean;
  readonly invalid?: boolean;
  readonly change: (next: Magnitude) => void;
}) {
  const t = useTranslate();
  return (
    <div className="opt-quantity">
      <MeasureField
        label={label}
        unit="factor"
        range={signed ? 'any' : 'positive'}
        value={measure.value}
        invalid={invalid}
        change={(value) => change({ ...measure, value })}
        suffix={
          <select
            className="pm-input"
            aria-label={t('opt.unit')}
            title={t('opt.unitHint')}
            value={measure.unit}
            onChange={(event) => {
              const unit = units.find((u) => u === event.target.value);
              if (unit) change({ ...measure, unit });
            }}
          >
            {units.map((unit) => (
              <option key={unit} value={unit}>
                {t(`opt.unit.${unit}`)}
              </option>
            ))}
          </select>
        }
      />
    </div>
  );
}

/** A repeatable set of settings with an individual remove action. */
export function Entry({
  title,
  index,
  remove,
  children,
}: {
  readonly title: MessageKey;
  readonly index: number;
  readonly remove: () => void;
  readonly children: ReactNode;
}) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const name = t('opt.entry', { kind: t(title), index: index + 1 });
  const label = t('opt.remove', { name });
  return (
    <section className="opt-entry" aria-label={name}>
      <header>
        <strong>{name}</strong>
        <button
          type="button"
          className="opt-delete"
          title={label}
          aria-label={label}
          onClick={() => {
            ui.setState({ activeField: null });
            remove();
          }}
        >
          <Icon name="trash" />
        </button>
      </header>
      {children}
    </section>
  );
}

/** A button adding a new editable entry. */
export function Add({ label, run }: { readonly label: MessageKey; readonly run: () => void }) {
  const t = useTranslate();
  return (
    <button type="button" className="pm-btn opt-add" onClick={run}>
      {t(label)}
    </button>
  );
}
