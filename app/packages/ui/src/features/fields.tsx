// The reusable fields the pages of the feature settings are built from: sections, numbers with a unit, check boxes,
// choices, and selection boxes that take objects picked in the 3D view.
import { type ReactNode, useState } from 'react';

import { useAppState, useNameText, useTranslate, useUi, useUiContext } from '../context';
import { formatNumber, type MessageKey } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import type { FeatureKind, PickedItem, SelectionField, SpecOf } from './feature-module';

/** Properties of a section. */
export interface SectionProps {
  readonly title: MessageKey;
  readonly icon?: IconName;
  readonly children: ReactNode;
}

/** A titled group of fields that can be folded. */
export function Section({ title, icon, children }: SectionProps) {
  const t = useTranslate();
  const [collapsed, setCollapsed] = useState(false);
  return (
    <div className={`pm-sec${collapsed ? ' collapsed' : ''}`}>
      <div className="pm-sec-head" onClick={() => setCollapsed(!collapsed)}>
        {icon && (
          <span className="pm-sec-icon">
            <Icon name={icon} />
          </span>
        )}
        {t(title)}
      </div>
      <div className="pm-sec-body">{children}</div>
    </div>
  );
}

/** The units a number field shows. */
export type FieldUnit = 'mm' | 'degree';

/** Properties of a number field. */
export interface NumberFieldProps {
  readonly label: MessageKey;
  readonly value: number;
  readonly unit: FieldUnit;
  /** Called with every valid value the user types: a finite number greater than 0. */
  readonly change: (value: number) => void;
}

/**
 * Reads a number as the user typed it, with a point or a comma as the decimal separator.
 *
 * # Errors
 * Returns none for anything but a finite number.
 */
export function parseNumber(text: string): number | null {
  const normalized = text.trim().replace(',', '.');
  if (normalized === '') {
    return null;
  }
  const value = Number(normalized);
  return Number.isFinite(value) ? value : null;
}

/** A positive number with its unit; an invalid entry is marked and not passed on. */
export function NumberField({ label, value, unit, change }: NumberFieldProps) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const [text, setText] = useState(() => formatNumber(locale, value));
  const [shown, setShown] = useState(value);
  if (shown !== value) {
    // A value changed from outside (e.g. switching the extent) replaces what is shown, unless it is what was typed.
    setShown(value);
    if (parseNumber(text) !== value) {
      setText(formatNumber(locale, value));
    }
  }
  const parsed = parseNumber(text);
  const valid = parsed !== null && parsed > 0;
  return (
    <label className="pm-row">
      <span className="pm-label">{t(label)}</span>
      <span className="pm-field">
        <input
          className={`pm-input${valid ? '' : ' invalid'}`}
          inputMode="decimal"
          value={text}
          onChange={(event) => {
            setText(event.target.value);
            const next = parseNumber(event.target.value);
            if (next !== null && next > 0) {
              change(next);
            }
          }}
        />
        <span className="pm-unit">{t(unit === 'mm' ? 'unit.mm' : 'unit.degree')}</span>
      </span>
    </label>
  );
}

/** Properties of a check box. */
export interface CheckFieldProps {
  readonly label: MessageKey;
  readonly checked: boolean;
  readonly change: (checked: boolean) => void;
}

/** A check box with its label. */
export function CheckField({ label, checked, change }: CheckFieldProps) {
  const t = useTranslate();
  return (
    <label className="pm-check">
      <input type="checkbox" checked={checked} onChange={(event) => change(event.target.checked)} />
      {t(label)}
    </label>
  );
}

/** An option of a choice. */
export interface ChoiceOption<T extends string> {
  readonly value: T;
  readonly label: MessageKey;
}

/** Properties of a choice. */
export interface ChoiceFieldProps<T extends string> {
  readonly label: MessageKey;
  readonly value: T;
  readonly options: readonly ChoiceOption<T>[];
  readonly change: (value: T) => void;
}

/** One of several options. */
export function ChoiceField<T extends string>({ label, value, options, change }: ChoiceFieldProps<T>) {
  const t = useTranslate();
  return (
    <label className="pm-row">
      <span className="pm-label">{t(label)}</span>
      <span className="pm-field">
        <select
          className="pm-input"
          value={value}
          onChange={(event) => {
            const chosen = options.find((option) => option.value === event.target.value);
            if (chosen) {
              change(chosen.value);
            }
          }}
        >
          {options.map((option) => (
            <option key={option.value} value={option.value}>
              {t(option.label)}
            </option>
          ))}
        </select>
      </span>
    </label>
  );
}

/** Properties of a selection box. */
export interface SelectionBoxProps<K extends FeatureKind> {
  readonly field: SelectionField<K>;
  readonly spec: SpecOf<K>;
  readonly change: (spec: SpecOf<K>) => void;
}

/** The text of an item. */
function useItemText(): (item: PickedItem) => string {
  const t = useTranslate();
  const nameText = useNameText();
  return (item) => (item.kind === 'name' ? nameText(item.name) : t(`plane.${item.plane}`));
}

/**
 * The objects of a selection field. Clicking the box makes it the active field, which receives the picks of the 3D
 * view; hovering an item emphasizes its object.
 */
export function SelectionBox<K extends FeatureKind>({ field, spec, change }: SelectionBoxProps<K>) {
  const t = useTranslate();
  const { ui, app } = useUiContext();
  const active = useUi((state) => state.activeField === field.id);
  const hover = useAppState((state) => state.hover);
  const text = useItemText();
  const items = field.items(spec);
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t(field.label)}</div>
      <div
        className={`pm-selbox${active ? ' active' : ''}`}
        role="listbox"
        aria-label={t(field.label)}
        onClick={() => ui.setState({ activeField: field.id })}
      >
        {items.length === 0 && <div className="pm-selhint">{t(field.hint)}</div>}
        {items.map((item) => {
          const name = item.kind === 'name' ? item.name : null;
          return (
            <div
              key={item.kind === 'name' ? item.name : item.plane}
              className={`pm-selitem${name !== null && name === hover ? ' hover' : ''}`}
              role="option"
              aria-selected="true"
              onPointerEnter={() => app.actions.setHover(name)}
              onPointerLeave={() => app.actions.setHover(null)}
            >
              <span>{text(item)}</span>
              <button
                className="pm-x"
                title={t('pm.removeItem')}
                aria-label={t('pm.removeItem')}
                onClick={(event) => {
                  event.stopPropagation();
                  change(field.remove(spec, item));
                }}
              >
                {t('pm.removeSymbol')}
              </button>
            </div>
          );
        })}
      </div>
    </div>
  );
}
