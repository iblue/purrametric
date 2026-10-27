// The reusable fields the pages of the feature settings are built from: sections, lengths with their unit in the
// field, toggle buttons, check boxes, choices as a list or as icons, and selection boxes that take objects picked in
// the 3D view.
import { type ReactNode, useId, useState } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { formatNumber, type MessageKey } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import { evaluateExpression } from './expression';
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

/** Properties of a length field. */
export interface LengthFieldProps {
  readonly label: MessageKey;
  /** The length in millimetres. */
  readonly value: number;
  /** Called with every valid value the user types: a length greater than 0, in millimetres. */
  readonly change: (value: number) => void;
  /** A control in front of the input that belongs to the length, e.g. the button that reverses its direction. */
  readonly leading?: ReactNode;
}

/** The length the user typed, in millimetres: a number or an expression with units, as for a dimension. */
function enteredLength(text: string): number | null {
  return evaluateExpression(text, 'length');
}

/**
 * A positive length in millimetres, its unit inside the field. The user types a number or an expression with units,
 * as for a dimension (see `evaluateExpression`); an invalid entry is marked and not passed on.
 */
export function LengthField({ label, value, change, leading }: LengthFieldProps) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const [text, setText] = useState(() => formatNumber(locale, value));
  const [shown, setShown] = useState(value);
  if (shown !== value) {
    // A value changed from outside (e.g. switching the extent) replaces what is shown, unless it is what was typed.
    setShown(value);
    if (enteredLength(text) !== value) {
      setText(formatNumber(locale, value));
    }
  }
  const parsed = enteredLength(text);
  const valid = parsed !== null && parsed > 0;
  // Not a wrapping label: a click on the label would also press a button in front of the input.
  const id = useId();
  return (
    <div className="pm-row">
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">
        {leading}
        <span className="pm-unit-input">
          <input
            id={id}
            className={`pm-input${valid ? '' : ' invalid'}`}
            inputMode="decimal"
            value={text}
            onChange={(event) => {
              setText(event.target.value);
              const next = enteredLength(event.target.value);
              if (next !== null && next > 0) {
                change(next);
              }
            }}
          />
          <span className="pm-unit">{t('unit.mm')}</span>
        </span>
      </span>
    </div>
  );
}

/** Properties of a toggle button. */
export interface ToggleButtonProps {
  readonly icon: IconName;
  /** What the button switches on, as its tooltip and accessible name. */
  readonly label: MessageKey;
  readonly pressed: boolean;
  readonly change: (pressed: boolean) => void;
}

/** A small button with an icon that is either pressed or not, e.g. to reverse a direction. */
export function ToggleButton({ icon, label, pressed, change }: ToggleButtonProps) {
  const t = useTranslate();
  return (
    <button
      type="button"
      className={`pm-toggle${pressed ? ' active' : ''}`}
      title={t(label)}
      aria-label={t(label)}
      aria-pressed={pressed}
      onClick={() => change(!pressed)}
    >
      <Icon name={icon} />
    </button>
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
  /** A control in front of the list that belongs to the choice, e.g. the button that reverses a direction. */
  readonly leading?: ReactNode;
}

/** One of several options. */
export function ChoiceField<T extends string>({ label, value, options, change, leading }: ChoiceFieldProps<T>) {
  const t = useTranslate();
  // Not a wrapping label: a click on the label would also press a button in front of the list.
  const id = useId();
  return (
    <div className="pm-row">
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">
        {leading}
        <select
          id={id}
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
    </div>
  );
}

/** An option of a choice shown as an icon. */
export interface IconChoiceOption<T extends string> extends ChoiceOption<T> {
  readonly icon: IconName;
}

/** Properties of a choice shown as icons. */
export interface IconChoiceFieldProps<T extends string> {
  readonly label: MessageKey;
  readonly value: T;
  readonly options: readonly IconChoiceOption<T>[];
  readonly change: (value: T) => void;
}

/** One of a few options, as a row of icon buttons with the option's name as tooltip; the chosen one is pressed. */
export function IconChoiceField<T extends string>({ label, value, options, change }: IconChoiceFieldProps<T>) {
  const t = useTranslate();
  return (
    <div className="pm-row">
      <span className="pm-label">{t(label)}</span>
      <span className="pm-field pm-segments" role="radiogroup" aria-label={t(label)}>
        {options.map((option) => (
          <button
            key={option.value}
            type="button"
            className={`pm-segment${option.value === value ? ' active' : ''}`}
            role="radio"
            aria-checked={option.value === value}
            title={t(option.label)}
            aria-label={t(option.label)}
            onClick={() => change(option.value)}
          >
            <Icon name={option.icon} />
          </button>
        ))}
      </span>
    </div>
  );
}

/** Properties of a selection box. */
export interface SelectionBoxProps<K extends FeatureKind> {
  readonly field: SelectionField<K>;
  readonly spec: SpecOf<K>;
  readonly change: (spec: SpecOf<K>) => void;
}

/** The text of an item: the short label of an object, the name of a base plane. */
function useItemText(): (item: PickedItem) => string {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  return (item) => (item.kind === 'name' ? nameLabel(item.name) : t(`plane.${item.plane}`));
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
