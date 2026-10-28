// The reusable fields the pages of the feature settings are built from: sections, lengths and angles with their unit
// in the field (stepped by the wheel), toggle buttons, check boxes, choices as a list or as icons, and selection boxes
// that take objects picked in the 3D view.
import { type ReactNode, useEffect, useEffectEvent, useId, useState } from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { formatNumber, type MessageKey } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import { displayValue, evaluateExpression, type ExpressionUnit, wireValue } from './expression';
import type { PickedItem, SpecField } from './feature-module';
import { stepped, WheelSteps } from './stepping';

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

/** Properties of a field of a length or an angle. */
export interface MeasureFieldProps {
  readonly label: MessageKey;
  /** Whether the value is a length (millimetres) or an angle (degrees on the page, radians in the value). */
  readonly unit: ExpressionUnit;
  /** The value on the wire: millimetres or radians. */
  readonly value: number;
  /** Called with every valid value the user types: one greater than 0, on the wire. */
  readonly change: (value: number) => void;
  /** A control in front of the input that belongs to the value, e.g. the button that reverses its direction. */
  readonly leading?: ReactNode;
}

/** The unit shown in a field of each kind of value. */
export const UNIT_LABELS: Readonly<Record<ExpressionUnit, MessageKey>> = { length: 'unit.mm', angle: 'unit.deg' };

/** The value the user typed, on the wire: a number or an expression with units, as for a dimension. */
function entered(text: string, unit: ExpressionUnit): number | null {
  const value = evaluateExpression(text, unit);
  return value === null ? null : wireValue(unit, value);
}

/**
 * Steps the value by the wheel turned over the input (see `WheelSteps` and `stepped`): a millimetre or a degree per
 * notch, up when turned away from the user. The wheel does not scroll the page meanwhile.
 */
function useWheelSteps(
  input: HTMLInputElement | null,
  unit: ExpressionUnit,
  value: number,
  change: (v: number) => void,
) {
  const turned = useEffectEvent((event: WheelEvent, wheel: WheelSteps) => {
    event.preventDefault();
    const steps = wheel.steps(event);
    const next = steps === 0 ? value : stepped(unit, value, steps);
    if (next !== value) {
      change(next);
    }
  });
  useEffect(() => {
    if (input === null) {
      return;
    }
    const wheel = new WheelSteps();
    const listener = (event: WheelEvent) => turned(event, wheel);
    // Not passive, so that the wheel changes the value instead of scrolling the page.
    input.addEventListener('wheel', listener, { passive: false });
    return () => input.removeEventListener('wheel', listener);
  }, [input]);
}

/**
 * A positive length or angle, its unit inside the field. The user types a number or an expression with units, as for a
 * dimension (see `evaluateExpression`); an invalid entry is marked and not passed on. The wheel over the input steps
 * the value by a millimetre or a degree.
 */
export function MeasureField({ label, unit, value, change, leading }: MeasureFieldProps) {
  const t = useTranslate();
  const [input, setInput] = useState<HTMLInputElement | null>(null);
  useWheelSteps(input, unit, value, change);
  const locale = useUi((state) => state.locale);
  const [text, setText] = useState(() => formatNumber(locale, displayValue(unit, value)));
  const [shown, setShown] = useState(value);
  if (shown !== value) {
    // A value changed from outside (e.g. switching the extent) replaces what is shown, unless it is what was typed.
    setShown(value);
    if (entered(text, unit) !== value) {
      setText(formatNumber(locale, displayValue(unit, value)));
    }
  }
  const parsed = entered(text, unit);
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
            ref={setInput}
            className={`pm-input${valid ? '' : ' invalid'}`}
            inputMode="decimal"
            value={text}
            onChange={(event) => {
              setText(event.target.value);
              const next = entered(event.target.value, unit);
              if (next !== null && next > 0) {
                change(next);
              }
            }}
          />
          <span className="pm-unit">{t(UNIT_LABELS[unit])}</span>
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
export interface SelectionBoxProps<S> {
  readonly field: SpecField<S>;
  readonly spec: S;
  readonly change: (spec: S) => void;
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
export function SelectionBox<S>({ field, spec, change }: SelectionBoxProps<S>) {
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
