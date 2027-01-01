// The reusable fields the pages of the feature settings are built from: sections, lengths and angles with their unit
// in the field (stepped by the wheel), whole numbers typed in (both also as expressions the kernel evaluates), toggle
// buttons, check boxes, choices as a list, as icons or as a list with icons, values shown as they are, selection boxes
// that take objects picked in the 3D view, and lists of objects the page only shows.
import type { FeatureParameter, NameId, NumberKindView, Revived } from '@purrametric/protocol';
import { expressionOf, sameParameter } from '@purrametric/store';
import {
  type ChangeEvent,
  type KeyboardEvent,
  type ReactNode,
  type UIEvent,
  useEffect,
  useEffectEvent,
  useId,
  useRef,
  useState,
} from 'react';

import { useAppState, useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { errorMessage } from '../i18n/errors';
import { formatEntry, formatNumber, type MessageKey, messageText } from '../i18n/i18n';
import { Icon, type IconName } from '../icons';
import { inTurn } from '../sketch-turn';
import {
  displayValue,
  drivenText,
  errorPlace,
  evaluatedWireValue,
  type ExpressionUnit,
  numberKind,
  plainNumber,
  plainWireValue,
  rangeRefusal,
  type ValueRange,
  withinRange,
} from './expression';
import { type Evaluation, useEvaluation } from './evaluation';
import { itemName, type ListedField, type PickedItem } from './feature-module';
import { stepped, WheelSteps } from './stepping';

/** Properties of a section. */
export interface SectionProps {
  readonly title: MessageKey;
  readonly icon?: IconName;
  /** Whether the section is folded until the user opens it; open by default. */
  readonly closed?: boolean;
  /** A control at the end of the title, e.g. a button that copies the section; a press on it does not fold. */
  readonly action?: ReactNode;
  readonly children: ReactNode;
}

/** A titled group of fields that can be folded. */
export function Section({ title, icon, closed = false, action, children }: SectionProps) {
  const t = useTranslate();
  const [collapsed, setCollapsed] = useState(closed);
  return (
    <div className={`pm-sec${collapsed ? ' collapsed' : ''}`}>
      <div className="pm-sec-head" onClick={() => setCollapsed(!collapsed)}>
        {icon && (
          <span className="pm-sec-icon">
            <Icon name={icon} />
          </span>
        )}
        {t(title)}
        {action !== undefined && (
          <span className="pm-sec-action" onClick={(event) => event.stopPropagation()}>
            {action}
          </span>
        )}
      </div>
      <div className="pm-sec-body">{children}</div>
    </div>
  );
}

/** Properties of a field of a length, an angle or a density. */
export interface MeasureFieldProps {
  readonly label: MessageKey;
  /** The quantity and its input unit: mm, degrees or g/cm³; angles and densities are converted for the wire. */
  readonly unit: ExpressionUnit;
  /** Optional physical unit text or selector following the numeric entry. */
  readonly suffix?: ReactNode;
  /** The value on the wire: millimetres, radians or g/mm³; none for a value that is absent (see `absent`). */
  readonly value: number | null;
  /** Called with every valid value the user types: one of `range`, on the wire. */
  readonly change: (value: number) => void;
  /** For a value that may be absent: what an empty field stands for (see `AbsentValue`). */
  readonly absent?: AbsentValue | undefined;
  /** The values the field accepts; by default `positive`, the range of lengths and of the angles of a turn. */
  readonly range?: ValueRange;
  /** A control in front of the input that belongs to the value, e.g. the button that reverses its direction. */
  readonly leading?: ReactNode;
  /** Whether the value is why the feature failed: the field is marked, as an invalid entry is. */
  readonly invalid?: boolean;
  /**
   * The number of the feature of the open page the field enters, if it is one: an expression typed into it goes with
   * the draft (see `FeatureDraft.expressions`), and an expression the number follows is shown. Without it the field
   * only takes the value of what is typed, e.g. outside the part.
   */
  readonly number?: Revived<FeatureParameter> | undefined;
  /** What keeps the expression the value follows, for one that is none of a feature, e.g. of a pattern of a sketch. */
  readonly driver?: NumberDriver;
}

/**
 * A value that may be absent, as a field of it stands for it while it is empty. Without one an empty field is an entry
 * the field does not take.
 */
export interface AbsentValue {
  /**
   * The value the empty field shows in its place and stands for, on the wire, e.g. the value the kernel takes where
   * none is given. Every entry into the empty field starts from it: the wheel steps from it, and an expression makes
   * the value present at it until the kernel's value of the expression replaces it.
   */
  readonly shown: number;
  /** Called when the user empties the field: the value goes. */
  readonly clear: () => void;
}

/** The unit shown in a field of each kind of value. */
export const UNIT_LABELS: Readonly<Record<ExpressionUnit, MessageKey>> = {
  length: 'unit.mm',
  angle: 'unit.deg',
  density: 'unit.gPerCm3',
  curvature: 'unit.perMm',
  gaussianCurvature: 'unit.perMm2',
  percent: 'unit.percent',
  factor: 'unit.factor',
  revolutions: 'unit.revolutions',
};

/**
 * Steps the value by the wheel turned over the input (see `WheelSteps` and `stepped`): a millimetre or a degree per
 * notch, up when turned away from the user. The wheel does not scroll the page meanwhile. A number that follows an
 * expression is not stepped: its value is the expression's.
 */
function useWheelSteps(
  input: HTMLInputElement | null,
  unit: ExpressionUnit,
  range: ValueRange,
  value: number | null,
  change: (v: number) => void,
  driven: boolean,
) {
  const turned = useEffectEvent((event: WheelEvent, wheel: WheelSteps) => {
    event.preventDefault();
    if (value === null) {
      return;
    }
    const steps = wheel.steps(event);
    const next = steps === 0 || driven ? value : stepped(unit, value, steps, range);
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

/** Where the expression a number follows is kept until OK, e.g. in the draft of the page the field is on. */
export interface NumberDriver {
  /** The expression of variables the number follows; none if it follows none. */
  readonly expression: string | null;
  /**
   * Called with every expression the user types, before the kernel has its value, and with none for a plain number and
   * for an expression that turns out to name no variable, of which only its value counts.
   */
  readonly change: (expression: string | null) => void;
}

/** What keeps the expression of a number of the feature of the open page, its draft; none for no such number. */
function useDraftDriver(number: Revived<FeatureParameter> | undefined): NumberDriver | undefined {
  const { app } = useUiContext();
  const expression = useAppState((state) =>
    number === undefined || state.mode.kind !== 'editFeature'
      ? null
      : expressionOf(state.mode.draft.expressions, number),
  );
  return number && { expression, change: (text) => app.actions.setExpression(number, text) };
}

/** What a field of a number needs to know of its number (see `useNumberEntry`). */
interface NumberEntryOptions {
  /** The kind the kernel evaluates an expression typed into the field as. */
  readonly kind: NumberKindView;
  /** The number of the feature of the open page the field enters, if it is one. */
  readonly number: Revived<FeatureParameter> | undefined;
  /** What keeps the expression of a number that is none of a feature; none for a field that only takes values. */
  readonly driver?: NumberDriver | undefined;
  /** The value on the wire; none for a number that is absent, which an empty field stands for (see `absent`). */
  readonly value: number | null;
  /** For a number that may be absent: what an empty field stands for. */
  readonly absent: AbsentValue | undefined;
  /** The text of a value on the wire as the field shows it. */
  readonly format: (value: number) => string;
  /** Whether `text` is a plain number, which the field takes without the kernel. */
  readonly isPlain: (text: string) => boolean;
  /** The value on the wire of a plain number `text`, none if the field does not take it. */
  readonly plain: (text: string) => number | null;
  /** The value on the wire of the kernel's evaluation of an expression, none if the field does not take it. */
  readonly evaluated: (value: number) => number | null;
  /** What the field says of an entry that is no number it takes. */
  readonly refusal: string;
  /** Called with every value the field takes. */
  readonly change: (value: number) => void;
}

/** What a field of a number shows (see `useNumberEntry`). */
interface NumberEntry {
  /** The properties of the input. */
  readonly input: {
    readonly ref: (input: HTMLInputElement | null) => void;
    readonly value: string;
    readonly onChange: (event: ChangeEvent<HTMLInputElement>) => void;
    readonly onFocus: () => void;
    readonly onBlur: () => void;
    readonly onScroll: (event: UIEvent<HTMLInputElement>) => void;
  };
  /** The input element, once it is mounted. */
  readonly element: HTMLInputElement | null;
  /** Whether the entry is not taken: no number of the field, or an expression with an error. */
  readonly invalid: boolean;
  /** Why the entry is not taken, for the tooltip of the input; none for one that is. */
  readonly error: string | null;
  /** Whether the kernel's answer for the expression typed is awaited. */
  readonly pending: boolean;
  /** Where the error lies in the text shown, as the start and end of its characters; none without a placed error. */
  readonly place: readonly [number, number] | null;
  /** The text the field shows, which `place` counts in. */
  readonly shown: string;
  /** How far the text of the input is scrolled to the left, in CSS pixels, so that the mark of `place` follows it. */
  readonly scrolled: number;
  /** The expression of variables the number follows while the field is not being edited, none if it follows none. */
  readonly driven: string | null;
  /** Whether the number follows an expression of variables, edited or not. */
  readonly follows: boolean;
}

/**
 * What a field of a number does with what the user types. A plain number is taken as it is, in the unit of the field.
 * Anything more is an expression: the field asks the kernel for its value (`useEvaluation`), is pending until the
 * answer, and then takes the value or marks the error at its place in the text. A field whose number can follow an
 * expression (`NumberDriver`) also puts it into the draft of the page at once, so that a commit before the answer sends
 * the text; an expression that names no variable leaves only its value once the kernel has answered. A field holds its
 * number while it holds text: a number that may be absent (see `absent`) is absent while its field is empty, and an
 * entry into the empty field makes it present, an expression at the value the field showed in its place, which the
 * kernel replaces with the value of the expression within every preview and edit. A number that follows an expression
 * shows its value with the mark Σ, and `=` with the expression while it is edited. The place of an error is marked
 * under the text (`ErrorPlaceMark`); the caret and the selection stay the user's, so that an answer arriving while the
 * user types never turns the next keystroke into a replacement. While a field shows an entry it does not take, what it
 * belongs to cannot be applied (see `UiState.untakenEntries`).
 */
function useNumberEntry(options: NumberEntryOptions): NumberEntry {
  const { ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameLabel = useNameLabel();
  const { kind, number, value, format, isPlain, plain } = options;
  const ofFeature = useDraftDriver(number);
  const driver = options.driver ?? ofFeature;
  const expression = driver?.expression ?? null;
  // The kernel refused the expression of the number with the preview of the draft.
  const refused = useAppState((state) => {
    if (number === undefined || state.mode.kind !== 'editFeature' || state.mode.draft.preview.status !== 'refused') {
      return null;
    }
    const { error } = state.mode.draft.preview;
    return error.type === 'expression' && error.number !== null && sameParameter(error.number, number)
      ? error.error
      : null;
  });
  const [element, setElement] = useState<HTMLInputElement | null>(null);
  const { absent } = options;
  // The text of a value: empty for an absent one.
  const textOf = (wire: number | null) => (wire === null ? '' : format(wire));
  const [text, setText] = useState(() => textOf(value));
  const [focused, setFocused] = useState(false);
  // The value of the text typed, which a change from outside does not replace.
  const [typed, setTyped] = useState<number | null>(value);
  const [shown, setShown] = useState(value);
  if (shown !== value) {
    // A value changed from outside (e.g. switching the extent) replaces what is shown, unless it is what was typed.
    setShown(value);
    if (value !== typed) {
      setText(textOf(value));
      setTyped(value);
    }
  }
  const empty = text.trim() === '';
  const plainText = isPlain(text) || empty;
  // The kernel's value is taken as typed; an expression that names no variable leaves only its value.
  const answered = (answer: Evaluation) => {
    if (answer.status !== 'value') {
      return;
    }
    const next = options.evaluated(answer.value);
    setTyped(next);
    if (next === null) {
      return;
    }
    if (next !== value) {
      options.change(next);
    }
    if (!answer.namesVariable && expression === text) {
      driver?.change(null);
    }
  };
  const evaluation = useEvaluation(plainText ? null : text, kind, answered);
  const failure = evaluation.status === 'error' ? evaluation.error : null;
  const error = failure ?? refused;
  const [scrolled, setScrolled] = useState(0);
  // An empty field is taken where the number may be absent.
  const untaken = plainText
    ? !(empty && absent !== undefined) && plain(text) === null
    : evaluation.status === 'value' && options.evaluated(evaluation.value) === null;
  const invalid = untaken || error !== null;
  const id = useId();
  useEffect(() => {
    if (!invalid) {
      return;
    }
    ui.setState(({ untakenEntries }) => ({ untakenEntries: new Set(untakenEntries).add(id) }));
    return () =>
      ui.setState(({ untakenEntries }) => ({
        untakenEntries: new Set([...untakenEntries].filter((other) => other !== id)),
      }));
  }, [ui, invalid, id]);
  // Out of the field an expression shows its value; one with an error has none and stays as it was typed, or, where it
  // was not typed here, is shown as for editing.
  const left = focused ? null : expression;
  const driven = error === null ? left : null;
  const shownText =
    driven !== null && value !== null ? format(value) : left !== null && plainText ? drivenText(left) : text;
  return {
    input: {
      ref: setElement,
      value: shownText,
      onChange: (event) => {
        const next = event.target.value;
        setText(next);
        if (next.trim() === '' && absent !== undefined) {
          // The number goes, and the draft drops its expression with it.
          setTyped(null);
          absent.clear();
          return;
        }
        if (isPlain(next) || next.trim() === '') {
          const own = plain(next);
          setTyped(own);
          if (own !== null) {
            options.change(own);
          }
          if (expression !== null) {
            driver?.change(null);
          }
          return;
        }
        // An expression: its value comes from the kernel. An absent number becomes present at the value the empty
        // field stood for, so that the expression goes with the draft at once, as for every other number.
        if (value === null && absent !== undefined) {
          setTyped(absent.shown);
          options.change(absent.shown);
        }
        driver?.change(next);
      },
      onFocus: () => {
        setFocused(true);
        if (expression !== null) {
          setText(drivenText(expression));
        }
      },
      onBlur: () => setFocused(false),
      onScroll: (event) => setScrolled(event.currentTarget.scrollLeft),
    },
    element,
    invalid,
    error:
      error === null ? (untaken ? options.refusal : null) : messageText(errorMessage(locale, error, nameLabel, text)),
    pending: evaluation.status === 'pending',
    place: error === null || shownText !== text ? null : errorPlace(error, text),
    shown: shownText,
    scrolled,
    driven,
    follows: expression !== null,
  };
}

/** Properties of the marks of a field of a number: the expression it follows and whether its value is awaited. */
interface EntryMarksProps {
  readonly entry: NumberEntry;
}

/** Properties of the mark of the place of an error in the text of a field. */
export interface ErrorPlaceMarkProps {
  /** The text the field shows. */
  readonly text: string;
  /** Where the error lies in `text`, as the start and end of its characters; none for no mark. */
  readonly place: readonly [number, number] | null;
  /** How far the text of the field is scrolled to the left, in CSS pixels. */
  readonly scrolled: number;
}

/**
 * The mark under the characters of an error in the text of a field: a copy of the text laid over the input, invisible
 * but for the underline of the error's characters, in the input's font and padding. An error at the end of the text
 * (e.g. an operand missing) is marked as one character's width after it. It takes no pointer and no focus.
 */
export function ErrorPlaceMark({ text, place, scrolled }: ErrorPlaceMarkProps) {
  if (place === null) {
    return null;
  }
  const [start, end] = place;
  const marked = text.slice(start, end);
  return (
    <span className="pm-input pm-error-place" aria-hidden="true">
      <span style={{ transform: `translateX(${-scrolled}px)` }}>
        {text.slice(0, start)}
        <span className="pm-error-chars">{marked === '' ? '\u00a0' : marked}</span>
      </span>
    </span>
  );
}

/** The mark Σ of a field whose number follows an expression, with the expression as its tooltip. */
function DrivenMark({ entry }: EntryMarksProps) {
  const t = useTranslate();
  if (entry.driven === null) {
    return null;
  }
  return (
    <span className="pm-driven" title={t('field.driven', { expression: entry.driven })}>
      {t('field.drivenMark')}
    </span>
  );
}

/** The class of the input of a field of a number: invalid, or pending until the kernel answers. */
function entryClass(entry: NumberEntry, invalid: boolean): string {
  return `pm-input${entry.invalid || invalid ? ' invalid' : ''}${entry.pending ? ' pending' : ''}`;
}

/**
 * A length or an angle of a range (positive unless the field says otherwise), its unit inside the field. The user
 * types a plain number in the unit of the field, or an expression the kernel evaluates (see `useNumberEntry`); an
 * entry without a value or outside the range is marked and not passed on. The wheel over the input steps the value by
 * a millimetre or a degree.
 */
export function MeasureField({
  label,
  unit,
  value,
  change,
  absent,
  range = 'positive',
  leading,
  suffix,
  invalid = false,
  number,
  driver,
}: MeasureFieldProps) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const format = (wire: number) => formatEntry(locale, displayValue(unit, wire));
  const refusal = rangeRefusal(range);
  // The degree sign follows its number without a space, every other unit after one.
  const bound = (wire: number) => `${format(wire)}${unit === 'angle' ? '' : ' '}${t(UNIT_LABELS[unit])}`;
  const entry = useNumberEntry({
    kind: numberKind(unit),
    number,
    driver,
    value,
    absent,
    format,
    isPlain: (text) => plainNumber(text) !== null,
    plain: (text) => plainWireValue(text, unit, range),
    evaluated: (evaluated) => {
      const wire = evaluatedWireValue(unit, evaluated);
      return withinRange(range, wire) ? wire : null;
    },
    refusal: t(refusal.key, { low: bound(refusal.low), high: bound(refusal.high) }),
    change,
  });
  // The wheel steps from the value, or from what an empty field shows in its place.
  useWheelSteps(entry.element, unit, range, value ?? absent?.shown ?? null, change, entry.follows);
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
            {...entry.input}
            className={entryClass(entry, invalid)}
            aria-invalid={entry.invalid || invalid}
            aria-busy={entry.pending}
            title={entry.error ?? undefined}
            inputMode="decimal"
            placeholder={absent === undefined ? undefined : format(absent.shown)}
          />
          <ErrorPlaceMark text={entry.shown} place={entry.place} scrolled={entry.scrolled} />
          <span className="pm-unit">
            <DrivenMark entry={entry} />
            {suffix === undefined && t(UNIT_LABELS[unit])}
          </span>
        </span>
        {suffix}
      </span>
    </div>
  );
}

/** Properties of a whole number typed in. */
export interface WholeNumberFieldProps {
  readonly label: MessageKey;
  readonly value: number;
  /** The least value allowed. */
  readonly min: number;
  /** The largest value allowed; without it none is too large. */
  readonly max?: number;
  readonly change: (value: number) => void;
  /** Whether the value is why the feature failed: the field is marked, as an invalid entry is. */
  readonly invalid?: boolean;
  /** The number of the feature of the open page the field enters, if it is one (see `MeasureFieldProps.number`). */
  readonly number?: Revived<FeatureParameter> | undefined;
  /** What keeps the expression the number follows, for one that is none of a feature, e.g. of a pattern of a sketch. */
  readonly driver?: NumberDriver;
}

/**
 * The whole number `text` stands for if it is one of at least `min` and at most `max`, digits alone; none otherwise.
 *
 * # Preconditions
 * None.
 */
export function enteredWholeNumber(text: string, min: number, max = Number.MAX_SAFE_INTEGER): number | null {
  const trimmed = text.trim();
  if (!/^\d+$/.test(trimmed)) {
    return null;
  }
  const value = Number(trimmed);
  return Number.isSafeInteger(value) && value >= min && value <= max ? value : null;
}

/**
 * A whole number of at least `min` and at most `max`, typed in, e.g. the number of instances of a pattern, or an
 * expression the kernel evaluates as a count (see `useNumberEntry`). An entry that is no such number is marked and not
 * passed on.
 */
export function WholeNumberField({
  label,
  value,
  min,
  max = Number.MAX_SAFE_INTEGER,
  change,
  invalid = false,
  number,
  driver,
}: WholeNumberFieldProps) {
  const t = useTranslate();
  const entry = useNumberEntry({
    kind: 'count',
    number,
    driver,
    value,
    absent: undefined,
    format: String,
    isPlain: (text) => /^\s*\d+\s*$/.test(text),
    plain: (text) => enteredWholeNumber(text, min, max),
    evaluated: (count) => (count >= min && count <= max ? count : null),
    refusal: t(max === Number.MAX_SAFE_INTEGER ? 'entry.whole' : 'entry.wholeTo', { low: min, high: max }),
    change,
  });
  const id = useId();
  return (
    <div className="pm-row">
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">
        <span className="pm-unit-input">
          <input
            id={id}
            {...entry.input}
            className={entryClass(entry, invalid)}
            aria-invalid={entry.invalid || invalid}
            aria-busy={entry.pending}
            title={entry.error ?? undefined}
            inputMode="numeric"
          />
          <ErrorPlaceMark text={entry.shown} place={entry.place} scrolled={entry.scrolled} />
          <span className="pm-unit">
            <DrivenMark entry={entry} />
          </span>
        </span>
      </span>
    </div>
  );
}

/** Properties of the button that reverses a direction. */
export interface DirectionToggleProps {
  readonly pressed: boolean;
  readonly change: (pressed: boolean) => void;
  /** What it reverses, as its tooltip; by default the direction of the feature. */
  readonly label?: MessageKey;
  /** What each state means, as its tooltip instead of the label, where the label alone does not say it. */
  readonly hint?: MessageKey;
}

/** A small button with the flip icon that is either pressed or not: it reverses a direction or a side of a feature. */
export function DirectionToggle({ pressed, change, label = 'pm.reverse', hint }: DirectionToggleProps) {
  const t = useTranslate();
  return (
    <button
      type="button"
      className={`pm-toggle${pressed ? ' active' : ''}`}
      title={t(hint ?? label)}
      aria-label={t(label)}
      aria-pressed={pressed}
      onClick={() => change(!pressed)}
    >
      <Icon name="flip" />
    </button>
  );
}

/** Properties of a field of a string the user types. */
export interface TextFieldProps {
  readonly label: MessageKey;
  readonly value: string;
  /** Whether the string may have several lines (Enter begins a new one). */
  readonly multiline?: boolean;
  /** Whether the user types in the field now: it takes the focus with its whole string selected when this becomes true. */
  readonly focused?: boolean;
  readonly change: (value: string) => void;
  /** The user leaves the field, other than by Escape. */
  readonly leave?: () => void;
  /** The user leaves the field by Escape. */
  readonly cancel?: () => void;
}

/** A string the user types, e.g. the text of a sketch, with its label. */
export function TextField({ label, value, multiline = false, focused = false, change, leave, cancel }: TextFieldProps) {
  const t = useTranslate();
  const id = useId();
  const [field, setField] = useState<HTMLInputElement | HTMLTextAreaElement | null>(null);
  /** Whether Escape is what leaves the field now. */
  const escaped = useRef(false);
  useEffect(() => {
    if (focused) {
      field?.focus();
      field?.select();
    }
  }, [focused, field]);
  const properties = {
    id,
    className: 'pm-input',
    value,
    ref: setField,
    onChange: (event: ChangeEvent<HTMLInputElement | HTMLTextAreaElement>) => change(event.target.value),
    onBlur: () => {
      const left = escaped.current ? cancel : leave;
      escaped.current = false;
      left?.();
    },
    onKeyDown: (event: KeyboardEvent) => {
      if (event.key === 'Escape' && cancel !== undefined) {
        event.stopPropagation();
        escaped.current = true;
        field?.blur();
      }
    },
  };
  return (
    <div className="pm-row">
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">{multiline ? <textarea {...properties} /> : <input {...properties} />}</span>
    </div>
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

/** Properties of a value shown as it is. */
export interface ValueRowProps {
  readonly label: MessageKey;
  /** The value, e.g. a code the kernel sends to be shown as it is (the size of a standard thread). */
  readonly value: ReactNode;
}

/** A value with its label that the page shows and the user does not type. */
export function ValueRow({ label, value }: ValueRowProps) {
  const t = useTranslate();
  return (
    <div className="pm-row">
      <span className="pm-label">{t(label)}</span>
      <span className="pm-field">{value}</span>
    </div>
  );
}

/** Properties of a field that reads a file of text. */
export interface FileFieldProps {
  readonly label: MessageKey;
  /** What choosing a file does, the tooltip of the button. */
  readonly hint: MessageKey;
  /** The extensions the chooser offers, separated by commas (e.g. `.step,.stp`). */
  readonly accept: string;
  /** What the field shows beside the button: what the file read is called, empty before one is read. */
  readonly shown: string;
  /** Takes the file the user chose: its name and its content. */
  readonly read: (name: string, content: string) => void;
}

/**
 * The field that reads a file of text: the button that lets the user choose one, and what the file read is called. A
 * choice that is cancelled, or a file the browser cannot read, changes nothing.
 */
export function FileField({ label, hint, accept, shown, read }: FileFieldProps) {
  const t = useTranslate();
  const { environment } = useUiContext();
  return (
    <div className="pm-row">
      <span className="pm-label">{t(label)}</span>
      <span className="pm-field">
        <button
          type="button"
          className="pm-btn"
          title={t(hint)}
          onClick={() =>
            void environment.openFile(accept).then((opened) => {
              if (opened.kind === 'read') {
                read(opened.name, opened.content);
              }
            })
          }
        >
          {t('pm.chooseFile')}
        </button>
        <span className="pm-li-value">{shown}</span>
      </span>
    </div>
  );
}

/** An option of a choice. */
export interface ChoiceOption<T extends string> {
  readonly value: T;
  readonly label: MessageKey;
  /** The heading the option is listed under with its neighbours of the same one; absent for none. */
  readonly group?: MessageKey;
}

/**
 * An option of a choice shown as it is: a code of a standard, e.g. the size M6 of a metric thread, which every language
 * writes alike, or a text the page made up from names of the model and its own texts, e.g. a feature and its number.
 */
export interface CodeOption<T extends string> {
  readonly value: T;
  readonly code: string;
}

/** Properties of a choice. */
export interface ChoiceFieldProps<T extends string> {
  readonly label: MessageKey;
  readonly value: T;
  readonly options: readonly (ChoiceOption<T> | CodeOption<T>)[];
  readonly change: (value: T) => void;
  /** A control in front of the list that belongs to the choice, e.g. the button that reverses a direction. */
  readonly leading?: ReactNode;
  /** Whether the chosen option is why the feature failed: the field is marked, as an invalid entry is. */
  readonly invalid?: boolean;
  /** Whether the label stands above the list, so that options with long names have the whole width of the page. */
  readonly stacked?: boolean;
}

/** One of several options. */
export function ChoiceField<T extends string>({
  label,
  value,
  options,
  change,
  leading,
  invalid = false,
  stacked = false,
}: ChoiceFieldProps<T>) {
  const t = useTranslate();
  // Not a wrapping label: a click on the label would also press a button in front of the list.
  const id = useId();
  const textOf = (option: ChoiceOption<T> | CodeOption<T>) => ('code' in option ? option.code : t(option.label));
  const shown = options.find((option) => option.value === value);
  return (
    <div className={`pm-row${stacked ? ' stacked' : ''}`}>
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">
        {leading}
        <select
          id={id}
          className={`pm-input${invalid ? ' invalid' : ''}`}
          aria-invalid={invalid}
          // The closed list cuts an option that is longer than the field.
          title={shown === undefined ? undefined : textOf(shown)}
          value={value}
          onChange={(event) => {
            const chosen = options.find((option) => option.value === event.target.value);
            if (chosen) {
              change(chosen.value);
            }
          }}
        >
          {groupedOptions(options).map(({ group, members }) => {
            const listed = members.map((option) => (
              <option key={option.value} value={option.value}>
                {textOf(option)}
              </option>
            ));
            return group === null ? (
              listed
            ) : (
              <optgroup key={group} label={t(group)}>
                {listed}
              </optgroup>
            );
          })}
        </select>
      </span>
    </div>
  );
}

/** The options in their order, neighbours under the same heading together (see `ChoiceOption.group`). */
function groupedOptions<T extends string>(
  options: ChoiceFieldProps<T>['options'],
): readonly { readonly group: MessageKey | null; readonly members: ChoiceFieldProps<T>['options'] }[] {
  const groups: { group: MessageKey | null; members: ChoiceFieldProps<T>['options'][number][] }[] = [];
  for (const option of options) {
    const group = 'code' in option ? null : (option.group ?? null);
    const last = groups.at(-1);
    if (last?.group === group) {
      last.members.push(option);
    } else {
      groups.push({ group, members: [option] });
    }
  }
  return groups;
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
  /**
   * Whether every button shows the option's name under its icon, for a choice whose options an icon alone does not
   * tell apart (e.g. what a Transform Sketch makes); the buttons then take the whole width of the page, under the
   * label. Else the name is the tooltip.
   */
  readonly named?: boolean;
}

/**
 * One of a few options, as a row of icon buttons, with the option's name as tooltip or under the icon (`named`); the
 * chosen one is pressed.
 */
export function IconChoiceField<T extends string>({
  label,
  value,
  options,
  change,
  named = false,
}: IconChoiceFieldProps<T>) {
  return <Segments label={label} value={value} options={options} change={change} named={named} />;
}

/** Properties of a choice shown as the names of its options. */
export interface NamedChoiceFieldProps<T extends string> {
  readonly label: MessageKey;
  readonly value: T;
  readonly options: readonly ChoiceOption<T>[];
  readonly change: (value: T) => void;
}

/** One of a few options with short names, as a row of buttons, all of them in sight; the chosen one is pressed. */
export function NamedChoiceField<T extends string>(props: NamedChoiceFieldProps<T>) {
  return <Segments {...props} named />;
}

/** The row of buttons of a choice: the icon of each option that has one, and its name, under the icon or as the tooltip. */
function Segments<T extends string>({
  label,
  value,
  options,
  change,
  named,
}: {
  readonly label: MessageKey;
  readonly value: T;
  readonly options: readonly (ChoiceOption<T> & { readonly icon?: IconName })[];
  readonly change: (value: T) => void;
  readonly named: boolean;
}) {
  const t = useTranslate();
  return (
    <div className={`pm-row${named ? ' stacked' : ''}`}>
      <span className="pm-label">{t(label)}</span>
      <span className={`pm-field pm-segments${named ? ' named' : ''}`} role="radiogroup" aria-label={t(label)}>
        {options.map((option) => (
          <button
            key={option.value}
            type="button"
            className={`pm-segment${option.value === value ? ' active' : ''}`}
            role="radio"
            aria-checked={option.value === value}
            title={named ? undefined : t(option.label)}
            aria-label={named ? undefined : t(option.label)}
            onClick={() => change(option.value)}
          >
            {option.icon !== undefined && <Icon name={option.icon} />}
            {named && <span>{t(option.label)}</span>}
          </button>
        ))}
      </span>
    </div>
  );
}

/** An option of a list with icons. */
export interface IconSelectOption<T extends string> extends IconChoiceOption<T> {
  /** What choosing the option does, as its tooltip. */
  readonly tip: MessageKey;
}

/** Properties of a list with icons. */
export interface IconSelectFieldProps<T extends string> {
  readonly label: MessageKey;
  readonly value: T;
  readonly options: readonly IconSelectOption<T>[];
  readonly change: (value: T) => void;
}

/**
 * One of several options, as a drop-down list with an icon at every option; a list of the browser cannot show icons.
 * Works as a combo box: the arrow keys move through the open list (or open it), Enter or Space chooses, Escape closes,
 * leaving the field closes.
 *
 * # Preconditions
 * `value` is one of `options`.
 */
export function IconSelectField<T extends string>({ label, value, options, change }: IconSelectFieldProps<T>) {
  const t = useTranslate();
  const id = useId();
  const chosen = options.findIndex((option) => option.value === value);
  const [open, setOpen] = useState(false);
  const [marked, setMarked] = useState(chosen);
  const current = options[chosen];
  const openList = () => {
    setMarked(chosen);
    setOpen(true);
  };
  const choose = (index: number) => {
    const option = options[index];
    if (option !== undefined && option.value !== value) {
      change(option.value);
    }
    setOpen(false);
  };
  const keyDown = (event: KeyboardEvent<HTMLButtonElement>) => {
    const moves: Readonly<Record<string, number>> = {
      ArrowDown: Math.min(marked + 1, options.length - 1),
      ArrowUp: Math.max(marked - 1, 0),
      Home: 0,
      End: options.length - 1,
    };
    const move = moves[event.key];
    if (move !== undefined) {
      event.preventDefault();
      if (open) {
        setMarked(move);
      } else {
        openList();
      }
    } else if (open && (event.key === 'Enter' || event.key === ' ')) {
      event.preventDefault();
      choose(marked);
    } else if (open && event.key === 'Escape') {
      event.preventDefault();
      setOpen(false);
    }
  };
  return (
    <div className="pm-row">
      <span className="pm-label" id={`${id}-label`}>
        {t(label)}
      </span>
      <div className="pm-field pm-select">
        <button
          type="button"
          className="pm-input pm-select-button"
          role="combobox"
          aria-labelledby={`${id}-label`}
          aria-haspopup="listbox"
          aria-expanded={open}
          aria-controls={`${id}-list`}
          aria-activedescendant={open ? `${id}-${marked}` : undefined}
          title={current && t(current.tip)}
          onClick={() => (open ? setOpen(false) : openList())}
          onBlur={() => setOpen(false)}
          onKeyDown={keyDown}
        >
          {current && <Icon name={current.icon} />}
          <span className="pm-select-text">{current && t(current.label)}</span>
        </button>
        {open && (
          <ul className="pm-select-list" id={`${id}-list`} role="listbox" aria-labelledby={`${id}-label`}>
            {options.map((option, index) => (
              <li
                key={option.value}
                id={`${id}-${index}`}
                className={`pm-select-option${index === marked ? ' marked' : ''}`}
                role="option"
                aria-selected={index === chosen}
                title={t(option.tip)}
                // Not on click: the press would take the focus from the button and close the list first.
                onPointerDown={(event) => {
                  event.preventDefault();
                  choose(index);
                }}
                onPointerEnter={() => setMarked(index)}
              >
                <Icon name={option.icon} />
                <span className="pm-select-text">{t(option.label)}</span>
              </li>
            ))}
          </ul>
        )}
      </div>
    </div>
  );
}

/** Properties of a box of picks. */
export interface PickBoxProps<S> {
  readonly field: ListedField<S>;
  readonly spec: S;
  /** Takes an item out of the field. */
  readonly takeOut: (item: PickedItem) => void;
  /**
   * Whether an object that only stands in the field until a pick replaces it (see `SpecField.vacant`) shows as a
   * proposal; by default it does. Not where it is what the user chose earlier, e.g. of an existing feature.
   */
  readonly proposes?: boolean;
}

/** Properties of a selection box. */
export interface SelectionBoxProps<S> extends Omit<PickBoxProps<S>, 'takeOut'> {
  readonly change: (spec: S) => void;
}

/** The key of an item among the items of a field, which holds an object once. */
function itemKey(item: PickedItem): string | number {
  switch (item.kind) {
    case 'name':
      return item.name;
    case 'basePlane':
      return item.plane;
    case 'origin':
      return item.kind;
  }
}

/** The text of an item: the short label of an object, the name of a base plane. */
function useItemText(): (item: PickedItem) => string {
  const t = useTranslate();
  const nameLabel = useNameLabel();
  return (item) => {
    switch (item.kind) {
      case 'name':
        return nameLabel(item.name);
      case 'basePlane':
        return t(`plane.${item.plane}`);
      case 'origin':
        return t('plane.origin');
    }
  };
}

/** Ends the hover of an item of a list when the list leaves the page, which takes the item from under the pointer. */
function useHoverEndsWithList() {
  const { ui, app } = useUiContext();
  useEffect(
    () => () => {
      app.actions.setHover(null);
      ui.setState({ hoverPlane: null });
    },
    [app, ui],
  );
}

/** Properties of an item of a list of objects. */
interface ListItemProps {
  readonly item: PickedItem;
  /**
   * Whether hovering the item emphasizes its object in the input of the page (the objects a field takes from it) rather
   * than in the view that is shown.
   */
  readonly inInput: boolean;
  /** Removes the item from its list; none for a list the page only shows. */
  readonly remove: (() => void) | null;
  /** Whether the item stands there until a pick replaces it (see `SpecField.vacant`), which it shows. */
  readonly proposed?: boolean;
}

/** An item of a list of objects: its text, and hovering it emphasizes its object. */
function ListItem({ item, inInput, remove, proposed = false }: ListItemProps) {
  const t = useTranslate();
  const { ui, app } = useUiContext();
  const hover = useAppState((state) => state.hover);
  const hoverPlane = useUi((state) => state.hoverPlane);
  const text = useItemText();
  const name = itemName(item);
  const hovered = (name !== null && name === hover) || (item.kind === 'basePlane' && item.plane === hoverPlane);
  return (
    <div
      className={`pm-selitem${hovered ? ' hover' : ''}${proposed ? ' proposed' : ''}`}
      role="option"
      aria-selected="true"
      onPointerEnter={() => {
        app.actions.setHover(name, inInput);
        ui.setState({ hoverPlane: item.kind === 'basePlane' ? item.plane : null });
      }}
      onPointerLeave={() => {
        app.actions.setHover(null);
        ui.setState({ hoverPlane: null });
      }}
    >
      <span>{text(item)}</span>
      {remove !== null && (
        <button
          className="pm-x"
          title={t('pm.removeItem')}
          aria-label={t('pm.removeItem')}
          onClick={(event) => {
            event.stopPropagation();
            app.actions.setHover(null);
            ui.setState({ hoverPlane: null });
            remove();
          }}
        >
          {t('pm.removeSymbol')}
        </button>
      )}
    </div>
  );
}

/**
 * The objects of a selection field. Clicking the box makes it the active field, which receives the picks of the 3D
 * view, after those made before (see `inTurn`); hovering an item emphasizes its object. An item whose removal leaves
 * the parameters as they are (e.g. the Face of the origin of a Surface Sketch) has no button that removes it, nor has
 * one that only stands there until a pick replaces it (see `SpecField.vacant`), above which the hint says what to pick.
 */
export function SelectionBox<S>({ field, spec, change, ...others }: SelectionBoxProps<S>) {
  return <PickBox field={field} spec={spec} takeOut={(item) => change(field.remove(spec, item))} {...others} />;
}

/** A selection box (see `SelectionBox`) of a page that takes an item out itself, e.g. once its turn comes. */
export function PickBox<S>({ field, spec, takeOut, proposes = true }: PickBoxProps<S>) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const active = useUi((state) => state.activeField === field.id);
  useHoverEndsWithList();
  const items = field.items(spec);
  const vacant = proposes && (field.vacant?.(spec) ?? false);
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t(field.label)}</div>
      <div
        className={`pm-selbox${active ? ' active' : ''}`}
        role="listbox"
        aria-label={t(field.label)}
        onClick={() => inTurn(ui, () => ui.setState({ activeField: field.id }))}
      >
        {(items.length === 0 || vacant) && <div className="pm-selhint">{t(field.hint)}</div>}
        {items.map((item) => {
          const removable = !vacant && field.remove(spec, item) !== spec;
          return (
            <ListItem
              key={itemKey(item)}
              item={item}
              inInput
              proposed={vacant}
              remove={removable ? () => takeOut(item) : null}
            />
          );
        })}
      </div>
    </div>
  );
}

/** Properties of a list of objects the page only shows. */
export interface ObjectListProps {
  readonly label: MessageKey;
  /** The objects, of the view that is shown. */
  readonly names: readonly NameId[];
  /** What the list says while it is empty. */
  readonly empty: MessageKey;
}

/**
 * Objects of the model the page shows without taking picks, e.g. the faces a thread of the feature lies on in its
 * result; hovering an item emphasizes its object in the view that is shown.
 */
export function ObjectList({ label, names, empty }: ObjectListProps) {
  const t = useTranslate();
  useHoverEndsWithList();
  return (
    <div className="pm-selwrap">
      <div className="pm-label">{t(label)}</div>
      <div className="pm-selbox" role="listbox" aria-label={t(label)}>
        {names.length === 0 && <div className="pm-selhint">{t(empty)}</div>}
        {names.map((name) => (
          <ListItem key={name} item={{ kind: 'name', name }} inInput={false} remove={null} />
        ))}
      </div>
    </div>
  );
}

/** Properties of a whole number in a range. */
export interface CountFieldProps {
  readonly label: MessageKey;
  readonly value: number;
  /** The least and the largest value, both allowed. */
  readonly min: number;
  readonly max: number;
  readonly change: (value: number) => void;
}

/**
 * A whole number in a range, e.g. the stripes of a zebra analysis or the teeth of a comb, as a slider with the number
 * beside it.
 */
export function CountField({ label, value, min, max, change }: CountFieldProps) {
  const t = useTranslate();
  const id = useId();
  return (
    <div className="pm-row">
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">
        <input
          id={id}
          className="pm-slider"
          type="range"
          min={min}
          max={max}
          step={1}
          value={value}
          onChange={(event) => change(Number(event.target.value))}
        />
        <output className="pm-slider-value" htmlFor={id}>
          {value}
        </output>
      </span>
    </div>
  );
}

/** The steps of a factor's slider per tenfold: fine enough to set e.g. ×1.25. */
const FACTOR_STEPS_PER_DECADE = 20;

/** Properties of a factor on a logarithmic scale. */
export interface FactorFieldProps {
  readonly label: MessageKey;
  readonly value: number;
  /** The least and the largest factor, both positive. */
  readonly min: number;
  readonly max: number;
  readonly change: (value: number) => void;
}

/**
 * A positive factor, e.g. on the length of the teeth of a comb, as a slider on a logarithmic scale (each tenfold the
 * same distance) with the factor beside it.
 */
export function FactorField({ label, value, min, max, change }: FactorFieldProps) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const id = useId();
  const step = 1 / FACTOR_STEPS_PER_DECADE;
  return (
    <div className="pm-row">
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">
        <input
          id={id}
          className="pm-slider"
          type="range"
          min={Math.log10(min)}
          max={Math.log10(max)}
          step={step}
          value={Math.log10(value)}
          onChange={(event) => change(10 ** Number(event.target.value))}
        />
        <output className="pm-slider-value" htmlFor={id}>
          {t('pm.factor', { factor: formatNumber(locale, value) })}
        </output>
      </span>
    </div>
  );
}

/** Properties of a continuous value on a slider. */
export interface SliderFieldProps {
  readonly label: MessageKey;
  readonly value: number;
  readonly min: number;
  readonly max: number;
  /** The step of the slider, in the value's unit. */
  readonly step: number;
  /** The value as shown beside the slider, with its unit. */
  readonly shown: string;
  readonly change: (value: number) => void;
  /**
   * The number of the feature of the open page the slider moves, if it is one: while it follows an expression of
   * variables, the slider shows its value and does not move it, as the wheel over its field does not.
   */
  readonly number?: Revived<FeatureParameter>;
}

/** A continuous value in a range, e.g. the brightness of the light, as a slider with the value beside it. */
export function SliderField({ label, value, min, max, step, shown, change, number }: SliderFieldProps) {
  const t = useTranslate();
  const driver = useDraftDriver(number);
  const id = useId();
  return (
    <div className="pm-row">
      <label className="pm-label" htmlFor={id}>
        {t(label)}
      </label>
      <span className="pm-field">
        <input
          id={id}
          className="pm-slider"
          type="range"
          min={min}
          max={max}
          step={step}
          value={value}
          disabled={driver !== undefined && driver.expression !== null}
          onChange={(event) => change(Number(event.target.value))}
        />
        <output className="pm-slider-value" htmlFor={id}>
          {shown}
        </output>
      </span>
    </div>
  );
}
