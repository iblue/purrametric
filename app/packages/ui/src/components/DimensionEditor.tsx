// The editors of a value of the sketch (a new dimension, the value of an existing one, which keeps its name, or the
// distance of an offset, new or existing): it takes a plain number or an expression, which the kernel evaluates as it
// is typed; a dimension follows an expression that names variables. The value it opens with is selected, so that what
// is typed replaces it; it is shown rounded, and left as it is it changes nothing about a value that exists already
// (see `openedBatch`). A value placed or picked in the 3D view, a dimension, which has no side, is typed at that
// point: Enter, the button, or leaving the editor applies a valid value, Escape and Cancel drop it. The distance of an
// offset has no point there and is typed on a page of the feature settings (see `FeatureSettings`), which previews the
// sketch with every valid value as it is typed; both share `useValueEntry`.
import type { RequestError, Revived } from '@purrametric/protocol';
import type { Op } from '@purrametric/store';
import {
  type InputHTMLAttributes,
  type FocusEvent as ReactFocusEvent,
  type MouseEvent as ReactMouseEvent,
  useEffect,
  useMemo,
  useRef,
  useState,
} from 'react';

import { useNameLabel, useTranslate, useUi, useUiContext } from '../context';
import { type Evaluation, useEvaluation } from '../features/evaluation';
import {
  displayValue,
  drivenText,
  evaluatedWireValue,
  numberKind,
  plainNumber,
  plainWireValue,
  withinRange,
} from '../features/expression';
import { errorMessage } from '../i18n/errors';
import { formatEntry, formatRoundedEntry, messageText } from '../i18n/i18n';
import { Icon } from '../icons';
import { type DimensionDraft, dimensionExpressionOps, dimensionOps, isSigned } from '../modes/sketch/dimensions';
import { editInTurn } from '../modes/sketch/edit-in-turn';
import type { DimensionEditing } from '../ui-store';

/**
 * The batch that applies a plain number typed for `draft` (see `plainNumber`), or none if the text is no plain number
 * in the range of the draft. A draft with a side (see `isSigned`) takes the other side if `reversed`; any other draft
 * ignores it. A number typed for a dimension removes the expression it followed.
 */
export function dimensionBatch(draft: DimensionDraft, text: string, reversed = false): readonly Op[] | null {
  const value = plainWireValue(text, draft.unit, draft.range);
  return value === null ? null : signedOps(draft, value, reversed);
}

/** The batch that applies `value` on the wire to `draft`, on the other side if it has one and `reversed`. */
function signedOps(draft: DimensionDraft, value: number, reversed: boolean): readonly Op[] {
  return dimensionOps(draft, isSigned(draft) && reversed ? -value : value);
}

/** Whether `draft` is of a value the sketch has already, not of one to make. */
function isExisting(draft: DimensionDraft): boolean {
  return draft.target.kind === 'existing' || draft.target.kind === 'existingOffset';
}

/**
 * The batch of a plain value of `draft` whose text `text` is the one the editor opened with: the value is shown rounded
 * (see `formatEntry`, `formatRoundedEntry`). A new value becomes what is shown, so that a dimension placed on what was drawn by hand gets a
 * round number, and the exact one only where the rounded one lies outside its range, as a fullness of 0.998 shown as 1.
 * One that exists stays exact. None for a value outside its range.
 */
export function openedBatch(draft: DimensionDraft, text: string): readonly Op[] | null {
  const shown = isExisting(draft) ? null : dimensionBatch(draft, text, draft.value < 0);
  return shown ?? (withinRange(draft.range, Math.abs(draft.value)) ? dimensionOps(draft, draft.value) : null);
}

/** An editor of a value as the user fills it in, and what it does. */
export interface ValueEntry {
  /** What the value is, with its unit. */
  readonly title: string;
  /**
   * The properties of the `<input>` that takes the value: its text, selected as a whole where the field gets the focus,
   * its change, and Enter to commit and Escape to close.
   */
  readonly input: Pick<
    InputHTMLAttributes<HTMLInputElement>,
    'autoFocus' | 'inputMode' | 'value' | 'onFocus' | 'onChange' | 'onKeyDown' | 'title' | 'aria-invalid' | 'aria-busy'
  >;
  /** The class of the input: marked while the entry is invalid, or pending until the kernel's answer. */
  readonly className: string;
  /** Whether the value has a side to choose (see `isSigned`). */
  readonly signed: boolean;
  /** Whether the other side is chosen. */
  readonly reversed: boolean;
  readonly setReversed: (reversed: boolean) => void;
  /** The batch the entry applies, or none while the text is no valid value or its value is awaited. */
  readonly batch: readonly Op[] | null;
  /** Why the kernel refused the preview of the batch, or none; the sketch shows the last preview it accepted. */
  readonly refused: Revived<RequestError> | null;
  /**
   * Applies a valid value to the sketch and closes the editor; closes it alone where a value that exists was left as it
   * is. Does nothing while the value is invalid.
   */
  readonly commit: () => void;
  /** Closes the editor without applying anything. */
  readonly close: () => void;
}

/**
 * The batch of an expression typed for `draft`, which the field has as `evaluation`: none while it has an error or a
 * value outside the range of the draft. A dimension takes the text (see `dimensionExpressionOps`) before its value
 * arrives, so that a commit does not wait; the distance of an offset follows no expression and takes the value once
 * it arrives.
 */
function expressionBatch(
  draft: DimensionDraft,
  text: string,
  evaluation: Evaluation,
  reversed: boolean,
): readonly Op[] | null {
  const wire = evaluation.status === 'value' ? evaluatedWireValue(draft.unit, evaluation.value) : null;
  if (evaluation.status === 'error' || (wire !== null && !withinRange(draft.range, wire))) {
    return null;
  }
  const driven = dimensionExpressionOps(draft, text);
  if (driven !== null) {
    return driven;
  }
  return wire === null ? null : signedOps(draft, wire, reversed);
}

/**
 * The state of an editor of `editing`: the text starts with the draft's value (its size, with its sign as the side),
 * or with `=` and the expression a dimension follows. The text is a plain number, which the editor converts itself, or
 * an expression, which the kernel evaluates as it is typed (see `useEvaluation`): a dimension follows it if it names a
 * variable. If `previewed`, the open sketch shows the batch of every valid value as it is typed, until the editor
 * goes; a value applied replaces the preview.
 *
 * # Preconditions
 * Used by one component per value being typed, which is created anew for every new value (e.g. by its `key`).
 */
export function useValueEntry(editing: DimensionEditing, previewed: boolean): ValueEntry {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const nameLabel = useNameLabel();
  const { draft } = editing;
  const [opened] = useState(() =>
    draft.expression === null
      ? (isExisting(draft) ? formatEntry : formatRoundedEntry)(locale, displayValue(draft.unit, Math.abs(draft.value)))
      : drivenText(draft.expression),
  );
  const [text, setText] = useState(opened);
  const [reversed, setReversed] = useState(() => draft.value < 0);
  const [refused, setRefused] = useState<Revived<RequestError> | null>(null);
  const untouched = text === opened && reversed === draft.value < 0;
  const plain = plainNumber(text) !== null || text.trim() === '';
  const evaluation = useEvaluation(plain ? null : text, numberKind(draft.unit));
  // The same batch while the entry stays the same, so that it is previewed once.
  const batch = useMemo(() => {
    if (!plain) {
      return expressionBatch(draft, text, evaluation, reversed);
    }
    return untouched ? openedBatch(draft, text) : dimensionBatch(draft, text, reversed);
  }, [draft, text, reversed, untouched, plain, evaluation]);
  // Set once the value is applied: the edit replaces the preview in the kernel, so that it needs no end.
  const applied = useRef(false);
  useEffect(() => {
    if (!previewed || batch === null) {
      return;
    }
    let current = true;
    void app.actions.previewSketch(batch).then((result) => {
      if (current && result.kind !== 'superseded') {
        setRefused(result.kind === 'refused' ? result.error : null);
      }
    });
    return () => {
      current = false;
    };
  }, [app, previewed, batch]);
  useEffect(
    () => () => {
      if (previewed && !applied.current) {
        void app.actions.endSketchPreview();
      }
    },
    [app, previewed],
  );
  const close = () => ui.setState({ dimension: null });
  const commit = () => {
    if (!batch) {
      return;
    }
    if (!(untouched && isExisting(draft))) {
      applied.current = true;
      editInTurn(app, ui, batch);
    }
    close();
  };
  const pending = evaluation.status === 'pending';
  const invalid = batch === null && !pending;
  const error = evaluation.status === 'error' ? evaluation.error : null;
  return {
    title: t(draft.title),
    input: {
      autoFocus: true,
      inputMode: 'decimal',
      value: text,
      onFocus: (event) => event.currentTarget.select(),
      onChange: (event) => setText(event.target.value),
      onKeyDown: (event) => {
        if (event.key === 'Enter') {
          commit();
        } else if (event.key === 'Escape') {
          close();
        }
      },
      title: error === null ? undefined : messageText(errorMessage(locale, error, nameLabel, text)),
      'aria-invalid': invalid,
      'aria-busy': pending,
    },
    className: `${invalid ? 'invalid' : ''}${pending ? ' pending' : ''}`.trim(),
    signed: isSigned(draft),
    reversed,
    setReversed,
    batch,
    refused,
    commit,
    close,
  };
}

/** Keeps the focus where it is on a press of the mouse, which else gives it to what is pressed. */
function keepFocus(event: ReactMouseEvent): void {
  event.preventDefault();
}

function Editor({ editing, x, y }: { readonly editing: DimensionEditing; readonly x: number; readonly y: number }) {
  const t = useTranslate();
  const entry = useValueEntry(editing, false);
  // Leaving the editor applies the value; going to one of its buttons does not leave it, and a press on one keeps the
  // focus in the field, also in a browser that gives a pressed button no focus.
  const left = (event: ReactFocusEvent<HTMLElement>) => {
    if (!event.currentTarget.contains(event.relatedTarget)) {
      entry.commit();
    }
  };
  return (
    <div className="dim-editor" style={{ left: x, top: y }} role="dialog" onBlur={left}>
      <div className="dim-editor-title">{entry.title}</div>
      <input {...entry.input} aria-label={entry.title} className={entry.className} />
      <button
        title={t('common.ok')}
        aria-label={t('common.ok')}
        disabled={!entry.batch}
        onMouseDown={keepFocus}
        onClick={entry.commit}
      >
        <Icon name="ok" />
      </button>
      <button title={t('common.cancel')} aria-label={t('common.cancel')} onMouseDown={keepFocus} onClick={entry.close}>
        <Icon name="cancel" />
      </button>
    </div>
  );
}

/** The editor of a value in the 3D view, while one placed or picked there is being typed. */
export function DimensionEditor() {
  const editing = useUi((state) => state.dimension);
  if (editing?.place.kind !== 'view') {
    return null;
  }
  const { x, y } = editing.place.at;
  // A new editor for every dimension, so that its text starts with the dimension's value.
  return <Editor key={`${x},${y}`} editing={editing} x={x} y={y} />;
}
