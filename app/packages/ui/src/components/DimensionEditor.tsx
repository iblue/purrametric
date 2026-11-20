// The editors of a value of the sketch (a new dimension, the value of an existing one, which keeps its name, or the
// distance of an offset, new or existing): it takes a number or an expression with units (see `evaluateExpression`),
// checked as it is typed. A value placed or picked in the 3D view, a dimension, which has no side, is typed at that
// point: Enter, the button, or leaving the field applies a valid value, Escape drops it. The distance of an offset has
// no point there and is typed on a page of the feature settings (see `FeatureSettings`), which previews the sketch
// with every valid value as it is typed; both share `useValueEntry`.
import type { RequestError, Revived } from '@purrametric/protocol';
import type { Op } from '@purrametric/store';
import { type InputHTMLAttributes, useEffect, useMemo, useRef, useState } from 'react';

import { useTranslate, useUi, useUiContext } from '../context';
import { displayValue, enteredWireValue } from '../features/expression';
import { formatNumber } from '../i18n/i18n';
import { Icon } from '../icons';
import { type DimensionDraft, dimensionOps, isSigned } from '../modes/sketch/dimensions';
import type { DimensionEditing } from '../ui-store';

/**
 * The batch that applies an entered value, or none if the text is no expression of a value in the range of the draft.
 * A draft with a side (see `isSigned`) takes the other side if `reversed`; any other draft ignores it.
 */
export function dimensionBatch(draft: DimensionDraft, text: string, reversed = false): readonly Op[] | null {
  const value = enteredWireValue(text, draft.unit, draft.range);
  return value === null ? null : dimensionOps(draft, isSigned(draft) && reversed ? -value : value);
}

/** An editor of a value as the user fills it in, and what it does. */
export interface ValueEntry {
  /** What the value is, with its unit. */
  readonly title: string;
  /**
   * The properties of the `<input>` that takes the value: its text, its change, and Enter to commit and Escape to close.
   */
  readonly input: Pick<
    InputHTMLAttributes<HTMLInputElement>,
    'autoFocus' | 'inputMode' | 'value' | 'onChange' | 'onKeyDown'
  >;
  /** Whether the value has a side to choose (see `isSigned`). */
  readonly signed: boolean;
  /** Whether the other side is chosen. */
  readonly reversed: boolean;
  readonly setReversed: (reversed: boolean) => void;
  /** The batch the entry applies, or none while the text is no valid value. */
  readonly batch: readonly Op[] | null;
  /** Why the kernel refused the preview of the batch, or none; the sketch shows the last preview it accepted. */
  readonly refused: Revived<RequestError> | null;
  /** Applies a valid value to the sketch and closes the editor; does nothing while the value is invalid. */
  readonly commit: () => void;
  /** Closes the editor without applying anything. */
  readonly close: () => void;
}

/**
 * The state of an editor of `editing`: the text starts with the draft's value (its size, with its sign as the side).
 * If `previewed`, the open sketch shows the batch of every valid value as it is typed, until the editor goes; a value
 * applied replaces the preview.
 *
 * # Preconditions
 * Used by one component per value being typed, which is created anew for every new value (e.g. by its `key`).
 */
export function useValueEntry(editing: DimensionEditing, previewed: boolean): ValueEntry {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  const locale = useUi((state) => state.locale);
  const { draft } = editing;
  const [text, setText] = useState(() => formatNumber(locale, displayValue(draft.unit, Math.abs(draft.value))));
  const [reversed, setReversed] = useState(() => draft.value < 0);
  const [refused, setRefused] = useState<Revived<RequestError> | null>(null);
  // The same batch while the entry stays the same, so that it is previewed once.
  const batch = useMemo(() => dimensionBatch(draft, text, reversed), [draft, text, reversed]);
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
    if (batch) {
      applied.current = true;
      void app.actions.editSketch(batch);
      close();
    }
  };
  return {
    title: isSigned(draft) ? t('dimension.title.offset') : t(`dimension.title.${draft.unit}`),
    input: {
      autoFocus: true,
      inputMode: 'decimal',
      value: text,
      onChange: (event) => setText(event.target.value),
      onKeyDown: (event) => {
        if (event.key === 'Enter') {
          commit();
        } else if (event.key === 'Escape') {
          close();
        }
      },
    },
    signed: isSigned(draft),
    reversed,
    setReversed,
    batch,
    refused,
    commit,
    close,
  };
}

function Editor({ editing, x, y }: { readonly editing: DimensionEditing; readonly x: number; readonly y: number }) {
  const t = useTranslate();
  const entry = useValueEntry(editing, false);
  return (
    <div className="dim-editor" style={{ left: x, top: y }} role="dialog">
      <div className="dim-editor-title">{entry.title}</div>
      <input {...entry.input} aria-label={entry.title} className={entry.batch ? '' : 'invalid'} onBlur={entry.commit} />
      <button title={t('common.ok')} aria-label={t('common.ok')} disabled={!entry.batch} onClick={entry.commit}>
        <Icon name="ok" />
      </button>
      <button title={t('common.cancel')} aria-label={t('common.cancel')} onClick={entry.close}>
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
