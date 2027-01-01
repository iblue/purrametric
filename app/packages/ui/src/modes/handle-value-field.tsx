// The small number field beside a handle in the 3D view, which shows how far a drag moved, turned or scaled and takes a
// number typed in its place (see `HandleValue`). The view keeps the focus after a drag. While the view has it, a digit, a
// sign or a decimal separator begins the entry, and Tab goes to the field; Enter applies what was typed and Escape drops
// it, and both give the focus back to the view. The field takes a plain number in its unit or an expression, which the
// kernel evaluates.
import { useEffect, useRef, useState } from 'react';

import { useNameLabel, useTranslate, useUi } from '../context';
import { useEvaluation } from '../features/evaluation';
import {
  displayValue,
  evaluatedWireValue,
  numberKind,
  plainNumber,
  plainWireValue,
  withinRange,
} from '../features/expression';
import { UNIT_LABELS } from '../features/fields';
import { errorMessage } from '../i18n/errors';
import { formatRoundedEntry, messageText } from '../i18n/i18n';
import type { HandleValue } from './handle-value';
import { HANDLE_LENGTH_PX } from './manipulator';

/** The space between the reach of the handles and the field, in CSS pixels: enough not to touch the tip of an arrow. */
const FIELD_GAP_PX = 14;

/** The distance the field keeps from the edges of the view, in CSS pixels. */
const FIELD_MARGIN_PX = 8;

/** The keys that begin an entry while the view has the focus: what a number begins with. */
const BEGINS_NUMBER = /^[0-9.,-]$/u;

/** Properties of the field of the value of a handle. */
interface EditorProps {
  readonly handle: HandleValue;
  /** The element of the view that has the focus outside of the field and gets it back. */
  readonly view: HTMLElement | null;
}

/** The field for one value; it lives as long as the value stands, through every change of it. */
function Editor({ handle, view }: EditorProps) {
  const t = useTranslate();
  const locale = useUi((state) => state.locale);
  const viewer = useUi((state) => state.viewer);
  const nameLabel = useNameLabel();
  const { unit, range, apply, at } = handle;
  const box = useRef<HTMLDivElement>(null);
  const input = useRef<HTMLInputElement>(null);
  /** What the user typed, or none while the field shows the value. */
  const [typed, setTyped] = useState<string | null>(null);
  /** Whether Enter was pressed before the kernel had the value of an expression: it is applied once it arrives. */
  const [awaited, setAwaited] = useState(false);

  const close = () => {
    setTyped(null);
    setAwaited(false);
    view?.focus({ preventScroll: true });
  };
  const take = (value: number) => {
    apply?.(value);
    close();
  };
  const within = (value: number) => (withinRange(range, value) ? value : null);

  const plain = typed === null || plainNumber(typed) !== null || typed.trim() === '';
  const evaluation = useEvaluation(plain ? null : typed, numberKind(unit), (answer) => {
    const value = answer.status === 'value' ? within(evaluatedWireValue(unit, answer.value)) : null;
    if (awaited && value !== null) {
      take(value);
    }
    setAwaited(false);
  });
  const value =
    typed === null
      ? null
      : plain
        ? plainWireValue(typed, unit, range)
        : evaluation.status === 'value'
          ? within(evaluatedWireValue(unit, evaluation.value))
          : null;
  const pending = evaluation.status === 'pending';
  const invalid = typed !== null && value === null && !pending;
  const error = evaluation.status === 'error' ? evaluation.error : null;

  // The field follows the handle with every frame the view draws, so that it moves with it and not after it.
  useEffect(() => {
    if (viewer === null) {
      return;
    }
    const stop = viewer.addOverlay((overlay) => {
      const element = box.current;
      const area = element?.parentElement ?? null;
      if (element === null || area === null) {
        return;
      }
      const seen = overlay.project(at);
      element.hidden = seen === null;
      if (seen !== null) {
        const [right, bottom] = [area.clientWidth - element.offsetWidth, area.clientHeight - element.offsetHeight];
        const x = Math.min(seen.x + HANDLE_LENGTH_PX + FIELD_GAP_PX, right - FIELD_MARGIN_PX);
        const y = Math.min(seen.y - element.offsetHeight / 2, bottom - FIELD_MARGIN_PX);
        element.style.left = `${Math.max(x, FIELD_MARGIN_PX)}px`;
        element.style.top = `${Math.max(y, FIELD_MARGIN_PX)}px`;
      }
    });
    viewer.requestPaint();
    return stop;
  }, [viewer, at]);

  // Heard before the shortcuts of the view, whose keys 1, 2 and 3 are a number here while the field stands.
  const editable = apply !== null;
  useEffect(() => {
    if (!editable || view === null) {
      return;
    }
    const begin = (event: KeyboardEvent) => {
      const ofView = event.target === view || event.target === document.body;
      if (!ofView || event.ctrlKey || event.metaKey || event.altKey || event.isComposing) {
        return;
      }
      const number = BEGINS_NUMBER.test(event.key);
      if (number || (event.key === 'Tab' && !event.shiftKey)) {
        event.preventDefault();
        event.stopPropagation();
        if (number) {
          setTyped(event.key);
        }
        input.current?.focus({ preventScroll: true });
      }
    };
    window.addEventListener('keydown', begin, true);
    return () => window.removeEventListener('keydown', begin, true);
  }, [editable, view]);

  const label = t(handle.label);
  return (
    <div className="handle-value" ref={box} hidden>
      <span className="handle-value-label">{label}</span>
      <span className="pm-unit-input">
        <input
          ref={input}
          className={`pm-input${invalid ? ' invalid' : ''}${pending ? ' pending' : ''}`}
          aria-label={label}
          aria-invalid={invalid}
          aria-busy={pending}
          title={error === null ? t('handle.tip') : messageText(errorMessage(locale, error, nameLabel, typed ?? ''))}
          inputMode="decimal"
          readOnly={!editable}
          value={typed ?? formatRoundedEntry(locale, displayValue(unit, handle.value))}
          onFocus={(event) => {
            // Reached without a digit typed, it holds the value as it is, selected so that what is typed replaces it.
            if (typed === null) {
              event.currentTarget.select();
            }
          }}
          onChange={(event) => {
            setTyped(event.target.value);
            setAwaited(false);
          }}
          onBlur={() => {
            setTyped(null);
            setAwaited(false);
          }}
          onKeyDown={(event) => {
            if (event.key === 'Escape') {
              close();
            } else if (event.key === 'Enter') {
              if (typed === null) {
                close();
              } else if (value !== null) {
                take(value);
              } else if (pending) {
                setAwaited(true);
              }
            }
          }}
        />
        <span className="pm-unit">{t(UNIT_LABELS[unit])}</span>
      </span>
    </div>
  );
}

/** Properties of the field of the value of a handle in a view. */
export interface HandleValueFieldProps {
  /** The element of the view that takes its keys: its focus begins an entry, and gets back what the field had. */
  readonly view: HTMLElement | null;
}

/**
 * The field of the value of the handle dragged last (see `HandleValue`), beside the handle; nothing while there is
 * none. It lies in the element of the 3D view, whose coordinates are those of the overlay.
 */
export function HandleValueField({ view }: HandleValueFieldProps) {
  const handle = useUi((state) => state.handleValue);
  return handle === null ? null : <Editor handle={handle} view={view} />;
}
