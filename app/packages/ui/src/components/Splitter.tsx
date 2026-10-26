// A bar between two panels that resizes one of them: dragged with the pointer, or moved with the arrow keys once
// focused. It measures the panel when a drag or a key starts, so the panel's size may come from the style until the
// user first drags it.
import { type KeyboardEvent, type PointerEvent, useRef, useState } from 'react';

/**
 * The largest share of the space of both panels the resized one takes, so that the other keeps a fifth of it: enough
 * to see and to drag the bar back.
 */
export const MAX_SHARE = 0.8;

/** How far an arrow key moves the bar, in CSS pixels: a line of the source, about. */
export const KEY_STEP = 16;

/** The keys that move a bar between columns, with the direction they move it in. */
const HORIZONTAL_KEYS: ReadonlyMap<string, number> = new Map([
  ['ArrowLeft', -1],
  ['ArrowRight', 1],
]);

/** The keys that move a bar between rows, with the direction they move it in. */
const VERTICAL_KEYS: ReadonlyMap<string, number> = new Map([
  ['ArrowUp', -1],
  ['ArrowDown', 1],
]);

/** The width (`vertical`) or height of an element on the page, in CSS pixels. */
function extent(element: Element, vertical: boolean): number {
  const rect = element.getBoundingClientRect();
  return vertical ? rect.width : rect.height;
}

/** Properties of a splitter. */
export interface SplitterProps {
  /** `vertical` for a bar between columns (it moves sideways), `horizontal` for one between rows. */
  readonly orientation: 'vertical' | 'horizontal';
  /** Which neighbour of the bar it resizes: the panel before it (left, above) or after it (right, below). */
  readonly panel: 'before' | 'after';
  /** The smallest size of the panel, in CSS pixels. */
  readonly min: number;
  /** The panel's size as the user last set it, or none while the style sets it. */
  readonly size: number | null;
  /** What the bar resizes, for screen readers and as its tooltip. */
  readonly label: string;
  /** Called with every new size of the panel, in CSS pixels, at least `min`. */
  readonly onResize: (size: number) => void;
}

/** A drag under way: where it started and the panel's size then, and the largest size. */
interface Drag {
  readonly start: number;
  readonly size: number;
  readonly max: number;
}

/** The splitter. */
export function Splitter({ orientation, panel, min, size, label, onResize }: SplitterProps) {
  const drag = useRef<Drag | null>(null);
  const [dragging, setDragging] = useState(false);
  const vertical = orientation === 'vertical';
  /** How the panel's size follows a movement of the bar: a bar after the panel grows it when moved right or down. */
  const direction = panel === 'before' ? 1 : -1;

  /** The panel's size now and its largest size, measured from the page. */
  const measure = (bar: HTMLElement): Omit<Drag, 'start'> | null => {
    const resized = panel === 'before' ? bar.previousElementSibling : bar.nextElementSibling;
    const parent = bar.parentElement;
    if (resized === null || parent === null) {
      return null;
    }
    return { size: extent(resized, vertical), max: Math.max(min, extent(parent, vertical) * MAX_SHARE) };
  };
  const clamped = (value: number, max: number) => Math.round(Math.min(max, Math.max(min, value)));

  const start = (event: PointerEvent<HTMLDivElement>) => {
    const measured = measure(event.currentTarget);
    if (measured === null) {
      return;
    }
    event.preventDefault();
    event.currentTarget.setPointerCapture(event.pointerId);
    drag.current = { ...measured, start: vertical ? event.clientX : event.clientY };
    setDragging(true);
  };
  const move = (event: PointerEvent<HTMLDivElement>) => {
    const current = drag.current;
    if (current === null) {
      return;
    }
    const moved = (vertical ? event.clientX : event.clientY) - current.start;
    onResize(clamped(current.size + direction * moved, current.max));
  };
  const end = (event: PointerEvent<HTMLDivElement>) => {
    if (drag.current !== null) {
      event.currentTarget.releasePointerCapture(event.pointerId);
      drag.current = null;
      setDragging(false);
    }
  };
  const key = (event: KeyboardEvent<HTMLDivElement>) => {
    const step = (vertical ? HORIZONTAL_KEYS : VERTICAL_KEYS).get(event.key) ?? null;
    const measured = measure(event.currentTarget);
    if (step === null || measured === null) {
      return;
    }
    event.preventDefault();
    onResize(clamped(measured.size + direction * step * KEY_STEP, measured.max));
  };

  return (
    <div
      className={`splitter splitter-${orientation}${dragging ? ' dragging' : ''}`}
      role="separator"
      aria-orientation={orientation}
      aria-label={label}
      aria-valuemin={min}
      {...(size === null ? {} : { 'aria-valuenow': size })}
      title={label}
      tabIndex={0}
      onPointerDown={start}
      onPointerMove={move}
      onPointerUp={end}
      onPointerCancel={end}
      onKeyDown={key}
    />
  );
}
