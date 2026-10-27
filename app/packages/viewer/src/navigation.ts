// Navigation with mouse and wheel: the middle button orbits (with Ctrl it pans, with Shift it zooms), Alt with the left
// button does the same, the right button pans, the wheel zooms about the pointer. The left button without Alt stays
// with the UI, for picking and sketching.
import type { ScreenPoint } from './api';

/** The three ways a drag moves the view. */
export type Gesture = 'orbit' | 'pan' | 'zoom';

/** The buttons of a pointer event (`PointerEvent.button`). */
const LEFT_BUTTON = 0;
const MIDDLE_BUTTON = 1;
const RIGHT_BUTTON = 2;

/** The zoom factor of one wheel notch: five notches double or halve the view. */
export const WHEEL_ZOOM_FACTOR = 1.15;

/** The zoom rate of a vertical zoom drag, per CSS pixel: a drag of 70 pixels doubles or halves the view. */
export const DRAG_ZOOM_RATE = 0.01;

/**
 * How far the pointer must move with the right button down before the view pans, in CSS pixels: a click without
 * moving stays a click (e.g. for a context menu of the UI).
 */
export const RIGHT_DRAG_THRESHOLD = 4;

/** The modifier keys held at the start of a drag. */
export interface Modifiers {
  readonly ctrl: boolean;
  readonly shift: boolean;
  readonly alt: boolean;
}

/** The gesture a button starts with the given modifiers, or none if the button stays with the UI. */
export function gestureFor(button: number, modifiers: Modifiers): Gesture | null {
  if (button === MIDDLE_BUTTON || (button === LEFT_BUTTON && modifiers.alt)) {
    if (modifiers.ctrl) {
      return 'pan';
    }
    return modifiers.shift ? 'zoom' : 'orbit';
  }
  return button === RIGHT_BUTTON ? 'pan' : null;
}

/** The zoom factor of a wheel event: below 1 (in) when the wheel turns away from the user. */
export function wheelZoomFactor(deltaY: number): number {
  return deltaY > 0 ? WHEEL_ZOOM_FACTOR : 1 / WHEEL_ZOOM_FACTOR;
}

/** The zoom factor of a vertical zoom drag by `dy` CSS pixels: dragging down zooms out. */
export function dragZoomFactor(dy: number): number {
  return Math.exp(dy * DRAG_ZOOM_RATE);
}

/** What the navigation moves. */
export interface NavigationTarget {
  orbit(dx: number, dy: number): void;
  pan(dx: number, dy: number): void;
  /** Scales the visible height by `factor` about a screen position (CSS pixels on the element). */
  zoomAt(at: ScreenPoint, factor: number): void;
  /** The centre of the view, about which a zoom drag zooms. */
  center(): ScreenPoint;
}

/** A drag in progress. */
interface Drag {
  readonly pointer: number;
  readonly gesture: Gesture;
  readonly start: ScreenPoint;
  last: ScreenPoint;
  /** Whether the drag has started to move the view (a right drag only after the threshold). */
  moving: boolean;
}

/**
 * The listeners of the navigation on an element. Invariant: they stay attached until [`Navigation.dispose`]; while
 * attached, the browser's own context menu over the element is suppressed (a right drag pans).
 */
export class Navigation {
  private drag: Drag | null = null;
  private readonly abort = new AbortController();

  /**
   * Attaches the listeners to `element`; the gestures on it move the view of `target`.
   *
   * # Preconditions
   * No other navigation is attached to the element.
   */
  constructor(
    private readonly element: HTMLElement,
    private readonly target: NavigationTarget,
  ) {
    const options = { signal: this.abort.signal };
    element.addEventListener('pointerdown', (e) => this.down(e), options);
    element.addEventListener('pointermove', (e) => this.move(e), options);
    element.addEventListener('pointerup', (e) => this.up(e), options);
    element.addEventListener('pointercancel', (e) => this.up(e), options);
    element.addEventListener('wheel', (e) => this.wheel(e), { ...options, passive: false });
    element.addEventListener('contextmenu', (e) => e.preventDefault(), options);
  }

  /** The position of an event on the element, in CSS pixels. */
  private position(e: MouseEvent): ScreenPoint {
    const r = this.element.getBoundingClientRect();
    return { x: e.clientX - r.left, y: e.clientY - r.top };
  }

  private down(e: PointerEvent): void {
    if (this.drag !== null || e.pointerType === 'touch') {
      return;
    }
    const gesture = gestureFor(e.button, { ctrl: e.ctrlKey, shift: e.shiftKey, alt: e.altKey });
    if (gesture === null) {
      return;
    }
    e.preventDefault();
    this.element.setPointerCapture(e.pointerId);
    const at = this.position(e);
    this.drag = { pointer: e.pointerId, gesture, start: at, last: at, moving: e.button !== RIGHT_BUTTON };
  }

  private move(e: PointerEvent): void {
    const drag = this.drag;
    if (drag?.pointer !== e.pointerId) {
      return;
    }
    const at = this.position(e);
    if (!drag.moving) {
      if (Math.hypot(at.x - drag.start.x, at.y - drag.start.y) < RIGHT_DRAG_THRESHOLD) {
        return;
      }
      drag.moving = true;
    }
    const dx = at.x - drag.last.x;
    const dy = at.y - drag.last.y;
    drag.last = at;
    switch (drag.gesture) {
      case 'orbit':
        this.target.orbit(dx, dy);
        break;
      case 'pan':
        this.target.pan(dx, dy);
        break;
      case 'zoom':
        this.target.zoomAt(this.target.center(), dragZoomFactor(dy));
        break;
    }
  }

  private up(e: PointerEvent): void {
    if (this.drag?.pointer !== e.pointerId) {
      return;
    }
    this.drag = null;
    if (this.element.hasPointerCapture(e.pointerId)) {
      this.element.releasePointerCapture(e.pointerId);
    }
  }

  private wheel(e: WheelEvent): void {
    if (e.deltaY === 0) {
      return;
    }
    e.preventDefault();
    this.target.zoomAt(this.position(e), wheelZoomFactor(e.deltaY));
  }

  /** Removes the listeners. */
  dispose(): void {
    this.abort.abort();
    this.drag = null;
  }
}
