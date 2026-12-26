// The handles a feature's page draws over the model and lets the user drag or click: the marks of its lengths and
// angles, the connectors of a loft, the control points of an Edit Curve, the nets of a Freeform, the markers a page
// shows to click (e.g. the instances of a pattern). Each kind has a controller of its own; the page's controller asks
// them in order, so that a handle in front takes the pointer before the model under it.
import type { NameId } from '@purrametric/protocol';
import type { App } from '@purrametric/store';
import type { OverlayContext, Viewer } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../ui-store';
import type { KeyInput, PointerInput, WheelInput } from './controller';

/** What the controller of a page does with one kind of handles; each handler returns whether the handles took the input. */
export interface HandlesController {
  pointerDown(input: PointerInput): boolean;
  pointerMove(input: PointerInput): boolean;
  pointerUp(): boolean;
  /** The pointer left the view: a drag ends, nothing is hovered. */
  pointerLeave(): void;
  wheel(input: WheelInput): boolean;
  /** Handles a key; returns whether it did. Left out by handles that take none. */
  keyDown?(input: KeyInput): boolean;
  /** A key that some handles of the page handled was released; left out by handles that hold none. */
  keyUp?(input: KeyInput): void;
  paint(overlay: OverlayContext): void;
  /** Whether a handle of the kind is being dragged. */
  dragging(): boolean;
  /**
   * The object of the model the handle under the pointer stands for, which the view emphasizes as hovered while the
   * handle has the pointer; none if no handle is under it or the one there stands for none.
   */
  hoveredObject(): NameId | null;
  dispose(): void;
}

/** What the handles work with. */
export interface HandlesDependencies {
  readonly app: App;
  readonly ui: StoreApi<UiState>;
  readonly viewer: Viewer;
}

/**
 * The handles of several kinds as one, asked in the order of `controllers`: a press, a move and the wheel go to the first
 * that takes them, and while one drags, every move goes to it alone; the ones after the one that takes a move forget
 * what they hovered, so that one handle at most is emphasized and stands for a hovered object. Each paints, the later on
 * top.
 *
 * # Preconditions
 * None.
 */
export function combinedHandles(controllers: readonly HandlesController[]): HandlesController {
  return {
    pointerDown: (input) => controllers.some((controller) => controller.pointerDown(input)),
    pointerMove(input) {
      const dragging = controllers.find((controller) => controller.dragging());
      if (dragging !== undefined) {
        return dragging.pointerMove(input);
      }
      let taken = false;
      for (const controller of controllers) {
        if (taken) {
          controller.pointerLeave();
        } else {
          taken = controller.pointerMove(input);
        }
      }
      return taken;
    },
    pointerUp: () => controllers.map((controller) => controller.pointerUp()).some((took) => took),
    pointerLeave() {
      for (const controller of controllers) {
        controller.pointerLeave();
      }
    },
    wheel: (input) => controllers.some((controller) => controller.wheel(input)),
    keyDown: (input) => controllers.some((controller) => controller.keyDown?.(input) ?? false),
    keyUp(input) {
      for (const controller of controllers) {
        controller.keyUp?.(input);
      }
    },
    paint(overlay) {
      for (const controller of controllers) {
        controller.paint(overlay);
      }
    },
    dragging: () => controllers.some((controller) => controller.dragging()),
    hoveredObject: () =>
      controllers.reduce<NameId | null>((found, controller) => found ?? controller.hoveredObject(), null),
    dispose() {
      for (const controller of controllers) {
        controller.dispose();
      }
    },
  };
}
