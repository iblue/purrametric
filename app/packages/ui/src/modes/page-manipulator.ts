// The manipulator of a feature's page in the 3D view: arrows and squares that shift, arcs that turn and a box that
// scales, for a feature whose parameters hold a motion (see `FeatureModule.manipulator`). Where it stands the kernel
// tells with the preview, as a frame; which handles it has and what a drag of one makes of the parameters, the module
// of the feature says. A drag is read on the screen alone (see `draggedMotion`); what the motion does to the model the
// kernel decides with the next preview.
import type { FrameView, Revived } from '@purrametric/protocol';
import { type AppState, expressionOf, shownAnswer, type Spec } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';

import { changeDraft } from '../features/pages';
import { withFeature } from '../features/registry';
import { PRIMARY_BUTTON } from './controller';
import { type DraggedMotion, draggedMotion, type HandleDrag } from './handle-drag';
import type { HandlesController, HandlesDependencies } from './handles';
import {
  type Handle,
  handleAt,
  handles,
  type ManipulatorFrame,
  sameHandle,
  type ShownHandle,
  shownHandles,
} from './manipulator';
import { paintHandles } from './manipulator-paint';

/** The manipulator of the open page: where it stands and the handles the user can drag. */
export interface PageManipulator {
  readonly frame: ManipulatorFrame;
  readonly handles: readonly Handle[];
}

/** A drag of a handle in progress. */
export interface ManipulatorDrag extends HandleDrag {
  /** The parameters at the start, which every step of the drag changes anew. */
  readonly spec: Spec;
}

/** The frame of a manipulator for the frame the kernel reports. */
export function manipulatorFrame(view: Revived<FrameView>): ManipulatorFrame {
  return { origin: view.origin, axes: [view.x, view.y, view.z] };
}

/**
 * The manipulator of the open page: at the frame the kernel reported with the preview shown (or the one still in view
 * while the next is pending), with the handles the module of the feature has for the draft, without those that would
 * change a number that follows an expression of variables.
 *
 * # Preconditions
 * None; without an open page, a preview, or a feature with a manipulator, none.
 */
export function pageManipulator(state: Pick<AppState, 'mode'>): PageManipulator | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature') {
    return null;
  }
  const answer = shownAnswer(mode.draft.preview);
  if (answer?.status !== 'shown' || answer.manipulator === null) {
    return null;
  }
  const frame = manipulatorFrame(answer.manipulator);
  const { expressions } = mode.draft;
  return withFeature(mode.draft.spec, (module, spec): PageManipulator | null => {
    const { manipulator } = module;
    if (manipulator === null) {
      return null;
    }
    const free = (handle: Handle) => {
      const numbers = manipulator.numbers(spec, handle);
      return numbers !== null && numbers.every((number) => expressionOf(expressions, number) === null);
    };
    return { frame, handles: handles().filter(free) };
  });
}

/**
 * Those of the handles `shown` on the screen that the manipulator `allowed` has.
 *
 * # Preconditions
 * None.
 */
export function allowedHandles(shown: readonly ShownHandle[], allowed: readonly Handle[]): readonly ShownHandle[] {
  return shown.filter(({ handle }) => allowed.some((candidate) => sameHandle(candidate, handle)));
}

/**
 * The parameters `spec` after the motion of a drag, through the module of their kind.
 *
 * # Preconditions
 * The module of the kind has a manipulator with the handle that was dragged (see `pageManipulator`); none has a box that
 * scales along one axis.
 */
export function withDraggedMotion(spec: Spec, motion: DraggedMotion): Spec {
  return withFeature(spec, (module, typed): Spec => {
    const { manipulator } = module;
    if (manipulator === null) {
      return typed;
    }
    switch (motion.kind) {
      case 'shift':
        return manipulator.shifted(typed, motion.shift);
      case 'turn':
        return manipulator.turned(typed, motion.axis, motion.angle);
      case 'scale':
        return manipulator.scaled(typed, motion.factor);
    }
  });
}

/**
 * The manipulator of the open page: drawn on the overlay, the handle under the pointer emphasized; a press on a handle
 * starts a drag that changes the draft from the parameters it began with at every step that changes them, until the
 * button is released or the pointer leaves the view, and tells the store while it lasts (`setDragging`), which previews
 * coarse meanwhile and at rest after it. The handles stand where the kernel reports them, so they follow a drag with
 * the preview. The overlay is drawn again whenever the draft changes.
 *
 * # Preconditions
 * None; without an open page of a feature with a manipulator there are no handles and they take no input.
 */
export function manipulatorController({ app, viewer }: HandlesDependencies): HandlesController {
  let drag: ManipulatorDrag | null = null;
  /** The parameters the drag sent last, as text: a step that leaves them as they are is not sent again. */
  let sent: string | null = null;
  let hovered: Handle | null = null;
  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });
  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode) {
      viewer.requestPaint();
    }
  });
  /** The handle of the manipulator under the pointer at `at`, with the frame it stands at; none if none. */
  const grabbed = (at: ScreenPoint) => {
    const manipulator = pageManipulator(app.store.getState());
    if (manipulator === null) {
      return null;
    }
    const shown = shownHandles((point) => viewer.project(point), manipulator.frame, pixel);
    const handle = handleAt(allowedHandles(shown, manipulator.handles), at);
    return handle === null ? null : { handle, frame: manipulator.frame };
  };
  const setHovered = (handle: Handle | null) => {
    if (!sameHandle(handle, hovered) && (handle !== null || hovered !== null)) {
      hovered = handle;
      viewer.requestPaint();
    }
  };
  /** Ends the drag in progress, if one is: the store previews the draft at rest again. */
  const endDrag = () => {
    if (drag !== null) {
      drag = null;
      sent = null;
      app.actions.setDragging(false);
      viewer.requestPaint();
    }
  };
  return {
    pointerDown(input) {
      const { mode } = app.store.getState();
      const hit = input.button === PRIMARY_BUTTON && drag === null ? grabbed(input.screen) : null;
      if (hit === null || mode.kind !== 'editFeature') {
        return false;
      }
      drag = { ...hit, spec: mode.draft.spec, grab: input.screen, last: input.screen, turn: 0 };
      app.actions.setDragging(true);
      setHovered(hit.handle);
      viewer.requestPaint();
      return true;
    },
    pointerMove(input) {
      if (drag === null) {
        const hit = grabbed(input.screen);
        setHovered(hit?.handle ?? null);
        return hit !== null;
      }
      const step = draggedMotion(viewer, drag, input.screen);
      drag = step.drag;
      if (step.motion !== null) {
        const spec = withDraggedMotion(drag.spec, step.motion);
        const text = JSON.stringify(spec);
        if (text !== sent) {
          sent = text;
          changeDraft(app, spec);
        }
      }
      return true;
    },
    pointerUp() {
      const dragging = drag !== null;
      endDrag();
      return dragging;
    },
    pointerLeave() {
      endDrag();
      setHovered(null);
    },
    wheel: () => false,
    paint(overlay) {
      const manipulator = pageManipulator(app.store.getState());
      // While a preview is refused, a drag goes on at the frame it began at, with the handle it holds.
      const frame = manipulator?.frame ?? drag?.frame ?? null;
      if (frame === null) {
        return;
      }
      const allowed = manipulator?.handles ?? (drag === null ? [] : [drag.handle]);
      const shown = shownHandles((point) => overlay.project(point), frame, overlay.pixel);
      paintHandles(overlay, allowedHandles(shown, allowed), drag?.handle ?? null, hovered);
    },
    dragging: () => drag !== null,
    hoveredObject: () => null,
    dispose() {
      endDrag();
      stopPixel();
      unsubscribe();
    },
  };
}
