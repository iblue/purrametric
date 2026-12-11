// The manipulator of a feature's page in the 3D view: arrows and squares that shift, arcs that turn and a box that
// scales, for a feature whose parameters hold a motion (see `FeatureModule.manipulator`). Where it stands the kernel
// tells with the preview, as a frame; which handles it has and what a drag of one makes of the parameters, the module
// of the feature says. A drag is read on the screen alone (see the manipulator): how far the pointer went along the
// projected axes, by which angle about the projected centre, by which ratio of distances from it. What the motion does
// to the model the kernel decides with the next preview.
import type { FrameView, Revived } from '@purrametric/protocol';
import { type AppState, expressionOf, shownAnswer, type Spec } from '@purrametric/store';
import type { ScreenPoint, Viewer } from '@purrametric/viewer/api';

import { changeDraft } from '../features/pages';
import { withFeature } from '../features/registry';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import {
  type AxisIndex,
  type Handle,
  handleAt,
  handles,
  type ManipulatorFrame,
  type Projection,
  sameHandle,
  scaleAbout,
  shiftOf,
  type ShownHandle,
  shownHandles,
  towardViewer,
  turnAbout,
  type Vec,
  WORLD_FRAME_AXES,
} from './manipulator';
import { paintHandles } from './manipulator-paint';

/** The manipulator of the open page: where it stands and the handles the user can drag. */
export interface PageManipulator {
  readonly frame: ManipulatorFrame;
  readonly handles: readonly Handle[];
}

/** What a drag of a handle stands for, in the frame of the manipulator. */
export type DraggedMotion =
  /** A shift, in mm along each axis of the frame. */
  | { readonly kind: 'shift'; readonly shift: Vec }
  /** A turn about an axis of the frame through its origin, in radians, counter-clockwise looking against the axis. */
  | { readonly kind: 'turn'; readonly axis: AxisIndex; readonly angle: number }
  /** A scaling about the origin of the frame. */
  | { readonly kind: 'scale'; readonly factor: number };

/** A drag of a handle in progress. */
export interface ManipulatorDrag {
  readonly handle: Handle;
  /** The frame at the start, which the drag is read in while it lasts, also once the kernel reports the next. */
  readonly frame: ManipulatorFrame;
  /** The parameters at the start, which every step of the drag changes anew. */
  readonly spec: Spec;
  /** Where the pointer grabbed the handle. */
  readonly grab: ScreenPoint;
  /** Where the pointer was at the last step, and the turn up to there, in radians. */
  readonly last: ScreenPoint;
  readonly turn: number;
}

/** What a drag needs of the 3D view: where a point is seen, and from where. */
export type ManipulatorView = Pick<Viewer, 'project' | 'viewDirection'>;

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
 * The drag with the pointer at `at`: what it stands for from its start, and the drag as it goes on from there (a turn
 * adds up step by step, so that it can go round more than once). No motion for a square whose plane is seen edge on,
 * where the centre lies behind the camera, for a box grabbed at the centre, and for a handle that moves nothing.
 *
 * # Preconditions
 * The handle of the drag is one `shownHandles` shows for its frame under `view`.
 */
export function draggedMotion(
  view: ManipulatorView,
  drag: ManipulatorDrag,
  at: ScreenPoint,
): { readonly motion: DraggedMotion | null; readonly drag: ManipulatorDrag } {
  const { handle, frame } = drag;
  const project: Projection = (point) => view.project(point);
  switch (handle.kind) {
    case 'move':
    case 'plane': {
      // Carried by the unit axes, the travel along each axis of the frame is the shift in the frame's coordinates.
      const shift = shiftOf(project, frame, handle, WORLD_FRAME_AXES, drag.grab, at);
      return { motion: shift === null ? null : { kind: 'shift', shift }, drag };
    }
    case 'turn': {
      const centre = project(frame.origin);
      if (centre === null) {
        return { motion: null, drag };
      }
      const facing = towardViewer(frame.axes[handle.axis], view.viewDirection());
      const turn = drag.turn + turnAbout(centre, drag.last, at, facing);
      return { motion: { kind: 'turn', axis: handle.axis, angle: turn }, drag: { ...drag, last: at, turn } };
    }
    case 'scaleAll': {
      const centre = project(frame.origin);
      const factor = centre === null ? null : scaleAbout(centre, drag.grab, at);
      return { motion: factor === null ? null : { kind: 'scale', factor }, drag };
    }
    case 'scale':
      return { motion: null, drag };
  }
}

/**
 * The parameters `spec` after the motion of a drag, through the module of their kind.
 *
 * # Preconditions
 * The module of the kind has a manipulator with the handle that was dragged (see `pageManipulator`).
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
