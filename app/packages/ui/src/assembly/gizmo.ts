// The handles of a rigid motion in the 3D view: arrows and squares that shift and arcs that turn, standing at a frame;
// a drag of one stands for a shift, or for a turn about the axis of the arc through the frame's origin. The motion is
// computed from screen positions alone (see the manipulator) and handed to the page when the drag ends, which sends it
// to the kernel: the kernel moves the component, the UI only draws the handles and the path of the drag.
import { emphasisCssColor, type OverlayContext, strokeScreenPath, type Viewer } from '@purrametric/viewer/api';

import type { PointerInput } from '../modes/controller';
import {
  type Handle,
  handleAt,
  type ManipulatorFrame,
  sameHandle,
  shiftOf,
  type ShownHandle,
  shownHandles,
  towardViewer,
  turnAbout,
  type Vec,
} from '../modes/manipulator';
import { paintHandles } from '../modes/manipulator-paint';

/** What a drag of a handle stands for, in world coordinates. */
export type RigidMotion =
  | { readonly kind: 'shift'; readonly shift: Vec }
  /** A turn by `angle` radians about the unit `axis` through `origin`, counter-clockwise looking against the axis. */
  | { readonly kind: 'turn'; readonly origin: Vec; readonly axis: Vec; readonly angle: number };

/** The dashes of the path of a shift, in CSS pixels: drawn and left out. */
const PATH_DASH: readonly number[] = [4, 3];

/** A drag of a handle in progress. */
interface Drag {
  readonly handle: Handle;
  /** The frame at the start, which stays while the drag lasts, also if the camera moves. */
  readonly frame: ManipulatorFrame;
  /** Where the pointer grabbed the handle. */
  readonly grab: PointerInput['screen'];
  /** Where the pointer was at the last step, for the turn. */
  last: PointerInput['screen'];
  /** The turn so far, in radians. */
  turn: number;
  /** The motion the drag stands for so far, none before the pointer moved. */
  motion: RigidMotion | null;
}

/** The handles of a rigid motion as a page of the assembly uses them. */
export interface Gizmo {
  /** Takes a press on a handle: begins its drag; whether a handle was under the pointer. */
  pointerDown(input: PointerInput): boolean;
  /** Follows the pointer: the motion of a drag, or the handle under it; whether it is on a handle or dragging. */
  pointerMove(input: PointerInput): boolean;
  /** Ends a drag; the motion it stands for, none without a drag or before the pointer moved. */
  pointerUp(): RigidMotion | null;
  /** The pointer left the view: a drag ends without a motion. */
  pointerLeave(): void;
  /** Draws the handles, and the path of a shift being dragged. */
  paint(overlay: OverlayContext): void;
  dispose(): void;
}

/** The handles of a rigid motion among those of the manipulator: the arrows, the squares and the arcs. */
function rigid(shown: readonly ShownHandle[]): readonly ShownHandle[] {
  return shown.filter(({ handle }) => handle.kind === 'move' || handle.kind === 'plane' || handle.kind === 'turn');
}

/** The point `p` shifted by `shift`. */
function shifted(p: Vec, shift: Vec): Vec {
  return [p[0] + shift[0], p[1] + shift[1], p[2] + shift[2]];
}

/**
 * Creates the handles of a rigid motion on a viewer, standing at the frame `frameNow` gives (none hides them).
 *
 * # Preconditions
 * None.
 */
export function createGizmo(viewer: Viewer, frameNow: () => ManipulatorFrame | null): Gizmo {
  let drag: Drag | null = null;
  let hovered: Handle | null = null;
  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });
  const project = (point: Vec) => viewer.project(point);
  const shownAt = (frame: ManipulatorFrame) => rigid(shownHandles(project, frame, pixel));

  /** The motion of the drag with the pointer at `at`. */
  const motionOf = (current: Drag, at: PointerInput['screen']): RigidMotion | null => {
    const { handle, frame } = current;
    if (handle.kind !== 'turn') {
      const shift = shiftOf(project, frame, handle, frame.axes, current.grab, at);
      return shift === null ? null : { kind: 'shift', shift };
    }
    const centre = project(frame.origin);
    if (centre === null) {
      return null;
    }
    const axis = frame.axes[handle.axis];
    current.turn += turnAbout(centre, current.last, at, towardViewer(axis, viewer.viewDirection()));
    current.last = at;
    return { kind: 'turn', origin: frame.origin, axis, angle: current.turn };
  };

  return {
    pointerDown(input) {
      const frame = frameNow();
      const handle = drag === null && frame !== null ? handleAt(shownAt(frame), input.screen) : null;
      if (frame === null || handle === null) {
        return false;
      }
      drag = { handle, frame, grab: input.screen, last: input.screen, turn: 0, motion: null };
      viewer.requestPaint();
      return true;
    },

    pointerMove(input) {
      if (drag !== null) {
        drag.motion = motionOf(drag, input.screen);
        viewer.requestPaint();
        return true;
      }
      const frame = frameNow();
      const over = frame === null ? null : handleAt(shownAt(frame), input.screen);
      if (!sameHandle(over, hovered) && (over !== null || hovered !== null)) {
        hovered = over;
        viewer.requestPaint();
      }
      return over !== null;
    },

    pointerUp() {
      const motion = drag?.motion ?? null;
      if (drag !== null) {
        drag = null;
        viewer.requestPaint();
      }
      return motion;
    },

    pointerLeave() {
      drag = null;
      hovered = null;
      viewer.requestPaint();
    },

    paint(overlay) {
      const frame = drag?.frame ?? frameNow();
      if (frame === null) {
        return;
      }
      const shown = rigid(shownHandles((point) => overlay.project(point), frame, overlay.pixel));
      paintHandles(overlay, shown, drag?.handle ?? null, hovered);
      const motion = drag?.motion ?? null;
      if (motion?.kind !== 'shift') {
        return;
      }
      const from = overlay.project(frame.origin);
      const to = overlay.project(shifted(frame.origin, motion.shift));
      if (from === null || to === null) {
        return;
      }
      const { context } = overlay;
      context.save();
      context.strokeStyle = emphasisCssColor('hover');
      context.setLineDash([...PATH_DASH]);
      strokeScreenPath(context, [from, to]);
      context.restore();
    },

    dispose() {
      stopPixel();
    },
  };
}
