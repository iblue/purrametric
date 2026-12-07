// The manipulator in the 3D view: it draws its handles at the pivot of the selection, finds the handle under the pointer,
// and turns a drag of a handle into the amount of the Transform tool. Every frame of a drag changes the values of the
// tool, whose preview the kernel is asked for from the state before the drag; the release applies the tool as one step.
// With Alt a drag on a handle extrudes the selected faces or boundary edges first. The amount is computed on the screen;
// the kernel moves the vertices.
import type { Revived, SubdOp } from '@purrametric/protocol';
import { type App, type SubdState, type SubdValue } from '@purrametric/store';
import {
  emphasisCssColor,
  fillArrowHead,
  type OverlayContext,
  type ScreenPoint,
  strokeScreenPath,
  type Viewer,
} from '@purrametric/viewer/api';

import type { PointerInput } from '../controller';
import {
  type AxisIndex,
  type Handle,
  handleAt,
  type ManipulatorFrame,
  moveAlong,
  moveInPlane,
  remainingAxis,
  scaleAbout,
  scaleAlong,
  type ShownHandle,
  shownHandles,
  screenPerMillimetre,
  towardViewer,
  turnAbout,
  type Vec,
  viewAxes,
  WORLD_FRAME_AXES,
  BOX_HALF_PX,
} from './manipulator';
import { EXTRUDE_TOOL } from './tools-topology';
import { TRANSFORM_TOOL } from './tools-shape';
import { applyTool, buildContextOf, centreOf } from './tool-run';
import { defaultValues, meetsNeed, selectedElements } from './tool';

/** The colours of the three axes: red, green and blue, as in the manipulators of other modellers. */
export const AXIS_COLORS: readonly [string, string, string] = ['#e5484d', '#30a46c', '#3b82f6'];

/** The colour of the centre box, which scales along every axis: a neutral grey. */
export const CENTRE_COLOR = '#8b94a1';

/** The width of the lines of a handle, in CSS pixels. */
export const HANDLE_LINE_WIDTH = 2;

/** The width of the lines of the handle under the pointer or being dragged, in CSS pixels: wider by one. */
export const HANDLE_HOT_LINE_WIDTH = 3;

/** The opacity of the fill of a plane square: translucent, so that the model shows through. */
export const SQUARE_FILL_OPACITY = 0.35;

/** The opacity of a handle that is not the one being dragged while one is: it recedes. */
export const RECEDING_OPACITY = 0.35;

/** The values of the Transform tool that stand for no motion: what a drag starts from and what it returns to. */
export const NEUTRAL_AMOUNT: Readonly<Record<string, SubdValue>> = {
  moveX: 0,
  moveY: 0,
  moveZ: 0,
  turn: 0,
  scaleX: 1,
  scaleY: 1,
  scaleZ: 1,
};

/** A drag of a handle in progress. */
interface Drag {
  readonly handle: Handle;
  /** The frame of the space at the start: it stays while the drag lasts, also if the camera moves. */
  readonly frame: ManipulatorFrame;
  /** Where the pointer grabbed the handle. */
  readonly grab: ScreenPoint;
  /** Where the pointer was at the last step. */
  last: ScreenPoint;
  /** The turn so far, in radians. */
  turn: number;
}

/** The manipulator as the controller of the mode uses it. */
export interface Manipulator {
  /** Takes a press on a handle: begins its drag; whether a handle was under the pointer. */
  pointerDown(input: PointerInput): boolean;
  /** Follows the pointer: moves the amount of a drag, or finds the handle under it; whether it is on a handle. */
  pointerMove(input: PointerInput): boolean;
  /** Ends a drag by applying it; whether there was one. */
  pointerUp(): boolean;
  /** The pointer left the view: a drag ends without an amount. */
  pointerLeave(): void;
  /** Ends a drag without applying it; whether there was one. */
  cancel(): boolean;
  /** Whether a handle lies under the point: a press with Alt there extrudes instead of moving the view. */
  takes(at: ScreenPoint): boolean;
  /** Draws the handles. */
  paint(overlay: OverlayContext): void;
  /** Whether a handle is being dragged. */
  dragging(): boolean;
  dispose(): void;
}

/** The plane of the Transform tool: its id, as the registry names it. */
const TRANSFORM = TRANSFORM_TOOL.id;

/** The color of a handle. */
function colorOf(handle: Handle): string {
  switch (handle.kind) {
    case 'scaleAll':
      return CENTRE_COLOR;
    case 'move':
    case 'scale':
    case 'turn':
      return AXIS_COLORS[handle.axis];
    case 'plane': {
      // The square is in the color of the axis it is the plane of.
      return AXIS_COLORS[remainingAxis(handle.axes)];
    }
  }
}

/** Whether two handles are the same. */
function sameHandle(a: Handle | null, b: Handle | null): boolean {
  return a !== null && b !== null && JSON.stringify(a) === JSON.stringify(b);
}

/** Paints one handle in `color`, at the opacity and width its state asks for. */
function paintHandle(overlay: OverlayContext, shown: ShownHandle, color: string, hot: boolean, opacity: number): void {
  const { context } = overlay;
  context.save();
  context.globalAlpha = opacity;
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = hot ? HANDLE_HOT_LINE_WIDTH : HANDLE_LINE_WIDTH;
  context.lineJoin = 'round';
  const { handle, path, at } = shown;
  switch (handle.kind) {
    case 'move': {
      strokeScreenPath(context, path);
      const [from, tip] = path;
      if (from !== undefined && tip !== undefined) {
        fillArrowHead(context, from, tip);
      }
      break;
    }
    case 'turn':
      strokeScreenPath(context, path);
      break;
    case 'plane': {
      context.globalAlpha = opacity * SQUARE_FILL_OPACITY;
      context.beginPath();
      path.forEach((point, i) => (i === 0 ? context.moveTo(point.x, point.y) : context.lineTo(point.x, point.y)));
      context.closePath();
      context.fill();
      context.globalAlpha = opacity;
      context.stroke();
      break;
    }
    case 'scale':
    case 'scaleAll':
      if (at !== null) {
        context.fillRect(at.x - BOX_HALF_PX, at.y - BOX_HALF_PX, 2 * BOX_HALF_PX, 2 * BOX_HALF_PX);
      }
      break;
  }
  context.restore();
}

/** The values of a scaling with the axes of the frame it scales along. */
function framed(
  factors: Readonly<Record<string, number>>,
  x: Vec,
  y: Vec,
  z: Vec,
): Readonly<Record<string, SubdValue>> {
  return {
    ...NEUTRAL_AMOUNT,
    ...factors,
    frameXX: x[0],
    frameXY: x[1],
    frameXZ: x[2],
    frameYX: y[0],
    frameYY: y[1],
    frameYZ: y[2],
    frameZX: z[0],
    frameZY: z[1],
    frameZZ: z[2],
  };
}

/** The extrusion with no distance that an Alt drag begins with, for the selection; none if nothing can be extruded. */
function extrusionOps(app: App, open: SubdState): readonly Revived<SubdOp>[] | null {
  const selected = selectedElements(open.selection.values());
  if (!meetsNeed(EXTRUDE_TOOL.needs, selected)) {
    return null;
  }
  const values = { ...defaultValues(EXTRUDE_TOOL), distance: 0 };
  return EXTRUDE_TOOL.build(selected, values, buildContextOf(app.store.getState(), open));
}

/**
 * Creates the manipulator of the open cage on a viewer.
 *
 * # Preconditions
 * The mode is `subd`.
 */
export function createManipulator(app: App, viewer: Viewer): Manipulator {
  let drag: Drag | null = null;
  let hovered: Handle | null = null;
  /** Whether the button is held, also while an Alt press waits for its extrusion. */
  let pressed = false;
  let last: PointerInput | null = null;

  const open = (): SubdState | null => app.store.getState().subd;
  const project = (point: Vec) => viewer.project(point);

  /** The frame of the space the manipulator shows now: at the pivot, in the axes of the tool's space. */
  const frameNow = (): ManipulatorFrame | null => {
    if (drag !== null) {
      return drag.frame;
    }
    const cage = open();
    if (cage === null || (cage.tool !== null && cage.tool.id !== TRANSFORM)) {
      return null;
    }
    const origin = centreOf(cage.held.cage, cage.selection);
    if (origin === null) {
      return null;
    }
    const view = cage.tool?.values['space'] === 'view';
    return { origin, axes: view ? viewAxes(viewer.camera().orientation) : WORLD_FRAME_AXES };
  };

  const shownFor = (frame: ManipulatorFrame, pixel: number) =>
    shownHandles((point) => viewer.project(point), frame, pixel);

  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });

  /** Sets the values of the Transform tool, choosing the tool first if it is not chosen. */
  const setAmount = (values: Readonly<Record<string, SubdValue>>) => {
    const cage = open();
    if (cage?.tool?.id !== TRANSFORM) {
      app.actions.setSubdTool({
        id: TRANSFORM,
        values: { ...defaultValues(TRANSFORM_TOOL), ...values },
        selective: true,
      });
    } else {
      app.actions.setSubdValues(values);
    }
  };

  /** The values a drag with the pointer at `at` stands for. */
  const amountOf = (current: Drag, at: ScreenPoint): Readonly<Record<string, SubdValue>> | null => {
    const { handle, frame } = current;
    const centre = project(frame.origin);
    if (centre === null) {
      return null;
    }
    const perMillimetre = (axis: AxisIndex) => screenPerMillimetre(project, frame, axis);
    const [x, y, z] = frame.axes;
    switch (handle.kind) {
      case 'move': {
        const along = perMillimetre(handle.axis);
        if (along === null) {
          return null;
        }
        const mm = moveAlong(along, current.grab, at);
        const direction = frame.axes[handle.axis];
        return { ...NEUTRAL_AMOUNT, moveX: direction[0] * mm, moveY: direction[1] * mm, moveZ: direction[2] * mm };
      }
      case 'plane': {
        const [a, b] = handle.axes;
        const [screenA, screenB] = [perMillimetre(a), perMillimetre(b)];
        const moved = screenA === null || screenB === null ? null : moveInPlane(screenA, screenB, current.grab, at);
        if (moved === null) {
          return null;
        }
        const [u, v] = [frame.axes[a], frame.axes[b]];
        return {
          ...NEUTRAL_AMOUNT,
          moveX: u[0] * moved[0] + v[0] * moved[1],
          moveY: u[1] * moved[0] + v[1] * moved[1],
          moveZ: u[2] * moved[0] + v[2] * moved[1],
        };
      }
      case 'turn': {
        const axis = frame.axes[handle.axis];
        current.turn += turnAbout(centre, current.last, at, towardViewer(axis, viewer.viewDirection()));
        return { ...NEUTRAL_AMOUNT, about: 'drag', turn: current.turn, axisX: axis[0], axisY: axis[1], axisZ: axis[2] };
      }
      case 'scale': {
        const along = perMillimetre(handle.axis);
        const factor = along === null ? null : scaleAlong(along, centre, current.grab, at);
        if (factor === null) {
          return null;
        }
        const factors = [1, 1, 1];
        factors[handle.axis] = factor;
        return framed({ scaleX: factors[0] ?? 1, scaleY: factors[1] ?? 1, scaleZ: factors[2] ?? 1 }, x, y, z);
      }
      case 'scaleAll': {
        const factor = scaleAbout(centre, current.grab, at);
        return factor === null ? null : framed({ scaleX: factor, scaleY: factor, scaleZ: factor }, x, y, z);
      }
    }
  };

  const begin = (handle: Handle, at: ScreenPoint, frame: ManipulatorFrame) => {
    drag = { handle, frame, grab: at, last: at, turn: 0 };
    const cage = open();
    const space = cage?.tool?.values['space'];
    setAmount({ ...NEUTRAL_AMOUNT, space: space === 'view' ? 'view' : 'world' });
  };

  const end = () => {
    drag = null;
    pressed = false;
  };

  return {
    pointerDown(input) {
      const frame = frameNow();
      const handle = frame === null ? null : handleAt(shownFor(frame, pixel), input.screen);
      if (frame === null || handle === null) {
        return false;
      }
      pressed = true;
      last = input;
      const cage = open();
      const ops = input.behind && cage !== null ? extrusionOps(app, cage) : null;
      if (ops === null) {
        begin(handle, input.screen, frame);
        return true;
      }
      // With Alt the faces or edges are extruded first, in a step of their own; the handle then drags what was made.
      void app.actions.editSubd(ops).then((result) => {
        const now = open();
        const moved = now === null ? null : frameNow();
        if (result.kind === 'ok' && pressed && last !== null && moved !== null) {
          begin(handle, last.screen, moved);
        }
      });
      return true;
    },

    pointerMove(input) {
      last = input;
      if (drag !== null) {
        const values = amountOf(drag, input.screen);
        drag.last = input.screen;
        if (values !== null) {
          setAmount(values);
        }
        return true;
      }
      const frame = frameNow();
      const over = frame === null ? null : handleAt(shownFor(frame, pixel), input.screen);
      if (!sameHandle(over, hovered)) {
        hovered = over;
        viewer.requestRender();
      }
      return over !== null;
    },

    pointerUp() {
      const was = drag !== null;
      end();
      if (was) {
        void applyTool(app).then(() => setAmount(NEUTRAL_AMOUNT));
      }
      return was;
    },

    pointerLeave() {
      hovered = null;
      if (drag !== null) {
        end();
        setAmount(NEUTRAL_AMOUNT);
      }
    },

    cancel() {
      const was = drag !== null;
      if (was) {
        end();
        setAmount(NEUTRAL_AMOUNT);
      }
      return was;
    },

    takes(at) {
      const frame = frameNow();
      return frame !== null && handleAt(shownFor(frame, pixel), at) !== null;
    },

    paint(overlay) {
      const frame = frameNow();
      if (frame === null) {
        return;
      }
      for (const shown of shownHandles((point) => overlay.project(point), frame, overlay.pixel)) {
        const active = sameHandle(drag?.handle ?? null, shown.handle);
        const hot = active || (drag === null && sameHandle(hovered, shown.handle));
        const opacity = drag === null || active ? 1 : RECEDING_OPACITY;
        paintHandle(overlay, shown, hot ? emphasisCssColor('hover') : colorOf(shown.handle), hot, opacity);
      }
    },

    dragging: () => drag !== null,

    dispose() {
      stopPixel();
    },
  };
}
