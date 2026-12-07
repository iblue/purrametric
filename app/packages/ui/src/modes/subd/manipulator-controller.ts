// The manipulator in the 3D view: it draws its handles at the pivot of the selection, finds the handle under the pointer,
// and turns a drag of a handle into the amount of the Transform tool. Every frame of a drag changes the values of the
// tool, whose preview the kernel is asked for from the state before the drag; the release applies the tool as one step.
// With Alt a drag on a handle extrudes the selected faces or boundary edges first, in the same step: the values of the tool
// then say `extrude`, and the preview and the release send the extrusion and the motion as one batch. The amount is
// computed on the screen in the axes of the space the manipulator stands in; the kernel moves the vertices.
import { type App, type SubdValue } from '@purrametric/store';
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
import { followSelectionFrame } from './selection-frame';
import { extrudeInPlace } from './tools-topology';
import { SPACES, TRANSFORM_TOOL } from './tools-shape';
import { applyTool, buildContextOf, centreOf } from './tool-run';
import { defaultValues, selectedElements } from './tool';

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
  extrude: false,
  pivotSet: 0,
};

/** The spaces of the manipulator, as the tool Transform names them. */
export type ManipulatorSpace = (typeof SPACES)[number];

/** The space a text names; the world if it names none. */
function spaceNamed(text: SubdValue | undefined): ManipulatorSpace {
  return SPACES.find((space) => space === text) ?? 'world';
}

/**
 * Whether the axes of a space differ per vertex or per selection, so that only the kernel knows them: the frame of the
 * surface at the selection (the space Selection, and the space Normal, whose axes are those of the frame of the selection
 * where the manipulator stands and of every vertex where the motion is made).
 */
function standsInSelectionFrame(space: ManipulatorSpace): boolean {
  return space === 'selection' || space === 'normal';
}

/** A drag of a handle in progress. */
interface Drag {
  readonly handle: Handle;
  /** The space of the motion, which stays while the drag lasts. */
  readonly space: ManipulatorSpace;
  /** Whether the selection is extruded in place first, in the same step (an Alt drag). */
  readonly extrude: boolean;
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

/**
 * Creates the manipulator of the open cage on a viewer.
 *
 * # Preconditions
 * The mode is `subd`.
 */
export function createManipulator(app: App, viewer: Viewer): Manipulator {
  let drag: Drag | null = null;
  let hovered: Handle | null = null;
  /** The space the manipulator stands in: the one of the tool Transform while it is chosen, else the last one it had. */
  let space: ManipulatorSpace = 'world';

  const open = () => app.store.getState().subd;
  const project = (point: Vec) => viewer.project(point);

  const unfollowSpace = app.store.subscribe((state) => {
    if (state.subd?.tool?.id === TRANSFORM) {
      space = spaceNamed(state.subd.tool.values['space']);
    }
  });
  const selectionFrame = followSelectionFrame(
    app,
    () => standsInSelectionFrame(space),
    () => viewer.requestRender(),
  );

  /** The frame of the space the manipulator shows now: at the pivot, in the axes of the space. */
  const frameNow = (): ManipulatorFrame | null => {
    if (drag !== null) {
      return drag.frame;
    }
    const cage = open();
    if (cage === null || (cage.tool !== null && cage.tool.id !== TRANSFORM)) {
      return null;
    }
    if (standsInSelectionFrame(space)) {
      // Where the frame of the selection is the kernel's: there is none to show before it has answered.
      const frame = selectionFrame.current(cage.selection);
      return frame === null ? null : { origin: frame.origin, axes: [frame.x, frame.y, frame.z] };
    }
    const origin = centreOf(cage.held.cage, cage.selection);
    if (origin === null) {
      return null;
    }
    return { origin, axes: space === 'view' ? viewAxes(viewer.camera().orientation) : WORLD_FRAME_AXES };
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

  /**
   * The values a drag with the pointer at `at` stands for. The motion is given in the axes of the space of the drag: of
   * the frame shown, or, in the space Normal, in coordinates of the frame (the axes of the world as the coordinates),
   * which the kernel reads in the frame of each vertex.
   */
  const amountOf = (current: Drag, at: ScreenPoint): Readonly<Record<string, SubdValue>> | null => {
    const { handle, frame } = current;
    const centre = project(frame.origin);
    if (centre === null) {
      return null;
    }
    const perMillimetre = (axis: AxisIndex) => screenPerMillimetre(project, frame, axis);
    const axes = current.space === 'normal' ? WORLD_FRAME_AXES : frame.axes;
    const [x, y, z] = axes;
    switch (handle.kind) {
      case 'move': {
        const along = perMillimetre(handle.axis);
        if (along === null) {
          return null;
        }
        const mm = moveAlong(along, current.grab, at);
        const direction = axes[handle.axis];
        return { ...NEUTRAL_AMOUNT, moveX: direction[0] * mm, moveY: direction[1] * mm, moveZ: direction[2] * mm };
      }
      case 'plane': {
        const [a, b] = handle.axes;
        const [screenA, screenB] = [perMillimetre(a), perMillimetre(b)];
        const moved = screenA === null || screenB === null ? null : moveInPlane(screenA, screenB, current.grab, at);
        if (moved === null) {
          return null;
        }
        const [u, v] = [axes[a], axes[b]];
        return {
          ...NEUTRAL_AMOUNT,
          moveX: u[0] * moved[0] + v[0] * moved[1],
          moveY: u[1] * moved[0] + v[1] * moved[1],
          moveZ: u[2] * moved[0] + v[2] * moved[1],
        };
      }
      case 'turn': {
        // The sense of the turn on the screen follows the axis as it is drawn.
        const shown = frame.axes[handle.axis];
        const axis = axes[handle.axis];
        current.turn += turnAbout(centre, current.last, at, towardViewer(shown, viewer.viewDirection()));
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

  /** Whether the selected faces or boundary edges can be extruded: what Alt on a handle asks for. */
  const canExtrude = (): boolean => {
    const cage = open();
    return (
      cage !== null &&
      extrudeInPlace(selectedElements(cage.selection.values()), buildContextOf(app.store.getState(), cage)) !== null
    );
  };

  /** What a drag adds to every amount: its space, whether it extrudes first, and the pivot where the manipulator stood. */
  const settingsOf = (current: Drag): Readonly<Record<string, SubdValue>> => {
    const [pivotX, pivotY, pivotZ] = current.frame.origin;
    return { space: current.space, extrude: current.extrude, pivotX, pivotY, pivotZ, pivotSet: 1 };
  };

  /**
   * Begins the drag of a handle: the tool Transform gets the space, the pivot where the manipulator stands, and, with
   * `extrude`, the extrusion to make first. The preview and the release then send the extrusion and the motion as one
   * batch, which is one step of the history.
   */
  const begin = (handle: Handle, at: ScreenPoint, frame: ManipulatorFrame, extrude: boolean) => {
    const started: Drag = { handle, space, extrude, frame, grab: at, last: at, turn: 0 };
    drag = started;
    setAmount({ ...NEUTRAL_AMOUNT, ...settingsOf(started) });
  };

  const end = () => {
    drag = null;
  };

  return {
    pointerDown(input) {
      const frame = frameNow();
      const handle = frame === null ? null : handleAt(shownFor(frame, pixel), input.screen);
      if (frame === null || handle === null) {
        return false;
      }
      begin(handle, input.screen, frame, input.behind && canExtrude());
      return true;
    },

    pointerMove(input) {
      if (drag !== null) {
        const values = amountOf(drag, input.screen);
        drag.last = input.screen;
        if (values !== null) {
          setAmount({ ...values, ...settingsOf(drag) });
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
      unfollowSpace();
      selectionFrame.dispose();
    },
  };
}
