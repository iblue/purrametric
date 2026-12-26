// The handle on the selection of a cage in the 3D view: as soon as something is selected and no other tool is chosen, the
// manipulator stands on it. It finds the handle under the pointer, turns the way of the pointer into the amount of the
// drag, and lets `HandleMoves` show and make it. An element of the cage dragged itself, without a handle, moves the
// selection along the normal of the surface there. With Alt a drag on a handle extrudes the selected faces or boundary
// edges first, in the same step; with Shift the drag follows a tenth of the way of the pointer. The amount is computed on
// the screen in the axes the handle stands in; the kernel moves the vertices.
import type { FrameView, Revived, SubdElement } from '@purrametric/protocol';
import { type App, elementKey, type SubdState } from '@purrametric/store';
import {
  CAGE_VERTEX_PICK_RADIUS,
  type OverlayContext,
  screenLength,
  type ScreenPoint,
  type Viewer,
} from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../../ui-store';
import type { PointerInput } from '../controller';
import { type FinePointer, followFine } from '../fine-drag';
import {
  centreBoxAside,
  type Handle,
  handleAt,
  handleLength,
  type ManipulatorFrame,
  MIN_AXIS_PX,
  type Projection,
  sameHandle,
  scaleAbout,
  scaleAlong,
  type ShownHandle,
  shownHandles,
  screenPerMillimetre,
  shiftOf,
  towardViewer,
  turnAbout,
  type Vec,
  viewAxes,
  WORLD_FRAME_AXES,
} from '../manipulator';
import { paintHandles } from '../manipulator-paint';
import { type HandleAmount, movedBy, movedTo, scaledBy, turnedBy } from './handle-amounts';
import { createHandleMoves } from './handle-moves';
import { type HandleSpace, isSoft, sameSettings, settingsOfValues } from './handle-settings';
import { followSelectionFrame } from './selection-frame';
import { selectedElements } from './tool';
import { toolById } from './tool-registry';
import { applyTool, buildContextOf, centreOf, verticesOfSelection } from './tool-run';
import { extrudeInPlace } from './tools-topology';
import { TRANSFORM_TOOL } from './tools-shape';

/** The arrow along the normal of the surface, the third axis of the frame of a selection. */
const NORMAL_ARROW: Handle = { kind: 'move', axis: 2 };

/** A drag in progress. */
interface Drag {
  readonly handle: Handle;
  /** The space the amount is given in, which stays while the drag lasts. */
  readonly space: HandleSpace;
  /** The frame at the start: its axes stay while the drag lasts, also if the camera moves. */
  readonly frame: ManipulatorFrame;
  /** Where the drag grabbed. */
  readonly grab: ScreenPoint;
  /** The pointer the drag computes with, finer than the real one while Shift is held. */
  readonly pointer: FinePointer;
  /**
   * Whether the way of the pointer up the screen is the amount, a pixel of it the size of a pixel on the model: for an
   * element dragged along a normal that is seen end on, which has no direction on the screen.
   */
  readonly upward: boolean;
  /** Where the pointer of the drag was at the last step. */
  last: ScreenPoint;
  /** The turn so far, in radians. */
  turn: number;
}

/** An element grabbed whose drag waits for the kernel: for the normal there, or for the cage a tool makes. */
interface Waiting {
  readonly grab: ScreenPoint;
  /** The pointer events since the grab, to be followed once the drag begins. */
  readonly moves: PointerInput[];
  released: boolean;
}

/** The handle as the controller of the mode uses it. */
export interface Manipulator {
  /** Takes a press on a handle: begins its drag; whether a handle was under the pointer. */
  pointerDown(input: PointerInput): boolean;
  /**
   * Whether a press on an element of the cage can drag it: with no tool chosen or Transform, and with one that adds a
   * component to the cage, whose shape is made by the drag.
   */
  dragsElements(): boolean;
  /**
   * Begins the drag of an element of the cage that was pressed at `grab`, along the normal of the surface at the
   * selection, with the pointer at `input` by now. An element that is not selected becomes the selection.
   *
   * # Preconditions
   * `dragsElements` says yes, and no drag is under way.
   */
  dragElement(element: Revived<SubdElement>, grab: ScreenPoint, input: PointerInput): void;
  /** Follows the pointer: moves the amount of a drag, or finds the handle under it; whether it is on a handle. */
  pointerMove(input: PointerInput): boolean;
  /** Ends a drag by making what it reached a step of the history; whether there was one. */
  pointerUp(): boolean;
  /** The pointer left the view: a drag ends without an amount. */
  pointerLeave(): void;
  /** Ends a drag without applying it; whether there was one. */
  cancel(): boolean;
  /** Whether a handle lies under the point: a press with Alt there extrudes instead of moving the view. */
  takes(at: ScreenPoint): boolean;
  /** Draws the handles. */
  paint(overlay: OverlayContext): void;
  /** Whether a drag is under way. */
  dragging(): boolean;
  dispose(): void;
}

/** The axes of a frame of the kernel. */
function axesOf(frame: Revived<FrameView>): ManipulatorFrame['axes'] {
  return [frame.x, frame.y, frame.z];
}

/** Whether the handle stands on the selection of a cage: with no tool chosen, or with Transform. */
export function showsHandle(open: SubdState | null): open is SubdState {
  return open !== null && (open.tool === null || open.tool.id === TRANSFORM_TOOL.id);
}

/**
 * Creates the handle of the open cage on a viewer.
 *
 * # Preconditions
 * The mode is `subd`.
 */
export function createManipulator(app: App, ui: StoreApi<UiState>, viewer: Viewer): Manipulator {
  let drag: Drag | null = null;
  let waiting: Waiting | null = null;
  let hovered: Handle | null = null;

  const open = () => app.store.getState().subd;
  const project: Projection = (point) => viewer.project(point);
  const settings = () => ui.getState().handleSettings;

  // What the user changes on the page of the tool Transform is the setting of the handle as well.
  const unfollowTool = app.store.subscribe((state, previous) => {
    const values = state.subd?.tool?.id === TRANSFORM_TOOL.id ? state.subd.tool.values : null;
    const before = previous.subd?.tool?.id === TRANSFORM_TOOL.id ? previous.subd.tool.values : null;
    if (values !== null && before !== null && values !== before && !sameSettings(values, before)) {
      ui.setState({ handleSettings: settingsOfValues(values) });
    }
  });
  const unfollowSettings = ui.subscribe((state, previous) => {
    if (state.handleSettings !== previous.handleSettings) {
      viewer.requestPaint();
    }
  });
  const selectionFrame = followSelectionFrame(
    app,
    () => showsHandle(open()),
    () => viewer.requestPaint(),
  );

  /**
   * Where the handle stands: at the centre of the selected vertices of the cage, where the pointer picked them; in the
   * display of the surface alone, on the surface.
   */
  const standing = (): Vec | null => {
    const cage = open();
    if (!showsHandle(cage)) {
      return null;
    }
    const centre = centreOf(cage.held.cage, cage.selection);
    return cage.display === 'smooth' ? (selectionFrame.current(cage.selection)?.origin ?? centre) : centre;
  };

  const moves = createHandleMoves(app, ui, standing);

  /**
   * The frame the handle shows: where the selection stands, in the axes of the space; those of a drag while it lasts. None
   * while the view shows an earlier shape, on which the handle would stand beside the selection.
   */
  const frameNow = (): ManipulatorFrame | null => {
    if (open()?.lookingBack === true) {
      return null;
    }
    const origin = standing();
    if (drag !== null) {
      return { origin: origin ?? drag.frame.origin, axes: drag.frame.axes };
    }
    const cage = open();
    if (origin === null || cage === null) {
      return null;
    }
    const { space } = settings();
    switch (space) {
      case 'world':
        return { origin, axes: WORLD_FRAME_AXES };
      case 'view':
        return { origin, axes: viewAxes(viewer.camera().orientation) };
      case 'selection':
      case 'normal': {
        // Only the kernel knows the axes: there is no handle to show before it has answered.
        const frame = selectionFrame.current(cage.selection);
        return frame === null ? null : { origin, axes: axesOf(frame) };
      }
    }
  };

  /** Whether the selection has one vertex: turned or scaled, it stays where it is. */
  const isOneVertex = (): boolean => {
    const cage = open();
    return cage !== null && verticesOfSelection(cage.held.cage, cage.selection).size === 1;
  };

  /**
   * The handles that move something, for a frame: all of them, but for one vertex that nothing follows the arrows and the
   * squares. The box that scales along every axis stands beside the centre, where the selection itself is dragged.
   */
  const handlesFor = (seen: Projection, frame: ManipulatorFrame, pixel: number): readonly ShownHandle[] => {
    const shown = centreBoxAside(shownHandles(seen, frame, pixel));
    return isOneVertex() && !isSoft(settings().softness)
      ? shown.filter(({ handle }) => handle.kind === 'move' || handle.kind === 'plane')
      : shown;
  };

  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });

  /**
   * The handle under a position, with the frame it stands in; none at the centre, where the arrows meet and a press is
   * on the selected element.
   */
  const handleUnder = (at: ScreenPoint): { readonly handle: Handle; readonly frame: ManipulatorFrame } | null => {
    const frame = frameNow();
    if (frame === null) {
      return null;
    }
    const origin = project(frame.origin);
    if (origin === null || screenLength({ x: at.x - origin.x, y: at.y - origin.y }) <= CAGE_VERTEX_PICK_RADIUS) {
      return null;
    }
    const handle = handleAt(handlesFor(project, frame, pixel), at);
    return handle === null ? null : { handle, frame };
  };

  /**
   * The amount a drag has with its pointer at `at`; none where the screen gives none. The motion is given in the axes of
   * the space of the drag: of the frame shown, or, in the space Normal, in coordinates of the frame (the axes of the world
   * as the coordinates), which the kernel reads in the frame of each vertex.
   */
  const amountOf = (current: Drag, at: ScreenPoint): HandleAmount | null => {
    const { handle, frame, grab } = current;
    const axes = current.space === 'normal' ? WORLD_FRAME_AXES : frame.axes;
    const centre = project(frame.origin);
    if (centre === null) {
      return null;
    }
    switch (handle.kind) {
      case 'move': {
        const travel = current.upward
          ? (grab.y - at.y) * pixel
          : (shiftOf(project, frame, handle, WORLD_FRAME_AXES, grab, at)?.[handle.axis] ?? null);
        return travel === null ? null : movedBy(axes[handle.axis], travel, true);
      }
      case 'plane': {
        const shift = shiftOf(project, frame, handle, axes, grab, at);
        return shift === null ? null : movedTo(shift);
      }
      case 'turn': {
        // The sense of the turn on the screen follows the axis as it is drawn.
        const facing = towardViewer(frame.axes[handle.axis], viewer.viewDirection());
        current.turn += turnAbout(centre, current.last, at, facing);
        return turnedBy(axes[handle.axis], current.turn);
      }
      case 'scale': {
        const along = screenPerMillimetre(project, frame, handle.axis);
        const factor = along === null ? null : scaleAlong(along, centre, grab, at);
        return factor === null ? null : scaledBy(axes, handle.axis, factor);
      }
      case 'scaleAll': {
        const factor = scaleAbout(centre, grab, at);
        return factor === null ? null : scaledBy(axes, null, factor);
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

  /** Begins a drag on the selection. */
  const begin = (started: Pick<Drag, 'handle' | 'space' | 'frame' | 'grab' | 'upward'>, extrude: boolean) => {
    waiting = null;
    drag = { ...started, pointer: followFine(started.grab), last: started.grab, turn: 0 };
    moves.begin({ space: started.space, extrude, pivot: started.frame.origin });
    viewer.requestPaint();
  };

  /** Follows the pointer with the drag under way. */
  const follow = (current: Drag, input: PointerInput) => {
    const at = current.pointer.move(input.screen, input.fine);
    const amount = amountOf(current, at);
    current.last = at;
    if (amount !== null) {
      moves.reach(amount);
    }
  };

  /** Ends the drag, or what waits to be one; whether there was one. */
  const end = (): boolean => {
    const was = drag !== null || waiting !== null;
    if (drag !== null) {
      drag = null;
      viewer.requestPaint();
    }
    waiting = null;
    return was;
  };

  /** Makes an element the selection unless it is selected, on the cage a tool that adds a component makes first. */
  const select = async (element: Revived<SubdElement>): Promise<boolean> => {
    if (!showsHandle(open())) {
      await applyTool(app);
    }
    const key = elementKey(element);
    if (open()?.selection.has(key) !== true) {
      app.actions.setSubdSelection([element]);
    }
    return showsHandle(open()) && open()?.selection.has(key) === true;
  };

  /** Begins the drag of the selection along the normal of the surface there, in the frame the kernel reported for it. */
  const beginAlongNormal = (frame: Revived<FrameView>, grab: ScreenPoint) => {
    const stands: ManipulatorFrame = { origin: standing() ?? frame.origin, axes: axesOf(frame) };
    const step = screenPerMillimetre(project, stands, 2);
    const upward = step === null || screenLength(step) * handleLength(pixel) < MIN_AXIS_PX;
    begin({ handle: NORMAL_ARROW, space: 'selection', frame: stands, grab, upward }, false);
  };

  return {
    pointerDown(input) {
      const under = handleUnder(input.screen);
      if (under === null) {
        return false;
      }
      const { handle, frame } = under;
      const started = { handle, space: settings().space, frame, grab: input.screen, upward: false };
      begin(started, input.behind && canExtrude());
      return true;
    },

    dragsElements() {
      const tool = open()?.tool ?? null;
      return showsHandle(open()) || (tool !== null && toolById(tool.id).creates);
    },

    dragElement(element, grab, input) {
      const cage = open();
      const known =
        showsHandle(cage) && cage.selection.has(elementKey(element)) ? selectionFrame.current(cage.selection) : null;
      if (known !== null) {
        beginAlongNormal(known, grab);
        if (drag !== null) {
          follow(drag, input);
        }
        return;
      }
      const mine: Waiting = { grab, moves: [input], released: false };
      waiting = mine;
      void select(element)
        .then((selected) => (selected && mine === waiting ? selectionFrame.known() : null))
        .then((frame) => {
          if (mine !== waiting) {
            return;
          }
          waiting = null;
          if (frame === null) {
            return;
          }
          beginAlongNormal(frame, grab);
          for (const move of mine.moves) {
            if (drag !== null) {
              follow(drag, move);
            }
          }
          if (mine.released) {
            end();
            moves.release();
          }
        });
    },

    pointerMove(input) {
      if (waiting !== null) {
        waiting.moves.push(input);
        return true;
      }
      if (drag !== null) {
        follow(drag, input);
        return true;
      }
      const over = handleUnder(input.screen)?.handle ?? null;
      if (!sameHandle(over, hovered)) {
        hovered = over;
        viewer.requestPaint();
      }
      return over !== null;
    },

    pointerUp() {
      if (waiting !== null) {
        waiting.released = true;
        return true;
      }
      const was = end();
      if (was) {
        moves.release();
      }
      return was;
    },

    pointerLeave() {
      hovered = null;
      if (end()) {
        moves.cancel();
      }
    },

    cancel() {
      const was = end();
      if (was) {
        moves.cancel();
      }
      return was;
    },

    takes: (at) => handleUnder(at) !== null,

    paint(overlay) {
      const frame = frameNow();
      if (frame !== null) {
        const shown = handlesFor((point) => overlay.project(point), frame, overlay.pixel);
        paintHandles(overlay, shown, drag?.handle ?? null, hovered);
      }
    },

    dragging: () => drag !== null || waiting !== null,

    dispose() {
      stopPixel();
      unfollowTool();
      unfollowSettings();
      selectionFrame.dispose();
      end();
      moves.dispose();
    },
  };
}
