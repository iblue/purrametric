// The control points of an Edit Curve in the 3D view while its page is open. With the preview the kernel reports the
// control points of the base and of the edited curve, the frame of the base at each, the control point each move acts
// on, and the distance of the edited curve from its input at places along it. The control polygon of the base shows
// faint and dashed, that of the edited curve in the colour of a mark with a knob at every control point, and the
// edited curve tinted by its deviation as the strain tint runs. The control point last pressed carries the arrows and
// the squares of the manipulator, in the axes of the move acting on it: dragging one changes the components of the
// move's offset along its axes by the travel of the pointer, as the manipulator measures it on the screen; dragging a
// knob moves its control point in the plane of the two axes the view sees broadest. A drag changes the last active
// move acting on the point, or a new move in the axes of the world that the press appends. Every component a drag
// changes lands on the steps of a length; the kernel builds the curve. The control point under the pointer, by its
// knob or its manipulator here or by the rows of a move on the page, is the hovered one of the UI: its knob and the
// rows of the moves acting on it light up together.
import type { AppState } from '@purrametric/store';
import {
  nearestOnScreen,
  type OverlayContext,
  type ScreenPoint,
  screenLength,
  strainCssColor,
  strainPosition,
  strokeScreenPath,
  type Vec3,
} from '@purrametric/viewer/api';

import {
  type EditReport,
  editReportOf,
  type Move,
  newMoveOf,
  withComponent,
  withMove,
} from '../features/edit-curve-feature';
import type { SpecOf } from '../features/feature-module';
import { changeDraft } from '../features/pages';
import { snapped } from '../features/stepping';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import {
  AXIS_INDICES,
  type AxisIndex,
  type Handle,
  handleAt as manipulatorHandleAt,
  type ManipulatorFrame,
  otherAxes,
  type Projection,
  sameHandle as sameManipulatorHandle,
  screenPerMillimetre,
  shiftOf,
  type ShownHandle,
  shownHandles,
  WORLD_FRAME_AXES,
} from './manipulator';
import { paintHandles } from './manipulator-paint';
import { KNOB_HIT_PX, MARK_COLOR, MARK_HOVER_COLOR, MARK_LINE_WIDTH, paintKnob } from './parameter-marks';
import { DASH, SKETCH_COLORS } from './sketch/painter';

type EditCurveSpec = SpecOf<'editCurve'>;

/** The width of the edited curve tinted by its deviation, in CSS pixels: wider than the curve, which it covers. */
export const DEVIATION_WIDTH = 3;

/** The colour of the control polygon of the base: that of the Edges of a flat, a quiet grey beside the marks. */
export const BASE_COLOR = SKETCH_COLORS.flatEdge;

/** The control points of the open page with the parameters they belong to. */
export interface PageControlPoints {
  readonly spec: EditCurveSpec;
  readonly report: EditReport;
}

/**
 * The control points of the open Edit Curve page as the kernel reported them with the preview shown (or the one still
 * in view while the next is pending), with the parameters of the draft.
 *
 * # Preconditions
 * None; without an Edit Curve's page, a preview or where the curve fails, none.
 */
export function pageControlPoints(state: Pick<AppState, 'mode'>): PageControlPoints | null {
  const { mode } = state;
  if (mode.kind !== 'editFeature' || mode.draft.spec.type !== 'editCurve') {
    return null;
  }
  const report = editReportOf(state);
  return report === null ? null : { spec: mode.draft.spec, report };
}

/**
 * The index of the move a drag of control point `point` changes: the last active move the kernel reports acting on it;
 * none if no active move acts on it.
 *
 * # Preconditions
 * `report` is the report of `spec`'s curve.
 */
export function moveOf(spec: EditCurveSpec, report: EditReport, point: number): number | null {
  for (let k = spec.moves.length - 1; k >= 0; k -= 1) {
    if (spec.moves[k]?.active === true && report.moves[k]?.point === point) {
      return k;
    }
  }
  return null;
}

/**
 * The axes of the offset of `move` at control point `point`: those of the world, or the tangent, the normal and the
 * binormal of the base there as the kernel reports them; those of the world without a move, which a new move takes.
 *
 * # Preconditions
 * `point` is an index of a control point of `report`.
 */
export function axesOf(report: EditReport, move: Move | null, point: number): ManipulatorFrame['axes'] {
  return move === null || move.frame === 'World' ? WORLD_FRAME_AXES : (report.frames[point] ?? WORLD_FRAME_AXES);
}

/**
 * The frame of the manipulator at control point `point`: the point as edited, with the axes of the move a drag of it
 * changes (see `moveOf`, `axesOf`); none for a point the report does not have.
 *
 * # Preconditions
 * None.
 */
export function frameAt(found: PageControlPoints, point: number): ManipulatorFrame | null {
  const { spec, report } = found;
  const origin = report.points[point];
  if (origin === undefined) {
    return null;
  }
  const k = moveOf(spec, report, point);
  return { origin, axes: axesOf(report, k === null ? null : (spec.moves[k] ?? null), point) };
}

/** The handles of the manipulator a control point takes: the arrows and the squares, which shift it. */
function shifting(shown: readonly ShownHandle[]): readonly ShownHandle[] {
  return shown.filter(({ handle }) => handle.kind === 'move' || handle.kind === 'plane');
}

/**
 * The plane a drag of a knob moves its control point in: that of the two axes of `frame` other than the one whose
 * millimetre shows shortest on the screen (the first of equal ones), which runs most nearly along the view.
 *
 * # Preconditions
 * None.
 */
export function knobPlane(project: Projection, frame: ManipulatorFrame): Handle {
  const shown = (axis: AxisIndex) => {
    const step = screenPerMillimetre(project, frame, axis);
    return step === null ? 0 : screenLength(step);
  };
  const dropped = AXIS_INDICES.reduce<AxisIndex>(
    (shortest, axis) => (shown(axis) < shown(shortest) ? axis : shortest),
    0,
  );
  return { kind: 'plane', axes: otherAxes(dropped) };
}

/** What a drag holds: which move, what it changes, and the state at the grab. */
export interface ControlDrag {
  /** The index of the move. */
  readonly move: number;
  /** The control point. */
  readonly point: number;
  /** The handle dragged: an arrow or a square of the manipulator, or the plane of a knob (see `knobPlane`). */
  readonly handle: Handle;
  /** The frame of the manipulator at the grab, which stays while the drag lasts. */
  readonly frame: ManipulatorFrame;
  /** Where the pointer grabbed. */
  readonly grab: ScreenPoint;
  /** The offset at the grab. */
  readonly offset: readonly [number, number, number];
}

/** The components of an offset a handle changes: the axis of an arrow, the two of a square; none for the others. */
function changedComponents(handle: Handle): readonly AxisIndex[] {
  switch (handle.kind) {
    case 'move':
      return [handle.axis];
    case 'plane':
      return handle.axes;
    case 'turn':
    case 'scale':
    case 'scaleAll':
      return [];
  }
}

/**
 * The offset a drag reaches with the pointer at `screen`: each component the handle moves along changed by the travel
 * of the pointer along that axis of the frame from the grab (see `shiftOf`), on the steps of a length (see `snapped`);
 * the other components as they were. None where the manipulator gives no travel (an end of an axis behind the camera,
 * a plane seen edge on).
 *
 * # Preconditions
 * An arrow of `drag` is one the manipulator shows for its frame: its axis is not seen end on.
 */
export function draggedOffset(
  project: Projection,
  drag: ControlDrag,
  screen: ScreenPoint,
): readonly [number, number, number] | null {
  // Read in the axes of the world, the shift of the frame's axes gives the travel along each of them.
  const travel = shiftOf(project, drag.frame, drag.handle, WORLD_FRAME_AXES, drag.grab, screen);
  if (travel === null) {
    return null;
  }
  const offset: [number, number, number] = [drag.offset[0], drag.offset[1], drag.offset[2]];
  for (const c of changedComponents(drag.handle)) {
    offset[c] = snapped('length', drag.offset[c] + travel[c], 'any');
  }
  return offset;
}

/** A handle under the pointer: a knob of a control point, or a handle of the manipulator at one. */
export type ControlHandle =
  | { readonly kind: 'knob'; readonly point: number }
  | { readonly kind: 'manipulator'; readonly point: number; readonly handle: Handle };

/**
 * The handle under the pointer at `screen`: the knob of a control point within `KNOB_HIT_PX` (the nearest of several),
 * else a handle of the manipulator at control point `selected`, `pixel` the size of a CSS pixel on the model; none if
 * none. A knob comes first because the arrows of the manipulator start at the knob of their point.
 *
 * # Preconditions
 * None.
 */
export function handleAt(
  project: Projection,
  pixel: number,
  found: PageControlPoints,
  selected: number | null,
  screen: ScreenPoint,
): ControlHandle | null {
  const points = found.report.points.map((at, point) => ({ at, point }));
  const knob = nearestOnScreen(points, screen, KNOB_HIT_PX, (candidate) => project(candidate.at))?.item;
  if (knob !== undefined) {
    return { kind: 'knob', point: knob.point };
  }
  const frame = selected === null ? null : frameAt(found, selected);
  const handle = frame === null ? null : manipulatorHandleAt(shifting(shownHandles(project, frame, pixel)), screen);
  return selected === null || handle === null ? null : { kind: 'manipulator', point: selected, handle };
}

/** Whether two handles are the same; no handle is the same as none. */
function sameHandle(a: ControlHandle | null, b: ControlHandle | null): boolean {
  if (a === null || b === null) {
    return a === b;
  }
  switch (a.kind) {
    case 'knob':
      return b.kind === 'knob' && a.point === b.point;
    case 'manipulator':
      return b.kind === 'manipulator' && a.point === b.point && sameManipulatorHandle(a.handle, b.handle);
  }
}

/**
 * Draws what the report shows: the control polygon of the base faint and dashed, the edited curve tinted by its
 * deviation, the control polygon of the edited curve with a knob at every control point, and the arrows and squares
 * of the manipulator at control point `selected`; the knob of control point `hot` (the hovered one, see
 * `UiState.hoverControlPoint`) and the handle of the manipulator `hovered` in the colour of the hover, the handle
 * `dragged` as the manipulator shows a drag.
 *
 * # Preconditions
 * None.
 */
export function paintControlPoints(
  overlay: OverlayContext,
  found: PageControlPoints,
  selected: number | null,
  hot: number | null,
  hovered: Handle | null,
  dragged: Handle | null,
): void {
  const { context } = overlay;
  const { report } = found;
  const project = (point: Vec3) => overlay.project(point);
  context.save();
  context.lineCap = 'round';
  context.lineJoin = 'round';
  context.lineWidth = MARK_LINE_WIDTH;
  context.strokeStyle = BASE_COLOR;
  context.setLineDash(DASH);
  strokeScreenPath(context, report.base.map(project));
  context.setLineDash([]);
  context.lineWidth = DEVIATION_WIDTH;
  const largest = report.deviations.reduce((most, place) => Math.max(most, place.deviation), 0);
  report.deviations.forEach((place, i) => {
    const next = report.deviations[i + 1];
    if (next !== undefined) {
      context.strokeStyle = strainCssColor(strainPosition(Math.max(place.deviation, next.deviation), largest));
      strokeScreenPath(context, [project(place.at), project(next.at)]);
    }
  });
  context.lineWidth = MARK_LINE_WIDTH;
  context.strokeStyle = MARK_COLOR;
  strokeScreenPath(context, report.points.map(project));
  report.points.forEach((at, point) => {
    const screen = project(at);
    if (screen !== null) {
      paintKnob(context, screen, point === hot ? MARK_HOVER_COLOR : MARK_COLOR);
    }
  });
  context.restore();
  const frame = selected === null ? null : frameAt(found, selected);
  if (frame !== null) {
    const shown = shifting(shownHandles(project, frame, overlay.pixel));
    paintHandles(overlay, shown, dragged, hovered);
  }
}

/**
 * The control points of the open Edit Curve page: drawn on the overlay (see `paintControlPoints`), the handle under the
 * pointer emphasized, its control point the hovered one of the UI (`UiState.hoverControlPoint`), and the knob of the
 * one hovered on the page emphasized too. A press on a knob selects its control point, which then carries the
 * manipulator, and starts a drag of the point in the plane of `knobPlane`; a press on an arrow or a square of the
 * manipulator a drag along its axes. Both change the last active move acting on the point (see `moveOf`), or a new
 * move of the point in the axes of the world, which the press appends to the draft. Every step changes the draft (see
 * `draggedOffset`) until the button is released or the pointer leaves the view; the drag tells the store while it
 * lasts (`setDragging`), which previews coarse meanwhile. The overlay is drawn again whenever the draft changes; the
 * selection ends with the page.
 *
 * # Preconditions
 * None; without an Edit Curve's page the control points are none and take no input.
 */
export function controlPointsController({ app, ui, viewer }: HandlesDependencies): HandlesController {
  let hovered: ControlHandle | null = null;
  let drag: ControlDrag | null = null;
  let selected: number | null = null;
  /** The size of a CSS pixel on the model, as the last frame the viewer drew told it. */
  let pixel = 1;
  const stopPixel = viewer.onPixelSize((size) => {
    pixel = size;
  });
  const project: Projection = (point) => viewer.project(point);
  const current = () => pageControlPoints(app.store.getState());
  const setHovered = (handle: ControlHandle | null) => {
    if (!sameHandle(handle, hovered)) {
      if (handle?.point !== hovered?.point) {
        ui.setState({ hoverControlPoint: handle?.point ?? null });
      }
      hovered = handle;
      viewer.requestPaint();
    }
  };
  /** Ends the drag in progress, if one is: the store previews the draft at rest again. */
  const endDrag = () => {
    if (drag !== null) {
      drag = null;
      app.actions.setDragging(false);
      viewer.requestPaint();
    }
  };
  /** Starts a drag of `handle`: of the move acting on its control point, appended to the draft if there is none. */
  const startDrag = (found: PageControlPoints, handle: ControlHandle, grab: ScreenPoint): ControlDrag | null => {
    const { spec, report } = found;
    const frame = frameAt(found, handle.point);
    if (frame === null) {
      return null;
    }
    let k = moveOf(spec, report, handle.point);
    let move = k === null ? undefined : spec.moves[k];
    if (k === null || move === undefined) {
      move = newMoveOf(report, handle.point);
      k = spec.moves.length;
      changeDraft(app, { ...spec, moves: [...spec.moves, move] });
    }
    const dragged = handle.kind === 'knob' ? knobPlane(project, frame) : handle.handle;
    return { move: k, point: handle.point, handle: dragged, frame, grab, offset: move.offset };
  };
  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode) {
      const { mode } = state;
      if (mode.kind !== 'editFeature' || mode.draft.spec.type !== 'editCurve') {
        selected = null;
        setHovered(null);
      }
      viewer.requestPaint();
    }
  });
  const unsubscribeUi = ui.subscribe((state, previous) => {
    if (state.hoverControlPoint !== previous.hoverControlPoint) {
      viewer.requestPaint();
    }
  });
  return {
    pointerDown(input) {
      const found = current();
      const handle =
        input.button !== PRIMARY_BUTTON || found === null
          ? null
          : handleAt(project, pixel, found, selected, input.screen);
      if (found === null || handle === null) {
        return false;
      }
      drag = startDrag(found, handle, input.screen);
      if (drag === null) {
        return false;
      }
      selected = handle.point;
      app.actions.setDragging(true);
      setHovered(handle);
      viewer.requestPaint();
      return true;
    },
    pointerMove(input) {
      if (drag === null) {
        const found = current();
        const handle = found === null ? null : handleAt(project, pixel, found, selected, input.screen);
        setHovered(handle);
        return handle !== null;
      }
      const { mode } = app.store.getState();
      const spec = mode.kind === 'editFeature' && mode.draft.spec.type === 'editCurve' ? mode.draft.spec : null;
      const move = spec?.moves[drag.move];
      const offset = draggedOffset(project, drag, input.screen);
      if (spec === null || move === undefined || offset === null) {
        return true;
      }
      const moved = changedComponents(drag.handle).reduce((next, c) => withComponent(next, c, offset[c]), move);
      if (moved.offset.some((value, c) => value !== move.offset[c])) {
        changeDraft(app, withMove(spec, drag.move, moved));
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
      const found = current();
      if (found !== null) {
        const handle = hovered?.kind === 'manipulator' ? hovered.handle : null;
        paintControlPoints(overlay, found, selected, ui.getState().hoverControlPoint, handle, drag?.handle ?? null);
      }
    },
    dragging: () => drag !== null,
    hoveredObject: () => null,
    dispose() {
      endDrag();
      setHovered(null);
      stopPixel();
      unsubscribe();
      unsubscribeUi();
    },
  };
}
