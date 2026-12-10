// The control points of an Edit Curve in the 3D view while its page is open. With the preview the kernel reports the
// control points of the base and of the edited curve, the frame of the base at each, the control point each move acts
// on, and the distance of the edited curve from its input at places along it. The control polygon of the base shows
// faint and dashed, that of the edited curve in the colour of a mark with a knob at every control point, the edited
// curve tinted by its deviation as the strain tint runs, and at every control point an active move acts on the three
// axes of that move's frame as arrows. Dragging the tip of an arrow changes that component of the move's offset by
// the length the pointer moves along the axis; dragging a knob moves its control point in the plane of the two axes the
// view sees broadest, through the last active move acting on it, or a new move in the frame of the world. The UI
// computes only on the screen and in the plane of a frame, as the marks of lengths do; every value is rounded to the
// steps of a length.
import type { FrameView, Revived } from '@purrametric/protocol';
import type { AppState } from '@purrametric/store';
import {
  nearestOnScreen,
  type OverlayContext,
  type ScreenPoint,
  screenDelta,
  screenLength,
  strainCssColor,
  strainPosition,
  strokeScreenPath,
  type Vec3,
  vec3,
  type Viewer,
} from '@purrametric/viewer/api';

import {
  type Component,
  COMPONENTS,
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
  KNOB_HIT_PX,
  MARK_COLOR,
  MARK_HOVER_COLOR,
  MARK_LINE_WIDTH,
  MIN_FORESHORTENING,
  paintKnob,
} from './parameter-marks';
import { DASH, SKETCH_COLORS } from './sketch/painter';
import { AXIS_COLORS } from './subd/manipulator-controller';

type EditCurveSpec = SpecOf<'editCurve'>;

/** The length of an arrow of an axis on the screen, in CSS pixels: long enough to grab its tip apart from the knob. */
export const AXIS_ARROW_PX = 36;

/** The width of the edited curve tinted by its deviation, in CSS pixels: wider than the curve, which it covers. */
export const DEVIATION_WIDTH = 3;

/** The colour of the control polygon of the base: that of the Edges of a flat, a quiet grey beside the marks. */
export const BASE_COLOR = SKETCH_COLORS.flatEdge;

/** The three axes of the frame of a move, in the order of the components of its offset. */
export type Axes = readonly [Vec3, Vec3, Vec3];

/** A screen position or a screen displacement per axis of a frame, none where it cannot be seen. */
export type PerAxis = readonly [ScreenPoint | null, ScreenPoint | null, ScreenPoint | null];

/** The axes of the world, the frame of a move in the frame of the world. */
const WORLD_AXES: Axes = [vec3.X_AXIS, vec3.Y_AXIS, vec3.Z_AXIS];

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
 * binormal of the base there as the kernel reports them.
 *
 * # Preconditions
 * `point` is an index of a control point of `report`.
 */
export function axesOf(report: EditReport, move: Move, point: number): Axes {
  return move.frame === 'World' ? WORLD_AXES : (report.frames[point] ?? WORLD_AXES);
}

/** What the handles need of the 3D view: where a point is seen, and where the pointer meets the plane of a frame. */
export type HandleView = Pick<Viewer, 'project' | 'pointInFrame'>;

/**
 * The screen displacement of a unit of each axis at `at`: where the axis runs on the screen and how long a millimetre
 * of it shows; none for an axis whose end lies behind the camera.
 *
 * # Preconditions
 * None.
 */
export function axisSteps(view: Pick<HandleView, 'project'>, at: Vec3, axes: Axes): PerAxis {
  const origin = view.project(at);
  const step = (axis: Vec3) => {
    const end = view.project(vec3.add(at, axis));
    return origin === null || end === null ? null : screenDelta(end, origin);
  };
  return [step(axes[0]), step(axes[1]), step(axes[2])];
}

/**
 * Whether an axis whose unit shows as `step` among the units `steps` of the three axes of a frame runs so nearly along
 * the view that a drag along it gives no value: it shows shorter than `MIN_FORESHORTENING` of the longest of them,
 * which shows about as long as an axis seen side on.
 *
 * # Preconditions
 * None.
 */
export function seenEndOn(step: ScreenPoint | null, steps: PerAxis): boolean {
  const longest = Math.max(...steps.map((s) => (s === null ? 0 : screenLength(s))));
  return step === null || longest === 0 || screenLength(step) < MIN_FORESHORTENING * longest;
}

/**
 * The tips of the arrows of the axes at `at` on the screen: `AXIS_ARROW_PX` from the point along each axis as it
 * shows; none for an axis seen nearly end on (see `seenEndOn`), whose arrow has no direction to drag along.
 *
 * # Preconditions
 * None.
 */
export function arrowTips(view: Pick<HandleView, 'project'>, at: Vec3, axes: Axes): PerAxis {
  const origin = view.project(at);
  const steps = axisSteps(view, at, axes);
  const tip = (step: ScreenPoint | null) => {
    if (origin === null || step === null || seenEndOn(step, steps)) {
      return null;
    }
    const length = screenLength(step);
    return { x: origin.x + (step.x / length) * AXIS_ARROW_PX, y: origin.y + (step.y / length) * AXIS_ARROW_PX };
  };
  return [tip(steps[0]), tip(steps[1]), tip(steps[2])];
}

/**
 * The two axes a drag of a control point moves it along, given the screen displacements `steps` of their units: all
 * but the one that shows shortest on the screen (the first of equal ones), which runs most nearly along the view; in
 * their order.
 *
 * # Preconditions
 * None.
 */
export function planeAxes(steps: PerAxis): readonly [Component, Component] {
  const shown = (c: Component) => {
    const step = steps[c];
    return step === null ? 0 : screenLength(step);
  };
  const dropped = COMPONENTS.reduce<Component>((shortest, { c }) => (shown(c) < shown(shortest) ? c : shortest), 0);
  const [first = 0, second = 1] = COMPONENTS.map(({ c }) => c).filter((c) => c !== dropped);
  return [first, second];
}

/** What a drag holds: which move, what it changes, and the state at the grab. */
export interface ControlDrag {
  /** The index of the move. */
  readonly move: number;
  /** The control point. */
  readonly point: number;
  /** The components of the offset the drag changes: one for an arrow, two for a knob. */
  readonly components: readonly Component[];
  /** The axes of the move's frame at the control point. */
  readonly axes: Axes;
  /** Where the control point lay at the grab. */
  readonly at: Vec3;
  /** Where the pointer grabbed. */
  readonly grab: ScreenPoint;
  /** The offset at the grab. */
  readonly offset: readonly [number, number, number];
}

/**
 * The offset a drag reaches with the pointer at `screen`, each component on the steps of a length (see `snapped`):
 *
 * - along one axis by the length the pointer moved along it as it shows on the screen, from the grab;
 * - in the plane of two axes through the control point at the grab by where the pointer meets it, against where it
 *   met it at the grab.
 *
 * None if the axis is seen nearly end on (see `seenEndOn`) or the pointer meets no point of the plane.
 *
 * # Preconditions
 * `drag.components` holds one or two indices of axes, all different.
 */
export function draggedOffset(
  view: HandleView,
  drag: ControlDrag,
  screen: ScreenPoint,
): readonly [number, number, number] | null {
  const offset: [number, number, number] = [drag.offset[0], drag.offset[1], drag.offset[2]];
  const [c0 = 0, c1] = drag.components;
  if (c1 === undefined) {
    const steps = axisSteps(view, drag.at, drag.axes);
    const step = steps[c0];
    if (step === null || seenEndOn(step, steps)) {
      return null;
    }
    const moved = screenDelta(screen, drag.grab);
    offset[c0] = snapped('length', offset[c0] + (moved.x * step.x + moved.y * step.y) / screenLength(step) ** 2, 'any');
    return offset;
  }
  const [x, y] = [drag.axes[c0], drag.axes[c1]];
  const frame: Revived<FrameView> = { origin: drag.at, x, y, z: vec3.cross(x, y) };
  const grabbed = view.pointInFrame(drag.grab, frame);
  const now = view.pointInFrame(screen, frame);
  if (grabbed === null || now === null) {
    return null;
  }
  offset[c0] = snapped('length', offset[c0] + now[0] - grabbed[0], 'any');
  offset[c1] = snapped('length', offset[c1] + now[1] - grabbed[1], 'any');
  return offset;
}

/** A handle under the pointer: a knob of a control point, or the tip of an arrow of an axis of one. */
export type ControlHandle =
  | { readonly kind: 'knob'; readonly point: number }
  | { readonly kind: 'arrow'; readonly point: number; readonly move: number; readonly axis: Component };

/** The arrows of the control points the active moves act on: one per axis, with the move and its axes. */
function arrowsOf(found: PageControlPoints) {
  const { spec, report } = found;
  return report.points.flatMap((at, point) => {
    const k = moveOf(spec, report, point);
    const move = k === null ? undefined : spec.moves[k];
    return k === null || move === undefined ? [] : [{ point, move: k, at, axes: axesOf(report, move, point) }];
  });
}

/**
 * The handle under the pointer at `screen`: the tip of an arrow (within `KNOB_HIT_PX`) before a knob, the nearest of
 * several; none if none.
 *
 * # Preconditions
 * None.
 */
export function handleAt(
  view: Pick<HandleView, 'project'>,
  found: PageControlPoints,
  screen: ScreenPoint,
): ControlHandle | null {
  const tips = arrowsOf(found).flatMap((arrow) => {
    const shown = arrowTips(view, arrow.at, arrow.axes);
    return COMPONENTS.map(({ c }) => ({ tip: shown[c], handle: { ...arrow, axis: c } }));
  });
  const arrow = nearestOnScreen(tips, screen, KNOB_HIT_PX, (candidate) => candidate.tip)?.item.handle;
  if (arrow !== undefined) {
    return { kind: 'arrow', point: arrow.point, move: arrow.move, axis: arrow.axis };
  }
  const points = found.report.points.map((at, point) => ({ at, point }));
  const knob = nearestOnScreen(points, screen, KNOB_HIT_PX, (candidate) => view.project(candidate.at))?.item;
  return knob === undefined ? null : { kind: 'knob', point: knob.point };
}

/** Whether two handles are the same. */
function sameHandle(a: ControlHandle | null, b: ControlHandle | null): boolean {
  if (a === null || b === null) {
    return a === b;
  }
  return a.kind === b.kind && a.point === b.point && (a.kind === 'knob' || (b.kind === 'arrow' && a.axis === b.axis));
}

/**
 * Draws what the report shows: the control polygon of the base faint and dashed, the edited curve tinted by its
 * deviation, the control polygon of the edited curve with a knob at every control point, and the arrows of the axes
 * at the control points the active moves act on; the handle `emphasized` in the colour of the hover.
 *
 * # Preconditions
 * None.
 */
export function paintControlPoints(
  overlay: OverlayContext,
  found: PageControlPoints,
  emphasized: ControlHandle | null,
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
  for (const arrow of arrowsOf(found)) {
    const from = project(arrow.at);
    const tips = arrowTips(overlay, arrow.at, arrow.axes);
    for (const { c } of COMPONENTS) {
      const tip = tips[c];
      if (from === null || tip === null) {
        continue;
      }
      const hot = emphasized?.kind === 'arrow' && emphasized.point === arrow.point && emphasized.axis === c;
      const color = hot ? MARK_HOVER_COLOR : AXIS_COLORS[c];
      context.strokeStyle = color;
      strokeScreenPath(context, [from, tip]);
      paintKnob(context, tip, color);
    }
  }
  report.points.forEach((at, point) => {
    const screen = project(at);
    if (screen !== null) {
      const hot = emphasized?.kind === 'knob' && emphasized.point === point;
      paintKnob(context, screen, hot ? MARK_HOVER_COLOR : MARK_COLOR);
    }
  });
  context.restore();
}

/**
 * The control points of the open Edit Curve page: drawn on the overlay (see `paintControlPoints`), the handle under the
 * pointer emphasized. A press on the tip of an arrow starts a drag of that component of its move's offset; a press on
 * a knob a drag of its control point in the plane of the two axes the view sees broadest (see `planeAxes`), through
 * the last active move acting on it (see `moveOf`), or a new move of the point in the frame of the world, which the
 * press appends to the draft. Every step changes the draft (see `draggedOffset`) until the button is released or the
 * pointer leaves the view; the drag tells the store while it lasts (`setDragging`), which previews coarse meanwhile.
 * The overlay is drawn again whenever the draft changes.
 *
 * # Preconditions
 * None; without an Edit Curve's page the control points are none and take no input.
 */
export function controlPointsController({ app, viewer }: HandlesDependencies): HandlesController {
  let hovered: ControlHandle | null = null;
  let drag: ControlDrag | null = null;
  const current = () => pageControlPoints(app.store.getState());
  const setHovered = (handle: ControlHandle | null) => {
    if (!sameHandle(handle, hovered)) {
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
    const at = report.points[handle.point];
    if (at === undefined) {
      return null;
    }
    let k = handle.kind === 'arrow' ? handle.move : moveOf(spec, report, handle.point);
    let move = k === null ? undefined : spec.moves[k];
    if (k === null || move === undefined) {
      move = newMoveOf(report, handle.point);
      k = spec.moves.length;
      changeDraft(app, { ...spec, moves: [...spec.moves, move] });
    }
    const axes = axesOf(report, move, handle.point);
    const components = handle.kind === 'arrow' ? [handle.axis] : planeAxes(axisSteps(viewer, at, axes));
    return { move: k, point: handle.point, components, axes, at, grab, offset: move.offset };
  };
  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode) {
      viewer.requestPaint();
    }
  });
  return {
    pointerDown(input) {
      const found = current();
      const handle = input.button !== PRIMARY_BUTTON || found === null ? null : handleAt(viewer, found, input.screen);
      if (found === null || handle === null) {
        return false;
      }
      drag = startDrag(found, handle, input.screen);
      if (drag === null) {
        return false;
      }
      app.actions.setDragging(true);
      setHovered(handle);
      return true;
    },
    pointerMove(input) {
      if (drag === null) {
        const found = current();
        const handle = found === null ? null : handleAt(viewer, found, input.screen);
        setHovered(handle);
        return handle !== null;
      }
      const { mode } = app.store.getState();
      const spec = mode.kind === 'editFeature' && mode.draft.spec.type === 'editCurve' ? mode.draft.spec : null;
      const move = spec?.moves[drag.move];
      const offset = draggedOffset(viewer, drag, input.screen);
      if (spec === null || move === undefined || offset === null) {
        return true;
      }
      const moved = drag.components.reduce((next, c) => withComponent(next, c, offset[c]), move);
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
        paintControlPoints(overlay, found, hovered);
      }
    },
    dragging: () => drag !== null,
    hoveredObject: () => null,
    dispose() {
      endDrag();
      unsubscribe();
    },
  };
}
