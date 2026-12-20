// The marks of a feature's lengths and angles in the 3D view while its page is open. With the preview the kernel tells
// where each number lies, as a line or a circle in a frame of its own; a mark draws the line from the value 0 (or the
// arc about the axis) out to a knob at the value the page shows, an arrowhead where the value grows, and the value in a
// label beyond the arrowhead. Dragging the knob changes the value in whole steps, the wheel over the knob steps it; a
// number that follows an expression of variables is marked with Σ and does not move. The UI computes only in the plane
// of a mark's frame and on the screen, as the sketcher does in the plane of a sketch.
import type { FeatureParameter, FrameView, ParameterGeometryView, Revived } from '@purrametric/protocol';
import { type AppState, expressionOf, sameParameter, shownAnswer, type Spec } from '@purrametric/store';
import {
  emphasisCssColor,
  fillArrowHead,
  nearestOnScreen,
  type OverlayContext,
  type ScreenPoint,
  screenDelta,
  screenLength,
  strokeScreenPath,
  type Vec3,
  type Viewer,
} from '@purrametric/viewer/api';
import { FULL_TURN, displayValue, type ExpressionUnit, type ValueRange } from '../features/expression';
import { changeDraft } from '../features/pages';
import { withFeature } from '../features/registry';
import { snapped, stepped, WheelSteps } from '../features/stepping';
import { type Locale, translate } from '../i18n/i18n';
import { PRIMARY_BUTTON } from './controller';
import type { HandlesController, HandlesDependencies } from './handles';
import { DIMENSION_BOX_HEIGHT, DIMENSION_COLORS, paintValueLabel, valueLabelWidth } from './sketch/dimension-painter';
import { sampleArc } from './sketch/planar';

/** A number of the open page with where it lies and the value the page shows. */
export interface ParameterMark {
  readonly parameter: Revived<FeatureParameter>;
  readonly geometry: Exclude<Revived<ParameterGeometryView>, { type: 'direction' }>;
  readonly unit: ExpressionUnit;
  /** Which values the number takes: a drag or the wheel keeps it within them. */
  readonly range: ValueRange;
  readonly value: number;
  /** Whether the number follows an expression of variables: its value is the expression's, a drag does not move it. */
  readonly driven: boolean;
}

/** What a mark needs of the 3D view: where a point is seen, and where the pointer meets the plane of a frame. */
export type MarkView = Pick<Viewer, 'project' | 'pointInFrame'>;

/** The colour of a mark: that of a dimension being placed, set apart from the model and its emphasis. */
export const MARK_COLOR = DIMENSION_COLORS.preview;

/** The colour of a mark under the pointer or being dragged: that of the emphasis of hovering. */
export const MARK_HOVER_COLOR = emphasisCssColor('hover');

/** The width of the line or the arc of a mark, in CSS pixels: as thin as a dimension's, not to hide the model. */
export const MARK_LINE_WIDTH = 1.5;

/** The radius of the knob of a mark, in CSS pixels: large enough to grab, small enough not to hide the model. */
export const KNOB_RADIUS_PX = 5;

/** The width of the light rim of a knob, in CSS pixels, so that the knob stands out on a face of its colour. */
export const KNOB_RIM_WIDTH = 1.5;

/** The colour of the rim of a knob. */
export const KNOB_RIM_COLOR = '#ffffff';

/** How far from the centre of a knob the pointer grabs it, in CSS pixels: the knob and a margin for a shaky hand. */
export const KNOB_HIT_PX = 9;

/** How far the tip of the arrowhead of a mark lies beyond its knob, in CSS pixels: the knob does not cover the head. */
export const ARROW_REACH_PX = 16;

/** The gap between the tip of the arrowhead of a mark and the box of its label, in CSS pixels. */
export const LABEL_GAP_PX = 4;

/**
 * Below this share of its length a line seen nearly end on (or the plane of a circle seen nearly edge on) shows on the
 * screen, a drag along it gives no value: a pixel of the pointer would change the value by far more than a step. The
 * sine of 10°.
 */
export const MIN_FORESHORTENING = 0.17;

/** The point of the frame's origin and of its axes, in the frame's coordinates. */
const ORIGIN: Vec3 = [0, 0, 0];
const X_AXIS: Vec3 = [1, 0, 0];
const Y_AXIS: Vec3 = [0, 1, 0];
const Z_AXIS: Vec3 = [0, 0, 1];

/**
 * The marks of the open page: the numbers the kernel located with the preview shown (or the one still in view while
 * the next is pending) that the draft has now, at the values of the draft.
 *
 * # Preconditions
 * None; without an open page or a preview, none.
 */
export function pageMarks(state: Pick<AppState, 'mode'>): readonly ParameterMark[] {
  const { mode } = state;
  if (mode.kind !== 'editFeature') {
    return [];
  }
  const answer = shownAnswer(mode.draft.preview);
  if (answer?.status !== 'shown') {
    return [];
  }
  return withFeature(mode.draft.spec, (module, spec) => {
    const measures = module.measures;
    if (measures === null) {
      return [];
    }
    return answer.parameters.flatMap(({ parameter, geometry }) => {
      if (geometry.type === 'direction') {
        return [];
      }
      const value = measures.value(spec, parameter);
      if (value === null) {
        return [];
      }
      const driven = expressionOf(mode.draft.expressions, parameter) !== null;
      return [{ parameter, geometry, unit: measures.unit(parameter), range: measures.range(parameter), value, driven }];
    });
  });
}

/**
 * The parameters with the number `parameter` set to `value`, through the module of their kind.
 *
 * # Preconditions
 * The parameters have the number (see `pageMarks`); `value` lies in the range of the number (see `FeatureMeasures.range`).
 */
export function withMarkValue(spec: Spec, parameter: Revived<FeatureParameter>, value: number): Spec {
  return withFeature(spec, (module, typed): Spec => module.measures?.withValue(typed, parameter, value) ?? typed);
}

/** Where the value `value` lies, in the coordinates of the mark's frame. */
export function markPoint(geometry: ParameterMark['geometry'], value: number): Vec3 {
  const along = geometry.rate * value;
  return geometry.type === 'linear'
    ? [along, 0, 0]
    : [geometry.radius * Math.cos(along), geometry.radius * Math.sin(along), 0];
}

/**
 * How long an axis of `frame` (one millimetre) shows on the screen relative to a millimetre seen side on, from 0 (seen
 * end on) to 1. The view is orthographic, so an orthonormal frame's three unit axes show with lengths whose squares add
 * up to twice the square of a millimetre seen side on.
 */
function axisForeshortening(view: MarkView, frame: Revived<FrameView>, axis: Vec3): number | null {
  const origin = view.project(ORIGIN, frame);
  const ends = [X_AXIS, Y_AXIS, Z_AXIS].map((end) => view.project(end, frame));
  const shown = view.project(axis, frame);
  if (origin === null || shown === null || ends.some((end) => end === null)) {
    return null;
  }
  const squares = ends.reduce((sum, end) => sum + (end === null ? 0 : screenLength(screenDelta(end, origin)) ** 2), 0);
  const sideOn = Math.sqrt(squares / 2);
  return sideOn === 0 ? null : screenLength(screenDelta(shown, origin)) / sideOn;
}

/** A drag of a mark: which number, where the pointer grabbed the knob and the value then. */
export interface MarkDrag {
  readonly parameter: Revived<FeatureParameter>;
  readonly grab: ScreenPoint;
  readonly grabValue: number;
}

/**
 * The value a drag of `mark` reaches with the pointer at `at`, on the steps of its unit (see `snapped`):
 *
 * - a length moves with the pointer along the line as it shows on the screen, from where the knob was grabbed;
 * - an angle follows the direction of the pointer from the centre in the plane of the circle, the turn nearest the
 *   value now, so that the angle passes a full turn of the circle smoothly instead of jumping back.
 *
 * None if the line is seen nearly end on or the plane of the circle nearly edge on (`MIN_FORESHORTENING`), or the
 * pointer meets no point of the plane.
 *
 * # Preconditions
 * `drag` grabbed `mark`.
 */
export function draggedValue(view: MarkView, mark: ParameterMark, drag: MarkDrag, at: ScreenPoint): number | null {
  const { geometry } = mark;
  const { frame, rate } = geometry;
  if (geometry.type === 'linear') {
    const shown = axisForeshortening(view, frame, X_AXIS);
    const origin = view.project(ORIGIN, frame);
    const unitEnd = view.project(markPoint(geometry, 1), frame);
    if (shown === null || shown < MIN_FORESHORTENING || origin === null || unitEnd === null) {
      return null;
    }
    // The screen displacement of the knob per unit of the value.
    const perUnit = screenDelta(unitEnd, origin);
    const moved = screenDelta(at, drag.grab);
    const raw = drag.grabValue + (moved.x * perUnit.x + moved.y * perUnit.y) / screenLength(perUnit) ** 2;
    return snapped(mark.unit, raw, mark.range);
  }
  const normal = axisForeshortening(view, frame, Z_AXIS);
  const pointer = view.pointInFrame(at, frame);
  if (normal === null || pointer === null || Math.sqrt(Math.max(0, 1 - normal ** 2)) < MIN_FORESHORTENING) {
    return null;
  }
  const direction = Math.atan2(pointer[1], pointer[0]);
  const turned = rate * mark.value;
  // The turn of the pointer's direction nearest the turn now: whole turns taken off the difference to it.
  const nearest = direction - 2 * Math.PI * Math.round((direction - turned) / (2 * Math.PI));
  return snapped(mark.unit, nearest / rate, mark.range);
}

/** The screen position of a mark's knob, or none if it lies behind the camera. */
export function knobAt(view: Pick<MarkView, 'project'>, mark: ParameterMark): ScreenPoint | null {
  return view.project(markPoint(mark.geometry, mark.value), mark.geometry.frame);
}

/**
 * The mark whose knob lies under the pointer at `at` (within `KNOB_HIT_PX`), the nearest if several (the first at equal distance); none if none.
 *
 * # Preconditions
 * None.
 */
export function markAt(
  view: Pick<MarkView, 'project'>,
  marks: readonly ParameterMark[],
  at: ScreenPoint,
): ParameterMark | null {
  return nearestOnScreen(marks, at, KNOB_HIT_PX, (mark) => knobAt(view, mark))?.item ?? null;
}

/**
 * The text of a mark's value in its label: the value with its unit, in the language of the UI, marked with Σ if the
 * number follows an expression of variables.
 */
export function markText(locale: Locale, mark: ParameterMark): string {
  const key = mark.unit === 'length' ? 'parameterMark.length' : 'dimension.angle';
  const text = translate(locale, key, { value: displayValue(mark.unit, mark.value) });
  return mark.driven ? translate(locale, 'dimension.driven', { dimension: text }) : text;
}

/**
 * The tip of the arrowhead of a mark: `reach` CSS pixels beyond the knob in the direction from the knob to `ahead`, the
 * point one pixel's length further along the line or the circle; none where that pixel shows shorter than
 * `MIN_FORESHORTENING` of a pixel, the direction seen nearly end on.
 */
function arrowTip(knob: ScreenPoint, ahead: ScreenPoint | null, reach = ARROW_REACH_PX): ScreenPoint | null {
  const direction = ahead === null ? null : screenDelta(ahead, knob);
  const length = direction === null ? 0 : screenLength(direction);
  if (direction === null || length < MIN_FORESHORTENING) {
    return null;
  }
  return { x: knob.x + (direction.x / length) * reach, y: knob.y + (direction.y / length) * reach };
}

/** An arrow without a measured length has room for a shaft twice as long as its head. */
const DIRECTION_REACH_PX = 3 * ARROW_REACH_PX;

/** A projected direction has an arrow in the view or an end seen towards or away from the viewer. */
type DirectionMark = { readonly origin: ScreenPoint } & (
  { readonly type: 'arrow'; readonly tip: ScreenPoint } | { readonly type: 'towards' | 'away' }
);

/**
 * The arrow of a direction seen in the view. When seen along the axis, the winding of the other
 * two axes distinguishes the head from the tail. Screen y grows downwards.
 *
 * # Preconditions
 * `pixel` is the world length of a CSS pixel. A frame outside the view gives no mark.
 */
export function directionMark(
  view: Pick<OverlayContext, 'project' | 'pixel'>,
  frame: Revived<FrameView>,
): DirectionMark | null {
  const { pixel } = view;
  const origin = view.project(ORIGIN, frame);
  const ahead = view.project([pixel, 0, 0], frame);
  if (origin === null || ahead === null) return null;
  const tip = arrowTip(origin, ahead, DIRECTION_REACH_PX);
  if (tip !== null) return { type: 'arrow', origin, tip };
  const y = view.project([0, pixel, 0], frame);
  const z = view.project([0, 0, pixel], frame);
  if (y === null || z === null) return null;
  const u = screenDelta(y, origin);
  const v = screenDelta(z, origin);
  const turn = u.x * v.y - u.y * v.x;
  return turn === 0 ? null : { type: turn < 0 ? 'towards' : 'away', origin };
}

/** The direction of a side without a length. Seen end on, a dot is the head and a cross the tail. */
function paintDirection(overlay: OverlayContext, frame: Revived<FrameView>): void {
  const mark = directionMark(overlay, frame);
  if (mark === null) return;
  const { context } = overlay;
  const { origin } = mark;
  context.save();
  context.lineWidth = MARK_LINE_WIDTH;
  context.strokeStyle = MARK_COLOR;
  context.fillStyle = MARK_COLOR;
  if (mark.type === 'arrow') {
    strokeScreenPath(context, [origin, mark.tip]);
    fillArrowHead(context, origin, mark.tip);
  } else {
    const { x, y } = origin;
    context.beginPath();
    context.arc(x, y, ARROW_REACH_PX / 2, 0, FULL_TURN);
    context.stroke();
    if (mark.type === 'towards') {
      context.beginPath();
      context.arc(x, y, KNOB_RADIUS_PX / 2, 0, FULL_TURN);
      context.fill();
    } else {
      const d = KNOB_RADIUS_PX;
      for (const dy of [-d, d]) {
        strokeScreenPath(context, [
          { x: x - d, y: y - dy },
          { x: x + d, y: y + dy },
        ]);
      }
    }
  }
  context.restore();
}

/**
 * The centre of the label of a mark with `text`: beyond the tip of the arrowhead, in the direction from the knob to
 * the tip, so far that its box clears the tip by `LABEL_GAP_PX`; above the knob where the arrow has no direction on the
 * screen (a line seen end on).
 */
function labelCenter(context: CanvasRenderingContext2D, knob: ScreenPoint, tip: ScreenPoint | null, text: string) {
  const reach = tip === null ? null : screenDelta(tip, knob);
  const length = reach === null ? 0 : screenLength(reach);
  const ux = reach === null || length === 0 ? 0 : reach.x / length;
  const uy = reach === null || length === 0 ? -1 : reach.y / length;
  const from = tip !== null && length > 0 ? tip : knob;
  // How far the box reaches from its centre along the direction.
  const half = Math.abs(ux) * (valueLabelWidth(context, text) / 2) + Math.abs(uy) * (DIMENSION_BOX_HEIGHT / 2);
  const distance = (length > 0 ? 0 : KNOB_RADIUS_PX) + LABEL_GAP_PX + half;
  return { x: from.x + ux * distance, y: from.y + uy * distance };
}

/**
 * Draws a knob at `at` in `color` with a light rim, the handle the user grabs: of a mark, or of a connector of a loft.
 *
 * # Preconditions
 * None.
 */
export function paintKnob(context: CanvasRenderingContext2D, at: ScreenPoint, color: string): void {
  context.save();
  context.fillStyle = color;
  context.beginPath();
  context.arc(at.x, at.y, KNOB_RADIUS_PX, 0, 2 * Math.PI);
  context.fill();
  context.strokeStyle = KNOB_RIM_COLOR;
  context.lineWidth = KNOB_RIM_WIDTH;
  context.stroke();
  context.restore();
}

/**
 * Draws a mark: for a length the line from the value 0 to the knob, for an angle the radius to the value 0 and the arc
 * to the knob; the arrowhead beyond the knob where the value grows, the knob, and the label with `text` beyond the
 * arrowhead (see `labelCenter`).
 *
 * # Preconditions
 * None.
 */
export function paintMark(overlay: OverlayContext, mark: ParameterMark, text: string, emphasized: boolean): void {
  const { context, pixel } = overlay;
  const { geometry, value } = mark;
  const project = (point: Vec3) => overlay.project(point, geometry.frame);
  const knob = project(markPoint(geometry, value));
  if (knob === null) {
    return;
  }
  const color = emphasized ? MARK_HOVER_COLOR : MARK_COLOR;
  context.save();
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = MARK_LINE_WIDTH;
  context.lineCap = 'round';
  context.lineJoin = 'round';
  // A value a pixel's length further along, whose point gives the direction in which the value grows on the screen.
  let ahead: number;
  if (geometry.type === 'linear') {
    strokeScreenPath(context, [project(ORIGIN), knob]);
    ahead = value + pixel / geometry.rate;
  } else {
    const arc = sampleArc(geometry.rate * value, (angle) => project(markPoint(geometry, angle / geometry.rate)));
    strokeScreenPath(context, [project(ORIGIN), project(markPoint(geometry, 0))]);
    strokeScreenPath(context, arc);
    ahead = value + pixel / geometry.radius / geometry.rate;
  }
  const tip = arrowTip(knob, project(markPoint(geometry, ahead)));
  if (tip !== null) {
    fillArrowHead(context, knob, tip);
  }
  paintKnob(context, knob, color);
  context.restore();
  const label = labelCenter(context, knob, tip, text);
  paintValueLabel(context, label, { text, color, selected: false, outlined: emphasized });
}

/**
 * The marks of the open page: drawn on the overlay, the knob under the pointer emphasized; a press on a knob starts a
 * drag that changes the draft at every step until the button is released or the pointer leaves the view, and tells the
 * store while it lasts (`setDragging`), which previews coarse meanwhile and at rest after it; the wheel
 * over a knob steps its value (see `stepped`) instead of zooming. A step moves the knob away from the pointer, so the
 * wheel stays with the mark it stepped until the pointer moves; else the next notch would zoom. The overlay is drawn
 * again whenever the draft changes, so the knobs follow the values the page shows at once.
 *
 * # Preconditions
 * None; without an open page the marks are none and take no input.
 */
export function marksController({ app, ui, viewer }: HandlesDependencies): HandlesController {
  let hovered: Revived<FeatureParameter> | null = null;
  let drag: MarkDrag | null = null;
  /** The mark the wheel stepped last and where the pointer was then, until the pointer moves. */
  let wheeled: { readonly parameter: Revived<FeatureParameter>; readonly at: ScreenPoint } | null = null;
  const wheel = new WheelSteps();
  const marks = () => pageMarks(app.store.getState());
  /** The marks the pointer and the wheel move: those whose number follows no expression. */
  const movable = () => marks().filter((mark) => !mark.driven);
  const setHovered = (parameter: Revived<FeatureParameter> | null) => {
    const changed = parameter === null || hovered === null ? parameter !== hovered : !sameParameter(parameter, hovered);
    hovered = parameter;
    if (changed) {
      viewer.requestPaint();
    }
  };
  const change = (parameter: Revived<FeatureParameter>, value: number) => {
    const { mode } = app.store.getState();
    if (mode.kind === 'editFeature') {
      changeDraft(app, withMarkValue(mode.draft.spec, parameter, value));
    }
  };
  /** Ends the drag in progress, if one is: the store previews the draft at rest again. */
  const endDrag = () => {
    if (drag !== null) {
      drag = null;
      app.actions.setDragging(false);
    }
  };
  const unsubscribe = app.store.subscribe((state, previous) => {
    if (state.mode !== previous.mode) {
      viewer.requestPaint();
    }
  });
  return {
    pointerDown(input) {
      if (input.button !== PRIMARY_BUTTON) {
        return false;
      }
      const mark = markAt(viewer, movable(), input.screen);
      if (mark === null) {
        return false;
      }
      drag = { parameter: mark.parameter, grab: input.screen, grabValue: mark.value };
      app.actions.setDragging(true);
      setHovered(mark.parameter);
      return true;
    },
    pointerMove(input) {
      wheeled = null;
      if (drag === null) {
        const mark = markAt(viewer, movable(), input.screen);
        setHovered(mark?.parameter ?? null);
        return mark !== null;
      }
      const dragged = drag;
      const mark = movable().find((candidate) => sameParameter(candidate.parameter, dragged.parameter));
      const value = mark === undefined ? null : draggedValue(viewer, mark, dragged, input.screen);
      if (mark !== undefined && value !== null && value !== mark.value) {
        change(mark.parameter, value);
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
      wheeled = null;
      setHovered(null);
    },
    wheel(input) {
      const last = wheeled;
      const still = last !== null && last.at.x === input.screen.x && last.at.y === input.screen.y;
      const mark = still
        ? (movable().find((candidate) => sameParameter(candidate.parameter, last.parameter)) ?? null)
        : markAt(viewer, movable(), input.screen);
      if (mark === null) {
        wheeled = null;
        return false;
      }
      wheeled = { parameter: mark.parameter, at: input.screen };
      const steps = wheel.steps(input);
      const value = steps === 0 ? mark.value : stepped(mark.unit, mark.value, steps, mark.range);
      if (value !== mark.value) {
        change(mark.parameter, value);
      }
      return true;
    },
    paint(overlay) {
      const { mode } = app.store.getState();
      if (mode.kind === 'editFeature') {
        const answer = shownAnswer(mode.draft.preview);
        if (answer?.status === 'shown') {
          for (const { geometry } of answer.parameters) {
            if (geometry.type === 'direction') paintDirection(overlay, geometry.frame);
          }
        }
      }
      const { locale } = ui.getState();
      for (const mark of marks()) {
        const emphasized = hovered !== null && sameParameter(mark.parameter, hovered);
        paintMark(overlay, mark, markText(locale, mark), emphasized);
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
