// Marks drawn on the 2D overlay with a size on the screen, not in the model: the origin (its axes with arrows and a dot
// in the middle), the arrowheads (filled for the origin and dimensions, stroked for debug arrows, of one geometry), the
// marker of the place of an error, and the triad of the world's axes in the corner of the view. The viewer draws the
// origin of the world, the error marker and the triad with them, the UI the origin of an open sketch.
import type { ArrowHeadShape, ScreenPoint, Vec3 } from './api';
import { screenDelta, screenDistance, screenLength } from './math/screen';
import {
  ARROW_HEAD_LENGTH,
  emphasisCssColor,
  ERROR_MARKER_ARM,
  ERROR_MARKER_RADIUS,
  ERROR_MARKER_WIDTH,
  FILLED_ARROW_HEAD,
  ORIGIN_AXIS_PIXELS,
  ORIGIN_DOT_RADIUS,
  ORIGIN_LINE_WIDTH,
} from './render/palette';

/** What drawing a filled path needs of a 2D context. */
export type PathContext = Pick<CanvasRenderingContext2D, 'beginPath' | 'moveTo' | 'lineTo' | 'closePath' | 'fill'>;

/** What stroking a path needs of a 2D context. */
export type StrokeContext = Pick<CanvasRenderingContext2D, 'beginPath' | 'moveTo' | 'lineTo' | 'stroke'>;

/**
 * Strokes a polyline of screen positions with the style set on `context`. A position that is none (a point of the
 * curve behind the camera, out of the reach of the projection) breaks the line: the chord over the gap is no picture
 * of the curve.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(points), no allocation.
 */
export function strokeScreenPath(context: StrokeContext, points: readonly (ScreenPoint | null)[]): void {
  context.beginPath();
  let drawing = false;
  for (const point of points) {
    if (point === null) {
      drawing = false;
    } else if (drawing) {
      context.lineTo(point.x, point.y);
    } else {
      context.moveTo(point.x, point.y);
      drawing = true;
    }
  }
  context.stroke();
}

/**
 * The two corners of the base of an arrowhead of the shape `head` with its tip at `tip`, pointing in the direction from
 * `from` to `tip`: `head.length` back from the tip along the shaft and `head.halfWidth` to each side, the left one
 * (turning the direction by +90°) first. None if the two points coincide, which gives no direction. A filled head is
 * the triangle of the tip and the corners, a stroked one the two strokes from the corners to the tip.
 *
 * # Preconditions
 * None.
 */
export function arrowHeadBase(
  from: ScreenPoint,
  tip: ScreenPoint,
  head: ArrowHeadShape,
): readonly [ScreenPoint, ScreenPoint] | null {
  const delta = screenDelta(tip, from);
  const length = screenLength(delta);
  if (length === 0) {
    return null;
  }
  const ux = delta.x / length;
  const uy = delta.y / length;
  const baseX = tip.x - ux * head.length;
  const baseY = tip.y - uy * head.length;
  return [
    { x: baseX - uy * head.halfWidth, y: baseY + ux * head.halfWidth },
    { x: baseX + uy * head.halfWidth, y: baseY - ux * head.halfWidth },
  ];
}

/**
 * Fills an arrowhead of the shape [`FILLED_ARROW_HEAD`] with its tip at `tip`, pointing in the direction from `from` to
 * `tip`, and tells whether it did: nothing is drawn if the two points coincide, which gives no direction. The outline of
 * the head stays the path of the context, for a caller that strokes it too.
 *
 * # Preconditions
 * None.
 */
export function fillArrowHead(context: PathContext, from: ScreenPoint, tip: ScreenPoint): boolean {
  const base = arrowHeadBase(from, tip, FILLED_ARROW_HEAD);
  if (base === null) {
    return false;
  }
  context.beginPath();
  context.moveTo(tip.x, tip.y);
  context.lineTo(base[0].x, base[0].y);
  context.lineTo(base[1].x, base[1].y);
  context.closePath();
  context.fill();
  return true;
}

/**
 * The end of an axis of the origin mark as drawn, from the screen position of the point [`ORIGIN_AXIS_PIXELS`] pixels
 * of the world along the axis: that point, so that an axis turned away from the viewer looks shorter; none for an
 * axis seen almost end-on, shorter than its arrowhead.
 *
 * # Preconditions
 * None.
 */
export function originAxisEnd(origin: ScreenPoint, end: ScreenPoint): ScreenPoint | null {
  return screenDistance(origin, end) < ARROW_HEAD_LENGTH ? null : end;
}

/**
 * Draws the origin mark in `color`: a line with an arrowhead from the origin to the end of every axis given, and a dot
 * on the origin.
 *
 * # Preconditions
 * None.
 */
export function paintOriginMark(
  context: CanvasRenderingContext2D,
  origin: ScreenPoint,
  axisEnds: readonly ScreenPoint[],
  color: string,
): void {
  context.save();
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = ORIGIN_LINE_WIDTH;
  context.lineCap = 'round';
  for (const end of axisEnds) {
    context.beginPath();
    context.moveTo(origin.x, origin.y);
    context.lineTo(end.x, end.y);
    context.stroke();
    fillArrowHead(context, origin, end);
  }
  context.beginPath();
  context.arc(origin.x, origin.y, ORIGIN_DOT_RADIUS, 0, 2 * Math.PI);
  context.fill();
  context.restore();
}

/**
 * Draws the mark of an origin in `color`: the unit `axes` ([`ORIGIN_AXIS_PIXELS`] pixels of the world long, so
 * `pixel` is the size of a CSS pixel in the units of `project`), each with an arrowhead, and a dot on the origin
 * (see [`paintOriginMark`]). `project` takes the origin and the tips of the axes, in the coordinates the axes are given
 * in. Returns the origin on the screen and the ends of the axes as drawn (see [`originAxisEnd`]), or none, drawing
 * nothing, if the origin is behind the camera.
 *
 * # Preconditions
 * None.
 */
export function paintOriginAxes(
  context: CanvasRenderingContext2D,
  pixel: number,
  project: (point: Vec3) => ScreenPoint | null,
  axes: readonly Vec3[],
  color: string,
): { readonly origin: ScreenPoint; readonly ends: readonly ScreenPoint[] } | null {
  const origin = project([0, 0, 0]);
  if (origin === null) {
    return null;
  }
  const length = ORIGIN_AXIS_PIXELS * pixel;
  const ends = axes
    .map((axis) => project([axis[0] * length, axis[1] * length, axis[2] * length]))
    .map((end) => (end === null ? null : originAxisEnd(origin, end)))
    .filter((end): end is ScreenPoint => end !== null);
  paintOriginMark(context, origin, ends, color);
  return { origin, ends };
}

/**
 * Draws the marker of the place of an error at `at` on the screen, in the colour of errors: a ring of
 * [`ERROR_MARKER_RADIUS`] about it and a cross through it whose arms reach [`ERROR_MARKER_ARM`] beyond the ring, so that
 * the place shows wherever it lies, also on a face, an edge or inside the model.
 *
 * # Preconditions
 * None.
 */
export function paintErrorMarker(context: CanvasRenderingContext2D, at: ScreenPoint): void {
  const reach = ERROR_MARKER_RADIUS + ERROR_MARKER_ARM;
  context.save();
  context.strokeStyle = emphasisCssColor('error');
  context.lineWidth = ERROR_MARKER_WIDTH;
  context.lineCap = 'round';
  context.beginPath();
  context.arc(at.x, at.y, ERROR_MARKER_RADIUS, 0, 2 * Math.PI);
  context.stroke();
  context.beginPath();
  context.moveTo(at.x - reach, at.y);
  context.lineTo(at.x + reach, at.y);
  context.moveTo(at.x, at.y - reach);
  context.lineTo(at.x, at.y + reach);
  context.stroke();
  context.restore();
}
