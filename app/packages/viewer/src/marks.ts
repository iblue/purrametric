// Marks drawn on the 2D overlay with a size on the screen, not in the model: the origin (its axes with arrows and a dot
// in the middle), the filled arrowhead it is drawn with, which dimensions use as well, and the triad of the world's axes
// in the corner of the view. The viewer draws the origin of the world and the triad with them, the UI the origin of an
// open sketch.
import type { ScreenPoint } from './api';
import { ARROW_HEAD_HALF_WIDTH, ARROW_HEAD_LENGTH, ORIGIN_DOT_RADIUS, ORIGIN_LINE_WIDTH } from './render/palette';

/** What drawing a filled path needs of a 2D context. */
export type PathContext = Pick<CanvasRenderingContext2D, 'beginPath' | 'moveTo' | 'lineTo' | 'closePath' | 'fill'>;

/**
 * Fills an arrowhead with its tip at `tip`, pointing in the direction from `from` to `tip`: [`ARROW_HEAD_LENGTH`]
 * long and twice [`ARROW_HEAD_HALF_WIDTH`] wide. Nothing if the two points coincide, which gives no direction.
 *
 * # Preconditions
 * None.
 */
export function fillArrowHead(context: PathContext, from: ScreenPoint, tip: ScreenPoint): void {
  const dx = tip.x - from.x;
  const dy = tip.y - from.y;
  const length = Math.hypot(dx, dy);
  if (length === 0) {
    return;
  }
  const ux = dx / length;
  const uy = dy / length;
  const baseX = tip.x - ux * ARROW_HEAD_LENGTH;
  const baseY = tip.y - uy * ARROW_HEAD_LENGTH;
  context.beginPath();
  context.moveTo(tip.x, tip.y);
  context.lineTo(baseX - uy * ARROW_HEAD_HALF_WIDTH, baseY + ux * ARROW_HEAD_HALF_WIDTH);
  context.lineTo(baseX + uy * ARROW_HEAD_HALF_WIDTH, baseY - ux * ARROW_HEAD_HALF_WIDTH);
  context.closePath();
  context.fill();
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
  return Math.hypot(end.x - origin.x, end.y - origin.y) < ARROW_HEAD_LENGTH ? null : end;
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
