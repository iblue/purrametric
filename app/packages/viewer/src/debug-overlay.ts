// The markers of debug values on the 2D overlay: their points as dots (of values placed freely; the renderer draws those
// on the model, hidden by the faces in front), their frames as three short axes and the heads of their arrows, each
// value in its own colour. Markers have a size on the screen, not in the model, as the dots on
// emphasized vertices; the lines and triangles of debug values, the shafts of arrows among them, are drawn by the
// renderer.
import type { ScreenPoint, Vec3 } from './api';
import type { ScreenProjection } from './camera/camera';
import { addScaled } from './math/vec3';
import {
  cssColor,
  DEBUG_ARROW_HEAD_ANGLE,
  DEBUG_ARROW_HEAD_PIXELS,
  AXIS_COLORS,
  DEBUG_AXIS_PIXELS,
  DEBUG_POINT_RADIUS,
  DEBUG_STROKE_WIDTH,
  debugColor,
} from './render/palette';
import type { DebugGeometry } from './scene/debug-geometry';

/**
 * The ends of the two strokes of the head of an arrow from `start` to `tip` on screen: each [`DEBUG_ARROW_HEAD_PIXELS`]
 * long and at [`DEBUG_ARROW_HEAD_ANGLE`] to the shaft, at most as long as the shaft; none if the arrow has no length
 * on screen (it points at the viewer), where its tip's dot alone shows it.
 *
 * # Preconditions
 * None.
 */
export function arrowHead(start: ScreenPoint, tip: ScreenPoint): readonly [ScreenPoint, ScreenPoint] | null {
  const dx = start.x - tip.x;
  const dy = start.y - tip.y;
  const shaft = Math.hypot(dx, dy);
  if (shaft === 0) {
    return null;
  }
  const scale = Math.min(DEBUG_ARROW_HEAD_PIXELS, shaft) / shaft;
  const stroke = (angle: number): ScreenPoint => {
    const cos = Math.cos(angle);
    const sin = Math.sin(angle);
    return { x: tip.x + (dx * cos - dy * sin) * scale, y: tip.y + (dx * sin + dy * cos) * scale };
  };
  return [stroke(DEBUG_ARROW_HEAD_ANGLE), stroke(-DEBUG_ARROW_HEAD_ANGLE)];
}

/**
 * Draws the markers of the debug values: the axes of the frames, the heads of the arrows, then the points of values placed
 * freely, over everything.
 *
 * # Preconditions
 * `pixel` is the world size of one CSS pixel.
 *
 * # Cost
 * O(f + a + p) for f frames, a arrows and p points.
 */
export function paintDebugMarkers(
  context: CanvasRenderingContext2D,
  projection: ScreenProjection,
  pixel: number,
  debug: DebugGeometry,
): void {
  context.save();
  context.lineCap = 'round';
  context.lineWidth = DEBUG_STROKE_WIDTH;
  const axisLength = DEBUG_AXIS_PIXELS * pixel;
  for (const { frame } of debug.frames) {
    const origin = projection.point(frame.origin);
    const axes: readonly (readonly [Vec3, Vec3])[] = [
      [frame.x, AXIS_COLORS[0]],
      [frame.y, AXIS_COLORS[1]],
      [frame.z, AXIS_COLORS[2]],
    ];
    for (const [axis, color] of axes) {
      const end = projection.point(addScaled(frame.origin, axis, axisLength));
      context.strokeStyle = cssColor(color);
      context.beginPath();
      context.moveTo(origin.x, origin.y);
      context.lineTo(end.x, end.y);
      context.stroke();
    }
  }
  for (const arrow of debug.arrows) {
    const tip = projection.point(arrow.tip);
    const head = arrowHead(projection.point(arrow.start), tip);
    if (head === null) {
      continue;
    }
    context.strokeStyle = cssColor(debugColor(arrow.value));
    context.beginPath();
    context.moveTo(head[0].x, head[0].y);
    context.lineTo(tip.x, tip.y);
    context.lineTo(head[1].x, head[1].y);
    context.stroke();
  }
  for (const point of debug.points) {
    if (debug.layers[point.value]?.placement === 'onModel') {
      continue;
    }
    const s = projection.point(point.point);
    context.fillStyle = cssColor(debugColor(point.value));
    context.beginPath();
    context.arc(s.x, s.y, DEBUG_POINT_RADIUS, 0, 2 * Math.PI);
    context.fill();
  }
  context.restore();
}
