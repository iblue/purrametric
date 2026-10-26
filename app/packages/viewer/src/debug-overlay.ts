// The markers of debug values on the 2D overlay: their points as dots and their frames as three short axes, each value
// in its own colour. Markers have a size on the screen, not in the model, as the dots on emphasized vertices; the lines
// and triangles of debug values are drawn by the renderer.
import type { Vec3 } from './api';
import type { ScreenProjection } from './camera/camera';
import { addScaled } from './math/vec3';
import {
  cssColor,
  DEBUG_AXIS_COLORS,
  DEBUG_AXIS_PIXELS,
  DEBUG_POINT_RADIUS,
  DEBUG_STROKE_WIDTH,
  debugColor,
} from './render/palette';
import type { DebugGeometry } from './scene/debug-geometry';

/**
 * Draws the markers of the debug values: the axes of the frames, then the points, over everything.
 *
 * # Preconditions
 * `pixel` is the world size of one CSS pixel.
 *
 * # Cost
 * O(f + p) for f frames and p points.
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
      [frame.x, DEBUG_AXIS_COLORS[0]],
      [frame.y, DEBUG_AXIS_COLORS[1]],
      [frame.z, DEBUG_AXIS_COLORS[2]],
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
  for (const point of debug.points) {
    const s = projection.point(point.point);
    context.fillStyle = cssColor(debugColor(point.value));
    context.beginPath();
    context.arc(s.x, s.y, DEBUG_POINT_RADIUS, 0, 2 * Math.PI);
    context.fill();
  }
  context.restore();
}
