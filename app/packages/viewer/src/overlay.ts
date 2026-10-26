// The 2D overlay above the model: the viewer's own dots on emphasized vertices and the painters of the UI, each frame,
// with a projection from world or frame coordinates to the screen. Lines of the model, sketch curves among them, are
// drawn by the renderer.
import type { NameId } from '@purrametric/protocol';

import type { OverlayContext, OverlayPainter, ScreenPoint, Vec3 } from './api';
import type { ScreenProjection } from './camera/camera';
import { EMPHASIS_NONE, entryFor } from './emphasis';
import type { Frame } from './math/frame';
import { frameToWorld } from './math/frame';
import { cssColor, SKETCH_STROKE, VERTEX_DOT_RADIUS } from './render/palette';
import type { PickPoint } from './scene/view-geometry';

/** What the overlay of a frame shows besides the painters. */
export interface OverlayScene {
  readonly vertices: readonly PickPoint[];
  /** The emphasis code of a name. */
  readonly codeOf: (name: NameId) => number;
}

/**
 * The screen position of a point given in world coordinates, or in those of `frame` if one is given; none if it lies
 * behind the camera (more than `reach` towards the viewer from the target).
 */
export function projectForOverlay(
  projection: ScreenProjection,
  reach: number,
  point: Vec3,
  frame?: Frame,
): ScreenPoint | null {
  const p = frame === undefined ? point : frameToWorld(frame, point);
  if (projection.depth(p[0], p[1], p[2]) > reach) {
    return null;
  }
  return projection.point(p);
}

/** The overlay context of a frame, projecting with [`projectForOverlay`]. */
export function overlayContext(
  context: CanvasRenderingContext2D,
  projection: ScreenProjection,
  reach: number,
): OverlayContext {
  return {
    context,
    project: (point, frame) => projectForOverlay(projection, reach, point, frame),
  };
}

/** Transparent black, which the overlay is cleared to. */
const TRANSPARENT = 'rgb(0 0 0 / 0)';

/**
 * Clears the whole overlay by drawing transparent over it with the composite operation `copy`, which replaces every
 * pixel.
 *
 * Rejected: `clearRect` and `reset` over the whole canvas. Chromium treats both as an overwrite of the canvas that it
 * applies only together with the next drawing, so that a frame that draws nothing (e.g. the first after a sketch is
 * closed) kept showing the frame before it; a fill is drawing.
 */
function clearOverlay(context: CanvasRenderingContext2D): void {
  context.save();
  context.setTransform(1, 0, 0, 1, 0, 0);
  context.globalCompositeOperation = 'copy';
  context.fillStyle = TRANSPARENT;
  context.fillRect(0, 0, context.canvas.width, context.canvas.height);
  context.restore();
}

/**
 * Clears the overlay and draws a frame of it: dots on the emphasized vertices, then the painters in the order they were
 * added, each with its own state of the 2D context, all in CSS pixels (`pixelRatio` device pixels each).
 *
 * # Cost
 * O(v) for v vertices, plus the painters.
 */
export function paintOverlay(
  overlay: OverlayContext,
  pixelRatio: number,
  projection: ScreenProjection,
  scene: OverlayScene,
  painters: Iterable<OverlayPainter>,
): void {
  const { context } = overlay;
  clearOverlay(context);
  context.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
  context.save();
  for (const vertex of scene.vertices) {
    const code = scene.codeOf(vertex.name);
    if (code === EMPHASIS_NONE) {
      continue;
    }
    const s = projection.point(vertex.point);
    context.fillStyle = cssColor(entryFor(SKETCH_STROKE, code));
    context.beginPath();
    context.arc(s.x, s.y, VERTEX_DOT_RADIUS, 0, 2 * Math.PI);
    context.fill();
  }
  context.restore();
  for (const painter of painters) {
    context.save();
    painter(overlay);
    context.restore();
  }
}
