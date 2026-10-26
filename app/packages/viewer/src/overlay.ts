// The 2D overlay above the model: the viewer's own strokes (sketch curves, dots on emphasized vertices) and the
// painters of the UI, each frame, with a projection from world or frame coordinates to the screen.
import type { NameId } from '@purrametric/protocol';

import type { OverlayContext, OverlayPainter, ScreenPoint, Vec3 } from './api';
import { element } from './bug';
import type { ScreenProjection } from './camera/camera';
import { EMPHASIS_NONE, entryFor } from './emphasis';
import type { Frame } from './math/frame';
import { frameToWorld } from './math/frame';
import { cssColor, SKETCH_STROKE, SKETCH_STROKE_WIDTH, VERTEX_DOT_RADIUS } from './render/palette';
import type { PickPoint, PickPolyline } from './scene/view-geometry';

/** What the overlay of a frame shows besides the painters. */
export interface OverlayScene {
  readonly curves: readonly PickPolyline[];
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

/** Strokes a polyline in world coordinates. */
function strokePolyline(
  context: CanvasRenderingContext2D,
  projection: ScreenProjection,
  points: ArrayLike<number>,
): void {
  context.beginPath();
  for (let i = 0; i + 2 < points.length; i += 3) {
    const x = element(points, i);
    const y = element(points, i + 1);
    const z = element(points, i + 2);
    const sx = projection.x(x, y, z);
    const sy = projection.y(x, y, z);
    if (i === 0) {
      context.moveTo(sx, sy);
    } else {
      context.lineTo(sx, sy);
    }
  }
  context.stroke();
}

/**
 * Clears the overlay and draws a frame of it: the sketch curves (plain ones first, so that emphasized ones lie on
 * top), dots on the emphasized vertices, then the painters in the order they were added, each with its own state of the
 * 2D context.
 *
 * # Preconditions
 * The context's transform maps CSS pixels to the canvas's pixels.
 *
 * # Cost
 * O(p) for p points of the curves, plus the painters.
 */
export function paintOverlay(
  overlay: OverlayContext,
  size: { readonly width: number; readonly height: number },
  projection: ScreenProjection,
  scene: OverlayScene,
  painters: Iterable<OverlayPainter>,
): void {
  const { context } = overlay;
  context.clearRect(0, 0, size.width, size.height);
  context.save();
  context.lineJoin = 'round';
  context.lineCap = 'round';
  const ordered = scene.curves.toSorted((a, b) => scene.codeOf(a.name) - scene.codeOf(b.name));
  for (const curve of ordered) {
    const code = scene.codeOf(curve.name);
    context.strokeStyle = cssColor(entryFor(SKETCH_STROKE, code));
    context.lineWidth = entryFor(SKETCH_STROKE_WIDTH, code);
    strokePolyline(context, projection, curve.points);
  }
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
