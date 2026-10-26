// Snapping of the pointer in the sketch, in pixels on the screen, in one order of priority: an existing point, the
// middle of a line, a curve, and else the free position, aligned horizontally or vertically with the tool's anchor
// when it is close to that. What the pointer snapped to becomes a relation when the tool creates its objects (the
// existing point is reused, a point on a curve gets `PointOnCurve`, ...); the kernel solves them.
import type { NameId } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';

import { inBox, nearest, nearestCurve, nearestOnSegment, type ScreenIndex } from './screen-index';

/**
 * How close in pixels the pointer must come to a point or the middle of a line to snap to it: about the size of a
 * fingertip's uncertainty on a mouse, as in common sketchers.
 */
export const SNAP_PX = 8;

/** How close in pixels the pointer must come to a curve to snap onto it; less than to points, which win. */
export const CURVE_SNAP_PX = 6;

/**
 * How far in pixels the pointer may be off the horizontal or vertical through the anchor to be pulled onto it, and
 * how far it must be from the anchor along the other axis for that (closer, every direction is nearly both).
 */
export const INFERENCE_PX = 7;

/** What the pointer snapped to. */
export type SnapTarget =
  | { readonly kind: 'point'; readonly point: NameId }
  | { readonly kind: 'midpoint'; readonly line: NameId }
  | { readonly kind: 'curve'; readonly curve: NameId }
  | { readonly kind: 'free' };

/** Alignment of a free position with the anchor. */
export type Inference = 'horizontal' | 'vertical';

/** A snapped pointer position. */
export interface Snap {
  /** The position in the sketch's coordinates. */
  readonly position: SketchPosition;
  readonly target: SnapTarget;
  /** Set if the free position was aligned with the anchor. */
  readonly inference: Inference | null;
}

/** Turns a screen position into the sketch's coordinates (the viewer's `pointInFrame` on the sketch's frame). */
export type ToSketch = (at: ScreenPoint) => SketchPosition | null;

/** What lies under the pointer, without snapping: for selecting, trimming and dimensioning. */
export type SketchHit =
  | { readonly kind: 'point'; readonly name: NameId }
  | { readonly kind: 'curve'; readonly name: NameId; readonly position: SketchPosition }
  | { readonly kind: 'label'; readonly constraint: NameId };

/**
 * Snaps a screen position.
 *
 * # Preconditions
 * `index` is the sketch as drawn in the last frame; `anchor` is the position the tool draws from, or none.
 *
 * # Errors
 * Returns none if the screen position has no point in the sketch's plane (the view looks along the plane).
 *
 * # Cost
 * O(points + segments of the drawn sketch).
 */
export function snap(
  at: ScreenPoint,
  index: ScreenIndex,
  toSketch: ToSketch,
  anchor: SketchPosition | null,
): Snap | null {
  const point = nearest(index.points, at, SNAP_PX);
  if (point) {
    return { position: point.position, target: { kind: 'point', point: point.name }, inference: null };
  }
  const middle = nearest(index.midpoints, at, SNAP_PX);
  if (middle) {
    return { position: middle.position, target: { kind: 'midpoint', line: middle.line }, inference: null };
  }
  const curve = nearestCurve(index, at, CURVE_SNAP_PX);
  const onCurve = curve && toSketch(curve.point);
  if (curve && onCurve) {
    return { position: onCurve, target: { kind: 'curve', curve: curve.name }, inference: null };
  }
  const free = toSketch(at);
  if (!free) {
    return null;
  }
  return infer(at, free, anchor, toSketch);
}

/**
 * Aligns a free position with the anchor if it lies within `INFERENCE_PX` of the anchor's horizontal or vertical.
 * Pixels are turned into sketch units by the size of one pixel at the pointer, so the tolerance follows the zoom.
 */
function infer(at: ScreenPoint, free: SketchPosition, anchor: SketchPosition | null, toSketch: ToSketch): Snap {
  const plain: Snap = { position: free, target: { kind: 'free' }, inference: null };
  const beside = toSketch({ x: at.x + 1, y: at.y });
  if (!anchor || !beside) {
    return plain;
  }
  const pixel = Math.hypot(beside[0] - free[0], beside[1] - free[1]);
  const tolerance = INFERENCE_PX * pixel;
  const dx = Math.abs(free[0] - anchor[0]);
  const dy = Math.abs(free[1] - anchor[1]);
  if (dy < tolerance && dx > tolerance) {
    return { position: [free[0], anchor[1], 0], target: { kind: 'free' }, inference: 'horizontal' };
  }
  if (dx < tolerance && dy > tolerance) {
    return { position: [anchor[0], free[1], 0], target: { kind: 'free' }, inference: 'vertical' };
  }
  return plain;
}

/**
 * What lies under a screen position: a label, else a point, else an axis of the origin (the origin, which a point lying
 * on it would cover), else a curve.
 *
 * # Cost
 * O(labels + points + segments of the drawn sketch).
 */
export function hitTest(at: ScreenPoint, index: ScreenIndex, toSketch: ToSketch): SketchHit | null {
  const label = index.labels.find((candidate) => inBox(candidate.box, at));
  if (label) {
    return { kind: 'label', constraint: label.constraint };
  }
  const point = nearest(index.points, at, SNAP_PX);
  if (point) {
    return { kind: 'point', name: point.name };
  }
  const { origin } = index;
  if (origin && origin.ends.some((end) => nearestOnSegment(at, origin.screen, end).distance <= CURVE_SNAP_PX)) {
    return { kind: 'point', name: origin.name };
  }
  const curve = nearestCurve(index, at, CURVE_SNAP_PX);
  const position = curve && toSketch(curve.point);
  return curve && position ? { kind: 'curve', name: curve.name, position } : null;
}
