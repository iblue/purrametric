// Where the open sketch lies on the screen: the projected points, curves and labels of the last frame the overlay
// drew. Hit tests and snapping run against it, so that they test exactly what the user sees, in pixels.
import type { NameId } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import type { ScreenPoint } from '@purrametric/viewer/api';

/** A point of the sketch on the screen. */
export interface ScreenSketchPoint {
  readonly name: NameId;
  readonly screen: ScreenPoint;
  readonly position: SketchPosition;
}

/** An entity's polyline on the screen. */
export interface ScreenCurve {
  readonly name: NameId;
  readonly screen: readonly ScreenPoint[];
}

/** The middle of a line on the screen. */
export interface ScreenMidpoint {
  readonly line: NameId;
  readonly screen: ScreenPoint;
  readonly position: SketchPosition;
}

/** A rectangle on the screen, CSS pixels. */
export interface ScreenBox {
  readonly left: number;
  readonly top: number;
  readonly right: number;
  readonly bottom: number;
}

/** The label of a constraint on the screen. */
export interface ScreenLabel {
  readonly constraint: NameId;
  readonly box: ScreenBox;
}

/** The origin's mark on the screen: its axes, which hit the origin also where a point lies on it. */
export interface ScreenOrigin {
  readonly name: NameId;
  readonly screen: ScreenPoint;
  /** The ends of its axes as drawn. */
  readonly ends: readonly ScreenPoint[];
}

/** The sketch as drawn in the last frame. */
export interface ScreenIndex {
  readonly points: readonly ScreenSketchPoint[];
  readonly curves: readonly ScreenCurve[];
  readonly midpoints: readonly ScreenMidpoint[];
  readonly labels: readonly ScreenLabel[];
  /** The origin's mark, if drawn. */
  readonly origin: ScreenOrigin | null;
}

/** The index before anything was drawn. */
export const EMPTY_INDEX: ScreenIndex = { points: [], curves: [], midpoints: [], labels: [], origin: null };

/** The distance of a screen point from a segment, and the nearest point of the segment. */
export function nearestOnSegment(
  at: ScreenPoint,
  a: ScreenPoint,
  b: ScreenPoint,
): { readonly distance: number; readonly point: ScreenPoint } {
  const dx = b.x - a.x;
  const dy = b.y - a.y;
  const span = dx * dx + dy * dy;
  const t = span === 0 ? 0 : Math.min(1, Math.max(0, ((at.x - a.x) * dx + (at.y - a.y) * dy) / span));
  const point = { x: a.x + t * dx, y: a.y + t * dy };
  return { distance: Math.hypot(at.x - point.x, at.y - point.y), point };
}

/**
 * The curve nearest to a screen point within a distance, with the nearest point on it.
 *
 * # Cost
 * O(segments of all curves).
 */
export function nearestCurve(
  index: ScreenIndex,
  at: ScreenPoint,
  within: number,
): { readonly name: NameId; readonly point: ScreenPoint } | null {
  let best: { name: NameId; point: ScreenPoint; distance: number } | null = null;
  for (const curve of index.curves) {
    for (let i = 1; i < curve.screen.length; i++) {
      const a = curve.screen[i - 1];
      const b = curve.screen[i];
      if (!a || !b) {
        continue;
      }
      const near = nearestOnSegment(at, a, b);
      if (near.distance <= within && (!best || near.distance < best.distance)) {
        best = { name: curve.name, point: near.point, distance: near.distance };
      }
    }
  }
  return best && { name: best.name, point: best.point };
}

/**
 * The nearest of some screen positions within a distance.
 *
 * # Cost
 * O(items).
 */
export function nearest<T extends { readonly screen: ScreenPoint }>(
  items: readonly T[],
  at: ScreenPoint,
  within: number,
): T | null {
  let best: T | null = null;
  let bestDistance = within;
  for (const item of items) {
    const distance = Math.hypot(item.screen.x - at.x, item.screen.y - at.y);
    if (distance <= bestDistance) {
      best = item;
      bestDistance = distance;
    }
  }
  return best;
}

/** Whether a screen point lies in a box. */
export function inBox(box: ScreenBox, at: ScreenPoint): boolean {
  return at.x >= box.left && at.x <= box.right && at.y >= box.top && at.y <= box.bottom;
}
