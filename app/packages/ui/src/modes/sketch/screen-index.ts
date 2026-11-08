// Where the open sketch lies on the screen: the projected points, curves and labels of the last frame the overlay
// drew. Hit tests and snapping run against it, so that they test exactly what the user sees, in pixels.
import type { NameId, Revived, SnapKindView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { nearestOnScreen, type ScreenPoint, screenDistance, segmentParameter } from '@purrametric/viewer/api';

/** A point of the sketch on the screen. */
export interface ScreenSketchPoint {
  readonly name: NameId;
  readonly screen: ScreenPoint;
  readonly position: SketchPosition;
}

/** An entity's polyline on the screen. */
export interface ScreenCurve {
  readonly name: NameId;
  /** The positions of its polyline; none where a point lies behind the camera, which breaks the curve. */
  readonly screen: readonly (ScreenPoint | null)[];
}

/** The middle of a line on the screen. */
export interface ScreenMidpoint {
  readonly line: NameId;
  readonly screen: ScreenPoint;
  readonly position: SketchPosition;
}

/**
 * A point the kernel offers to snap to: `screen` where the pointer finds it (where the curve it belongs to has it, for
 * a curve off the plane above or below its image), `position` where it snaps to in the plane.
 */
export interface ScreenSnapPoint {
  readonly offered: Revived<SnapKindView>;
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
  /** The points the kernel offers to snap to. */
  readonly snapPoints: readonly ScreenSnapPoint[];
  readonly labels: readonly ScreenLabel[];
  /** The origin's mark, if drawn. */
  readonly origin: ScreenOrigin | null;
}

/** The index before anything was drawn. */
export const EMPTY_INDEX: ScreenIndex = {
  points: [],
  curves: [],
  midpoints: [],
  snapPoints: [],
  labels: [],
  origin: null,
};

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
      const t = segmentParameter(at.x, at.y, a.x, a.y, b.x, b.y);
      const point = { x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) };
      const distance = screenDistance(at, point);
      if (distance <= within && (!best || distance < best.distance)) {
        best = { name: curve.name, point, distance };
      }
    }
  }
  return best && { name: best.name, point: best.point };
}

/**
 * The nearest of some screen positions within a distance; the first at equal distance.
 *
 * # Cost
 * O(items).
 */
export function nearest<T extends { readonly screen: ScreenPoint }>(
  items: readonly T[],
  at: ScreenPoint,
  within: number,
): T | null {
  return nearestOnScreen(items, at, within, (item) => item.screen)?.item ?? null;
}

/** Whether a screen point lies in a box. */
export function inBox(box: ScreenBox, at: ScreenPoint): boolean {
  return at.x >= box.left && at.x <= box.right && at.y >= box.top && at.y <= box.bottom;
}

/** Whether two boxes overlap: share more than an edge. */
export function boxesOverlap(a: ScreenBox, b: ScreenBox): boolean {
  return a.left < b.right && b.left < a.right && a.top < b.bottom && b.top < a.bottom;
}

/**
 * The box of a size centred on a point, moved right past every placed box it would overlap, with `gap` between them,
 * so that labels that want the same spot line up side by side instead of covering each other. Moving only right,
 * the box never returns to a box it has passed, so it moves at most once per placed box.
 *
 * # Preconditions
 * `width`, `height` and `gap` are not negative.
 *
 * # Cost
 * O(placed²) in the worst case, where every move meets the next box; O(placed) where labels lie apart.
 */
export function freeBox(
  at: ScreenPoint,
  width: number,
  height: number,
  gap: number,
  placed: readonly ScreenBox[],
): ScreenBox {
  const top = at.y - height / 2;
  const bottom = at.y + height / 2;
  let left = at.x - width / 2;
  const blocking = () =>
    placed.find((other) => boxesOverlap({ left, top, right: left + width, bottom }, other)) ?? null;
  for (let hit = blocking(); hit !== null; hit = blocking()) {
    left = hit.right + gap;
  }
  return { left, top, right: left + width, bottom };
}
