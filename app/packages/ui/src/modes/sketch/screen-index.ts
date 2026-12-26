// Where the open sketch lies on the screen: the projected points, curves and labels of the last frame the overlay
// drew. Hit tests and snapping run against it, so that they test exactly what the user sees, in pixels.
import type { InstanceIndex, NameId, Revived, SnapKindView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { nearestOnScreen, type ScreenPoint, screenDistance, segmentParameter } from '@purrametric/viewer/api';

/** A point of the sketch on the screen. */
export interface ScreenSketchPoint {
  readonly name: NameId;
  /**
   * The turn of the flat of a Surface Sketch on which it is drawn: 0 for the point itself, k for its copy k turns on
   * (`position` is that of the copy); 0 in every other sketch.
   */
  readonly turn: number;
  readonly screen: ScreenPoint;
  readonly position: SketchPosition;
}

/** An entity's polyline on the screen. */
export interface ScreenCurve {
  readonly name: NameId;
  /** The turn on which it is drawn, as for `ScreenSketchPoint`. */
  readonly turn: number;
  /** The positions of its polyline; none where a point lies behind the camera, which breaks the curve. */
  readonly screen: readonly (ScreenPoint | null)[];
  /** Whether it is a stroke of a text, which the pointer finds as the text and which is no curve to snap to. */
  readonly stroke?: boolean;
  /** Whether it is a leg of another curve (see `isLeg`), which it runs along where that ends. */
  readonly leg?: boolean;
  /**
   * The points of its polyline in the sketch's coordinates, one per entry of `screen` (none at a break), where they are
   * known: the painter gives them, which a snap in space needs.
   */
  readonly positions?: readonly (SketchPosition | null)[];
}

/** The middle of a line on the screen. */
export interface ScreenMidpoint {
  readonly line: NameId;
  /** The turn on which it is drawn, as for `ScreenSketchPoint`. */
  readonly turn: number;
  readonly screen: ScreenPoint;
  readonly position: SketchPosition;
}

/**
 * A point the kernel offers to snap to: `screen` where the pointer finds it (where the curve it belongs to has it, for
 * a curve off the plane above or below its image), `position` where it snaps to in the plane.
 */
export interface ScreenSnapPoint {
  readonly offered: Revived<SnapKindView>;
  /**
   * The turn of the flat of a Surface Sketch it is offered on: the curves it names are seen on this turn (the second
   * curve of a crossing on this turn plus the turn of the crossing); 0 in every other sketch.
   */
  readonly turn: number;
  readonly screen: ScreenPoint;
  /** Where the curve it belongs to has it, off the plane for one off the plane (see `SnapPointView`). */
  readonly seen: SketchPosition;
  readonly position: SketchPosition;
}

/** A rectangle on the screen, CSS pixels. */
export interface ScreenBox {
  readonly left: number;
  readonly top: number;
  readonly right: number;
  readonly bottom: number;
}

/** The label of a constraint on the screen; a relation has a badge at each place it holds. */
export interface ScreenLabel {
  readonly constraint: NameId;
  readonly box: ScreenBox;
}

/** The marker of an instance of the pattern whose page is open. */
export interface ScreenMarker {
  readonly index: Revived<InstanceIndex>;
  readonly screen: ScreenPoint;
}

/** The origin's mark on the screen: its axes, which hit the origin also where a point lies on it. */
export interface ScreenOrigin {
  readonly name: NameId;
  readonly screen: ScreenPoint;
  /** The ends of its axes as drawn. */
  readonly ends: readonly ScreenPoint[];
}

/**
 * The sketch as drawn in the last frame. The entries of the main turn of a Surface Sketch come before those of its other
 * turns, so that where a copy lies on an object, the object is found as itself (the searches take the first entry at
 * equal distance).
 */
export interface ScreenIndex {
  readonly points: readonly ScreenSketchPoint[];
  readonly curves: readonly ScreenCurve[];
  readonly midpoints: readonly ScreenMidpoint[];
  /** The points the kernel offers to snap to. */
  readonly snapPoints: readonly ScreenSnapPoint[];
  readonly labels: readonly ScreenLabel[];
  readonly markers: readonly ScreenMarker[];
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
  markers: [],
  origin: null,
};

/**
 * The curve nearest to a screen point within a distance, as drawn on its turn, with the nearest point on it, on the
 * screen and in the sketch's coordinates where the curve's positions are known; the first at equal distance.
 *
 * # Cost
 * O(segments of all curves).
 */
export function nearestCurve(
  index: ScreenIndex,
  at: ScreenPoint,
  within: number,
): { readonly curve: ScreenCurve; readonly point: ScreenPoint; readonly position: SketchPosition | null } | null {
  let best: { curve: ScreenCurve; point: ScreenPoint; position: SketchPosition | null; distance: number } | null = null;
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
        const [p, q] = [curve.positions?.[i - 1], curve.positions?.[i]];
        // The view projects in parallel, so the point a fraction along a segment on the screen is that fraction along
        // it in space.
        const position: SketchPosition | null =
          p && q ? [p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]), p[2] + t * (q[2] - p[2])] : null;
        best = { curve, point, position, distance };
      }
    }
  }
  return best && { curve: best.curve, point: best.point, position: best.position };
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

/**
 * The point halfway along a path as drawn, whose breaks (none) are no part of it; none for a path without a segment.
 *
 * # Cost
 * O(points).
 */
export function middleOfPath(path: readonly (ScreenPoint | null)[]): ScreenPoint | null {
  const segments = path.flatMap((end, i) => {
    const start = i === 0 ? null : (path[i - 1] ?? null);
    return start && end ? [{ start, end, length: screenDistance(start, end) }] : [];
  });
  let left = segments.reduce((sum, { length }) => sum + length, 0) / 2;
  for (const { start, end, length } of segments) {
    if (left <= length) {
      const t = length === 0 ? 0 : left / length;
      return { x: start.x + t * (end.x - start.x), y: start.y + t * (end.y - start.y) };
    }
    left -= length;
  }
  return segments.at(-1)?.end ?? null;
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
