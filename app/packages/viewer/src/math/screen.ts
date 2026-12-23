// Computing with positions on the screen, in CSS pixels: differences, distances, the nearest point of a segment and the
// nearest of some positions. Nothing here knows the model; it is the arithmetic of hit tests against what is drawn.
import type { ScreenPoint } from '../api';

/**
 * The difference of two screen positions, `a − b`.
 *
 * # Preconditions
 * None.
 */
export function screenDelta(a: ScreenPoint, b: ScreenPoint): ScreenPoint {
  return { x: a.x - b.x, y: a.y - b.y };
}

/**
 * The length of a difference of screen positions.
 *
 * # Preconditions
 * None.
 */
export function screenLength(d: ScreenPoint): number {
  return Math.hypot(d.x, d.y);
}

/**
 * The distance of two screen positions.
 *
 * # Preconditions
 * None.
 */
export function screenDistance(a: ScreenPoint, b: ScreenPoint): number {
  return screenLength(screenDelta(a, b));
}

/**
 * The parameter in [0, 1] of the point of the screen segment from (ax, ay) to (bx, by) nearest to (px, py); 0 for a
 * segment of zero length.
 *
 * # Cost
 * Constant, no allocation.
 */
export function segmentParameter(px: number, py: number, ax: number, ay: number, bx: number, by: number): number {
  const abx = bx - ax;
  const aby = by - ay;
  const squared = abx * abx + aby * aby;
  if (squared === 0) {
    return 0;
  }
  return Math.min(1, Math.max(0, ((px - ax) * abx + (py - ay) * aby) / squared));
}

/**
 * The distance of a screen position from a segment, and the nearest point of the segment.
 *
 * # Cost
 * Constant, two allocations.
 */
export function nearestOnSegment(
  at: ScreenPoint,
  a: ScreenPoint,
  b: ScreenPoint,
): { readonly distance: number; readonly point: ScreenPoint } {
  const t = segmentParameter(at.x, at.y, a.x, a.y, b.x, b.y);
  const point = { x: a.x + t * (b.x - a.x), y: a.y + t * (b.y - a.y) };
  return { distance: screenDistance(at, point), point };
}

/**
 * How much farther from a screen position than the nearest an object may lie to be at the same place of the screen, in
 * CSS pixels: half a pixel, a difference nobody sees or aims at.
 */
export const SAME_PLACE_PX = 0.5;

/**
 * Of some candidates near a screen position, each with its distance from it, the nearest that `accept` takes. Of those
 * at the same place (see `SAME_PLACE_PX`), as objects that lie one behind the other are, the one in front: no other
 * that `accept` takes `covers` it; the nearest of those none covers. Without `covers` the first at equal distance.
 *
 * `accept` runs from the nearest on, only as far as the answer needs it, so it may be expensive.
 *
 * # Preconditions
 * `covers` is transitive and never holds both ways.
 *
 * # Cost
 * O(n log n) for n candidates.
 */
export function nearestCandidate<C extends { readonly distance: number }>(
  candidates: readonly C[],
  accept: (candidate: C) => boolean,
  covers: ((front: C, behind: C) => boolean) | null = null,
): C | null {
  let nearest: C | null = null;
  let front: C | null = null;
  for (const candidate of candidates.toSorted((a, b) => a.distance - b.distance)) {
    if (nearest === null || front === null) {
      if (accept(candidate)) {
        nearest = candidate;
        front = candidate;
      }
    } else if (covers === null || candidate.distance > nearest.distance + SAME_PLACE_PX) {
      break;
    } else if (covers(candidate, front) && accept(candidate)) {
      front = candidate;
    }
  }
  return front;
}

/**
 * The item whose position on the screen (`screenOf`, none where it has none, e.g. behind the camera) lies nearest to
 * `at` within `within` pixels and which `accept` takes, with its distance, or none; of items at the same place the one
 * in front, or the first without `covers` (see `nearestCandidate`). `accept` and `covers` are asked only of items within
 * the radius.
 *
 * # Cost
 * O(items), one call of `screenOf` per item, and that of `nearestCandidate` for the items within the radius.
 */
export function nearestOnScreen<T>(
  items: readonly T[],
  at: ScreenPoint,
  within: number,
  screenOf: (item: T) => ScreenPoint | null,
  accept: (item: T) => boolean = () => true,
  covers: ((front: T, behind: T) => boolean) | null = null,
): { readonly item: T; readonly distance: number } | null {
  const candidates: { readonly item: T; readonly distance: number }[] = [];
  for (const item of items) {
    const screen = screenOf(item);
    const distance = screen === null ? Infinity : screenDistance(screen, at);
    if (distance <= within) {
      candidates.push({ item, distance });
    }
  }
  return nearestCandidate(
    candidates,
    ({ item }) => accept(item),
    covers && ((front, behind) => covers(front.item, behind.item)),
  );
}
