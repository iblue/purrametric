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
 * The item whose position on the screen (`screenOf`, none where it has none, e.g. behind the camera) lies nearest to
 * `at` within `within` pixels and which `accept` takes, with its distance, or none. At equal distance the first item
 * wins. `accept` runs only for items within the radius, so it may be expensive.
 *
 * # Cost
 * O(items), one call of `screenOf` per item and one of `accept` per item within the radius.
 */
export function nearestOnScreen<T>(
  items: readonly T[],
  at: ScreenPoint,
  within: number,
  screenOf: (item: T) => ScreenPoint | null,
  accept: (item: T) => boolean = () => true,
): { readonly item: T; readonly distance: number } | null {
  let best: { readonly item: T; readonly distance: number } | null = null;
  for (const item of items) {
    const screen = screenOf(item);
    if (screen === null) {
      continue;
    }
    const distance = screenDistance(screen, at);
    if (distance <= within && (best === null || distance < best.distance) && accept(item)) {
      best = { item, distance };
    }
  }
  return best;
}
