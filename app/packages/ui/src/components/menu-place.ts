// Where a menu stands in the window: at the place it opens from, moved back just as far as it must be to lie inside
// the window. Computed on the screen only, in CSS pixels.

/** The space kept between a menu and the edge of the window, in CSS pixels. */
export const MENU_MARGIN = 8;

/**
 * Where a menu of the size `size` that opens at `start` starts along one axis of a window of the extent `extent`: at
 * `start`, moved back so that it ends `MENU_MARGIN` before the far edge, but never closer than `MENU_MARGIN` to the near
 * edge. A menu larger than the window between the margins starts at the near margin (and scrolls, if it is limited to
 * the window).
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(1).
 */
export function placedWithin(start: number, size: number, extent: number): number {
  return Math.max(MENU_MARGIN, Math.min(start, extent - size - MENU_MARGIN));
}
