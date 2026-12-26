// The fine drag: while Shift is held during a drag, the drag follows a tenth of the way of the pointer. It is made of a
// second pointer that a drag computes with in place of the real one: it starts where the drag grabbed and goes the way
// of the real pointer, whole or a tenth of it. Because only the steps change, not the position reached, pressing or
// releasing Shift during a drag never makes it jump. Screen positions alone; it knows nothing of what is dragged, so that
// every drag of a handle in the 3D view can use it.
import type { ScreenPoint } from '@purrametric/viewer/api';

/** The share of the way of the pointer a fine drag follows: a tenth, one decimal place more than the coarse one. */
export const FINE_SHARE = 0.1;

/** The pointer a drag computes with (see `followFine`). */
export interface FinePointer {
  /**
   * Follows the pointer to `at` and returns where the drag has it: on from where it had it before by the step of the
   * pointer since the last call, whole, or `FINE_SHARE` of it if `fine`.
   */
  move(at: ScreenPoint, fine: boolean): ScreenPoint;
}

/**
 * The pointer of a drag that grabbed at `grab`. As long as no step of it is fine, it is where the real pointer is.
 *
 * # Parameters
 * - `grab`: where the drag begins, in the coordinates of the pointer events.
 *
 * # Preconditions
 * Every event of the drag is passed to `move` once, in order.
 */
export function followFine(grab: ScreenPoint): FinePointer {
  let real = grab;
  // Kept as the difference to the real pointer, so that a drag without a fine step ends exactly where the pointer does.
  let behind: ScreenPoint = { x: 0, y: 0 };
  return {
    move(at, fine) {
      if (fine) {
        const lost = 1 - FINE_SHARE;
        behind = { x: behind.x + (at.x - real.x) * lost, y: behind.y + (at.y - real.y) * lost };
      }
      real = at;
      return { x: at.x - behind.x, y: at.y - behind.y };
    },
  };
}
