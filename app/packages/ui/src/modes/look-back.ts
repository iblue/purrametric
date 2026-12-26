// The key that shows the shape before the change while it is held, one for every mode that shapes: B, for before.

/** The key that shows the shape before while it is held. */
export const LOOK_BACK_KEY = 'b';

/**
 * Whether a key is that of `LOOK_BACK_KEY`, whatever Shift makes of it.
 *
 * # Preconditions
 * None.
 */
export function looksBack(key: string): boolean {
  return key.toLowerCase() === LOOK_BACK_KEY;
}
