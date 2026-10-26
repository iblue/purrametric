// Violated preconditions and invariants: they are bugs, never states of the model, so they throw instead of being
// returned as results.

/** Thrown when a precondition or an invariant of the viewer is violated. */
export class ViewerBug extends Error {
  override readonly name = 'ViewerBug';
}

/**
 * Throws a [`ViewerBug`] unless `condition` holds.
 *
 * # Errors
 * Throws `ViewerBug` with `message` when `condition` is false.
 */
export function check(condition: boolean, message: string): asserts condition {
  if (!condition) {
    throw new ViewerBug(message);
  }
}

/**
 * The element `index` of an array, for indices that an invariant keeps in range (e.g. a triangle's corner index into
 * the points of its own mesh).
 *
 * # Preconditions
 * `0 <= index < values.length`.
 *
 * # Errors
 * Throws `ViewerBug` when the index is out of range.
 */
export function element(values: ArrayLike<number>, index: number): number {
  const value = values[index];
  if (value === undefined) {
    throw new ViewerBug(`index ${index} outside an array of ${values.length} elements`);
  }
  return value;
}
