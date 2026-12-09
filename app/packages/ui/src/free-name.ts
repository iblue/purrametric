// The first name of a numbered series that is not taken: the name offered for a new document, a new component of an
// assembly or a new variable.

/**
 * The first of `nameOf(1)`, `nameOf(2)`, … that `taken` does not hold.
 *
 * # Preconditions
 * `nameOf` gives different names for different numbers, so that the search ends.
 *
 * # Cost
 * O(n) calls of `nameOf` and lookups for n names taken.
 */
export function firstFreeName(taken: ReadonlySet<string>, nameOf: (number: number) => string): string {
  let number = 1;
  while (taken.has(nameOf(number))) {
    number += 1;
  }
  return nameOf(number);
}
