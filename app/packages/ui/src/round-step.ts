// Round steps of a scale, as on a ruler: 1, 2 or 5 times a power of ten.

/** The multiples of a power of ten a step may be. */
const RULER_MULTIPLES: readonly number[] = [1, 2, 5];

/** The base of the powers. */
const TEN = 10;

/**
 * The smallest round step that is not below `least`.
 *
 * # Preconditions
 * `least` is positive and finite.
 *
 * # Cost
 * O(1).
 */
export function roundStep(least: number): number {
  const power = TEN ** Math.floor(Math.log10(least));
  for (const multiple of RULER_MULTIPLES) {
    if (multiple * power >= least) {
      return multiple * power;
    }
  }
  return TEN * power;
}
