// The mapping of the changes of a flat onto the ramp of the strain tint: where a value lies between "no change" and the
// largest change, which the shader mirrors and the UI's legend uses.
import type { StrainQuantity } from '../api';

/** The number of each quantity of the strain tint in the shader. */
export const STRAIN_QUANTITIES: Readonly<Record<StrainQuantity, number>> = { length: 0, angle: 1 };

/**
 * The least `largest` the mapping divides by, against a division by zero: far below any change a flat makes, so that a
 * change shows fully only where it is at least as large as the largest.
 */
export const STRAIN_LEAST_LARGEST = 1e-30;

/**
 * Where a change lies on the ramp of the strain tint, in [0, 1] from no change to `largest` and beyond: the size of the
 * change over `largest`, as the shader colours it. The sign of a change does not matter.
 *
 * # Preconditions
 * `largest` is finite and not negative.
 */
export function strainPosition(change: number, largest: number): number {
  return Math.min(1, Math.abs(change) / Math.max(largest, STRAIN_LEAST_LARGEST));
}
