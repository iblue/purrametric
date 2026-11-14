// The curvature maps' mapping of principal curvatures onto the ramp of a map: the value of a quantity and its position
// on the ramp over a range, which the shader mirrors and the UI's legend and tooltips use.
import type { CurvatureQuantity, ValueRange } from '../api';

/**
 * Below this curvature, in 1/mm, a region is flat and has no radius: a radius of a kilometre, far beyond any part, so
 * that the flat faces of a part (whose computed curvature is rounding) show as flat.
 */
export const CURVATURE_FLAT_LIMIT = 1e-6;

/** The number of each quantity of a curvature map in the shader. */
export const CURVATURE_QUANTITIES: Readonly<Record<CurvatureQuantity, number>> = {
  gaussian: 0,
  mean: 1,
  max: 2,
  min: 3,
  radius: 4,
};

/**
 * The value of a quantity of a curvature map from the principal curvatures k1 ≥ k2 (1/mm): the Gaussian curvature
 * k1·k2 (1/mm²), the mean curvature, k1, k2, or the smallest radius 1/max(|k1|, |k2|) in mm, infinite where the region
 * is flat (below [`CURVATURE_FLAT_LIMIT`]).
 */
export function curvatureValue(k1: number, k2: number, quantity: CurvatureQuantity): number {
  switch (quantity) {
    case 'gaussian':
      return k1 * k2;
    case 'mean':
      return (k1 + k2) / 2;
    case 'max':
      return k1;
    case 'min':
      return k2;
    case 'radius': {
      const k = Math.max(Math.abs(k1), Math.abs(k2));
      return k < CURVATURE_FLAT_LIMIT ? Number.POSITIVE_INFINITY : 1 / k;
    }
  }
}

/**
 * Where a value of a quantity lies on the ramp of a curvature map over `range`, in [0, 1] from the low end of
 * `CURVATURE_RAMP_CSS` to its high end, as the shader colours it; none for a flat region of the radius (an infinite
 * radius). A signed quantity whose range spans 0 puts 0 in the middle, each half scaled on its own; the radius runs
 * from small radii at the high end (red) to large ones at the low end (blue). With `bands`, the position snaps to the
 * middle of its band.
 *
 * # Preconditions
 * `range.min` < `range.max`; `bands` is 0 or a positive integer.
 */
export function curvaturePosition(
  value: number,
  quantity: CurvatureQuantity,
  range: ValueRange,
  bands = 0,
): number | null {
  const { min, max } = range;
  let t: number;
  if (quantity === 'radius') {
    if (!Number.isFinite(value)) {
      return null;
    }
    t = 1 - (value - min) / (max - min);
  } else if (min < 0 && max > 0) {
    t = value < 0 ? 0.5 - (0.5 * value) / min : 0.5 + (0.5 * value) / max;
  } else {
    t = (value - min) / (max - min);
  }
  t = Math.min(1, Math.max(0, t));
  return bands > 0 ? (Math.min(bands - 1, Math.floor(t * bands)) + 0.5) / bands : t;
}
