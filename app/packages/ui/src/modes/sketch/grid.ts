// The grid of the sketch: which spacing it has at a zoom, and which of its lines lie in a part of the plane. Purely a
// help for the eye and the pointer: a position on it makes no relation.
import type { SketchPosition } from '@purrametric/store';

/** The least distance between lines of the grid on the screen, in CSS pixels: closer, they become a grey area. */
export const GRID_MIN_PX = 12;

/** The multiples of a power of ten a spacing may be, as on a ruler. */
const GRID_MULTIPLES: readonly number[] = [1, 2, 5];

/**
 * The most lines of the grid to draw along one axis: a screen of 4K at the least spacing has about 320, so that more
 * means a view nearly along the plane, in which a grid shows nothing anyway.
 */
export const MAX_GRID_LINES = 400;

/** A part of the sketch's plane. */
export interface PlaneBounds {
  readonly minX: number;
  readonly maxX: number;
  readonly minY: number;
  readonly maxY: number;
}

/**
 * The spacing of the grid at a zoom: the smallest 1, 2 or 5 times a power of ten of millimetres that keeps its lines
 * at least `GRID_MIN_PX` apart.
 *
 * # Preconditions
 * `pixel` is the size of one CSS pixel in millimetres, positive and finite.
 *
 * # Cost
 * O(1).
 */
export function gridStep(pixel: number): number {
  const least = GRID_MIN_PX * pixel;
  const power = 10 ** Math.floor(Math.log10(least));
  for (const multiple of GRID_MULTIPLES) {
    if (multiple * power >= least) {
      return multiple * power;
    }
  }
  return 10 * power;
}

/**
 * The position of the grid nearest to a position.
 *
 * # Preconditions
 * `step` is positive.
 *
 * # Cost
 * O(1).
 */
export function nearestOnGrid(position: SketchPosition, step: number): SketchPosition {
  return [Math.round(position[0] / step) * step, Math.round(position[1] / step) * step, 0];
}

/**
 * The positions of the lines of the grid in a range, or none if there are more than `MAX_GRID_LINES`.
 *
 * # Preconditions
 * `step` is positive and `min` ≤ `max`.
 *
 * # Cost
 * O(lines); the list is allocated.
 */
export function gridLines(min: number, max: number, step: number): readonly number[] | null {
  const first = Math.ceil(min / step);
  const last = Math.floor(max / step);
  const count = last - first + 1;
  if (count > MAX_GRID_LINES) {
    return null;
  }
  return Array.from({ length: Math.max(count, 0) }, (_, i) => (first + i) * step);
}
