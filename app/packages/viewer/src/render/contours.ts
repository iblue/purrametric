// The numbers of contour lines: which direction the heights run along in a view, over which heights the bands run,
// and the least rise of the surface a line needs, for the shader that draws them (`shaders/contours.ts`).
import type { ContourAnalysis, Vec3 } from '../api';
import { boundsExtent, boundsReach } from '../math/bounds';

/**
 * The relative spacing of single-precision numbers, in which the shaders hold the positions: a height is known to
 * about the largest coordinate times this.
 */
const SINGLE_PRECISION = 2 ** -23;

/**
 * How far the rounding of a height may move a line on the screen, in pixels: half a pixel, the most that still reads
 * as a smooth line.
 */
const LARGEST_JITTER = 0.5;

/** The numbers of contour lines in a view. */
export interface ContourMeasures {
  /** The unit direction along which the heights are measured, in world coordinates. */
  readonly axis: Vec3;
  /** The lowest and the highest height of the bands, from the height of the lines' offset. */
  readonly low: number;
  readonly high: number;
  /**
   * The least change of the height from one pixel to the next that draws a line, in millimetres: below it the rounding
   * of the positions, not the shape, would decide where the line runs.
   */
  readonly leastRise: number;
}

/**
 * The numbers of `analysis` as seen by a viewer in the direction `back` (from the model towards the viewer).
 *
 * # Preconditions
 * `back` has unit length, and so has the axis of the analysis (see `normalizedAnalysis`).
 */
export function contourMeasures(analysis: ContourAnalysis, back: Vec3): ContourMeasures {
  const axis = analysis.axis === 'view' ? back : analysis.axis;
  const extent = boundsExtent(analysis.bounds, axis);
  return {
    axis,
    low: extent.min - analysis.offset,
    high: extent.max - analysis.offset,
    leastRise: (boundsReach(analysis.bounds) * SINGLE_PRECISION) / LARGEST_JITTER,
  };
}
