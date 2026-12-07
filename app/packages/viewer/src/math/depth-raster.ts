// A depth buffer on the CPU for a rectangle of the screen: triangles drawn into it, the nearest depth read at a pixel.
// It answers "is anything in front of this point?" for many points at once, which a ray per point cannot do for a
// surface of millions of triangles. The camera is orthographic, so the depth of a point of a triangle is linear in
// its screen position and the raster interpolates it exactly.
import type { ScreenRectangle } from '../api';
import { element } from '../bug';

/**
 * How far outside a triangle (in barycentric weights) the centre of a pixel still counts as inside: two triangles that
 * share a side leave no gap between them to rounding.
 */
const EDGE_SLACK = 1e-6;

/** Where in a pixel it is sampled: at its centre, half a pixel from its corner. */
const PIXEL_CENTRE = 0.5;

/** The depth of a pixel nothing was drawn into. */
export const NO_DEPTH = Number.NEGATIVE_INFINITY;

/**
 * The raster. Invariant: `depth` holds `width · height` values, row by row from the top left, each the nearest (largest)
 * depth drawn into the pixel or [`NO_DEPTH`]. Pixels are the unit squares of the screen in CSS pixels, sampled at
 * their centres.
 */
export class DepthRaster {
  readonly left: number;
  readonly top: number;
  readonly width: number;
  readonly height: number;
  private readonly depth: Float32Array;

  /**
   * Makes an empty raster over the pixels that the rectangle touches.
   *
   * # Cost
   * One allocation of four bytes per pixel.
   */
  constructor(rectangle: ScreenRectangle) {
    this.left = Math.floor(rectangle.left);
    this.top = Math.floor(rectangle.top);
    this.width = Math.max(0, Math.ceil(rectangle.right) - this.left);
    this.height = Math.max(0, Math.ceil(rectangle.bottom) - this.top);
    this.depth = new Float32Array(this.width * this.height).fill(NO_DEPTH);
  }

  /**
   * Draws a triangle given by the screen positions and depths of its corners (a larger depth is nearer to the viewer);
   * a pixel keeps the larger depth of everything drawn into it. A triangle without area draws nothing.
   *
   * # Cost
   * O(p) for the p pixels of the triangle's box that lie in the raster; no allocation.
   */
  addTriangle(
    ax: number,
    ay: number,
    az: number,
    bx: number,
    by: number,
    bz: number,
    cx: number,
    cy: number,
    cz: number,
  ): void {
    const area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
    if (area === 0) {
      return;
    }
    // The pixels whose centres lie in the triangle's box, within the raster.
    const first = Math.max(this.left, Math.ceil(Math.min(ax, bx, cx) - PIXEL_CENTRE));
    const last = Math.min(this.left + this.width - 1, Math.floor(Math.max(ax, bx, cx) - PIXEL_CENTRE));
    const top = Math.max(this.top, Math.ceil(Math.min(ay, by, cy) - PIXEL_CENTRE));
    const bottom = Math.min(this.top + this.height - 1, Math.floor(Math.max(ay, by, cy) - PIXEL_CENTRE));
    for (let py = top; py <= bottom; py++) {
      const y = py + PIXEL_CENTRE;
      for (let px = first; px <= last; px++) {
        const x = px + PIXEL_CENTRE;
        const wa = ((bx - x) * (cy - y) - (cx - x) * (by - y)) / area;
        const wb = ((cx - x) * (ay - y) - (ax - x) * (cy - y)) / area;
        const wc = 1 - wa - wb;
        if (wa < -EDGE_SLACK || wb < -EDGE_SLACK || wc < -EDGE_SLACK) {
          continue;
        }
        const at = (py - this.top) * this.width + (px - this.left);
        const depth = wa * az + wb * bz + wc * cz;
        if (depth > element(this.depth, at)) {
          this.depth[at] = depth;
        }
      }
    }
  }

  /**
   * The nearest depth drawn into the pixel under a screen position, or [`NO_DEPTH`] where nothing was drawn or the
   * position lies outside the raster.
   *
   * # Cost
   * Constant.
   */
  depthAt(x: number, y: number): number {
    const px = Math.floor(x) - this.left;
    const py = Math.floor(y) - this.top;
    if (px < 0 || py < 0 || px >= this.width || py >= this.height) {
      return NO_DEPTH;
    }
    return element(this.depth, py * this.width + px);
  }
}
