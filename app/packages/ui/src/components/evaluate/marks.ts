// Helpers for the marks the Evaluate tools draw on the model: the size of the view in world units (for marks of a size
// on the screen, as the teeth of a comb), and points of the kernel's buffers.
import type { Vec3, Viewer } from '@purrametric/viewer/api';
import { useEffect, useState } from 'react';

/**
 * The size of a CSS pixel on the model in world units, as the viewer reports it while the view zooms; none before the
 * viewer measured it.
 */
export function usePixelSize(viewer: Viewer | null): number | null {
  const [pixel, setPixel] = useState<number | null>(null);
  useEffect(() => (viewer === null ? undefined : viewer.onPixelSize(setPixel)), [viewer]);
  return pixel;
}

/**
 * The point at `index` of a buffer of points, `x, y, z` each.
 *
 * # Preconditions
 * `index` < `buffer.length / 3`.
 */
export function pointAt(buffer: Float32Array, index: number): Vec3 {
  const at = index * 3;
  const x = buffer[at];
  const y = buffer[at + 1];
  const z = buffer[at + 2];
  if (x === undefined || y === undefined || z === undefined) {
    throw new Error(`point ${index} lies beyond the ${buffer.length / 3} points of the buffer`);
  }
  return [x, y, z];
}

/** `a + s·d`. */
export function along(a: Vec3, d: Vec3, s: number): Vec3 {
  return [a[0] + d[0] * s, a[1] + d[1] * s, a[2] + d[2] * s];
}

/** The points of a buffer of points, `x, y, z` each, in their order. */
export function pointsOf(buffer: Float32Array): Vec3[] {
  return Array.from({ length: Math.floor(buffer.length / 3) }, (_, index) => pointAt(buffer, index));
}
