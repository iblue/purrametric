// Axis-aligned bounding boxes in world coordinates: built from points, combined, and measured.
import type { Vec3 } from '../api';
import { element } from '../bug';
import { type Frame, frameToWorld } from './frame';
import { dot, length, lerp, sub } from './vec3';

/** An axis-aligned box. Invariant: `min[i] <= max[i]` on every axis; established by [`BoundsBuilder`]. */
export interface Bounds {
  readonly min: Vec3;
  readonly max: Vec3;
}

/** Collects points and boxes into the smallest box around all of them. */
export class BoundsBuilder {
  private minX = Infinity;
  private minY = Infinity;
  private minZ = Infinity;
  private maxX = -Infinity;
  private maxY = -Infinity;
  private maxZ = -Infinity;

  /** Adds one point. */
  addPoint(x: number, y: number, z: number): void {
    this.minX = Math.min(this.minX, x);
    this.minY = Math.min(this.minY, y);
    this.minZ = Math.min(this.minZ, z);
    this.maxX = Math.max(this.maxX, x);
    this.maxY = Math.max(this.maxY, y);
    this.maxZ = Math.max(this.maxZ, z);
  }

  /**
   * Adds the points of a packed `x, y, z` array.
   *
   * # Preconditions
   * The length is a multiple of three.
   *
   * # Cost
   * O(n) for n points, no allocation.
   */
  addPoints(values: ArrayLike<number>): void {
    for (let i = 0; i + 2 < values.length; i += 3) {
      this.addPoint(element(values, i), element(values, i + 1), element(values, i + 2));
    }
  }

  /** Adds a box, or nothing for none. */
  addBounds(bounds: Bounds | null): void {
    if (bounds !== null) {
      this.addPoint(bounds.min[0], bounds.min[1], bounds.min[2]);
      this.addPoint(bounds.max[0], bounds.max[1], bounds.max[2]);
    }
  }

  /** The box around everything added, or none if nothing was. */
  build(): Bounds | null {
    if (this.minX > this.maxX) {
      return null;
    }
    return { min: [this.minX, this.minY, this.minZ], max: [this.maxX, this.maxY, this.maxZ] };
  }
}

/** The box's centre. */
export function boundsCenter(bounds: Bounds): Vec3 {
  return lerp(bounds.min, bounds.max, 1 / 2);
}

/** The length of the box's diagonal. */
export function boundsDiagonal(bounds: Bounds): number {
  return length(sub(bounds.max, bounds.min));
}

/**
 * The box around the points of packed `x, y, z` arrays, e.g. the positions of meshes; none without a point.
 *
 * # Preconditions
 * The length of every array is a multiple of three.
 *
 * # Cost
 * O(n) for n points.
 */
export function pointsBounds(arrays: Iterable<ArrayLike<number>>): Bounds | null {
  const builder = new BoundsBuilder();
  for (const values of arrays) {
    builder.addPoints(values);
  }
  return builder.build();
}

/** The box around boxes that lie at poses; none without a box. It is around their corners, so it may reach beyond. */
export function placedBounds(boxes: Iterable<readonly [Bounds, Frame]>): Bounds | null {
  const builder = new BoundsBuilder();
  for (const [box, pose] of boxes) {
    for (const corner of boundsCorners(box)) {
      builder.addPoint(...frameToWorld(pose, corner));
    }
  }
  return builder.build();
}

/** The eight corners of the box. */
export function boundsCorners(bounds: Bounds): Vec3[] {
  const { min, max } = bounds;
  const corners: Vec3[] = [];
  for (const x of [min[0], max[0]]) {
    for (const y of [min[1], max[1]]) {
      for (const z of [min[2], max[2]]) {
        corners.push([x, y, z]);
      }
    }
  }
  return corners;
}

/**
 * The part of a direction the box reaches over: the least and the largest of `p · direction` over the points p of the
 * box, in millimetres from the world origin for a unit direction.
 */
export function boundsExtent(bounds: Bounds, direction: Vec3): { readonly min: number; readonly max: number } {
  const along = boundsCorners(bounds).map((corner) => dot(corner, direction));
  return { min: Math.min(...along), max: Math.max(...along) };
}

/** The largest absolute coordinate of any point of the box, its reach from the world origin along an axis. */
export function boundsReach(bounds: Bounds): number {
  return Math.max(...bounds.min.map(Math.abs), ...bounds.max.map(Math.abs));
}
