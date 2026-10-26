// The base planes as the view draws and picks them: squares around the world origin, sized to the model.
import type { BasePlaneView, Revived } from '@purrametric/protocol';

import type { Vec3 } from '../api';
import type { Bounds } from '../math/bounds';
import { boundsReach } from '../math/bounds';
import { frameToWorld } from '../math/frame';

/** A base plane drawn as a square of half side `halfSize` (millimetres) around its frame's origin. */
export interface BasePlaneShape {
  readonly view: Revived<BasePlaneView>;
  readonly halfSize: number;
}

/** The half side of the base planes without a model, in millimetres: room for a first sketch of a hand-sized part. */
export const EMPTY_BASE_PLANE_HALF_SIZE = 60;

/** The least half side of the base planes, in millimetres, so that they stay visible beside a small model. */
export const MIN_BASE_PLANE_HALF_SIZE = 40;

/**
 * The half side of the base planes as a share of the model's reach from the origin: the planes frame the model's middle
 * without covering all of it.
 */
export const BASE_PLANE_REACH_SHARE = 0.65;

/** The half side of the base planes for a model with the given faces' box, or none. */
export function basePlaneHalfSize(faceBounds: Bounds | null): number {
  if (faceBounds === null) {
    return EMPTY_BASE_PLANE_HALF_SIZE;
  }
  return Math.max(MIN_BASE_PLANE_HALF_SIZE, BASE_PLANE_REACH_SHARE * boundsReach(faceBounds));
}

/** The corners of a base plane's square in world coordinates, counterclockwise seen from its normal. */
export function basePlaneCorners(shape: BasePlaneShape): readonly [Vec3, Vec3, Vec3, Vec3] {
  const h = shape.halfSize;
  const { frame } = shape.view;
  return [
    frameToWorld(frame, [-h, -h, 0]),
    frameToWorld(frame, [h, -h, 0]),
    frameToWorld(frame, [h, h, 0]),
    frameToWorld(frame, [-h, h, 0]),
  ];
}
