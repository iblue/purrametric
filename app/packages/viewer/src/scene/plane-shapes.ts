// The planes as the view draws and picks them: the base planes and the construction planes, each a square, sized to the
// model. A base plane lies around the origin; a construction plane around the objects it is made of, where the kernel
// says so, and is large enough to hold them.
import type { BasePlane, BasePlaneView, FrameView, NameId, PlaneDisplay, Revived } from '@purrametric/protocol';

import type { Vec3 } from '../api';
import type { Bounds } from '../math/bounds';
import { boundsDiagonal, boundsReach } from '../math/bounds';
import { frameToWorld } from '../math/frame';

/**
 * Whose plane a shape draws: a base plane, which is a value of the kernel, or a construction plane, named by its plane
 * feature.
 */
export type PlaneOwner =
  { readonly kind: 'basePlane'; readonly plane: BasePlane } | { readonly kind: 'plane'; readonly name: NameId };

/**
 * A plane drawn as a square of half side `halfSize` (millimetres) around its frame's origin, in the plane z = 0. The
 * origin is the middle of the square, not where a sketch on the plane has its origin.
 */
export interface PlaneShape {
  readonly owner: PlaneOwner;
  readonly frame: Revived<FrameView>;
  readonly halfSize: number;
}

/**
 * The half side of the planes without a model, in millimetres: room for a first sketch of a hand-sized part. Base
 * planes and construction planes share it and the sizes below, so that they read as the same kind of object.
 */
export const EMPTY_PLANE_HALF_SIZE = 60;

/** The least half side of the planes, in millimetres, so that they stay visible beside a small model. */
export const MIN_PLANE_HALF_SIZE = 40;

/**
 * The half side of the planes as a share of the model's reach from the origin: the planes frame the model's middle
 * without covering all of it.
 */
export const PLANE_REACH_SHARE = 0.65;

/**
 * The half side of a plane drawn around its objects as a multiple of how far they reach from its middle, so that the
 * square stands out beyond them and can be picked beside them.
 */
export const PLANE_OBJECTS_SHARE = 1.2;

/** The half side of the planes for a model with the given faces' box, or none. */
export function planeHalfSize(faceBounds: Bounds | null): number {
  if (faceBounds === null) {
    return EMPTY_PLANE_HALF_SIZE;
  }
  return Math.max(MIN_PLANE_HALF_SIZE, PLANE_REACH_SHARE * boundsReach(faceBounds));
}

/** The shape of a base plane. */
export function basePlaneShape(view: Revived<BasePlaneView>, halfSize: number): PlaneShape {
  return { owner: { kind: 'basePlane', plane: view.plane }, frame: view.frame, halfSize };
}

/**
 * The half side of a construction plane drawn around objects that reach `reach` millimetres from its middle, in a model
 * with the given faces' box, or none: the share of the base planes, but of the model's reach from its own middle, as
 * the plane lies at the model wherever that is; at least enough to hold the objects.
 */
export function placedPlaneHalfSize(faceBounds: Bounds | null, reach: number): number {
  const size = faceBounds === null ? EMPTY_PLANE_HALF_SIZE : PLANE_REACH_SHARE * (boundsDiagonal(faceBounds) / 2);
  return Math.max(MIN_PLANE_HALF_SIZE, size, PLANE_OBJECTS_SHARE * reach);
}

/**
 * The shape of a construction plane of a model view, in a model with the given faces' box, or none: around its objects
 * (see `placedPlaneHalfSize`), or as a base plane of its frame with the half side `halfSize` where it has no place.
 */
export function constructionPlaneShape(
  display: Revived<PlaneDisplay>,
  halfSize: number,
  faceBounds: Bounds | null = null,
): PlaneShape {
  const { name, frame, place } = display;
  const owner = { kind: 'plane', name } as const;
  return place === undefined
    ? { owner, frame, halfSize }
    : { owner, frame: { ...frame, origin: place.centre }, halfSize: placedPlaneHalfSize(faceBounds, place.reach) };
}

/** The corners of a plane's square in world coordinates, counterclockwise seen from its normal. */
export function planeCorners(shape: PlaneShape): readonly [Vec3, Vec3, Vec3, Vec3] {
  const h = shape.halfSize;
  const { frame } = shape;
  return [
    frameToWorld(frame, [-h, -h, 0]),
    frameToWorld(frame, [h, -h, 0]),
    frameToWorld(frame, [h, h, 0]),
    frameToWorld(frame, [-h, h, 0]),
  ];
}
