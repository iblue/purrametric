// The frames the tools hand to the kernel for the planes and axes of their parameters: the base planes as the kernel
// reported them (offset along their normals), the axes of the world, and the frame with the normal turned the other way
// for the side of a plane a tool keeps. A frame is a plane through its origin with the normal z.
import type { BasePlane, BasePlaneView, FrameView, Revived } from '@purrametric/protocol';

/** A frame as the kernel's operations take it. */
export type Frame = Revived<FrameView>;

/** The axes of the world a tool can name. */
export type WorldAxis = 'x' | 'y' | 'z';

/** The axes of the world in the order of their names. */
export const WORLD_AXES: readonly WorldAxis[] = ['x', 'y', 'z'];

/** The direction of each axis of the world. */
export const AXIS_DIRECTIONS: Readonly<Record<WorldAxis, readonly [number, number, number]>> = {
  x: [1, 0, 0],
  y: [0, 1, 0],
  z: [0, 0, 1],
};

/**
 * The right-handed frame at the origin of the world whose z axis is an axis of the world and whose x axis is the next
 * axis of the world in the cyclic order x, y, z (for the z axis: the x axis of the world), the axis and the first
 * bounding half-plane of a radial symmetry.
 */
export const WORLD_AXIS_FRAMES: Readonly<Record<WorldAxis, Frame>> = {
  x: { origin: [0, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] },
  y: { origin: [0, 0, 0], x: [0, 0, 1], y: [1, 0, 0], z: [0, 1, 0] },
  z: { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] },
};

/**
 * The frame of a base plane with its origin moved along its normal by `offset` mm; none if the kernel reported no such
 * plane (before the session is ready).
 *
 * # Preconditions
 * `offset` is finite.
 */
export function planeFrame(planes: readonly Revived<BasePlaneView>[], plane: BasePlane, offset: number): Frame | null {
  const found = planes.find((candidate) => candidate.plane === plane);
  if (found === undefined) {
    return null;
  }
  const { frame } = found;
  return {
    ...frame,
    origin: [
      frame.origin[0] + frame.z[0] * offset,
      frame.origin[1] + frame.z[1] * offset,
      frame.origin[2] + frame.z[2] * offset,
    ],
  };
}

/** The vector pointing the other way. */
function negated(v: readonly [number, number, number]): [number, number, number] {
  return [-v[0], -v[1], -v[2]];
}

/**
 * The frame with its normal turned the other way, the plane the same: the y axis is turned with it, so that the frame
 * stays right-handed.
 */
export function flippedFrame(frame: Frame): Frame {
  return { origin: frame.origin, x: frame.x, y: negated(frame.y), z: negated(frame.z) };
}
