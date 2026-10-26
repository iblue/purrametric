// Coordinate systems given as origin and unit axes in world coordinates: points from and into a frame's coordinates.
import type { FrameView, Revived } from '@purrametric/protocol';

import type { Vec3 } from '../api';
import { dot, sub } from './vec3';

/** A frame as the protocol sends it. Invariant (the kernel's): the axes are orthonormal and right-handed. */
export type Frame = Revived<FrameView>;

/** The world position of the point `p` given in the coordinates of `frame`. */
export function frameToWorld(frame: Frame, p: Vec3): Vec3 {
  const { origin: o, x, y, z } = frame;
  return [
    o[0] + x[0] * p[0] + y[0] * p[1] + z[0] * p[2],
    o[1] + x[1] * p[0] + y[1] * p[1] + z[1] * p[2],
    o[2] + x[2] * p[0] + y[2] * p[1] + z[2] * p[2],
  ];
}

/** The coordinates in `frame` of the world point `p`. */
export function worldToFrame(frame: Frame, p: Vec3): Vec3 {
  const d = sub(p, frame.origin);
  return [dot(d, frame.x), dot(d, frame.y), dot(d, frame.z)];
}
