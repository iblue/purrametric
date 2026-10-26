// Unit quaternions for the camera's orientation: composing rotations, rotating vectors and interpolating between
// orientations.
import type { Vec3 } from '../api';
import { add, cross, dot, normalize, scale, sub } from './vec3';

/** A quaternion `x, y, z, w` (vector part first). Rotations are unit quaternions. */
export type Quat = readonly [number, number, number, number];

/**
 * Above this cosine of the angle between two orientations, `slerp` interpolates linearly: the angle is below about two
 * degrees, where the linear and the spherical path differ by less than float precision after normalizing, while
 * `sin θ` in the spherical formula would lose digits.
 */
const SLERP_LINEAR_COSINE = 0.9995;

/**
 * The rotation by `angle` radians about `axis`, counterclockwise seen from its tip.
 *
 * # Preconditions
 * `axis` is not zero.
 */
export function fromAxisAngle(axis: Vec3, angle: number): Quat {
  const n = normalize(axis);
  const s = Math.sin(angle / 2);
  return [n[0] * s, n[1] * s, n[2] * s, Math.cos(angle / 2)];
}

/** The rotation `a` after `b`. */
export function multiply(a: Quat, b: Quat): Quat {
  return [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
}

/**
 * `q` scaled to unit length.
 *
 * # Preconditions
 * `q` is not zero.
 */
export function normalizeQuat(q: Quat): Quat {
  const l = Math.hypot(q[0], q[1], q[2], q[3]);
  return [q[0] / l, q[1] / l, q[2] / l, q[3] / l];
}

/** `v` rotated by the unit quaternion `q`. */
export function rotate(q: Quat, v: Vec3): Vec3 {
  const u: Vec3 = [q[0], q[1], q[2]];
  const t = scale(cross(u, v), 2);
  return add(add(v, scale(t, q[3])), cross(u, t));
}

/** The orientation at `t` on the shortest arc from `a` (t = 0) to `b` (t = 1). Both are unit quaternions. */
export function slerp(a: Quat, b: Quat, t: number): Quat {
  let cosine = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  // q and −q are the same rotation: take the one on the shorter arc.
  const sign = cosine < 0 ? -1 : 1;
  cosine *= sign;
  const end: Quat = [b[0] * sign, b[1] * sign, b[2] * sign, b[3] * sign];
  if (cosine > SLERP_LINEAR_COSINE) {
    return normalizeQuat([
      a[0] + (end[0] - a[0]) * t,
      a[1] + (end[1] - a[1]) * t,
      a[2] + (end[2] - a[2]) * t,
      a[3] + (end[3] - a[3]) * t,
    ]);
  }
  const angle = Math.acos(cosine);
  const sine = Math.sin(angle);
  const wa = Math.sin((1 - t) * angle) / sine;
  const wb = Math.sin(t * angle) / sine;
  return [a[0] * wa + end[0] * wb, a[1] * wa + end[1] * wb, a[2] * wa + end[2] * wb, a[3] * wa + end[3] * wb];
}

/**
 * The rotation that maps the world axes to the columns `x`, `y`, `z`.
 *
 * # Preconditions
 * `x`, `y`, `z` are orthonormal and right-handed.
 */
export function fromBasis(x: Vec3, y: Vec3, z: Vec3): Quat {
  const [m00, m10, m20] = x;
  const [m01, m11, m21] = y;
  const [m02, m12, m22] = z;
  const trace = m00 + m11 + m22;
  // The largest of w, x, y, z is computed from the diagonal first, the others from it: no division by a small number.
  if (trace > 0) {
    const s = Math.sqrt(trace + 1) * 2;
    return normalizeQuat([(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, s / 4]);
  }
  if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    return normalizeQuat([s / 4, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]);
  }
  if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    return normalizeQuat([(m01 + m10) / s, s / 4, (m12 + m21) / s, (m02 - m20) / s]);
  }
  const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
  return normalizeQuat([(m02 + m20) / s, (m12 + m21) / s, s / 4, (m10 - m01) / s]);
}

/**
 * The orientation of a camera that looks along `−back` with `up` as near to its vertical as possible.
 *
 * # Preconditions
 * `back` is not zero and `up` is not parallel to it.
 */
export function lookingAlong(back: Vec3, up: Vec3): Quat {
  const b = normalize(back);
  const u = normalize(sub(up, scale(b, dot(b, up))));
  return fromBasis(cross(u, b), u, b);
}
