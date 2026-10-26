// Arithmetic of 3D vectors as immutable tuples. Each operation allocates its result; inner loops over mesh data work on
// the typed arrays directly instead.
import type { Vec3 } from '../api';
import { element } from '../bug';

/** The zero vector. */
export const ZERO: Vec3 = [0, 0, 0];

/** The unit vectors of the world axes. */
export const X_AXIS: Vec3 = [1, 0, 0];
export const Y_AXIS: Vec3 = [0, 1, 0];
export const Z_AXIS: Vec3 = [0, 0, 1];

/** a + b. */
export function add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

/** a − b. */
export function sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

/** a · s. */
export function scale(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

/** a + b · s. */
export function addScaled(a: Vec3, b: Vec3, s: number): Vec3 {
  return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
}

/** The point at `t` between a (t = 0) and b (t = 1). */
export function lerp(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}

/** The dot product. */
export function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/** The cross product a × b. */
export function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** The Euclidean length. */
export function length(a: Vec3): number {
  return Math.hypot(a[0], a[1], a[2]);
}

/**
 * The unit vector along `a`.
 *
 * # Preconditions
 * `a` is not the zero vector.
 */
export function normalize(a: Vec3): Vec3 {
  return scale(a, 1 / length(a));
}

/**
 * The point `index` of a packed `x, y, z` array.
 *
 * # Preconditions
 * The array holds at least `index + 1` points.
 */
export function pointAt(values: ArrayLike<number>, index: number): Vec3 {
  const base = index * 3;
  return [element(values, base), element(values, base + 1), element(values, base + 2)];
}
