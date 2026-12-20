// Rays and what they hit: planes, triangles of a mesh, boxes; and the nearest point of a screen segment. The picking
// runs these in its inner loops, so the functions on mesh data read the typed arrays directly and allocate nothing.
import type { Vec3 } from '../api';
import { element } from '../bug';
import type { Bounds } from './bounds';
import { addScaled, dot, sub } from './vec3';

/** A ray. Invariant: `direction` has unit length, so the parameter of a hit is its distance from `origin`. */
export interface Ray {
  readonly origin: Vec3;
  readonly direction: Vec3;
}

/**
 * Below this absolute cosine between a ray and a plane's normal the plane counts as parallel to the ray: the hit would
 * lie more than a billion times the ray origin's distance from the plane away, far beyond any view.
 */
const PARALLEL_COSINE = 1e-9;

/**
 * Below this determinant (mm², the area spanned by the triangle's sides across the ray) a triangle counts as seen edge
 * on. Tessellations make no triangle that small; the bound only keeps the division finite.
 */
const EDGE_ON_DETERMINANT = 1e-12;

/**
 * How far outside a triangle (in barycentric coordinates) a hit still counts: a ray through the side two triangles
 * share hits at least one of them despite rounding.
 */
const BARYCENTRIC_SLACK = 1e-9;

/**
 * The margin of the boxes around meshes, in millimetres: rounding never culls a hit on a box's side. It covers the
 * rounding of a ray's entry into the box; how far beyond its sides a triangle is hit adds [`hitSlack`].
 */
export const BOX_MARGIN = 1e-6;

/**
 * How far outside a triangle whose sides are at most `size` long [`rayTriangle`] still finds a hit, across the ray: by
 * [`BARYCENTRIC_SLACK`] of each of the two sides its coordinates count along.
 */
export function hitSlack(size: number): number {
  return 2 * BARYCENTRIC_SLACK * size;
}

/** The point at distance `t` along the ray. */
export function pointOnRay(ray: Ray, t: number): Vec3 {
  return addScaled(ray.origin, ray.direction, t);
}

/**
 * The parameter where the ray meets the plane through `origin` with normal `normal`, or none if the ray is parallel to
 * it. The parameter may be negative (the plane behind the ray's origin).
 *
 * # Preconditions
 * `normal` has unit length.
 */
export function rayPlane(ray: Ray, origin: Vec3, normal: Vec3): number | null {
  const cosine = dot(ray.direction, normal);
  if (Math.abs(cosine) < PARALLEL_COSINE) {
    return null;
  }
  return dot(sub(origin, ray.origin), normal) / cosine;
}

/**
 * The parameter s of the point origin + s · direction of a straight line that lies nearest to the ray, or none if the
 * line runs parallel to the ray (within [`PARALLEL_COSINE`] of the sine of their angle), where every point of it is
 * equally near.
 *
 * # Preconditions
 * `direction` has unit length.
 */
export function rayLine(ray: Ray, origin: Vec3, direction: Vec3): number | null {
  // The point of the line nearest the ray: minimize |o + s·d − (r + t·u)|² over s and t, with |d| = |u| = 1.
  const along = dot(direction, ray.direction);
  const across = 1 - along * along;
  if (across < PARALLEL_COSINE) {
    return null;
  }
  const w = sub(origin, ray.origin);
  return (along * dot(w, ray.direction) - dot(w, direction)) / across;
}

/**
 * The parameter where the ray meets the triangle with the corners `a`, `b`, `c` (point indices into the packed
 * `x, y, z` array `positions`), or none if it misses or the triangle lies behind the origin. Both sides of the triangle
 * count (Möller–Trumbore).
 *
 * # Preconditions
 * The indices lie within `positions`.
 *
 * # Cost
 * About 40 floating-point operations, no allocation.
 */
export function rayTriangle(ray: Ray, positions: ArrayLike<number>, a: number, b: number, c: number): number | null {
  const ax = element(positions, a * 3);
  const ay = element(positions, a * 3 + 1);
  const az = element(positions, a * 3 + 2);
  const e1x = element(positions, b * 3) - ax;
  const e1y = element(positions, b * 3 + 1) - ay;
  const e1z = element(positions, b * 3 + 2) - az;
  const e2x = element(positions, c * 3) - ax;
  const e2y = element(positions, c * 3 + 1) - ay;
  const e2z = element(positions, c * 3 + 2) - az;
  const [dx, dy, dz] = ray.direction;
  // p = d × e2
  const px = dy * e2z - dz * e2y;
  const py = dz * e2x - dx * e2z;
  const pz = dx * e2y - dy * e2x;
  const determinant = e1x * px + e1y * py + e1z * pz;
  if (Math.abs(determinant) < EDGE_ON_DETERMINANT) {
    return null;
  }
  const inverse = 1 / determinant;
  const sx = ray.origin[0] - ax;
  const sy = ray.origin[1] - ay;
  const sz = ray.origin[2] - az;
  const u = (sx * px + sy * py + sz * pz) * inverse;
  if (u < -BARYCENTRIC_SLACK || u > 1 + BARYCENTRIC_SLACK) {
    return null;
  }
  // q = s × e1
  const qx = sy * e1z - sz * e1y;
  const qy = sz * e1x - sx * e1z;
  const qz = sx * e1y - sy * e1x;
  const v = (dx * qx + dy * qy + dz * qz) * inverse;
  if (v < -BARYCENTRIC_SLACK || u + v > 1 + BARYCENTRIC_SLACK) {
    return null;
  }
  const t = (e2x * qx + e2y * qy + e2z * qz) * inverse;
  return t > 0 ? t : null;
}

/**
 * Whether the triangle of the points `a`, `b`, `c` of `positions` turns its back to the ray: its normal by the order of
 * its corners (counter-clockwise seen from its front) points along the ray's direction, so that the ray meets its back.
 *
 * # Preconditions
 * The indices lie within `positions`.
 *
 * # Cost
 * About 20 floating-point operations, no allocation.
 */
export function facesAway(ray: Ray, positions: ArrayLike<number>, a: number, b: number, c: number): boolean {
  const ax = element(positions, a * 3);
  const ay = element(positions, a * 3 + 1);
  const az = element(positions, a * 3 + 2);
  const e1x = element(positions, b * 3) - ax;
  const e1y = element(positions, b * 3 + 1) - ay;
  const e1z = element(positions, b * 3 + 2) - az;
  const e2x = element(positions, c * 3) - ax;
  const e2y = element(positions, c * 3 + 1) - ay;
  const e2z = element(positions, c * 3 + 2) - az;
  const [dx, dy, dz] = ray.direction;
  // (e1 × e2) · d
  return (e1y * e2z - e1z * e2y) * dx + (e1z * e2x - e1x * e2z) * dy + (e1x * e2y - e1y * e2x) * dz > 0;
}

/**
 * Where the ray enters the box grown by `margin` on every side (slab test), as the parameter along the ray: negative
 * for a ray that starts inside, infinity for one that misses the box or has it behind it. The lower corner of the box
 * is the three numbers of `lows` from `low` on, the upper one those of `highs` from `high` on, so that boxes packed in
 * one array are read where they lie.
 *
 * # Preconditions
 * Both arrays hold three numbers from there on.
 *
 * # Cost
 * Constant, no allocation.
 */
export function rayEntersBox(
  ray: Ray,
  lows: ArrayLike<number>,
  low: number,
  highs: ArrayLike<number>,
  high: number,
  margin: number,
): number {
  let near = -Infinity;
  let far = Infinity;
  for (let axis = 0; axis < 3; axis++) {
    const o = element(ray.origin, axis);
    const d = element(ray.direction, axis);
    const lo = element(lows, low + axis) - margin;
    const hi = element(highs, high + axis) + margin;
    if (d === 0) {
      if (o < lo || o > hi) {
        return Infinity;
      }
      continue;
    }
    const t1 = (lo - o) / d;
    const t2 = (hi - o) / d;
    near = Math.max(near, Math.min(t1, t2));
    far = Math.min(far, Math.max(t1, t2));
  }
  return near <= far && far >= 0 ? near : Infinity;
}

/**
 * Whether the ray passes through the box grown by `margin` on every side. A ray that starts inside counts.
 *
 * # Cost
 * Constant, no allocation.
 */
export function rayHitsBox(ray: Ray, bounds: Bounds, margin: number): boolean {
  return rayEntersBox(ray, bounds.min, 0, bounds.max, 0, margin) < Infinity;
}
