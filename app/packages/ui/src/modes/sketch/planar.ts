// Vectors in the plane of the open sketch (its own coordinates x and y) and the angles between them, for laying out
// what the UI draws in the sketch (dimensions) and for choosing among what the kernel offers by where the pointer is.
// The UI computes no geometry of the model here, only drawing and pointing.
import type { SketchPosition } from '@purrametric/store';

/** A point or a direction in the sketch's plane. */
export type Planar = readonly [number, number];

/** The segments of an arc per full turn: smooth for arcs of a few hundred pixels. */
export const ARC_STEPS_PER_TURN = 64;

/**
 * Samples an arc by the angle swept from its start: the values of `at` for the angles 0 to `sweep` (signed, in radians)
 * in equal steps, [`ARC_STEPS_PER_TURN`] to a full turn but at least two, so that there are always the first and the
 * last segment of an arrow's head to read.
 *
 * # Cost
 * O(|sweep| / 2π · [`ARC_STEPS_PER_TURN`]) calls of `at`, one allocation.
 */
export function sampleArc<T>(sweep: number, at: (angle: number) => T): T[] {
  const steps = Math.max(2, Math.ceil((Math.abs(sweep) / (2 * Math.PI)) * ARC_STEPS_PER_TURN));
  return Array.from({ length: steps + 1 }, (_, i) => at((sweep * i) / steps));
}

/** The direction of the sketch's x axis. */
export const X_DIRECTION: Planar = [1, 0];

/** The direction of the sketch's y axis. */
export const Y_DIRECTION: Planar = [0, 1];

/** The sum of two vectors. */
export function add(a: Planar, b: Planar): Planar {
  return [a[0] + b[0], a[1] + b[1]];
}

/** The difference of two vectors, `a − b`. */
export function sub(a: Planar, b: Planar): Planar {
  return [a[0] - b[0], a[1] - b[1]];
}

/** A vector times a factor. */
export function scale(a: Planar, s: number): Planar {
  return [a[0] * s, a[1] * s];
}

/** The dot product. */
export function dot(a: Planar, b: Planar): number {
  return a[0] * b[0] + a[1] * b[1];
}

/** The cross product of two vectors of the plane: the z component of their cross product in space. */
export function cross(a: Planar, b: Planar): number {
  return a[0] * b[1] - a[1] * b[0];
}

/** The length of a vector. */
export function norm(a: Planar): number {
  return Math.hypot(a[0], a[1]);
}

/** The vector scaled to length 1, or `fallback` for the zero vector, which has no direction. */
export function unit(a: Planar, fallback: Planar): Planar {
  const length = norm(a);
  return length === 0 ? fallback : scale(a, 1 / length);
}

/** The vector turned by `angle` radians, counterclockwise if positive. */
export function rotate(a: Planar, angle: number): Planar {
  const cos = Math.cos(angle);
  const sin = Math.sin(angle);
  return [a[0] * cos - a[1] * sin, a[0] * sin + a[1] * cos];
}

/**
 * The signed angle in radians that turns the direction of `from` into that of `to`: in (−π, π], counterclockwise
 * positive.
 */
export function signedAngle(from: Planar, to: Planar): number {
  return Math.atan2(cross(from, to), dot(from, to));
}

/**
 * Whether the direction of `w` lies in the sector that starts at the direction `from` and turns by `sweep` radians
 * (counterclockwise if positive), its bounds included.
 *
 * # Preconditions
 * `|sweep| ≤ π`, as the sector of an angle between two lines is.
 */
export function inSector(w: Planar, from: Planar, sweep: number): boolean {
  const turned = signedAngle(from, w);
  return sweep >= 0 ? turned >= 0 && turned <= sweep : turned <= 0 && turned >= sweep;
}

/** A point of the plane as a position of the sketch. */
export function inSketch(p: Planar): SketchPosition {
  return [p[0], p[1], 0];
}

/** A position of the sketch as a point of its plane, the inverse of `inSketch`. */
export function onPlane(p: SketchPosition): Planar {
  return [p[0], p[1]];
}
