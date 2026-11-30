// The geometry of a dimension as the kernel measured it, in the sketch's coordinates: the direction of a distance, the
// plane a dimension is drawn in and its label placed on, the turn about the normal of an angle and whether a direction
// lies in its sector. A planar sketch is the case in which every plane is the sketch's plane: the normals are +z and
// the view faces +z. The UI computes no geometry of the model here, only drawing and pointing.
import type { DimensionGeometryView, Revived } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { vec3 } from '@purrametric/viewer/api';

import { inSector, X_DIRECTION } from './planar';
import { planeAcross, type SketchPlane } from './space';

/** The geometry of a dimension, as the kernel sends it. */
export type DimensionGeometry = Revived<DimensionGeometryView>;

/** The geometry of a distance. */
export type LinearGeometry = Extract<DimensionGeometry, { type: 'linear' }>;

/** The unit x axis of the sketch, the direction of a distance between coinciding points. */
const X_AXIS: SketchPosition = [1, 0, 0];

/** The part of `v` across the unit vector `n`. */
export function across(v: SketchPosition, n: SketchPosition): SketchPosition {
  return vec3.addScaled(v, n, -vec3.dot(v, n));
}

/** `v` scaled to length 1, or `fallback` for the zero vector, which has no direction. */
export function unitOr(v: SketchPosition, fallback: SketchPosition): SketchPosition {
  const length = vec3.length(v);
  return length === 0 ? fallback : vec3.scale(v, 1 / length);
}

/** The unit direction a distance is measured along: its axis, else from a to b; x for coinciding points. */
export function linearDirection({ a, b, axis }: LinearGeometry): SketchPosition {
  return axis ?? unitOr(vec3.sub(b, a), X_AXIS);
}

/**
 * The unit direction across a distance in which its label lies when it is not placed: in the plane through its line
 * that faces the viewer (`facing`, towards the viewer), facing × direction; in a planar sketch, where `facing` is +z,
 * the direction turned a quarter counterclockwise. A distance that points at the viewer takes any direction across it.
 *
 * # Preconditions
 * `facing` has unit length.
 */
export function linearOffset(geometry: LinearGeometry, facing: SketchPosition): SketchPosition {
  const u = linearDirection(geometry);
  return unitOr(vec3.cross(facing, u), vec3.perpendicular(u));
}

/**
 * The plane a dimension is drawn in and its label placed on in a 3D sketch: a radius and an angle the plane across
 * their normal through the centre or the vertex; a distance the plane through its first point and along its direction
 * that faces the viewer most (its normal the part of `facing` across the direction), any one along it if it points at
 * the viewer. In a planar sketch, with `facing` +z, every one is the sketch's plane through the dimension.
 *
 * # Preconditions
 * `facing` has unit length.
 */
export function dimensionPlane(geometry: DimensionGeometry, facing: SketchPosition): SketchPlane {
  switch (geometry.type) {
    case 'linear': {
      const u = linearDirection(geometry);
      return { origin: geometry.a, x: u, y: linearOffset(geometry, facing) };
    }
    case 'radial':
      return planeAcross(geometry.center, geometry.normal);
    case 'angular':
      return planeAcross(geometry.vertex, geometry.normal);
  }
}

/**
 * The direction `v` turned about the unit `normal` by `angle` radians, counterclockwise seen from the normal if
 * positive.
 *
 * # Preconditions
 * `v` is perpendicular to `normal`.
 */
export function turnAbout(v: SketchPosition, normal: SketchPosition, angle: number): SketchPosition {
  return vec3.addScaled(vec3.scale(v, Math.cos(angle)), vec3.cross(normal, v), Math.sin(angle));
}

/**
 * Whether the part of `w` across the unit `normal` lies in the sector that starts at the unit direction `from` and
 * turns about the normal by `sweep` radians (counterclockwise seen from the normal if positive), its bounds included.
 *
 * # Preconditions
 * `from` is perpendicular to `normal`; `|sweep| ≤ π`, as the sector of an angle between two lines is.
 */
export function inSectorAbout(w: SketchPosition, from: SketchPosition, sweep: number, normal: SketchPosition): boolean {
  return inSector([vec3.dot(w, from), vec3.dot(w, vec3.cross(normal, from))], X_DIRECTION, sweep);
}
