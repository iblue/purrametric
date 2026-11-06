// The directions a line being drawn can follow besides the axes: those of the curves at the point it starts from, and
// those of the lines the pointer touched. Each says which relation following it makes; the kernel then solves that.
// And the paths that go on from the ends of lines and arcs, which pull at the pointer in every tool.
// Reading a direction off two positions is how the pointer is pulled, not a decision about the model.
import type { NameId } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { nearestOnSegment, type ScreenPoint } from '@purrametric/viewer/api';

import { dot, onPlane, type Planar, sub, unit, X_DIRECTION } from './planar';
import type { SketchLookup, ViewGeometry } from './sketch-model';
import type { ScreenCurve } from './screen-index';
import type { Direction, PathRay } from './snap';
import type { RememberedLine } from './snap-memory';

/**
 * How many lines near the pointer offer their directions to a line being drawn without the pointer having touched
 * them: a line has two directions, and many directions through one anchor would pull the pointer everywhere; three lines
 * are what a user has in view around the pointer.
 */
export const NEAREST_LINES = 3;

/** The unit direction of a line of the sketch, or none for another object. */
function lineDirection(geometry: ViewGeometry | undefined, lookup: SketchLookup): Planar | null {
  if (geometry?.type !== 'line') {
    return null;
  }
  const start = lookup.position(geometry.start);
  const end = lookup.position(geometry.end);
  return start && end ? unit(sub(onPlane(end), onPlane(start)), X_DIRECTION) : null;
}

/** The directions along and across a line, with the relations that follow them. */
function alongAndAcross(curve: NameId, direction: Planar): readonly Direction[] {
  return [
    { inference: { kind: 'parallel', curve }, direction },
    { inference: { kind: 'perpendicular', curve }, direction: [-direction[1], direction[0]] },
  ];
}

/** What the lookup of a sketch does not hold of the curves outside it, as far as they tell. */
export interface OutsideCurves {
  /** The centre of a circle or an arc outside the sketch, or none for another object. */
  center(name: NameId): SketchPosition | null;
  /** The unit direction of a line outside the sketch, or none for another object. */
  direction(name: NameId): Planar | null;
}

/** Nothing known outside the sketch. */
export const NO_OUTSIDE_CURVES: OutsideCurves = { center: () => null, direction: () => null };

/** The direction of the tangent at a point of a circle around a centre, as a guide runs both ways. */
function tangentDirection(curve: NameId, at: SketchPosition, center: SketchPosition): Direction {
  const radial = unit(sub(onPlane(at), onPlane(center)), X_DIRECTION);
  return { inference: { kind: 'tangent', curve }, direction: [-radial[1], radial[0]] };
}

/**
 * The directions a line can leave a position on a curve in: the tangent of a circle or an arc there, along and across a
 * line; of the sketch or outside it. An ellipse offers none, as it takes no such relation.
 *
 * # Preconditions
 * `at` lies on the curve.
 *
 * # Cost
 * O(1).
 */
export function directionsOn(
  curve: NameId,
  at: SketchPosition,
  lookup: SketchLookup,
  outside: OutsideCurves = NO_OUTSIDE_CURVES,
): readonly Direction[] {
  const geometry = lookup.entity(curve)?.geometry;
  if (geometry?.type === 'line') {
    const along = lineDirection(geometry, lookup);
    return along ? alongAndAcross(curve, along) : [];
  }
  const center =
    geometry?.type === 'circle' || geometry?.type === 'arc'
      ? lookup.position(geometry.center)
      : geometry
        ? null
        : outside.center(curve);
  if (center) {
    return [tangentDirection(curve, at, center)];
  }
  const direction = geometry ? null : outside.direction(curve);
  return direction ? alongAndAcross(curve, direction) : [];
}

/**
 * The directions a line can leave an existing point in: along and across the lines at the point (the previous segment
 * of a chain among them), along the tangent of the arcs that end there, and those of the curves a `PointOnCurve` keeps
 * the point on.
 *
 * # Preconditions
 * `point` is a point of the sketch `lookup` holds.
 *
 * # Cost
 * O(entities + constraints).
 */
export function directionsAt(
  point: NameId,
  lookup: SketchLookup,
  outside: OutsideCurves = NO_OUTSIDE_CURVES,
): readonly Direction[] {
  const at = lookup.position(point);
  if (!at) {
    return [];
  }
  const directions: Direction[] = [];
  for (const { name, geometry } of lookup.sketch.entities) {
    const ends =
      (geometry.type === 'line' || geometry.type === 'arc') && (geometry.start === point || geometry.end === point);
    if (ends) {
      directions.push(...directionsOn(name, at, lookup, outside));
    }
  }
  for (const { constraint } of lookup.sketch.constraints) {
    if (constraint.type === 'pointOnCurve' && constraint.point === point) {
      directions.push(...directionsOn(constraint.curve, at, lookup, outside));
    }
  }
  return directions;
}

/**
 * The paths that go on from the ends of the lines and arcs of a sketch: the straight extension of a line beyond each
 * end, the tangent at each end of an arc away from the arc. What a preview shows offers none: the pointer would snap to
 * what it is about to create.
 *
 * # Cost
 * O(entities).
 */
export function pathsOf(lookup: SketchLookup): readonly PathRay[] {
  const { sketch } = lookup;
  const previewed = new Set(sketch.previewed ? sketch.created.flat() : []);
  const paths: PathRay[] = [];
  for (const { name, geometry } of sketch.entities) {
    if (previewed.has(name)) {
      continue;
    }
    if (geometry.type === 'line') {
      const along = lineDirection(geometry, lookup);
      const start = lookup.position(geometry.start);
      const end = lookup.position(geometry.end);
      if (along && start && end) {
        paths.push(
          { curve: name, straight: true, origin: end, direction: along },
          { curve: name, straight: true, origin: start, direction: [-along[0], -along[1]] },
        );
      }
    } else if (geometry.type === 'arc') {
      const center = lookup.position(geometry.center);
      const mid = lookup.position(geometry.mid);
      for (const end of [geometry.start, geometry.end]) {
        const origin = lookup.position(end);
        if (center && mid && origin) {
          const { direction } = tangentDirection(name, origin, center);
          // The arc itself lies on the side of its middle.
          const away = dot(direction, sub(onPlane(mid), onPlane(origin))) > 0;
          paths.push({
            curve: name,
            straight: false,
            origin,
            direction: away ? [-direction[0], -direction[1]] : direction,
          });
        }
      }
    }
  }
  return paths;
}

/** How an arc can leave a position on a curve. */
export interface Leaving {
  /** The curve it is tangent to. */
  readonly curve: NameId;
  /** The unit direction of the tangent. */
  readonly direction: Planar;
  /** Whether it leaves in this direction whatever its end, away from the curve that ends here; else either way. */
  readonly fixed: boolean;
}

/** How an arc leaves a position on a curve, from the directions there: along a tangent, or along a line. */
function leavingOn(directions: readonly Direction[]): Leaving | null {
  for (const { inference, direction } of directions) {
    if (inference.kind === 'tangent' || inference.kind === 'parallel') {
      return { curve: inference.curve, direction, fixed: false };
    }
  }
  return null;
}

/**
 * How an arc leaves an existing point: on the path from the end of a line or an arc that ends there; else along a curve
 * a `PointOnCurve` keeps the point on; none if the point lies on no curve the arc could be tangent to.
 *
 * # Preconditions
 * None; a point of no sketch has no curve.
 *
 * # Cost
 * O(entities + constraints).
 */
export function leavingPoint(point: NameId, lookup: SketchLookup, outside: OutsideCurves): Leaving | null {
  const at = lookup.position(point);
  if (!at) {
    return null;
  }
  const path = pathsOf(lookup).find(({ origin }) => origin[0] === at[0] && origin[1] === at[1]);
  return path
    ? { curve: path.curve, direction: path.direction, fixed: true }
    : leavingOn(directionsAt(point, lookup, outside));
}

/**
 * How an arc leaves a position anywhere on one of some curves: along the first that has a tangent there.
 *
 * # Preconditions
 * `at` lies on the curves.
 *
 * # Cost
 * O(curves).
 */
export function leavingCurves(
  curves: readonly NameId[],
  at: SketchPosition,
  lookup: SketchLookup,
  outside: OutsideCurves,
): Leaving | null {
  for (const curve of curves) {
    const leaving = leavingOn(directionsOn(curve, at, lookup, outside));
    if (leaving) {
      return leaving;
    }
  }
  return null;
}

/**
 * The lines of the sketch nearest to the pointer on the screen, at most `NEAREST_LINES`, nearest first, each with a
 * direction that `directionsOf` reads again. What is not drawn is no candidate.
 *
 * # Cost
 * O(segments of the lines drawn).
 */
export function nearestLines(
  curves: readonly ScreenCurve[],
  at: ScreenPoint,
  lookup: SketchLookup,
): readonly RememberedLine[] {
  const found: { readonly name: NameId; readonly distance: number }[] = [];
  for (const { name, screen } of curves) {
    if (lookup.entity(name)?.geometry.type !== 'line') {
      continue;
    }
    let distance = Infinity;
    for (let i = 1; i < screen.length; i++) {
      const a = screen[i - 1];
      const b = screen[i];
      if (a && b) {
        distance = Math.min(distance, nearestOnSegment(at, a, b).distance);
      }
    }
    if (distance !== Infinity) {
      found.push({ name, distance });
    }
  }
  return found
    .toSorted((a, b) => a.distance - b.distance)
    .slice(0, NEAREST_LINES)
    .map(({ name }) => ({ name, direction: X_DIRECTION }));
}

/**
 * The directions of the lines the pointer touched: of a line of the sketch as it lies now, of a line outside the
 * sketch as remembered; a line that is gone offers none.
 *
 * # Cost
 * O(lines).
 */
export function directionsOf(lines: readonly RememberedLine[], lookup: SketchLookup): readonly Direction[] {
  return lines.flatMap(({ name, direction }) => {
    const entity = lookup.entity(name);
    const now = entity ? lineDirection(entity.geometry, lookup) : lookup.outside(name) ? direction : null;
    return now ? alongAndAcross(name, now) : [];
  });
}
