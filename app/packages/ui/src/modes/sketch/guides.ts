// The directions a line being drawn can follow besides the axes: those of the curves at the point it starts from, and
// those of the lines the pointer touched. Each says which relation following it makes; the kernel then solves that.
// And the paths that go on from the ends of lines and arcs, which pull at the pointer in every tool.
// Reading a direction off two positions is how the pointer is pulled, not a decision about the model.
//
// In a Surface Sketch the curves lie on every turn of the flat: on turn k a direction or a path is that of the main
// turn moved by the motion of the turn, and the relation it makes names the copy on turn k.
import type { NameId, Revived, TurnView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { nearestOnSegment, type ScreenPoint, vec3 } from '@purrametric/viewer/api';

import { offTurn, onTurn, turnedDirection } from './flat';
import { dot, onPlane, type Planar, sub, unit, X_DIRECTION } from './planar';
import type { Seen, SketchLookup, ViewGeometry } from './sketch-model';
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

/** The directions along and across a line of the main turn, with the relations that follow them. */
function alongAndAcross(curve: NameId, direction: Planar): readonly Direction[] {
  return [
    { inference: { kind: 'parallel', curve, turn: 0 }, direction },
    { inference: { kind: 'perpendicular', curve, turn: 0 }, direction: [-direction[1], direction[0]] },
  ];
}

/** The directions of the main turn as they run on the turn `turn`, following the copies of their curves there. */
function directionsOnTurn(directions: readonly Direction[], turn: Revived<TurnView>): readonly Direction[] {
  return directions.map(({ inference, direction }) => ({
    inference: 'curve' in inference ? { ...inference, turn: inference.turn + turn.turn } : inference,
    direction: turnedDirection(turn, direction),
  }));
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

/** The direction of the tangent at a point of a circle of the main turn around a centre, as a guide runs both ways. */
function tangentDirection(curve: NameId, at: SketchPosition, center: SketchPosition): Direction {
  const radial = unit(sub(onPlane(at), onPlane(center)), X_DIRECTION);
  return { inference: { kind: 'tangent', curve, turn: 0 }, direction: [-radial[1], radial[0]] };
}

/**
 * The directions a line can leave a position on a curve in, as found on its turn: the tangent of a circle or an arc
 * there, along and across a line; of the sketch or outside it. An ellipse offers none, as it takes no such relation,
 * and neither does a turn that is not shown.
 *
 * # Preconditions
 * `at` lies on the curve as it lies on its turn.
 *
 * # Cost
 * O(1).
 */
export function directionsOn(
  curve: Seen,
  at: SketchPosition,
  lookup: SketchLookup,
  outside: OutsideCurves = NO_OUTSIDE_CURVES,
): readonly Direction[] {
  const turn = lookup.turn(curve.turn);
  return turn ? directionsOnTurn(directionsOnMain(curve.name, offTurn(turn, at), lookup, outside), turn) : [];
}

/** `directionsOn` for a curve of the main turn. */
function directionsOnMain(
  curve: NameId,
  at: SketchPosition,
  lookup: SketchLookup,
  outside: OutsideCurves,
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
 * The directions a line can leave an existing point in, as found on its turn: along and across the lines at the point
 * (the previous segment of a chain among them), along the tangent of the arcs that end there, and those of the curves a
 * `PointOnCurve` keeps the point on. None on a turn that is not shown, and none of what a preview adds to the sketch:
 * a relation to it would name what the sketch does not hold.
 *
 * # Preconditions
 * `point` names a point of the sketch `lookup` holds.
 *
 * # Cost
 * O(entities + constraints).
 */
export function directionsAt(
  point: Seen,
  lookup: SketchLookup,
  outside: OutsideCurves = NO_OUTSIDE_CURVES,
): readonly Direction[] {
  const at = lookup.position(point.name);
  const turn = lookup.turn(point.turn);
  if (!at || !turn) {
    return [];
  }
  const directions: Direction[] = [];
  const previewed = new Set(lookup.sketch.previewed);
  for (const { name, geometry } of lookup.sketch.entities) {
    const ends =
      (geometry.type === 'line' || geometry.type === 'arc') &&
      (geometry.start === point.name || geometry.end === point.name);
    if (ends && !previewed.has(name)) {
      directions.push(...directionsOnMain(name, at, lookup, outside));
    }
  }
  for (const { name, constraint } of lookup.sketch.constraints) {
    if (constraint.type === 'pointOnCurve' && constraint.point === point.name && !previewed.has(name)) {
      directions.push(...directionsOnMain(constraint.curve, at, lookup, outside));
    }
  }
  return directionsOnTurn(directions, turn);
}

/**
 * The paths that go on from the ends of the lines and arcs of a sketch, on every turn shown: the straight extension of
 * a line beyond each end, the tangent at each end of an arc away from the arc. What a preview shows offers none: the
 * pointer would snap to what it is about to create. The copies the kernel made offer none of their own: they lie where
 * the paths of their originals on other turns lie.
 *
 * # Cost
 * O(entities · turns shown).
 */
export function pathsOf(lookup: SketchLookup): readonly PathRay[] {
  const main = pathsOfMain(lookup);
  return lookup.turns.flatMap((turn) =>
    main.map(({ curve, straight, origin, direction }) => ({
      curve,
      turn: turn.turn,
      straight,
      origin: onTurn(turn, origin),
      direction: turnedDirection(turn, direction),
    })),
  );
}

/** `pathsOf` on the main turn. */
function pathsOfMain(lookup: SketchLookup): readonly PathRay[] {
  const { sketch } = lookup;
  const previewed = new Set(sketch.previewed);
  const paths: PathRay[] = [];
  for (const { name, geometry, copy } of sketch.entities) {
    if (previewed.has(name) || copy !== null) {
      continue;
    }
    if (geometry.type === 'line') {
      const along = lineDirection(geometry, lookup);
      const start = lookup.position(geometry.start);
      const end = lookup.position(geometry.end);
      if (along && start && end) {
        paths.push(
          { curve: name, turn: 0, straight: true, origin: end, direction: along },
          { curve: name, turn: 0, straight: true, origin: start, direction: [-along[0], -along[1]] },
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
            turn: 0,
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
  /** The turn the curve is found on (see `Seen`). */
  readonly turn: number;
  /** The unit direction of the tangent. */
  readonly direction: Planar;
  /** Whether it leaves in this direction whatever its end, away from the curve that ends here; else either way. */
  readonly fixed: boolean;
}

/** How an arc leaves a position on a curve, from the directions there: along a tangent, or along a line. */
function leavingOn(directions: readonly Direction[]): Leaving | null {
  for (const { inference, direction } of directions) {
    if (inference.kind === 'tangent' || inference.kind === 'parallel') {
      return { curve: inference.curve, turn: inference.turn, direction, fixed: false };
    }
  }
  return null;
}

/**
 * How an arc leaves an existing point, as found on its turn: on the path from the end of a line or an arc that ends
 * there; else along a curve a `PointOnCurve` keeps the point on; none if the point lies on no curve the arc could be
 * tangent to, or on a turn that is not shown.
 *
 * # Preconditions
 * None; a point of no sketch has no curve.
 *
 * # Cost
 * O(entities + constraints).
 */
export function leavingPoint(point: Seen, lookup: SketchLookup, outside: OutsideCurves): Leaving | null {
  const at = lookup.position(point.name);
  const turn = lookup.turn(point.turn);
  if (!at || !turn) {
    return null;
  }
  // The path that starts at the point itself, found where the paths of the main turn start.
  const path = pathsOfMain(lookup).find(({ origin }) => origin[0] === at[0] && origin[1] === at[1]);
  return path
    ? {
        curve: path.curve,
        turn: point.turn,
        direction: turnedDirection(turn, path.direction),
        fixed: true,
      }
    : leavingOn(directionsAt(point, lookup, outside));
}

/** How an arc of a 3D sketch leaves a point: as `Leaving`, with the direction in the sketch's coordinates. */
export interface LeavingInSpace extends Omit<Leaving, 'direction'> {
  readonly direction: SketchPosition;
}

/**
 * How an arc leaves a point of a 3D sketch: from the end of the first line or arc that ends there, away from it; none
 * if none does.
 *
 * # Cost
 * O(entities).
 */
export function leavingInSpace(point: NameId, lookup: SketchLookup): LeavingInSpace | null {
  const previewed = new Set(lookup.sketch.previewed);
  for (const { name, geometry } of lookup.sketch.entities) {
    if (previewed.has(name) || (geometry.type !== 'line' && geometry.type !== 'arc')) {
      continue;
    }
    if (geometry.start !== point && geometry.end !== point) {
      continue;
    }
    const [start, end] = [lookup.position(geometry.start), lookup.position(geometry.end)];
    const along = start && end && (geometry.type === 'line' ? vec3.sub(end, start) : null);
    const forwards = along ?? (geometry.type === 'arc' ? alongArc(geometry, point, lookup) : null);
    const length = forwards ? vec3.length(forwards) : 0;
    if (forwards && length > 0) {
      const direction = vec3.scale(forwards, (geometry.end === point ? 1 : -1) / length);
      return { curve: name, turn: 0, direction, fixed: true };
    }
  }
  return null;
}

/**
 * The direction in which an arc of a 3D sketch runs through its end `point`, from its start through its middle, of any
 * length: across its radius there and the normal of its three points. None without their positions.
 */
function alongArc(
  { center, start, mid, end }: Extract<ViewGeometry, { type: 'arc' }>,
  point: NameId,
  lookup: SketchLookup,
): SketchPosition | null {
  const [at, c, s, m, e] = [point, center, start, mid, end].map((name) => lookup.position(name));
  return at && c && s && m && e ? vec3.cross(vec3.cross(vec3.sub(m, s), vec3.sub(e, s)), vec3.sub(at, c)) : null;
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
  curves: readonly Seen[],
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
 * The lines of the sketch nearest to the pointer on the screen, at most `NEAREST_LINES`, nearest first, each as found
 * on its turn and with a direction that `directionsOf` reads again. What is not drawn is no candidate.
 *
 * # Cost
 * O(segments of the lines drawn).
 */
export function nearestLines(
  curves: readonly ScreenCurve[],
  at: ScreenPoint,
  lookup: SketchLookup,
): readonly RememberedLine[] {
  const found: { readonly name: NameId; readonly turn: number; readonly distance: number }[] = [];
  for (const { name, turn, screen } of curves) {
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
      found.push({ name, turn, distance });
    }
  }
  return found
    .toSorted((a, b) => a.distance - b.distance)
    .slice(0, NEAREST_LINES)
    .map(({ name, turn }) => ({ name, turn, direction: X_DIRECTION }));
}

/**
 * The directions of the lines the pointer touched, each on the turn it was found on: of a line of the sketch as it
 * lies now, of a line outside the sketch as remembered; a line that is gone offers none, nor does a turn that is no
 * longer shown.
 *
 * # Cost
 * O(lines).
 */
export function directionsOf(lines: readonly RememberedLine[], lookup: SketchLookup): readonly Direction[] {
  return lines.flatMap(({ name, turn, direction }) => {
    const entity = lookup.entity(name);
    const now = entity ? lineDirection(entity.geometry, lookup) : lookup.outside(name) ? direction : null;
    const shown = lookup.turn(turn);
    return now && shown ? directionsOnTurn(alongAndAcross(name, now), shown) : [];
  });
}
