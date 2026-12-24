// The corner of the sketch the pointer is on, for the tools that cut one off (Sketch Fillet, Sketch Chamfer): the two
// curves that meet there, and which of them the pointer is nearer to.
import type { NameId } from '@purrametric/protocol';
import { vec3 } from '@purrametric/viewer/api';

import { cornerCurves, curveEnds, type Seen, type SketchLookup } from './sketch-model';
import { pointUnder, type ToolInput } from './tools';

/** A corner under the pointer. */
export interface PointedCorner {
  /** The point the pointer is on. */
  readonly corner: NameId;
  /** The two lines or arcs that meet there, the one the pointer is nearer to first. */
  readonly curves: readonly [NameId, NameId];
}

/**
 * The corner under the pointer, as `cornerCurves` finds it, or the corner `before` where the pointer is still on it: the
 * tool's own preview cuts the curves back, so that they end there no more. None beside a corner. The nearer curve is
 * the one whose other end lies in a direction from the corner closer to that of the pointer; for a pointer on the corner
 * itself the first of the two.
 *
 * # Cost
 * O(entities with their points).
 */
export function cornerUnder(
  input: ToolInput,
  lookup: SketchLookup,
  before: PointedCorner | null,
): PointedCorner | null {
  const point = pointUnder(input);
  const curves = point && (cornerCurves(point.name, lookup) ?? (before?.corner === point.name ? before.curves : null));
  const at = point && lookup.seenPosition(point);
  if (!point || !curves || !at) {
    return null;
  }
  const [first, second] = curves;
  const pointer = input.position ? vec3.sub(input.position, at) : ([0, 0, 0] as const);
  const along = (curve: NameId) => vec3.dot(pointer, directionFrom(point, curve, lookup));
  return { corner: point.name, curves: along(second) > along(first) ? [second, first] : [first, second] };
}

/**
 * Which points of the sketch a tool prefers that cuts back the curves of a corner where it `cuts` them: the corners of
 * such curves, and the one it points at, whose curves its own preview has cut back already.
 *
 * # Cost
 * That of `cornerCurves` per point asked for.
 */
export function cornersToCut(
  pointed: PointedCorner | null,
  lookup: SketchLookup,
  cuts: (curves: readonly NameId[], lookup: SketchLookup) => boolean,
): (point: NameId) => boolean {
  return (point) => {
    const curves = cornerCurves(point, lookup);
    return pointed?.corner === point || (curves !== null && cuts(curves, lookup));
  };
}

/**
 * The direction from a corner, as found on its turn, to the end of a curve that is farther from it, of length 1: the
 * other end, whether the curve ends at the corner, beside it or is cut back from it. Zero for a curve the sketch has not.
 */
function directionFrom(corner: Seen, curve: NameId, lookup: SketchLookup): readonly [number, number, number] {
  const geometry = lookup.entity(curve)?.geometry;
  const at = lookup.seenPosition(corner);
  let far: readonly [number, number, number] = [0, 0, 0];
  for (const end of (geometry && curveEnds(geometry)) ?? []) {
    const seen = lookup.seenPosition({ name: end, turn: corner.turn });
    const away = seen && at ? vec3.sub(seen, at) : far;
    far = vec3.length(away) > vec3.length(far) ? away : far;
  }
  const length = vec3.length(far);
  return length > 0 ? vec3.scale(far, 1 / length) : far;
}
