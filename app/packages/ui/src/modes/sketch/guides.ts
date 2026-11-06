// The directions a line being drawn can follow besides the axes: those of the curves at the point it starts from, and
// those of the lines the pointer rested on. Each says which relation following it makes; the kernel then solves that.
// Reading a direction off two positions is how the pointer is pulled, not a decision about the model.
import type { NameId } from '@purrametric/protocol';

import { onPlane, type Planar, sub, unit, X_DIRECTION } from './planar';
import type { SketchLookup, ViewGeometry } from './sketch-model';
import type { Direction } from './snap';
import type { RememberedLine } from './snap-memory';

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

/**
 * The directions a line can leave an existing point in: along and across the lines at the point (the previous segment
 * of a chain among them), and along the tangent of the arcs that end there.
 *
 * # Preconditions
 * `point` is a point of the sketch `lookup` holds.
 *
 * # Cost
 * O(entities).
 */
export function directionsAt(point: NameId, lookup: SketchLookup): readonly Direction[] {
  const directions: Direction[] = [];
  for (const { name, geometry } of lookup.sketch.entities) {
    if (geometry.type === 'line' && (geometry.start === point || geometry.end === point)) {
      const along = lineDirection(geometry, lookup);
      if (along) {
        directions.push(...alongAndAcross(name, along));
      }
    } else if (geometry.type === 'arc' && (geometry.start === point || geometry.end === point)) {
      const center = lookup.position(geometry.center);
      const at = lookup.position(point);
      if (center && at) {
        const radial = unit(sub(onPlane(at), onPlane(center)), X_DIRECTION);
        directions.push({ inference: { kind: 'tangent', curve: name }, direction: [-radial[1], radial[0]] });
      }
    }
  }
  return directions;
}

/**
 * The directions of the lines the pointer rested on: of a line of the sketch as it lies now, of a line outside the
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
