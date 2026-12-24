// What the tools that make images of entities take from the pointer and from the selection (Mirror, the patterns): the
// entities to make images of, a line, and a point.
import type { NameId } from '@purrametric/protocol';
import { named, type Ref, turned } from '@purrametric/store';

import { outsideKind, type Seen, type SketchLookup } from './sketch-model';
import type { SketchHit } from './snap';
import { pointUnder, type ToolInput } from './tools';

/**
 * What images can be made of among the named objects, each once, in their order: the entities of the sketch, for a
 * point the point entity on it, and curves outside the sketch, which the kernel refuses with what to do instead. A bare
 * point, a constraint, a derivation and a face have no image.
 *
 * # Cost
 * O(names · entities) in the worst case, of points without an entity.
 */
export function imageSources(names: readonly NameId[], lookup: SketchLookup): readonly NameId[] {
  const sources = new Set<NameId>();
  for (const name of names) {
    if (lookup.entity(name)) {
      sources.add(name);
    } else if (lookup.point(name)) {
      const entity = lookup.sketch.entities.find(
        ({ geometry }) => geometry.type === 'point' && geometry.point === name,
      );
      if (entity) {
        sources.add(entity.name);
      }
    } else {
      const object = lookup.outside(name);
      if (object?.kind === 'edge' || object?.kind === 'sketchCurve') {
        sources.add(name);
      }
    }
  }
  return [...sources];
}

/** The line under the pointer: one of the sketch, or an edge or a curve outside it that is a line; none for others. */
export function lineUnder(hit: SketchHit | null, lookup: SketchLookup): Seen | null {
  if (hit?.kind !== 'curve') {
    return null;
  }
  const outside = lookup.outside(hit.name);
  const straight = outside
    ? outsideKind(outside, lookup.sketch.space) === 'line'
    : lookup.entity(hit.name)?.geometry.type === 'line';
  return straight ? { name: hit.name, turn: hit.turn } : null;
}

/** A point picked as a centre: the reference an operation names it by, and the object the page lists it as. */
export interface PickedCenter {
  readonly ref: Ref;
  readonly shown: NameId;
}

/** The point `name` of the sketch, or of the model before it, as a picked centre. */
export function centerAt(name: NameId, turn = 0): PickedCenter {
  return { ref: turned(named(name), turn), shown: name };
}

/**
 * The centre under the pointer: the point there, of the sketch or of the model before it, else the centre of the
 * circle, the arc or the ellipse there, of either; none for others.
 */
export function centerUnder(input: ToolInput, lookup: SketchLookup): PickedCenter | null {
  const point = pointUnder(input);
  if (point) {
    return centerAt(point.name, point.turn);
  }
  const { hit } = input;
  if (hit?.kind !== 'curve') {
    return null;
  }
  const outside = lookup.outside(hit.name);
  if (outside) {
    const kind = outsideKind(outside, lookup.sketch.space);
    return kind === 'round' || kind === 'ellipse'
      ? { ref: turned({ type: 'pointOf', curve: hit.name, role: 'center' }, hit.turn), shown: hit.name }
      : null;
  }
  const geometry = lookup.entity(hit.name)?.geometry;
  return geometry && 'center' in geometry ? centerAt(geometry.center, hit.turn) : null;
}
