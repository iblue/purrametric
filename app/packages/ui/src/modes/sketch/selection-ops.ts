// The operations on a selection of the open sketch besides its constraints: deleting what can be deleted, and taking
// objects of the model before the sketch into it (Convert Entities).
import type { NameId } from '@purrametric/protocol';
import { named, type Op } from '@purrametric/store';

import type { SketchLookup } from './sketch-model';

/**
 * The operations that delete the entities and constraints of the open sketch among the selection. An entity taken from
 * the model goes with its derivation (once for several of its entities), as it follows what it is taken from; points
 * and objects of the model are not deleted.
 *
 * # Cost
 * O(selection).
 */
export function deletionOps(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  const derivations = new Set<NameId>();
  return selection.flatMap((name): Op[] => {
    const entity = lookup.entity(name);
    if (entity !== null && entity.derivation !== null) {
      if (derivations.has(entity.derivation)) {
        return [];
      }
      derivations.add(entity.derivation);
      return [{ type: 'removeDerivation', derivation: named(entity.derivation) }];
    }
    if (entity) {
      return [{ type: 'removeEntity', entity: named(name) }];
    }
    if (lookup.constraint(name)) {
      return [{ type: 'removeConstraint', constraint: named(name) }];
    }
    return [];
  });
}

/**
 * The operation that takes the objects of the model before the sketch among the selection into it, projected into its
 * plane (Convert Entities), as construction geometry if asked to; none if the selection holds no such object.
 *
 * # Cost
 * O(selection).
 */
export function convertOps(selection: readonly NameId[], lookup: SketchLookup, construction: boolean): readonly Op[] {
  const sources = selection.filter((name) => lookup.outside(name) !== null);
  return sources.length === 0 ? [] : [{ type: 'derive', kind: 'convert', sources, construction }];
}
