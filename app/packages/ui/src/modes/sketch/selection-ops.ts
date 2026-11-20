// The operations on a selection of the open sketch besides its constraints: deleting what can be deleted, and taking
// objects of the model before the sketch into it (Convert Entities, Offset Entities, Intersection).
import type { DerivationKindSpec, NameId } from '@purrametric/protocol';
import { named, type Op } from '@purrametric/store';

import { entityPoints, type SketchLookup } from './sketch-model';

/**
 * The operations that delete the entities, constraints and points of the open sketch among the selection. An entity or
 * a point taken from the model goes with its derivation (once for several of its objects), as it follows what it is
 * taken from: a projected vertex has no entity, only its point, and is deleted by it, also when what it was taken from
 * is lost. A point of the user goes with its entities; one that no entity uses (e.g. placed on its own) is deleted by
 * itself, with the constraints on it. The origin and objects of the model are not deleted.
 *
 * # Cost
 * O(selection · entities).
 */
export function deletionOps(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  const derivations = new Set<NameId>();
  return selection.flatMap((name): Op[] => {
    const entity = lookup.entity(name);
    const derivation = entity !== null ? entity.derivation : (lookup.point(name)?.derivation ?? null);
    if (derivation !== null) {
      if (derivations.has(derivation)) {
        return [];
      }
      derivations.add(derivation);
      return [{ type: 'removeDerivation', derivation: named(derivation) }];
    }
    if (entity) {
      return [{ type: 'removeEntity', entity: named(name) }];
    }
    if (lookup.constraint(name)) {
      return [{ type: 'removeConstraint', constraint: named(name) }];
    }
    const used = lookup.sketch.entities.some((e) => entityPoints(e.geometry).includes(name));
    if (lookup.point(name) && name !== lookup.origin && !used) {
      return [{ type: 'removePoint', point: named(name) }];
    }
    return [];
  });
}

/**
 * The objects of the model before the sketch among the selection that a kind of derivation takes: all of them for a
 * projection, the faces and curves (no vertices) for an offset and an intersection, the faces for a silhouette, as the
 * kernel accepts them.
 *
 * # Cost
 * O(selection).
 */
export function derivationSources(
  selection: readonly NameId[],
  lookup: SketchLookup,
  kind: DerivationKindSpec['type'],
): readonly NameId[] {
  return selection.filter((name) => {
    const object = lookup.outside(name);
    switch (kind) {
      case 'convert':
        return object !== null;
      case 'offset':
      case 'intersection':
        return object !== null && object.kind !== 'vertex';
      case 'silhouette':
        return object?.kind === 'face';
    }
  });
}

/**
 * The operation that takes the objects of the model among the selection into the sketch by a derivation (e.g. a
 * projection, Convert Entities), as construction geometry if asked to; none if the selection holds no object the
 * derivation takes.
 *
 * # Cost
 * O(selection).
 */
export function derivationOps(
  selection: readonly NameId[],
  lookup: SketchLookup,
  kind: DerivationKindSpec,
  construction: boolean,
): readonly Op[] {
  const sources = derivationSources(selection, lookup, kind.type);
  return sources.length === 0 ? [] : [{ type: 'derive', kind, sources: [...sources], construction }];
}
