// The operations on a selection of the open sketch besides its constraints: deleting what can be deleted, showing the
// handles of splines, raising the degree of splines and converting them, taking objects of the model before the sketch
// into it (Convert Entities, Offset Entities, Intersection), and what an offset takes of the sketch itself.
import type { DerivationKindSpec, NameId } from '@purrametric/protocol';
import { named, type Op } from '@purrametric/store';

import {
  endsWithoutHandle,
  entityPoints,
  isLeg,
  isPlane,
  isEditable,
  isCurveEntity,
  isFreeform,
  isOfOwnEntities,
  letsGoOf,
  outsideKind,
  type SketchLookup,
} from './sketch-model';

/** The operation that deletes a derivation with what it made. */
function derivationRemoval(derivation: NameId): Op {
  return { type: 'removeDerivation', derivation: named(derivation) };
}

/**
 * The operations that delete the entities, constraints and points of the open sketch among the selection. An entity or
 * a point taken from the model goes with its derivation (once for several of its objects), as it follows what it is
 * taken from: a projected vertex has no entity, only its point, and is deleted by it, also when what it was taken from
 * is lost. The points of the user that a deleted entity is built on go with it. A point is deleted by itself, with the
 * constraints on it, if every entity that stays lets go of it ({@link letsGoOf}), e.g. one that no entity is built on, a
 * fit point of a spline or the point of a point entity; a point that one of them needs stays. A leg of a spline
 * ({@link isLeg}) needs neither of its points: it belongs to the spline and goes with them, so that a handle and the end
 * it is on are deleted on their own. The origin and objects of the model are not deleted.
 *
 * What depends on others comes before them (constraints, offsets of entities of the sketch from the last one made on,
 * as one can be taken from another, entities, the other derivations, points): an operation takes what depends on its
 * object along, which a later one could not name any more.
 *
 * # Cost
 * O(selection · entities).
 */
export function deletionOps(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  const constraints: Op[] = [];
  const entities: Op[] = [];
  const derivations = new Set<NameId>();
  const points = new Set<NameId>();
  for (const name of selection) {
    const entity = lookup.entity(name);
    const point = lookup.point(name);
    const derivation = entity?.derivation ?? point?.derivation ?? null;
    if (derivation !== null) {
      derivations.add(derivation);
    } else if (entity) {
      entities.push({ type: 'removeEntity', entity: named(name) });
    } else if (lookup.constraint(name)) {
      constraints.push({ type: 'removeConstraint', constraint: named(name) });
    } else if (point && name !== lookup.origin) {
      points.add(name);
    }
  }
  const selected = new Set(selection);
  const goes = (name: NameId, derivation: NameId | null): boolean =>
    derivation !== null ? derivations.has(derivation) : selected.has(name);
  const isDeletable = (point: NameId): boolean => {
    const on = lookup.sketch.entities.filter(({ geometry }) => entityPoints(geometry).includes(point));
    const staying = on.filter((entity) => !goes(entity.name, entity.derivation) && !isLeg(entity, lookup.sketch));
    const goesAlong = on.length > 0 && staying.length === 0;
    return !goesAlong && staying.every(({ geometry }) => letsGoOf(points, geometry));
  };
  const isOwn = (derivation: NameId): boolean => {
    const view = lookup.derivation(derivation);
    return view !== null && isOfOwnEntities(view);
  };
  const made = lookup.sketch.derivations.map(({ name }) => name).filter((name) => derivations.has(name) && isOwn(name));
  return [
    ...constraints,
    ...made.toReversed().map(derivationRemoval),
    ...entities,
    ...[...derivations].filter((derivation) => !isOwn(derivation)).map(derivationRemoval),
    ...[...points].filter(isDeletable).map((point): Op => ({ type: 'removePoint', point: named(point) })),
  ];
}

/**
 * The operations that show the handles of the splines among the selection: one per end of an open spline that has no
 * handle point yet, named by the fit point there. The kernel puts each handle where the derivative at its end is now,
 * with its leg, so that the spline keeps its shape. None if the selection holds no such spline.
 *
 * # Cost
 * O(selection).
 */
export function handleOps(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  return selection.flatMap((name) => {
    const geometry = lookup.entity(name)?.geometry;
    return geometry?.type === 'interpolatingSpline'
      ? endsWithoutHandle(geometry).map((end): Op => ({ type: 'showHandle', entity: named(name), end: named(end) }))
      : [];
  });
}

/**
 * The operations that raise the degree of the splines by control points among the selection by one, one per spline, and
 * of the freeform curves of an offset, which become ones; the kernel keeps their curves and refuses a spline of the
 * highest degree. None if the selection holds no such curve.
 *
 * # Cost
 * O(selection).
 */
export function raiseDegreeOps(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  return selection.flatMap((name): Op[] => {
    const type = lookup.entity(name)?.geometry.type;
    const raises = type === 'controlPointSpline' || (type === 'fixedCurve' && isEditable(name, lookup));
    return raises ? [{ type: 'raiseSplineDegree', entity: named(name) }] : [];
  });
}

/**
 * The operations that convert the splines among the selection into the other kind, one per spline: one through points
 * into the cubic by control points it is, a cubic by control points into one through points, a freeform curve of an
 * offset into one by control points of the user; the kernel keeps their curves and refuses a spline by control points
 * of another degree. None if the selection holds no such curve.
 *
 * # Cost
 * O(selection).
 */
export function convertSplineOps(selection: readonly NameId[], lookup: SketchLookup): readonly Op[] {
  return selection.flatMap((name): Op[] => {
    const geometry = lookup.entity(name)?.geometry;
    return geometry && isFreeform(geometry) && isEditable(name, lookup)
      ? [{ type: 'convertSpline', entity: named(name) }]
      : [];
  });
}

/**
 * The objects outside the sketch among the selection that a kind of derivation takes: all of them but the
 * construction planes for a projection, the faces and curves (no vertices and no points of sketches) for an
 * intersection, the same but the construction curves for an offset, the faces for a silhouette, the construction planes
 * and planar faces for a plane, as the kernel accepts them; none for the boundary of a Surface Sketch.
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
    // A construction plane is taken as a plane only.
    const derivable = object !== null && object.kind !== 'plane';
    switch (kind) {
      case 'convert':
        return derivable;
      case 'intersection':
        return derivable && outsideKind(object, lookup.sketch.space) !== 'point';
      case 'offset':
        return derivable && object.kind !== 'curve' && outsideKind(object, lookup.sketch.space) !== 'point';
      case 'silhouette':
        return object?.kind === 'face';
      case 'plane':
        return object !== null && isPlane(name, lookup);
      // The boundary of a Surface Sketch is made with it and takes no source.
      case 'boundary':
        return false;
    }
  });
}

/**
 * The curves of the sketch among the selection that an offset takes: every one but the legs of splines and conics that
 * are selected as well, which show their handles and are no part of their shape.
 *
 * # Cost
 * O(selection²).
 */
export function offsetCurves(selection: readonly NameId[], lookup: SketchLookup): readonly NameId[] {
  const curves = selection.filter((name) => isCurveEntity(lookup, name));
  const selected = curves.flatMap((name) => lookup.entity(name) ?? []);
  return selected.filter((entity) => !selected.some(({ geometry }) => isLeg(entity, geometry))).map(({ name }) => name);
}

/**
 * The operations that take the objects outside the sketch among the selection into it by a derivation (e.g. a
 * projection, Convert Entities), as construction geometry if asked to: one for the objects of the model before the
 * sketch and one per component around, told apart by `componentOf` (a text of its own per component, the same one for
 * every object of the model), as a derivation follows one part. Empty if the selection holds no object the derivation
 * takes.
 *
 * # Cost
 * O(selection).
 */
export function derivationOps(
  selection: readonly NameId[],
  lookup: SketchLookup,
  kind: DerivationKindSpec,
  construction: boolean,
  componentOf: (source: NameId) => string = () => '',
): readonly Op[] {
  const parts = new Map<string, NameId[]>();
  for (const source of derivationSources(selection, lookup, kind.type)) {
    const component = componentOf(source);
    parts.set(component, [...(parts.get(component) ?? []), source]);
  }
  return [...parts.values()].map((sources) => ({ type: 'derive', kind, sources, construction }));
}
