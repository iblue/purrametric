// What lies outside the open sketch, by the names the sketch knows it by: the objects of the model before the sketch,
// and, while its part is edited in the context of an assembly, those of the components around that the pointer met. A
// sketch takes both the same way, so that whoever asks for an object outside it asks here.
import type { ComposedView, NameId, OccurrenceView, Revived } from '@purrametric/protocol';

import type { AppState } from './app-store';
import { samePath } from './assembly';
import { type ViewObject, viewObjects, viewPolylines } from './views';

/**
 * A component around the part edited in context whose objects the open sketch can take. Invariant (the kernel's): the
 * names in `known` are of this component alone, and no object of the part has one of them.
 */
export interface Neighbour {
  /** The component where it lies, in the frame of the part; it does not move while the sketch is open. */
  readonly occurrence: Revived<OccurrenceView>;
  /** The names the sketch knows the faces, edges and vertices by, by their names in the component's definition. */
  readonly known: ReadonlyMap<NameId, NameId>;
}

/** The part of the state that holds what lies outside the open sketch. */
export type OutsideSource = Pick<AppState, 'views' | 'assembly' | 'neighbours'>;

/** Where an object outside the open sketch lies, as `outsidePolylines` gives it. */
export interface OutsideShape {
  /** Its polylines, `x, y, z` per point, as `viewPolylines` gives them. */
  readonly polylines: readonly (readonly number[])[];
  /**
   * The pose its coordinates are under: that of its component; none for an object of the model before the sketch, whose
   * coordinates are the world's.
   */
  readonly pose: Revived<OccurrenceView>['pose'] | null;
}

/** An object of a component around, as `neighbourObject` finds it. */
interface NeighbourObject {
  readonly neighbour: Neighbour;
  readonly view: ComposedView;
  /** Its name in the definition of the component. */
  readonly object: NameId;
}

/** The names of the definition by the names the sketch knows, of every table of names asked for so far. */
const OWN_NAMES = new WeakMap<ReadonlyMap<NameId, NameId>, ReadonlyMap<NameId, NameId>>();

/** The names in the definition of a neighbour by the names the sketch knows. */
function ownNames({ known }: Neighbour): ReadonlyMap<NameId, NameId> {
  const held = OWN_NAMES.get(known);
  if (held !== undefined) {
    return held;
  }
  const own = new Map([...known].map(([object, name]) => [name, object]));
  OWN_NAMES.set(known, own);
  return own;
}

/** The object of a component around that the sketch knows by `name`, or none. */
function neighbourObject({ assembly, neighbours }: OutsideSource, name: NameId): NeighbourObject | null {
  for (const neighbour of neighbours) {
    const object = ownNames(neighbour).get(name);
    const view = assembly?.meshes.get(neighbour.occurrence.definition);
    if (object !== undefined && view !== undefined) {
      return { neighbour, view, object };
    }
  }
  return null;
}

/** The objects outside a sketch asked for last, with what they were put together from. */
let latest: {
  readonly parts: readonly (ComposedView | Neighbour)[];
  readonly objects: ReadonlyMap<NameId, ViewObject>;
} | null = null;

/**
 * The objects outside the open sketch by the names it knows them by: those of the model before it (see `viewObjects`)
 * and those of the components around that it met. The bodies of an object of a component are those of its definition.
 *
 * # Cost
 * That of `viewObjects` without components around; else O(objects) the first time for the same views and components,
 * O(components) after.
 */
export function outsideObjects(source: OutsideSource): ReadonlyMap<NameId, ViewObject> {
  const { views, assembly, neighbours } = source;
  const own = viewObjects(views.Base);
  if (neighbours.length === 0) {
    return own;
  }
  const around = neighbours.flatMap((neighbour) => {
    const view = assembly?.meshes.get(neighbour.occurrence.definition);
    return view === undefined ? [] : [{ neighbour, view }];
  });
  const parts = [views.Base, ...around.flatMap(({ neighbour, view }) => [neighbour, view])];
  if (latest?.parts.length === parts.length && latest.parts.every((part, i) => part === parts[i])) {
    return latest.objects;
  }
  const objects = new Map(own);
  for (const { neighbour, view } of around) {
    for (const [object, what] of viewObjects(view)) {
      const name = neighbour.known.get(object);
      if (name !== undefined) {
        objects.set(name, what);
      }
    }
  }
  latest = { parts, objects };
  return objects;
}

/**
 * Where an object outside the open sketch lies: the polylines of an edge or a curve, the point of a vertex; none for a
 * name of no such object.
 *
 * # Cost
 * That of `viewPolylines`, and O(components around).
 */
export function outsidePolylines(source: OutsideSource, name: NameId): OutsideShape | null {
  const own = viewPolylines(source.views.Base, name);
  if (own !== null) {
    return { polylines: own, pose: null };
  }
  const found = neighbourObject(source, name);
  const polylines = found && viewPolylines(found.view, found.object);
  return polylines && { polylines, pose: found.neighbour.occurrence.pose };
}

/**
 * The component around that an object outside the open sketch belongs to, by its path, or none for an object of the
 * model before the sketch and for a name of no object outside it.
 *
 * # Cost
 * O(components around).
 */
export function neighbourOf(source: OutsideSource, name: NameId): readonly NameId[] | null {
  return neighbourObject(source, name)?.neighbour.occurrence.path ?? null;
}

/**
 * The component at `path` as the open sketch knows it, or none if it did not meet it yet.
 *
 * # Cost
 * O(components around · path length).
 */
export function neighbourAt(neighbours: readonly Neighbour[], path: readonly NameId[]): Neighbour | null {
  return neighbours.find(({ occurrence }) => samePath(occurrence.path, path)) ?? null;
}
