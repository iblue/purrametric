// What the object under the pointer stands for, wherever it is hovered: in the 3D view a feature or a body stands for
// the objects it consists of, in the tree an object of the model stands for the features that made it and the body it
// belongs to. Answered from the names and the views the kernel sent, without any geometry.
import type { ComposedView, NameId } from '@purrametric/protocol';

import type { AppState } from './app-store';
import type { NameTable } from './names';
import { activeView, sketchHolds } from './selectors';
import { viewObjects } from './views';

/** The part of the state the hover is resolved in. */
export type HoverSource = Pick<AppState, 'hover' | 'hoverReference' | 'views' | 'part' | 'mode' | 'names'>;

/** The part of the state the hover of the 3D view is resolved in: also the open sketch, which draws its own objects. */
export type ViewHoverSource = HoverSource & Pick<AppState, 'sketch'>;

/**
 * The features that made an object: the feature a name is numbered in or that created it, the feature of every link
 * that changed it, and those of the objects it is made of (the faces of an edge, the objects around a vertex, the parts
 * of a merged object). A feature's own name is its only maker. The sources an object was created from (e.g. the sketch
 * entity a side face was extruded from) are not followed: they are what a feature used, not what made the object.
 *
 * Rejected: the kernel's set of all features occurring in a name, which follows the sources too, so that every face
 * of an extrusion would count as made by its sketch.
 *
 * # Preconditions
 * None; names missing from the table contribute nothing.
 *
 * # Cost
 * O(nodes of the name), each visited once.
 */
export function makersOf(table: NameTable, name: NameId): ReadonlySet<NameId> {
  const makers = new Set<NameId>();
  const seen = new Set<NameId>();
  const stack = [name];
  for (let next = stack.pop(); next !== undefined; next = stack.pop()) {
    if (seen.has(next)) {
      continue;
    }
    seen.add(next);
    const body = table.get(next);
    switch (body?.type) {
      case undefined:
        break;
      case 'numbered':
        if (body.owner === null) {
          makers.add(next);
        } else {
          stack.push(body.owner);
        }
        break;
      case 'created':
        stack.push(body.creator);
        break;
      case 'edge':
        stack.push(...body.faces);
        break;
      case 'vertex':
        stack.push(...body.around);
        break;
      case 'merged':
        stack.push(...body.parts);
        break;
      case 'linked':
        stack.push(body.base, body.link.feature);
        break;
    }
  }
  return makers;
}

/**
 * The bodies of a view an object belongs to: a body itself, the body of a face, the bodies of the faces an edge or a
 * vertex bounds (two for an edge where two bodies touch). None for anything else.
 *
 * # Cost
 * O(bodies), plus that of [`viewObjects`]: O(1) once the view is indexed.
 */
export function bodiesOf(view: ComposedView, name: NameId): ReadonlySet<NameId> {
  if (view.bodies.some((body) => body.name === name)) {
    return new Set([name]);
  }
  const object = viewObjects(view).get(name);
  return object === undefined || object.kind === 'sketchCurve' ? NO_BODIES : object.bodies;
}

/** The bodies of an object that belongs to none. */
const NO_BODIES: ReadonlySet<NameId> = new Set();

/**
 * The objects of the shown view the 3D view emphasizes for the hover: the faces of a hovered body; the faces a hovered
 * feature made (see [`makersOf`]) and, for a sketch, its curves and regions, for a plane feature its construction
 * plane, which carries the feature's name; anything else as itself. None without a hover, and none for an object of
 * the open sketch: the sketch draws its objects as they are now, while the views hold them as the sketch was last
 * applied, so the 3D view would emphasize the old geometry (e.g. a circle where it lay before it was moved).
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * For a feature O(faces · nodes of their names) plus the curves and regions of its sketch and O(planes); O(bodies)
 * otherwise.
 */
export function hoveredObjects(source: ViewHoverSource): readonly NameId[] {
  const { hover } = source;
  if (hover === null || (source.sketch !== null && sketchHolds(source.sketch, hover))) {
    return [];
  }
  const shown = source.views[activeView(source.mode)];
  const view =
    source.hoverReference && source.mode.kind === 'editFeature' ? source.views[source.mode.draft.reference] : shown;
  const reference = source.mode.kind === 'editFeature' ? source.views[source.mode.draft.reference] : view;
  const body =
    view.bodies.find((candidate) => candidate.name === hover) ??
    reference.bodies.find((candidate) => candidate.name === hover) ??
    source.views.Main.bodies.find((candidate) => candidate.name === hover);
  if (body) {
    return body.faces;
  }
  if (!source.part?.features.some((feature) => feature.name === hover)) {
    return [hover];
  }
  const objects = [...view.faces.keys()].filter((face) => makersOf(source.names, face).has(hover));
  for (const sketch of view.sketches) {
    if (sketch.feature === hover) {
      objects.push(...sketch.curves.map((curve) => curve.entity), ...sketch.regions.map((region) => region.name));
    }
  }
  if (view.planes.some((plane) => plane.name === hover)) {
    objects.push(hover);
  }
  return objects;
}

/**
 * The rows of the tree that light up for the hover: the features that made the hovered object and the bodies of the
 * applied part it belongs to (a hovered feature or body is its own row). None without a hover.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(nodes of the hovered name) plus that of [`bodiesOf`] in the main view.
 */
export function hoveredRows(source: HoverSource): ReadonlySet<NameId> {
  const { hover } = source;
  if (hover === null) {
    return new Set();
  }
  return new Set([...makersOf(source.names, hover), ...bodiesOf(source.views.Main, hover)]);
}
