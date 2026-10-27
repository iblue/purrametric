// Questions about the model views as the store holds them (composed by `composeView` of the protocol): the body of a
// face, the sketch of a region, and the objects of a view by name.
import type { ComposedView, CurveKind, NameId } from '@purrametric/protocol';

/**
 * The body a face belongs to, or none if the view has no such face.
 *
 * # Cost
 * O(1): the face's mesh names its body.
 */
export function bodyOfFace(view: ComposedView, face: NameId): NameId | null {
  return view.faces.get(face)?.body ?? null;
}

/**
 * Whether a name is a face, an edge or a vertex of the view: an object of the kernel's world, as an inspector asks
 * about.
 *
 * # Cost
 * O(1) for a face, else O(edges and vertices of the meshes of the view).
 */
export function isTopologyOf(view: ComposedView, name: NameId): boolean {
  if (view.faces.has(name)) {
    return true;
  }
  for (const mesh of view.faces.values()) {
    if (mesh.edges.some((e) => e.edge === name) || mesh.vertices.some((v) => v.vertex === name)) {
      return true;
    }
  }
  return false;
}

/**
 * The sketch feature that owns a region of the view, or none if the name is no region of a sketch in it.
 *
 * # Cost
 * O(regions of the view's sketches).
 */
export function sketchOfRegion(view: ComposedView, region: NameId): NameId | null {
  for (const sketch of view.sketches) {
    if (sketch.regions.some((candidate) => candidate.name === region)) {
      return sketch.feature;
    }
  }
  return null;
}

/** What an object of a view is: a face, a vertex, or an edge or a curve of a sketch with the kind of its curve. */
export type ViewObject =
  | { readonly kind: 'face' }
  | { readonly kind: 'vertex' }
  | { readonly kind: 'edge'; readonly curve: CurveKind }
  | { readonly kind: 'sketchCurve'; readonly curve: CurveKind | null };

/** The objects of every view asked for so far; a view never changes (a change makes a new one), so they stay valid. */
const OBJECTS_OF_VIEWS = new WeakMap<ComposedView, ReadonlyMap<NameId, ViewObject>>();

/**
 * The faces, edges, vertices and sketch curves of a view by name, e.g. for what an open sketch can take from the
 * model before it.
 *
 * # Cost
 * O(faces + edges and vertices of their meshes + sketch curves) the first time for a view, O(1) after.
 */
export function viewObjects(view: ComposedView): ReadonlyMap<NameId, ViewObject> {
  const known = OBJECTS_OF_VIEWS.get(view);
  if (known !== undefined) {
    return known;
  }
  const objects = new Map<NameId, ViewObject>();
  for (const mesh of view.faces.values()) {
    objects.set(mesh.face, { kind: 'face' });
    for (const edge of mesh.edges) {
      objects.set(edge.edge, { kind: 'edge', curve: edge.curve });
    }
    for (const vertex of mesh.vertices) {
      objects.set(vertex.vertex, { kind: 'vertex' });
    }
  }
  for (const sketch of view.sketches) {
    for (const curve of sketch.curves) {
      objects.set(curve.entity, { kind: 'sketchCurve', curve: curve.curve });
    }
  }
  OBJECTS_OF_VIEWS.set(view, objects);
  return objects;
}
