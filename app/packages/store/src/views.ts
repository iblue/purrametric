// The model views as the UI holds them: per view kind, the bodies, the mesh of every face and the solved sketches,
// composed from the changes the kernel sends. The kernel sends each view as a change against the one it sent last
// for the same kind; composing them here lets a renderer that starts later (or restarts) get the whole view at once.
import type {
  BodyView,
  CurveKind,
  FaceMesh,
  ModelView,
  NameId,
  Revived,
  SketchDisplay,
  ViewKind,
} from '@purrametric/protocol';

/** One view, composed from all changes so far. */
export interface ComposedView {
  readonly bodies: readonly Revived<BodyView>[];
  /** The mesh of every face, by the face's name. */
  readonly faces: ReadonlyMap<NameId, Revived<FaceMesh>>;
  readonly sketches: readonly Revived<SketchDisplay>[];
}

/** The views of all kinds. */
export type ModelViews = Readonly<Record<ViewKind, ComposedView>>;

/** The view kinds, in a fixed order. */
export const VIEW_KINDS: readonly ViewKind[] = ['Main', 'Preview', 'Base'];

/** A view with nothing in it. */
export const EMPTY_VIEW: ComposedView = { bodies: [], faces: new Map(), sketches: [] };

/** The views before the kernel sent any. */
export const EMPTY_VIEWS: ModelViews = { Main: EMPTY_VIEW, Preview: EMPTY_VIEW, Base: EMPTY_VIEW };

/**
 * Applies a change to a view: drops everything first if the change resets the view, removes the removed faces, adds
 * or replaces the changed ones, and takes bodies and sketches as they are (the kernel always sends them complete).
 *
 * # Preconditions
 * `change` refers to the view the kernel sent last for its kind, which `view` is.
 *
 * # Cost
 * O(faces of the view) for the copy of the map, plus the changed faces. The meshes are not copied.
 */
export function composeView(view: ComposedView, change: Revived<ModelView>): ComposedView {
  const faces = new Map(change.reset ? [] : view.faces);
  for (const face of change.removedFaces) {
    faces.delete(face);
  }
  for (const mesh of change.faces) {
    faces.set(mesh.face, mesh);
  }
  return { bodies: change.bodies, faces, sketches: change.sketches };
}

/**
 * The whole view as one change that resets it, for a renderer that has not seen the earlier changes.
 *
 * # Preconditions
 * None.
 */
export function fullModelView(kind: ViewKind, view: ComposedView): Revived<ModelView> {
  return {
    kind,
    reset: true,
    bodies: view.bodies,
    faces: [...view.faces.values()],
    removedFaces: [],
    sketches: view.sketches,
  };
}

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
