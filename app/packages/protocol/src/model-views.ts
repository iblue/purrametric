// The model views composed from the changes the kernel sends. The kernel sends each view as a change against the one
// it sent last for the same kind; the composition here is the only one, so that the store holds the whole views and a
// renderer that starts later (or restarts) takes them as they are.
//
// Ownership of the meshes: the composition copies every face mesh that arrives, so that the received envelope, which
// holds the meshes of all faces of its change, is freed once the next change replaces its bodies, sketches,
// construction planes, points and curves, pieces of edges and threads (which the kernel always sends complete, so that
// they hold only the newest envelope).
// Nothing else copies a mesh.
import type {
  BodyView,
  BoundsView,
  CurveDisplay,
  EdgePieceView,
  FaceMesh,
  LookView,
  MeshEdge,
  ModelView,
  NameId,
  PlaneDisplay,
  PointDisplay,
  ReplyBody,
  SketchDisplay,
  ThreadView,
  ViewKind,
} from './generated';
import type { Revived } from './envelope';

/** One view, composed from all changes so far. A view never changes: a change makes a new one. */
export interface ComposedView {
  readonly bodies: readonly Revived<BodyView>[];
  /** The mesh of every face, by the face's name, in the order the faces first arrived. */
  readonly faces: ReadonlyMap<NameId, Revived<FaceMesh>>;
  readonly sketches: readonly Revived<SketchDisplay>[];
  /** The construction planes that are shown. */
  readonly planes: readonly Revived<PlaneDisplay>[];
  /** The construction points that are shown. */
  readonly points: readonly Revived<PointDisplay>[];
  /** The construction curves that are shown. */
  readonly curves: readonly Revived<CurveDisplay>[];
  /**
   * The pieces of the edges between the points sketches put on them, by edge and along it; none of an edge without such
   * a point, which is its own only piece.
   */
  readonly edgePieces: readonly Revived<EdgePieceView>[];
  /** The cosmetic threads on the faces of the view, by the features that made them in the order of regeneration. */
  readonly threads: readonly Revived<ThreadView>[];
  /**
   * The look of every face that has one, by the face's name; a face without one shows the default. The kernel has
   * decided the precedence of the looks of face, feature and part.
   */
  readonly looks: ReadonlyMap<NameId, Revived<LookView>>;
  /** A box along the world axes that holds every body, conservative; none without a body. */
  readonly bounds: Revived<BoundsView> | null;
}

/** The views of all kinds. */
export type ModelViews = Readonly<Record<ViewKind, ComposedView>>;

/** The view kinds, in a fixed order. */
export const VIEW_KINDS: readonly ViewKind[] = ['Main', 'Preview', 'Base', 'Reference'];

/** A view with nothing in it. */
export const EMPTY_VIEW: ComposedView = {
  bodies: [],
  faces: new Map(),
  sketches: [],
  planes: [],
  points: [],
  curves: [],
  edgePieces: [],
  threads: [],
  looks: new Map(),
  bounds: null,
};

/** The views before the kernel sent any. */
export const EMPTY_VIEWS: ModelViews = {
  Main: EMPTY_VIEW,
  Preview: EMPTY_VIEW,
  Base: EMPTY_VIEW,
  Reference: EMPTY_VIEW,
};

/**
 * Applies a change to a view: drops everything first if the change resets the view, removes the removed faces, adds
 * copies of the changed ones or replaces them by those (a replaced face keeps its place in the order), and takes
 * bodies, sketches, construction planes, points and curves, pieces of edges, threads, looks and bounds as they are (the
 * kernel always sends them complete).
 * The looks of the faces are resolved from their places in the change's table of looks.
 *
 * # Preconditions
 * `change` refers to the view the kernel sent last for its kind, which `view` is; every look of a face is a place in
 * the change's looks.
 *
 * # Cost
 * O(faces of the view) for the copy of the map and the looks, plus O(size of the changed meshes) for their copies.
 */
export function composeView(view: ComposedView, change: Revived<ModelView>): ComposedView {
  const faces = new Map(change.reset ? [] : view.faces);
  for (const face of change.removedFaces) {
    faces.delete(face);
  }
  for (const mesh of change.faces) {
    faces.set(mesh.face, copiedMesh(mesh));
  }
  const looks = new Map<NameId, Revived<LookView>>();
  for (const { face, look } of change.faceLooks) {
    const shown = change.looks[look];
    if (shown === undefined) {
      throw new Error(`the look ${look} of face ${face} is no place among the ${change.looks.length} looks sent`);
    }
    looks.set(face, shown);
  }
  return {
    bodies: change.bodies,
    faces,
    sketches: change.sketches,
    planes: change.planes,
    points: change.points,
    curves: change.curves,
    edgePieces: change.edgePieces,
    threads: change.threads,
    looks,
    bounds: change.bounds,
  };
}

/** The changes of the views a reply carries, in their order; none for a reply without views. */
export function viewChanges(reply: Revived<ReplyBody>): readonly Revived<ModelView>[] {
  return reply.type === 'part' ||
    reply.type === 'previewed' ||
    reply.type === 'sketchClosed' ||
    reply.type === 'sketch' ||
    reply.type === 'subd' ||
    reply.type === 'subdClosed' ||
    reply.type === 'views'
    ? reply.views
    : [];
}

/**
 * Whether a change of a view sends a mesh in which the face, edge or vertex `name` occurs: the mesh of the face, or a
 * mesh with the edge on its boundary or the vertex at a corner. The objects such a change shows anew, e.g. at another
 * quality.
 *
 * # Cost
 * O(edges and corners of the meshes sent).
 */
export function sendsMeshOf(change: Revived<ModelView>, name: NameId): boolean {
  return change.faces.some(
    (mesh) =>
      mesh.face === name ||
      mesh.edges.some((edge) => edge.edge === name) ||
      mesh.vertices.some((vertex) => vertex.vertex === name),
  );
}

/** The kind of an object a view draws meshes of: a face, an edge on a face's boundary or a vertex at its corner. */
export type MeshObjectKind = 'face' | 'edge' | 'vertex';

/**
 * The kind of the object `name` of a composed view: a face it has the mesh of, an edge on the boundary or a vertex at a
 * corner of one of its meshes; none for a name the view draws no mesh of.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(1) for a face, else O(edges and corners of the meshes).
 */
export function meshObjectKind(view: ComposedView, name: NameId): MeshObjectKind | null {
  if (view.faces.has(name)) {
    return 'face';
  }
  for (const mesh of view.faces.values()) {
    if (mesh.edges.some((edge) => edge.edge === name)) {
      return 'edge';
    }
    if (mesh.vertices.some((vertex) => vertex.vertex === name)) {
      return 'vertex';
    }
  }
  return null;
}

/** A face mesh whose arrays are copies, so that it holds nothing of the envelope it came in. */
function copiedMesh(mesh: Revived<FaceMesh>): Revived<FaceMesh> {
  return {
    ...mesh,
    positions: mesh.positions.slice(),
    normals: mesh.normals.slice(),
    sideNormals: mesh.sideNormals.slice(),
    triangles: mesh.triangles.slice(),
    edges: mesh.edges.map((edge): Revived<MeshEdge> => ({
      ...edge,
      indices: edge.indices.slice(),
      tangents: edge.tangents.slice(),
      curvatures: edge.curvatures.slice(),
    })),
  };
}
