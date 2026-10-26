// The model views as the kernel last described them, one per kind, kept up to date by applying its incremental
// changes. Each face keeps what drawing and picking need of its mesh and its corner records, built once when the face
// arrives.
import type {
  BodyView,
  FaceMesh,
  MeshVertex,
  ModelView,
  NameId,
  Revived,
  SketchDisplay,
  ViewKind,
} from '@purrametric/protocol';

import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { expandFaceCorners } from './face-corners';

/**
 * What a face keeps of its mesh: copies, so that the received envelope, which holds the meshes of all faces of its
 * change, can be freed once its faces are replaced. The normals are not kept; the corner records hold them.
 */
export interface RetainedMesh {
  readonly face: NameId;
  readonly body: NameId;
  /** `x, y, z` per point. */
  readonly positions: Float32Array<ArrayBuffer>;
  /** Three point indices per triangle. */
  readonly triangles: Uint32Array<ArrayBuffer>;
  /** The boundary, one polyline of point indices per edge. */
  readonly edges: readonly { readonly edge: NameId; readonly indices: Uint32Array<ArrayBuffer> }[];
  readonly vertices: readonly Revived<MeshVertex>[];
}

/** The part of a face mesh a face keeps, copied. */
function retain(mesh: Revived<FaceMesh>): RetainedMesh {
  return {
    face: mesh.face,
    body: mesh.body,
    positions: mesh.positions.slice(),
    triangles: mesh.triangles.slice(),
    edges: mesh.edges.map((e) => ({ edge: e.edge, indices: e.indices.slice() })),
    vertices: mesh.vertices,
  };
}

/** A face of a view. Invariant: `corners` and `bounds` are derived from `mesh`; established by [`ViewState.apply`]. */
export interface FaceEntry {
  readonly mesh: RetainedMesh;
  /** The corner records of its triangles, see `expandFaceCorners`. */
  readonly corners: Float32Array<ArrayBuffer>;
  /** The box around its points, or none for a face without points. */
  readonly bounds: Bounds | null;
}

/**
 * The view of one kind. Invariant: `revision` grows with every change, so that what is derived from the view (its GPU
 * buffers, its picking data) can tell whether it is current.
 */
export class ViewState {
  private readonly faceEntries = new Map<NameId, FaceEntry>();
  private bodyList: readonly Revived<BodyView>[] = [];
  private sketchList: readonly Revived<SketchDisplay>[] = [];
  private revisionNumber = 0;

  /** The faces, in the order they first arrived. */
  get faces(): ReadonlyMap<NameId, FaceEntry> {
    return this.faceEntries;
  }

  /** The bodies, in the state's order. */
  get bodies(): readonly Revived<BodyView>[] {
    return this.bodyList;
  }

  /** The solved sketches. */
  get sketches(): readonly Revived<SketchDisplay>[] {
    return this.sketchList;
  }

  /** The number of changes applied so far. */
  get revision(): number {
    return this.revisionNumber;
  }

  /**
   * Applies a change: with `reset` everything is dropped first; then the removed faces go, the new and changed faces
   * replace what was there, and bodies and sketches are replaced as a whole.
   *
   * # Preconditions
   * `view.kind` is this view's kind, and every face mesh is consistent (see `expandFaceCorners`).
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent face mesh; the view is then unchanged.
   *
   * # Cost
   * O(t) for t triangles of the faces in the change, plus O(r) for r removed faces; the corner records (192 bytes per
   * triangle) and a copy of points, triangles and edges per face.
   */
  apply(view: Revived<ModelView>): void {
    const arrived = view.faces.map((mesh): FaceEntry => {
      const bounds = new BoundsBuilder();
      bounds.addPoints(mesh.positions);
      return { mesh: retain(mesh), corners: expandFaceCorners(mesh), bounds: bounds.build() };
    });
    if (view.reset) {
      this.faceEntries.clear();
    }
    for (const name of view.removedFaces) {
      this.faceEntries.delete(name);
    }
    for (const entry of arrived) {
      this.faceEntries.set(entry.mesh.face, entry);
    }
    this.bodyList = view.bodies;
    this.sketchList = view.sketches;
    this.revisionNumber++;
  }
}

/** The views of all kinds. */
export class ModelViews {
  private readonly views: Readonly<Record<ViewKind, ViewState>> = {
    Main: new ViewState(),
    Preview: new ViewState(),
    Base: new ViewState(),
  };

  /** The view of a kind. */
  get(kind: ViewKind): ViewState {
    return this.views[kind];
  }

  /** Applies a change to the view of its kind; see [`ViewState.apply`]. */
  apply(view: Revived<ModelView>): void {
    this.views[view.kind].apply(view);
  }
}
