// The model views as the viewer shows them, one per kind: the views the store composed from the kernel's changes,
// with what drawing and picking derive from each face's mesh (its corner records and its box), derived once when the
// face's mesh arrives and kept while the mesh stays. The viewer does not copy the meshes; the composition owns them.
import type {
  BodyView,
  ComposedView,
  CurveDisplay,
  EdgePieceView,
  FaceMesh,
  ModelViews,
  NameId,
  PlaneDisplay,
  PointDisplay,
  Revived,
  SketchDisplay,
  ThreadView,
  ViewKind,
} from '@purrametric/protocol';
import { EMPTY_VIEW, VIEW_KINDS } from '@purrametric/protocol';

import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { sameValue } from '../same';
import { expandFaceCorners } from './face-corners';

/** A face of a view. Invariant: `corners` and `bounds` are derived from `mesh`; established by [`ViewState.set`]. */
export interface FaceEntry {
  readonly mesh: Revived<FaceMesh>;
  /** The corner records of its triangles, see `expandFaceCorners`. */
  readonly corners: Float32Array<ArrayBuffer>;
  /** The box around its points, or none for a face without points. */
  readonly bounds: Bounds | null;
}

/** The entry of a face whose mesh arrived. */
function faceEntry(mesh: Revived<FaceMesh>): FaceEntry {
  const bounds = new BoundsBuilder();
  bounds.addPoints(mesh.positions);
  return { mesh, corners: expandFaceCorners(mesh), bounds: bounds.build() };
}

/**
 * The view of one kind. Invariant: `faces` holds an entry for every face of `view`, in its order; `revision` grows
 * with every change, so that what is derived from the view (its GPU buffers, its picking data) can tell whether it is
 * current.
 */
export class ViewState {
  private view: ComposedView = EMPTY_VIEW;
  private faceEntries: ReadonlyMap<NameId, FaceEntry> = new Map();
  private revisionNumber = 0;
  private objectNames: ReadonlySet<NameId> | null = null;

  /** The faces, in the order they first arrived. */
  get faces(): ReadonlyMap<NameId, FaceEntry> {
    return this.faceEntries;
  }

  /** Drawable names, indexed lazily once per revision. Cost: O(objects), one set entry per name. */
  get names(): ReadonlySet<NameId> {
    if (this.objectNames === null) {
      const names = new Set<NameId>();
      for (const { mesh } of this.faceEntries.values()) {
        names.add(mesh.face);
        for (const edge of mesh.edges) names.add(edge.edge);
        for (const vertex of mesh.vertices) names.add(vertex.vertex);
      }
      for (const sketch of this.view.sketches) {
        names.add(sketch.feature);
        for (const curve of sketch.curves) names.add(curve.entity);
        for (const point of sketch.points) names.add(point.point);
        for (const region of sketch.regions) names.add(region.name);
        for (const piece of sketch.pieces) names.add(piece.name);
      }
      for (const plane of this.view.planes) names.add(plane.name);
      for (const point of this.view.points) names.add(point.name);
      for (const curve of this.view.curves) {
        names.add(curve.name);
        for (const point of curve.points) names.add(point.name);
      }
      for (const piece of this.view.edgePieces) names.add(piece.name);
      this.objectNames = names;
    }
    return this.objectNames;
  }

  /** The bodies, in the state's order. */
  get bodies(): readonly Revived<BodyView>[] {
    return this.view.bodies;
  }

  /** The solved sketches. */
  get sketches(): readonly Revived<SketchDisplay>[] {
    return this.view.sketches;
  }

  /** The construction planes that are shown. */
  get planes(): readonly Revived<PlaneDisplay>[] {
    return this.view.planes;
  }

  /** The construction points that are shown. */
  get points(): readonly Revived<PointDisplay>[] {
    return this.view.points;
  }

  /** The construction curves that are shown. */
  get curves(): readonly Revived<CurveDisplay>[] {
    return this.view.curves;
  }

  /** The pieces of the edges between the points sketches put on them, by edge and along it. */
  get edgePieces(): readonly Revived<EdgePieceView>[] {
    return this.view.edgePieces;
  }

  /** The cosmetic threads on the faces, with their holes. */
  get threads(): readonly Revived<ThreadView>[] {
    return this.view.threads;
  }

  /** The number of changes so far. */
  get revision(): number {
    return this.revisionNumber;
  }

  /**
   * Shows a composed view: a face whose mesh is the one shown keeps its entry, every other face gets a new one. The
   * same view again, or one equal to it (see `sameValue`), changes nothing. Returns whether the view changed.
   *
   * # Preconditions
   * Every face mesh is consistent (see `expandFaceCorners`).
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent face mesh; the view is then unchanged.
   *
   * # Cost
   * O(1) for the view shown; for another, the comparison of its parts that are not those of the view shown (see
   * `sameValue`), and, when it differs, O(f) for its f faces, plus O(t) for the t triangles of the faces with new
   * meshes, whose corner records (228 bytes per triangle) are the only allocation per face.
   */
  set(view: ComposedView): boolean {
    if (sameValue(view, this.view)) {
      return false;
    }
    const entries = new Map<NameId, FaceEntry>();
    for (const [name, mesh] of view.faces) {
      const known = this.faceEntries.get(name);
      entries.set(name, known?.mesh === mesh ? known : faceEntry(mesh));
    }
    this.view = view;
    this.objectNames = null;
    this.faceEntries = entries;
    this.revisionNumber++;
    return true;
  }
}

/** The views of all kinds. */
export class ViewStates {
  private readonly views: Readonly<Record<ViewKind, ViewState>> = {
    Main: new ViewState(),
    Preview: new ViewState(),
    Base: new ViewState(),
    Reference: new ViewState(),
  };

  /** The view of a kind. */
  get(kind: ViewKind): ViewState {
    return this.views[kind];
  }

  /**
   * Shows the composed views of every kind; see [`ViewState.set`]. Returns whether a view changed.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent face mesh; the view of its kind is then unchanged.
   */
  set(views: ModelViews): boolean {
    let changed = false;
    for (const kind of VIEW_KINDS) {
      changed = this.views[kind].set(views[kind]) || changed;
    }
    return changed;
  }
}
