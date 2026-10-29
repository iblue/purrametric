// What the viewer shows, independent of the GPU: the model views, which of them are visible and how, the emphasis of
// objects, the base planes and the construction planes, the debug values, and the extents derived from them for the
// camera.
import type { BasePlaneView, ModelViews, NameId, Revived, ViewKind } from '@purrametric/protocol';

import type { EmphasisSet, ShownDebugValue, Vec3 } from '../api';
import type { ResolvedEmphasis } from '../emphasis';
import { codeOf, resolveEmphasis } from '../emphasis';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsCorners, BoundsBuilder } from '../math/bounds';
import type { PlaneOwner, PlaneShape } from './plane-shapes';
import { basePlaneShape, constructionPlaneShape, planeCorners, planeHalfSize } from './plane-shapes';
import type { DebugGeometry } from './debug-geometry';
import { assembleDebugGeometry } from './debug-geometry';
import type { TriangleSides, ViewGeometry } from './view-geometry';
import { assembleTriangleSides, assembleViewGeometry } from './view-geometry';
import { ViewState, ViewStates } from './view-state';

/** What a hidden model shows: an empty view, assembled once. */
const HIDDEN_MODEL = assembleViewGeometry(new ViewState());

/**
 * The scene. Invariant: the cached geometry of a view is that of its current revision; `revision` grows with every
 * change of what is shown, so that the GPU copies can tell whether they are current.
 */
export class Scene {
  private readonly views = new ViewStates();
  private readonly cache = new Map<ViewKind, { readonly revision: number; readonly geometry: ViewGeometry }>();
  /** The view drawn shaded and picked: the main view until the UI chooses another. */
  private active: ViewKind = 'Main';
  private modelShown = true;
  private emphasis: ResolvedEmphasis = resolveEmphasis([]);
  private planes: readonly Revived<BasePlaneView>[] = [];
  private constructionPlanesShown = true;
  private debugGeometry: DebugGeometry | null = null;
  /** The sides of the triangles of the geometry they were assembled from, the one last asked for. */
  private sides: { readonly geometry: ViewGeometry; readonly sides: TriangleSides } | null = null;
  private emphasisRevisionNumber = 0;
  private planeRevisionNumber = 0;

  /**
   * Shows the composed model views; see `ViewState.set`.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent face mesh.
   */
  setModelViews(views: ModelViews): void {
    this.views.set(views);
  }

  /** The view drawn shaded and picked. */
  get activeView(): ViewKind {
    return this.active;
  }

  /** Chooses the view drawn shaded and picked. */
  setActiveView(kind: ViewKind): void {
    this.active = kind;
  }

  /**
   * Shows or hides the model: hidden, the active view is empty, so that nothing of the model
   * is drawn, picked or fitted; base planes and debug values stay.
   */
  setModelShown(shown: boolean): void {
    this.modelShown = shown;
  }

  /** Replaces the emphasized objects. */
  setEmphasis(sets: readonly EmphasisSet[]): void {
    this.emphasis = resolveEmphasis(sets);
    this.emphasisRevisionNumber++;
  }

  /** The number of changes of the emphasis so far. */
  get emphasisRevision(): number {
    return this.emphasisRevisionNumber;
  }

  /** Replaces the base planes. */
  setBasePlanes(planes: readonly Revived<BasePlaneView>[]): void {
    this.planes = planes;
    this.planeRevisionNumber++;
  }

  /**
   * Shows or hides the construction planes of the active view, e.g. hidden while a sketch is edited, as the base
   * planes are then: a plane in the plane of the sketch would lie over it. Shown until hidden.
   */
  setConstructionPlanesShown(shown: boolean): void {
    this.constructionPlanesShown = shown;
    this.planeRevisionNumber++;
  }

  /** The number of changes of the base planes and of whether the construction planes are shown so far. */
  get planeRevision(): number {
    return this.planeRevisionNumber;
  }

  /** Replaces the debug values; an empty list hides them. */
  setDebug(values: readonly ShownDebugValue[]): void {
    this.debugGeometry = values.length === 0 ? null : assembleDebugGeometry(values);
  }

  /** The debug values, assembled, or none if none are shown. */
  get debug(): DebugGeometry | null {
    return this.debugGeometry;
  }

  /**
   * The geometry of a view, assembled anew only when the view changed.
   *
   * # Errors
   * Throws `ViewerBug` when the view is inconsistent (see `assembleViewGeometry`).
   *
   * # Cost
   * O(1) when current, else that of `assembleViewGeometry`.
   */
  geometry(kind: ViewKind): ViewGeometry {
    const state = this.views.get(kind);
    const cached = this.cache.get(kind);
    if (cached?.revision === state.revision) {
      return cached.geometry;
    }
    const geometry = assembleViewGeometry(state);
    this.cache.set(kind, { revision: state.revision, geometry });
    return geometry;
  }

  /** The geometry of the active view. */
  activeGeometry(): ViewGeometry {
    return this.modelShown ? this.geometry(this.active) : HIDDEN_MODEL;
  }

  /**
   * The sides of the triangles of the active view's faces (see `assembleTriangleSides`), assembled anew only when its
   * geometry changed.
   *
   * # Cost
   * O(1) when current, else that of `assembleTriangleSides`.
   */
  activeTriangleSides(): TriangleSides {
    const geometry = this.activeGeometry();
    if (this.sides?.geometry !== geometry) {
      this.sides = { geometry, sides: assembleTriangleSides(geometry) };
    }
    return this.sides.sides;
  }

  /** The emphasis code of a name in the active view. */
  codeOfName(name: NameId): number {
    return codeOf(this.emphasis.names, name);
  }

  /**
   * The emphasis code of a plane: of a base plane by the base planes of the emphasis, of a construction plane by its
   * name, like any object of the active view.
   */
  codeOfPlane(owner: PlaneOwner): number {
    return owner.kind === 'basePlane' ? codeOf(this.emphasis.basePlanes, owner.plane) : this.codeOfName(owner.name);
  }

  /** The half side of the planes' squares, sized to the active view's faces. */
  planeHalfSize(): number {
    return planeHalfSize(this.activeGeometry().faceBounds);
  }

  /**
   * The planes as drawn: the base planes, then the construction planes of the active view, which are hidden with the
   * model and by `setConstructionPlanesShown`.
   *
   * # Cost
   * O(planes), one allocation per plane.
   */
  planeShapes(): readonly PlaneShape[] {
    const halfSize = this.planeHalfSize();
    const construction = this.constructionPlanesShown ? this.activeGeometry().planes : [];
    return [
      ...this.planes.map((view) => basePlaneShape(view, halfSize)),
      ...construction.map((display) => constructionPlaneShape(display, halfSize)),
    ];
  }

  /** The box around what the active view and the debug values show, or none if both are empty. */
  private modelBounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.activeGeometry().bounds);
    builder.addBounds(this.debugGeometry?.bounds ?? null);
    return builder.build();
  }

  /** The box around everything drawn, the planes included, or none if nothing is. */
  sceneBounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.modelBounds());
    for (const shape of this.planeShapes()) {
      for (const [x, y, z] of planeCorners(shape)) {
        builder.addPoint(x, y, z);
      }
    }
    return builder.build();
  }

  /** The points a fit shows: the corners of the model's box, or without a model the corners of the planes. */
  fitPoints(): readonly Vec3[] {
    const model = this.modelBounds();
    if (model !== null) {
      return boundsCorners(model);
    }
    return this.planeShapes().flatMap((shape) => planeCorners(shape));
  }

  /** The point the view orbits about: the centre of the model, or none without a model. */
  pivot(): Vec3 | null {
    const model = this.modelBounds();
    return model === null ? null : boundsCenter(model);
  }
}
