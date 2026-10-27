// What the viewer shows, independent of the GPU: the model views, which of them are visible and how, the emphasis of
// objects, the base planes, the debug values, and the extents derived from them for the camera.
import type { BasePlane, BasePlaneView, ModelView, NameId, Revived, ViewKind } from '@purrametric/protocol';

import type { EmphasisSet, ShownDebugValue, Vec3, ViewVisibility } from '../api';
import type { ResolvedEmphasis } from '../emphasis';
import { codeOf, resolveEmphasis } from '../emphasis';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsCorners, BoundsBuilder } from '../math/bounds';
import type { BasePlaneShape } from './base-planes';
import { basePlaneCorners, basePlaneHalfSize } from './base-planes';
import type { DebugGeometry } from './debug-geometry';
import { assembleDebugGeometry } from './debug-geometry';
import type { ViewGeometry } from './view-geometry';
import { assembleViewGeometry } from './view-geometry';
import { ModelViews, ViewState } from './view-state';

/** What a hidden model shows: an empty view, assembled once. */
const HIDDEN_MODEL = assembleViewGeometry(new ViewState());

/** The visibility before the UI chooses one: the main view alone. */
const INITIAL_VISIBILITY: ViewVisibility = { active: 'Main', ghost: null };

/**
 * The scene. Invariant: the cached geometry of a view is that of its current revision; `revision` grows with every
 * change of what is shown, so that the GPU copies can tell whether they are current.
 */
export class Scene {
  private readonly views = new ModelViews();
  private readonly cache = new Map<ViewKind, { readonly revision: number; readonly geometry: ViewGeometry }>();
  private shownViews: ViewVisibility = INITIAL_VISIBILITY;
  private modelShown = true;
  private emphasis: ResolvedEmphasis = resolveEmphasis([]);
  private planes: readonly Revived<BasePlaneView>[] = [];
  private debugGeometry: DebugGeometry | null = null;
  private emphasisRevisionNumber = 0;
  private planeRevisionNumber = 0;

  /** Applies a change of a model view; see `ViewState.apply`. */
  applyModelView(view: Revived<ModelView>): void {
    this.views.apply(view);
  }

  /** Which views are shown. */
  get visibility(): ViewVisibility {
    return this.shownViews;
  }

  /** Chooses which views are shown. */
  setVisibility(visibility: ViewVisibility): void {
    this.shownViews = visibility;
  }

  /**
   * Shows or hides the model: hidden, the active view is empty and no view is ghosted, so that nothing of the model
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

  /** The number of changes of the base planes so far. */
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
    return this.modelShown ? this.geometry(this.shownViews.active) : HIDDEN_MODEL;
  }

  /** The geometry of the ghost view, or none if no view is ghosted. */
  ghostGeometry(): ViewGeometry | null {
    const { ghost } = this.shownViews;
    return ghost === null || !this.modelShown ? null : this.geometry(ghost);
  }

  /** The emphasis code of a name in the active view. */
  codeOfName(name: NameId): number {
    return codeOf(this.emphasis.names, name);
  }

  /** The emphasis code of a base plane. */
  codeOfPlane(plane: BasePlane): number {
    return codeOf(this.emphasis.basePlanes, plane);
  }

  /** The half side of the base planes' squares, sized to the active view's faces. */
  basePlaneHalfSize(): number {
    return basePlaneHalfSize(this.activeGeometry().faceBounds);
  }

  /** The base planes as drawn. */
  basePlaneShapes(): readonly BasePlaneShape[] {
    const halfSize = this.basePlaneHalfSize();
    return this.planes.map((view) => ({ view, halfSize }));
  }

  /** The box around what the active and the ghost view and the debug values show, or none if all are empty. */
  private modelBounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.activeGeometry().bounds);
    builder.addBounds(this.ghostGeometry()?.bounds ?? null);
    builder.addBounds(this.debugGeometry?.bounds ?? null);
    return builder.build();
  }

  /** The box around everything drawn, base planes included, or none if nothing is. */
  sceneBounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.modelBounds());
    for (const shape of this.basePlaneShapes()) {
      for (const [x, y, z] of basePlaneCorners(shape)) {
        builder.addPoint(x, y, z);
      }
    }
    return builder.build();
  }

  /** The points a fit shows: the corners of the model's box, or without a model the corners of the base planes. */
  fitPoints(): readonly Vec3[] {
    const model = this.modelBounds();
    if (model !== null) {
      return boundsCorners(model);
    }
    return this.basePlaneShapes().flatMap((shape) => basePlaneCorners(shape));
  }

  /** The point the view orbits about: the centre of the model, or none without a model. */
  pivot(): Vec3 | null {
    const model = this.modelBounds();
    return model === null ? null : boundsCenter(model);
  }
}
