// What the viewer shows, independent of the GPU: the model views, which of them are visible and how, the emphasis of
// objects, the looks of faces, the base planes and the construction planes, the debug values, and the extents derived
// from them for the camera.
import {
  type BasePlaneView,
  type ModelViews,
  type NameId,
  type Revived,
  VIEW_KINDS,
  type ViewKind,
} from '@purrametric/protocol';

import type { AnalysisMarks, Emphasis, EmphasisSet, Look, ShownDebugValue, Vec3 } from '../api';
import type { ResolvedEmphasis } from '../emphasis';
import { codeOf, resolveEmphasis } from '../emphasis';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsCorners, BoundsBuilder } from '../math/bounds';
import { CageScene } from './cage-scene';
import type { PlaneOwner, PlaneShape } from './plane-shapes';
import { basePlaneShape, constructionPlaneShape, planeCorners, planeHalfSize } from './plane-shapes';
import type { DebugGeometry } from './debug-geometry';
import type { MarkGeometry } from './marks';
import { assembleMarks } from './marks';
import { assembleDebugGeometry } from './debug-geometry';
import type { TriangleSides, ViewGeometry } from './view-geometry';
import { assembleTriangleSides, assembleViewGeometry } from './view-geometry';
import { ViewState, ViewStates } from './view-state';
import { LookTable } from '../render/looks';
import type { LookRowOf } from './view-geometry';
import { defaultLookRow } from './view-geometry';

/** The views whose looks the faces take, the main view last, so that its look counts where views differ. */
const LOOK_PRECEDENCE: readonly ViewKind[] = ['Reference', 'Base', 'Preview', 'Main'];

/** What a hidden model shows: an empty view, assembled once. */
const HIDDEN_MODEL = assembleViewGeometry(new ViewState());

/**
 * Objects drawn from another view than the active one, over the model: what is emphasized but absent from the active
 * view (e.g. a selected edge the shown result has rounded away), or hovered explicitly behind it. One per source view,
 * so that the keys bound the GPU copies regardless of how many edits are made.
 */
export interface ReferenceOverlay {
  readonly key: `reference${ViewKind}`;
  readonly geometry: ViewGeometry;
}

/** Shared empty result: ordinary model frames do not allocate or index overlay geometry. */
const NO_OVERLAYS: readonly ReferenceOverlay[] = [];

/**
 * The scene. Invariant: the cached geometry of a view is that of its current revision; `revision` grows with every
 * change of what is shown, so that the GPU copies can tell whether they are current.
 */
export class Scene {
  private readonly views = new ViewStates();
  private readonly cache = new Map<ViewKind, { readonly revision: number; readonly geometry: ViewGeometry }>();
  /** The view drawn shaded and picked: the main view until the UI chooses another. */
  private active: ViewKind = 'Main';
  private pickView: ViewKind | null = null;
  private modelShown = true;
  private ghost: readonly NameId[] = [];
  private ghostCache: {
    readonly names: readonly NameId[];
    readonly revision: number;
    readonly geometry: ViewGeometry | null;
  } | null = null;
  private explicitViews: ReadonlyMap<NameId, ViewKind> = new Map();
  private reference: ViewKind | null = null;
  private referenceCache: { readonly key: string; readonly layers: readonly ReferenceOverlay[] } | null = null;
  private emphasis: ResolvedEmphasis = resolveEmphasis([]);
  private planes: readonly Revived<BasePlaneView>[] = [];
  private constructionPlanesShown = true;
  private debugGeometry: DebugGeometry | null = null;
  private markGeometry: MarkGeometry | null = null;
  /** The sides of the triangles of the geometry they were assembled from, the one last asked for. */
  private sides: { readonly geometry: ViewGeometry; readonly sides: TriangleSides } | null = null;
  private emphasisRevisionNumber = 0;
  private planeRevisionNumber = 0;
  private looks: ReadonlyMap<NameId, Look> = new Map();
  /** The looks of the views as last taken, in the order of `LOOK_PRECEDENCE`. */
  private viewLooks: readonly ReadonlyMap<NameId, Look>[] = [];
  private lookPreview: ReadonlyMap<NameId, Look> | null = null;
  /** Whether the faces show their looks; else the default look of their body. */
  private materialsShown = true;
  private lookRevisionNumber = 0;
  private lookTableCache: LookTable | null = null;
  /** The control cage of a SubD and its surface. */
  readonly cage = new CageScene();

  /**
   * Shows the composed model views; see `ViewState.set`.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent face mesh.
   */
  setModelViews(views: ModelViews): void {
    const preview = this.views.get('Preview').revision;
    this.views.set(views);
    this.takeLooks(views);
    // The planes among the ghost come from the preview view.
    if (preview !== this.views.get('Preview').revision && this.ghost.length > 0) this.planeRevisionNumber++;
  }

  /** The view drawn shaded and picked. */
  get activeView(): ViewKind {
    return this.active;
  }

  /** Chooses the view drawn shaded and picked. */
  setActiveView(kind: ViewKind): void {
    this.active = kind;
  }

  /** Chooses the original geometry for picking independently of the displayed result. */
  setPickView(kind: ViewKind | null): void {
    this.pickView = kind;
  }

  /** Only the original source is picked while editing. No overlay or preview-only object enters this geometry. */
  pickingGeometry(): ViewGeometry {
    return this.modelShown ? this.geometry(this.pickView ?? this.active) : HIDDEN_MODEL;
  }

  /** The planes that can be picked: those of the picked view, without the planes of a ghost. */
  pickingPlaneShapes(): readonly PlaneShape[] {
    const geometry = this.pickingGeometry();
    const halfSize = planeHalfSize(geometry.faceBounds);
    return [
      ...this.planes.map((view) => basePlaneShape(view, halfSize)),
      ...(this.constructionPlanesShown ? geometry.planes.map((plane) => constructionPlaneShape(plane, halfSize)) : []),
    ];
  }

  /** Shows the named objects of the preview view as a ghost over the active view; an empty list hides it. */
  setGhost(names: readonly NameId[]): void {
    if (names === this.ghost || (names.length === 0 && this.ghost.length === 0)) return;
    this.ghost = names;
    this.planeRevisionNumber++;
  }

  /**
   * The geometry of the ghost, or none if nothing of it is in the preview view. A ghost never enters the picking
   * geometry, the occlusion or the shadows.
   *
   * # Cost
   * O(1) until the preview view or the names change, else O(objects of the preview view + geometry of the ghost).
   */
  ghostGeometry(): ViewGeometry | null {
    if (!this.modelShown || this.ghost.length === 0) return null;
    const view = this.views.get('Preview');
    if (this.ghostCache?.names !== this.ghost || this.ghostCache.revision !== view.revision) {
      const present = new Set(this.ghost.filter((name) => view.names.has(name)));
      this.ghostCache = {
        names: this.ghost,
        revision: view.revision,
        geometry: present.size === 0 ? null : assembleViewGeometry(view, present),
      };
    }
    return this.ghostCache.geometry;
  }

  /** The source view of an open edit's references; none when no edit is open. */
  setReferenceView(kind: ViewKind | null): void {
    this.reference = kind;
  }

  /**
   * The reference overlays (see `ReferenceOverlay`). A name is taken from the view its emphasis set asks for, else
   * from the source view of the edit, else from the hidden geometry of the input; hovered, also from the main view.
   *
   * # Cost
   * Cached until a view, the emphasis or the shown view changes; otherwise O(emphasized names + selected geometry).
   */
  referenceOverlays(): readonly ReferenceOverlay[] {
    if (!this.modelShown || this.emphasis.names.size === 0) return NO_OVERLAYS;
    const revisions = VIEW_KINDS.map((kind) => this.views.get(kind).revision).join();
    const key = `${revisions}:${this.emphasisRevisionNumber}:${this.reference}:${this.active}`;
    if (this.referenceCache?.key === key) return this.referenceCache.layers;
    const active = this.views.get(this.active).names;
    const wanted = new Map<ViewKind, Set<NameId>>();
    for (const [name, emphasis] of this.emphasis.names) {
      const explicit = this.explicitViews.get(name);
      if (explicit === undefined && active.has(name)) continue;
      const source = this.referenceSource(name, explicit, emphasis);
      if (source !== null) {
        const group = wanted.get(source) ?? new Set<NameId>();
        wanted.set(source, group.add(name));
      }
    }
    const layers = [...wanted].map(([kind, names]): ReferenceOverlay => ({
      key: `reference${kind}`,
      geometry: assembleViewGeometry(this.views.get(kind), names),
    }));
    this.referenceCache = { key, layers };
    return layers;
  }

  /** The view a reference overlay takes a name from, or none if no view has it. */
  private referenceSource(name: NameId, explicit: ViewKind | undefined, emphasis: Emphasis): ViewKind | null {
    const has = (kind: ViewKind) => this.views.get(kind).names.has(name);
    if (explicit !== undefined && has(explicit)) return explicit;
    if (this.reference !== null && has(this.reference)) return this.reference;
    if (this.reference !== null && has('Reference')) return 'Reference';
    return explicit === undefined && emphasis === 'hover' && has('Main') ? 'Main' : null;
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
    const explicitViews = new Map<NameId, ViewKind>();
    for (const set of sets) {
      if (set.view !== undefined) {
        for (const name of set.names) explicitViews.set(name, set.view);
      }
    }
    this.explicitViews = explicitViews;
    this.emphasisRevisionNumber++;
  }

  /** The number of changes of the emphasis so far. */
  get emphasisRevision(): number {
    return this.emphasisRevisionNumber;
  }

  /**
   * Takes the looks of the faces from the views, if any view's looks changed. A face is one name in every view it is
   * in, and its look the same there, as the kernel decides it for the part; where views still differ (an answer of
   * one view not yet followed by the other), the main view's look counts.
   */
  private takeLooks(views: ModelViews): void {
    const shown = LOOK_PRECEDENCE.map((kind) => views[kind].looks);
    if (shown.every((looks, i) => looks === this.viewLooks[i])) {
      return;
    }
    this.viewLooks = shown;
    // Later maps win: the main view's last.
    const merged = new Map<NameId, Look>();
    for (const looks of shown) {
      for (const [face, look] of looks) {
        merged.set(face, look);
      }
    }
    this.looks = merged;
    this.lookTableCache = null;
    this.lookRevisionNumber++;
  }

  /** Shows the named faces in other looks while a dialog is open, or ends that with none; see `Viewer.previewLooks`. */
  previewLooks(looks: ReadonlyMap<NameId, Look> | null): void {
    this.lookPreview = looks;
    this.lookTableCache = null;
    this.lookRevisionNumber++;
  }

  /**
   * Shows the faces in their looks, or every face in the default look of its body with `false`, as if no look were set
   * or previewed; see `Viewer.setMaterialsShown`. The same value again changes nothing.
   */
  setMaterialsShown(shown: boolean): void {
    if (shown === this.materialsShown) {
      return;
    }
    this.materialsShown = shown;
    this.lookTableCache = null;
    this.lookRevisionNumber++;
  }

  /** The number of changes of the looks so far. */
  get lookRevision(): number {
    return this.lookRevisionNumber;
  }

  /**
   * The look a face is shown in, the previewed before that of the views, or none for its body's default look (also
   * while the materials are not shown).
   */
  lookOf(face: NameId): Look | undefined {
    if (!this.materialsShown) {
      return undefined;
    }
    return this.lookPreview?.get(face) ?? this.looks.get(face);
  }

  /**
   * The table of the looks shown: the defaults and every look of the views or previewed; only the defaults while the
   * materials are not shown, which the base variant of the shading draws.
   *
   * # Cost
   * O(1) until the looks change, else O(l) for l looks named (see `LookTable`).
   */
  lookTable(): LookTable {
    this.lookTableCache ??= new LookTable(
      this.materialsShown ? [...this.looks.values(), ...(this.lookPreview?.values() ?? [])] : [],
    );
    return this.lookTableCache;
  }

  /** The row in [`Scene.lookTable`] of the look of a face. */
  readonly lookRowOf: LookRowOf = (name, sheet) => {
    const look = this.lookOf(name);
    return look === undefined ? defaultLookRow(name, sheet) : this.lookTable().rowOf(look);
  };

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

  /** Replaces the marks of the analyses; none hides them. */
  setAnalysisMarks(marks: AnalysisMarks | null): void {
    this.markGeometry = marks === null ? null : assembleMarks(marks);
  }

  /** The marks of the analyses, assembled, or none if none are shown. */
  get marks(): MarkGeometry | null {
    return this.markGeometry;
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
      ...(this.ghostGeometry()?.planes ?? []).map((display) => constructionPlaneShape(display, halfSize)),
      ...this.planes.map((view) => basePlaneShape(view, halfSize)),
      ...construction.map((display) => constructionPlaneShape(display, halfSize)),
    ];
  }

  /** The box around what the active view, the debug values and the cage show, or none if all are empty. */
  private modelBounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.activeGeometry().bounds);
    builder.addBounds(this.ghostGeometry()?.bounds ?? null);
    builder.addBounds(this.debugGeometry?.bounds ?? null);
    builder.addBounds(this.cage.bounds);
    return builder.build();
  }

  /** The box around everything drawn, the planes and the marks included, or none if nothing is. */
  sceneBounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.modelBounds());
    builder.addBounds(this.markGeometry?.bounds ?? null);
    for (const layer of this.referenceOverlays()) builder.addBounds(layer.geometry.bounds);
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
