// What the viewer shows, independent of the GPU: the model views, which of them are visible and how, the assembly
// around or instead of them, the emphasis of objects, the looks of faces, the base planes and the construction planes,
// the debug values, and the extents derived from them for the camera.
import {
  type BasePlaneView,
  type ModelViews,
  type NameId,
  type PlaneDisplay,
  type Revived,
  VIEW_KINDS,
  type ViewKind,
} from '@purrametric/protocol';

import type {
  AnalysisMarks,
  AssemblyRole,
  Emphasis,
  EmphasisSet,
  Look,
  ShownAssembly,
  ShownDebugValue,
  Vec3,
} from '../api';
import type { ResolvedEmphasis } from '../emphasis';
import { codeOf, resolveEmphasis } from '../emphasis';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsCorners, BoundsBuilder } from '../math/bounds';
import { type AssemblyUnit, AssemblyScene } from './assembly-scene';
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
import { sameValue } from '../same';
import type { LookRowOf } from './view-geometry';
import { defaultLookRow } from './view-geometry';

/** The views whose looks the faces take, the main view last, so that its look counts where views differ. */
const LOOK_PRECEDENCE: readonly ViewKind[] = ['Reference', 'Base', 'Preview', 'Main'];

/** What a hidden model shows: an empty view, assembled once. */
const HIDDEN_MODEL = assembleViewGeometry(new ViewState());

/**
 * Objects drawn from another view than the active one, over the model: what is emphasized but absent from the active
 * view (e.g. a selected edge the shown result has rounded away), or hovered explicitly behind it; and the emphasized
 * objects of the placements of the assembly. One per source, so that the keys bound the GPU copies regardless of how
 * many edits are made.
 */
export interface ReferenceOverlay {
  readonly key: `reference${ViewKind | 'Placed'}`;
  /** The view its objects are taken from; none for those of the assembly. */
  readonly source: ViewKind | null;
  readonly geometry: ViewGeometry;
}

/** Shared empty result: ordinary model frames do not allocate or index overlay geometry. */
const NO_OVERLAYS: readonly ReferenceOverlay[] = [];

/**
 * The scene. Invariant: the cached geometry of a view is that of its current revision; `revision` grows with every
 * change of what is shown, so that the GPU copies can tell whether they are current. Every setter returns whether what
 * the scene shows changed: given what equals what it shows (see `sameValue`), it changes nothing and returns false.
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
  /** The debug values last given. */
  private debugValues: readonly ShownDebugValue[] = [];
  private debugGeometry: DebugGeometry | null = null;
  /** The marks of the analyses last given. */
  private marksGiven: AnalysisMarks | null = null;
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
  /** The assembly shown, around the model views or instead of them. */
  readonly assembly = new AssemblyScene();

  /**
   * Shows the composed model views; see `ViewState.set`. Returns whether what a frame draws changed: a view it draws
   * (see `drawnViews`) or the looks; a change of another view changes nothing drawn.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent face mesh.
   *
   * # Cost
   * That of `ViewState.set` per view, and of `referenceOverlays` before and after when objects are emphasized.
   */
  setModelViews(views: ModelViews): boolean {
    const drawn = this.drawnViews();
    const preview = this.views.get('Preview').revision;
    const viewsChanged = this.views.set(views);
    const looksChanged = this.takeLooks(views);
    // The planes among the ghost come from the preview view.
    if (preview !== this.views.get('Preview').revision && this.ghost.length > 0) this.planeRevisionNumber++;
    return looksChanged || (viewsChanged && this.drawnViews() !== drawn);
  }

  /**
   * The views a frame draws, by kind and revision, as one key: the active view, the preview view while a ghost is
   * shown, and the views the reference overlays take objects from. Two equal keys stand for the same views drawn.
   */
  private drawnViews(): string {
    const kinds = new Set<ViewKind>([this.active]);
    if (this.ghost.length > 0) kinds.add('Preview');
    for (const { source } of this.referenceOverlays()) if (source !== null) kinds.add(source);
    return [...kinds].map((kind) => `${kind}:${this.views.get(kind).revision}`).join();
  }

  /** The view drawn shaded and picked. */
  get activeView(): ViewKind {
    return this.active;
  }

  /** Chooses the view drawn shaded and picked; returns whether it is another one. */
  setActiveView(kind: ViewKind): boolean {
    if (kind === this.active) return false;
    this.active = kind;
    return true;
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
    const { planes, faceBounds } = this.pickingGeometry();
    const halfSize = planeHalfSize(faceBounds);
    return [
      ...this.planes.map((view) => basePlaneShape(view, halfSize)),
      ...(this.constructionPlanesShown
        ? planes.map((plane) => constructionPlaneShape(plane, halfSize, faceBounds))
        : []),
    ];
  }

  /**
   * Shows the named objects of the preview view as a ghost over the active view; an empty list hides it. Returns
   * whether the names changed.
   */
  setGhost(names: readonly NameId[]): boolean {
    if (sameValue(names, this.ghost)) return false;
    this.ghost = names;
    this.planeRevisionNumber++;
    return true;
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

  /** The source view of an open edit's references; none when no edit is open. Returns whether it is another one. */
  setReferenceView(kind: ViewKind | null): boolean {
    if (kind === this.reference) return false;
    this.reference = kind;
    return true;
  }

  /**
   * The reference overlays (see `ReferenceOverlay`). A name is taken from the view its emphasis set asks for, else
   * from the source view of the edit, else from the hidden geometry of the input; hovered, also from the main view. A
   * name a placement of the assembly knows an object by is taken from there.
   *
   * # Cost
   * Cached until a view, the assembly, the emphasis or the shown view changes; otherwise O(emphasized names + selected
   * geometry), and that of `AssemblyScene.knownGeometry`.
   */
  referenceOverlays(): readonly ReferenceOverlay[] {
    if (!this.modelShown || this.emphasis.names.size === 0) return NO_OVERLAYS;
    const revisions = VIEW_KINDS.map((kind) => this.views.get(kind).revision).join();
    const { revision } = this.assembly;
    const key = `${revisions}:${revision}:${this.emphasisRevisionNumber}:${this.reference}:${this.active}`;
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
      source: kind,
      geometry: assembleViewGeometry(this.views.get(kind), names),
    }));
    const placed = this.assembly.knownGeometry(this.emphasis.names.keys());
    if (placed !== null) layers.push({ key: 'referencePlaced', source: null, geometry: placed });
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
   * Shows an assembly, or none; see `AssemblyScene.set`. Returns whether it changed; the looks change with it where
   * the assembly's looks did.
   *
   * # Errors
   * Throws `ViewerBug` as `AssemblyScene.set` does.
   */
  setAssembly(assembly: ShownAssembly | null): boolean {
    const looks = this.assembly.looks();
    if (!this.assembly.set(assembly)) {
      return false;
    }
    if (!sameValue(looks, this.assembly.looks())) {
      this.lookTableCache = null;
      this.lookRevisionNumber++;
    }
    return true;
  }

  /** What the assembly shown is to the model views, or none without one or while the model is hidden. */
  get assemblyRole(): AssemblyRole | null {
    return this.modelShown ? this.assembly.role : null;
  }

  /**
   * Shows or hides the model: hidden, the active view and the assembly are empty, so that nothing of the model
   * is drawn, picked or fitted; base planes and debug values stay. Returns whether that changed.
   */
  setModelShown(shown: boolean): boolean {
    if (shown === this.modelShown) return false;
    this.modelShown = shown;
    return true;
  }

  /**
   * Replaces the emphasized objects. Returns whether the emphasis of an object or of a base plane, or the view an
   * object is drawn from, changed: sets that resolve to the emphasis shown change nothing, also when they list the
   * objects otherwise.
   *
   * # Cost
   * O(n) for n names in all sets.
   */
  setEmphasis(sets: readonly EmphasisSet[]): boolean {
    const emphasis = resolveEmphasis(sets);
    const explicitViews = new Map<NameId, ViewKind>();
    for (const set of sets) {
      if (set.view !== undefined) {
        for (const name of set.names) explicitViews.set(name, set.view);
      }
    }
    const views: ReadonlyMap<NameId, ViewKind> = explicitViews;
    if (sameValue(emphasis, this.emphasis) && sameValue(views, this.explicitViews)) return false;
    this.emphasis = emphasis;
    this.explicitViews = explicitViews;
    this.emphasisRevisionNumber++;
    return true;
  }

  /** The number of changes of the emphasis so far. */
  get emphasisRevision(): number {
    return this.emphasisRevisionNumber;
  }

  /**
   * Takes the looks of the faces from the views, if any view's looks changed. A face is one name in every view it is
   * in, and its look the same there, as the kernel decides it for the part; where views still differ (an answer of
   * one view not yet followed by the other), the main view's look counts. Returns whether they changed.
   */
  private takeLooks(views: ModelViews): boolean {
    const shown = LOOK_PRECEDENCE.map((kind) => views[kind].looks);
    if (sameValue(shown, this.viewLooks)) {
      return false;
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
    return true;
  }

  /**
   * Shows the named faces in other looks while a dialog is open, or ends that with none; see `Viewer.previewLooks`.
   * Returns whether that changed: looks equal to those previewed, or none again, change nothing.
   */
  previewLooks(looks: ReadonlyMap<NameId, Look> | null): boolean {
    if (sameValue(looks, this.lookPreview)) return false;
    this.lookPreview = looks;
    this.lookTableCache = null;
    this.lookRevisionNumber++;
    return true;
  }

  /**
   * Shows the faces in their looks, or every face in the default look of its body with `false`, as if no look were set
   * or previewed; see `Viewer.setMaterialsShown`. Returns whether that changed.
   */
  setMaterialsShown(shown: boolean): boolean {
    if (shown === this.materialsShown) {
      return false;
    }
    this.materialsShown = shown;
    this.lookTableCache = null;
    this.lookRevisionNumber++;
    return true;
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
   * The table of the looks shown: the defaults and every look of the views, previewed or of the assembly; only the
   * defaults while the materials are not shown, which the base variant of the shading draws.
   *
   * # Cost
   * O(1) until the looks change, else O(l) for l looks named (see `LookTable`).
   */
  lookTable(): LookTable {
    this.lookTableCache ??= new LookTable(
      this.materialsShown
        ? [...this.looks.values(), ...(this.lookPreview?.values() ?? []), ...this.assembly.looks()]
        : [],
    );
    return this.lookTableCache;
  }

  /**
   * The rows in [`Scene.lookTable`] of the looks of a unit's slots: of each face the look its definition gives it, else
   * (and while the materials are not shown) the default of its body.
   *
   * # Cost
   * O(s) for the unit's s slots (see `SlotTable.lookRows`).
   */
  unitLookRows(unit: AssemblyUnit): Uint16Array {
    return unit.geometry.slots.lookRows((name, sheet) => {
      const look = this.materialsShown ? unit.looks.get(name) : undefined;
      return look === undefined ? defaultLookRow(name, sheet) : this.lookTable().rowOf(look);
    });
  }

  /** The row in [`Scene.lookTable`] of the look of a placement, none while the materials are not shown. */
  readonly placementLookRow = (look: Look): number | null =>
    this.materialsShown ? this.lookTable().rowOf(look) : null;

  /** The row in [`Scene.lookTable`] of the look of a face. */
  readonly lookRowOf: LookRowOf = (name, sheet) => {
    const look = this.lookOf(name);
    return look === undefined ? defaultLookRow(name, sheet) : this.lookTable().rowOf(look);
  };

  /** Replaces the base planes; returns whether they changed: planes equal to those shown change nothing. */
  setBasePlanes(planes: readonly Revived<BasePlaneView>[]): boolean {
    if (sameValue(planes, this.planes)) return false;
    this.planes = planes;
    this.planeRevisionNumber++;
    return true;
  }

  /**
   * Shows or hides the construction planes of the active view, e.g. hidden while a sketch is edited, as the base
   * planes are then: a plane in the plane of the sketch would lie over it. Shown until hidden. Returns whether that
   * changed.
   */
  setConstructionPlanesShown(shown: boolean): boolean {
    if (shown === this.constructionPlanesShown) return false;
    this.constructionPlanesShown = shown;
    this.planeRevisionNumber++;
    return true;
  }

  /** The number of changes of the base planes and of whether the construction planes are shown so far. */
  get planeRevision(): number {
    return this.planeRevisionNumber;
  }

  /**
   * Replaces the debug values; an empty list hides them. Returns whether they changed: values equal to those shown
   * change nothing.
   */
  setDebug(values: readonly ShownDebugValue[]): boolean {
    if (sameValue(values, this.debugValues)) return false;
    this.debugValues = values;
    this.debugGeometry = values.length === 0 ? null : assembleDebugGeometry(values, this.debugGeometry);
    return true;
  }

  /**
   * Replaces the marks of the analyses; none hides them. Returns whether they changed: marks equal to those shown, or
   * none again, change nothing.
   *
   * # Errors
   * Throws `ViewerBug` for an area whose mesh is inconsistent; the marks shown before stay.
   */
  setAnalysisMarks(marks: AnalysisMarks | null): boolean {
    if (sameValue(marks, this.marksGiven)) return false;
    const geometry = marks === null ? null : assembleMarks(marks);
    this.marksGiven = marks;
    this.markGeometry = geometry;
    return true;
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
    const { faceBounds } = this.activeGeometry();
    const shape = (display: Revived<PlaneDisplay>) => constructionPlaneShape(display, halfSize, faceBounds);
    const construction = this.constructionPlanesShown ? this.activeGeometry().planes : [];
    return [
      ...(this.ghostGeometry()?.planes ?? []).map(shape),
      ...this.planes.map((view) => basePlaneShape(view, halfSize)),
      ...construction.map(shape),
    ];
  }

  /**
   * The box around what the active view, the assembly, the debug values and the cage show, or none if all are empty.
   */
  private modelBounds(): Bounds | null {
    const builder = new BoundsBuilder();
    builder.addBounds(this.activeGeometry().bounds);
    builder.addBounds(this.assemblyRole === null ? null : this.assembly.bounds());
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

  /**
   * The points a fit shows: the corners of the model's box and the points `drawnOver` of what is drawn over the view,
   * or without either the corners of the planes.
   */
  fitPoints(drawnOver: readonly Vec3[] = []): readonly Vec3[] {
    const model = this.modelBounds();
    if (model !== null || drawnOver.length > 0) {
      return [...(model === null ? [] : boundsCorners(model)), ...drawnOver];
    }
    return this.planeShapes().flatMap((shape) => planeCorners(shape));
  }

  /** The point the view orbits about: the centre of the model, or none without a model. */
  pivot(): Vec3 | null {
    const model = this.modelBounds();
    return model === null ? null : boundsCenter(model);
  }
}
