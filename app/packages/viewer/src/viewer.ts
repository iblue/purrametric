// The viewer: the implementation of the `Viewer` interface on a WebGL2 canvas and a 2D overlay canvas. It ties the
// scene, the camera, the renderer, the picking, the overlay and the navigation together.
//
// The rule of drawing: the viewer draws at most once per animation frame, and only when something the frame shows has
// changed. A change (the scene, the camera, an emphasis, a hover, the cage, the surface) only marks the view as
// needing a draw and asks for an animation frame, however many changes come before it; the frame then draws once. A
// setter given what equals what the view shows (as data, see `sameValue`) is no change: it marks nothing and asks for
// no frame. A frame in which nothing changed does not draw: while programs are still being compiled, each frame only
// asks the renderer whether one is done, and draws when one a draw fell back from is. Nor does a frame draw the model
// while the GPU has not finished the last frames drawn (`FRAMES_IN_FLIGHT`): the view stays marked, and the draw that
// follows shows the latest state, so that a slow GPU is not given a draw for every frame that passed. A resize draws
// at once, as the drawing buffer it resizes is cleared. What the UI hits follows every animation frame that was asked
// for, drawn or not, so that a hit test of the UI never uses a state that the draws lag behind: what it is told of the
// camera (the size of a pixel on the model), and the overlay, on which the UI paints what it hits, which is painted in
// every frame in which something it shows changed, whether the model is drawn in it or held back.
//
// The rule of rendering: the rendering (`Rendering`) decides how much a frame costs, in two places of the renderer: the
// shading of the faces, and the samples per pixel of the frame. Full shades the faces physically based in the studio
// light, with the key light's shadow and ambient occlusion, and plain while that shading is compiled and the light
// prefiltered, and draws the frame multisampled (`MULTISAMPLE_SAMPLES`); basic is the very simple rendering: it shades
// the faces plain always, the base colours of their looks in a light fixed to the view, and draws the frame with one
// sample per pixel, so that the edges of faces step by whole pixels (the lines keep the soft fringes their shader
// draws). Basic keeps everything the user works with: edges, vertices, curves, the overlay, picking, a section and its
// caps, the tints of emphasis, the stripes of faces that lie on each other, the ghost, and the analyses the user
// switches on. It drops the studio light and its reflections, the shadow, the occlusion, the features of the looks
// (patterns, clear coats, flakes), glass seen through and the smoothing of the edges of faces, and with them their
// programs, textures and targets: under basic the studio light is never prefiltered, unless the swatch of a look asks
// for it, and no multisampled target exists.
import type { BasePlaneView, FrameView, ModelViews, NameId, Revived, ViewKind } from '@purrametric/protocol';

import type {
  AnalysisMarks,
  AxisLabels,
  CageBoxHits,
  CageChanges,
  CageData,
  CageDisplay,
  CageEmphasis,
  CageHit,
  CagePickKind,
  FaceAnalysis,
  FaceValues,
  FaceHit,
  BasePlaneLabels,
  CameraState,
  CreateViewer,
  CurvePlace,
  DisplayStyle,
  EmphasisSet,
  Lighting,
  Look,
  Motion,
  OverlayPainter,
  Rendering,
  PickHit,
  PickKind,
  ScreenPoint,
  ScreenRectangle,
  Section,
  ShownAssembly,
  ShownDebugValue,
  StandardView,
  SubdSurfaceMesh,
  Theme,
  Vec3,
  Viewer,
  ViewerCanvases,
  ViewerSettings,
  ViewSelector,
} from './api';
import { CameraAnimation } from './camera/camera-animation';
import type { CameraPose, Viewport } from './camera/camera';
import {
  cameraBasis,
  depthReach,
  fitPose,
  frameOrientation,
  INITIAL_POSE,
  orbit,
  pan,
  pixelSize,
  poseOf,
  ScreenProjection,
  screenRay,
  standardOrientation,
  zoomAt,
} from './camera/camera';
import { worldToFrame } from './math/frame';
import { sameValue } from './same';
import { pointOnRay, rayLine, rayPlane } from './math/ray';
import { addScaled, scale } from './math/vec3';
import { check } from './bug';
import { Navigation } from './navigation';
import { overlayContext, paintOverlay, type PlaneLabel, projectForOverlay } from './overlay';
import { pickCage, pickCageBox } from './pick/cage-picking';
import { curveDepth, faceAt, occlusion, pick, type PickCamera } from './pick/picking';
import { normalizedSection } from './scene/section';
import { keepingValues, latticesOf, normalizedAnalysis } from './render/face-analysis';
import { tableRoom } from './render/gpu-buffers';
import { expandCornerValues } from './scene/corner-values';
import { layOutLattices } from './scene/value-lattices';
import { createContext, ViewerUnavailableError } from './render/gl/context';
import { clampedLighting, DEFAULT_LIGHTING } from './render/lighting';
import { AssemblyBuffers } from './render/assembly-buffers';
import { CageBuffers } from './render/cage-buffers';
import { DebugBuffers } from './render/debug-buffers';
import { MarkBuffers } from './render/mark-buffers';
import type { MarkGeometry } from './scene/marks';
import { touchesNothing } from './scene/cage-model';
import { drawsTriangleSides, Renderer } from './render/renderer';
import { PlaneBuffers, ViewBuffers } from './render/view-buffers';
import { layOutAssembly } from './scene/assembly-scene';
import { type ReferenceOverlay, Scene } from './scene/scene';
import type { DebugGeometry } from './scene/debug-geometry';
import type { TriangleSides, ViewGeometry } from './scene/view-geometry';
import { sameRows } from './scene/view-geometry';
import { SelectorCube, type SelectorFace, selectorViewAt } from './view-selector';

/** Every kind of object the viewer can pick; all are pickable until the UI restricts them. */
const ALL_PICK_KINDS: readonly PickKind[] = [
  'face',
  'edge',
  'edgePiece',
  'vertex',
  'region',
  'sketchCurve',
  'sketchPiece',
  'sketchPoint',
  'point',
  'curve',
  'origin',
  'basePlane',
  'debug',
  'placement',
  'placementEdge',
  'placementVertex',
];

/** What a view's GPU copy was last made from. */
interface Uploaded {
  geometry: ViewGeometry | null;
  /** The emphasis its states show: the revision of the emphasis, or none for a view shown without emphasis. */
  emphasis: number | null;
  /** The revision of the looks its states show, or none before any. */
  looks: number | null;
  /** The rows of the looks by slot of `geometry`, or none before any. */
  rows: Uint16Array | null;
  /** The sides of the triangles last uploaded, or none before any. */
  sides: TriangleSides | null;
  /** The values of a strain tint per point last uploaded (expanded for `geometry`), or none. */
  values: ReadonlyMap<NameId, Float32Array> | null;
  /** The values of another face analysis last uploaded (laid out for `geometry`), or none. */
  lattices: ReadonlyMap<NameId, FaceValues> | null;
}

/** The size of a drawing buffer in device pixels. */
export interface BufferSize {
  readonly width: number;
  readonly height: number;
}

/** The size of the drawing buffer for a view: its CSS size times the pixel ratio, at least one pixel each way. */
export function drawingBufferSize(viewport: Viewport, pixelRatio: number): BufferSize {
  return {
    width: Math.max(1, Math.round(viewport.width * pixelRatio)),
    height: Math.max(1, Math.round(viewport.height * pixelRatio)),
  };
}

/**
 * Gives a canvas's drawing buffer a size and returns whether it changed. Only a changed side is written: writing the
 * size of a canvas clears its drawing buffer even when the value is the same.
 */
export function fitDrawingBuffer(canvas: { width: number; height: number }, size: BufferSize): boolean {
  let changed = false;
  if (canvas.width !== size.width) {
    canvas.width = size.width;
    changed = true;
  }
  if (canvas.height !== size.height) {
    canvas.height = size.height;
    changed = true;
  }
  return changed;
}

/**
 * The view selector while the viewer shows it. Its cube is not kept: every frame surrounds what a fit shows then, so
 * that it follows a model that changes meanwhile.
 */
interface ShownViewSelector {
  /** Where the pointer is on the view and whether it reaches behind the nearest face; none while it is elsewhere. */
  pointer: { readonly at: ScreenPoint; readonly behind: boolean } | null;
  /** The view of the face under the pointer in the frame drawn last, which is drawn in the colour of the hover. */
  highlighted: StandardView | null;
  /**
   * Where the camera looked from before it made room for the selector, to return there when the selector closes; none
   * once the camera was moved on purpose, which then stays.
   */
  before: CameraPose | null;
  /** Tells the UI the view of the face a frame found under the pointer, when it is another than before. */
  readonly pointed: (view: StandardView | null) => void;
}

/** The viewer. Invariant: until disposed, the GPU copies are brought up to date with the scene before each frame. */
class ViewerImpl implements Viewer {
  private readonly scene = new Scene();
  private readonly gl: WebGL2RenderingContext;
  private readonly overlay: CanvasRenderingContext2D;
  private readonly renderer: Renderer;
  private readonly buffers = new Map<
    ViewKind | 'ghost' | ReferenceOverlay['key'],
    { readonly buffers: ViewBuffers; readonly uploaded: Uploaded }
  >();
  private readonly planeBuffers: PlaneBuffers;
  private planesUploaded: { readonly key: string; readonly geometry: ViewGeometry } | null = null;
  private debugBuffers: DebugBuffers | null = null;
  /** The debug values last uploaded. */
  private debugUploaded: DebugGeometry | null = null;
  private markBuffers: MarkBuffers | null = null;
  /** The GPU copy of the cage and its surface, made when the first of them is shown. */
  private cageBuffers: CageBuffers | null = null;
  /** The GPU copy of the assembly, made when one is first shown. */
  private assemblyBuffers: AssemblyBuffers | null = null;
  /** The revisions of the assembly and of the looks its GPU copy was last made from; none before the first. */
  private assemblyUploaded: { readonly assembly: number; readonly looks: number } | null = null;
  /** The emphasis of the cage's elements as last given, for the GPU copy made later. */
  private cageEmphasis: CageEmphasis | null = null;
  /** The marks last uploaded. */
  private marksUploaded: MarkGeometry | null = null;
  private originShown = true;
  /** The places of errors to mark. */
  private errorMarkers: readonly Vec3[] = [];
  private displayStyle: DisplayStyle = 'shadedWithEdges';
  /** The section the model is cut by, with a unit normal, or none. */
  private section: Section | null = null;
  /** The analysis the faces are coloured by, normalized, or none. */
  private analysis: FaceAnalysis | null = null;
  /** The analysis as last given, before it was normalized. */
  private analysisGiven: FaceAnalysis | null = null;
  /** The lighting of the shaded faces, clamped to its ranges. */
  private lighting: Lighting = DEFAULT_LIGHTING;
  private axisLabels: AxisLabels | null = null;
  private basePlaneLabels: BasePlaneLabels | null = null;
  private pose: CameraPose = INITIAL_POSE;
  private animation: CameraAnimation | null = null;
  /** How the camera moves to a new view: in a transition, or at once. */
  private motion: Motion;
  /** The theme the frames are drawn in. */
  private theme: Theme;
  private viewport: Viewport = { width: 1, height: 1 };
  private pixelRatio = 1;
  private pickable: ReadonlySet<PickKind> = new Set(ALL_PICK_KINDS);
  /** The painters of the overlay, each with the points up to which it draws something of the document. */
  private readonly painters = new Map<OverlayPainter, () => readonly Vec3[]>();
  private readonly pixelListeners = new Set<(pixel: number) => void>();
  /** The size of a pixel the listeners were told last; none before the first frame. */
  private toldPixel: number | null = null;
  private navigation: Navigation | null = null;
  /** The view selector while it is shown. */
  private selector: ShownViewSelector | null = null;
  /** Where the UI takes a press with Alt itself, or none. */
  private altPressTaken: ((at: ScreenPoint) => boolean) | null = null;
  /** The animation frame asked for, or none. */
  private frameRequest: number | null = null;
  /** Whether something the view shows changed since the model was drawn, so that the next frame draws it. */
  private drawRequested = false;
  /** Whether something the view shows changed since the overlay was painted, so that the next frame paints it. */
  private paintRequested = false;
  /** Whether the browser took the graphics context away: nothing is drawn from then on. */
  private contextLost = false;

  /**
   * Creates the viewer on its canvases.
   *
   * # Errors
   * Throws `ViewerUnavailableError` without WebGL2, floating-point render targets or a 2D context for the overlay.
   */
  constructor(
    private readonly canvases: ViewerCanvases,
    settings: ViewerSettings,
  ) {
    this.motion = settings.motion;
    this.theme = settings.theme;
    this.gl = createContext(canvases.model);
    const overlay = canvases.overlay.getContext('2d');
    if (overlay === null) {
      throw new ViewerUnavailableError('the overlay canvas has no 2D context');
    }
    this.overlay = overlay;
    this.renderer = new Renderer(this.gl, settings.rendering, settings.theme);
    this.planeBuffers = new PlaneBuffers(this.gl);
    canvases.model.addEventListener('webglcontextlost', this.onContextLost);
    this.resize();
  }

  /** Stops the drawing, and asks the browser to give the context back, which it does only on request. */
  private readonly onContextLost = (event: Event): void => {
    event.preventDefault();
    this.contextLost = true;
  };

  onContextRestored(listener: () => void): () => void {
    const { model } = this.canvases;
    model.addEventListener('webglcontextrestored', listener);
    return () => model.removeEventListener('webglcontextrestored', listener);
  }

  setModelViews(views: ModelViews): void {
    if (this.scene.setModelViews(views)) {
      this.requestDraw();
    }
  }

  setAssembly(assembly: ShownAssembly | null): void {
    if (this.scene.setAssembly(assembly)) {
      this.requestDraw();
    }
  }

  setAxisLabels(labels: AxisLabels): void {
    if (sameValue<AxisLabels | null>(labels, this.axisLabels)) {
      return;
    }
    this.axisLabels = labels;
    this.requestPaint();
  }

  setBasePlaneLabels(labels: BasePlaneLabels): void {
    if (sameValue<BasePlaneLabels | null>(labels, this.basePlaneLabels)) {
      return;
    }
    this.basePlaneLabels = labels;
    this.requestPaint();
  }

  /** The labels of the base planes as drawn, or none until they are labelled. */
  private planeLabels(): readonly PlaneLabel[] {
    const labels = this.basePlaneLabels;
    if (labels === null) {
      return [];
    }
    return this.scene
      .planeShapes()
      .flatMap((shape) =>
        shape.owner.kind === 'basePlane'
          ? [{ shape, text: labels[shape.owner.plane], code: this.scene.codeOfPlane(shape.owner) }]
          : [],
      );
  }

  setDisplayStyle(style: DisplayStyle): void {
    if (style === this.displayStyle) {
      return;
    }
    this.displayStyle = style;
    this.requestDraw();
  }

  setOriginShown(shown: boolean): void {
    if (shown === this.originShown) {
      return;
    }
    this.originShown = shown;
    this.requestPaint();
  }

  setModelShown(shown: boolean): void {
    if (this.scene.setModelShown(shown)) {
      this.requestDraw();
    }
  }

  setActiveView(kind: ViewKind): void {
    if (this.scene.setActiveView(kind)) {
      this.requestDraw();
    }
  }

  setPickView(kind: ViewKind | null): void {
    this.scene.setPickView(kind);
  }

  setGhost(names: readonly number[]): void {
    if (this.scene.setGhost(names)) {
      this.requestDraw();
    }
  }

  setReferenceView(kind: ViewKind | null): void {
    if (this.scene.setReferenceView(kind)) {
      this.requestDraw();
    }
  }

  setEmphasis(sets: readonly EmphasisSet[]): void {
    if (this.scene.setEmphasis(sets)) {
      this.requestDraw();
    }
  }

  setMaterialsShown(shown: boolean): void {
    if (this.scene.setMaterialsShown(shown)) {
      this.requestDraw();
    }
  }

  setLighting(lighting: Lighting): void {
    const clamped = clampedLighting(lighting);
    if (sameValue(clamped, this.lighting)) {
      return;
    }
    this.lighting = clamped;
    this.requestDraw();
  }

  previewLooks(looks: ReadonlyMap<NameId, Look> | null): void {
    if (this.scene.previewLooks(looks)) {
      this.requestDraw();
    }
  }

  lookSwatch(look: Look, size: number): Promise<string> {
    check(Number.isFinite(size) && size > 0, `a swatch of ${size} CSS pixels`);
    const swatch = this.renderer.lookSwatch(look, Math.max(1, Math.round(size * this.pixelRatio)));
    // The swatch is rendered offscreen in a frame (see `Renderer.advance`), which draws nothing of the view.
    this.requestFrame();
    return swatch;
  }

  setErrorMarkers(positions: readonly Vec3[]): void {
    if (sameValue(positions, this.errorMarkers)) {
      return;
    }
    this.errorMarkers = positions;
    this.requestPaint();
  }

  setFaceAnalysis(analysis: FaceAnalysis | null): void {
    if (sameValue(analysis, this.analysisGiven)) {
      return;
    }
    this.analysisGiven = analysis;
    this.analysis = analysis === null ? null : keepingValues(this.analysis, normalizedAnalysis(analysis));
    this.requestDraw();
  }

  setSection(section: Section | null): void {
    const normalized = section === null ? null : normalizedSection(section);
    if (sameValue(normalized, this.section)) {
      return;
    }
    this.section = normalized;
    this.requestDraw();
  }

  setAnalysisMarks(marks: AnalysisMarks | null): void {
    if (this.scene.setAnalysisMarks(marks)) {
      this.requestDraw();
    }
  }

  setCage(cage: CageData | null): void {
    if (!this.scene.cage.setCage(cage)) {
      return;
    }
    const model = this.scene.cage.model;
    if (model === null) {
      this.cageBuffers?.clearCage();
    } else {
      this.cageGpu().loadCage(model);
    }
    this.requestDraw();
  }

  updateCage(changes: CageChanges): void {
    const { model, delta } = this.scene.cage.updateCage(changes);
    if (touchesNothing(delta)) {
      return;
    }
    this.cageGpu().updateCage(model, delta);
    this.requestDraw();
  }

  setSubdSurface(meshes: readonly SubdSurfaceMesh[] | null): void {
    if (!this.scene.cage.replacesSurface(meshes)) {
      return;
    }
    const surface = this.scene.cage.surface;
    if (meshes === null) {
      surface.clear();
      this.cageBuffers?.clearSurface();
    } else {
      const pieces = surface.replaceAll(meshes);
      this.cageGpu().loadSurface(pieces, surface.bounds);
    }
    this.requestDraw();
  }

  updateSubdSurface(changed: readonly SubdSurfaceMesh[], removedIds: readonly number[]): void {
    if (changed.length === 0 && removedIds.length === 0) {
      return;
    }
    this.scene.cage.updatesSurface();
    const surface = this.scene.cage.surface;
    const pieces = surface.update(changed, removedIds);
    this.cageGpu().updateSurface(pieces, removedIds, surface.bounds);
    this.requestDraw();
  }

  setCageDisplay(display: CageDisplay): void {
    if (display === this.scene.cage.display) {
      return;
    }
    this.scene.cage.display = display;
    this.cageBuffers?.setDisplay(display);
    this.requestDraw();
  }

  setSubdSurfaceDimmed(dimmed: boolean): void {
    if (this.cageGpu().setSurfaceDimmed(dimmed)) {
      this.requestDraw();
    }
  }

  setCageEmphasis(emphasis: CageEmphasis): void {
    this.cageEmphasis = emphasis;
    if (this.cageBuffers?.setEmphasis(emphasis) === true) {
      this.requestDraw();
    }
  }

  pickCage(at: ScreenPoint, kinds: readonly CagePickKind[]): CageHit | null {
    const model = this.scene.cage.model;
    if (model === null || kinds.length === 0) {
      return null;
    }
    const pose = this.currentPose();
    const camera = { pose, viewport: this.viewport, reach: depthReach(pose, this.scene.sceneBounds()) };
    const { surface, display } = this.scene.cage;
    const facesHide = this.displayStyle !== 'wireframe';
    return pickCage({ model, surface, display, facesHide }, camera, at, new Set(kinds), this.section);
  }

  pickCageBox(rectangle: ScreenRectangle, kinds: readonly CagePickKind[]): CageBoxHits {
    const model = this.scene.cage.model;
    if (model === null || kinds.length === 0) {
      return { vertices: [], edges: [], faces: [] };
    }
    const pose = this.currentPose();
    const camera = { pose, viewport: this.viewport, reach: depthReach(pose, this.scene.sceneBounds()) };
    const { surface, display } = this.scene.cage;
    const facesHide = this.displayStyle !== 'wireframe';
    const scene = { model, surface, display, facesHide };
    return pickCageBox(scene, camera, rectangle, new Set(kinds), this.section);
  }

  occluded(point: Vec3): boolean {
    const pose = this.currentPose();
    return this.occlusionFrom({ pose, viewport: this.viewport, reach: depthReach(pose, this.scene.sceneBounds()) })(
      point,
    );
  }

  /** What `occluded` tells of points for a camera: nothing hides where the faces are not drawn. */
  private occlusionFrom(camera: PickCamera): (point: Vec3) => boolean {
    return this.displayStyle === 'wireframe'
      ? () => false
      : occlusion(this.scene.pickingGeometry(), camera, this.section);
  }

  curveDepth(name: NameId, place: CurvePlace): number | null {
    const pose = this.currentPose();
    const camera = { pose, viewport: this.viewport, reach: depthReach(pose, this.scene.sceneBounds()) };
    const facesHide = this.displayStyle !== 'wireframe';
    const { assembly } = this.scene;
    const placed =
      this.scene.assemblyRole === null ? null : { edge: assembly.knownEdge(name), units: assembly.placed() };
    return curveDepth(this.scene.pickingGeometry(), camera, this.section, facesHide, name, place, placed);
  }

  setPickable(kinds: readonly PickKind[]): void {
    const pickable = new Set(kinds);
    if (sameValue<ReadonlySet<PickKind>>(pickable, this.pickable)) {
      return;
    }
    this.pickable = pickable;
    // The overlay shows the sketch points while they can be picked.
    this.requestPaint();
  }

  pick(at: ScreenPoint): PickHit | null {
    if (this.pickable.size === 0) {
      return null;
    }
    const pose = this.currentPose();
    return pick(
      this.scene.pickingGeometry(),
      this.scene.pickingPlaneShapes(),
      this.scene.debug,
      this.pickable,
      { pose, viewport: this.viewport, reach: depthReach(pose, this.scene.sceneBounds()) },
      at,
      this.displayStyle !== 'wireframe',
      this.section,
      this.scene.assemblyRole === null ? [] : this.scene.assembly.placed(),
    );
  }

  faceAt(at: ScreenPoint): FaceHit | null {
    const pose = this.currentPose();
    const camera = { pose, viewport: this.viewport, reach: depthReach(pose, this.scene.sceneBounds()) };
    return faceAt(this.scene.pickingGeometry(), camera, at, this.section);
  }

  project(point: Vec3, frame?: Revived<FrameView>): ScreenPoint | null {
    const pose = this.currentPose();
    const reach = depthReach(pose, this.scene.sceneBounds());
    return projectForOverlay(new ScreenProjection(pose, this.viewport), reach, point, frame);
  }

  pointInFrame(at: ScreenPoint, frame: Revived<FrameView>): Vec3 | null {
    const pose = this.currentPose();
    const ray = screenRay(pose, this.viewport, depthReach(pose, this.scene.sceneBounds()), at);
    const t = rayPlane(ray, frame.origin, frame.z);
    if (t === null) {
      return null;
    }
    const [x, y] = worldToFrame(frame, pointOnRay(ray, t));
    return [x, y, 0];
  }

  pointOnLine(at: ScreenPoint, origin: Vec3, direction: Vec3): Vec3 | null {
    const pose = this.currentPose();
    const ray = screenRay(pose, this.viewport, depthReach(pose, this.scene.sceneBounds()), at);
    const s = rayLine(ray, origin, direction);
    return s === null ? null : addScaled(origin, direction, s);
  }

  rayAt(at: ScreenPoint): { readonly origin: Vec3; readonly direction: Vec3 } {
    const pose = this.currentPose();
    return screenRay(pose, this.viewport, depthReach(pose, this.scene.sceneBounds()), at);
  }

  viewDirection(): Vec3 {
    return scale(cameraBasis(this.currentPose()).back, -1);
  }

  setBasePlanes(planes: readonly Revived<BasePlaneView>[]): void {
    if (this.scene.setBasePlanes(planes)) {
      this.requestDraw();
    }
  }

  setConstructionPlanesShown(shown: boolean): void {
    if (this.scene.setConstructionPlanesShown(shown)) {
      this.requestDraw();
    }
  }

  setDebug(values: readonly ShownDebugValue[]): void {
    if (this.scene.setDebug(values)) {
      this.requestDraw();
    }
  }

  addOverlay(painter: OverlayPainter, reach: () => readonly Vec3[] = () => []): () => void {
    // A painter added twice is drawn twice: wrap it, so that each registration has its own identity.
    const registration: OverlayPainter = (overlay) => {
      painter(overlay);
    };
    this.painters.set(registration, reach);
    this.requestPaint();
    return () => {
      this.painters.delete(registration);
      this.requestPaint();
    };
  }

  showStandardView(view: StandardView): void {
    this.animateTo(fitPose(standardOrientation(view), this.fitPoints(), this.viewport));
  }

  showViewSelector(pointed: (view: StandardView | null) => void): ViewSelector {
    check(this.selector === null, 'the view selector is shown once at a time');
    const shown: ShownViewSelector = { pointer: null, highlighted: null, before: this.pose, pointed };
    this.selector = shown;
    // The selector is larger than the model it surrounds: the camera makes room for it, looking as it did.
    this.glideTo(this.selectorCube().fit(this.pose.orientation, this.viewport));
    return {
      viewAt: (at, behind) =>
        this.selector === shown ? selectorViewAt(this.selectorFaces(this.currentPose()), at, behind) : null,
      point: (at, behind) => {
        if (this.selector !== shown) {
          return null;
        }
        shown.pointer = at === null ? null : { at, behind };
        const view = this.selectorViewUnderPointer(shown, this.selectorFaces(this.currentPose()));
        if (shown.highlighted !== view) {
          shown.highlighted = view;
          this.requestPaint();
        }
        return view;
      },
      close: () => {
        if (this.selector !== shown) {
          return;
        }
        this.selector = null;
        if (shown.before !== null) {
          this.glideTo(shown.before);
        }
        this.requestPaint();
      },
    };
  }

  lookAt(frame: Revived<FrameView>): void {
    this.animateTo(fitPose(frameOrientation(frame), this.fitPoints(), this.viewport));
  }

  /** The points a fit shows now: those of the scene and those the painters of the overlay reach. */
  private fitPoints(): readonly Vec3[] {
    return this.scene.fitPoints([...this.painters.values()].flatMap((reach) => reach()));
  }

  fit(): void {
    this.animateTo(fitPose(this.currentPose().orientation, this.fitPoints(), this.viewport));
  }

  camera(): CameraState {
    const { orientation, target, height } = this.selector?.before ?? this.pose;
    return { orientation: [...orientation], target, height };
  }

  moving(): boolean {
    return this.animation !== null && !this.animation.isDone(performance.now());
  }

  drawn(): boolean {
    return this.frameRequest === null;
  }

  setRendering(rendering: Rendering): void {
    if (this.renderer.setRendering(rendering)) {
      this.requestDraw();
    }
  }

  setTheme(theme: Theme): void {
    if (theme === this.theme) {
      return;
    }
    this.theme = theme;
    this.renderer.setTheme(theme);
    this.cageBuffers?.setTheme(theme);
    this.requestDraw();
  }

  setMotion(motion: Motion): void {
    this.motion = motion;
    if (motion === 'reduced' && this.animation !== null) {
      this.animation = null;
      this.requestDraw();
    }
  }

  onPixelSize(listener: (pixel: number) => void): () => void {
    // A listener added twice is told twice: wrap it, so that each registration has its own identity.
    const registration = (pixel: number) => {
      listener(pixel);
    };
    this.pixelListeners.add(registration);
    registration(pixelSize(this.currentPose(), this.viewport));
    return () => {
      this.pixelListeners.delete(registration);
    };
  }

  setCamera(camera: CameraState): void {
    const pose = poseOf(camera);
    if (pose !== null) {
      this.setPose(pose);
    }
  }

  turnTo(camera: CameraState): void {
    const pose = poseOf(camera);
    if (pose !== null) {
      this.animateTo(pose);
    }
  }

  setAltPressTaken(taken: ((at: ScreenPoint) => boolean) | null): void {
    this.altPressTaken = taken;
  }

  enableNavigation(): void {
    if (this.navigation !== null) {
      return;
    }
    this.navigation = new Navigation(this.canvases.overlay, {
      orbit: (dx, dy) => {
        const pose = this.currentPose();
        this.setPose(orbit(pose, dx, dy, this.scene.pivot() ?? pose.target));
      },
      pan: (dx, dy) => {
        this.setPose(pan(this.currentPose(), this.viewport, dx, dy));
      },
      zoomAt: (at, factor) => {
        this.setPose(zoomAt(this.currentPose(), this.viewport, at, factor));
      },
      center: () => ({ x: this.viewport.width / 2, y: this.viewport.height / 2 }),
      altNavigates: (at) => this.selector === null && !(this.altPressTaken?.(at) ?? false),
    });
  }

  /**
   * Sizes the drawing buffers to the canvases' layout. Resizing a drawing buffer clears it, and the browser shows the
   * cleared buffer if the frame comes later: a resize therefore renders at once, so that the resize (called from a
   * `ResizeObserver`, after layout and before paint) and its frame reach the screen together. A size that did not
   * change leaves the buffers and what they show alone.
   */
  resize(): void {
    const { model, overlay } = this.canvases;
    this.pixelRatio = window.devicePixelRatio;
    this.viewport = { width: Math.max(1, model.clientWidth), height: Math.max(1, model.clientHeight) };
    const size = drawingBufferSize(this.viewport, this.pixelRatio);
    const resizedModel = fitDrawingBuffer(model, size);
    const resizedOverlay = fitDrawingBuffer(overlay, size);
    if (!resizedModel && !resizedOverlay) {
      return;
    }
    this.drawRequested = true;
    this.paintRequested = true;
    if (this.frameRequest !== null) {
      cancelAnimationFrame(this.frameRequest);
      this.frameRequest = null;
    }
    this.advanceFrame(true);
  }

  requestPaint(): void {
    this.paintRequested = true;
    this.requestFrame();
  }

  /**
   * Marks what the model shows as changed: the next animation frame draws the model and paints the overlay, once,
   * however many changes come before it. Asks for that frame unless one is asked for already.
   */
  private requestDraw(): void {
    this.drawRequested = true;
    this.requestPaint();
  }

  dispose(): void {
    if (this.frameRequest !== null) {
      cancelAnimationFrame(this.frameRequest);
      this.frameRequest = null;
    }
    this.canvases.model.removeEventListener('webglcontextlost', this.onContextLost);
    this.navigation?.dispose();
    this.navigation = null;
    this.selector = null;
    for (const { buffers } of this.buffers.values()) {
      buffers.dispose();
    }
    this.buffers.clear();
    this.planeBuffers.dispose();
    this.debugBuffers?.dispose();
    this.debugBuffers = null;
    this.markBuffers?.dispose();
    this.markBuffers = null;
    this.cageBuffers?.dispose();
    this.cageBuffers = null;
    this.assemblyBuffers?.dispose();
    this.assemblyBuffers = null;
    this.assemblyUploaded = null;
    this.renderer.dispose();
    this.painters.clear();
    this.pixelListeners.clear();
  }

  /** The pose shown now: that of a running transition, or the resting one. */
  private currentPose(): CameraPose {
    return this.animation === null ? this.pose : this.animation.poseAt(performance.now());
  }

  /** Moves the camera at once, ending a transition; to where it rests already, it changes nothing. */
  private setPose(pose: CameraPose): void {
    this.keepCamera();
    if (this.animation === null && sameValue(pose, this.pose)) {
      return;
    }
    this.animation = null;
    this.pose = pose;
    this.requestDraw();
  }

  /** Moves the camera to `pose` as the motion says: in a smooth transition, or at once. */
  private animateTo(pose: CameraPose): void {
    this.keepCamera();
    this.glideTo(pose);
  }

  /**
   * Moves the camera to `pose` as the motion says (a smooth transition, or at once) without telling the view selector:
   * for its own framing, which is not a move of the user's, and for the two moves of the user's above. To where it
   * rests or moves already, it changes nothing.
   */
  private glideTo(pose: CameraPose): void {
    if (sameValue(pose, this.pose)) {
      return;
    }
    this.animation = this.motion === 'full' ? new CameraAnimation(this.currentPose(), pose, performance.now()) : null;
    this.pose = pose;
    this.requestDraw();
  }

  /** Notes that the camera is moved on purpose: a view selector that is shown leaves it where it is when it closes. */
  private keepCamera(): void {
    if (this.selector !== null) {
      this.selector.before = null;
    }
  }

  /** The cube of the view selector around what a fit shows now. */
  private selectorCube(): SelectorCube {
    return new SelectorCube(this.fitPoints());
  }

  /** The faces of the view selector on the screen for a pose, farthest first. */
  private selectorFaces(pose: CameraPose): readonly SelectorFace[] {
    return this.selectorCube().faces(pose, this.viewport);
  }

  /** The view of the face among `faces` under the pointer of a shown selector, or none beside them or without one. */
  private selectorViewUnderPointer(shown: ShownViewSelector, faces: readonly SelectorFace[]): StandardView | null {
    return shown.pointer === null ? null : selectorViewAt(faces, shown.pointer.at, shown.pointer.behind);
  }

  /**
   * The GPU copy of a view, brought up to date, with the sides of the triangles of its faces if `sides` are given (they
   * are assembled from `geometry`); `emphasized` for the active view.
   */
  private prepare(
    geometry: ViewGeometry,
    key: ViewKind | 'ghost' | ReferenceOverlay['key'],
    sides: TriangleSides | null,
  ): ViewBuffers {
    let entry = this.buffers.get(key);
    if (entry === undefined) {
      entry = {
        buffers: new ViewBuffers(this.gl),
        uploaded: {
          geometry: null,
          emphasis: null,
          looks: null,
          rows: null,
          sides: null,
          values: null,
          lattices: null,
        },
      };
      this.buffers.set(key, entry);
    }
    const { buffers, uploaded } = entry;
    const emphasis = this.scene.emphasisRevision;
    const looks = this.scene.lookRevision;
    const codeOf = (name: number): number => this.scene.codeOfName(name);
    // A change of the looks that keeps every face in its row (a previewed roughness, colour or texture size changes
    // only the record of the row) leaves the states alone: only the look table is uploaded again.
    let rows = uploaded.rows;
    let rowsChanged = false;
    if (rows === null || uploaded.geometry !== geometry || uploaded.looks !== looks) {
      const fresh = geometry.slots.lookRows(this.scene.lookRowOf);
      if (rows === null || !sameRows(rows, fresh)) {
        rows = fresh;
        rowsChanged = true;
      }
    }
    if (uploaded.geometry !== geometry) {
      buffers.upload(geometry, codeOf, rows);
    } else if (uploaded.emphasis !== emphasis || rowsChanged) {
      buffers.writeStates(geometry, codeOf, rows);
    }
    uploaded.rows = rows;
    uploaded.looks = looks;
    // The values of the analysis shown, laid out for the corners or the triangles of the geometry.
    const lattices = this.analysis === null ? null : latticesOf(this.analysis);
    if (lattices !== null && (uploaded.lattices !== lattices.values || uploaded.geometry !== geometry)) {
      const room = tableRoom(this.gl);
      buffers.lattices.upload(layOutLattices(geometry, lattices.values, lattices.components, room));
      uploaded.lattices = lattices.values;
    }
    const values = this.analysis?.kind === 'strain' ? this.analysis.values : null;
    if (values !== null && (uploaded.values !== values || uploaded.geometry !== geometry)) {
      buffers.uploadValues(expandCornerValues(geometry, values), geometry.cornerCount);
      uploaded.values = values;
    }
    if (sides !== null && uploaded.sides !== sides) {
      buffers.uploadTriangleSides(sides);
      uploaded.sides = sides;
    }
    uploaded.geometry = geometry;
    uploaded.emphasis = emphasis;
    return buffers;
  }

  /**
   * The GPU copy of the assembly, brought up to date: laid out anew when the assembly or the looks changed (the slot
   * states written anew only for the looks or new units), with the sides of the triangles if `sides`.
   */
  private prepareAssembly(sides: boolean): AssemblyBuffers {
    const assembly = this.scene.assembly;
    this.assemblyBuffers ??= new AssemblyBuffers(this.gl);
    const looks = this.scene.lookRevision;
    const uploaded = this.assemblyUploaded;
    if (uploaded?.assembly !== assembly.revision || uploaded.looks !== looks) {
      const layout = layOutAssembly(assembly.placed(), assembly.placements, this.scene.placementLookRow);
      this.assemblyBuffers.upload(layout, (unit) => this.scene.unitLookRows(unit), uploaded?.looks !== looks);
      this.assemblyUploaded = { assembly: assembly.revision, looks };
    }
    if (sides) {
      this.assemblyBuffers.uploadTriangleSides();
    }
    return this.assemblyBuffers;
  }

  /**
   * The GPU copy of the base planes and the construction planes, brought up to date, or none without planes. Uploaded
   * again when the base planes, the emphasis, their size or the active geometry (which holds the construction planes)
   * changed.
   */
  private preparePlanes(): PlaneBuffers | null {
    const shapes = this.scene.planeShapes();
    if (shapes.length === 0) {
      return null;
    }
    const key = `${this.scene.planeRevision}:${this.scene.emphasisRevision}:${this.scene.planeHalfSize()}`;
    const geometry = this.scene.activeGeometry();
    if (this.planesUploaded?.key !== key || this.planesUploaded.geometry !== geometry) {
      this.planeBuffers.upload(shapes, (owner) => this.scene.codeOfPlane(owner));
      this.planesUploaded = { key, geometry };
    }
    return this.planeBuffers;
  }

  /** The GPU copy of the debug values, brought up to date, or none without debug values. */
  private prepareDebug(): DebugBuffers | null {
    const debug = this.scene.debug;
    if (debug === null) {
      return null;
    }
    this.debugBuffers ??= new DebugBuffers(this.gl);
    if (this.debugUploaded !== debug) {
      this.debugBuffers.upload(debug);
      this.debugUploaded = debug;
    }
    return this.debugBuffers;
  }

  /** The GPU copy of the cage and its surface, made at the first use with the display and emphasis given so far. */
  private cageGpu(): CageBuffers {
    if (this.cageBuffers === null) {
      this.cageBuffers = new CageBuffers(this.gl, this.theme);
      this.cageBuffers.setDisplay(this.scene.cage.display);
      this.cageBuffers.setEmphasis(this.cageEmphasis);
    }
    return this.cageBuffers;
  }

  /** The GPU copy of the marks of the analyses, brought up to date, or none without marks. */
  private prepareMarks(): MarkBuffers | null {
    const marks = this.scene.marks;
    if (marks === null) {
      return null;
    }
    this.markBuffers ??= new MarkBuffers(this.gl);
    if (this.marksUploaded !== marks) {
      this.markBuffers.upload(marks);
      this.marksUploaded = marks;
    }
    return this.markBuffers;
  }

  /** Asks for an animation frame unless one is asked for already. */
  private requestFrame(): void {
    if (this.frameRequest !== null) {
      return;
    }
    this.frameRequest = requestAnimationFrame(() => {
      this.frameRequest = null;
      this.advanceFrame();
    });
  }

  /**
   * The work of one animation frame: advances what waits for the browser and for the GPU (see `Renderer.advance`),
   * draws the model if something it shows changed or a program a draw fell back from became ready, paints the overlay
   * if something it shows changed or the model was drawn, and asks for the next frame while a draw, a transition or
   * anything else waits. A draw of the model waits while the GPU has not finished the frames it was given (see
   * `Renderer.acceptsFrame`) unless `urgent`: the changes that come meanwhile share the draw that follows. The overlay
   * does not wait: what the UI hits is painted there and must not wait for a GPU that is behind. Without its graphics
   * context the view does nothing.
   */
  private advanceFrame(urgent = false): void {
    if (this.contextLost) {
      return;
    }
    this.tellPixelSize();
    if (this.renderer.advance()) {
      this.drawRequested = true;
    }
    const now = performance.now();
    const animation = this.animation;
    const pose = animation === null ? this.pose : animation.poseAt(now);
    if (animation?.isDone(now) === true) {
      this.animation = null;
    }
    const draws = this.drawRequested && (urgent || this.renderer.acceptsFrame);
    if (draws) {
      this.drawRequested = false;
      this.drawModel(pose);
    }
    if (draws || this.paintRequested) {
      this.paintRequested = false;
      this.paint(pose);
    }
    // A transition shows its next pose in the next frame.
    if (this.animation !== null) {
      this.requestDraw();
    }
    if (this.drawRequested || this.renderer.pending) {
      this.requestFrame();
    }
  }

  /**
   * Tells the listeners the size of a pixel on the model when it differs from the one they were told last. It follows
   * the camera and the viewport of every animation frame, not the frames drawn: what the UI hits and sizes by it
   * (handles, the quality of meshes) must not wait for a GPU that is behind.
   */
  private tellPixelSize(): void {
    const pixel = pixelSize(this.currentPose(), this.viewport);
    if (pixel === this.toldPixel) {
      return;
    }
    this.toldPixel = pixel;
    for (const listener of this.pixelListeners) {
      listener(pixel);
    }
  }

  /** Draws the model as seen from `pose`. */
  private drawModel(pose: CameraPose): void {
    const reach = depthReach(pose, this.scene.sceneBounds());
    const activeGeometry = this.scene.activeGeometry();
    const ghost = this.scene.ghostGeometry();
    const references = this.scene.referenceOverlays();
    const sides = drawsTriangleSides(this.displayStyle);
    const role = this.scene.assemblyRole;
    const assembly = role === null ? null : this.prepareAssembly(sides);
    this.renderer.draw({
      pose,
      viewport: this.viewport,
      width: this.canvases.model.width,
      height: this.canvases.model.height,
      reach,
      style: this.displayStyle,
      active:
        role === 'model' && assembly !== null
          ? { buffers: assembly, faceBounds: this.scene.assembly.bounds() }
          : {
              buffers: this.prepare(
                activeGeometry,
                this.scene.activeView,
                sides ? this.scene.activeTriangleSides() : null,
              ),
              faceBounds: activeGeometry.faceBounds,
            },
      context: role === 'context' ? assembly : null,
      ghost: ghost === null ? null : this.prepare(ghost, 'ghost', null),
      references: references.map((layer) => this.prepare(layer.geometry, layer.key, null)),
      planes: this.preparePlanes(),
      debug: this.prepareDebug(),
      marks: this.prepareMarks(),
      cage: this.cageBuffers,
      looks: this.scene.lookTable(),
      section: this.section,
      analysis: this.analysis,
      lighting: this.lighting,
    });
  }

  /**
   * Paints the overlay as seen from `pose`: what the scene marks (vertices, points, labels, markers), the view selector
   * and every painter of the UI; then tells the view selector which view the pointer is over, if that changed.
   */
  private paint(pose: CameraPose): void {
    const reach = depthReach(pose, this.scene.sceneBounds());
    const activeGeometry = this.scene.activeGeometry();
    const references = this.scene.referenceOverlays();
    // The camera may have moved under a pointer that rests: the face under it is found again for every frame.
    const selector = this.selector;
    const selectorFaces = selector === null ? [] : this.selectorFaces(pose);
    const pointedBefore = selector?.highlighted ?? null;
    if (selector !== null) {
      selector.highlighted = this.selectorViewUnderPointer(selector, selectorFaces);
    }
    const projection = new ScreenProjection(pose, this.viewport);
    const pixel = pixelSize(pose, this.viewport);
    // Set up for the first painter that asks: most frames ask nothing, and the picked view may not be assembled.
    let hides: ((point: Vec3) => boolean) | null = null;
    const occluded = (point: Vec3): boolean => {
      hides ??= this.occlusionFrom({ pose, viewport: this.viewport, reach });
      return hides(point);
    };
    paintOverlay(
      overlayContext(this.overlay, projection, reach, pixel, occluded, this.theme),
      this.pixelRatio,
      projection,
      {
        vertices:
          references.length === 0
            ? activeGeometry.vertices
            : [...activeGeometry.vertices, ...references.flatMap((layer) => layer.geometry.vertices)],
        pickablePoints: [
          ...(this.pickable.has('sketchPoint') ? activeGeometry.sketchPoints : []),
          ...(this.pickable.has('curvePoint') ? activeGeometry.curvePoints : []),
        ],
        constructionPoints: activeGeometry.points,
        codeOf: (name) => this.scene.codeOfName(name),
        debug: this.scene.debug,
        pixel,
        originShown: this.originShown,
        planeLabels: this.planeLabels(),
        axisLabels: this.axisLabels,
        errorMarkers: this.errorMarkers,
        selector: selector === null ? null : { faces: selectorFaces, highlighted: selector.highlighted },
      },
      this.painters.keys(),
    );
    // Told last, with the overlay painted: what the UI does about it may ask the viewer for anything.
    if (selector !== null && selector.highlighted !== pointedBefore) {
      selector.pointed(selector.highlighted);
    }
  }
}

/**
 * Creates the viewer on its canvases: the model canvas below, the overlay canvas above it at the same size; both are
 * sized by the UI's layout (CSS), the viewer sizes their drawing buffers to it in [`Viewer.resize`]. Navigation listens
 * on the overlay canvas.
 *
 * # Errors
 * Throws `ViewerUnavailableError` without WebGL2, floating-point render targets or a 2D context for the overlay.
 */
export const createViewer: CreateViewer = (canvases, settings) => new ViewerImpl(canvases, settings);

/**
 * Creates the viewer as [`createViewer`] does, or none where the browser cannot run it (see its errors), so that the
 * page can show that the 3D view is unavailable instead of failing.
 *
 * # Errors
 * Any error of the viewer other than `ViewerUnavailableError` is a bug and propagates.
 */
export function availableViewer(...args: Parameters<CreateViewer>): Viewer | null {
  try {
    return createViewer(...args);
  } catch (error) {
    if (error instanceof ViewerUnavailableError) {
      return null;
    }
    throw error;
  }
}
