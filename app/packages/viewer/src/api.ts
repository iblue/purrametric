// The public interface of the viewer: what the UI may ask of the 3D view, and the helpers with which the UI draws on
// the overlay in the marks and colours of the view (pure functions and constants, without WebGL). The viewer draws the
// model views the kernel sends, picks objects under the pointer and draws overlays (sketches, previews, markers); it
// knows nothing of React, the store or the kernel's requests. The UI imports only this module; the implementation
// (`createViewer`) is injected.
import type {
  BasePlane,
  BasePlaneView,
  BuildDirection,
  DebugObject,
  DebugValue,
  FrameView,
  LookAxis,
  LookView,
  ModelViews,
  NameId,
  Revived,
  ViewKind,
} from '@purrametric/protocol';

/** A point or direction in world coordinates, millimetres. */
export type Vec3 = readonly [number, number, number];

/** An sRGB colour with opacity, components in [0, 1], the opacity last. */
export type Rgba = readonly [number, number, number, number];

/** A position on the canvas in CSS pixels, origin top left. */
export interface ScreenPoint {
  readonly x: number;
  readonly y: number;
}

/** The shape of an arrowhead on the screen, in CSS pixels. */
export interface ArrowHeadShape {
  /** How far its base lies back from the tip along the shaft. */
  readonly length: number;
  /** Half its width at the base. */
  readonly halfWidth: number;
}

/**
 * The kinds of named objects of the model the viewer can pick. A construction plane (`plane`) is named by its plane
 * feature, a construction point (`point`) by its point feature, a construction curve (`curve`) by its feature, e.g. a
 * helix. A piece of a curve of a sketch (`sketchPiece`) is the curve between two neighbouring points of the sketch on
 * it; where pieces are pickable, a curve without such a point inside its range is its own only piece and is picked as
 * `sketchCurve`. A piece of an edge (`edgePiece`) is the edge between two neighbouring points sketches put on it;
 * where pieces of edges are pickable, an edge without such a point is its own only piece and is picked as `edge`.
 */
export type ModelPickKind =
  | 'face'
  | 'edge'
  | 'edgePiece'
  | 'vertex'
  | 'region'
  | 'sketchCurve'
  | 'sketchPiece'
  | 'sketchPoint'
  | 'plane'
  | 'point'
  | 'curve';

/**
 * The kinds of objects the viewer can pick: objects of the model, the base planes, the origin of the world, and the
 * shapes of debug values.
 */
export type PickKind = ModelPickKind | 'basePlane' | 'origin' | 'debug';

/** What lies under the pointer. */
export type PickHit = ModelHit | BasePlaneHit | OriginHit | DebugHit;

/** The origin of the world under the pointer. */
export interface OriginHit {
  readonly kind: 'origin';
  /** The point hit, in world coordinates: the origin. */
  readonly point: Vec3;
}

/** A named object of the model under the pointer. */
export interface ModelHit {
  readonly kind: ModelPickKind;
  /** The object's name. For a sketch curve, the entity's name. */
  readonly name: NameId;
  /** The point hit, in world coordinates. */
  readonly point: Vec3;
}

/**
 * A face under the pointer, whatever is pickable: the point hit and the triangle of the face's mesh it lies in, by its
 * place among the triangles of the mesh the view was given (three corner indices each).
 */
export interface FaceHit {
  readonly name: NameId;
  /** The point hit, in world coordinates. */
  readonly point: Vec3;
  readonly triangle: number;
}

/** A base plane under the pointer. Base planes are values of the kernel, not objects with names. */
export interface BasePlaneHit {
  readonly kind: 'basePlane';
  readonly plane: BasePlane;
  /** The point hit, in world coordinates. */
  readonly point: Vec3;
}

/**
 * How a debug value is drawn. `free`: over everything, its triangles translucent also behind the model, for values in
 * the middle of a body or away from it (what a debugger draws). `onModel`: on the model's faces, as its edges are,
 * hidden where a face lies in front, its lines thin, its points as dots and its triangles not filled, for the mesh of
 * an object of the model itself, whose own faces show where it lies (what an inspector draws).
 */
export type DebugPlacement = 'free' | 'onModel';

/** A debug value to show, with how it is drawn. */
export interface ShownDebugValue {
  readonly value: Revived<DebugValue>;
  readonly placement: DebugPlacement;
}

/** A shape of a debug value under the pointer (see [`Viewer.setDebug`]). */
export interface DebugHit {
  readonly kind: 'debug';
  /** The index of the value in the values shown. */
  readonly value: number;
  /** The index of the shape in its value. */
  readonly shape: number;
  /** The object of the kernel's world the shape draws, or none for geometry without topology. */
  readonly object: Revived<DebugObject> | null;
  /** The point hit, in world coordinates. */
  readonly point: Vec3;
}

/**
 * The directions the viewer can turn the view to by name, 26 in all: straight at one of the six sides of the model
 * (`front` … `bottom`), from between two adjacent sides, which are then seen at the same angle (`frontTop`: front and
 * top), and from between three (the isometric views: `isometric` from front, right and top, the others named by their
 * sides). The world's z axis stays as near to up on the screen as the direction allows.
 */
export type StandardView =
  | 'front'
  | 'back'
  | 'left'
  | 'right'
  | 'top'
  | 'bottom'
  | 'frontLeft'
  | 'frontRight'
  | 'backLeft'
  | 'backRight'
  | 'frontTop'
  | 'frontBottom'
  | 'backTop'
  | 'backBottom'
  | 'leftTop'
  | 'leftBottom'
  | 'rightTop'
  | 'rightBottom'
  | 'isometric'
  | 'isometricFrontLeftTop'
  | 'isometricBackRightTop'
  | 'isometricBackLeftTop'
  | 'isometricFrontRightBottom'
  | 'isometricFrontLeftBottom'
  | 'isometricBackRightBottom'
  | 'isometricBackLeftBottom';

/**
 * The view selector while the viewer shows it (see [`Viewer.showViewSelector`]): a cube around the model with its edges
 * and corners cut off, one face for each standard view. Invariant: after `close` the other methods do nothing and find
 * nothing.
 */
export interface ViewSelector {
  /**
   * The view of the face of the selector under a screen position, or none beside its faces: of the face nearest to the
   * viewer, or with `behind` of the nearest one that is seen from inside (a face at the back of the cube, or a side
   * moved apart from it), which a face in front may cover.
   *
   * # Cost
   * Constant: the 26 faces are laid out for the camera of the moment.
   */
  viewAt(at: ScreenPoint, behind: boolean): StandardView | null;
  /**
   * Says where the pointer is on the view, and whether it reaches behind the nearest face (as `behind` of `viewAt`), or
   * with none that it is not on the view. The face under it is drawn in the colour of the hover, and stays the one
   * under the pointer while the camera moves under it. Returns the view of that face, or none beside the faces.
   */
  point(at: ScreenPoint | null, behind: boolean): StandardView | null;
  /**
   * Removes the selector. The camera glides back to where it was when the selector was shown, unless it was moved
   * meanwhile (by the navigation, a standard view, a fit): then it stays.
   */
  close(): void;
}

/**
 * How the model's faces and edges are drawn. `shadedWithEdges`: the faces shaded, the edges on them where no face lies
 * in front. `shadedWithEdgesAndTriangles`: as `shadedWithEdges`, with the sides of the triangles of the meshes the
 * viewer holds drawn thin over the faces, so that the tessellation the kernel sent is seen as it is. `shaded`: the
 * faces shaded, only the emphasized edges on them (e.g. the hovered one). `wireframe`: no faces, every edge, also those
 * at the back; faces still hide nothing from picking then, as they are not seen.
 */
export type DisplayStyle = 'shadedWithEdges' | 'shadedWithEdgesAndTriangles' | 'shaded' | 'wireframe';

/** The looks of the library, by their key, which the kernel stores as a look's material. */
export type LookId =
  | 'abs'
  | 'pla'
  | 'resin'
  | 'sls'
  | 'aluBlasted'
  | 'aluBrushed'
  | 'aluPolished'
  | 'anodized'
  | 'chrome'
  | 'gold'
  | 'goldMatte'
  | 'copper'
  | 'copperMatte'
  | 'copperEnamelled'
  | 'brass'
  | 'brassMatte'
  | 'stainlessBrushed'
  | 'stainless'
  | 'steel'
  | 'castIron'
  | 'titanium'
  | 'aluMilled'
  | 'steelMilled'
  | 'stainlessMilled'
  | 'aluTurned'
  | 'brassTurned'
  | 'steelTurned'
  | 'plasticGlossy'
  | 'plasticMatte'
  | 'rubber'
  | 'carpaint'
  | 'carbon'
  | 'glass'
  | 'glassTinted'
  | 'glassFrosted'
  | 'diamond'
  | 'acrylic'
  | 'marble'
  | 'wood'
  | 'ceramic'
  | 'paint';

/** The groups of the library: prints, metals, machined metals, plastics and coatings, glass, others. */
export type LookGroup = 'print' | 'metal' | 'machined' | 'plastic' | 'glass' | 'other';

/**
 * What a look's axis means, which names its field in the UI: the direction of brushing, the axis of a milling cutter,
 * the axis of turning, the direction of a wood's grain, the run of a marble's veins.
 */
export type LookAxisKind = 'brush' | 'tool' | 'turn' | 'grain' | 'veins';

/**
 * A look as the kernel stores it: a key of the library and the settings the user chose, each none for the library's
 * default; the colour is linear RGB. Settings a look does not take are ignored; an unknown material is shown as paint.
 */
export type Look = Revived<LookView>;

export type { BuildDirection, LookAxis };

/** What a look of the library lets the user set, with the library's defaults. */
export interface LookProperties {
  readonly group: LookGroup;
  /** The default colour, sRGB packed. */
  readonly color: number;
  /** The colours offered, sRGB packed; none for a look of a fixed colour. */
  readonly tints: readonly number[] | null;
  /** The default layer height in millimetres of a print, which also takes a build direction; none for others. */
  readonly layer: number | null;
  /** The axis of a look with one: what it means and its default. */
  readonly axis: { readonly kind: LookAxisKind; readonly default: LookAxis } | null;
  /** The default cutter diameter in millimetres of a milled look. */
  readonly toolDiameter: number | null;
  /** The texture size in millimetres of a look with a texture, and what the UI calls it. */
  readonly scale: { readonly size: number; readonly label: 'textureSize' | 'flakeSize' } | null;
  /** The default roughness. */
  readonly roughness: number;
}

/**
 * A section through the model: the points p with `normal · p > offset` are cut away, those on the other side kept.
 * Invariant: the normal is finite and not zero (its length need not be 1), the offset finite.
 */
export interface Section {
  readonly normal: Vec3;
  readonly offset: number;
}

/**
 * Zebra stripes: the reflection of a room of parallel stripes (`reflection`, fixed to the view, so that the stripes
 * flow over the faces as the view turns) or isophotes (`isophote`, fixed to the model: lines of equal angle between the
 * normal and a light direction). A kink of the faces breaks the stripes, a jump of curvature bends them sharply.
 */
export interface ZebraAnalysis {
  readonly kind: 'zebra';
  readonly mode: 'reflection' | 'isophote';
  /** The direction of the light of isophotes, in world coordinates (any length but zero); unused for reflections. */
  readonly light: Vec3;
  /** The number of stripes over half a turn of the normal, ≥ 1. */
  readonly stripes: number;
  /** The share of a stripe that is dark, in (0, 1). */
  readonly width: number;
  /** Turns the reflected stripes a quarter, from across the view to along it. */
  readonly turned: boolean;
}

/**
 * Draft analysis: every face in the colour of the angle between its normal and the pull direction: at least `angle`
 * towards the pull positive, at least `angle` away from it negative, between them in need of draft (see
 * `DRAFT_CSS_COLORS`).
 */
export interface DraftAnalysis {
  readonly kind: 'draft';
  /** The pull direction, in world coordinates (any length but zero). */
  readonly pull: Vec3;
  /** The least draft angle, in radians, in [0, π/2). */
  readonly angle: number;
}

/**
 * The quantity a curvature map shows: the Gaussian curvature k1·k2 (1/mm²), the mean curvature (k1 + k2)/2, the
 * largest or the smallest principal curvature (1/mm), or the smallest radius 1/max(|k1|, |k2|) (mm).
 */
export type CurvatureQuantity = 'gaussian' | 'mean' | 'max' | 'min' | 'radius';

/** A range of values of an analysis. Invariant: `min` < `max`, both finite. */
export interface ValueRange {
  readonly min: number;
  readonly max: number;
}

/**
 * Curvature map: the faces coloured by a quantity of their principal curvatures on the ramp of `CURVATURE_RAMP_CSS`
 * over `range` (see `curvaturePosition`), the curvatures interpolated over the triangles. Faces without values are
 * grey (`CURVATURE_NONE_CSS`); flat regions of the radius white (`CURVATURE_FLAT_CSS`).
 */
export interface CurvatureAnalysis {
  readonly kind: 'curvature';
  readonly quantity: CurvatureQuantity;
  readonly range: ValueRange;
  /** The number of bands the ramp is cut into, 0 for a continuous ramp. */
  readonly bands: number;
  /**
   * The principal curvatures k1 ≥ k2 at the points of each face's mesh, by face name: two floats per point, in the
   * order of the points of the mesh the viewer shows, signed positive where the face bulges out. A face whose values
   * do not match its mesh (sent for an earlier mesh) is shown without values.
   */
  readonly values: ReadonlyMap<NameId, Float32Array>;
}

/** What the strain tint shows: the relative change of a length, or the change of an angle (radians). */
export type StrainQuantity = 'length' | 'angle';

/**
 * Strain tint: the faces of a Surface Sketch laid flat, coloured by how much the flat changes them, from no change
 * (`STRAIN_RAMP_CSS` first) to `largest` (last) and beyond it (see `strainPosition`), the changes interpolated over the
 * triangles. Faces without values are drawn untinted.
 */
export interface StrainAnalysis {
  readonly kind: 'strain';
  readonly quantity: StrainQuantity;
  /** The change that the tint shows fully, in the unit of the quantity. Invariant: finite and positive. */
  readonly largest: number;
  /**
   * The changes at the points of each face's mesh, by face name: two floats per point, the relative change of a length
   * and the change of an angle in radians, in the order of the points of the mesh the viewer shows. A face whose
   * values do not match its mesh is shown without values.
   */
  readonly values: ReadonlyMap<NameId, Float32Array>;
}

/** An analysis that colours the faces, one at a time. */
export type FaceAnalysis = ZebraAnalysis | DraftAnalysis | CurvatureAnalysis | StrainAnalysis;

/** How the marks of an analysis are drawn. */
export interface MarkStyle {
  readonly color: Rgba;
  /** The width of a line, or the diameter of a point, in CSS pixels. */
  readonly width: number;
  /**
   * The length of a dash and of the gap after it in CSS pixels, for a dashed line; solid without. The dashes start
   * anew at every point of a polyline.
   */
  readonly dash?: readonly [number, number];
  /**
   * What faces in front of a mark do: `hidden` hides it there; `faint` shows it there fainter and thinner, so that a
   * mark on the back of the model is still found. Hidden without.
   */
  readonly behind?: 'hidden' | 'faint';
}

/** A polyline of an analysis in world coordinates (a tooth or the envelope of a comb, an edge, a measured distance). */
export interface MarkLine {
  readonly points: readonly Vec3[];
  readonly style: MarkStyle;
}

/** A point of an analysis in world coordinates, drawn as a round dot. */
export interface MarkPoint {
  readonly point: Vec3;
  readonly style: MarkStyle;
}

/** The marks of the analyses on the model, drawn with depth, so that the model hides them where it lies in front. */
export interface AnalysisMarks {
  readonly lines: readonly MarkLine[];
  readonly points: readonly MarkPoint[];
}

/**
 * The lighting of the shaded faces: the studio's light, fixed to the view, and a key light that casts the shadows. The
 * default (`DEFAULT_LIGHTING`) is the studio as calibrated; the settings the UI may offer lie in `LIGHTING_RANGES`, and
 * the viewer clamps each to its range (a value that is not finite counts as the default's).
 */
export interface Lighting {
  /** The brightness, in stops: the light is multiplied by two to this power before tone mapping. */
  readonly exposure: number;
  /**
   * The direction of the key light about the view's vertical axis, in radians: 0 from straight in front (from the
   * viewer), positive turning it to the right of the view, ±π from behind the model.
   */
  readonly keyAzimuth: number;
  /** The height of the key light above the view's horizontal plane, in radians: π/2 from straight above. */
  readonly keyElevation: number;
  /** The strength of the key light, a factor on its calibrated radiance; 0 turns it off. */
  readonly keyStrength: number;
  /** The strength of the studio's light (the diffuse fill and the reflections), a factor; 0 turns it off. */
  readonly environment: number;
  /** Whether the key light casts shadows. */
  readonly shadows: boolean;
  /** Whether corners and gaps are darkened by ambient occlusion. */
  readonly ambientOcclusion: boolean;
}

/** The ranges of the numeric settings of a `Lighting`, for the UI's controls. */
export type LightingRanges = Readonly<
  Record<'exposure' | 'keyAzimuth' | 'keyElevation' | 'keyStrength' | 'environment', ValueRange>
>;

/**
 * How an object is emphasized: hovered, selected, in an error, offered to pick (e.g. a Face a Surface Sketch can take
 * next), or faded behind what the user works on.
 */
export type Emphasis = 'hover' | 'selected' | 'error' | 'offered' | 'faded';

/** Objects to emphasize, by name. */
export interface EmphasisSet {
  readonly emphasis: Emphasis;
  readonly names: readonly NameId[];
  /** Draws the names from this view over the model, even where the active view has them or hides them. */
  readonly view?: ViewKind;
  /** Base planes to emphasize; they are values, not objects with names. None if absent. */
  readonly basePlanes?: readonly BasePlane[];
}

/** The labels of the axes x, y and z, in this order. */
export type AxisLabels = readonly [string, string, string];

/** The labels of the base planes, by plane. */
export type BasePlaneLabels = Readonly<Record<BasePlane, string>>;

/** Draws into the overlay, called on every frame the viewer renders. */
export type OverlayPainter = (overlay: OverlayContext) => void;

/** Drawing on the 2D overlay above the model, at positions given in world or frame coordinates. */
export interface OverlayContext {
  /** The canvas's 2D context, in CSS pixels. */
  readonly context: CanvasRenderingContext2D;
  /**
   * The screen position of a point, or none if it lies behind the camera. The point is in the coordinates of
   * `frame` if one is given (e.g. a sketch's own coordinates), else in world coordinates.
   */
  project(point: Vec3, frame?: Revived<FrameView>): ScreenPoint | null;
  /**
   * The size of one CSS pixel in world units (and in those of a frame, which keeps lengths), for marks of a size on the
   * screen.
   */
  readonly pixel: number;
}

/** The 3D view. One instance per canvas. */
export interface Viewer {
  /**
   * Shows the model views as the store composed them from the kernel's changes. A face whose mesh is the one shown
   * keeps what the viewer derived from it; the same views again change nothing. Faces are shown in the looks of the
   * views, as the kernel resolved the part's appearance; faces without one keep the default look of their body
   * (`DEFAULT_SOLID_LOOK`, `DEFAULT_SHEET_LOOK`). Looks whose shading is still being compiled are shown without their
   * pattern until it is ready.
   *
   * # Cost
   * O(f) for f faces whose meshes changed; when the looks changed, O(f + l) for f faces with a look and l distinct
   * looks, and the slot states of the views are written anew.
   */
  setModelViews(views: ModelViews): void;
  /** Chooses the view that is drawn shaded and picked; the main view until chosen. */
  setActiveView(kind: ViewKind): void;
  /** Picks only this source view; null follows the shaded view. Overlays never participate. */
  setPickView(kind: ViewKind | null): void;
  /** Shows the named changed objects as translucent, unpickable overlays; empty hides them. */
  setGhost(names: readonly NameId[]): void;
  /** Source geometry for hovered references missing from the active view; none outside an edit. */
  setReferenceView(kind: ViewKind | null): void;
  /** Chooses how the model's faces and edges are drawn; shaded with edges until chosen. */
  setDisplayStyle(style: DisplayStyle): void;
  /** Shows or hides the origin of the world. Shown until hidden. */
  setOriginShown(shown: boolean): void;
  /** Labels the axes of the triad in the corner of the view, in the UI's language. Unlabelled until labelled. */
  setAxisLabels(labels: AxisLabels): void;
  /**
   * Labels the base planes in the UI's language: each shown plane carries its label in its corner nearest the top
   * left of the view, unless the view looks along it. Unlabelled until labelled.
   */
  setBasePlaneLabels(labels: BasePlaneLabels): void;
  /**
   * Shows or hides the model (the active view), e.g. so that the debug values are seen without the part;
   * base planes and debug values stay. Shown until hidden.
   */
  setModelShown(shown: boolean): void;
  /** Replaces the emphasized objects. Objects of earlier calls lose their emphasis. */
  setEmphasis(sets: readonly EmphasisSet[]): void;
  /**
   * Shows the faces in their looks, or with `false` every face in the default look of its body (`DEFAULT_SOLID_LOOK`,
   * `DEFAULT_SHEET_LOOK`) as if no appearance were set, previews included. The change shows in the next frame: the
   * shading of the default looks is always compiled. Shown until hidden.
   *
   * # Cost
   * The slot states of the views are written anew: O(s) for s objects.
   */
  setMaterialsShown(shown: boolean): void;
  /**
   * Lights the shaded faces as `lighting` says (see `Lighting`), in the next frame; `DEFAULT_LIGHTING` until set. The
   * swatches of looks stay in the default lighting, so that they do not change with the view.
   *
   * # Cost
   * Uniforms only, no shader is compiled; the shadow is rendered every frame anyway.
   */
  setLighting(lighting: Lighting): void;
  /**
   * Shows faces in other looks than those of the model views while a dialog of the appearance is open, without the kernel:
   * the faces named here take these looks; none ends the preview.
   *
   * # Cost
   * The look table is written anew (a record per distinct look); the slot states only where a face changes its row
   * in it, so that a continuous setting (roughness, colour, texture size) of a previewed look costs no more. A look
   * whose features have no compiled shading yet shows without its pattern until it is ready.
   */
  previewLooks(looks: ReadonlyMap<NameId, Look> | null): void;
  /**
   * The swatch of a look for the library of the appearance: a sphere in the look in the studio light, on a transparent
   * background, as a PNG data URL of `size` CSS pixels at the device's pixel ratio. It comes in a frame once the
   * look's shading is compiled, never in a plainer shading; until then the UI shows a placeholder (e.g. a dot
   * in `lookColor`). The same look (by its settings) at the same size gives the same promise, rendered once; a frame
   * renders a few swatches at most, so that a library asked for at once does not block the main thread.
   *
   * # Preconditions
   * `size` > 0.
   *
   * # Errors
   * Throws `ViewerBug` for another size. The promise is rejected when the viewer is disposed before the swatch is
   * rendered.
   *
   * # Cost
   * Per swatch one offscreen draw of a sphere at twice the size (more with glass), a read of its pixels and a PNG.
   */
  lookSwatch(look: Look, size: number): Promise<string>;
  /**
   * Marks the places of errors, in world coordinates, each with a crosshair in the colour of errors above everything
   * else of the view; the marks of earlier calls go. None until set.
   */
  setErrorMarkers(positions: readonly Vec3[]): void;
  /**
   * Cuts the model by a section, or shows it whole with none. Faces, edges, the ghost, regions and sketch curves are
   * cut away on the removed side; the back faces of solids seen through the cut are drawn flat in the colour of caps
   * (those of sheets are not: a sheet has no inside), at the plane of the section, so that the caps hide the edges
   * and faces behind them while the edges in the plane stay seen; base planes, debug values placed freely and the
   * overlay are not cut. Picking and `occluded` ignore what is cut away and meet the caps at the plane. None until
   * set.
   *
   * # Preconditions
   * The section's normal is finite and not zero, its offset finite.
   *
   * # Errors
   * Throws `ViewerBug` otherwise.
   */
  setSection(section: Section | null): void;
  /**
   * Colours the faces by an analysis instead of their looks, or shows the looks again with none: the shown faces and
   * the ghost of a change (faint where the model lies in front of it). Until the analysis's shading is compiled, the faces
   * keep their shading. None until set.
   *
   * # Cost
   * A curvature map uploads 12 bytes per corner of the faces when its values or the meshes change; a map built anew
   * around the same arrays of values by face is not uploaded again. A change of the emphasis rewrites no values.
   */
  setFaceAnalysis(analysis: FaceAnalysis | null): void;
  /**
   * Shows the marks of the analyses (combs, the edges and plots of continuity, the line of a measure) as lines and
   * points with depth, or hides them with none. They are cut by the section; what labels them the UI draws with
   * `addOverlay`, e.g. hidden where `occluded` says the model lies in front. None until set.
   *
   * # Cost
   * One draw per distinct style (two where the marks show behind the faces), one upload when they change.
   */
  setAnalysisMarks(marks: AnalysisMarks | null): void;
  /**
   * Whether the faces of the shown model (as they are picked, without what the section cuts away) lie in front of a
   * point in world coordinates, beyond a few pixels of depth, as seen now; e.g. to hide the label of a mark there.
   *
   * # Cost
   * O(t) for the t triangles of the faces whose boxes the ray to the point passes.
   */
  occluded(point: Vec3): boolean;
  /** Restricts picking to the given kinds; an empty list turns picking off. */
  setPickable(kinds: readonly PickKind[]): void;
  /** The pickable object under a screen position, nearest to the camera, or none. */
  pick(at: ScreenPoint): PickHit | null;
  /**
   * The face under a screen position, nearest to the camera, as the view shows it (a section cuts it as it cuts the
   * view), whatever is pickable, with the triangle of its mesh; none where no face lies there. The sketcher finds the
   * pointer on the Faces of a Surface Sketch with it.
   *
   * # Cost
   * O(t) for the t triangles of the faces whose boxes the ray passes.
   */
  faceAt(at: ScreenPoint): FaceHit | null;
  /**
   * The point where the ray through a screen position meets the plane z = 0 of a frame, in the frame's coordinates
   * (z = 0), or none if the ray is parallel to the plane. The sketcher turns pointer positions into sketch coordinates
   * with it.
   */
  pointInFrame(at: ScreenPoint, frame: Revived<FrameView>): Vec3 | null;
  /**
   * The point of the straight line through `origin` along the unit vector `direction` (world coordinates) that lies
   * nearest to the ray through a screen position, or none if the line runs along the ray. The 3D sketcher follows an
   * axis through the last point with it.
   */
  pointOnLine(at: ScreenPoint, origin: Vec3, direction: Vec3): Vec3 | null;
  /** The unit direction the camera looks along, in world coordinates. */
  viewDirection(): Vec3;
  /**
   * The screen position of a point in world coordinates, or in those of `frame` if one is given, as the overlay
   * projects it; none if it lies behind the camera. The sketcher finds with it where a picked vertex of the model is
   * seen in the sketch's plane.
   */
  project(point: Vec3, frame?: Revived<FrameView>): ScreenPoint | null;
  /**
   * Shows the base planes (drawn translucent and pickable as 'basePlane'), or hides them with an empty list. The
   * construction planes of the model views are drawn alike, of the same size, and pickable as 'plane'.
   */
  setBasePlanes(planes: readonly Revived<BasePlaneView>[]): void;
  /**
   * Shows or hides the construction planes of the active view, e.g. hidden while a sketch is edited, as the base
   * planes are then: a plane in the plane of the sketch would lie over it. Shown until hidden.
   */
  setConstructionPlanesShown(shown: boolean): void;
  /**
   * Shows debug values (values of the kernel drawn for developers), each in its own colour as its placement says and
   * pickable as 'debug', or hides them with an empty list. Fits and orbits take them into account.
   */
  setDebug(values: readonly ShownDebugValue[]): void;
  /** Adds a painter for the overlay; returns the function that removes it. */
  addOverlay(painter: OverlayPainter): () => void;
  /** Turns the camera to look along a standard direction and fits the model. */
  showStandardView(view: StandardView): void;
  /**
   * Shows the view selector around what a fit shows (the model, or without one the planes) and glides the camera back,
   * keeping its direction, until the whole selector is seen. The selector is drawn above everything else of the view
   * and turns with it; while it is shown, Alt with the left button does not move the view (the UI reaches the faces at
   * the back with it, see [`ViewSelector.viewAt`]). What a click on a face does is the UI's part.
   *
   * `pointed` is called with the view of the face under the pointer, or none, whenever a frame finds another face
   * under the pointer than the one before: the camera moved under a pointer that rests (see [`ViewSelector.point`]).
   *
   * # Preconditions
   * No selector is shown.
   *
   * # Errors
   * Throws `ViewerBug` if a selector is shown already.
   *
   * # Cost
   * Constant per frame, whatever the size of the model: 26 faces of at most eight corners.
   */
  showViewSelector(pointed: (view: StandardView | null) => void): ViewSelector;
  /** Turns the camera to look straight at the plane of a frame, from the side of its normal. */
  lookAt(frame: Revived<FrameView>): void;
  /**
   * Turns the camera to where `camera` says, as smoothly as `lookAt`, its orientation normalized and its height kept
   * within the range of the viewer; e.g. back to where it looked from before a `lookAt`. A state that is no camera (a
   * number that is not finite, an orientation of length 0) is ignored.
   */
  turnTo(camera: CameraState): void;
  /** Fits the camera to the visible model. */
  fit(): void;
  /**
   * Where the camera looks from, at the end of a running transition. While the view selector is shown and the camera
   * was not moved, this is where it looked from before: the framing of the selector is not a view of the user's.
   */
  camera(): CameraState;
  /**
   * Calls `listener` with the size of one CSS pixel on the model, in millimetres, at once and on every frame in which it
   * changed (a zoom, every step of a transition, a resize), until the returned function is called. The store derives
   * the quality of the meshes from it.
   */
  onPixelSize(listener: (pixel: number) => void): () => void;
  /**
   * Puts the camera at once where `camera` says, its orientation normalized and its height kept within the range of
   * the viewer. A state that is no camera (a number that is not finite, an orientation of length 0) is ignored.
   */
  setCamera(camera: CameraState): void;
  /** Orbits, pans and zooms with pointer and wheel input on the canvas, until disposed. */
  enableNavigation(): void;
  /**
   * Adapts to a changed canvas size and renders the frame at once, so that the canvas never shows a cleared buffer;
   * called after layout and before paint, e.g. from a `ResizeObserver`.
   */
  resize(): void;
  /** Requests a new frame, e.g. after an overlay painter's data changed. */
  requestRender(): void;
  /** Releases the GPU resources and event listeners. */
  dispose(): void;
}

/**
 * Where the camera looks from, as a plain value: e.g. to keep the view across a reload of the page. The orientation is
 * a unit quaternion (x, y, z, w) from world axes to the camera's right, up and back directions; `target` is the point
 * in the middle of the view; `height` the world height the view shows, in millimetres.
 */
export interface CameraState {
  readonly orientation: readonly [number, number, number, number];
  readonly target: Vec3;
  readonly height: number;
}

/** The canvases a viewer draws on. */
export interface ViewerCanvases {
  /** The WebGL2 canvas for the model. */
  readonly model: HTMLCanvasElement;
  /** The 2D canvas above it for overlays. */
  readonly overlay: HTMLCanvasElement;
}

/** Creates the viewer on its canvases. Implemented by the viewer package. */
export type CreateViewer = (canvases: ViewerCanvases) => Viewer;

export { fillArrowHead, paintOriginAxes, strokeScreenPath } from './marks';
export * as vec3 from './math/vec3';
export { frameToWorld } from './math/frame';
export { CLICK_TOLERANCE_PX, staysClick } from './navigation';
export { CURVE_PICK_RADIUS, EDGE_PICK_RADIUS, POINT_PICK_RADIUS } from './pick/picking';
export {
  nearestOnScreen,
  nearestOnSegment,
  screenDelta,
  screenDistance,
  screenLength,
  segmentParameter,
} from './math/screen';
export {
  CURVATURE_FLAT_CSS,
  CURVATURE_NONE_CSS,
  CURVATURE_RAMP_CSS,
  cssHexColor,
  debugCssColor,
  DRAFT_CSS_COLORS,
  emphasisCssColor,
  ORIGIN_COLOR,
  parseCssHexColor,
  REGION_FILL_CSS,
  STRAIN_RAMP_CSS,
} from './render/palette';
export { strainPosition } from './render/strain';
export { CURVATURE_FLAT_LIMIT, curvaturePosition, curvatureValue } from './render/curvature';
export {
  DEFAULT_BUILD_DIRECTION,
  DEFAULT_SHEET_LOOK,
  DEFAULT_SOLID_LOOK,
  isLookId,
  LOOK_GROUPS,
  LOOK_IDS,
  lookColor,
  lookProperties,
  MIN_LAYER_HEIGHT,
  MIN_TOOL_DIAMETER,
  plainLook,
  SCALE_RANGE,
  switchLook,
} from './render/looks';
export { linearOfPacked, packedOfLinear } from './render/materials';
export { DEFAULT_LIGHTING, LIGHTING_RANGES } from './render/lighting';
