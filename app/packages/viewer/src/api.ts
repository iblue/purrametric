// The public interface of the viewer: what the UI may ask of the 3D view, and the helpers with which the UI draws on
// the overlay in the marks and colours of the view (pure functions and constants, without WebGL). The viewer draws the
// model views the kernel sends, picks objects under the pointer and draws overlays (sketches, previews, markers); it
// knows nothing of React, the store or the kernel's requests. The UI imports only this module; the implementation
// (`createViewer`) is injected.
import type {
  BasePlane,
  BasePlaneView,
  BuildDirection,
  ComposedView,
  DebugObject,
  DebugValue,
  FrameView,
  LookAxis,
  LookView,
  MeshObjectKind,
  ModelViews,
  NameId,
  PoseView,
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
  | 'curve'
  | 'curvePoint';

/**
 * The kinds of elements of a SubD control cage the viewer can pick (see [`Viewer.pickCage`]): a vertex, an edge or a
 * face of the cage, each named by the id the caller gave it.
 */
export type CagePickKind = 'cageVertex' | 'cageEdge' | 'cageFace';

/**
 * The kinds of objects of the placed definitions of an assembly the viewer can pick: their faces (`placement`), their
 * edges and their vertices. Each answers with a [`PlacementHit`].
 */
export type PlacementPickKind = 'placement' | 'placementEdge' | 'placementVertex';

/**
 * The kinds of objects the viewer can pick: objects of the model, the base planes, the origin of the world, the shapes
 * of debug values, the objects of placed definitions, and the elements of a cage. The elements of a cage are found only
 * by `pickCage` and `pickCageBox`, which answer in ids of the caller's (see [`CageHit`]), not in the names of the model;
 * `pick` takes no cage kind.
 */
export type PickKind = ModelPickKind | 'basePlane' | 'origin' | 'debug' | PlacementPickKind | CagePickKind;

/** What lies under the pointer. */
export type PickHit = ModelHit | BasePlaneHit | OriginHit | DebugHit | PlacementHit;

/**
 * An object of a placed definition of the assembly shown (see [`Viewer.setAssembly`]) under the pointer: the placement
 * by its index among the placements given, and the object by its kind and its name in the definition. A face is hit
 * where `placement` is pickable, an edge where `placementEdge` is, a vertex where `placementVertex` is.
 */
export interface PlacementHit {
  readonly kind: 'placement';
  readonly placement: number;
  readonly object: MeshObjectKind;
  readonly name: NameId;
  /** The point hit, in world coordinates. */
  readonly point: Vec3;
  /** The point hit, in the coordinates of the placed definition. */
  readonly local: Vec3;
}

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

/**
 * How the view changes between two states. `full`: the camera glides to a new view (`lookAt`, `turnTo`, `fit`, a
 * standard view, the framing of the view selector), so that the user stays oriented. `reduced`: it is there at once, as
 * the user's system asks for when moving pictures trouble the user.
 */
export type Motion = 'full' | 'reduced';

/**
 * The theme the view is drawn in. `light`: a bright background, the lines on it dark. `dark`: a dark background, the
 * lines that lie on it light. The faces keep their looks and their light, and what a colour stands for (the hover, the
 * selection, an error, a kind of edge of a cage) keeps its hue in both.
 */
export type Theme = 'light' | 'dark';

/**
 * How the faces are rendered, what lies behind them and how the frame is sampled. `full`: physically based in the
 * studio light, with the key light's shadow and ambient occlusion, in every feature of their looks, over a gradient,
 * the frame antialiased by multisampling. `basic`, the very simple rendering: in a plain light fixed to the view, in
 * the base colours of their looks, over a background in one colour, the frame with one sample per pixel, for a GPU
 * that is weak or emulated in software; edges, the overlay, picking, a section, emphasis and the analyses are the same
 * in both.
 */
export type Rendering = 'full' | 'basic';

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
 * Values of a quantity of a face over the triangles of its mesh, dense enough that what lies between them shows the face
 * and not its triangles.
 *
 * A triangle of level m > 0 has its sides divided into m parts, which cut it into m² small triangles, and the values at
 * their corners and at the middles of their sides: the (2m + 1)(m + 1) nodes of a lattice with 2m steps along each side.
 * The value at a place of a small triangle is that of the quadratic through its six nodes. A triangle of level 0 has one
 * value. A face whose values do not match its mesh (sent for an earlier mesh) counts as one without values.
 */
export interface FaceValues {
  /** The level of each triangle, in the order of the triangles of the mesh the viewer shows. */
  readonly levels: Uint8Array;
  /**
   * The numbers of the nodes, one triangle after the other; the node a steps towards corner 1 and b towards corner 2 is
   * the one at b(2m + 1) − b(b − 1)/2 + a of its triangle.
   */
  readonly values: Float32Array;
}

/**
 * What the stripes of a zebra stand still against:
 *
 * - `world`: the faces mirror a room of parallel stripes that stands in the world, so that the stripes slide over the
 *   faces as the view turns.
 * - `view`: the faces mirror a room that turns with the viewer, so that its stripes always run across the view.
 * - `isophote`: the stripes are fixed to the model: lines of equal angle between the normal and a light direction.
 */
export type ZebraMode = 'world' | 'view' | 'isophote';

/**
 * Zebra stripes on the faces. A kink of the faces breaks the stripes, a jump of curvature bends them sharply. Their
 * edges are one pixel wide at every zoom. A mirrored stripe is a set of directions, not of places: a plane, whose
 * normal is the same everywhere, shows one tone.
 */
export interface ZebraAnalysis {
  readonly kind: 'zebra';
  readonly mode: ZebraMode;
  /** The direction of the light of isophotes, in world coordinates (any length but zero); unused for reflections. */
  readonly light: Vec3;
  /** The number of stripes over half a turn of the mirrored direction, or of the normal for isophotes, ≥ 1. */
  readonly stripes: number;
  /** The share of a stripe that is dark, in (0, 1). */
  readonly width: number;
  /** Turns the mirrored stripes a quarter: upright in the world, or along the view. */
  readonly turned: boolean;
  /**
   * The unit normals of the faces out of the material, three numbers per node, by face name. A face without them is
   * shown by the normals of its mesh.
   */
  readonly normals: ReadonlyMap<NameId, FaceValues>;
}

/**
 * Contour lines: lines of equal height along a direction, of the same width on the screen wherever they run. Where the
 * lines crowd they become thinner and cover at most half of the surface; a plane across the direction has none.
 */
export interface ContourAnalysis {
  readonly kind: 'contours';
  /** The direction of the heights in world coordinates (any length but zero), or that towards the viewer. */
  readonly axis: Vec3 | 'view';
  /** The distance between two lines, in millimetres. Invariant: finite and positive. */
  readonly distance: number;
  /**
   * The height of a line, in millimetres along the direction from the world origin; the stronger lines count from it.
   */
  readonly offset: number;
  /** Every how many lines one is drawn stronger, twice as wide; 0 for none. */
  readonly strongEvery: number;
  /** The width of a line in CSS pixels, positive. */
  readonly width: number;
  /** The sRGB colour of the lines; none for a dark or a light ink, whichever stands out from the face. */
  readonly color: Vec3 | null;
  /** Whether bands coloured by the height lie under the lines (see `CONTOUR_BANDS_CSS`), else the face's own colour. */
  readonly banded: boolean;
  /** The box of the model over whose heights the colours of the bands run; heights beyond it take those of its ends. */
  readonly bounds: { readonly min: Vec3; readonly max: Vec3 };
}

/**
 * The sides of the faces: the front of a face, out of which its normal points, and its back in two colours (see
 * `SIDE_CSS_COLORS`). A solid shows only fronts.
 */
export interface SidesAnalysis {
  readonly kind: 'sides';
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
  /** The unit normals of the faces, as those of zebra stripes (see `ZebraAnalysis.normals`). */
  readonly normals: ReadonlyMap<NameId, FaceValues>;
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
 * over `range` (see `curvaturePosition`). Faces without values are
 * grey (`CURVATURE_NONE_CSS`); flat regions of the radius white (`CURVATURE_FLAT_CSS`).
 */
export interface CurvatureAnalysis {
  readonly kind: 'curvature';
  readonly quantity: CurvatureQuantity;
  readonly range: ValueRange;
  /** The number of bands the ramp is cut into, 0 for a continuous ramp. */
  readonly bands: number;
  /**
   * The principal curvatures k1 ≥ k2 of the faces, two numbers per node, by face name, positive where the face bulges
   * out.
   */
  readonly values: ReadonlyMap<NameId, FaceValues>;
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

/**
 * A scalar field over the displayed meshes, stored as two channels so switching
 * between them keeps the same samples. Values outside the range use its end colours.
 */
export interface FieldAnalysis {
  readonly kind: 'field';
  readonly channel: 'first' | 'second';
  readonly range: ValueRange;
  readonly values: ReadonlyMap<NameId, FaceValues>;
}

/** An analysis that colours the faces, one at a time. */
export type FaceAnalysis =
  ZebraAnalysis | ContourAnalysis | SidesAnalysis | DraftAnalysis | CurvatureAnalysis | FieldAnalysis | StrainAnalysis;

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

/**
 * An area of an analysis in world coordinates (e.g. the region two solids share), as shaded triangles in one colour.
 *
 * Invariant: `normals` has a unit normal per point of `positions`; `triangles` holds three indices of points per
 * triangle. Established by whoever makes it; the viewer throws `ViewerBug` otherwise.
 */
export interface MarkArea {
  /** `x, y, z` per point. */
  readonly positions: ArrayLike<number>;
  /** The unit normal at each point, `x, y, z`. */
  readonly normals: ArrayLike<number>;
  /** Three indices of points per triangle. */
  readonly triangles: ArrayLike<number>;
  /** Its colour; the alpha is its opacity where no face lies in front of it. */
  readonly color: Rgba;
  /**
   * What faces in front of it do: `hidden` hides it there; `faint` shows it there fainter, so that an area inside the
   * model (the volume two solids share) is still seen. Hidden without.
   */
  readonly behind?: 'hidden' | 'faint';
}

/** The marks of the analyses on the model, drawn with depth, so that the model hides them where it lies in front. */
export interface AnalysisMarks {
  readonly lines: readonly MarkLine[];
  readonly points: readonly MarkPoint[];
  /** Translucent areas, drawn after the lines and points; none without. */
  readonly areas?: readonly MarkArea[];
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
  /**
   * What `Viewer.occluded` tells of a point in world coordinates, for the camera this frame is painted with: for a
   * painter that asks of many points.
   *
   * # Cost
   * As `Viewer.occluded`, without finding the camera again.
   */
  occluded(point: Vec3): boolean;
  /** The theme of the view the painter draws over, by which it chooses its colours. */
  readonly theme: Theme;
}

/**
 * Where along a curve the view is asked about it: anywhere, or where the straight line through `point` along the unit
 * vector `direction` passes nearest to it, e.g. the normal of a sketch through a point of the image of the curve.
 */
export type CurvePlace = 'anywhere' | { readonly point: Vec3; readonly direction: Vec3 };

/**
 * The vertices of a cage. Invariant (the caller establishes it; the viewer checks it and throws `ViewerBug`
 * otherwise): `ids` holds one id per vertex, all different; `positions` three coordinates per vertex, in millimetres;
 * `flags` one byte per vertex, made of the bits `CAGE_VERTEX_CORNER`, `CAGE_VERTEX_FROZEN`, `CAGE_VERTEX_ON_PLANE`
 * and `CAGE_IMAGE`.
 */
export interface CageVertices {
  /** An opaque number per vertex that the caller chose; the viewer returns it in hits and takes it in emphasis. */
  readonly ids: Uint32Array;
  readonly positions: Float32Array;
  readonly flags: Uint8Array;
}

/**
 * The edges of a cage. Invariant: one entry per edge in each array (two vertex indices in `vertices`), the indices
 * below the number of vertices, the ids all different; `kinds` holds `CAGE_EDGE_SMOOTH`, `CAGE_EDGE_SEMI_SHARP`,
 * `CAGE_EDGE_CREASE` or `CAGE_EDGE_BOUNDARY`; `sharpness` lies in [0, 1] (clamped otherwise) and tints a semi-sharp
 * edge; `flags` holds `CAGE_IMAGE` for an edge that is the image of a symmetry.
 */
export interface CageEdges {
  readonly ids: Uint32Array;
  readonly vertices: Uint32Array;
  readonly kinds: Uint8Array;
  readonly sharpness: Float32Array;
  readonly flags: Uint8Array;
}

/**
 * The faces of a cage: polygons of at least three corners, given counter-clockwise as seen from outside. Invariant:
 * `offsets` holds one entry more than there are faces, starts at 0, never decreases and ends at the length of
 * `corners`; face `f` has the corners `corners[offsets[f] … offsets[f + 1] − 1]` (indices of vertices), at least
 * three; the ids are all different; `flags` holds `CAGE_IMAGE` for a face that is the image of a symmetry.
 */
export interface CageFaces {
  readonly ids: Uint32Array;
  readonly offsets: Uint32Array;
  readonly corners: Uint32Array;
  readonly flags: Uint8Array;
}

/**
 * A SubD control cage as the viewer shows it: its vertices, edges and faces. The viewer holds the arrays it is given
 * (the topology) and copies those that `updateCage` changes (positions, tags); the caller must not change an array
 * after handing it over. Ids are chosen by the caller, one space per kind of element.
 */
export interface CageData {
  readonly vertices: CageVertices;
  readonly edges: CageEdges;
  readonly faces: CageFaces;
}

/**
 * What changes in a cage without changing its topology: new positions and influences of some vertices, new tags of some
 * vertices, edges and faces, each by index (not id). Anything topological replaces the whole cage (`setCage`).
 */
export interface CageChanges {
  readonly moved?: {
    readonly indices: Uint32Array;
    /** Three coordinates per index. */
    readonly positions: Float32Array;
  };
  readonly vertexFlags?: { readonly indices: Uint32Array; readonly flags: Uint8Array };
  readonly edgeTags?: {
    readonly indices: Uint32Array;
    readonly kinds: Uint8Array;
    readonly sharpness: Float32Array;
    readonly flags: Uint8Array;
  };
  readonly faceFlags?: { readonly indices: Uint32Array; readonly flags: Uint8Array };
  /**
   * How much each vertex takes part in the next move of the selection, from 0 (not at all, as every vertex of a cage
   * just set) to 1 (as the selection itself; clamped otherwise): its dot, and the edges at it, take on the colour of the
   * selection by it.
   */
  readonly influence?: { readonly indices: Uint32Array; readonly weights: Float32Array };
}

/**
 * The mesh of one piece of the surface of a cage (the kernel's Face of the complex): points with normals and
 * triangles, counter-clockwise seen from outside, and for every triangle the index of the cage face it lies on.
 * Invariant: `normals` as long as `positions` (three floats per point), three indices per triangle, each below the
 * number of points, one entry of `cageFaces` per triangle (the index of a face of the cage); `id` is the caller's
 * number of the piece, different for every piece shown. The viewer holds the arrays it is given (it picks in them);
 * the caller must not change them afterwards.
 */
export interface SubdSurfaceMesh {
  readonly id: number;
  readonly positions: Float32Array;
  readonly normals: Float32Array;
  readonly triangles: Uint32Array;
  readonly cageFaces: Uint32Array;
}

/**
 * What of a cage and its surface is shown. `box`: the cage with flat faces, lines and dots, no surface. `both`: the
 * surface, with the cage's lines and dots over it; the cage's faces are not drawn but picked. `smooth`: the surface
 * alone; lines and dots show only where they are emphasized.
 */
export type CageDisplay = 'box' | 'both' | 'smooth';

/** Elements of a cage, by their ids, for emphasis. */
export interface CageElementSet {
  readonly vertices: ReadonlySet<number>;
  readonly edges: ReadonlySet<number>;
  readonly faces: ReadonlySet<number>;
}

/** The emphasis of a cage's elements: selected and hovered ones; an element in both shows as hovered. */
export interface CageEmphasis {
  readonly selected: CageElementSet;
  readonly hovered: CageElementSet;
}

/** An element of a cage under the pointer. */
export interface CageHit {
  readonly kind: CagePickKind;
  /** The id the caller gave the element. */
  readonly id: number;
  /**
   * The point hit, in world coordinates: the position of a vertex, the point of an edge nearest to the pointer on the
   * screen, the point of a face under the pointer.
   */
  readonly point: Vec3;
}

/** A rectangle on the canvas in CSS pixels. Invariant: `left` ≤ `right` and `top` ≤ `bottom`. */
export interface ScreenRectangle {
  readonly left: number;
  readonly top: number;
  readonly right: number;
  readonly bottom: number;
}

/** The ids of the elements of a cage in a rectangle (see [`Viewer.pickCageBox`]), by kind; empty for a kind not asked. */
export interface CageBoxHits {
  readonly vertices: readonly number[];
  readonly edges: readonly number[];
  readonly faces: readonly number[];
}

/**
 * A rigid motion from the coordinates of a definition into the world: where the definition's origin lies and the
 * directions of its axes, the columns of the motion's matrix. Invariant (the kernel's): the axes are orthonormal and
 * right-handed.
 */
export type Pose = Revived<PoseView>;

/** A body of a placement drawn at a pose of its own (moved on its own by an exploded view). */
export interface PlacedBody {
  readonly body: NameId;
  readonly pose: Pose;
}

/** A definition drawn at a pose: an occurrence of an assembly as the viewer draws it. */
export interface Placement {
  /** The definition drawn, a key of [`ShownAssembly.definitions`]. */
  readonly definition: number;
  readonly pose: Pose;
  /** Bodies of the definition drawn at poses of their own; every other body is drawn at `pose`. */
  readonly bodies: readonly PlacedBody[];
  /** The emphasis of all of it, or none. */
  readonly emphasis: Emphasis | null;
  /** The look of all its faces, or none for the looks of its definition. */
  readonly look: Look | null;
  /**
   * The names by which the caller knows the faces, the edges and the vertices of this placement among the objects of
   * the model, by their names in the definition; none where it knows none of them. By these names they are emphasized
   * ([`Viewer.setEmphasis`]) and found in the view ([`Viewer.curveDepth`]) as the objects of the model views are.
   * Invariant: no two placements have an object of one name, and no object of the model views has a name of theirs.
   */
  readonly known: ReadonlyMap<NameId, NameId> | null;
}

/**
 * What the assembly shown is to the model views. `model`: it is the model, drawn shaded and picked in place of the
 * active view (which is then empty). `context`: it surrounds the model views (a part edited in context, in the frame
 * of the occurrence edited), drawn translucent around them, outside the shadows and the occlusion, and picked where
 * nothing of the model views is nearer.
 */
export type AssemblyRole = 'model' | 'context';

/**
 * An assembly as the viewer draws it: the meshes of each definition once, in the definition's own coordinates, drawn
 * at every placement of it. The viewer computes no pose: it draws each body under the pose it is given.
 */
export interface ShownAssembly {
  /** The meshes of each definition by its id: its composed main view, of which only the bodies are drawn. */
  readonly definitions: ReadonlyMap<number, ComposedView>;
  readonly placements: readonly Placement[];
  readonly role: AssemblyRole;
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
  /**
   * Shows an assembly (see [`ShownAssembly`]), or none. A definition whose composed view is the one shown keeps what
   * the viewer derived from it, so that a change of the placements alone (a pose, an emphasis) changes only the
   * records drawn per placement. The relief of cosmetic threads is not drawn on placed bodies. Pickable as
   * `placement`.
   *
   * # Preconditions
   * Every placement's definition is among the definitions, and every body it moves on its own among the bodies of the
   * definition's view.
   *
   * # Errors
   * Throws `ViewerBug` otherwise, or for an inconsistent face mesh.
   *
   * # Cost
   * O(f) for the f faces of the definitions whose views changed (their meshes assembled body by body, as the model
   * views are); O(p · b) for p placements of definitions of b bodies (64 bytes per body drawn).
   */
  setAssembly(assembly: ShownAssembly | null): void;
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
  /**
   * Replaces the emphasized objects. Objects of earlier calls lose their emphasis. An object of a placement of the
   * assembly shown is emphasized by the name the placement knows it by ([`Placement.known`]), drawn over the model.
   */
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
   * Shows the marks of the analyses (combs, the edges and plots of continuity, the line of a measure, the region two
   * solids share) as lines, points and translucent areas with depth, or hides them with none. Lines and points are cut
   * by the section, areas are not; what labels them the UI draws with `addOverlay`, e.g. hidden where `occluded` says
   * the model lies in front. None until set.
   *
   * # Errors
   * Throws `ViewerBug` for an area whose mesh is inconsistent; the marks shown before stay.
   *
   * # Cost
   * One draw per distinct style of lines and points (two where the marks show behind the faces), two per colour of
   * areas; one upload when they change, 228 bytes per triangle of an area (three corner records of 19 floats).
   */
  setAnalysisMarks(marks: AnalysisMarks | null): void;
  /**
   * Whether the faces of the shown model (as they are picked, without what the section cuts away) lie in front of a
   * point in world coordinates, beyond a few pixels of depth, as seen now; e.g. to hide the label of a mark there. False
   * in the display style `wireframe`, which draws no faces.
   *
   * # Cost
   * O(f + log t) for f faces and the t triangles of those whose boxes the ray to the point passes, O(t) where many of
   * them lie one behind the other; the first ray at a face builds the tree of its triangles.
   */
  occluded(point: Vec3): boolean;
  /**
   * How deep along the line of sight the view shows the edge, the curve of a sketch or the construction curve `name`,
   * or the edge a placement of the assembly knows by it ([`Placement.known`]), at `place`, in millimetres, smaller
   * nearer to the viewer; none where it does not show it there: the curve of a hidden object, an edge behind faces that
   * are drawn, what the section cuts away. It is what `pick` takes there, whatever is pickable. The sketcher offers the
   * points the kernel finds on curves of the model only where the curve is seen.
   *
   * # Preconditions
   * The direction of `place`, if it has one, has unit length.
   *
   * # Cost
   * O(p) for the points of the curves shown, and for each place found on an edge that of `occluded`.
   */
  curveDepth(name: NameId, place: CurvePlace): number | null;
  /**
   * Restricts picking to the given kinds; an empty list turns picking off. The overlay is painted again, as it shows the
   * sketch points while they can be picked.
   */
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
  /**
   * The ray through a screen position in world coordinates: a point on it in front of the scene and the unit
   * direction the camera looks along. A drag of a component of an assembly sends it to the kernel.
   */
  rayAt(at: ScreenPoint): { readonly origin: Vec3; readonly direction: Vec3 };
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
  /**
   * Shows a SubD control cage (see `CageData`), or removes it with none; the emphasis and the display set before stay.
   * Replaces everything of an earlier cage; for a change that keeps the topology use `updateCage`.
   *
   * # Preconditions
   * The arrays are consistent (see `CageData`).
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent cage; the cage shown before stays.
   *
   * # Cost
   * O(n) for n elements: one upload of 52 bytes per edge, 208 per vertex (its dot and one ring per tag) and 84 per
   * triangle of the faces.
   */
  setCage(cage: CageData | null): void;
  /**
   * Changes positions and tags of the cage shown, by index: only the records of the vertices, edges and faces that
   * depend on them are written to the GPU.
   *
   * # Preconditions
   * A cage is shown; the indices lie within it.
   *
   * # Errors
   * Throws `ViewerBug` otherwise; nothing changes then.
   *
   * # Cost
   * O(m · d) for m changed vertices of valence d, with one upload per record.
   */
  updateCage(changes: CageChanges): void;
  /**
   * Shows the surface of the cage as meshes (see `SubdSurfaceMesh`) in the looks of faces, or removes it with none.
   * The analyses colour it as they colour the faces of the model, but for a curvature map and a strain tint: these
   * need values per point that the surface does not have, so it keeps its look there.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent mesh or two meshes with one id; the surface shown before stays.
   *
   * # Cost
   * O(t) for t triangles: one upload of 72 bytes per triangle.
   */
  setSubdSurface(meshes: readonly SubdSurfaceMesh[] | null): void;
  /**
   * Replaces the meshes with the ids of `changed` (new ones are added) and removes those of `removedIds`; the others
   * stay. A mesh of the same size is overwritten in place.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent mesh or a removed id that is not shown; nothing changes then.
   *
   * # Cost
   * O(t) for the t triangles of the changed meshes.
   */
  updateSubdSurface(changed: readonly SubdSurfaceMesh[], removedIds: readonly number[]): void;
  /** Chooses what of the cage is shown (see `CageDisplay`); `both` until chosen. */
  setCageDisplay(display: CageDisplay): void;
  /**
   * Shows the surface of the cage faded as the faces of the model are when they recede, or at full strength again:
   * the last surface that could be made, while the cage cannot be converted. At full strength until set.
   *
   * # Preconditions
   * A cage or a surface was set before, or this creates the buffers of the cage layer.
   *
   * # Cost
   * One upload of the one state of the surface.
   */
  setSubdSurfaceDimmed(dimmed: boolean): void;
  /**
   * Emphasizes elements of the cage, by id; the emphasis of an earlier call goes. Ids that are no element of the cage
   * are ignored, also when a cage with them is set later.
   *
   * # Cost
   * O(c) for the c elements emphasized now or before.
   */
  setCageEmphasis(emphasis: CageEmphasis): void;
  /**
   * The element of the cage under a screen position among the kinds asked: the nearest vertex within
   * `CAGE_VERTEX_PICK_RADIUS` CSS pixels, else the nearest edge within `CAGE_EDGE_PICK_RADIUS`, else the face under
   * the pointer; elements hidden by the visible surface (the cage's faces in `box`, the surface in `both` and
   * `smooth`) are not taken. A face is the cage face the ray meets first in `box` and `both`, and in `smooth` the cage
   * face of the surface triangle the ray meets first. Vertices and edges are taken at their positions as given. In a
   * wireframe (see `DisplayStyle`) nothing hides.
   *
   * # Cost
   * O(v + e + t) for v vertices, e edges and the t triangles of the faces or meshes whose boxes the ray passes.
   */
  pickCage(at: ScreenPoint, kinds: readonly CagePickKind[]): CageHit | null;
  /**
   * The elements of the asked kinds inside a rectangle: vertices by their positions, edges and faces when all of
   * their vertices are inside. Nothing hides an element from a rectangle, neither the faces of the cage nor the
   * surface: what lies behind them is taken as what lies in front. A section cuts away what lies beyond it, and those
   * elements are not taken.
   *
   * # Cost
   * O(v + e + f) for the elements.
   */
  pickCageBox(rectangle: ScreenRectangle, kinds: readonly CagePickKind[]): CageBoxHits;
  /**
   * Adds a painter for the overlay; returns the function that removes it. `reach` gives the points up to which it draws
   * something of the document, in world coordinates (e.g. an open sketch): whatever fits the camera to the model
   * (`fit`, `lookAt`, a standard view) asks for them and shows them with it. Without it, only the model counts.
   */
  addOverlay(painter: OverlayPainter, reach?: () => readonly Vec3[]): () => void;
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
  /** Fits the camera to the visible model and what is drawn over it (see `addOverlay`). */
  fit(): void;
  /**
   * Where the camera looks from, at the end of a running transition. While the view selector is shown and the camera
   * was not moved, this is where it looked from before: the framing of the selector is not a view of the user's.
   */
  camera(): CameraState;
  /**
   * Whether the camera is in a transition now (after `lookAt`, `turnTo`, `fit` or a view of the view selector), so that
   * where a point of the model is seen still changes; false once it rests.
   */
  moving(): boolean;
  /**
   * Whether the view shows everything it was told: no animation frame waits, neither for a change to draw, nor for a
   * program being compiled that a draw fell back from, nor for a swatch, nor for a transition. A draw the GPU holds back
   * (see `FRAMES_IN_FLIGHT`) waits for a frame too.
   */
  drawn(): boolean;
  /**
   * Moves the camera between views as `motion` says (see `Motion`) from now on, as the settings it was created with
   * said until then. A transition that runs when `reduced` is set is at its end at once.
   */
  setMotion(motion: Motion): void;
  /**
   * Renders the faces as `rendering` says (see `Rendering`) from the next frame on, as the settings it was created with
   * said until then.
   *
   * # Cost
   * Changing to `full` compiles the physically based shading and prefilters the studio light in the frames that
   * follow, which show the faces as `basic` meanwhile; changing to `basic` releases them.
   */
  setRendering(rendering: Rendering): void;
  /**
   * Draws the view in `theme` (see `Theme`) from the next frame on, as the settings it was created with said until then.
   * The painters of the overlay are called again with it.
   *
   * # Cost
   * The records of the edges and vertices of a cage hold their colours: they are written and uploaded again.
   */
  setTheme(theme: Theme): void;
  /**
   * Calls `listener` with the size of one CSS pixel on the model, in millimetres, at once and on every animation frame in
   * which it changed, drawn or not (a zoom, every step of a transition, a resize), until the returned function is called. The store derives
   * the quality of the meshes from it.
   */
  onPixelSize(listener: (pixel: number) => void): () => void;
  /**
   * Puts the camera at once where `camera` says, its orientation normalized and its height kept within the range of
   * the viewer. A state that is no camera (a number that is not finite, an orientation of length 0) is ignored.
   */
  setCamera(camera: CameraState): void;
  /**
   * Tells the viewer where the UI takes a press of the left button with Alt itself: there, Alt with the left button does
   * not move the view, and the press reaches the UI as any press does. None, as it is until set, leaves Alt with the left
   * button moving the view everywhere (but where the view selector is shown).
   */
  setAltPressTaken(taken: ((at: ScreenPoint) => boolean) | null): void;
  /** Orbits, pans and zooms with pointer and wheel input on the canvas, until disposed. */
  enableNavigation(): void;
  /**
   * Adapts to a changed canvas size and renders the frame at once, so that the canvas never shows a cleared buffer;
   * called after layout and before paint, e.g. from a `ResizeObserver`.
   */
  resize(): void;
  /**
   * Paints the overlay again in the next animation frame, after what an overlay painter shows changed. The model is
   * drawn again only when what it shows changes, which the methods that change it note themselves.
   */
  requestPaint(): void;
  /**
   * Calls `listener` when the browser gives the canvas its graphics context back after it took it away (e.g. after a
   * reset of the graphics processor), until the returned function is called. Everything the viewer held on the GPU is
   * gone then: from the loss on it draws nothing, and whoever shows it disposes of it and creates another one on the
   * same canvases.
   */
  onContextRestored(listener: () => void): () => void;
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

/** How a viewer is to move, render and look from its start on; the UI changes them later through the viewer's setters. */
export interface ViewerSettings {
  readonly motion: Motion;
  readonly rendering: Rendering;
  readonly theme: Theme;
}

/** Creates the viewer on its canvases with its settings. Implemented by the viewer package. */
export type CreateViewer = (canvases: ViewerCanvases, settings: ViewerSettings) => Viewer;

export { fillArrowHead, paintOriginAxes, strokeScreenPath } from './marks';
export * as vec3 from './math/vec3';
export { type Bounds, boundsExtent, placedBounds, pointsBounds } from './math/bounds';
export { frameToWorld } from './math/frame';
export { CLICK_TOLERANCE_PX, staysClick } from './navigation';
export { CURVE_PICK_RADIUS, EDGE_PICK_RADIUS, IN_FRONT_DEPTH, POINT_PICK_RADIUS } from './pick/picking';
export {
  CAGE_EDGE_BOUNDARY,
  CAGE_EDGE_CREASE,
  CAGE_EDGE_SEMI_SHARP,
  CAGE_EDGE_SMOOTH,
  CAGE_IMAGE,
  CAGE_VERTEX_CORNER,
  CAGE_VERTEX_FROZEN,
  CAGE_VERTEX_ON_PLANE,
} from './cage-flags';
export { CAGE_EDGE_PICK_RADIUS, CAGE_VERTEX_PICK_RADIUS } from './pick/cage-picking';
export {
  nearestCandidate,
  nearestOnScreen,
  nearestOnSegment,
  SAME_PLACE_PX,
  screenDelta,
  screenDistance,
  screenLength,
  segmentParameter,
} from './math/screen';
export {
  CONTOUR_BANDS_CSS,
  CONTOUR_INK,
  CURVATURE_FLAT_CSS,
  CURVATURE_NONE_CSS,
  CURVATURE_RAMP_CSS,
  cssHexColor,
  debugCssColor,
  DRAFT_CSS_COLORS,
  emphasisCssColor,
  originCssColor,
  parseCssHexColor,
  regionFillCssColor,
  SIDE_CSS_COLORS,
  STRAIN_RAMP_CSS,
  strainCssColor,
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
export { linearOfPacked, packedOfLinear, rgb as srgbOfPacked } from './render/materials';
export { DEFAULT_LIGHTING, LIGHTING_RANGES } from './render/lighting';
