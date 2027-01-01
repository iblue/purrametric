// One frame of the view, pass by pass: the background (in one colour under the basic rendering, a gradient under the
// full one), the key light's shadow and the ambient occlusion of the active view's faces, its faces shaded in their
// looks in the lighting chosen (glass layer by layer over what lies behind it) or coloured by an analysis (faces of
// different bodies that lie on each other in stripes of both, see `FaceOverlap`), the depth of the caps of a section
// moved to its plane, the base planes, its regions, the ghost of an unapplied change, the sides of its triangles, its
// edges, the marks of analyses, the debug values, and the sketch curves on top; the control cage of a SubD (its faces
// shaded as those of the model, or its surface in their place; its edges and dots as lines of their own style, faint
// where faces lie in front). A section cuts what belongs to the model in every pass. The faces of cosmetic threads,
// shaded and in the ghost, show the relief of the thread (see the thread relief of the shaders). The display style
// decides about faces and edges: shaded with edges draws both, shaded with edges and triangles also the sides of the
// triangles under the edges, shaded only the emphasized edges, a wireframe no faces (nor their shadow and occlusion)
// and every edge over everything, emphasized ones on top.
//
// Every line goes through one line program (see the line shader); the passes differ only in their depth: edges and
// borders of base planes are hidden by faces in front of them, the lines of debug values placed freely and the sketch
// curves are not. Lines write no depth, so that their antialiased fringes hide nothing; the sketch curves, drawn last
// over a cleared depth buffer, write their emphasis as depth instead, so that emphasized curves lie on top without
// sorting them on every hover.
//
// The viewer draws its own background, so that it needs no stylesheet of the UI and its canvas can be opaque. The
// programs are compiled in the background (see `ProgramCache`); a frame draws what is ready and falls back to plainer
// passes for the rest: the background in one colour until its gradient is ready, the faces in a plain shading until the
// physically based one and the studio light are ready, then the shadow and the occlusion as their programs come. What
// waits for the browser (programs being compiled, the swatches of looks asked for, offscreen) advances in
// `Renderer.advance`, once per animation frame, whether the frame is drawn or not: a frame is drawn only when something
// it shows has changed.
import type { DisplayStyle, FaceAnalysis, Lighting, Look, MarkStyle, Rendering, Section, Theme, Vec3 } from '../api';
import type { CameraPose, Viewport } from '../camera/camera';
import { pixelSize, viewMatrix, viewProjectionMatrix } from '../camera/camera';
import type { EmphasisTable } from '../emphasis';
import { FrameTarget } from './frame-target';
import type { Bounds } from '../math/bounds';
import { boundsDiagonal } from '../math/bounds';
import type { Mat4 } from '../math/mat4';
import type { AnalysisUniforms } from './face-analysis';
import { FaceAnalysisShading } from './face-analysis';
import type { FaceBuffers, ShadingView } from './face-shading';
import { FaceShading } from './face-shading';
import { ProgramCache } from './gl/program';
import type { Program, ProgramRequest } from './gl/program';
import { bindTexture, drawFullscreen } from './gl/resources';
import type { DebugBuffers } from './debug-buffers';
import type { MarkBuffers } from './mark-buffers';
import type { SegmentBuffer, SegmentSource, SlotStateTexture, TriangleSource } from './gpu-buffers';
import { placeAtIdentity } from './gpu-buffers';
import type { CageBuffers, ShadedSet } from './cage-buffers';
import type { LookTable } from './looks';
import type { SectionPlane } from '../scene/section';
import { NO_SECTION, sectionPlane } from '../scene/section';
import type { EncodeSwatch } from './swatches';
import { encodeSwatch, Swatches } from './swatches';
import type { Rgba, ViewColors } from './palette';
import {
  BASE_PLANE_BORDER,
  BASE_PLANE_BORDER_WIDTHS,
  BASE_PLANE_FILL,
  CAGE_DOT_WIDTHS,
  CAGE_EDGE_WIDTHS,
  CAGE_FACE_FILL,
  DEBUG_ON_MODEL_DOT_WIDTH,
  DEBUG_ON_MODEL_STROKE_WIDTH,
  DEBUG_OPACITY_BEHIND,
  DEBUG_OPACITY_FRONT,
  DEBUG_STROKE_WIDTH,
  EDGE_WIDTHS,
  edgeWidths,
  edgeWidthScale,
  CONTEXT_COLOR,
  GHOST_ANALYSIS_BEHIND_OPACITY,
  GHOST_COLOR,
  GHOST_EDGE_WIDTH,
  GHOST_OPACITY_FACING,
  GHOST_OPACITY_GRAZING,
  MARK_BEHIND_OPACITY,
  MARK_BEHIND_WIDTH_SHARE,
  opaque,
  SKETCH_STROKE_WIDTH,
  TRIANGLE_SIDE_COLOR,
  TRIANGLE_SIDE_WIDTH,
  VIEW_COLORS,
} from './palette';
import { FULLSCREEN_VERTEX } from './shaders/common';
import { BACKGROUND_FRAGMENT, FLAT_FRAGMENT, FLAT_VERTEX } from './shaders/flat';
import { needsValues } from './shaders/analysis';
import { LINE_FRAGMENT, LINE_VERTEX, STYLED_LINE_VERTEX } from './shaders/line';
import { GHOST_FRAGMENT, GHOST_VERTEX, TRANSLUCENT_FRAGMENT, TRANSLUCENT_VERTEX } from './shaders/surface';
import { UNIT_SLOT_STATES, UNIT_THREADS, unbindTextures } from './texture-units';
import type { DrawnView, PlaneBuffers, ViewBuffers } from './view-buffers';

/**
 * How far lines are drawn in front of their faces, in pixels of depth: a fixed depth would show lines behind steps. It
 * is about the reach of a plain edge's quad beside the edge (half its width and the fringe), so that a face inclined
 * towards the viewer beside its edge does not cut the line.
 */
const LINE_PULL_PIXELS = 1.5;

/**
 * Whether a display style draws the sides of the triangles of the active view's faces, which the frame then takes from
 * `ViewBuffers.triangleSides`.
 */
export function drawsTriangleSides(style: DisplayStyle): boolean {
  return style === 'shadedWithEdgesAndTriangles';
}

/** What a frame shows. */
export interface FrameInput {
  readonly pose: CameraPose;
  /** The view's size in CSS pixels. */
  readonly viewport: Viewport;
  /** The drawing buffer's size in device pixels. */
  readonly width: number;
  readonly height: number;
  /** The depth reach, see `depthReach`. */
  readonly reach: number;
  /** How the active view's faces and edges are drawn. */
  readonly style: DisplayStyle;
  /** The active view, shaded, and the box around its faces. */
  readonly active: { readonly buffers: DrawnView; readonly faceBounds: Bounds | null } | null;
  /**
   * What surrounds the active view, drawn translucent around it in a neutral colour (an assembly around a part edited in
   * context), or none; it does not enter shadows or occlusion.
   */
  readonly context: DrawnView | null;
  /** The ghost of an unapplied change, or none; it does not enter shadows or occlusion. */
  readonly ghost: DrawnView | null;
  /** Objects drawn from other views over the model, each with its emphasis. */
  readonly references: readonly ViewBuffers[];
  /** The base planes. */
  readonly planes: PlaneBuffers | null;
  /** The debug values, or none. */
  readonly debug: DebugBuffers | null;
  /** The marks of the analyses, or none. */
  readonly marks: MarkBuffers | null;
  /** The control cage of a SubD and its surface, or none. */
  readonly cage: CageBuffers | null;
  /** The looks the slot states of the faces refer to. */
  readonly looks: LookTable;
  /** The section the model is cut by (with a unit normal), or none. */
  readonly section: Section | null;
  /** The analysis the faces are coloured by (normalized, see `normalizedAnalysis`), or none for their looks. */
  readonly analysis: FaceAnalysis | null;
  /** The lighting of the shaded faces (clamped, see `clampedLighting`). */
  readonly lighting: Lighting;
}

/** How a translucent layer over the model (the context, the ghost) is drawn: its faces' colour and its edges' style. */
interface TranslucentLayer {
  readonly color: Vec3;
  readonly edges: LineStyle;
}

/** What the theme decides of the drawing: the colours of the view, packed for the uniforms. */
interface ThemedStyles {
  readonly colors: ViewColors;
  /** The tints of emphasized faces. */
  readonly tints: Float32Array<ArrayBuffer>;
  /**
   * The styles of the edges on the faces and of those of a view without faces. Their widths are those of the display
   * style (see `edgeWidths`) scaled for the model's size on screen in every frame.
   */
  readonly edges: LineStyle;
  readonly bareEdges: LineStyle;
  readonly ghost: TranslucentLayer;
  readonly context: TranslucentLayer;
  readonly curves: LineStyle;
  /** The edges and dots of a cage: the emphasized ones from the tables, the others in their own style. */
  readonly cageEdges: LineStyle;
  readonly cageEdgesBehind: LineStyle;
  readonly cageDots: LineStyle;
  readonly cageDotsBehind: LineStyle;
  readonly regions: Float32Array<ArrayBuffer>;
}

/** Faces as a frame drew them (the model's, the cage's, the surface's), whose depth the frame restores after the ghost. */
interface DrawnModel {
  readonly buffers: FaceBuffers;
  /** The depth of the nearest glass the shading drew, or none (see `FaceShading.draw`). */
  readonly nearGlass: WebGLTexture | null;
}

/** The colours of an emphasis table, packed for a `vec4` array uniform. */
function packColors(table: EmphasisTable<Rgba>): Float32Array<ArrayBuffer> {
  return new Float32Array(table.flat());
}

/** The same entry for every emphasis code: for geometry drawn without emphasis. */
function uniformTable<T>(entry: T): EmphasisTable<T> {
  return [entry, entry, entry, entry, entry, entry];
}

/** How a pass of lines meets the depth: hidden by faces, over everything, or over everything by emphasis. */
type LineDepth = 'scene' | 'over' | 'layered';

/**
 * A table of colours and one of widths, packed for the line program, the dashes in CSS pixels (zero: solid), and the
 * factors on the alpha and on the width of every segment (see `lineVertex`; no effect on the lines of the model).
 */
interface LineStyle {
  readonly colors: Float32Array<ArrayBuffer>;
  readonly widths: Float32Array<ArrayBuffer>;
  readonly dash: readonly [number, number];
  readonly scale: readonly [number, number];
}

/** Segments neither fainter nor thinner. */
const FULL: readonly [number, number] = [1, 1];

/** Segments of a cage where faces lie in front: as the faint marks of the analyses, fainter and thinner. */
const BEHIND: readonly [number, number] = [MARK_BEHIND_OPACITY, MARK_BEHIND_WIDTH_SHARE];

/** No dashes: a solid line. */
const SOLID: readonly [number, number] = [0, 0];

/** The style of lines from their colours and widths by emphasis, solid or with dashes. */
function lineStyle(
  colors: EmphasisTable<Rgba>,
  widths: EmphasisTable<number>,
  dash: readonly [number, number] = SOLID,
  scale: readonly [number, number] = FULL,
): LineStyle {
  return { colors: packColors(colors), widths: new Float32Array(widths), dash, scale };
}

/** The styles of a theme, from its colours. */
function themedStyles(theme: Theme): ThemedStyles {
  const colors = VIEW_COLORS[theme];
  return {
    colors,
    tints: new Float32Array(colors.faceTint.flat()),
    edges: lineStyle(colors.edges, EDGE_WIDTHS),
    bareEdges: lineStyle(colors.bareEdges, EDGE_WIDTHS),
    ghost: { color: GHOST_COLOR, edges: lineStyle(uniformTable(colors.ghostEdge), uniformTable(GHOST_EDGE_WIDTH)) },
    context: {
      color: CONTEXT_COLOR,
      edges: lineStyle(uniformTable(colors.contextEdge), uniformTable(GHOST_EDGE_WIDTH)),
    },
    curves: lineStyle(opaque(colors.sketchStroke), SKETCH_STROKE_WIDTH),
    cageEdges: lineStyle(colors.edges, CAGE_EDGE_WIDTHS),
    cageEdgesBehind: lineStyle(colors.edges, CAGE_EDGE_WIDTHS, SOLID, BEHIND),
    cageDots: lineStyle(colors.edges, CAGE_DOT_WIDTHS),
    cageDotsBehind: lineStyle(colors.edges, CAGE_DOT_WIDTHS, SOLID, BEHIND),
    regions: packColors(colors.regionFill),
  };
}

/** The style of the marks of an analysis, or of them where faces lie in front (fainter and thinner). */
function markStyle(style: MarkStyle, behind: boolean): LineStyle {
  const [r, g, b, a] = style.color;
  const color: Rgba = behind ? [r, g, b, a * MARK_BEHIND_OPACITY] : style.color;
  const width = behind ? style.width * MARK_BEHIND_WIDTH_SHARE : style.width;
  return lineStyle(uniformTable(color), uniformTable(width), style.dash ?? SOLID);
}

/**
 * How far lines are kept beyond the plane of a section, in CSS pixels: an edge that lies in the plane (of a face the
 * section coincides with) is not cut away by rounding.
 */
const SECTION_LINE_SLACK_PIXELS = 1;

/** What every pass of lines in a frame shares. */
interface LineFrame {
  readonly viewProjection: Mat4;
  /** The section of the faces and the triangles, and that of the lines, moved by their slack (see `sectionPlane`). */
  readonly faceSection: SectionPlane;
  readonly lineSection: SectionPlane;
  /** The pull of lines towards the viewer, a share of the depth range. */
  readonly pull: number;
  /** Device pixels per CSS pixel. */
  readonly pixelRatio: number;
  readonly width: number;
  readonly height: number;
}

type LineUniforms =
  | 'uViewProjection'
  | 'uSlotStates'
  | 'uColors'
  | 'uWidths'
  | 'uPixelRatio'
  | 'uViewport'
  | 'uPull'
  | 'uLayered'
  | 'uSection'
  | 'uDash'
  | 'uStyleScale';

const LINE_UNIFORMS: readonly LineUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uColors',
  'uWidths',
  'uPixelRatio',
  'uViewport',
  'uPull',
  'uLayered',
  'uSection',
  'uDash',
  'uStyleScale',
];

type GhostUniforms =
  | 'uViewProjection'
  | 'uView'
  | 'uColor'
  | 'uOpacityFacing'
  | 'uOpacityGrazing'
  | 'uSlotStates'
  | 'uThreads'
  | 'uSection';

type TranslucentUniforms = 'uViewProjection' | 'uView' | 'uColor' | 'uOpacity' | 'uSection';

type FlatUniforms = 'uViewProjection' | 'uSlotStates' | 'uColors' | 'uSection';

type BackgroundUniforms = 'uTop' | 'uBottom' | 'uHeight';

/** Requests the program of the background's gradient. */
function requestBackground(programs: ProgramCache): ProgramRequest<BackgroundUniforms> {
  return programs.request({
    vertex: FULLSCREEN_VERTEX,
    fragment: BACKGROUND_FRAGMENT,
    uniforms: ['uTop', 'uBottom', 'uHeight'],
  });
}

/**
 * How many drawn frames the GPU may not have finished before the renderer takes no further draw: two, the one the GPU
 * executes and the one queued behind it, so that the GPU does not idle between frames while the processor records the
 * next. A GPU that is slower than the frames asked of it (software rendering, a first use of a program that the driver
 * compiles lazily) then falls behind by two frames at most, instead of by every frame drawn meanwhile, and the frame
 * that follows shows the latest state.
 */
export const FRAMES_IN_FLIGHT = 2;

/**
 * The renderer: its programs and the resources shared by all frames. Invariant: all are valid until disposed; the
 * programs are requested in the constructor and used once the cache found them linked.
 */
export class Renderer {
  private readonly programs: ProgramCache;
  /** The fences of the frames drawn that the GPU had not finished when last asked, the oldest first. */
  private readonly inFlight: WebGLSync[] = [];
  private readonly faces: FaceShading;
  /** Where the frames are drawn: multisampled under the full rendering, the canvas itself under the basic one. */
  private readonly target: FrameTarget;
  private readonly analysis: FaceAnalysisShading;
  private readonly swatches: Swatches;
  /** The program of the gradient behind the model: requested while the rendering is full, none under the basic one. */
  private background: ProgramRequest<BackgroundUniforms> | null;
  private readonly translucent: ProgramRequest<TranslucentUniforms>;
  private readonly ghost: ProgramRequest<GhostUniforms>;
  private readonly flat: ProgramRequest<FlatUniforms>;
  private readonly line: ProgramRequest<LineUniforms>;
  /** The line program for segments that carry their own colour and width (the lines of a cage). */
  private readonly styledLine: ProgramRequest<LineUniforms>;
  /** What the theme decides of the drawing. */
  private look: ThemedStyles;
  /**
   * The sides of the triangles: one colour and one width whatever the emphasis of their face, which its tint shows, and
   * not scaled for the model's size on screen as the edges are, so that they stay as thin and as readable at every
   * zoom.
   */
  private readonly triangleSideStyle = lineStyle(uniformTable(TRIANGLE_SIDE_COLOR), uniformTable(TRIANGLE_SIDE_WIDTH));
  private readonly planeBorderStyle = lineStyle(BASE_PLANE_BORDER, BASE_PLANE_BORDER_WIDTHS);
  private readonly cageFaceColors = packColors(CAGE_FACE_FILL);
  /** The faces the frame in progress has drawn, kept between frames so that a frame allocates no list. */
  private readonly drawnFaces: DrawnModel[] = [];
  private readonly planeFillColors = packColors(BASE_PLANE_FILL);

  /**
   * Requests the programs for the rendering `rendering` (see `FaceShading`), to draw in the theme `theme`; none is
   * compiled or asked for here.
   *
   * # Errors
   * Throws `ViewerBug` if a target is incomplete.
   */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    /** The rendering the frames are drawn in. */
    private rendering: Rendering,
    /** The theme the frames are drawn in. */
    private theme: Theme,
    /** How swatches are encoded as images; with 2D canvases of the document unless a test gives another way. */
    encode: EncodeSwatch = encodeSwatch,
  ) {
    const programs = new ProgramCache(gl);
    this.programs = programs;
    this.look = themedStyles(theme);
    placeAtIdentity(gl);
    this.target = new FrameTarget(gl, rendering === 'full');
    // In the order the browser compiles them: the short programs first (the gradient of the background under the full
    // rendering, the lines, the flat fills, the ghost, the plain shading of the faces), then the long ones (the
    // physically based shading and the studio).
    this.background = rendering === 'full' ? requestBackground(programs) : null;
    this.line = programs.request({ vertex: LINE_VERTEX, fragment: LINE_FRAGMENT, uniforms: LINE_UNIFORMS });
    this.styledLine = programs.request({
      vertex: STYLED_LINE_VERTEX,
      fragment: LINE_FRAGMENT,
      uniforms: LINE_UNIFORMS,
    });
    this.flat = programs.request({
      vertex: FLAT_VERTEX,
      fragment: FLAT_FRAGMENT,
      uniforms: ['uViewProjection', 'uSlotStates', 'uColors', 'uSection'],
    });
    this.translucent = programs.request({
      vertex: TRANSLUCENT_VERTEX,
      fragment: TRANSLUCENT_FRAGMENT,
      uniforms: ['uViewProjection', 'uView', 'uColor', 'uOpacity', 'uSection'],
    });
    this.ghost = programs.request({
      vertex: GHOST_VERTEX,
      fragment: GHOST_FRAGMENT,
      uniforms: [
        'uViewProjection',
        'uView',
        'uColor',
        'uOpacityFacing',
        'uOpacityGrazing',
        'uSlotStates',
        'uThreads',
        'uSection',
      ],
    });
    this.faces = new FaceShading(gl, programs, rendering);
    this.analysis = new FaceAnalysisShading(gl, programs);
    this.swatches = new Swatches(gl, this.faces, encode);
  }

  /**
   * Shades the faces as `rendering` says from the next frame on (see `FaceShading.setRendering`), draws the frames
   * multisampled under the full rendering, with a single sample per pixel under the basic one (see `FrameTarget`), and
   * the background as a gradient under the full rendering, in one colour under the basic one. Returns whether the
   * rendering changed; the one drawn already changes nothing.
   *
   * # Cost
   * Changing to full requests the programs of the physically based shading, of the studio light and of the gradient,
   * and the next frame makes the multisampled target; changing to basic releases them.
   */
  setRendering(rendering: Rendering): boolean {
    if (rendering === this.rendering) {
      return false;
    }
    this.rendering = rendering;
    this.faces.setRendering(rendering);
    this.target.setMultisampled(rendering === 'full');
    switch (rendering) {
      case 'full':
        this.background ??= requestBackground(this.programs);
        break;
      case 'basic':
        if (this.background !== null) {
          this.programs.release(this.background);
          this.background = null;
        }
        break;
    }
    return true;
  }

  /**
   * Draws in the colours of `theme` from the next frame on. Returns whether the theme changed; the one drawn already
   * changes nothing. The colours a cage carries in its records are not the renderer's (see `CageBuffers.setTheme`).
   *
   * # Cost
   * The tables of the colours are packed anew.
   */
  setTheme(theme: Theme): boolean {
    if (theme === this.theme) {
      return false;
    }
    this.theme = theme;
    this.look = themedStyles(theme);
    return true;
  }

  /**
   * Whether something waits for animation frames: a program a draw falls back from is still being compiled, or a
   * swatch waits for its programs or its pixels. [`Renderer.advance`] is to be called in every frame while it is so.
   */
  get pending(): boolean {
    return this.programs.pending || this.swatches.pending;
  }

  /**
   * Asks for the swatch of a look: a sphere in the look as a PNG data URL of `size` pixels, rendered in the first frame
   * in which its programs are ready.
   *
   * # Preconditions
   * `size` is a positive integer.
   *
   * # Errors
   * Throws `ViewerBug` for another size; the promise is rejected when the renderer is disposed first.
   */
  lookSwatch(look: Look, size: number): Promise<string> {
    return this.swatches.request(look, size);
  }

  /**
   * Advances what waits for animation frames, once per frame of the browser: asks the programs being compiled whether
   * they are done (see [`ProgramCache.poll`]), and renders the swatches whose programs are ready and settles those
   * whose pixels the GPU has copied. Draws nothing into the default framebuffer, so that what it shows stays. Returns
   * whether a program became ready that a draw fell back from: the view shown differs from what a draw would show now.
   * Also learns which of the frames drawn the GPU has finished (see [`Renderer.acceptsFrame`]).
   *
   * # Errors
   * Throws `ViewerBug` when a program does not compile or link.
   *
   * # Cost
   * One status query per program still being compiled; per swatch rendered see [`Swatches.render`].
   */
  advance(): boolean {
    this.retireFinishedFrames();
    const delivered = this.programs.poll();
    this.swatches.render();
    return delivered;
  }

  /**
   * Whether a draw may be given to the GPU now: fewer than [`FRAMES_IN_FLIGHT`] of the frames drawn are unfinished, as
   * of the last [`Renderer.advance`]. A caller whose draw is refused keeps it and asks again in the next frame, so that
   * the changes that come meanwhile share one draw.
   */
  get acceptsFrame(): boolean {
    return this.inFlight.length < FRAMES_IN_FLIGHT;
  }

  /** Releases the fences of the frames the GPU has finished; they pass in the order the frames were drawn. */
  private retireFinishedFrames(): void {
    const gl = this.gl;
    while (this.inFlight.length > 0) {
      const oldest = this.inFlight[0];
      if (oldest === undefined || gl.getSyncParameter(oldest, gl.SYNC_STATUS) !== gl.SIGNALED) {
        return;
      }
      gl.deleteSync(oldest);
      this.inFlight.shift();
    }
  }

  /**
   * Draws a frame onto the canvas, through the multisampled target under the full rendering (see `FrameTarget`),
   * with the programs that are ready (see [`Renderer.advance`]).
   *
   * # Cost
   * The draws of the active view's faces (under the basic rendering one, under the full one three: shadow, occlusion,
   * shading; none in a wireframe; more with glass, see `FaceShading.draw`, and with a section, see
   * `FaceShading.capSection`), one of its edges, regions and sketch curves, those of the debug values (see
   * `drawDebug`), and where the style draws them one of the sides of the triangles. The frame is cleared once: under
   * the basic rendering the clear is the background, under the full one the gradient is a fullscreen pass over it, and
   * the shading's fullscreen passes and the resolve of its target follow. A section adds a fullscreen pass (see
   * `FaceShading.capSection`). A line costs a quad of four vertices per segment; the plain edges of a shaded view
   * cost theirs as well, drawn without width.
   */
  draw(frame: FrameInput): void {
    const gl = this.gl;
    const { colors, tints } = this.look;
    this.target.begin(frame.width, frame.height);
    gl.viewport(0, 0, frame.width, frame.height);
    gl.depthMask(true);
    // The plain background: all of it under the basic rendering, and under the full one until the gradient is ready.
    gl.clearColor(...colors.backgroundPlain, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.disable(gl.BLEND);
    gl.disable(gl.DEPTH_TEST);
    const background = this.background?.program ?? null;
    if (background !== null) {
      gl.useProgram(background.handle);
      gl.uniform3fv(background.uniforms.uTop, colors.backgroundTop);
      gl.uniform3fv(background.uniforms.uBottom, colors.backgroundBottom);
      gl.uniform1f(background.uniforms.uHeight, frame.height);
      drawFullscreen(gl);
    }
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);

    const view = viewMatrix(frame.pose);
    const viewProjection = viewProjectionMatrix(frame.pose, frame.viewport, frame.reach);
    const pixel = pixelSize(frame.pose, frame.viewport);
    const lines: LineFrame = {
      viewProjection,
      faceSection: sectionPlane(frame.section),
      lineSection: sectionPlane(frame.section, SECTION_LINE_SLACK_PIXELS * pixel),
      pull: (LINE_PULL_PIXELS * pixel) / frame.reach,
      pixelRatio: frame.width / frame.viewport.width,
      width: frame.width,
      height: frame.height,
    };

    const active = frame.active;
    const shaded = frame.style !== 'wireframe';
    const edgeStyle = shaded ? this.look.edges : this.look.bareEdges;
    this.faces.setLooks(frame.looks);
    const shading: ShadingView = {
      ...frame,
      view,
      viewProjection,
      section: lines.faceSection,
      target: this.target,
      tints,
    };
    // An analysis replaces the shading once its variant is ready; until then the faces keep their looks.
    const analysis = frame.analysis;
    const analysisProgram = analysis === null ? null : this.analysis.program(analysis);
    const models = this.drawnFaces;
    models.length = 0;
    if (shaded && active !== null && active.buffers.faces.count > 0 && active.faceBounds !== null) {
      let nearGlass: WebGLTexture | null = null;
      if (analysis !== null && analysisProgram !== null) {
        const { values, lattices } = active.buffers;
        const faces = { buffers: active.buffers, looks: this.faces.looks, values, lattices };
        const overlap = this.faces.findOverlap(shading, active.buffers);
        this.analysis.draw(analysisProgram, analysis, shading, faces, 1, overlap);
      } else {
        nearGlass = this.faces.draw(shading, active.buffers, active.faceBounds, frame.lighting);
      }
      this.faces.capSection(shading, active.buffers, nearGlass);
      models.push({ buffers: active.buffers, nearGlass });
    }
    if (shaded && frame.cage !== null) {
      for (const set of frame.cage.shaded) {
        models.push(this.drawFaceSet(set, shading, analysis, analysisProgram, frame.lighting));
      }
    }

    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    if (frame.planes !== null) {
      const { fills, borders, states } = frame.planes;
      // The planes are not cut: they show where the section lies.
      this.drawFlat(fills, states, this.planeFillColors, lines, false);
      this.drawLines(borders, states, this.planeBorderStyle, lines, 'scene', false);
    }
    if (active !== null) {
      this.drawFlat(active.buffers.regions, active.buffers.states, this.look.regions, lines, true);
    }
    if (frame.context !== null) {
      this.drawGhost(frame.context, this.look.context, models, shading, lines);
    }
    if (frame.ghost !== null) {
      if (analysis !== null && analysisProgram !== null) {
        const ghost = frame.ghost;
        const faces = { buffers: ghost, looks: this.faces.looks, values: ghost.values, lattices: ghost.lattices };
        this.drawAnalysisGhost(
          ghost,
          () => {
            this.analysis.draw(analysisProgram, analysis, shading, faces, 1, null);
          },
          () => {
            this.analysis.draw(analysisProgram, analysis, shading, faces, GHOST_ANALYSIS_BEHIND_OPACITY, null);
          },
          lines,
        );
      } else {
        this.drawGhost(frame.ghost, this.look.ghost, models, shading, lines);
      }
      // A construction curve has no faces or edges. Like the applied curve it shows through the model.
      this.drawLines(frame.ghost.curves, frame.ghost.states, this.look.ghost.edges, lines, 'over');
    }
    if (active !== null) {
      const scale =
        active.faceBounds === null ? 1 : edgeWidthScale(boundsDiagonal(active.faceBounds), frame.pose.height);
      for (const [code, width] of edgeWidths(frame.style).entries()) {
        edgeStyle.widths[code] = width * scale;
      }
      if (drawsTriangleSides(frame.style)) {
        this.drawLines(active.buffers.triangleSides, active.buffers.states, this.triangleSideStyle, lines, 'scene');
      }
      if (shaded) {
        this.drawLines(active.buffers.edges, active.buffers.states, edgeStyle, lines, 'scene');
      } else {
        // Over everything, in layers by emphasis, over a depth buffer cleared before and after: nothing of the model
        // is in it without faces, and what follows meets the depth of no edge.
        gl.depthMask(true);
        gl.clear(gl.DEPTH_BUFFER_BIT);
        this.drawLines(active.buffers.edges, active.buffers.states, edgeStyle, lines, 'layered');
        gl.clear(gl.DEPTH_BUFFER_BIT);
        gl.depthMask(false);
      }
    }
    if (frame.cage !== null) {
      this.drawCage(frame.cage, lines, shaded);
    }
    for (const buffers of frame.references) {
      gl.disable(gl.DEPTH_TEST);
      this.drawFlat(buffers.faces, buffers.states, this.look.regions, lines, true);
      this.drawFlat(buffers.regions, buffers.states, this.look.regions, lines, true);
      this.drawLines(buffers.edges, buffers.states, edgeStyle, lines, 'over');
      this.drawLines(buffers.curves, buffers.states, this.look.curves, lines, 'over');
      gl.enable(gl.DEPTH_TEST);
    }
    if (frame.marks !== null) {
      this.drawMarks(frame.marks, view, lines);
    }
    if (frame.debug !== null) {
      this.drawDebug(frame.debug, view, lines);
    }
    if (active !== null && active.buffers.curves.count > 0) {
      gl.depthMask(true);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      this.drawLines(active.buffers.curves, active.buffers.states, this.look.curves, lines, 'layered');
    }
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    this.target.end();
    // A lost context gives no fence: then no frame counts as in flight.
    const fence = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
    if (fence !== null) {
      this.inFlight.push(fence);
    }
  }

  /**
   * The ghost, over the shaded model: its faces and edges meet only its own depth, never that of the model. So a change
   * inside the material of the input shows (a blend, a pocket), and no line is left where the ghost passes through the
   * model or touches it tangentially, where a depth test against the model would fight along a jagged line. Only its
   * nearest layer is drawn, so that overlapping faces do not add up. The depth of the model is restored afterwards for
   * its edges, which thus stay on top of the ghost.
   *
   * # Preconditions
   * Blending is on and depth writes are off, as they are in this part of a frame.
   *
   * # Cost
   * Two draws of the ghost's faces, one of its edges, and the restored depth of the model's faces (`model`, none in a
   * wireframe; see `FaceShading.restoreDepth`), and those of the cage's faces or surface.
   */
  private drawGhost(
    ghost: DrawnView,
    layer: TranslucentLayer,
    models: readonly DrawnModel[],
    shading: ShadingView,
    lines: LineFrame,
  ): void {
    const gl = this.gl;
    const view = shading.view;
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    this.drawDepth(ghost.faces, view, lines);
    const g = this.ghost.program;
    if (g === null) {
      gl.clear(gl.DEPTH_BUFFER_BIT);
      this.restoreModelDepth(models, shading);
      return;
    }
    gl.useProgram(g.handle);
    gl.uniformMatrix4fv(g.uniforms.uViewProjection, false, lines.viewProjection);
    gl.uniformMatrix4fv(g.uniforms.uView, false, view);
    gl.uniform3fv(g.uniforms.uColor, layer.color);
    gl.uniform1f(g.uniforms.uOpacityFacing, GHOST_OPACITY_FACING);
    gl.uniform1f(g.uniforms.uOpacityGrazing, GHOST_OPACITY_GRAZING);
    gl.uniform4fv(g.uniforms.uSection, lines.faceSection);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, ghost.states.texture);
    gl.uniform1i(g.uniforms.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_THREADS, gl.TEXTURE_2D, ghost.threads.texture);
    gl.uniform1i(g.uniforms.uThreads, UNIT_THREADS);
    gl.depthMask(false);
    ghost.faces.draw(gl.TRIANGLES);
    this.drawLines(ghost.edges, ghost.states, layer.edges, lines, 'scene');
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    this.restoreModelDepth(models, shading);
  }

  /**
   * The ghost in an analysis, over the model in the analysis: its faces faint (`drawFaint`) where the model lies in
   * front of them, opaque (`drawOpaque`) where it does not, with their depth, then its edges.
   *
   * # Preconditions
   * Blending is on and depth writes are off, as they are in this part of a frame; the depth buffer holds the model.
   *
   * # Cost
   * Two draws of the ghost's faces and one of its edges.
   */
  private drawAnalysisGhost(ghost: DrawnView, drawOpaque: () => void, drawFaint: () => void, lines: LineFrame): void {
    const gl = this.gl;
    gl.depthFunc(gl.GREATER);
    drawFaint();
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(true);
    drawOpaque();
    gl.depthMask(false);
    this.drawLines(ghost.edges, ghost.states, this.look.ghost.edges, lines, 'scene');
  }

  /**
   * Writes the depth of the faces as the frame drew them (the model's, the cage's, the surface's; none in a
   * wireframe) into a cleared depth buffer, and turns depth writes off again.
   *
   * # Preconditions
   * Depth writes are on.
   */
  private restoreModelDepth(models: readonly DrawnModel[], shading: ShadingView): void {
    for (const model of models) {
      this.faces.restoreDepth(shading, model.buffers, model.nearGlass);
    }
    this.gl.depthMask(false);
  }

  /** Writes only the depth of triangles (corner records); nothing while the program is being compiled. */
  private drawDepth(faces: TriangleSource, view: Mat4, lines: LineFrame): void {
    const gl = this.gl;
    const t = this.translucent.program;
    if (t === null) {
      return;
    }
    gl.useProgram(t.handle);
    gl.uniformMatrix4fv(t.uniforms.uViewProjection, false, lines.viewProjection);
    gl.uniformMatrix4fv(t.uniforms.uView, false, view);
    gl.uniform4fv(t.uniforms.uSection, lines.faceSection);
    gl.colorMask(false, false, false, false);
    faces.draw(gl.TRIANGLES);
    gl.colorMask(true, true, true, true);
  }

  /** Flat-coloured triangles, coloured by their slots' emphasis from `colors`, cut by the section if `cut`. */
  private drawFlat(
    buffer: TriangleSource,
    states: SlotStateTexture,
    colors: Float32Array<ArrayBuffer>,
    frame: LineFrame,
    cut: boolean,
  ): void {
    if (buffer.count === 0) {
      return;
    }
    const gl = this.gl;
    const f = this.flat.program;
    if (f === null) {
      return;
    }
    gl.useProgram(f.handle);
    gl.uniformMatrix4fv(f.uniforms.uViewProjection, false, frame.viewProjection);
    gl.uniform4fv(f.uniforms.uColors, colors);
    gl.uniform4fv(f.uniforms.uSection, cut ? frame.faceSection : NO_SECTION);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, states.texture);
    gl.uniform1i(f.uniforms.uSlotStates, UNIT_SLOT_STATES);
    buffer.draw(gl.TRIANGLES);
    unbindTextures(gl, [[UNIT_SLOT_STATES, gl.TEXTURE_2D]]);
  }

  /**
   * Lines, coloured and sized by their slots' emphasis from `style`. With `scene` faces in front hide them; with `over`
   * nothing does; with `layered` nothing does either, but each writes its emphasis as depth, so that the depth buffer
   * must have been cleared before and depth writes be on. Cut by the section unless `cut` is false.
   */
  private drawLines(
    buffer: SegmentSource,
    states: SlotStateTexture,
    style: LineStyle,
    frame: LineFrame,
    depth: LineDepth,
    cut = true,
    program: ProgramRequest<LineUniforms> = this.line,
  ): void {
    if (buffer.count === 0) {
      return;
    }
    const gl = this.gl;
    const l = program.program;
    if (l === null) {
      return;
    }
    gl.useProgram(l.handle);
    gl.uniformMatrix4fv(l.uniforms.uViewProjection, false, frame.viewProjection);
    gl.uniform4fv(l.uniforms.uColors, style.colors);
    gl.uniform1fv(l.uniforms.uWidths, style.widths);
    gl.uniform1f(l.uniforms.uPixelRatio, frame.pixelRatio);
    gl.uniform2f(l.uniforms.uViewport, frame.width, frame.height);
    gl.uniform1f(l.uniforms.uPull, frame.pull);
    gl.uniform1i(l.uniforms.uLayered, depth === 'layered' ? 1 : 0);
    gl.uniform4fv(l.uniforms.uSection, cut ? frame.lineSection : NO_SECTION);
    gl.uniform2f(l.uniforms.uDash, style.dash[0] * frame.pixelRatio, style.dash[1] * frame.pixelRatio);
    gl.uniform2f(l.uniforms.uStyleScale, style.scale[0], style.scale[1]);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, states.texture);
    gl.uniform1i(l.uniforms.uSlotStates, UNIT_SLOT_STATES);
    if (depth === 'over') {
      gl.disable(gl.DEPTH_TEST);
    }
    buffer.draw();
    gl.enable(gl.DEPTH_TEST);
    unbindTextures(gl, [[UNIT_SLOT_STATES, gl.TEXTURE_2D]]);
  }

  /**
   * The faces of the cage or the pieces of its surface (see `CageBuffers.shaded`), shaded as the faces of the model
   * are, or in the analysis if one is shown (a curvature map and a strain tint need values that these faces do not have:
   * they keep their look), with the caps of a section.
   *
   * # Cost
   * As for the faces of the model: three draws (shadow, occlusion, shading), with a section more; the shadow and the
   * occlusion are those of this set alone.
   */
  private drawFaceSet(
    set: ShadedSet,
    shading: ShadingView,
    analysis: FaceAnalysis | null,
    analysisProgram: Program<AnalysisUniforms> | null,
    lighting: Lighting,
  ): DrawnModel {
    let nearGlass: WebGLTexture | null = null;
    if (analysis !== null && analysisProgram !== null && !needsValues(analysis.kind)) {
      const overlap = this.faces.findOverlap(shading, set.faces);
      const faces = { buffers: set.faces, looks: this.faces.looks, values: null, lattices: null };
      this.analysis.draw(analysisProgram, analysis, shading, faces, 1, overlap);
    } else {
      nearGlass = this.faces.draw(shading, set.faces, set.bounds, lighting);
    }
    this.faces.capSection(shading, set.faces, nearGlass);
    return { buffers: set.faces, nearGlass };
  }

  /**
   * The control cage of a SubD over what the frame drew: the cage's faces translucent where they are emphasized and not
   * drawn shaded (see `CageBuffers.fillsFaces`), then its edges and its dots. Where faces lie in front of them they are
   * drawn first fainter and thinner over everything, then in full where nothing lies in front; in a wireframe, which
   * has no faces, in full over everything.
   *
   * # Preconditions
   * Blending is on and depth writes are off, as they are in this part of a frame.
   *
   * # Cost
   * One draw of the faces for the fill, two draws each of the edges and of the dots (one in a wireframe).
   */
  private drawCage(cage: CageBuffers, lines: LineFrame, shaded: boolean): void {
    if (shaded && cage.fillsFaces) {
      this.drawFlat(cage.faces, cage.states, this.cageFaceColors, lines, true);
    }
    if (!cage.hasCage) {
      return;
    }
    this.drawCageLines(cage.edges, cage.states, this.look.cageEdges, this.look.cageEdgesBehind, lines, shaded);
    this.drawCageLines(cage.dots, cage.states, this.look.cageDots, this.look.cageDotsBehind, lines, shaded);
  }

  /** Lines of a cage in their own style: faint over everything first if faces hide some (`shaded`), then in full. */
  private drawCageLines(
    buffer: SegmentBuffer,
    states: SlotStateTexture,
    style: LineStyle,
    behind: LineStyle,
    lines: LineFrame,
    shaded: boolean,
  ): void {
    if (shaded) {
      this.drawLines(buffer, states, behind, lines, 'over', true, this.styledLine);
    }
    this.drawLines(buffer, states, style, lines, shaded ? 'scene' : 'over', true, this.styledLine);
  }

  /**
   * Opaque analysis surfaces write depth so each sample sees only the nearest sheet of the surface.
   * Then the lines, style by style, hidden where faces lie in front of them. Those that show behind the
   * faces are drawn there first, fainter and thinner. Then the translucent areas, colour by colour (see
   * `drawTranslucent`): with the alpha of their colour where no face lies in front, and where one does with that alpha
   * times `MARK_BEHIND_OPACITY` if they show behind the faces, else not at all.
   *
   * # Cost
   * One draw per line style and opaque surface colour, two for translucent or occluded marks.
   * A few allocations per style.
   */
  private drawMarks(marks: MarkBuffers, view: Mat4, lines: LineFrame): void {
    for (const area of marks.areas) {
      const [r, g, b, a] = area.color;
      if (a === 1 && area.behind !== 'faint') {
        this.gl.depthMask(true);
        this.drawTranslucent(area.triangles, [r, g, b], a, 0, view, lines);
        this.gl.depthMask(false);
      }
    }
    for (const layer of marks.layers) {
      if (layer.style.behind === 'faint') {
        this.drawLines(layer.segments, marks.states, markStyle(layer.style, true), lines, 'over');
      }
      this.drawLines(layer.segments, marks.states, markStyle(layer.style, false), lines, 'scene');
    }
    for (const area of marks.areas) {
      const [r, g, b, a] = area.color;
      if (a === 1 && area.behind !== 'faint') continue;
      const behind = area.behind === 'faint' ? a * MARK_BEHIND_OPACITY : 0;
      this.drawTranslucent(area.triangles, [r, g, b], a, behind, view, lines);
    }
  }

  /**
   * The debug values, each in its colour as its placement says: placed freely, its triangles translucent (see
   * `drawTranslucent`) and its lines over everything, never cut by a section; on the model, its lines and dots thin and
   * hidden where faces lie in front, and cut, as the edges.
   *
   * # Cost
   * Per value two draws of the triangles and one of the lines, or one of the lines and one of the dots.
   */
  private drawDebug(debug: DebugBuffers, view: Mat4, lines: LineFrame): void {
    for (const layer of debug.layers) {
      const color = opaque(uniformTable(layer.color));
      if (layer.placement === 'free') {
        this.drawTranslucent(layer.triangles, layer.color, DEBUG_OPACITY_FRONT, DEBUG_OPACITY_BEHIND, view, lines);
        const stroke = lineStyle(color, uniformTable(DEBUG_STROKE_WIDTH));
        this.drawLines(layer.lines, debug.states, stroke, lines, 'over', false);
      } else {
        const stroke = lineStyle(color, uniformTable(DEBUG_ON_MODEL_STROKE_WIDTH));
        this.drawLines(layer.lines, debug.states, stroke, lines, 'scene');
        const dot = lineStyle(color, uniformTable(DEBUG_ON_MODEL_DOT_WIDTH));
        this.drawLines(layer.dots, debug.states, dot, lines, 'scene');
      }
    }
  }

  /**
   * Translucent shaded triangles (corner records) in one colour: with `front` where nothing of the depth buffer lies in
   * front of them, then with `behind` everywhere, so that what lies behind the model shows fainter.
   */
  private drawTranslucent(
    faces: TriangleSource,
    color: Vec3,
    front: number,
    behind: number,
    view: Mat4,
    lines: LineFrame,
  ): void {
    if (faces.count === 0) {
      return;
    }
    const gl = this.gl;
    const g = this.translucent.program;
    if (g === null) {
      return;
    }
    gl.useProgram(g.handle);
    gl.uniformMatrix4fv(g.uniforms.uViewProjection, false, lines.viewProjection);
    gl.uniformMatrix4fv(g.uniforms.uView, false, view);
    gl.uniform3fv(g.uniforms.uColor, color);
    gl.uniform4fv(g.uniforms.uSection, NO_SECTION);
    for (const [depthTest, opacity] of [
      [true, front],
      [false, behind],
    ] as const) {
      if (opacity === 0) continue;
      if (depthTest) {
        gl.enable(gl.DEPTH_TEST);
      } else {
        gl.disable(gl.DEPTH_TEST);
      }
      gl.uniform1f(g.uniforms.uOpacity, opacity);
      faces.draw(gl.TRIANGLES);
    }
    gl.enable(gl.DEPTH_TEST);
  }

  /** Releases programs and resources. */
  dispose(): void {
    for (const fence of this.inFlight) {
      this.gl.deleteSync(fence);
    }
    this.inFlight.length = 0;
    this.swatches.dispose();
    this.faces.dispose();
    this.analysis.dispose();
    this.target.dispose();
    this.programs.dispose();
  }
}
