// One frame of the view, pass by pass: the background, the key light's shadow and the ambient occlusion of the active
// view's faces, its shaded faces, the base planes, its regions, the ghost of an unapplied change, the sides of its
// triangles, its edges, the debug values, and the sketch curves on top. The faces of cosmetic threads, shaded and in
// the ghost, show the relief of the thread (see the thread relief of the shaders). The display style decides about
// faces and edges: shaded with edges draws both, shaded with edges and triangles also the sides of the triangles under
// the edges, shaded only the emphasized edges, a wireframe no faces (nor their shadow and occlusion) and every edge
// over everything, emphasized ones on top.
//
// Every line goes through one line program (see the line shader); the passes differ only in their depth: edges and
// borders of base planes are hidden by faces in front of them, the lines of debug values placed freely and the sketch
// curves are not. Lines write no depth, so that their antialiased fringes hide nothing; the sketch curves, drawn last
// over a cleared depth buffer, write their emphasis as depth instead, so that emphasized curves lie on top without
// sorting them on every hover.
//
// The viewer draws its own background, so that it needs no stylesheet of the UI and its canvas can be opaque. The
// programs are compiled in the background (see `ProgramCache`); a frame draws what is ready and falls back to plainer
// passes for the rest: the background first, then the faces in a plain shading until the physically based one and the
// studio light are ready, then the shadow and the occlusion as their programs come.
import type { DisplayStyle, Vec3 } from '../api';
import type { CameraPose, Viewport } from '../camera/camera';
import { cameraBasis, pixelSize, viewMatrix, viewProjectionMatrix } from '../camera/camera';
import type { EmphasisTable } from '../emphasis';
import type { Bounds } from '../math/bounds';
import { boundsDiagonal } from '../math/bounds';
import type { Mat4 } from '../math/mat4';
import { rotationBlock } from '../math/mat4';
import { AmbientOcclusion, OCCLUSION_MAX_PIXELS, OCCLUSION_SCENE_SHARE } from './ambient-occlusion';
import { SPECULAR_LEVELS, StudioLight } from './environment';
import { ProgramCache } from './gl/program';
import type { ProgramRequest } from './gl/program';
import { bindTexture, drawFullscreen } from './gl/resources';
import type { DebugBuffers } from './debug-buffers';
import type { SegmentBuffer, SlotStateTexture, VertexBuffer } from './gpu-buffers';
import { EXPOSURE, KEY_COLOR, KEY_DIRECTION, KEY_RADIUS, keyLightWorld, shadowProjection } from './lighting';
import { linearColor, MATERIALS, normalReflectance } from './materials';
import type { Rgba } from './palette';
import {
  BACKGROUND_BOTTOM,
  BACKGROUND_TOP,
  BASE_PLANE_BORDER,
  BASE_PLANE_BORDER_WIDTHS,
  BASE_PLANE_FILL,
  DEBUG_ON_MODEL_DOT_WIDTH,
  DEBUG_ON_MODEL_STROKE_WIDTH,
  DEBUG_OPACITY_BEHIND,
  DEBUG_OPACITY_FRONT,
  DEBUG_STROKE_WIDTH,
  EDGE_COLORS,
  EDGE_WIDTHS,
  edgeWidths,
  edgeWidthScale,
  FACE_TINT,
  FACE_TINT_GRAZING,
  FACE_TINT_WEIGHT,
  GHOST_COLOR,
  GHOST_EDGE,
  GHOST_EDGE_WIDTH,
  GHOST_OPACITY_FACING,
  GHOST_OPACITY_GRAZING,
  opaque,
  REGION_FILL,
  SKETCH_STROKE,
  SKETCH_STROKE_WIDTH,
  TRIANGLE_SIDE_COLOR,
  TRIANGLE_SIDE_WIDTH,
} from './palette';
import { ShadowMap } from './shadow-map';
import { FULLSCREEN_VERTEX } from './shaders/common';
import { BACKGROUND_FRAGMENT, FLAT_FRAGMENT, FLAT_VERTEX } from './shaders/flat';
import { LINE_FRAGMENT, LINE_VERTEX } from './shaders/line';
import {
  GHOST_FRAGMENT,
  GHOST_VERTEX,
  PLAIN_FRAGMENT,
  SHADOW_MAP_SIZE,
  SURFACE_FRAGMENT,
  SURFACE_VERTEX,
  TRANSLUCENT_FRAGMENT,
  TRANSLUCENT_VERTEX,
} from './shaders/surface';
import type { PlaneBuffers, ViewBuffers } from './view-buffers';

/**
 * How far lines are drawn in front of their faces, in pixels of depth: a fixed depth would show lines behind steps. It
 * is about the reach of a plain edge's quad beside the edge (half its width and the fringe), so that a face inclined
 * towards the viewer beside its edge does not cut the line.
 */
const LINE_PULL_PIXELS = 1.5;

/**
 * The distance of the eye the shading assumes, in heights of the view's larger side: about that of a normal lens for
 * this framing, so that flat faces catch the gentle gradients of a photograph.
 */
const EYE_DISTANCE_FACTOR = 2.2;

/**
 * The polygon offset of the shaded faces (slope factor, constant units): pushed back a little, so that their edges and
 * the regions on them win the depth test.
 */
const FACE_OFFSET_FACTOR = 1;
const FACE_OFFSET_UNITS = 1;

/** Texture units of the passes. */
const UNIT_SLOT_STATES = 0;
const UNIT_SPECULAR = 1;
const UNIT_IRRADIANCE = 2;
const UNIT_REFLECTANCE_TABLE = 3;
const UNIT_SHADOW = 4;
const UNIT_OCCLUSION = 5;
const UNIT_THREADS = 6;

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
  readonly active: { readonly buffers: ViewBuffers; readonly faceBounds: Bounds | null } | null;
  /** The ghost of an unapplied change, or none; it does not enter shadows or occlusion. */
  readonly ghost: ViewBuffers | null;
  /** Objects drawn from other views over the model, each with its emphasis. */
  readonly references: readonly ViewBuffers[];
  /** The base planes. */
  readonly planes: PlaneBuffers | null;
  /** The debug values, or none. */
  readonly debug: DebugBuffers | null;
}

/** The four colours of an emphasis table, packed for a `vec4` array uniform. */
function packColors(table: EmphasisTable<Rgba>): Float32Array<ArrayBuffer> {
  return new Float32Array(table.flat());
}

/** The same entry for every emphasis code: for geometry drawn without emphasis. */
function uniformTable<T>(entry: T): EmphasisTable<T> {
  return [entry, entry, entry, entry];
}

/** How a pass of lines meets the depth: hidden by faces, over everything, or over everything by emphasis. */
type LineDepth = 'scene' | 'over' | 'layered';

/** A table of colours and one of widths, packed for the line program. */
interface LineStyle {
  readonly colors: Float32Array<ArrayBuffer>;
  readonly widths: Float32Array<ArrayBuffer>;
}

/** The style of lines from their colours and widths by emphasis. */
function lineStyle(colors: EmphasisTable<Rgba>, widths: EmphasisTable<number>): LineStyle {
  return { colors: packColors(colors), widths: new Float32Array(widths) };
}

/** What every pass of lines in a frame shares. */
interface LineFrame {
  readonly viewProjection: Mat4;
  /** The pull of lines towards the viewer, a share of the depth range. */
  readonly pull: number;
  /** Device pixels per CSS pixel. */
  readonly pixelRatio: number;
  readonly width: number;
  readonly height: number;
}

type LineUniforms =
  'uViewProjection' | 'uSlotStates' | 'uColors' | 'uWidths' | 'uPixelRatio' | 'uViewport' | 'uPull' | 'uLayered';

const LINE_UNIFORMS: readonly LineUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uColors',
  'uWidths',
  'uPixelRatio',
  'uViewport',
  'uPull',
  'uLayered',
];

type SurfaceUniforms =
  | 'uViewProjection'
  | 'uSlotStates'
  | 'uBaseColor'
  | 'uMetallic'
  | 'uRoughness'
  | 'uReflectance'
  | 'uTint'
  | 'uTintWeight'
  | 'uTintGrazing'
  | 'uView'
  | 'uViewRotation'
  | 'uEyeDistance'
  | 'uSpecular'
  | 'uIrradiance'
  | 'uSpecularLevels'
  | 'uReflectanceTable'
  | 'uShadow'
  | 'uShadowMatrix'
  | 'uShadowTexel'
  | 'uOcclusion'
  | 'uViewport'
  | 'uKeyDirection'
  | 'uKeyColor'
  | 'uKeyRadius'
  | 'uExposure'
  | 'uThreads';

const SURFACE_UNIFORMS: readonly SurfaceUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uBaseColor',
  'uMetallic',
  'uRoughness',
  'uReflectance',
  'uTint',
  'uTintWeight',
  'uTintGrazing',
  'uView',
  'uViewRotation',
  'uEyeDistance',
  'uSpecular',
  'uIrradiance',
  'uSpecularLevels',
  'uReflectanceTable',
  'uShadow',
  'uShadowMatrix',
  'uShadowTexel',
  'uOcclusion',
  'uViewport',
  'uKeyDirection',
  'uKeyColor',
  'uKeyRadius',
  'uExposure',
  'uThreads',
];

type GhostUniforms =
  'uViewProjection' | 'uView' | 'uColor' | 'uOpacityFacing' | 'uOpacityGrazing' | 'uSlotStates' | 'uThreads';

type PlainUniforms = 'uViewProjection' | 'uSlotStates' | 'uBaseColor' | 'uTint' | 'uTintWeight' | 'uViewRotation';

const PLAIN_UNIFORMS: readonly PlainUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uBaseColor',
  'uTint',
  'uTintWeight',
  'uViewRotation',
];

/**
 * The renderer: its programs and the resources shared by all frames. Invariant: all are valid until disposed; the
 * programs are requested in the constructor and used once the cache found them linked.
 */
export class Renderer {
  private readonly programs: ProgramCache;
  private readonly studio: StudioLight;
  private readonly occlusion: AmbientOcclusion;
  private readonly shadowMap: ShadowMap;
  private readonly background: ProgramRequest<'uTop' | 'uBottom' | 'uHeight'>;
  private readonly surface: ProgramRequest<SurfaceUniforms>;
  private readonly plain: ProgramRequest<PlainUniforms>;
  private readonly translucent: ProgramRequest<'uViewProjection' | 'uView' | 'uColor' | 'uOpacity'>;
  private readonly ghost: ProgramRequest<GhostUniforms>;
  private readonly flat: ProgramRequest<'uViewProjection' | 'uSlotStates' | 'uColors'>;
  private readonly line: ProgramRequest<LineUniforms>;
  /**
   * The edges' style; its widths are those of the display style (see `edgeWidths`) scaled for the model's size on
   * screen in every frame.
   */
  private readonly edgeStyle = lineStyle(EDGE_COLORS, EDGE_WIDTHS);
  /**
   * The sides of the triangles: one colour and one width whatever the emphasis of their face, which its tint shows, and
   * not scaled for the model's size on screen as the edges are, so that they stay as thin and as readable at every
   * zoom.
   */
  private readonly triangleSideStyle = lineStyle(uniformTable(TRIANGLE_SIDE_COLOR), uniformTable(TRIANGLE_SIDE_WIDTH));
  private readonly planeBorderStyle = lineStyle(BASE_PLANE_BORDER, BASE_PLANE_BORDER_WIDTHS);
  private readonly ghostEdgeStyle = lineStyle(uniformTable(GHOST_EDGE), uniformTable(GHOST_EDGE_WIDTH));
  private readonly curveStyle = lineStyle(opaque(SKETCH_STROKE), SKETCH_STROKE_WIDTH);
  private readonly planeFillColors = packColors(BASE_PLANE_FILL);
  private readonly regionColors = packColors(REGION_FILL);
  private readonly baseColors = new Float32Array(MATERIALS.flatMap((m) => linearColor(m.baseColor)));
  private readonly metallic = new Float32Array(MATERIALS.map((m) => m.metallic));
  private readonly roughness = new Float32Array(MATERIALS.map((m) => m.roughness));
  private readonly reflectance = new Float32Array(MATERIALS.map((m) => normalReflectance(m.ior)));
  private readonly tints = new Float32Array(FACE_TINT.flat());
  private readonly tintWeights = new Float32Array(FACE_TINT_WEIGHT);

  /**
   * Requests the programs; none is compiled or asked for here.
   *
   * # Errors
   * Throws `ViewerBug` if a target is incomplete.
   */
  constructor(private readonly gl: WebGL2RenderingContext) {
    const programs = new ProgramCache(gl);
    this.programs = programs;
    // The background first, then the faces' plain shading: the order in which the browser compiles them.
    this.background = programs.request({
      vertex: FULLSCREEN_VERTEX,
      fragment: BACKGROUND_FRAGMENT,
      uniforms: ['uTop', 'uBottom', 'uHeight'],
    });
    this.plain = programs.request({ vertex: SURFACE_VERTEX, fragment: PLAIN_FRAGMENT, uniforms: PLAIN_UNIFORMS });
    this.line = programs.request({ vertex: LINE_VERTEX, fragment: LINE_FRAGMENT, uniforms: LINE_UNIFORMS });
    this.flat = programs.request({
      vertex: FLAT_VERTEX,
      fragment: FLAT_FRAGMENT,
      uniforms: ['uViewProjection', 'uSlotStates', 'uColors'],
    });
    this.translucent = programs.request({
      vertex: TRANSLUCENT_VERTEX,
      fragment: TRANSLUCENT_FRAGMENT,
      uniforms: ['uViewProjection', 'uView', 'uColor', 'uOpacity'],
    });
    this.ghost = programs.request({
      vertex: GHOST_VERTEX,
      fragment: GHOST_FRAGMENT,
      uniforms: ['uViewProjection', 'uView', 'uColor', 'uOpacityFacing', 'uOpacityGrazing', 'uSlotStates', 'uThreads'],
    });
    this.surface = programs.request({ vertex: SURFACE_VERTEX, fragment: SURFACE_FRAGMENT, uniforms: SURFACE_UNIFORMS });
    this.studio = new StudioLight(gl, programs);
    this.shadowMap = new ShadowMap(gl, programs);
    this.occlusion = new AmbientOcclusion(gl, programs);
  }

  /**
   * Whether a program the frames draw with is still being compiled: the frame just drawn fell back to a plainer pass,
   * and another frame is needed once it is ready.
   */
  get pending(): boolean {
    return this.programs.pending;
  }

  /**
   * Draws a frame into the default framebuffer.
   *
   * # Cost
   * Three draws of the active view's faces (shadow, occlusion, shading; none in a wireframe), one of its edges, regions
   * and sketch curves, those of the debug values (see `drawDebug`), a few fullscreen passes, and where the style draws
   * them one of the sides of the triangles. A line costs one instance of four vertices per segment; the plain edges of
   * a shaded view cost theirs as well, drawn without width.
   */
  draw(frame: FrameInput): void {
    const gl = this.gl;
    this.programs.poll();
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, frame.width, frame.height);
    gl.depthMask(true);
    // Until the background is compiled, the frame is cleared to the colour at its bottom.
    gl.clearColor(...BACKGROUND_BOTTOM, 1);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.disable(gl.BLEND);
    gl.disable(gl.DEPTH_TEST);
    const background = this.background.program;
    if (background !== null) {
      gl.useProgram(background.handle);
      gl.uniform3fv(background.uniforms.uTop, BACKGROUND_TOP);
      gl.uniform3fv(background.uniforms.uBottom, BACKGROUND_BOTTOM);
      gl.uniform1f(background.uniforms.uHeight, frame.height);
      drawFullscreen(gl);
    }
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);

    const view = viewMatrix(frame.pose);
    const viewProjection = viewProjectionMatrix(frame.pose, frame.viewport, frame.reach);
    const lines: LineFrame = {
      viewProjection,
      pull: (LINE_PULL_PIXELS * pixelSize(frame.pose, frame.viewport)) / frame.reach,
      pixelRatio: frame.width / frame.viewport.width,
      width: frame.width,
      height: frame.height,
    };

    const active = frame.active;
    const shaded = frame.style !== 'wireframe';
    if (shaded && active !== null && active.buffers.faces.count > 0 && active.faceBounds !== null) {
      this.drawShaded(frame, active.buffers, active.faceBounds, view, viewProjection);
    }

    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    if (frame.planes !== null) {
      const { fills, borders, states } = frame.planes;
      this.drawFlat(fills, states, this.planeFillColors, viewProjection);
      this.drawLines(borders, states, this.planeBorderStyle, lines, 'scene');
    }
    if (active !== null) {
      this.drawFlat(active.buffers.regions, active.buffers.states, this.regionColors, viewProjection);
    }
    if (frame.ghost !== null) {
      this.drawGhost(frame.ghost, shaded ? (active?.buffers.faces ?? null) : null, view, lines);
    }
    if (active !== null) {
      const scale =
        active.faceBounds === null ? 1 : edgeWidthScale(boundsDiagonal(active.faceBounds), frame.pose.height);
      for (const [code, width] of edgeWidths(frame.style).entries()) {
        this.edgeStyle.widths[code] = width * scale;
      }
      if (drawsTriangleSides(frame.style)) {
        this.drawLines(active.buffers.triangleSides, active.buffers.states, this.triangleSideStyle, lines, 'scene');
      }
      if (shaded) {
        this.drawLines(active.buffers.edges, active.buffers.states, this.edgeStyle, lines, 'scene');
      } else {
        // Over everything, in layers by emphasis, over a depth buffer cleared before and after: nothing of the model
        // is in it without faces, and what follows meets the depth of no edge.
        gl.depthMask(true);
        gl.clear(gl.DEPTH_BUFFER_BIT);
        this.drawLines(active.buffers.edges, active.buffers.states, this.edgeStyle, lines, 'layered');
        gl.clear(gl.DEPTH_BUFFER_BIT);
        gl.depthMask(false);
      }
    }
    for (const buffers of frame.references) {
      gl.disable(gl.DEPTH_TEST);
      this.drawFlat(buffers.faces, buffers.states, this.regionColors, viewProjection);
      this.drawFlat(buffers.regions, buffers.states, this.regionColors, viewProjection);
      this.drawLines(buffers.edges, buffers.states, this.edgeStyle, lines, 'over');
      this.drawLines(buffers.curves, buffers.states, this.curveStyle, lines, 'over');
      gl.enable(gl.DEPTH_TEST);
    }
    if (frame.debug !== null) {
      this.drawDebug(frame.debug, view, lines);
    }
    if (active !== null && active.buffers.curves.count > 0) {
      gl.depthMask(true);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      this.drawLines(active.buffers.curves, active.buffers.states, this.curveStyle, lines, 'layered');
    }
    gl.depthMask(true);
    gl.disable(gl.BLEND);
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
   * Two draws of the ghost's faces, one of its edges and one of the active view's faces (`modelFaces`, none in a
   * wireframe), which writes depth only.
   */
  private drawGhost(ghost: ViewBuffers, modelFaces: VertexBuffer | null, view: Mat4, lines: LineFrame): void {
    const gl = this.gl;
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    this.drawDepth(ghost.faces, view, lines);
    const g = this.ghost.program;
    if (g === null) {
      gl.clear(gl.DEPTH_BUFFER_BIT);
      this.restoreModelDepth(modelFaces, view, lines);
      return;
    }
    gl.useProgram(g.handle);
    gl.uniformMatrix4fv(g.uniforms.uViewProjection, false, lines.viewProjection);
    gl.uniformMatrix4fv(g.uniforms.uView, false, view);
    gl.uniform3fv(g.uniforms.uColor, GHOST_COLOR);
    gl.uniform1f(g.uniforms.uOpacityFacing, GHOST_OPACITY_FACING);
    gl.uniform1f(g.uniforms.uOpacityGrazing, GHOST_OPACITY_GRAZING);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, ghost.states.texture);
    gl.uniform1i(g.uniforms.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_THREADS, gl.TEXTURE_2D, ghost.threads.texture);
    gl.uniform1i(g.uniforms.uThreads, UNIT_THREADS);
    gl.depthMask(false);
    ghost.faces.draw(gl.TRIANGLES);
    this.drawLines(ghost.edges, ghost.states, this.ghostEdgeStyle, lines, 'scene');
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    this.restoreModelDepth(modelFaces, view, lines);
  }

  /**
   * Writes the depth of the model's faces (none in a wireframe) into a cleared depth buffer, pushed back as when they
   * were shaded, and turns depth writes off again.
   *
   * # Preconditions
   * Depth writes are on.
   */
  private restoreModelDepth(modelFaces: VertexBuffer | null, view: Mat4, lines: LineFrame): void {
    const gl = this.gl;
    if (modelFaces !== null) {
      gl.enable(gl.POLYGON_OFFSET_FILL);
      gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
      this.drawDepth(modelFaces, view, lines);
      gl.disable(gl.POLYGON_OFFSET_FILL);
    }
    gl.depthMask(false);
  }

  /** Writes only the depth of triangles (corner records); nothing while the program is being compiled. */
  private drawDepth(faces: VertexBuffer, view: Mat4, lines: LineFrame): void {
    const gl = this.gl;
    const t = this.translucent.program;
    if (t === null) {
      return;
    }
    gl.useProgram(t.handle);
    gl.uniformMatrix4fv(t.uniforms.uViewProjection, false, lines.viewProjection);
    gl.uniformMatrix4fv(t.uniforms.uView, false, view);
    gl.colorMask(false, false, false, false);
    faces.draw(gl.TRIANGLES);
    gl.colorMask(true, true, true, true);
  }

  /** The shadow, the occlusion and the shaded faces of the active view. */
  private drawShaded(
    frame: FrameInput,
    buffers: ViewBuffers,
    faceBounds: Bounds,
    view: Mat4,
    viewProjection: Mat4,
  ): void {
    const gl = this.gl;
    const drawFaces = (): void => {
      buffers.faces.draw(gl.TRIANGLES);
    };
    const basis = cameraBasis(frame.pose);
    const shadow = shadowProjection(keyLightWorld(basis), faceBounds, SHADOW_MAP_SIZE);
    this.shadowMap.render(shadow.viewProjection, frame.width, frame.height, drawFaces);
    const halfHeight = frame.pose.height / 2;
    const halfWidth = halfHeight * (frame.viewport.width / frame.viewport.height);
    const devicePixel = frame.pose.height / frame.height;
    const occlusion = this.occlusion.render(
      {
        width: frame.width,
        height: frame.height,
        view,
        viewProjection,
        halfWidth,
        halfHeight,
        reach: frame.reach,
        radius: Math.min(boundsDiagonal(faceBounds) * OCCLUSION_SCENE_SHARE, devicePixel * OCCLUSION_MAX_PIXELS),
      },
      drawFaces,
    );

    const studio = this.studio.textures();
    const s = this.surface.program;
    if (studio === null || s === null) {
      this.drawPlain(buffers, viewProjection, view);
      return;
    }
    const u = s.uniforms;
    gl.useProgram(s.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, viewProjection);
    gl.uniformMatrix4fv(u.uView, false, view);
    gl.uniformMatrix3fv(u.uViewRotation, false, rotationBlock(view));
    gl.uniform1f(u.uEyeDistance, EYE_DISTANCE_FACTOR * Math.max(frame.pose.height, halfWidth * 2));
    gl.uniform3fv(u.uBaseColor, this.baseColors);
    gl.uniform1fv(u.uMetallic, this.metallic);
    gl.uniform1fv(u.uRoughness, this.roughness);
    gl.uniform1fv(u.uReflectance, this.reflectance);
    gl.uniform3fv(u.uTint, this.tints);
    gl.uniform1fv(u.uTintWeight, this.tintWeights);
    gl.uniform1f(u.uTintGrazing, FACE_TINT_GRAZING);
    gl.uniform1f(u.uSpecularLevels, SPECULAR_LEVELS - 1);
    gl.uniformMatrix4fv(u.uShadowMatrix, false, shadow.textureMatrix);
    gl.uniform1f(u.uShadowTexel, shadow.texel);
    gl.uniform2f(u.uViewport, frame.width, frame.height);
    gl.uniform3fv(u.uKeyDirection, KEY_DIRECTION);
    gl.uniform3fv(u.uKeyColor, KEY_COLOR);
    gl.uniform1f(u.uKeyRadius, KEY_RADIUS);
    gl.uniform1f(u.uExposure, EXPOSURE);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_SPECULAR, gl.TEXTURE_CUBE_MAP, studio.specular);
    gl.uniform1i(u.uSpecular, UNIT_SPECULAR);
    bindTexture(gl, UNIT_IRRADIANCE, gl.TEXTURE_CUBE_MAP, studio.irradiance);
    gl.uniform1i(u.uIrradiance, UNIT_IRRADIANCE);
    bindTexture(gl, UNIT_REFLECTANCE_TABLE, gl.TEXTURE_2D, studio.reflectanceTable);
    gl.uniform1i(u.uReflectanceTable, UNIT_REFLECTANCE_TABLE);
    bindTexture(gl, UNIT_SHADOW, gl.TEXTURE_2D, this.shadowMap.texture);
    gl.uniform1i(u.uShadow, UNIT_SHADOW);
    bindTexture(gl, UNIT_OCCLUSION, gl.TEXTURE_2D, occlusion);
    gl.uniform1i(u.uOcclusion, UNIT_OCCLUSION);
    bindTexture(gl, UNIT_THREADS, gl.TEXTURE_2D, buffers.threads.texture);
    gl.uniform1i(u.uThreads, UNIT_THREADS);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    drawFaces();
    gl.disable(gl.POLYGON_OFFSET_FILL);
    this.unbindTextures([
      [UNIT_OCCLUSION, gl.TEXTURE_2D],
      [UNIT_SHADOW, gl.TEXTURE_2D],
      [UNIT_REFLECTANCE_TABLE, gl.TEXTURE_2D],
      [UNIT_IRRADIANCE, gl.TEXTURE_CUBE_MAP],
      [UNIT_SPECULAR, gl.TEXTURE_CUBE_MAP],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }

  /**
   * The faces of the active view in the plain shading, while the physically based one or the studio light is not
   * ready; nothing while the plain one is being compiled either.
   */
  private drawPlain(buffers: ViewBuffers, viewProjection: Mat4, view: Mat4): void {
    const p = this.plain.program;
    if (p === null) {
      return;
    }
    const gl = this.gl;
    const u = p.uniforms;
    gl.useProgram(p.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, viewProjection);
    gl.uniformMatrix3fv(u.uViewRotation, false, rotationBlock(view));
    gl.uniform3fv(u.uBaseColor, this.baseColors);
    gl.uniform3fv(u.uTint, this.tints);
    gl.uniform1fv(u.uTintWeight, this.tintWeights);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    buffers.faces.draw(gl.TRIANGLES);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    this.unbindTextures([[UNIT_SLOT_STATES, gl.TEXTURE_2D]]);
  }

  /** Flat-coloured triangles, coloured by their slots' emphasis from `colors`. */
  private drawFlat(
    buffer: VertexBuffer,
    states: SlotStateTexture,
    colors: Float32Array<ArrayBuffer>,
    viewProjection: Mat4,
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
    gl.uniformMatrix4fv(f.uniforms.uViewProjection, false, viewProjection);
    gl.uniform4fv(f.uniforms.uColors, colors);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, states.texture);
    gl.uniform1i(f.uniforms.uSlotStates, UNIT_SLOT_STATES);
    buffer.draw(gl.TRIANGLES);
    this.unbindTextures([[UNIT_SLOT_STATES, gl.TEXTURE_2D]]);
  }

  /**
   * Lines, coloured and sized by their slots' emphasis from `style`. With `scene` faces in front hide them; with `over`
   * nothing does; with `layered` nothing does either, but each writes its emphasis as depth, so that the depth buffer
   * must have been cleared before and depth writes be on.
   */
  private drawLines(
    buffer: SegmentBuffer,
    states: SlotStateTexture,
    style: LineStyle,
    frame: LineFrame,
    depth: LineDepth,
  ): void {
    if (buffer.count === 0) {
      return;
    }
    const gl = this.gl;
    const l = this.line.program;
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
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, states.texture);
    gl.uniform1i(l.uniforms.uSlotStates, UNIT_SLOT_STATES);
    if (depth === 'over') {
      gl.disable(gl.DEPTH_TEST);
    }
    buffer.draw();
    gl.enable(gl.DEPTH_TEST);
    this.unbindTextures([[UNIT_SLOT_STATES, gl.TEXTURE_2D]]);
  }

  /**
   * The debug values, each in its colour as its placement says: placed freely, its triangles translucent (see
   * `drawTranslucent`) and its lines over everything; on the model, its lines and dots thin and hidden where faces lie
   * in front, as the edges.
   *
   * # Cost
   * Per value two draws of the triangles and one of the lines, or one of the lines and one of the dots.
   */
  private drawDebug(debug: DebugBuffers, view: Mat4, lines: LineFrame): void {
    for (const layer of debug.layers) {
      const color = opaque(uniformTable(layer.color));
      if (layer.placement === 'free') {
        this.drawTranslucent(layer.triangles, layer.color, DEBUG_OPACITY_FRONT, DEBUG_OPACITY_BEHIND, view, lines);
        this.drawLines(layer.lines, debug.states, lineStyle(color, uniformTable(DEBUG_STROKE_WIDTH)), lines, 'over');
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
    faces: VertexBuffer,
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
    for (const [depthTest, opacity] of [
      [true, front],
      [false, behind],
    ] as const) {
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

  private unbindTextures(units: readonly (readonly [number, GLenum])[]): void {
    const gl = this.gl;
    for (const [unit, target] of units) {
      gl.activeTexture(gl.TEXTURE0 + unit);
      gl.bindTexture(target, null);
    }
    gl.activeTexture(gl.TEXTURE0);
  }

  /** Releases programs and resources. */
  dispose(): void {
    this.studio.dispose();
    this.occlusion.dispose();
    this.shadowMap.dispose();
    this.programs.dispose();
  }
}
