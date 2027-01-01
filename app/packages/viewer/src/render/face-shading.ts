// The shaded faces: the key light's shadow, the ambient occlusion, the physically based shading of the faces' looks in
// the lighting the user chose, glass over the image of what lies behind it, layer by layer, and the depth of the caps
// of a section at its plane. The shading is drawn in the variant that has the features of the looks shown (their
// patterns, clear coats, flakes, glass); until that variant is compiled, in the base variant, which draws every look
// without them; until that one and the studio light are ready, in the plain shading.
//
// The rendering decides between the two (see `Rendering`): the faces are drawn in the studio shading (the physically
// based one with the studio light, the shadow and the occlusion) where the rendering is full and that shading is ready,
// else in the plain shading. The basic rendering keeps of the faces what tells about the model (the base colour of their
// looks, the tints of emphasis, the caps of a section, the stripes of faces that lie on each other) and drops what only
// renders it (the studio light and its reflections, the key light and its shadow, the occlusion, the features of the
// looks, glass seen through). The studio shading's programs, the prefiltered light and its targets exist only while
// the rendering is full or a swatch of a look asked for them, and are released when the rendering becomes basic.
import type { Lighting, Rendering } from '../api';
import type { CameraPose, Viewport } from '../camera/camera';
import { cameraBasis } from '../camera/camera';
import type { Bounds } from '../math/bounds';
import { boundsCenter, boundsDiagonal } from '../math/bounds';
import type { Mat4 } from '../math/mat4';
import { rotationBlock } from '../math/mat4';
import { AmbientOcclusion, OCCLUSION_MAX_PIXELS, OCCLUSION_SCENE_SHARE } from './ambient-occlusion';
import type { StudioTextures } from './environment';
import { SPECULAR_LEVELS, StudioLight } from './environment';
import type { Program, ProgramCache, ProgramRequest } from './gl/program';
import { ProgramVariants } from './gl/program';
import { bindTexture, createFramebuffer, createTexture2d, drawFullscreen } from './gl/resources';
import type { OverlapTextures, OverlapUniforms } from './face-overlap';
import { bindOverlap, FaceOverlap, OVERLAP_UNIFORMS, unbindOverlap } from './face-overlap';
import type { SlotStateTexture, TriangleSource } from './gpu-buffers';
import { FloatTableTexture } from './gpu-buffers';
import { exposureFactor, KEY_RADIUS, keyColor, keyDirection, keyLightWorld, shadowProjection } from './lighting';
import type { LookTable } from './looks';
import { LOOK_TEXELS } from './looks';
import { CAP_COLOR, FACE_TINT_GRAZING, FACE_TINT_WEIGHT } from './palette';
import type { SectionPlane } from '../scene/section';
import { sectionDevicePlane } from '../scene/section';
import { ShadowMap } from './shadow-map';
import { FULLSCREEN_VERTEX } from './shaders/common';
import { IMAGE_FRAGMENT } from './shaders/flat';
import {
  DEPTH_SELECT_ALL,
  DEPTH_SELECT_CAPS,
  DEPTH_SELECT_GLASS,
  DEPTH_SELECT_OPAQUE,
  FACE_DEPTH_FRAGMENT,
  FACE_OFFSET_FACTOR,
  FACE_OFFSET_UNITS,
  GLASS_PASS_NEAREST,
  GLASS_PASS_OPAQUE,
  GLASS_PASS_PEELED,
  PLAIN_FRAGMENT,
  SECTION_DEPTH_FRAGMENT,
  SHADOW_MAP_SIZE,
  surfaceFragment,
  SURFACE_VERTEX,
} from './shaders/surface';
import {
  UNIT_BACK_GLASS,
  UNIT_IRRADIANCE,
  UNIT_LOOKS,
  UNIT_NEAR_GLASS,
  UNIT_OCCLUSION,
  UNIT_REFLECTANCE_TABLE,
  UNIT_SCENE,
  UNIT_SHADOW,
  UNIT_SLOT_STATES,
  UNIT_SPECULAR,
  UNIT_THREADS,
  unbindTextures,
} from './texture-units';
import type { ViewBuffers } from './view-buffers';
import type { DrawTarget } from './frame-target';

/**
 * The distance of the eye the shading assumes, in heights of the view's larger side: about that of a normal lens for
 * this framing, so that flat faces catch the gentle gradients of a photograph.
 */
export const EYE_DISTANCE_FACTOR = 2.2;

/**
 * How many layers of glass are peeled behind the nearest glass, each drawn over the image of those behind it: the
 * surfaces of two glass bodies one behind the other besides the nearest one, so that glass behind glass still shows
 * the back faces of both. Glass beyond them is left out, the layers nearest to the nearest glass first.
 */
export const GLASS_LAYERS = 4;

/** The stencil value of the pixels where a cap is the nearest surface, whose depth is moved to the section's plane. */
const CAP_STENCIL = 1;

/** The stencil bits the caps use: all eight of the stencil buffer. */
const CAP_STENCIL_MASK = 0xff;

export type SurfaceUniforms =
  | 'uViewProjection'
  | 'uSlotStates'
  | 'uLooks'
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
  | 'uEnvironment'
  | 'uThreads'
  | 'uModelCenter'
  | 'uModelHalfExtent'
  | 'uGlassPass'
  | 'uScene'
  | 'uNearGlass'
  | 'uBackGlass'
  | 'uDepthRange'
  | 'uViewSize'
  | 'uSection'
  | 'uCapColor'
  | OverlapUniforms;

const SURFACE_UNIFORMS: readonly SurfaceUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uLooks',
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
  'uEnvironment',
  'uThreads',
  'uModelCenter',
  'uModelHalfExtent',
  'uGlassPass',
  'uScene',
  'uNearGlass',
  'uBackGlass',
  'uDepthRange',
  'uViewSize',
  'uSection',
  'uCapColor',
  ...OVERLAP_UNIFORMS,
];

type PlainUniforms =
  | 'uViewProjection'
  | 'uSlotStates'
  | 'uLooks'
  | 'uTint'
  | 'uTintWeight'
  | 'uViewRotation'
  | 'uSection'
  | 'uCapColor'
  | OverlapUniforms;

const PLAIN_UNIFORMS: readonly PlainUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uLooks',
  'uTint',
  'uTintWeight',
  'uViewRotation',
  'uSection',
  'uCapColor',
  ...OVERLAP_UNIFORMS,
];

type FaceDepthUniforms =
  | 'uViewProjection'
  | 'uSlotStates'
  | 'uLooks'
  | 'uSection'
  | 'uNearGlass'
  | 'uSelect'
  | 'uGlassShown'
  | 'uBehindNearGlass';

/** The camera of a frame as the shading of the faces needs it. */
export interface ShadingView {
  readonly pose: CameraPose;
  /** The view's size in CSS pixels. */
  readonly viewport: Viewport;
  /** The drawing buffer's size in device pixels. */
  readonly width: number;
  readonly height: number;
  /** The depth reach, see `depthReach`. */
  readonly reach: number;
  readonly view: Mat4;
  readonly viewProjection: Mat4;
  /** The section the faces are cut by (see `sectionPlane`), `NO_SECTION` for none. */
  readonly section: SectionPlane;
  /** Where the frame is drawn, and how the image drawn so far is read back. */
  readonly target: DrawTarget;
  /** The tints of emphasized faces (see `ViewColors.faceTint`), packed for a `vec3` array uniform. */
  readonly tints: Float32Array<ArrayBuffer>;
}

/**
 * What the shading of faces reads of their buffers: the triangles (corner records, see `expandFaceCorners`), the slot
 * states and the thread table. Faces of a view and meshes of a cage's surface (see `TrianglePool`) are such buffers.
 */
export interface FaceBuffers {
  readonly faces: TriangleSource;
  readonly states: SlotStateTexture;
  readonly threads: FloatTableTexture;
}

/** The faces the shading draws as a whole: their buffers and the number of bodies they belong to. */
export type ShadedFaces = FaceBuffers & Pick<ViewBuffers, 'faceBodies'>;

/** The key light's shadow as the surface shader reads it. */
export interface ShadowInput {
  readonly texture: WebGLTexture;
  readonly matrix: Mat4;
  /** The world size of one texel of the map. */
  readonly texel: number;
}

/** Whether a variant key has transmission, so that its glass is drawn in passes of its own. */
export function transmits(key: string): boolean {
  return key.split(',').includes('transmission');
}

/**
 * The depth-only draws of faces (see `FACE_DEPTH_FRAGMENT`): of the glass, of the opaque faces, of the caps, on the
 * invariant vertices of the shading, so that their depths are those the shading meets.
 */
export class FaceDepth {
  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly request: ProgramRequest<FaceDepthUniforms>,
  ) {}

  /** Whether the program is linked. */
  get ready(): boolean {
    return this.request.program !== null;
  }

  /**
   * Draws the depth of the faces `select` names (a `DEPTH_SELECT_…`) into the bound framebuffer, without colour, of
   * those behind the nearest glass only if `behindNearGlass`. `nearGlass` is the depth of the nearest glass of the
   * frame, by which the glass is told from the opaque faces and the caps; with none every face counts as opaque (and it
   * must be none while that depth is the target). Nothing while the program is being compiled.
   *
   * # Preconditions
   * The depth test and the polygon offset are set as the depths are to be compared; with `behindNearGlass`,
   * `nearGlass` is given.
   *
   * # Cost
   * One draw of the faces.
   */
  draw(
    view: ShadingView,
    buffers: FaceBuffers,
    looks: WebGLTexture,
    select: number,
    nearGlass: WebGLTexture | null,
    behindNearGlass: boolean,
  ): void {
    const p = this.request.program;
    if (p === null) {
      return;
    }
    const gl = this.gl;
    const u = p.uniforms;
    gl.useProgram(p.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, view.viewProjection);
    gl.uniform4fv(u.uSection, view.section);
    gl.uniform1i(u.uSelect, select);
    gl.uniform1i(u.uGlassShown, nearGlass === null ? 0 : 1);
    gl.uniform1i(u.uBehindNearGlass, behindNearGlass ? 1 : 0);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_LOOKS, gl.TEXTURE_2D, looks);
    gl.uniform1i(u.uLooks, UNIT_LOOKS);
    gl.activeTexture(gl.TEXTURE0 + UNIT_NEAR_GLASS);
    gl.bindTexture(gl.TEXTURE_2D, nearGlass);
    gl.activeTexture(gl.TEXTURE0);
    gl.uniform1i(u.uNearGlass, UNIT_NEAR_GLASS);
    gl.colorMask(false, false, false, false);
    buffers.faces.draw(gl.TRIANGLES);
    gl.colorMask(true, true, true, true);
    unbindTextures(gl, [
      [UNIT_LOOKS, gl.TEXTURE_2D],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }
}

/** A depth texture of a pass of glass and the framebuffer that draws into it. */
interface DepthTarget {
  readonly texture: WebGLTexture;
  readonly framebuffer: WebGLFramebuffer;
}

/** A depth texture of `width` × `height` and a framebuffer with it alone. */
function depthTarget(gl: WebGL2RenderingContext, width: number, height: number): DepthTarget {
  const texture = createTexture2d(gl, width, height, gl.DEPTH_COMPONENT24, gl.NEAREST);
  return { texture, framebuffer: createFramebuffer(gl, null, texture) };
}

/**
 * A target of a peeled layer of glass: the image of the layer over everything behind it (RGB, with mip levels, which a
 * rough glass reads blurred) and the depth of the layer.
 */
interface LayerTarget {
  readonly image: WebGLTexture;
  readonly depth: WebGLTexture;
  readonly framebuffer: WebGLFramebuffer;
}

/**
 * The targets of the passes of glass at one size: the depths of the nearest glass, of the opaque faces and of the
 * nearest surface behind the nearest glass; two targets of peeled layers, drawn into in turn, each layer reading the
 * other. Invariant: all are of the size given.
 */
class GlassTargets {
  readonly near: DepthTarget;
  readonly opaque: DepthTarget;
  readonly behindNear: DepthTarget;
  readonly layers: readonly [LayerTarget, LayerTarget];

  constructor(
    private readonly gl: WebGL2RenderingContext,
    readonly width: number,
    readonly height: number,
  ) {
    this.near = depthTarget(gl, width, height);
    this.opaque = depthTarget(gl, width, height);
    this.behindNear = depthTarget(gl, width, height);
    const levels = Math.floor(Math.log2(Math.max(width, height))) + 1;
    const image = (): WebGLTexture => {
      const texture = gl.createTexture();
      gl.bindTexture(gl.TEXTURE_2D, texture);
      // RGB: the glass needs no alpha of the image behind it, and a copy may only drop components, never add them.
      gl.texStorage2D(gl.TEXTURE_2D, levels, gl.RGB8, width, height);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
      gl.bindTexture(gl.TEXTURE_2D, null);
      return texture;
    };
    const layer = (): LayerTarget => {
      const color = image();
      const depth = createTexture2d(gl, width, height, gl.DEPTH_COMPONENT24, gl.NEAREST);
      return { image: color, depth, framebuffer: createFramebuffer(gl, color, depth) };
    };
    this.layers = [layer(), layer()];
  }

  dispose(): void {
    const gl = this.gl;
    for (const target of [this.near, this.opaque, this.behindNear]) {
      gl.deleteTexture(target.texture);
      gl.deleteFramebuffer(target.framebuffer);
    }
    for (const layer of this.layers) {
      gl.deleteTexture(layer.image);
      gl.deleteTexture(layer.depth);
      gl.deleteFramebuffer(layer.framebuffer);
    }
  }
}

/**
 * Glass over an opaque image, layer by layer from the back (depth peeling): the depths of the nearest glass, of the
 * opaque faces and of the nearest surface behind the nearest glass are drawn first ([`GlassPass.prepare`]); after the
 * opaque faces, [`GlassPass.draw`] peels up to [`GLASS_LAYERS`] layers of glass behind the nearest one, the farthest
 * first, each shaded over the image of everything behind it (refracted, and absorbed along the path to the layer
 * behind), and shades the nearest glass over the result. The back faces of glass bodies and the glass and opaque faces
 * behind them show through, also glass behind glass. Glass writes no depth into the frame, so that the edges behind it
 * stay visible. Invariant: the targets are those of the size prepared last.
 */
export class GlassPass {
  private targets: GlassTargets | null = null;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly depth: FaceDepth,
    private readonly image: ProgramRequest<'uImage' | 'uViewport'>,
  ) {}

  /** Whether the programs of the pass are linked, so that [`GlassPass.prepare`] draws. */
  get ready(): boolean {
    return this.depth.ready && this.image.program !== null;
  }

  /**
   * Draws the depths the glass needs and returns that of the nearest glass, which the opaque pass reads to tell the
   * caps of glass; none while a program is being compiled, and then no glass is drawn in this frame. Leaves
   * `framebuffer` bound, the depth test at LEQUAL, with the depth of the nearest glass bound to its unit.
   *
   * # Preconditions
   * The polygon offset is off: the depths of glass are compared with each other, all drawn without it.
   *
   * # Cost
   * Three depth-only draws of the faces.
   */
  prepare(
    view: ShadingView,
    buffers: FaceBuffers,
    looks: WebGLTexture,
    framebuffer: WebGLFramebuffer | null,
  ): WebGLTexture | null {
    if (!this.ready) {
      return null;
    }
    const gl = this.gl;
    if (this.targets?.width !== view.width || this.targets.height !== view.height) {
      this.targets?.dispose();
      this.targets = new GlassTargets(gl, view.width, view.height);
    }
    const t = this.targets;
    gl.depthMask(true);
    gl.depthFunc(gl.LESS);
    const pass = (target: DepthTarget, select: number, near: WebGLTexture | null, behindNear: boolean): void => {
      gl.bindFramebuffer(gl.FRAMEBUFFER, target.framebuffer);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      this.depth.draw(view, buffers, looks, select, near, behindNear);
    };
    pass(t.near, DEPTH_SELECT_GLASS, null, false);
    pass(t.opaque, DEPTH_SELECT_OPAQUE, t.near.texture, false);
    pass(t.behindNear, DEPTH_SELECT_ALL, t.near.texture, true);
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    gl.depthFunc(gl.LEQUAL);
    bindTexture(gl, UNIT_NEAR_GLASS, gl.TEXTURE_2D, t.near.texture);
    return t.near.texture;
  }

  /**
   * Draws the glass of `buffers` into the view's target with the variant `s` (its uniforms set as for the opaque
   * faces): over `backdrop` laid over the view if given, else over a copy of the image drawn so far into the target
   * (see `DrawTarget.bindForReading`). Reads the image behind blurred from its mip levels if `rough`. Leaves the
   * target's framebuffer bound and `s` in use, set for its opaque pass.
   *
   * # Preconditions
   * [`GlassPass.prepare`] returned the depth of the nearest glass for this view and these faces; the target's
   * framebuffer is bound with the viewport at the view's size; the polygon offset is off.
   *
   * # Cost
   * Per peeled layer one copy of the image and one draw of the faces; one more draw for the nearest glass; without
   * `backdrop` a copy of the image, with it a fullscreen pass; with `rough`, the mip levels of the image per layer.
   */
  draw(
    view: ShadingView,
    buffers: FaceBuffers,
    s: Program<SurfaceUniforms>,
    backdrop: WebGLTexture | null,
    rough: boolean,
  ): void {
    const t = this.targets;
    const image = this.image.program;
    if (t === null || image === null) {
      return;
    }
    const gl = this.gl;
    const { width, height } = view;
    // The image behind every glass: what the frame drew so far, or the backdrop.
    let [current, next] = t.layers;
    if (backdrop === null) {
      view.target.bindForReading();
      bindTexture(gl, UNIT_SCENE, gl.TEXTURE_2D, current.image);
      gl.copyTexSubImage2D(gl.TEXTURE_2D, 0, 0, 0, 0, 0, width, height);
    } else {
      gl.bindFramebuffer(gl.FRAMEBUFFER, current.framebuffer);
      gl.disable(gl.DEPTH_TEST);
      gl.useProgram(image.handle);
      bindTexture(gl, UNIT_SCENE, gl.TEXTURE_2D, backdrop);
      gl.uniform1i(image.uniforms.uImage, UNIT_SCENE);
      gl.uniform2f(image.uniforms.uViewport, width, height);
      drawFullscreen(gl);
      gl.enable(gl.DEPTH_TEST);
    }
    gl.useProgram(s.handle);
    gl.uniform1i(s.uniforms.uGlassPass, GLASS_PASS_PEELED);
    // The first layer lies in front of the opaque faces, every other one in front of the layer drawn before.
    let behind = t.opaque.texture;
    gl.depthMask(true);
    for (let layer = 0; layer < GLASS_LAYERS; layer++) {
      this.readImage(current.image, rough);
      // Where this layer has no glass, the image stays as it was.
      gl.bindFramebuffer(gl.READ_FRAMEBUFFER, current.framebuffer);
      gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, next.framebuffer);
      gl.blitFramebuffer(0, 0, width, height, 0, 0, width, height, gl.COLOR_BUFFER_BIT, gl.NEAREST);
      gl.bindFramebuffer(gl.FRAMEBUFFER, next.framebuffer);
      // The farthest glass in front of the layer behind: the greatest depth wins.
      gl.clearDepth(0);
      gl.clear(gl.DEPTH_BUFFER_BIT);
      gl.clearDepth(1);
      gl.depthFunc(gl.GREATER);
      bindTexture(gl, UNIT_BACK_GLASS, gl.TEXTURE_2D, behind);
      buffers.faces.draw(gl.TRIANGLES);
      behind = next.depth;
      [current, next] = [next, current];
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, view.target.framebuffer);
    gl.depthFunc(gl.LEQUAL);
    this.readImage(current.image, rough);
    bindTexture(gl, UNIT_BACK_GLASS, gl.TEXTURE_2D, t.behindNear.texture);
    gl.uniform1i(s.uniforms.uGlassPass, GLASS_PASS_NEAREST);
    gl.depthMask(false);
    buffers.faces.draw(gl.TRIANGLES);
    gl.depthMask(true);
    gl.uniform1i(s.uniforms.uGlassPass, GLASS_PASS_OPAQUE);
    unbindTextures(gl, [
      [UNIT_BACK_GLASS, gl.TEXTURE_2D],
      [UNIT_SCENE, gl.TEXTURE_2D],
    ]);
  }

  /** Binds an image behind glass for the shading to read, its mip levels made if a rough glass reads them. */
  private readImage(texture: WebGLTexture, rough: boolean): void {
    const gl = this.gl;
    bindTexture(gl, UNIT_SCENE, gl.TEXTURE_2D, texture);
    if (rough) {
      gl.generateMipmap(gl.TEXTURE_2D);
    }
  }

  /** Releases the targets; the programs are released with the cache. */
  dispose(): void {
    this.targets?.dispose();
    this.targets = null;
  }
}

/**
 * The physically based shading of the faces in the studio light: the variants of its program, the studio light, the key
 * light's shadow map and the ambient occlusion. Invariant: its programs are requested from the cache it was created
 * with, and released by [`StudioShading.dispose`] with its textures and targets.
 */
class StudioShading {
  readonly studio: StudioLight;
  readonly shadowMap: ShadowMap;
  readonly occlusion: AmbientOcclusion;
  readonly surfaces: ProgramVariants<SurfaceUniforms>;

  /** Requests the base variant of the shading, the programs of the studio light, the shadow and the occlusion. */
  constructor(gl: WebGL2RenderingContext, programs: ProgramCache) {
    this.surfaces = new ProgramVariants(programs, (key) => ({
      vertex: SURFACE_VERTEX,
      fragment: surfaceFragment(key),
      uniforms: SURFACE_UNIFORMS,
    }));
    this.surfaces.variant('');
    this.studio = new StudioLight(gl, programs);
    this.shadowMap = new ShadowMap(gl, programs);
    this.occlusion = new AmbientOcclusion(gl, programs);
  }

  /**
   * The shading for looks with the features of `key`: that variant, else the base one while it is being compiled; none
   * while that one is being compiled too.
   */
  surfaceFor(key: string): { readonly program: Program<SurfaceUniforms>; readonly key: string } | null {
    const variant = this.surfaces.variant(key);
    if (variant !== null) {
      return { program: variant, key };
    }
    const base = this.surfaces.variant('');
    return base === null ? null : { program: base, key: '' };
  }

  /** Releases the programs, the prefiltered light, the shadow map and the targets of the occlusion. */
  dispose(): void {
    this.surfaces.dispose();
    this.studio.dispose();
    this.shadowMap.dispose();
    this.occlusion.dispose();
  }
}

/**
 * The shading of the faces: the plain shading, the studio shading while the rendering is full (see the module comment),
 * the look table, the passes of glass, of the depth of caps and of the faces that lie on each other. Invariant: the
 * look table on the GPU is that of the table last given to [`FaceShading.setLooks`]; the studio shading exists while
 * the rendering is full, and under the basic one only once a swatch asked for it.
 */
export class FaceShading {
  private studioShading: StudioShading | null = null;
  private readonly plain: ProgramRequest<PlainUniforms>;
  private readonly depth: FaceDepth;
  private readonly image: ProgramRequest<'uImage' | 'uViewport'>;
  private readonly sectionDepth: ProgramRequest<'uPlane' | 'uViewport'>;
  private readonly glass: GlassPass;
  private readonly overlap: FaceOverlap;
  private readonly lookTexture: FloatTableTexture;
  private table: LookTable | null = null;
  private readonly tintWeights = new Float32Array(FACE_TINT_WEIGHT);

  /**
   * Requests the programs: the plain shading first, then, for the full rendering, those of the studio shading (its
   * base variant first).
   */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly programs: ProgramCache,
    private rendering: Rendering,
  ) {
    this.plain = programs.request({ vertex: SURFACE_VERTEX, fragment: PLAIN_FRAGMENT, uniforms: PLAIN_UNIFORMS });
    if (rendering === 'full') {
      this.studioShading = new StudioShading(gl, programs);
    }
    this.depth = new FaceDepth(
      gl,
      programs.request({
        vertex: SURFACE_VERTEX,
        fragment: FACE_DEPTH_FRAGMENT,
        uniforms: [
          'uViewProjection',
          'uSlotStates',
          'uLooks',
          'uSection',
          'uNearGlass',
          'uSelect',
          'uGlassShown',
          'uBehindNearGlass',
        ],
      }),
    );
    this.image = programs.request({
      vertex: FULLSCREEN_VERTEX,
      fragment: IMAGE_FRAGMENT,
      uniforms: ['uImage', 'uViewport'],
    });
    this.sectionDepth = programs.request({
      vertex: FULLSCREEN_VERTEX,
      fragment: SECTION_DEPTH_FRAGMENT,
      uniforms: ['uPlane', 'uViewport'],
    });
    this.glass = new GlassPass(gl, this.depth, this.image);
    this.overlap = new FaceOverlap(gl, programs);
    this.lookTexture = new FloatTableTexture(gl, LOOK_TEXELS);
  }

  /**
   * Shades the faces as `rendering` says from the next draw on. Under the full rendering the studio shading is
   * requested (if it is not there yet); under the basic one it is released with the targets of the glass.
   *
   * # Cost
   * Changing to full requests the programs of the studio shading, whose compiling and prefiltering the frames that
   * follow wait for, drawing the faces plain meanwhile.
   */
  setRendering(rendering: Rendering): void {
    this.rendering = rendering;
    switch (rendering) {
      case 'full':
        this.studio();
        break;
      case 'basic':
        this.studioShading?.dispose();
        this.studioShading = null;
        this.glass.dispose();
        break;
    }
  }

  /** The studio shading, requested now if it is not there. */
  private studio(): StudioShading {
    this.studioShading ??= new StudioShading(this.gl, this.programs);
    return this.studioShading;
  }

  /** A pass of glass of its own, e.g. for offscreen images, sharing the programs of the depths and of the backdrop. */
  glassPass(): GlassPass {
    return new GlassPass(this.gl, this.depth, this.image);
  }

  /**
   * The prefiltered studio light, prefiltered now if its programs were linked since; none until then. Requests the
   * studio shading if it is not there, whatever the rendering: e.g. for the swatches of looks.
   */
  studioTextures(): StudioTextures | null {
    return this.studio().studio.textures();
  }

  /**
   * The variant of the physically based shading for looks with the features of `key`, requested now if it was not (with
   * the studio shading, whatever the rendering); none while it is being compiled.
   */
  exactSurface(key: string): Program<SurfaceUniforms> | null {
    return this.studio().surfaces.variant(key);
  }

  /**
   * The look table the slot states of the faces refer to; uploaded when it is another than before.
   *
   * # Cost
   * One upload of a record per look when the table changed (e.g. a previewed roughness); nothing is compiled, as the
   * variant is chosen by the features of the table, which a continuous setting does not change.
   */
  setLooks(table: LookTable): void {
    if (table !== this.table) {
      this.lookTexture.upload(table.data, table.count);
      this.table = table;
    }
  }

  /** The look table last given to [`FaceShading.setLooks`], for a pass that reads the colours of the looks. */
  get looks(): WebGLTexture {
    return this.lookTexture.texture;
  }

  /**
   * Finds the faces of `buffers` that lie on each other as `view` sees them, every face counted as opaque, for a pass
   * that shades them by `FACE_OVERLAP` without telling glass (an analysis); see [`FaceOverlap.prepare`]. Leaves the
   * framebuffer of the view's target bound.
   *
   * # Preconditions
   * As for [`FaceOverlap.prepare`].
   *
   * # Cost
   * For faces of two or more bodies, two draws of the faces without shading.
   */
  findOverlap(view: ShadingView, buffers: ShadedFaces): OverlapTextures | null {
    return this.overlap.prepare(
      view,
      buffers,
      buffers.faceBodies,
      this.lookTexture.texture,
      null,
      view.target.framebuffer,
    );
  }

  /**
   * Draws the faces of `buffers`: in the studio shading where the rendering is full and that shading is ready (its
   * base variant linked and the studio light prefiltered), else in the plain shading (see the module comment). The
   * studio shading draws in `lighting` the shadow (if on), the occlusion (if on), the opaque faces and the glass (see
   * [`GlassPass`]); both show the faces of different bodies that lie on each other in stripes of both (see
   * [`FaceOverlap`]). Leaves the framebuffer of the view's target bound with the viewport at the view's size, the depth test on
   * (LEQUAL), blending off. Returns the depth of the nearest glass, by which the caps and a restored depth of the faces
   * tell the glass from the opaque faces (see [`FaceShading.capSection`]); none if no glass was drawn.
   *
   * # Preconditions
   * A look table was given ([`FaceShading.setLooks`]) that holds every row the slot states of the faces refer to.
   *
   * # Cost
   * Plain: one draw of the faces. Studio: three draws of the faces (shadow, occlusion, shading), a few fullscreen
   * passes; with glass three depth-only draws of the faces, a copy of the image and [`GLASS_LAYERS`] + 1 draws of the
   * faces with as many copies of the image. For faces of two or more bodies two more draws without shading in both.
   */
  draw(view: ShadingView, buffers: ShadedFaces, faceBounds: Bounds, lighting: Lighting): WebGLTexture | null {
    const table = this.table;
    // Before the passes below: prefiltering the studio light leaves its own framebuffer, viewport and depth test; the
    // view's are set again for every pass that follows.
    const studio = this.rendering === 'full' ? this.studio() : null;
    const textures = studio?.studio.textures() ?? null;
    const gl = this.gl;
    gl.bindFramebuffer(gl.FRAMEBUFFER, view.target.framebuffer);
    gl.viewport(0, 0, view.width, view.height);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    const surface = textures === null || table === null ? null : (studio?.surfaceFor(table.features) ?? null);
    if (studio === null || textures === null || table === null || surface === null) {
      this.drawPlain(view, buffers);
      return null;
    }
    const drawFaces = (): void => {
      buffers.faces.draw(gl.TRIANGLES);
    };
    // The shadow and the occlusion set the viewport and the depth test for the faces.
    const basis = cameraBasis(view.pose);
    const shadow = shadowProjection(keyLightWorld(basis, keyDirection(lighting)), faceBounds, SHADOW_MAP_SIZE);
    studio.shadowMap.render(
      shadow.viewProjection,
      view.target.framebuffer,
      view.width,
      view.height,
      view.section,
      lighting.shadows,
      drawFaces,
    );
    const halfHeight = view.pose.height / 2;
    const halfWidth = halfHeight * (view.viewport.width / view.viewport.height);
    const devicePixel = view.pose.height / view.height;
    const occlusion = studio.occlusion.render(
      {
        framebuffer: view.target.framebuffer,
        width: view.width,
        height: view.height,
        view: view.view,
        viewProjection: view.viewProjection,
        halfWidth,
        halfHeight,
        reach: view.reach,
        radius: Math.min(boundsDiagonal(faceBounds) * OCCLUSION_SCENE_SHARE, devicePixel * OCCLUSION_MAX_PIXELS),
        section: view.section,
      },
      lighting.ambientOcclusion,
      drawFaces,
    );
    const s = surface.program;
    const nearGlass =
      table.transmissive && transmits(surface.key)
        ? this.glass.prepare(view, buffers, this.lookTexture.texture, view.target.framebuffer)
        : null;
    const overlap = this.overlap.prepare(
      view,
      buffers,
      buffers.faceBodies,
      this.lookTexture.texture,
      nearGlass,
      view.target.framebuffer,
    );
    const shadowInput = { texture: studio.shadowMap.texture, matrix: shadow.textureMatrix, texel: shadow.texel };
    const looks = this.lookTexture.texture;
    this.bindSurface(s, view, buffers, faceBounds, textures, shadowInput, occlusion, looks, lighting, overlap);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    drawFaces();
    gl.disable(gl.POLYGON_OFFSET_FILL);
    if (nearGlass !== null) {
      this.glass.draw(view, buffers, s, null, table.roughGlass);
    }
    this.unbindSurface();
    return nearGlass;
  }

  /**
   * Moves the depth of the caps of the section to its plane, after the faces were drawn (shaded or in an analysis): the
   * caps are drawn on the back faces seen through the cut, at their depth, and would let the edges and faces behind
   * the plane show through them; at the plane they hide them as the material does. The edges on the cut contour lie in
   * the plane and stay in front, as lines are pulled towards the viewer. The caps are found as the pixels where a back
   * face of a solid (not of glass, told by `nearGlass`, see `GLASS_SELECTION`) is the nearest surface, marked in the
   * stencil. Nothing without a section, for a plane seen edge on, or while a program is being compiled.
   *
   * # Preconditions
   * The faces of `buffers` were drawn into the bound framebuffer, which has a stencil buffer, in this frame, with the
   * polygon offset of the faces; `nearGlass` is what [`FaceShading.draw`] returned for them (none in an analysis).
   *
   * # Cost
   * With a section, one depth-only draw of the faces and a fullscreen pass over the caps.
   */
  capSection(view: ShadingView, buffers: FaceBuffers, nearGlass: WebGLTexture | null): void {
    const plane = sectionDevicePlane(view.section, view.viewProjection);
    const p = this.sectionDepth.program;
    if (plane === null || p === null || !this.depth.ready) {
      return;
    }
    const gl = this.gl;
    gl.enable(gl.STENCIL_TEST);
    gl.stencilMask(CAP_STENCIL_MASK);
    gl.clearStencil(0);
    gl.clear(gl.STENCIL_BUFFER_BIT);
    gl.stencilFunc(gl.ALWAYS, CAP_STENCIL, CAP_STENCIL_MASK);
    gl.stencilOp(gl.KEEP, gl.KEEP, gl.REPLACE);
    // The caps where they are the nearest surface: at the depth they were drawn at.
    gl.depthFunc(gl.EQUAL);
    gl.depthMask(false);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    this.depth.draw(view, buffers, this.lookTexture.texture, DEPTH_SELECT_CAPS, nearGlass, false);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    // Their depth moved forward to the plane, which lies in front of the back faces seen through the cut.
    gl.stencilFunc(gl.EQUAL, CAP_STENCIL, CAP_STENCIL_MASK);
    gl.stencilOp(gl.KEEP, gl.KEEP, gl.KEEP);
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(true);
    gl.colorMask(false, false, false, false);
    gl.useProgram(p.handle);
    gl.uniform4f(p.uniforms.uPlane, ...plane);
    gl.uniform2f(p.uniforms.uViewport, view.width, view.height);
    drawFullscreen(gl);
    gl.colorMask(true, true, true, true);
    gl.disable(gl.STENCIL_TEST);
  }

  /**
   * Writes the depth of the faces as the shading left it (the opaque faces and the caps, at the plane of the section;
   * glass writes none) into the bound framebuffer, e.g. after the ghost cleared it. Where faces of two bodies lie on
   * each other, it is the depth of the nearer one, which differs from that of the one shown by less than the two
   * count as apart. Nothing while the program is being compiled.
   *
   * # Preconditions
   * The depth test is on with LEQUAL and depth writes on; `nearGlass` is what [`FaceShading.draw`] returned for these
   * faces in this frame (none in an analysis).
   *
   * # Cost
   * One depth-only draw of the faces, with a section one more and a fullscreen pass.
   */
  restoreDepth(view: ShadingView, buffers: FaceBuffers, nearGlass: WebGLTexture | null): void {
    const gl = this.gl;
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    this.depth.draw(view, buffers, this.lookTexture.texture, DEPTH_SELECT_OPAQUE, nearGlass, false);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    this.capSection(view, buffers, nearGlass);
  }

  /**
   * Sets the uniforms and binds the textures of the physically based shading for the faces of `buffers` in `lighting`,
   * the opaque pass of glass, their looks in the look table `looks`; with `overlap` (see [`FaceOverlap.prepare`]) the
   * faces that lie on each other are shown in stripes. Also used for the swatches of looks, with their own shadow,
   * occlusion, look table and lighting, and no overlap.
   */
  bindSurface(
    s: Program<SurfaceUniforms>,
    view: ShadingView,
    buffers: FaceBuffers,
    faceBounds: Bounds,
    studio: StudioTextures,
    shadow: ShadowInput,
    occlusion: WebGLTexture,
    looks: WebGLTexture,
    lighting: Lighting,
    overlap: OverlapTextures | null,
  ): void {
    const gl = this.gl;
    const u = s.uniforms;
    const halfHeight = view.pose.height / 2;
    const halfWidth = halfHeight * (view.viewport.width / view.viewport.height);
    const center = boundsCenter(faceBounds);
    gl.useProgram(s.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, view.viewProjection);
    gl.uniformMatrix4fv(u.uView, false, view.view);
    gl.uniformMatrix3fv(u.uViewRotation, false, rotationBlock(view.view));
    gl.uniform1f(u.uEyeDistance, EYE_DISTANCE_FACTOR * Math.max(view.pose.height, halfWidth * 2));
    gl.uniform3fv(u.uTint, view.tints);
    gl.uniform1fv(u.uTintWeight, this.tintWeights);
    gl.uniform1f(u.uTintGrazing, FACE_TINT_GRAZING);
    gl.uniform1f(u.uSpecularLevels, SPECULAR_LEVELS - 1);
    gl.uniformMatrix4fv(u.uShadowMatrix, false, shadow.matrix);
    gl.uniform1f(u.uShadowTexel, shadow.texel);
    gl.uniform2f(u.uViewport, view.width, view.height);
    gl.uniform3fv(u.uKeyDirection, keyDirection(lighting));
    gl.uniform3fv(u.uKeyColor, keyColor(lighting));
    gl.uniform1f(u.uKeyRadius, KEY_RADIUS);
    gl.uniform1f(u.uExposure, exposureFactor(lighting));
    gl.uniform1f(u.uEnvironment, lighting.environment);
    gl.uniform3fv(u.uModelCenter, center);
    gl.uniform3f(
      u.uModelHalfExtent,
      (faceBounds.max[0] - faceBounds.min[0]) / 2,
      (faceBounds.max[1] - faceBounds.min[1]) / 2,
      (faceBounds.max[2] - faceBounds.min[2]) / 2,
    );
    // Depth in the window runs over twice the reach (see `depthReach`).
    gl.uniform1f(u.uDepthRange, 2 * view.reach);
    gl.uniform2f(u.uViewSize, 2 * halfWidth, view.pose.height);
    gl.uniform1i(u.uGlassPass, GLASS_PASS_OPAQUE);
    gl.uniform4fv(u.uSection, view.section);
    gl.uniform3fv(u.uCapColor, CAP_COLOR);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_LOOKS, gl.TEXTURE_2D, looks);
    gl.uniform1i(u.uLooks, UNIT_LOOKS);
    bindTexture(gl, UNIT_SPECULAR, gl.TEXTURE_CUBE_MAP, studio.specular);
    gl.uniform1i(u.uSpecular, UNIT_SPECULAR);
    bindTexture(gl, UNIT_IRRADIANCE, gl.TEXTURE_CUBE_MAP, studio.irradiance);
    gl.uniform1i(u.uIrradiance, UNIT_IRRADIANCE);
    bindTexture(gl, UNIT_REFLECTANCE_TABLE, gl.TEXTURE_2D, studio.reflectanceTable);
    gl.uniform1i(u.uReflectanceTable, UNIT_REFLECTANCE_TABLE);
    bindTexture(gl, UNIT_SHADOW, gl.TEXTURE_2D, shadow.texture);
    gl.uniform1i(u.uShadow, UNIT_SHADOW);
    bindTexture(gl, UNIT_OCCLUSION, gl.TEXTURE_2D, occlusion);
    gl.uniform1i(u.uOcclusion, UNIT_OCCLUSION);
    bindTexture(gl, UNIT_THREADS, gl.TEXTURE_2D, buffers.threads.texture);
    gl.uniform1i(u.uThreads, UNIT_THREADS);
    gl.uniform1i(u.uScene, UNIT_SCENE);
    gl.uniform1i(u.uNearGlass, UNIT_NEAR_GLASS);
    gl.uniform1i(u.uBackGlass, UNIT_BACK_GLASS);
    bindOverlap(gl, u, view, overlap);
  }

  /** Unbinds the textures [`FaceShading.bindSurface`] bound, and the depth of the nearest glass. */
  unbindSurface(): void {
    const gl = this.gl;
    unbindOverlap(gl);
    unbindTextures(gl, [
      [UNIT_NEAR_GLASS, gl.TEXTURE_2D],
      [UNIT_THREADS, gl.TEXTURE_2D],
      [UNIT_OCCLUSION, gl.TEXTURE_2D],
      [UNIT_SHADOW, gl.TEXTURE_2D],
      [UNIT_REFLECTANCE_TABLE, gl.TEXTURE_2D],
      [UNIT_IRRADIANCE, gl.TEXTURE_CUBE_MAP],
      [UNIT_SPECULAR, gl.TEXTURE_CUBE_MAP],
      [UNIT_LOOKS, gl.TEXTURE_2D],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }

  /**
   * The faces in the plain shading, those of different bodies that lie on each other in stripes of both; nothing while
   * the plain shading is being compiled.
   *
   * # Cost
   * One draw of the faces; for faces of two or more bodies two more draws without shading (see [`FaceOverlap`]).
   */
  private drawPlain(view: ShadingView, buffers: ShadedFaces): void {
    const p = this.plain.program;
    if (p === null) {
      return;
    }
    const gl = this.gl;
    const overlap = this.overlap.prepare(
      view,
      buffers,
      buffers.faceBodies,
      this.lookTexture.texture,
      null,
      view.target.framebuffer,
    );
    const u = p.uniforms;
    gl.useProgram(p.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, view.viewProjection);
    gl.uniformMatrix3fv(u.uViewRotation, false, rotationBlock(view.view));
    gl.uniform3fv(u.uTint, view.tints);
    gl.uniform1fv(u.uTintWeight, this.tintWeights);
    gl.uniform4fv(u.uSection, view.section);
    gl.uniform3fv(u.uCapColor, CAP_COLOR);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_LOOKS, gl.TEXTURE_2D, this.lookTexture.texture);
    gl.uniform1i(u.uLooks, UNIT_LOOKS);
    bindOverlap(gl, u, view, overlap);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    buffers.faces.draw(gl.TRIANGLES);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    unbindOverlap(gl);
    unbindTextures(gl, [
      [UNIT_LOOKS, gl.TEXTURE_2D],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }

  /** Releases the textures and targets; the programs are released with the cache. */
  dispose(): void {
    this.studioShading?.dispose();
    this.studioShading = null;
    this.lookTexture.dispose();
    this.glass.dispose();
    this.overlap.dispose();
  }
}
