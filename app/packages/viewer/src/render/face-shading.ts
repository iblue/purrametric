// The shaded faces: the key light's shadow, the ambient occlusion, the physically based shading of the faces' looks and
// glass over the image of the opaque faces. The shading is drawn in the variant that has the features of the looks
// shown (their patterns, clear coats, flakes, glass); until that variant is compiled, in the base variant, which draws
// every look without them; until that one and the studio light are ready, in the plain shading.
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
import { bindTexture, createFramebuffer, createTexture2d } from './gl/resources';
import { FloatTableTexture } from './gpu-buffers';
import { EXPOSURE, KEY_COLOR, KEY_DIRECTION, KEY_RADIUS, keyLightWorld, shadowProjection } from './lighting';
import type { LookTable } from './looks';
import { LOOK_TEXELS } from './looks';
import { CAP_COLOR, FACE_TINT, FACE_TINT_GRAZING, FACE_TINT_WEIGHT } from './palette';
import type { SectionPlane } from '../scene/section';
import { ShadowMap } from './shadow-map';
import {
  GLASS_DEPTH_FRAGMENT,
  PLAIN_FRAGMENT,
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

/**
 * The distance of the eye the shading assumes, in heights of the view's larger side: about that of a normal lens for
 * this framing, so that flat faces catch the gentle gradients of a photograph.
 */
export const EYE_DISTANCE_FACTOR = 2.2;

/**
 * The polygon offset of the shaded faces (slope factor, constant units): pushed back a little, so that their edges and
 * the regions on them win the depth test.
 */
export const FACE_OFFSET_FACTOR = 1;
export const FACE_OFFSET_UNITS = 1;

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
  | 'uCapColor';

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
];

type PlainUniforms =
  'uViewProjection' | 'uSlotStates' | 'uLooks' | 'uTint' | 'uTintWeight' | 'uViewRotation' | 'uSection' | 'uCapColor';

const PLAIN_UNIFORMS: readonly PlainUniforms[] = [
  'uViewProjection',
  'uSlotStates',
  'uLooks',
  'uTint',
  'uTintWeight',
  'uViewRotation',
  'uSection',
  'uCapColor',
];

type GlassDepthUniforms = 'uViewProjection' | 'uSlotStates' | 'uLooks' | 'uSection';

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
}

/** What the shading of faces reads of their buffers: the corner records, the slot states and the thread table. */
export type FaceBuffers = Pick<ViewBuffers, 'faces' | 'states' | 'threads'>;

/** The key light's shadow as the surface shader reads it. */
export interface ShadowInput {
  readonly texture: WebGLTexture;
  readonly matrix: Mat4;
  /** The world size of one texel of the map. */
  readonly texel: number;
}

/**
 * The targets of the glass pass at one size: the image of the opaque faces (with mip levels, which a rough glass reads
 * blurred), the depth of the nearest glass and that of the nearest back face of glass. Invariant: all are of the size
 * given.
 */
class GlassTargets {
  readonly scene: WebGLTexture;
  readonly nearDepth: WebGLTexture;
  readonly backDepth: WebGLTexture;
  readonly nearPass: WebGLFramebuffer;
  readonly backPass: WebGLFramebuffer;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    readonly width: number,
    readonly height: number,
  ) {
    const levels = Math.floor(Math.log2(Math.max(width, height))) + 1;
    this.scene = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.scene);
    // RGB: the default framebuffer has no alpha, and a copy may only drop components, never add them.
    gl.texStorage2D(gl.TEXTURE_2D, levels, gl.RGB8, width, height);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.bindTexture(gl.TEXTURE_2D, null);
    this.nearDepth = createTexture2d(gl, width, height, gl.DEPTH_COMPONENT24, gl.NEAREST);
    this.backDepth = createTexture2d(gl, width, height, gl.DEPTH_COMPONENT24, gl.NEAREST);
    this.nearPass = createFramebuffer(gl, null, this.nearDepth);
    this.backPass = createFramebuffer(gl, null, this.backDepth);
  }

  dispose(): void {
    for (const texture of [this.scene, this.nearDepth, this.backDepth]) {
      this.gl.deleteTexture(texture);
    }
    this.gl.deleteFramebuffer(this.nearPass);
    this.gl.deleteFramebuffer(this.backPass);
  }
}

/** Whether a variant key has transmission, so that its glass is drawn in a pass of its own. */
export function transmits(key: string): boolean {
  return key.split(',').includes('transmission');
}

/**
 * Glass over an opaque image: the depths of the nearest glass and of the nearest back face of glass are drawn into
 * targets of their own, and the nearest glass is shaded over the image. Invariant: the targets are those of the size
 * drawn last.
 *
 * Decision: one layer of glass, refracted through its thickness to its nearest back face. Rejected: peeling every layer
 * of glass, which costs a draw of all faces per layer for parts that are rarely glass behind glass.
 */
export class GlassPass {
  private targets: GlassTargets | null = null;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly depth: ProgramRequest<GlassDepthUniforms>,
  ) {}

  /**
   * Draws the glass of `buffers` into `framebuffer` with the variant `s` (bound, its uniforms set as for the opaque
   * faces): over `scene` if given, else over a copy of the image drawn so far into `framebuffer`. The glass writes no
   * depth, so that the edges behind it stay visible. Nothing while the program of the depths is being compiled.
   *
   * # Preconditions
   * `framebuffer` is bound with the viewport at the view's size; the polygon offset of the faces is on.
   *
   * # Cost
   * Two depth-only draws and one shaded draw of the faces; without `scene`, a copy of the image and its mip levels.
   */
  draw(
    view: ShadingView,
    buffers: FaceBuffers,
    s: Program<SurfaceUniforms>,
    framebuffer: WebGLFramebuffer | null,
    scene: WebGLTexture | null,
  ): void {
    const depth = this.depth.program;
    if (depth === null) {
      return;
    }
    const gl = this.gl;
    if (this.targets?.width !== view.width || this.targets.height !== view.height) {
      this.targets?.dispose();
      this.targets = new GlassTargets(gl, view.width, view.height);
    }
    const targets = this.targets;
    if (scene === null) {
      bindTexture(gl, UNIT_SCENE, gl.TEXTURE_2D, targets.scene);
      gl.copyTexSubImage2D(gl.TEXTURE_2D, 0, 0, 0, 0, 0, view.width, view.height);
      gl.generateMipmap(gl.TEXTURE_2D);
    } else {
      bindTexture(gl, UNIT_SCENE, gl.TEXTURE_2D, scene);
    }

    gl.useProgram(depth.handle);
    gl.uniformMatrix4fv(depth.uniforms.uViewProjection, false, view.viewProjection);
    gl.uniform1i(depth.uniforms.uSlotStates, UNIT_SLOT_STATES);
    gl.uniform1i(depth.uniforms.uLooks, UNIT_LOOKS);
    gl.uniform4fv(depth.uniforms.uSection, view.section);
    gl.depthFunc(gl.LESS);
    gl.colorMask(false, false, false, false);
    gl.bindFramebuffer(gl.FRAMEBUFFER, targets.nearPass);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    buffers.faces.draw(gl.TRIANGLES);
    gl.bindFramebuffer(gl.FRAMEBUFFER, targets.backPass);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.FRONT);
    buffers.faces.draw(gl.TRIANGLES);
    gl.disable(gl.CULL_FACE);
    gl.colorMask(true, true, true, true);
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    gl.depthFunc(gl.LEQUAL);

    gl.useProgram(s.handle);
    gl.uniform1i(s.uniforms.uGlassPass, 1);
    bindTexture(gl, UNIT_NEAR_GLASS, gl.TEXTURE_2D, targets.nearDepth);
    bindTexture(gl, UNIT_BACK_GLASS, gl.TEXTURE_2D, targets.backDepth);
    gl.depthMask(false);
    buffers.faces.draw(gl.TRIANGLES);
    gl.depthMask(true);
    gl.uniform1i(s.uniforms.uGlassPass, 0);
    unbindTextures(gl, [
      [UNIT_BACK_GLASS, gl.TEXTURE_2D],
      [UNIT_NEAR_GLASS, gl.TEXTURE_2D],
      [UNIT_SCENE, gl.TEXTURE_2D],
    ]);
  }

  /** Releases the targets; the program is released with the cache. */
  dispose(): void {
    this.targets?.dispose();
    this.targets = null;
  }
}

/**
 * The shading of the faces: its programs, the studio light, the shadow map, the occlusion, the look table and the
 * targets of glass. Invariant: the look table on the GPU is that of the table last given to [`FaceShading.setLooks`].
 */
export class FaceShading {
  private readonly studio: StudioLight;
  private readonly occlusion: AmbientOcclusion;
  private readonly shadowMap: ShadowMap;
  private readonly surfaces: ProgramVariants<SurfaceUniforms>;
  private readonly plain: ProgramRequest<PlainUniforms>;
  private readonly glassDepth: ProgramRequest<GlassDepthUniforms>;
  private readonly glass: GlassPass;
  private readonly lookTexture: FloatTableTexture;
  private table: LookTable | null = null;
  private readonly tints = new Float32Array(FACE_TINT.flat());
  private readonly tintWeights = new Float32Array(FACE_TINT_WEIGHT);

  /** Requests the programs: the plain shading first, then the base variant of the physically based one. */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    programs: ProgramCache,
  ) {
    this.plain = programs.request({ vertex: SURFACE_VERTEX, fragment: PLAIN_FRAGMENT, uniforms: PLAIN_UNIFORMS });
    this.surfaces = new ProgramVariants(programs, (key) => ({
      vertex: SURFACE_VERTEX,
      fragment: surfaceFragment(key),
      uniforms: SURFACE_UNIFORMS,
    }));
    this.surfaces.variant('');
    this.studio = new StudioLight(gl, programs);
    this.shadowMap = new ShadowMap(gl, programs);
    this.occlusion = new AmbientOcclusion(gl, programs);
    this.glassDepth = programs.request({
      vertex: SURFACE_VERTEX,
      fragment: GLASS_DEPTH_FRAGMENT,
      uniforms: ['uViewProjection', 'uSlotStates', 'uLooks', 'uSection'],
    });
    this.glass = new GlassPass(gl, this.glassDepth);
    this.lookTexture = new FloatTableTexture(gl, LOOK_TEXELS);
  }

  /** A pass of glass of its own, e.g. for offscreen images, sharing the program of the depths of glass. */
  glassPass(): GlassPass {
    return new GlassPass(this.gl, this.glassDepth);
  }

  /** The prefiltered studio light, prefiltered now if its programs were linked since; none until then. */
  studioTextures(): StudioTextures | null {
    return this.studio.textures();
  }

  /**
   * The variant of the physically based shading for looks with the features of `key`, requested now if it was not;
   * none while it is being compiled.
   */
  exactSurface(key: string): Program<SurfaceUniforms> | null {
    return this.surfaces.variant(key);
  }

  /** The look table the slot states of the faces refer to; uploaded when it is another than before. */
  setLooks(table: LookTable): void {
    if (table !== this.table) {
      this.lookTexture.upload(table.data, table.count);
      this.table = table;
    }
  }

  /**
   * The physically based shading for looks with the features of `key`: that variant, else the base one while it is
   * being compiled; none while that one is being compiled too.
   */
  surfaceFor(key: string): { readonly program: Program<SurfaceUniforms>; readonly key: string } | null {
    const variant = this.surfaces.variant(key);
    if (variant !== null) {
      return { program: variant, key };
    }
    const base = this.surfaces.variant('');
    return base === null ? null : { program: base, key: '' };
  }

  /**
   * Draws the faces of `buffers` shaded: the shadow, the occlusion, the opaque faces and the glass. Leaves the default
   * framebuffer bound with the viewport at the drawing buffer, the depth test on (LEQUAL), blending off.
   *
   * # Preconditions
   * A look table was given ([`FaceShading.setLooks`]) that holds every row the slot states of the faces refer to.
   *
   * # Cost
   * Three draws of the faces (shadow, occlusion, shading), a few fullscreen passes; with glass three more draws of the
   * faces, a copy of the image and its mip levels.
   */
  draw(view: ShadingView, buffers: ViewBuffers, faceBounds: Bounds): void {
    const gl = this.gl;
    const drawFaces = (): void => {
      buffers.faces.draw(gl.TRIANGLES);
    };
    const basis = cameraBasis(view.pose);
    const shadow = shadowProjection(keyLightWorld(basis), faceBounds, SHADOW_MAP_SIZE);
    this.shadowMap.render(shadow.viewProjection, view.width, view.height, view.section, drawFaces);
    const halfHeight = view.pose.height / 2;
    const halfWidth = halfHeight * (view.viewport.width / view.viewport.height);
    const devicePixel = view.pose.height / view.height;
    const occlusion = this.occlusion.render(
      {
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
      drawFaces,
    );
    const studio = this.studio.textures();
    const table = this.table;
    const surface = studio === null || table === null ? null : this.surfaceFor(table.features);
    if (studio === null || table === null || surface === null) {
      this.drawPlain(view, buffers);
      return;
    }
    const s = surface.program;
    const shadowInput = { texture: this.shadowMap.texture, matrix: shadow.textureMatrix, texel: shadow.texel };
    this.bindSurface(s, view, buffers, faceBounds, studio, shadowInput, occlusion, this.lookTexture.texture);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    drawFaces();
    if (table.transmissive && transmits(surface.key)) {
      this.glass.draw(view, buffers, s, null, null);
    }
    gl.disable(gl.POLYGON_OFFSET_FILL);
    this.unbindSurface();
  }

  /**
   * Sets the uniforms and binds the textures of the physically based shading for the faces of `buffers`, the glass
   * pass off, their looks in the look table `looks`. Also used for the swatches of looks, with their own shadow,
   * occlusion and look table.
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
    gl.uniform3fv(u.uTint, this.tints);
    gl.uniform1fv(u.uTintWeight, this.tintWeights);
    gl.uniform1f(u.uTintGrazing, FACE_TINT_GRAZING);
    gl.uniform1f(u.uSpecularLevels, SPECULAR_LEVELS - 1);
    gl.uniformMatrix4fv(u.uShadowMatrix, false, shadow.matrix);
    gl.uniform1f(u.uShadowTexel, shadow.texel);
    gl.uniform2f(u.uViewport, view.width, view.height);
    gl.uniform3fv(u.uKeyDirection, KEY_DIRECTION);
    gl.uniform3fv(u.uKeyColor, KEY_COLOR);
    gl.uniform1f(u.uKeyRadius, KEY_RADIUS);
    gl.uniform1f(u.uExposure, EXPOSURE);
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
    gl.uniform1i(u.uGlassPass, 0);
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
  }

  /** Unbinds the textures [`FaceShading.bindSurface`] bound. */
  unbindSurface(): void {
    const gl = this.gl;
    unbindTextures(gl, [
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
   * The faces in the plain shading, while the physically based one or the studio light is not ready; nothing while
   * the plain one is being compiled too.
   */
  private drawPlain(view: ShadingView, buffers: ViewBuffers): void {
    const p = this.plain.program;
    if (p === null) {
      return;
    }
    const gl = this.gl;
    const u = p.uniforms;
    gl.useProgram(p.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, view.viewProjection);
    gl.uniformMatrix3fv(u.uViewRotation, false, rotationBlock(view.view));
    gl.uniform3fv(u.uTint, this.tints);
    gl.uniform1fv(u.uTintWeight, this.tintWeights);
    gl.uniform4fv(u.uSection, view.section);
    gl.uniform3fv(u.uCapColor, CAP_COLOR);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_LOOKS, gl.TEXTURE_2D, this.lookTexture.texture);
    gl.uniform1i(u.uLooks, UNIT_LOOKS);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(FACE_OFFSET_FACTOR, FACE_OFFSET_UNITS);
    buffers.faces.draw(gl.TRIANGLES);
    gl.disable(gl.POLYGON_OFFSET_FILL);
    unbindTextures(gl, [
      [UNIT_LOOKS, gl.TEXTURE_2D],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
  }

  /** Releases the textures and targets; the programs are released with the cache. */
  dispose(): void {
    this.studio.dispose();
    this.occlusion.dispose();
    this.shadowMap.dispose();
    this.lookTexture.dispose();
    this.glass.dispose();
  }
}
