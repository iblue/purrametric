// The faces of different bodies that lie on each other, found for every pixel before the faces are shaded: the nearest
// surface among the faces (its depth corrected by the sag of the surface above its triangle, so that two meshes of one
// surface meet), and the first and the last body with a face on it. A pass that shades the faces reads both and shows
// the two bodies in stripes instead of the one the depth buffer happens to keep (see `FACE_OVERLAP`).
import { cameraBasis } from '../camera/camera';
import type { FaceBuffers, ShadingView } from './face-shading';
import type { Program, ProgramCache, ProgramRequest } from './gl/program';
import { bindTexture, createFramebuffer, createTexture2d } from './gl/resources';
import { NO_BODIES, OVERLAP_STRIPE_PIXELS } from './shaders/overlap';
import { OVERLAP_BODIES_FRAGMENT, OVERLAP_NEAREST_FRAGMENT } from './shaders/overlap-passes';
import { SURFACE_VERTEX } from './shaders/surface';
import {
  UNIT_LOOKS,
  UNIT_NEAR_GLASS,
  UNIT_OVERLAP_BODIES,
  UNIT_OVERLAP_NEAREST,
  UNIT_SLOT_STATES,
  unbindTextures,
} from './texture-units';

/**
 * The fewest bodies whose faces can lie on those of another body: two. A view of the faces of one body is drawn
 * without the passes.
 */
export const MIN_OVERLAP_BODIES = 2;

/** What the pass of the nearest surface is cleared to: the farthest depth, exactly. */
const NO_SURFACE = [1, 0, 0, 0] as const;

/** What a pass that shades the faces reads of the faces that lie on each other, of one frame. */
export interface OverlapTextures {
  /** Per pixel the depth of the nearest surface and how far it may be off (see `SURFACE_DEPTH`). */
  readonly nearest: WebGLTexture;
  /** Per pixel the number of the last body on the nearest surface and the negative of that of the first. */
  readonly bodies: WebGLTexture;
}

/** The uniforms by which a program reads the depth of a face's surface (see `SURFACE_DEPTH`). */
type SurfaceDepthUniforms = 'uBack' | 'uSagDepth';

/** The uniforms of a program that shades faces by `FACE_OVERLAP`. */
export type OverlapUniforms =
  SurfaceDepthUniforms | 'uOverlap' | 'uOverlapNearest' | 'uOverlapBodies' | 'uOverlapStripe';

/** The uniforms of [`OverlapUniforms`], to request a program with. */
export const OVERLAP_UNIFORMS: readonly OverlapUniforms[] = [
  'uBack',
  'uSagDepth',
  'uOverlap',
  'uOverlapNearest',
  'uOverlapBodies',
  'uOverlapStripe',
];

type PassUniforms =
  SurfaceDepthUniforms | 'uViewProjection' | 'uSlotStates' | 'uLooks' | 'uSection' | 'uNearGlass' | 'uGlassShown';

const PASS_UNIFORMS: readonly PassUniforms[] = [
  'uBack',
  'uSagDepth',
  'uViewProjection',
  'uSlotStates',
  'uLooks',
  'uSection',
  'uNearGlass',
  'uGlassShown',
];

/** Sets the uniforms of `SURFACE_DEPTH` of the program in use for `view`. */
function setSurfaceDepth(
  gl: WebGL2RenderingContext,
  uniforms: Readonly<Record<SurfaceDepthUniforms, WebGLUniformLocation | null>>,
  view: ShadingView,
): void {
  gl.uniform3fv(uniforms.uBack, cameraBasis(view.pose).back);
  // Depth in the window runs over twice the reach (see `depthReach`).
  gl.uniform1f(uniforms.uSagDepth, 1 / (2 * view.reach));
}

/**
 * Sets the uniforms of `FACE_OVERLAP` of the program in use and binds its textures: with `overlap`, the faces that lie
 * on each other are shown in stripes; with none, every face is drawn as the depth test leaves it.
 *
 * # Preconditions
 * The program of `uniforms` is in use; `overlap` is what [`FaceOverlap.prepare`] returned in this frame for `view`
 * and the faces about to be drawn.
 */
export function bindOverlap(
  gl: WebGL2RenderingContext,
  uniforms: Readonly<Record<OverlapUniforms, WebGLUniformLocation | null>>,
  view: ShadingView,
  overlap: OverlapTextures | null,
): void {
  setSurfaceDepth(gl, uniforms, view);
  gl.uniform1i(uniforms.uOverlap, overlap === null ? 0 : 1);
  gl.uniform1i(uniforms.uOverlapNearest, UNIT_OVERLAP_NEAREST);
  gl.uniform1i(uniforms.uOverlapBodies, UNIT_OVERLAP_BODIES);
  // Whole device pixels, so that every stripe is as wide as the next.
  gl.uniform1f(
    uniforms.uOverlapStripe,
    Math.max(1, Math.round((OVERLAP_STRIPE_PIXELS * view.width) / view.viewport.width)),
  );
  if (overlap !== null) {
    bindTexture(gl, UNIT_OVERLAP_NEAREST, gl.TEXTURE_2D, overlap.nearest);
    bindTexture(gl, UNIT_OVERLAP_BODIES, gl.TEXTURE_2D, overlap.bodies);
    gl.activeTexture(gl.TEXTURE0);
  }
}

/** Unbinds the textures [`bindOverlap`] bound. */
export function unbindOverlap(gl: WebGL2RenderingContext): void {
  unbindTextures(gl, [
    [UNIT_OVERLAP_BODIES, gl.TEXTURE_2D],
    [UNIT_OVERLAP_NEAREST, gl.TEXTURE_2D],
  ]);
}

/** The targets of the two passes at one size. Invariant: all are of the size given. */
class OverlapTargets {
  readonly nearest: WebGLTexture;
  readonly bodies: WebGLTexture;
  readonly nearestPass: WebGLFramebuffer;
  readonly bodiesPass: WebGLFramebuffer;
  private readonly depth: WebGLTexture;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    readonly width: number,
    readonly height: number,
  ) {
    this.nearest = createTexture2d(gl, width, height, gl.RG32F, gl.NEAREST);
    this.depth = createTexture2d(gl, width, height, gl.DEPTH_COMPONENT24, gl.NEAREST);
    this.bodies = createTexture2d(gl, width, height, gl.RG16F, gl.NEAREST);
    this.nearestPass = createFramebuffer(gl, this.nearest, this.depth);
    this.bodiesPass = createFramebuffer(gl, this.bodies, null);
  }

  dispose(): void {
    const gl = this.gl;
    for (const texture of [this.nearest, this.depth, this.bodies]) {
      gl.deleteTexture(texture);
    }
    gl.deleteFramebuffer(this.nearestPass);
    gl.deleteFramebuffer(this.bodiesPass);
  }
}

/**
 * The two passes that find the faces lying on each other, their programs and targets. Invariant: the targets are those
 * of the size prepared last.
 */
export class FaceOverlap {
  private readonly nearest: ProgramRequest<PassUniforms>;
  private readonly bodies: ProgramRequest<PassUniforms | 'uOverlapNearest'>;
  private targets: OverlapTargets | null = null;

  /** Requests the programs of the two passes. */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    programs: ProgramCache,
  ) {
    this.nearest = programs.request({
      vertex: SURFACE_VERTEX,
      fragment: OVERLAP_NEAREST_FRAGMENT,
      uniforms: PASS_UNIFORMS,
    });
    this.bodies = programs.request({
      vertex: SURFACE_VERTEX,
      fragment: OVERLAP_BODIES_FRAGMENT,
      uniforms: [...PASS_UNIFORMS, 'uOverlapNearest'],
    });
  }

  /**
   * Finds the faces of `buffers` that lie on each other as `view` sees them and returns what the shading reads of
   * them. `bodies` is the number of bodies the faces belong to: with fewer than [`MIN_OVERLAP_BODIES`], no face can
   * lie on another body's, and the result is none without a draw; so it is while a program is being compiled. The
   * faces are then drawn as the depth test leaves them. `looks` is the look table of the faces and `nearGlass` the
   * depth of the nearest glass of the frame, by which the glass, which takes no part, is told from the opaque faces;
   * with none every face counts as opaque.
   *
   * Leaves `framebuffer` bound, the depth test on (LEQUAL) with depth writes on, blending off, and `nearGlass` bound
   * to its unit, as the pass of glass leaves it for the shading.
   *
   * # Preconditions
   * The viewport is at the size of `view`; blending and the polygon offset are off.
   *
   * # Cost
   * Two draws of the faces without shading; targets of 16 bytes per pixel (two 32-bit floats, a depth of 24 bits, two
   * 16-bit floats), made anew when the size of the view changes.
   */
  prepare(
    view: ShadingView,
    buffers: FaceBuffers,
    bodies: number,
    looks: WebGLTexture,
    nearGlass: WebGLTexture | null,
    framebuffer: WebGLFramebuffer | null,
  ): OverlapTextures | null {
    const nearestProgram = this.nearest.program;
    const bodiesProgram = this.bodies.program;
    if (bodies < MIN_OVERLAP_BODIES || nearestProgram === null || bodiesProgram === null) {
      return null;
    }
    const gl = this.gl;
    if (this.targets?.width !== view.width || this.targets.height !== view.height) {
      this.targets?.dispose();
      this.targets = new OverlapTargets(gl, view.width, view.height);
    }
    const t = this.targets;

    gl.bindFramebuffer(gl.FRAMEBUFFER, t.nearestPass);
    gl.depthMask(true);
    gl.depthFunc(gl.LESS);
    gl.clearBufferfv(gl.COLOR, 0, NO_SURFACE);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    this.use(nearestProgram, view, buffers, looks, nearGlass);
    buffers.faces.draw(gl.TRIANGLES);

    // Every fragment on the nearest surface counts, whichever is drawn first: the largest of each component is kept.
    gl.bindFramebuffer(gl.FRAMEBUFFER, t.bodiesPass);
    gl.clearBufferfv(gl.COLOR, 0, NO_BODIES);
    gl.disable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendEquation(gl.MAX);
    this.use(bodiesProgram, view, buffers, looks, nearGlass);
    bindTexture(gl, UNIT_OVERLAP_NEAREST, gl.TEXTURE_2D, t.nearest);
    gl.uniform1i(bodiesProgram.uniforms.uOverlapNearest, UNIT_OVERLAP_NEAREST);
    buffers.faces.draw(gl.TRIANGLES);

    gl.blendEquation(gl.FUNC_ADD);
    gl.disable(gl.BLEND);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    unbindTextures(gl, [
      [UNIT_OVERLAP_NEAREST, gl.TEXTURE_2D],
      [UNIT_LOOKS, gl.TEXTURE_2D],
      [UNIT_SLOT_STATES, gl.TEXTURE_2D],
    ]);
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    return { nearest: t.nearest, bodies: t.bodies };
  }

  /** Puts a program of a pass in use for the faces of `buffers` as `view` sees them. */
  private use(
    p: Program<PassUniforms>,
    view: ShadingView,
    buffers: FaceBuffers,
    looks: WebGLTexture,
    nearGlass: WebGLTexture | null,
  ): void {
    const gl = this.gl;
    const u = p.uniforms;
    gl.useProgram(p.handle);
    gl.uniformMatrix4fv(u.uViewProjection, false, view.viewProjection);
    gl.uniform4fv(u.uSection, view.section);
    gl.uniform1i(u.uGlassShown, nearGlass === null ? 0 : 1);
    setSurfaceDepth(gl, u, view);
    bindTexture(gl, UNIT_SLOT_STATES, gl.TEXTURE_2D, buffers.states.texture);
    gl.uniform1i(u.uSlotStates, UNIT_SLOT_STATES);
    bindTexture(gl, UNIT_LOOKS, gl.TEXTURE_2D, looks);
    gl.uniform1i(u.uLooks, UNIT_LOOKS);
    gl.activeTexture(gl.TEXTURE0 + UNIT_NEAR_GLASS);
    gl.bindTexture(gl.TEXTURE_2D, nearGlass);
    gl.activeTexture(gl.TEXTURE0);
    gl.uniform1i(u.uNearGlass, UNIT_NEAR_GLASS);
  }

  /** Releases the targets; the programs are released with the cache. */
  dispose(): void {
    this.targets?.dispose();
    this.targets = null;
  }
}
