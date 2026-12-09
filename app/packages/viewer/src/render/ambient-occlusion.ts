// Screen-space ambient occlusion at half resolution: view normals and depth of the shaded faces, occlusion from a
// hemisphere of samples around each point, a blur that keeps depth edges. The surface shader darkens the indirect light
// with it, so that creases and inner corners read.
import type { Mat4 } from '../math/mat4';
import type { SectionPlane } from '../scene/section';
import type { ProgramCache, ProgramRequest } from './gl/program';
import { bindTexture, createFramebuffer, createTexture2d, drawFullscreen } from './gl/resources';
import { FULLSCREEN_VERTEX } from './shaders/common';
import { BLUR_FRAGMENT, OCCLUSION_FRAGMENT, OCCLUSION_SAMPLES } from './shaders/occlusion';
import { NORMAL_FRAGMENT, NORMAL_VERTEX } from './shaders/surface';

/** The seed of the sample kernel: fixed, so that the occlusion looks the same in every session. */
const KERNEL_SEED = 7;

/** The multiplier of the Park–Miller generator (the "minimal standard"). */
const PARK_MILLER_MULTIPLIER = 16807;

/** The modulus of the Park–Miller generator, the Mersenne prime 2³¹ − 1. */
const PARK_MILLER_MODULUS = 2147483647;

/** Samples shorter than this share of the radius are drawn again: they would only see the point's own surface. */
const MIN_SAMPLE_LENGTH = 0.1;

/** The length of the innermost sample as a share of the radius; the lengths grow quadratically to the full radius. */
const INNERMOST_SAMPLE = 0.15;

/** The radius of the occlusion as a share of the scene's diagonal: creases of the size of a fillet darken. */
export const OCCLUSION_SCENE_SHARE = 0.045;

/** The largest radius of the occlusion in device pixels, so that a model zoomed in does not darken as a whole. */
export const OCCLUSION_MAX_PIXELS = 140;

/** The occlusion is computed at this fraction of the resolution in each direction: a quarter of the pixels. */
const RESOLUTION_SHIFT = 1;

/** The colour the normal target is cleared to: the normal towards the viewer, encoded. */
const CLEAR_NORMAL = [0.5, 0.5, 1, 1] as const;

/**
 * The sample kernel: directions in the hemisphere around +z, denser near the centre, three floats per sample.
 *
 * # Cost
 * Once; a few dozen draws of the generator.
 */
export function occlusionKernel(): Float32Array<ArrayBuffer> {
  let seed = KERNEL_SEED;
  const random = (): number => {
    seed = (seed * PARK_MILLER_MULTIPLIER) % PARK_MILLER_MODULUS;
    return seed / PARK_MILLER_MODULUS;
  };
  const kernel = new Float32Array(OCCLUSION_SAMPLES * 3);
  for (let i = 0; i < OCCLUSION_SAMPLES; i++) {
    let v: readonly [number, number, number];
    let l: number;
    do {
      v = [random() * 2 - 1, random() * 2 - 1, random()];
      l = Math.hypot(v[0], v[1], v[2]);
    } while (l > 1 || l < MIN_SAMPLE_LENGTH);
    const k = INNERMOST_SAMPLE + (1 - INNERMOST_SAMPLE) * ((i + 1) / OCCLUSION_SAMPLES) ** 2;
    kernel.set([(v[0] / l) * k, (v[1] / l) * k, (v[2] / l) * k], i * 3);
  }
  return kernel;
}

/** The camera of the frame as the occlusion needs it. */
export interface OcclusionView {
  /** The framebuffer the frame is drawn into, bound again when the occlusion is rendered; none for the canvas. */
  readonly framebuffer: WebGLFramebuffer | null;
  /** The drawing buffer's size in device pixels. */
  readonly width: number;
  readonly height: number;
  readonly view: Mat4;
  readonly viewProjection: Mat4;
  /** The visible half extents in millimetres. */
  readonly halfWidth: number;
  readonly halfHeight: number;
  /** The depth reach, see `depthReach`. */
  readonly reach: number;
  /** The radius of the occlusion in millimetres. */
  readonly radius: number;
  /** The section the faces are cut by. */
  readonly section: SectionPlane;
}

/** The targets at one size. */
interface Targets {
  readonly width: number;
  readonly height: number;
  readonly normals: WebGLTexture;
  readonly depth: WebGLTexture;
  readonly raw: WebGLTexture;
  readonly blurred: WebGLTexture;
  readonly normalPass: WebGLFramebuffer;
  readonly rawPass: WebGLFramebuffer;
  readonly blurPass: WebGLFramebuffer;
}

/** The colour the blurred target is cleared to while the programs are being compiled: no occlusion anywhere. */
const NO_OCCLUSION = [1, 1, 1, 1] as const;

/**
 * The occlusion's programs and targets. Invariant: the targets match the last size rendered at. While a program is
 * being compiled, the result is no occlusion.
 */
export class AmbientOcclusion {
  private readonly normalProgram: ProgramRequest<'uViewProjection' | 'uView' | 'uSection'>;
  private readonly occlusionProgram: ProgramRequest<
    'uNormals' | 'uDepth' | 'uSize' | 'uHalfWidth' | 'uHalfHeight' | 'uReach' | 'uRadius' | 'uKernel'
  >;
  private readonly blurProgram: ProgramRequest<'uOcclusion' | 'uDepth' | 'uSize' | 'uReach'>;
  private readonly kernel = occlusionKernel();
  private targets: Targets | null = null;

  /** Requests the programs. */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly cache: ProgramCache,
  ) {
    this.normalProgram = cache.request({
      vertex: NORMAL_VERTEX,
      fragment: NORMAL_FRAGMENT,
      uniforms: ['uViewProjection', 'uView', 'uSection'],
    });
    this.occlusionProgram = cache.request({
      vertex: FULLSCREEN_VERTEX,
      fragment: OCCLUSION_FRAGMENT,
      uniforms: ['uNormals', 'uDepth', 'uSize', 'uHalfWidth', 'uHalfHeight', 'uReach', 'uRadius', 'uKernel'],
    });
    this.blurProgram = cache.request({
      vertex: FULLSCREEN_VERTEX,
      fragment: BLUR_FRAGMENT,
      uniforms: ['uOcclusion', 'uDepth', 'uSize', 'uReach'],
    });
  }

  /** The targets for a drawing buffer of the given size, made anew when the size changed. */
  private ensureTargets(width: number, height: number): Targets {
    const w = Math.max(1, width >> RESOLUTION_SHIFT);
    const h = Math.max(1, height >> RESOLUTION_SHIFT);
    if (this.targets?.width === w && this.targets.height === h) {
      return this.targets;
    }
    this.releaseTargets();
    const gl = this.gl;
    const normals = createTexture2d(gl, w, h, gl.RGBA8, gl.LINEAR);
    const depth = createTexture2d(gl, w, h, gl.DEPTH_COMPONENT24, gl.NEAREST);
    const raw = createTexture2d(gl, w, h, gl.RGBA8, gl.LINEAR);
    const blurred = createTexture2d(gl, w, h, gl.RGBA8, gl.LINEAR);
    this.targets = {
      width: w,
      height: h,
      normals,
      depth,
      raw,
      blurred,
      normalPass: createFramebuffer(gl, normals, depth),
      rawPass: createFramebuffer(gl, raw, null),
      blurPass: createFramebuffer(gl, blurred, null),
    };
    return this.targets;
  }

  /**
   * Renders the occlusion of what `drawFaces` draws (with the vertex array it binds) as seen now, and returns the
   * blurred result; without `enabled` or while a program is being compiled, the blurred target cleared to no
   * occlusion. Leaves the frame's framebuffer (`view.framebuffer`) bound, depth test on (LEQUAL), viewport at the view's size.
   *
   * # Cost
   * With `enabled`, one draw of the faces at a quarter of the pixels and two fullscreen passes there; a clear without.
   */
  render(view: OcclusionView, enabled: boolean, drawFaces: () => void): WebGLTexture {
    const gl = this.gl;
    const t = this.ensureTargets(view.width, view.height);
    const normalProgram = this.normalProgram.program;
    const o = this.occlusionProgram.program;
    const b = this.blurProgram.program;
    if (!enabled || normalProgram === null || o === null || b === null) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, t.blurPass);
      gl.clearColor(...NO_OCCLUSION);
      gl.clear(gl.COLOR_BUFFER_BIT);
      gl.bindFramebuffer(gl.FRAMEBUFFER, view.framebuffer);
      gl.viewport(0, 0, view.width, view.height);
      gl.enable(gl.DEPTH_TEST);
      gl.depthFunc(gl.LEQUAL);
      return t.blurred;
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, t.normalPass);
    gl.viewport(0, 0, t.width, t.height);
    gl.clearColor(...CLEAR_NORMAL);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LESS);
    gl.useProgram(normalProgram.handle);
    gl.uniformMatrix4fv(normalProgram.uniforms.uViewProjection, false, view.viewProjection);
    gl.uniformMatrix4fv(normalProgram.uniforms.uView, false, view.view);
    gl.uniform4fv(normalProgram.uniforms.uSection, view.section);
    drawFaces();
    gl.disable(gl.DEPTH_TEST);

    gl.bindFramebuffer(gl.FRAMEBUFFER, t.rawPass);
    gl.useProgram(o.handle);
    bindTexture(gl, 0, gl.TEXTURE_2D, t.normals);
    gl.uniform1i(o.uniforms.uNormals, 0);
    bindTexture(gl, 1, gl.TEXTURE_2D, t.depth);
    gl.uniform1i(o.uniforms.uDepth, 1);
    gl.uniform2f(o.uniforms.uSize, t.width, t.height);
    gl.uniform1f(o.uniforms.uHalfWidth, view.halfWidth);
    gl.uniform1f(o.uniforms.uHalfHeight, view.halfHeight);
    gl.uniform1f(o.uniforms.uReach, view.reach);
    gl.uniform1f(o.uniforms.uRadius, view.radius);
    gl.uniform3fv(o.uniforms.uKernel, this.kernel);
    drawFullscreen(gl);

    gl.bindFramebuffer(gl.FRAMEBUFFER, t.blurPass);
    gl.useProgram(b.handle);
    bindTexture(gl, 0, gl.TEXTURE_2D, t.raw);
    gl.uniform1i(b.uniforms.uOcclusion, 0);
    gl.uniform1i(b.uniforms.uDepth, 1);
    gl.uniform2f(b.uniforms.uSize, t.width, t.height);
    gl.uniform1f(b.uniforms.uReach, view.reach);
    drawFullscreen(gl);

    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.activeTexture(gl.TEXTURE0);
    gl.bindTexture(gl.TEXTURE_2D, null);
    gl.bindFramebuffer(gl.FRAMEBUFFER, view.framebuffer);
    gl.viewport(0, 0, view.width, view.height);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    return t.blurred;
  }

  private releaseTargets(): void {
    const t = this.targets;
    if (t === null) {
      return;
    }
    const gl = this.gl;
    for (const texture of [t.normals, t.depth, t.raw, t.blurred]) {
      gl.deleteTexture(texture);
    }
    for (const framebuffer of [t.normalPass, t.rawPass, t.blurPass]) {
      gl.deleteFramebuffer(framebuffer);
    }
    this.targets = null;
  }

  /** Releases the targets and the programs. */
  dispose(): void {
    this.releaseTargets();
    for (const request of [this.normalProgram, this.occlusionProgram, this.blurProgram]) {
      this.cache.release(request);
    }
  }
}
