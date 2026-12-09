// The key light's shadow map: the depth of the shaded faces seen from the light, compared in the surface shader.
import type { Mat4 } from '../math/mat4';
import type { ProgramCache, ProgramRequest } from './gl/program';
import type { SectionPlane } from '../scene/section';
import { createFramebuffer } from './gl/resources';
import { DEPTH_FRAGMENT, DEPTH_VERTEX, SHADOW_MAP_SIZE } from './shaders/surface';

/**
 * The polygon offset of the shadow pass (slope factor, constant units): the depth stored lies a little behind the
 * faces, so that a face does not shadow itself in stripes.
 */
const SHADOW_OFFSET_FACTOR = 2;
const SHADOW_OFFSET_UNITS = 3;

/**
 * The shadow map. Invariant: the texture compares depths (for a shadow sampler) and is complete. While its program is
 * being compiled, or while shadows are off, the map is cleared to the far depth, so that everything is lit.
 */
export class ShadowMap {
  /** The depth texture, read through a `sampler2DShadow`. */
  readonly texture: WebGLTexture;
  private readonly framebuffer: WebGLFramebuffer;
  private readonly program: ProgramRequest<'uViewProjection' | 'uSection'>;

  /**
   * Creates the map and requests its program.
   *
   * # Errors
   * Throws `ViewerBug` if the target is incomplete.
   */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly cache: ProgramCache,
  ) {
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, SHADOW_MAP_SIZE, SHADOW_MAP_SIZE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL);
    gl.bindTexture(gl.TEXTURE_2D, null);
    this.texture = texture;
    this.framebuffer = createFramebuffer(gl, null, texture);
    this.program = cache.request({
      vertex: DEPTH_VERTEX,
      fragment: DEPTH_FRAGMENT,
      uniforms: ['uViewProjection', 'uSection'],
    });
  }

  /**
   * Renders the depth of what `drawFaces` draws as seen through `viewProjection`, without what `section` cuts away (so
   * that light falls into the cut); only clears the map (everything lit) without `shadows` or while the program is
   * being compiled. Leaves `framebuffer` (the frame's) bound with the viewport at `width` × `height` and the depth test at
   * LEQUAL.
   *
   * # Cost
   * One depth-only draw of the faces at the map's resolution with `shadows`; a clear of the map without.
   */
  render(
    viewProjection: Mat4,
    framebuffer: WebGLFramebuffer | null,
    width: number,
    height: number,
    section: SectionPlane,
    shadows: boolean,
    drawFaces: () => void,
  ): void {
    const gl = this.gl;
    const program = this.program.program;
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.framebuffer);
    gl.viewport(0, 0, SHADOW_MAP_SIZE, SHADOW_MAP_SIZE);
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    if (program === null || !shadows) {
      gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
      gl.viewport(0, 0, width, height);
      return;
    }
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LESS);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(SHADOW_OFFSET_FACTOR, SHADOW_OFFSET_UNITS);
    gl.useProgram(program.handle);
    gl.uniformMatrix4fv(program.uniforms.uViewProjection, false, viewProjection);
    gl.uniform4fv(program.uniforms.uSection, section);
    drawFaces();
    gl.disable(gl.POLYGON_OFFSET_FILL);
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    gl.viewport(0, 0, width, height);
    gl.depthFunc(gl.LEQUAL);
  }

  /** Releases the map and the program. */
  dispose(): void {
    this.gl.deleteFramebuffer(this.framebuffer);
    this.gl.deleteTexture(this.texture);
    this.cache.release(this.program);
  }
}
