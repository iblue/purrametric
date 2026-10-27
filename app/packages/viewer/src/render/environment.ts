// The studio light, prefiltered once on the GPU when the viewer starts: the reflections by roughness, the diffuse
// irradiance, and the table of the specular reflectance.
import { bindTexture, createCubeMap, createFramebuffer, createTexture2d, drawFullscreen } from './gl/resources';
import type { Program } from './gl/program';
import { createProgram } from './gl/program';
import {
  ENVIRONMENT_VERTEX,
  IRRADIANCE_FRAGMENT,
  PREFILTER_FRAGMENT,
  REFLECTANCE_TABLE_FRAGMENT,
  STUDIO_FRAGMENT,
} from './shaders/environment';

/** The size of a face of the studio's cube map from which the prefilters sample, in texels. */
const SOURCE_SIZE = 256;

/**
 * The size of a face of the reflections at roughness 0, in texels: sharp enough for a mirror-like face filling the
 * view.
 */
const SPECULAR_SIZE = 512;

/**
 * The mip levels of the reflections: level i holds roughness i / (levels − 1), each half the size of the one before.
 */
export const SPECULAR_LEVELS = 7;

/** Levels below this one hold narrow lobes, which need fewer samples than the wide ones. */
const NARROW_LOBE_LEVELS = 3;

/** Samples per texel for the narrow lobes. */
const NARROW_LOBE_SAMPLES = 96;

/** Samples per texel for the wide lobes. */
const WIDE_LOBE_SAMPLES = 160;

/** The size of a face of the irradiance, in texels: irradiance is smooth. */
const IRRADIANCE_SIZE = 32;

/** The size of the reflectance table, in entries per axis. */
const TABLE_SIZE = 128;

/** The faces of a cube map. */
const CUBE_FACES = 6;

/** The studio light, prefiltered. Invariant: the textures are complete and stay until [`StudioLight.dispose`]. */
export class StudioLight {
  private constructor(
    private readonly gl: WebGL2RenderingContext,
    /** The reflections, roughness by mip level. */
    readonly specular: WebGLTexture,
    /** The cosine-weighted irradiance (as radiance). */
    readonly irradiance: WebGLTexture,
    /** Scale and bias of f0 by (NoV, roughness). */
    readonly reflectanceTable: WebGLTexture,
  ) {}

  /**
   * Renders and prefilters the studio.
   *
   * # Errors
   * Throws `ViewerBug` if a shader does not compile or a target is incomplete.
   *
   * # Cost
   * Once, some ten million shader samples on the GPU; a few megabytes of textures.
   */
  static create(gl: WebGL2RenderingContext): StudioLight {
    const studio = createProgram(gl, ENVIRONMENT_VERTEX, STUDIO_FRAGMENT, ['uFace', 'uSize']);
    const prefilter = createProgram(gl, ENVIRONMENT_VERTEX, PREFILTER_FRAGMENT, [
      'uFace',
      'uSize',
      'uSource',
      'uSourceSize',
      'uRoughness',
      'uSamples',
    ]);
    const irradiance = createProgram(gl, ENVIRONMENT_VERTEX, IRRADIANCE_FRAGMENT, [
      'uFace',
      'uSize',
      'uSource',
      'uSourceSize',
    ]);
    const table = createProgram(gl, ENVIRONMENT_VERTEX, REFLECTANCE_TABLE_FRAGMENT, ['uSize']);

    const framebuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
    gl.disable(gl.CULL_FACE);
    const renderFaces = (
      texture: WebGLTexture,
      size: number,
      level: number,
      program: Program<'uFace' | 'uSize'>,
      setUniforms: () => void,
    ): void => {
      gl.useProgram(program.handle);
      gl.viewport(0, 0, size, size);
      setUniforms();
      for (let face = 0; face < CUBE_FACES; face++) {
        gl.framebufferTexture2D(
          gl.FRAMEBUFFER,
          gl.COLOR_ATTACHMENT0,
          gl.TEXTURE_CUBE_MAP_POSITIVE_X + face,
          texture,
          level,
        );
        gl.uniform1i(program.uniforms.uFace, face);
        gl.uniform1f(program.uniforms.uSize, size);
        drawFullscreen(gl);
      }
    };
    const bindSource = (source: WebGLTexture, uniforms: Program<'uSource' | 'uSourceSize'>['uniforms']): void => {
      bindTexture(gl, 0, gl.TEXTURE_CUBE_MAP, source);
      gl.uniform1i(uniforms.uSource, 0);
      gl.uniform1f(uniforms.uSourceSize, SOURCE_SIZE);
    };

    // The source: the studio with its mip chain, which the filtered importance sampling reads.
    const source = createCubeMap(gl, SOURCE_SIZE, Math.log2(SOURCE_SIZE) + 1);
    renderFaces(source, SOURCE_SIZE, 0, studio, () => undefined);
    gl.bindTexture(gl.TEXTURE_CUBE_MAP, source);
    gl.generateMipmap(gl.TEXTURE_CUBE_MAP);

    // Level 0 of the reflections is the studio itself; the others are prefiltered from the source.
    const specular = createCubeMap(gl, SPECULAR_SIZE, SPECULAR_LEVELS);
    renderFaces(specular, SPECULAR_SIZE, 0, studio, () => undefined);
    for (let level = 1; level < SPECULAR_LEVELS; level++) {
      renderFaces(specular, SPECULAR_SIZE >> level, level, prefilter, () => {
        bindSource(source, prefilter.uniforms);
        gl.uniform1f(prefilter.uniforms.uRoughness, level / (SPECULAR_LEVELS - 1));
        gl.uniform1i(prefilter.uniforms.uSamples, level < NARROW_LOBE_LEVELS ? NARROW_LOBE_SAMPLES : WIDE_LOBE_SAMPLES);
      });
    }

    const irradianceMap = createCubeMap(gl, IRRADIANCE_SIZE, 1);
    renderFaces(irradianceMap, IRRADIANCE_SIZE, 0, irradiance, () => {
      bindSource(source, irradiance.uniforms);
    });

    const reflectanceTable = createTexture2d(gl, TABLE_SIZE, TABLE_SIZE, gl.RGBA16F, gl.LINEAR);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    const tableFramebuffer = createFramebuffer(gl, reflectanceTable, null);
    gl.bindFramebuffer(gl.FRAMEBUFFER, tableFramebuffer);
    gl.useProgram(table.handle);
    gl.viewport(0, 0, TABLE_SIZE, TABLE_SIZE);
    gl.uniform1f(table.uniforms.uSize, TABLE_SIZE);
    drawFullscreen(gl);

    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.bindTexture(gl.TEXTURE_CUBE_MAP, null);
    gl.deleteFramebuffer(framebuffer);
    gl.deleteFramebuffer(tableFramebuffer);
    gl.deleteTexture(source);
    for (const program of [studio, prefilter, irradiance, table]) {
      gl.deleteProgram(program.handle);
    }
    return new StudioLight(gl, specular, irradianceMap, reflectanceTable);
  }

  /** Releases the textures. */
  dispose(): void {
    this.gl.deleteTexture(this.specular);
    this.gl.deleteTexture(this.irradiance);
    this.gl.deleteTexture(this.reflectanceTable);
  }
}
