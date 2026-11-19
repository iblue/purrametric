// The studio light, prefiltered once on the GPU as soon as its programs are compiled: the reflections by roughness,
// the diffuse irradiance, and the table of the specular reflectance.
import { bindTexture, createCubeMap, createFramebuffer, createTexture2d, drawFullscreen } from './gl/resources';
import type { Program, ProgramCache, ProgramRequest } from './gl/program';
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

/** The prefiltered studio light: the textures the shading of the faces reads. */
export interface StudioTextures {
  /** The reflections, roughness by mip level. */
  readonly specular: WebGLTexture;
  /** The cosine-weighted irradiance (as radiance). */
  readonly irradiance: WebGLTexture;
  /** Scale and bias of f0 by (NoV, roughness). */
  readonly reflectanceTable: WebGLTexture;
}

type StudioUniforms = 'uFace' | 'uSize';
type PrefilterUniforms = StudioUniforms | 'uSource' | 'uSourceSize' | 'uRoughness' | 'uSamples';
type IrradianceUniforms = StudioUniforms | 'uSource' | 'uSourceSize';

/**
 * The studio light: its programs are requested when it is made, and it is prefiltered in the first frame in which they
 * are all linked. Invariant: `textures` is none until then, and complete from then on until [`StudioLight.dispose`];
 * the programs are released once it is prefiltered.
 */
export class StudioLight {
  private readonly studio: ProgramRequest<StudioUniforms>;
  private readonly prefilter: ProgramRequest<PrefilterUniforms>;
  private readonly irradiance: ProgramRequest<IrradianceUniforms>;
  private readonly table: ProgramRequest<'uSize'>;
  private prefiltered: StudioTextures | null = null;

  /** Requests the programs of the prefiltering. */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly cache: ProgramCache,
  ) {
    this.studio = cache.request({
      vertex: ENVIRONMENT_VERTEX,
      fragment: STUDIO_FRAGMENT,
      uniforms: ['uFace', 'uSize'],
    });
    this.prefilter = cache.request({
      vertex: ENVIRONMENT_VERTEX,
      fragment: PREFILTER_FRAGMENT,
      uniforms: ['uFace', 'uSize', 'uSource', 'uSourceSize', 'uRoughness', 'uSamples'],
    });
    this.irradiance = cache.request({
      vertex: ENVIRONMENT_VERTEX,
      fragment: IRRADIANCE_FRAGMENT,
      uniforms: ['uFace', 'uSize', 'uSource', 'uSourceSize'],
    });
    this.table = cache.request({
      vertex: ENVIRONMENT_VERTEX,
      fragment: REFLECTANCE_TABLE_FRAGMENT,
      uniforms: ['uSize'],
    });
  }

  /**
   * The prefiltered textures, prefiltered now if the programs were linked since; none while they are being compiled.
   * Leaves the default framebuffer bound; the viewport, depth test, blending and culling are the frame's to set.
   *
   * # Preconditions
   * No pass of the frame relies on the viewport, the depth test, the blending or the culling it set before this call:
   * the prefiltering changes them and does not restore them.
   *
   * # Errors
   * Throws `ViewerBug` if a target is incomplete.
   *
   * # Cost
   * Once, some ten million shader samples on the GPU and a few megabytes of textures; afterwards nothing.
   */
  textures(): StudioTextures | null {
    if (this.prefiltered !== null) {
      return this.prefiltered;
    }
    const studio = this.studio.program;
    const prefilter = this.prefilter.program;
    const irradiance = this.irradiance.program;
    const table = this.table.program;
    if (studio === null || prefilter === null || irradiance === null || table === null) {
      return null;
    }
    const gl = this.gl;
    const framebuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
    gl.disable(gl.DEPTH_TEST);
    gl.disable(gl.BLEND);
    gl.disable(gl.CULL_FACE);
    const renderFaces = (
      texture: WebGLTexture,
      size: number,
      level: number,
      program: Program<StudioUniforms>,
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
    for (const request of [this.studio, this.prefilter, this.irradiance, this.table]) {
      this.cache.release(request);
    }
    this.prefiltered = { specular, irradiance: irradianceMap, reflectanceTable };
    return this.prefiltered;
  }

  /** Releases the textures. */
  dispose(): void {
    const textures = this.prefiltered;
    if (textures !== null) {
      this.gl.deleteTexture(textures.specular);
      this.gl.deleteTexture(textures.irradiance);
      this.gl.deleteTexture(textures.reflectanceTable);
    }
    this.prefiltered = null;
  }
}
