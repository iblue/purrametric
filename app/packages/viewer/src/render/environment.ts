// The studio light, prefiltered once on the GPU as soon as its programs are compiled: the reflections by roughness,
// the diffuse irradiance, and the table of the specular reflectance.
//
// A prefiltered texture is a convolution of the studio with a lobe (GGX for the reflections, the cosine for the
// irradiance), so it is smooth on the scale of its lobe. Each is evaluated at the size at which the lobe spans
// `LOBE_TEXELS` texels, and a level larger than that is filled from the evaluation by bilinear filtering: the samples
// of a lobe, not the texels of its level, decide its error, and the texels beyond what the lobe resolves would only
// repeat the same integral at neighbouring directions.
import { bindTexture, createCubeMap, createFramebuffer, createTexture2d, drawFullscreen } from './gl/resources';
import type { Program, ProgramCache, ProgramRequest } from './gl/program';
import { check } from '../bug';
import {
  ENVIRONMENT_VERTEX,
  IRRADIANCE_FRAGMENT,
  PREFILTER_FRAGMENT,
  REFLECTANCE_TABLE_FRAGMENT,
  RESAMPLE_FRAGMENT,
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

/** Samples per texel of a level of the reflections, for every roughness. */
const PREFILTER_SAMPLES = 160;

/**
 * How many texels the half-energy angle of a lobe spans at the size a prefiltered texture is evaluated at: two, the
 * sampling theorem's two samples per width, so that bilinear filtering between the texels reproduces the smooth
 * result. At fewer texels the filtering adds an error of its own to that of the samples.
 */
export const LOBE_TEXELS = 2;

/**
 * The half-energy angle of the cosine lobe of the irradiance, in radians: half of the cosine-weighted hemisphere lies
 * within 45° of the normal (the weight within θ grows as sin² θ).
 */
const COSINE_HALF_ENERGY_ANGLE = Math.PI / 4;

/**
 * The half-energy angle of the reflections' lobe at a roughness, in radians: GGX holds half of its half vectors within
 * atan(a) of the normal (a the squared roughness), and the reflected direction turns by twice the half vector's angle.
 */
function specularHalfEnergyAngle(roughness: number): number {
  return 2 * Math.atan(roughness * roughness);
}

/**
 * The size of a cube face at which a lobe of the half-energy angle `angle` spans `LOBE_TEXELS` texels (at the centre
 * of a face, where a texel subtends 2 / size radians): the smallest power of two that does, at most `size`.
 *
 * # Preconditions
 * `size` is a power of two; `angle` is positive.
 */
export function lobeSize(angle: number, size: number): number {
  check(angle > 0, `the angle of a lobe is positive, not ${angle}`);
  let lobe = size;
  while (lobe > 1 && (angle * lobe) / 4 >= LOBE_TEXELS) {
    lobe /= 2;
  }
  return lobe;
}

/** The size of a face of the irradiance, in texels: the size at which its cosine lobe spans `LOBE_TEXELS` texels. */
const IRRADIANCE_SIZE = lobeSize(COSINE_HALF_ENERGY_ANGLE, SOURCE_SIZE);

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
type ResampleUniforms = StudioUniforms | 'uSource';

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
  private readonly resample: ProgramRequest<ResampleUniforms>;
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
    this.resample = cache.request({
      vertex: ENVIRONMENT_VERTEX,
      fragment: RESAMPLE_FRAGMENT,
      uniforms: ['uFace', 'uSize', 'uSource'],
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
   * Once, some twenty million shader samples on the GPU (most of them for the sharpest level of the reflections) and
   * a few megabytes of textures; afterwards nothing.
   */
  textures(): StudioTextures | null {
    if (this.prefiltered !== null) {
      return this.prefiltered;
    }
    const studio = this.studio.program;
    const prefilter = this.prefilter.program;
    const irradiance = this.irradiance.program;
    const table = this.table.program;
    const resample = this.resample.program;
    if (studio === null || prefilter === null || irradiance === null || table === null || resample === null) {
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

    // The source: the studio with its mip chain, which the filtered importance sampling reads, millions of times. In
    // full floats, which a software rasterizer filters several times faster than half floats; it is released below.
    const source = createCubeMap(gl, SOURCE_SIZE, Math.log2(SOURCE_SIZE) + 1, gl.RGBA32F);
    renderFaces(source, SOURCE_SIZE, 0, studio, () => undefined);
    gl.bindTexture(gl.TEXTURE_CUBE_MAP, source);
    gl.generateMipmap(gl.TEXTURE_CUBE_MAP);

    // Level 0 of the reflections is the studio itself; the others are prefiltered from the source at the size their
    // lobe needs and, where their level is larger, filtered into it.
    const specular = createCubeMap(gl, SPECULAR_SIZE, SPECULAR_LEVELS, gl.RGBA16F);
    renderFaces(specular, SPECULAR_SIZE, 0, studio, () => undefined);
    for (let level = 1; level < SPECULAR_LEVELS; level++) {
      const roughness = level / (SPECULAR_LEVELS - 1);
      const size = SPECULAR_SIZE >> level;
      const evaluated = lobeSize(specularHalfEnergyAngle(roughness), size);
      const lobe = evaluated === size ? null : createCubeMap(gl, evaluated, 1, gl.RGBA16F);
      renderFaces(lobe ?? specular, evaluated, lobe === null ? level : 0, prefilter, () => {
        bindSource(source, prefilter.uniforms);
        gl.uniform1f(prefilter.uniforms.uRoughness, roughness);
        gl.uniform1i(prefilter.uniforms.uSamples, PREFILTER_SAMPLES);
      });
      if (lobe !== null) {
        renderFaces(specular, size, level, resample, () => {
          bindTexture(gl, 0, gl.TEXTURE_CUBE_MAP, lobe);
          gl.uniform1i(resample.uniforms.uSource, 0);
        });
        gl.deleteTexture(lobe);
      }
    }

    const irradianceMap = createCubeMap(gl, IRRADIANCE_SIZE, 1, gl.RGBA16F);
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
    for (const request of [this.studio, this.prefilter, this.irradiance, this.table, this.resample]) {
      this.cache.release(request);
    }
    this.prefiltered = { specular, irradiance: irradianceMap, reflectanceTable };
    return this.prefiltered;
  }

  /** Releases the textures, and the programs of the prefiltering if it has not run. */
  dispose(): void {
    for (const request of [this.studio, this.prefilter, this.irradiance, this.table, this.resample]) {
      this.cache.release(request);
    }
    const textures = this.prefiltered;
    if (textures !== null) {
      this.gl.deleteTexture(textures.specular);
      this.gl.deleteTexture(textures.irradiance);
      this.gl.deleteTexture(textures.reflectanceTable);
    }
    this.prefiltered = null;
  }
}
