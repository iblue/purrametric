// The swatches of looks: a sphere in a look, rendered offscreen in the studio light into a PNG for the library of the
// appearance dialog. A swatch waits for the variant of its look's shading and for the studio light, and is rendered in
// a frame once both are ready, a few per frame, and its pixels are read back without waiting for the GPU, so that a
// library of many looks never blocks the main thread for long; it never shows a plainer shading, the UI shows a
// placeholder until it comes. Swatches are kept by look and size: the same look asked for again gets the same promise.
import type { Look, Vec3 } from '../api';
import { check, element, ViewerBug } from '../bug';
import type { CameraPose } from '../camera/camera';
import { depthReach, viewMatrix, viewProjectionMatrix } from '../camera/camera';
import type { Bounds } from '../math/bounds';
import { lookingAlong } from '../math/quat';
import type { CornerSource } from '../scene/face-corners';
import { CORNER_STRIDE, expandCorners } from '../scene/face-corners';
import { SLOT_STATE_LOOK } from '../scene/view-geometry';
import type { FaceShading, GlassPass, ShadingView } from './face-shading';
import { transmits } from './face-shading';
import type { DrawTarget } from './frame-target';
import { singleSampled } from './frame-target';
import { createFramebuffer, createTexture2d } from './gl/resources';
import { FloatTableTexture, SlotStateTexture, VertexBuffer } from './gpu-buffers';
import { featureKey, LOOK_TEXELS, lookKey, LookTable, resolveLook } from './looks';
import { DEFAULT_LIGHTING } from './lighting';
import { EMPHASIS_LEVELS } from '../emphasis';
import { NO_SECTION } from '../scene/section';
import { THREAD_RECORD_TEXELS } from './shaders/common';

/** The radius of the swatch's sphere in millimetres: the textures of the looks show at the size of a 20 mm ball. */
export const SWATCH_RADIUS = 10;

/** The rings of the sphere from pole to pole, and its segments around: fine enough for a smooth silhouette. */
const SPHERE_RINGS = 32;
const SPHERE_SEGMENTS = 48;

/** The half height of the swatch's view in radii of the sphere: a small margin around it. */
const VIEW_MARGIN = 1.06;

/**
 * How far the view looks down on the sphere, in radians (about 20°): so that the layers of prints and the grooves of
 * brushing and turning show as curves.
 */
const VIEW_TILT = 0.35;

/** How many times finer the swatch is rendered than it is shown, then scaled down: its silhouette is smooth. */
export const SWATCH_SUPERSAMPLING = 2;

/** The size of the checker behind glass, in texels, its cells' size, and the grey of its dark and light cells. */
const CHECKER_TEXELS = 64;
const CHECKER_CELL = 8;
const CHECKER_DARK = 70;
const CHECKER_LIGHT = 225;
/** How much bluer than grey the checker is, so that a clear glass reads as glass on it. */
const CHECKER_BLUE_SHIFT = 6;

/** The largest value of an 8-bit channel: an opaque alpha, a white texel. */
const BYTE_MAX = 255;

/** The bytes of a pixel of RGBA8. */
const PIXEL_BYTES = 4;

/** The channels of a colour without its opacity. */
const COLOR_CHANNELS = 3;

/** The tints of a swatch: all black and never mixed in, as nothing in a swatch is emphasized. */
const NO_TINTS = new Float32Array(EMPHASIS_LEVELS * COLOR_CHANNELS);

/** The texel size given with the lit shadow map of the swatches, which no lookup depends on. */
const UNUSED_SHADOW_TEXEL = 1;

/**
 * How many swatches a frame renders at most: each costs a draw of the sphere and, once its pixels are read back, a
 * PNG, so that a dozen asked for at once are spread over a few frames instead of one long task.
 */
export const SWATCHES_PER_FRAME = 4;

/**
 * The time in milliseconds after which a frame renders no further swatch, beyond the first: half of a frame at 60 Hz,
 * so that the frame keeps its pace where a swatch is cheap (a GPU), and a slow context (without a GPU, some ten
 * milliseconds a swatch) renders one per frame.
 */
export const SWATCH_FRAME_BUDGET_MS = 8;

/**
 * How many swatches are kept, by look and size, before the least recently asked for is dropped: four times the looks
 * of the library, which holds the library in the sizes the UI shows and the settings tried in a preview.
 */
export const SWATCH_CACHE_SIZE = 164;

/** The world centre of the swatch's sphere. */
const CENTER: Vec3 = [0, 0, 0];

/**
 * A sphere about the origin with its poles on the y axis, as a mesh for corner records: points on rings and segments,
 * the normals exact, the side normals those of the sphere at the middles of the sides.
 *
 * # Preconditions
 * `radius` > 0, `rings` ≥ 2, `segments` ≥ 3.
 *
 * # Cost
 * O(rings · segments) points and triangles.
 */
export function sphereMesh(radius: number, rings: number, segments: number): CornerSource {
  check(radius > 0 && rings >= 2 && segments >= 3, 'a sphere needs a radius, two rings and three segments');
  const positions: number[] = [];
  const normals: number[] = [];
  for (let j = 0; j <= rings; j++) {
    const theta = (j / rings) * Math.PI;
    for (let i = 0; i <= segments; i++) {
      const phi = (i / segments) * 2 * Math.PI;
      const n: Vec3 = [Math.sin(theta) * Math.cos(phi), Math.cos(theta), -Math.sin(theta) * Math.sin(phi)];
      normals.push(...n);
      positions.push(n[0] * radius, n[1] * radius, n[2] * radius);
    }
  }
  const triangles: number[] = [];
  for (let j = 0; j < rings; j++) {
    for (let i = 0; i < segments; i++) {
      const a = j * (segments + 1) + i;
      const b = a + segments + 1;
      triangles.push(a, b, a + 1, a + 1, b, b + 1);
    }
  }
  const sideNormals: number[] = [];
  for (let t = 0; t < triangles.length; t += 3) {
    for (let side = 0; side < 3; side++) {
      const p = element(triangles, t + side);
      const q = element(triangles, t + ((side + 1) % 3));
      const m: Vec3 = [
        element(normals, p * 3) + element(normals, q * 3),
        element(normals, p * 3 + 1) + element(normals, q * 3 + 1),
        element(normals, p * 3 + 2) + element(normals, q * 3 + 2),
      ];
      // Opposite points never share a side: the middle of a side has a direction.
      const l = Math.hypot(...m);
      sideNormals.push(m[0] / l, m[1] / l, m[2] / l);
    }
  }
  return { positions, normals, sideNormals, triangles };
}

/** The camera of a swatch: looking down a little on the sphere, the sphere filling the view. */
export function swatchPose(): CameraPose {
  return {
    orientation: lookingAlong([0, Math.sin(VIEW_TILT), Math.cos(VIEW_TILT)], [0, 1, 0]),
    target: CENTER,
    height: 2 * SWATCH_RADIUS * VIEW_MARGIN,
  };
}

/** The box around the swatch's sphere. */
const SPHERE_BOUNDS: Bounds = {
  min: [-SWATCH_RADIUS, -SWATCH_RADIUS, -SWATCH_RADIUS],
  max: [SWATCH_RADIUS, SWATCH_RADIUS, SWATCH_RADIUS],
};

/**
 * The rows of an image read from WebGL (bottom row first) in the order of an image on the screen (top row first).
 *
 * # Preconditions
 * `pixels` holds `side · side` RGBA pixels.
 */
export function flipRows(pixels: Uint8Array, side: number): Uint8ClampedArray<ArrayBuffer> {
  const row = side * PIXEL_BYTES;
  check(pixels.length === row * side, 'an image of side × side RGBA pixels');
  const out = new Uint8ClampedArray(pixels.length);
  for (let y = 0; y < side; y++) {
    out.set(pixels.subarray((side - 1 - y) * row, (side - y) * row), y * row);
  }
  return out;
}

/**
 * Encodes a swatch rendered at `side` pixels (top row first) as a PNG data URL of `size` pixels, scaled down smoothly.
 */
export type EncodeSwatch = (pixels: Uint8ClampedArray<ArrayBuffer>, side: number, size: number) => string;

/**
 * Encodes a swatch with 2D canvases of the document.
 *
 * # Errors
 * Throws `ViewerBug` where the document gives no 2D context.
 */
export const encodeSwatch: EncodeSwatch = (pixels, side, size) => {
  const large = document.createElement('canvas');
  large.width = side;
  large.height = side;
  const largeContext = large.getContext('2d');
  const small = document.createElement('canvas');
  small.width = size;
  small.height = size;
  const smallContext = small.getContext('2d');
  if (largeContext === null || smallContext === null) {
    throw new ViewerBug('the document gives no 2D context for a swatch');
  }
  largeContext.putImageData(new ImageData(pixels, side, side), 0, 0);
  smallContext.imageSmoothingQuality = 'high';
  smallContext.drawImage(large, 0, 0, size, size);
  return small.toDataURL('image/png');
};

/** A swatch asked for and not rendered yet. */
interface SwatchJob {
  readonly look: Look;
  /** The size of the image in pixels. */
  readonly size: number;
  readonly resolve: (url: string) => void;
  readonly reject: (error: Error) => void;
}

/**
 * A swatch rendered whose pixels are being read back: they are copied into `buffer` on the GPU, and taken from it once
 * `fence` has passed, so that the frame never waits for the GPU.
 */
interface SwatchReadback {
  readonly job: SwatchJob;
  /** The side of the rendered image in pixels. */
  readonly side: number;
  readonly buffer: WebGLBuffer;
  readonly fence: WebGLSync;
}

/** The target of the swatches at one size: a colour texture with alpha and a depth texture. */
interface SwatchTarget {
  readonly side: number;
  readonly color: WebGLTexture;
  readonly depth: WebGLTexture;
  readonly framebuffer: WebGLFramebuffer;
}

/**
 * The swatches asked for, rendered as their programs become ready. Invariant: every job is either waiting, being read
 * back, or was settled once; after `dispose` none waits and none is read back.
 */
export class Swatches {
  private jobs: SwatchJob[] = [];
  private readbacks: SwatchReadback[] = [];
  /** The swatches asked for, rendered or waiting, by look key and size, the least recently asked for first. */
  private readonly kept = new Map<string, Promise<string>>();
  private readonly sphere: VertexBuffer;
  private readonly states: SlotStateTexture;
  private readonly threads: FloatTableTexture;
  private readonly looks: FloatTableTexture;
  private readonly litShadow: WebGLTexture;
  private readonly noOcclusion: WebGLTexture;
  private readonly checker: WebGLTexture;
  private target: SwatchTarget | null = null;
  private readonly glass: GlassPass;

  /**
   * Makes the sphere and the textures every swatch shares.
   *
   * # Errors
   * Throws `ViewerBug` if a target is incomplete.
   */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly shading: FaceShading,
    private readonly encode: EncodeSwatch,
  ) {
    const corners = expandCorners(sphereMesh(SWATCH_RADIUS, SPHERE_RINGS, SPHERE_SEGMENTS), 'swatch sphere');
    this.sphere = new VertexBuffer(gl, 'corners');
    this.sphere.upload(corners, corners.length / CORNER_STRIDE);
    this.states = new SlotStateTexture(gl);
    this.threads = new FloatTableTexture(gl, THREAD_RECORD_TEXELS);
    this.looks = new FloatTableTexture(gl, LOOK_TEXELS);
    this.glass = shading.glassPass();
    // A shadow map of one texel at the far depth: everything lit.
    this.litShadow = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.litShadow);
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.DEPTH_COMPONENT24, 1, 1);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_FUNC, gl.LEQUAL);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    const shadowPass = createFramebuffer(gl, null, this.litShadow);
    gl.bindFramebuffer(gl.FRAMEBUFFER, shadowPass);
    gl.depthMask(true);
    gl.clear(gl.DEPTH_BUFFER_BIT);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.deleteFramebuffer(shadowPass);
    this.noOcclusion = this.byteTexture(1, Uint8Array.from([BYTE_MAX, BYTE_MAX, BYTE_MAX, BYTE_MAX]), false);
    this.checker = this.byteTexture(CHECKER_TEXELS, checkerTexels(), true);
  }

  /** An RGBA8 texture of `side` × `side` texels, repeating and with mip levels if `repeat`. */
  private byteTexture(side: number, texels: Uint8Array, repeat: boolean): WebGLTexture {
    const gl = this.gl;
    const texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, side, side, 0, gl.RGBA, gl.UNSIGNED_BYTE, texels);
    if (repeat) {
      gl.generateMipmap(gl.TEXTURE_2D);
    }
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, repeat ? gl.LINEAR_MIPMAP_LINEAR : gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, repeat ? gl.LINEAR : gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, repeat ? gl.REPEAT : gl.CLAMP_TO_EDGE);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, repeat ? gl.REPEAT : gl.CLAMP_TO_EDGE);
    gl.bindTexture(gl.TEXTURE_2D, null);
    return texture;
  }

  /**
   * Asks for the swatch of a look, an image of `size` pixels; see `Viewer.lookSwatch`.
   *
   * # Preconditions
   * `size` is a positive integer.
   *
   * # Errors
   * Throws `ViewerBug` for another size. The promise is rejected when the swatches are disposed before it is rendered.
   */
  request(look: Look, size: number): Promise<string> {
    check(Number.isInteger(size) && size > 0, `a swatch of ${size} pixels`);
    const key = `${lookKey(look)}@${size}`;
    const kept = this.kept.get(key);
    if (kept !== undefined) {
      // Asked for again: the most recently asked for.
      this.kept.delete(key);
      this.kept.set(key, kept);
      return kept;
    }
    const swatch = new Promise<string>((resolve, reject) => {
      this.jobs.push({ look, size, resolve, reject });
    });
    this.kept.set(key, swatch);
    // A swatch that failed is asked for anew next time.
    swatch.catch(() => {
      if (this.kept.get(key) === swatch) {
        this.kept.delete(key);
      }
    });
    for (const oldest of this.kept.keys()) {
      if (this.kept.size <= SWATCH_CACHE_SIZE) {
        break;
      }
      this.kept.delete(oldest);
    }
    return swatch;
  }

  /** Whether a swatch waits for its programs or its pixels, so that another frame is needed. */
  get pending(): boolean {
    return this.jobs.length > 0 || this.readbacks.length > 0;
  }

  /**
   * Renders the swatches whose programs are ready in the order asked for, and settles their promises: at most
   * [`SWATCHES_PER_FRAME`], and none more once [`SWATCH_FRAME_BUDGET_MS`] are spent (`now` tells the time in
   * milliseconds); the others wait for a later frame. The pixels of a swatch are read back in a later frame, once the
   * GPU has drawn it (see [`Swatches.settle`]). Leaves the default framebuffer bound; the frame sets the viewport and
   * the tests it needs.
   *
   * # Cost
   * Per swatch rendered: one draw of the sphere (more with glass, see `GlassPass`) and a copy of its pixels on the GPU.
   */
  render(now: () => number = () => performance.now()): void {
    this.settle();
    if (this.jobs.length === 0) {
      return;
    }
    const studio = this.shading.studioTextures();
    if (studio === null) {
      return;
    }
    const waiting: SwatchJob[] = [];
    const start = now();
    let rendered = 0;
    for (const job of this.jobs) {
      const key = featureKey(resolveLook(job.look).features);
      // Every variant waited for is requested at once, so that they are compiled side by side.
      const program = this.shading.exactSurface(key);
      const glass = transmits(key);
      const spent = rendered === SWATCHES_PER_FRAME || (rendered > 0 && now() - start > SWATCH_FRAME_BUDGET_MS);
      if (program === null || (glass && !this.glass.ready) || spent) {
        waiting.push(job);
        continue;
      }
      rendered++;
      try {
        const side = job.size * SWATCH_SUPERSAMPLING;
        const readback = this.draw(job, side, (view, target, table) => {
          const buffers = { faces: this.sphere, states: this.states, threads: this.threads };
          const nearGlass = glass ? this.glass.prepare(view, buffers, this.looks.texture, target.framebuffer) : null;
          this.shading.bindSurface(
            program,
            view,
            buffers,
            SPHERE_BOUNDS,
            studio,
            // The map is lit everywhere, whatever the matrix maps to and however far the point is offset.
            { texture: this.litShadow, matrix: view.viewProjection, texel: UNUSED_SHADOW_TEXEL },
            this.noOcclusion,
            this.looks.texture,
            // The swatches show the looks in the studio as calibrated, whatever the lighting of the view.
            DEFAULT_LIGHTING,
            // One sphere: nothing lies on it.
            null,
          );
          this.sphere.draw(this.gl.TRIANGLES);
          if (nearGlass !== null) {
            this.glass.draw(view, buffers, program, this.checker, table.roughGlass);
          }
          this.shading.unbindSurface();
        });
        this.readbacks.push(readback);
      } catch (error) {
        job.reject(error instanceof Error ? error : new ViewerBug(String(error)));
      }
    }
    this.jobs = waiting;
  }

  /**
   * Settles the swatches whose pixels the GPU has copied: takes them from their buffers, encodes them and resolves
   * their promises; the others are asked again in a later frame.
   *
   * # Cost
   * Per swatch settled: a read of its pixels from memory the GPU has written, and an encoding as PNG.
   */
  private settle(): void {
    const gl = this.gl;
    const reading: SwatchReadback[] = [];
    for (const readback of this.readbacks) {
      if (gl.getSyncParameter(readback.fence, gl.SYNC_STATUS) !== gl.SIGNALED) {
        reading.push(readback);
        continue;
      }
      const { job, side } = readback;
      try {
        const pixels = new Uint8Array(side * side * PIXEL_BYTES);
        gl.bindBuffer(gl.PIXEL_PACK_BUFFER, readback.buffer);
        gl.getBufferSubData(gl.PIXEL_PACK_BUFFER, 0, pixels);
        gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
        job.resolve(this.encode(flipRows(pixels, side), side, job.size));
      } catch (error) {
        job.reject(error instanceof Error ? error : new ViewerBug(String(error)));
      }
      this.release(readback);
    }
    this.readbacks = reading;
  }

  /** Releases the buffer and the fence of a read back. */
  private release(readback: SwatchReadback): void {
    this.gl.deleteBuffer(readback.buffer);
    this.gl.deleteSync(readback.fence);
  }

  /**
   * Renders the sphere in the look of `job` at `side` pixels with `drawSphere` (given the view, the target and the
   * look table of the look) and starts the copy of its pixels (bottom row first) into a buffer of its own.
   */
  private draw(
    job: SwatchJob,
    side: number,
    drawSphere: (view: ShadingView, target: DrawTarget, table: LookTable) => void,
  ): SwatchReadback {
    const look = job.look;
    const gl = this.gl;
    const table = new LookTable([look]);
    this.looks.upload(table.data, table.count);
    this.states.write(1, (target) => {
      target[SLOT_STATE_LOOK] = table.rowOf(look);
    });
    const target = this.targetOf(side);
    const pose = swatchPose();
    const viewport = { width: side, height: side };
    const reach = depthReach(pose, SPHERE_BOUNDS);
    const view: ShadingView = {
      pose,
      viewport,
      width: side,
      height: side,
      reach,
      view: viewMatrix(pose),
      viewProjection: viewProjectionMatrix(pose, viewport, reach),
      section: NO_SECTION,
      target: singleSampled(gl, target.framebuffer),
      tints: NO_TINTS,
    };
    gl.bindFramebuffer(gl.FRAMEBUFFER, target.framebuffer);
    gl.viewport(0, 0, side, side);
    gl.clearColor(0, 0, 0, 0);
    gl.depthMask(true);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.disable(gl.BLEND);
    drawSphere(view, view.target, table);
    const buffer = gl.createBuffer();
    gl.bindBuffer(gl.PIXEL_PACK_BUFFER, buffer);
    gl.bufferData(gl.PIXEL_PACK_BUFFER, side * side * PIXEL_BYTES, gl.STREAM_READ);
    gl.readPixels(0, 0, side, side, gl.RGBA, gl.UNSIGNED_BYTE, 0);
    gl.bindBuffer(gl.PIXEL_PACK_BUFFER, null);
    const fence = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
    if (fence === null) {
      gl.deleteBuffer(buffer);
      throw new ViewerBug('the context gave no fence for the pixels of a swatch');
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    return { job, side, buffer, fence };
  }

  /** The target of `side` pixels, made anew when the size changed. */
  private targetOf(side: number): SwatchTarget {
    if (this.target?.side === side) {
      return this.target;
    }
    this.releaseTarget();
    const gl = this.gl;
    const color = createTexture2d(gl, side, side, gl.RGBA8, gl.NEAREST);
    const depth = createTexture2d(gl, side, side, gl.DEPTH_COMPONENT24, gl.NEAREST);
    this.target = { side, color, depth, framebuffer: createFramebuffer(gl, color, depth) };
    return this.target;
  }

  private releaseTarget(): void {
    const t = this.target;
    if (t !== null) {
      this.gl.deleteTexture(t.color);
      this.gl.deleteTexture(t.depth);
      this.gl.deleteFramebuffer(t.framebuffer);
    }
    this.target = null;
  }

  /** Rejects the swatches that wait and releases the GPU resources. */
  dispose(): void {
    for (const job of [...this.jobs, ...this.readbacks.map((readback) => readback.job)]) {
      job.reject(new Error('the viewer was disposed before the swatch was rendered'));
    }
    for (const readback of this.readbacks) {
      this.release(readback);
    }
    this.jobs = [];
    this.readbacks = [];
    this.kept.clear();
    this.releaseTarget();
    this.glass.dispose();
    this.sphere.dispose();
    this.states.dispose();
    this.threads.dispose();
    this.looks.dispose();
    for (const texture of [this.litShadow, this.noOcclusion, this.checker]) {
      this.gl.deleteTexture(texture);
    }
  }
}

/** The texels of the checker behind glass, RGBA8. */
function checkerTexels(): Uint8Array {
  const texels = new Uint8Array(CHECKER_TEXELS * CHECKER_TEXELS * PIXEL_BYTES);
  for (let y = 0; y < CHECKER_TEXELS; y++) {
    for (let x = 0; x < CHECKER_TEXELS; x++) {
      const dark = (Math.floor(x / CHECKER_CELL) + Math.floor(y / CHECKER_CELL)) % 2 === 1;
      const grey = dark ? CHECKER_DARK : CHECKER_LIGHT;
      texels.set([grey, grey, grey + CHECKER_BLUE_SHIFT, BYTE_MAX], (y * CHECKER_TEXELS + x) * PIXEL_BYTES);
    }
  }
  return texels;
}
