// The framebuffer a frame of the model is drawn into. The canvas's own drawing buffer is not antialiased (see
// `createContext`): under the basic rendering the frame is drawn into it directly, with one sample per pixel; under the
// full rendering into a multisampled target of the frame's size, which is resolved onto the canvas when the frame ends.
// The multisampled target exists only while the rendering is full, and is released when it becomes basic.
//
// The resolve goes through a single-sampled target of the same format: a multisampled framebuffer can only be resolved
// into one of exactly its format, and the format of the canvas's drawing buffer is the browser's to choose. The same
// single-sampled target is what a pass reads the image drawn so far from (glass, over what lies behind it).
import { ViewerBug } from '../bug';

/**
 * The samples per pixel of the full rendering: four, as browsers give an antialiased canvas; the edges of triangles
 * then step in quarters of a pixel. Fewer where the context offers fewer (`MAX_SAMPLES`, at least four in WebGL2).
 */
export const MULTISAMPLE_SAMPLES = 4;

/** Where a frame is drawn and how a pass reads back the image drawn so far. */
export interface DrawTarget {
  /** The framebuffer the frame is drawn into; none for the canvas's drawing buffer. */
  readonly framebuffer: WebGLFramebuffer | null;
  /**
   * Binds as the read framebuffer one with a single sample per pixel that holds the image drawn into `framebuffer` so
   * far, for a copy of it (`copyTexSubImage2D`). The draw framebuffer may be left bound to another one: the caller binds
   * `framebuffer` again before it draws on.
   */
  bindForReading(): void;
}

/** The draw target of a framebuffer with a single sample per pixel: it is read where it is drawn. */
export function singleSampled(gl: WebGL2RenderingContext, framebuffer: WebGLFramebuffer | null): DrawTarget {
  return {
    framebuffer,
    bindForReading: () => {
      gl.bindFramebuffer(gl.READ_FRAMEBUFFER, framebuffer);
    },
  };
}

/** The renderbuffers of the multisampled target and of its resolve, at one size. */
interface Multisampled {
  readonly width: number;
  readonly height: number;
  readonly framebuffer: WebGLFramebuffer;
  readonly color: WebGLRenderbuffer;
  readonly depthStencil: WebGLRenderbuffer;
  readonly resolveFramebuffer: WebGLFramebuffer;
  readonly resolveColor: WebGLRenderbuffer;
}

/**
 * The target of the frames of the model. Invariants: the multisampled renderbuffers exist only while `multisampled`
 * is set, and then at the size of the last frame begun; `framebuffer` is the one the current frame draws into.
 */
export class FrameTarget implements DrawTarget {
  private multisampled: boolean;
  private buffers: Multisampled | null = null;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    multisampled: boolean,
  ) {
    this.multisampled = multisampled;
  }

  /** Whether the frames from the next one on are drawn multisampled; turning it off releases the targets. */
  setMultisampled(multisampled: boolean): void {
    this.multisampled = multisampled;
    if (!multisampled) {
      this.release();
    }
  }

  /** The framebuffer of the frame begun last: the multisampled target, or none for the canvas. */
  get framebuffer(): WebGLFramebuffer | null {
    return this.buffers?.framebuffer ?? null;
  }

  /**
   * Begins a frame of `width` × `height` device pixels: makes the multisampled target at that size if the frame is
   * multisampled (anew if the size changed), and binds the framebuffer the frame is drawn into.
   *
   * # Errors
   * Throws `ViewerBug` when the multisampled target is incomplete.
   *
   * # Cost
   * Nothing at the size of the frame before; else, multisampled, two renderbuffers of `MULTISAMPLE_SAMPLES` samples
   * per pixel (colour and depth with stencil, 8 bytes per sample) and one of a sample per pixel (4 bytes).
   */
  begin(width: number, height: number): void {
    const gl = this.gl;
    if (this.multisampled && (this.buffers?.width !== width || this.buffers.height !== height)) {
      this.release();
      this.buffers = createMultisampled(gl, width, height);
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.framebuffer);
  }

  bindForReading(): void {
    const gl = this.gl;
    const buffers = this.buffers;
    if (buffers === null) {
      gl.bindFramebuffer(gl.READ_FRAMEBUFFER, null);
      return;
    }
    this.resolve(buffers);
    gl.bindFramebuffer(gl.READ_FRAMEBUFFER, buffers.resolveFramebuffer);
  }

  /**
   * Ends the frame begun last: resolves a multisampled frame onto the canvas. Leaves the canvas's drawing buffer bound.
   *
   * # Cost
   * Multisampled, two copies of the frame (the resolve and the copy onto the canvas); nothing else.
   */
  end(): void {
    const gl = this.gl;
    const buffers = this.buffers;
    if (buffers !== null) {
      this.resolve(buffers);
      gl.bindFramebuffer(gl.READ_FRAMEBUFFER, buffers.resolveFramebuffer);
      gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, null);
      const { width, height } = buffers;
      gl.blitFramebuffer(0, 0, width, height, 0, 0, width, height, gl.COLOR_BUFFER_BIT, gl.NEAREST);
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  }

  /** Releases the multisampled target, if it exists. */
  dispose(): void {
    this.release();
  }

  /** Resolves the multisampled image into its single-sampled target. Leaves that target bound for drawing. */
  private resolve(buffers: Multisampled): void {
    const gl = this.gl;
    const { width, height } = buffers;
    gl.bindFramebuffer(gl.READ_FRAMEBUFFER, buffers.framebuffer);
    gl.bindFramebuffer(gl.DRAW_FRAMEBUFFER, buffers.resolveFramebuffer);
    gl.blitFramebuffer(0, 0, width, height, 0, 0, width, height, gl.COLOR_BUFFER_BIT, gl.NEAREST);
  }

  private release(): void {
    const buffers = this.buffers;
    if (buffers === null) {
      return;
    }
    const gl = this.gl;
    gl.deleteFramebuffer(buffers.framebuffer);
    gl.deleteFramebuffer(buffers.resolveFramebuffer);
    gl.deleteRenderbuffer(buffers.color);
    gl.deleteRenderbuffer(buffers.depthStencil);
    gl.deleteRenderbuffer(buffers.resolveColor);
    this.buffers = null;
  }
}

/**
 * The multisampled target of `width` × `height` and its resolve.
 *
 * # Errors
 * Throws `ViewerBug` when a framebuffer is incomplete.
 */
function createMultisampled(gl: WebGL2RenderingContext, width: number, height: number): Multisampled {
  const samples = Math.min(MULTISAMPLE_SAMPLES, Number(gl.getParameter(gl.MAX_SAMPLES)));
  const storage = (format: GLenum, count: number): WebGLRenderbuffer => {
    const renderbuffer = gl.createRenderbuffer();
    gl.bindRenderbuffer(gl.RENDERBUFFER, renderbuffer);
    gl.renderbufferStorageMultisample(gl.RENDERBUFFER, count, format, width, height);
    return renderbuffer;
  };
  const color = storage(gl.RGBA8, samples);
  const depthStencil = storage(gl.DEPTH24_STENCIL8, samples);
  const resolveColor = storage(gl.RGBA8, 0);
  gl.bindRenderbuffer(gl.RENDERBUFFER, null);
  const framebuffer = attach(gl, color, depthStencil);
  const resolveFramebuffer = attach(gl, resolveColor, null);
  return { width, height, framebuffer, color, depthStencil, resolveFramebuffer, resolveColor };
}

/**
 * A framebuffer of a colour renderbuffer and, if given, a depth and stencil one.
 *
 * # Errors
 * Throws `ViewerBug` when it is incomplete.
 */
function attach(
  gl: WebGL2RenderingContext,
  color: WebGLRenderbuffer,
  depthStencil: WebGLRenderbuffer | null,
): WebGLFramebuffer {
  const framebuffer = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
  gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.RENDERBUFFER, color);
  if (depthStencil !== null) {
    gl.framebufferRenderbuffer(gl.FRAMEBUFFER, gl.DEPTH_STENCIL_ATTACHMENT, gl.RENDERBUFFER, depthStencil);
  }
  const status = gl.checkFramebufferStatus(gl.FRAMEBUFFER);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  if (status !== gl.FRAMEBUFFER_COMPLETE) {
    throw new ViewerBug(`incomplete multisampled framebuffer (status ${status})`);
  }
  return framebuffer;
}
