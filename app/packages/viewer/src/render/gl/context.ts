// The WebGL2 context of the model canvas, with the capabilities the renderer needs.

/**
 * Thrown when the browser cannot give the viewer what it needs to draw: WebGL2 with floating-point render targets and
 * linear filtering of full-float textures.
 */
export class ViewerUnavailableError extends Error {
  override readonly name = 'ViewerUnavailableError';
}

/**
 * The WebGL2 context of `canvas`, opaque (the viewer draws its own background), with a stencil buffer (which marks the
 * caps of a section), and not antialiased: the frames of the full rendering are drawn multisampled into a target of
 * their own (see `FrameTarget`), those of the basic rendering with one sample per pixel.
 *
 * # Errors
 * Throws `ViewerUnavailableError` without WebGL2, without rendering into floating-point textures
 * (`EXT_color_buffer_float`) or without filtering full-float textures linearly (`OES_texture_float_linear`), which the
 * prefiltering of the studio light needs.
 */
export function createContext(canvas: HTMLCanvasElement): WebGL2RenderingContext {
  const gl = canvas.getContext('webgl2', {
    alpha: false,
    antialias: false,
    depth: true,
    stencil: true,
    premultipliedAlpha: false,
  });
  if (gl === null) {
    throw new ViewerUnavailableError('WebGL2 is not available');
  }
  if (gl.getExtension('EXT_color_buffer_float') === null) {
    throw new ViewerUnavailableError(
      'rendering into floating-point textures (EXT_color_buffer_float) is not available',
    );
  }
  if (gl.getExtension('OES_texture_float_linear') === null) {
    throw new ViewerUnavailableError('filtering full-float textures (OES_texture_float_linear) is not available');
  }
  return gl;
}
