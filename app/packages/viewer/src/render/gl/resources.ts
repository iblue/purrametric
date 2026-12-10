// Creation of textures, framebuffers and vertex arrays with the parameters the passes share, and the fullscreen pass.
import { ViewerBug } from '../../bug';

/** Vertices of the one triangle that covers the whole viewport (see the fullscreen vertex shader). */
const FULLSCREEN_VERTICES = 3;

/** A 2D texture with storage of `format`, clamped at its borders and filtered by `filter`. */
export function createTexture2d(
  gl: WebGL2RenderingContext,
  width: number,
  height: number,
  format: GLenum,
  filter: GLenum,
): WebGLTexture {
  const texture = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, texture);
  gl.texStorage2D(gl.TEXTURE_2D, 1, format, width, height);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, filter);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, filter);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE);
  gl.bindTexture(gl.TEXTURE_2D, null);
  return texture;
}

/**
 * A cube map with `levels` mip levels of `format` (a floating-point RGBA format), filtered linearly (between levels
 * too, if it has several).
 */
export function createCubeMap(
  gl: WebGL2RenderingContext,
  size: number,
  levels: number,
  format: typeof gl.RGBA16F | typeof gl.RGBA32F,
): WebGLTexture {
  const texture = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_CUBE_MAP, texture);
  gl.texStorage2D(gl.TEXTURE_CUBE_MAP, levels, format, size, size);
  gl.texParameteri(gl.TEXTURE_CUBE_MAP, gl.TEXTURE_MIN_FILTER, levels > 1 ? gl.LINEAR_MIPMAP_LINEAR : gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_CUBE_MAP, gl.TEXTURE_MAG_FILTER, gl.LINEAR);
  for (const wrap of [gl.TEXTURE_WRAP_S, gl.TEXTURE_WRAP_T, gl.TEXTURE_WRAP_R]) {
    gl.texParameteri(gl.TEXTURE_CUBE_MAP, wrap, gl.CLAMP_TO_EDGE);
  }
  gl.bindTexture(gl.TEXTURE_CUBE_MAP, null);
  return texture;
}

/**
 * A framebuffer with the given colour and depth attachments (either may be absent).
 *
 * # Errors
 * Throws `ViewerBug` when the attachments do not make a complete framebuffer.
 */
export function createFramebuffer(
  gl: WebGL2RenderingContext,
  color: WebGLTexture | null,
  depth: WebGLTexture | null,
): WebGLFramebuffer {
  const framebuffer = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, framebuffer);
  if (color !== null) {
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, color, 0);
  }
  if (depth !== null) {
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, depth, 0);
  }
  const status = gl.checkFramebufferStatus(gl.FRAMEBUFFER);
  gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  if (status !== gl.FRAMEBUFFER_COMPLETE) {
    throw new ViewerBug(`incomplete framebuffer (status ${status})`);
  }
  return framebuffer;
}

/** Draws the fullscreen triangle with the bound program (no vertex data: the shader places it by its vertex index). */
export function drawFullscreen(gl: WebGL2RenderingContext): void {
  gl.drawArrays(gl.TRIANGLES, 0, FULLSCREEN_VERTICES);
}

/** Binds `texture` to texture unit `unit` under `target`. */
export function bindTexture(gl: WebGL2RenderingContext, unit: number, target: GLenum, texture: WebGLTexture): void {
  gl.activeTexture(gl.TEXTURE0 + unit);
  gl.bindTexture(target, texture);
}

/** An attribute of a vertex array: its location, component count and offset in floats within a record. */
export interface VertexAttribute {
  readonly location: number;
  readonly size: number;
  readonly offset: number;
}

/**
 * An interleaved float buffer of a vertex array: records of `stride` floats with their attributes, one per vertex, or
 * with `perInstance` one per instance of an instanced draw.
 */
export interface VertexBinding {
  readonly buffer: WebGLBuffer;
  readonly stride: number;
  readonly attributes: readonly VertexAttribute[];
  readonly perInstance?: boolean;
}

/**
 * A vertex array over interleaved float buffers, each with the attributes it holds, and with `indices` as its index
 * buffer if given (its data may be written later, with the vertex array bound).
 */
export function createVertexArray(
  gl: WebGL2RenderingContext,
  bindings: readonly VertexBinding[],
  indices: WebGLBuffer | null = null,
): WebGLVertexArrayObject {
  const vao = gl.createVertexArray();
  gl.bindVertexArray(vao);
  if (indices !== null) {
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, indices);
  }
  for (const { buffer, stride, attributes, perInstance = false } of bindings) {
    gl.bindBuffer(gl.ARRAY_BUFFER, buffer);
    for (const { location, size, offset } of attributes) {
      gl.enableVertexAttribArray(location);
      gl.vertexAttribPointer(
        location,
        size,
        gl.FLOAT,
        false,
        stride * Float32Array.BYTES_PER_ELEMENT,
        offset * Float32Array.BYTES_PER_ELEMENT,
      );
      if (perInstance) {
        gl.vertexAttribDivisor(location, 1);
      }
    }
  }
  gl.bindVertexArray(null);
  gl.bindBuffer(gl.ARRAY_BUFFER, null);
  return vao;
}
