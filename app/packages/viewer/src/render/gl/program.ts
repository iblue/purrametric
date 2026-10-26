// Shader programs: compiled and linked once, with the locations of their uniforms looked up by name.
import { ViewerBug } from '../../bug';

/** A linked program and the locations of its uniforms (none for a uniform the compiler removed as unused). */
export interface Program<U extends string> {
  readonly handle: WebGLProgram;
  readonly uniforms: Readonly<Record<U, WebGLUniformLocation | null>>;
}

/** A shader's source with numbered lines, for the message of a failed compile. */
function numbered(source: string): string {
  return source
    .split('\n')
    .map((line, i) => `${i + 1}: ${line}`)
    .join('\n');
}

/** Compiles one shader. */
function compile(gl: WebGL2RenderingContext, type: GLenum, source: string): WebGLShader {
  const shader = gl.createShader(type);
  if (shader === null) {
    throw new ViewerBug('the context gave no shader object');
  }
  gl.shaderSource(shader, source);
  gl.compileShader(shader);
  if (gl.getShaderParameter(shader, gl.COMPILE_STATUS) !== true) {
    throw new ViewerBug(`shader does not compile: ${gl.getShaderInfoLog(shader) ?? ''}\n${numbered(source)}`);
  }
  return shader;
}

/**
 * Compiles and links a program and looks up its uniforms. The attribute locations are fixed in the shaders' sources.
 *
 * # Errors
 * Throws `ViewerBug` when a shader does not compile or the program does not link: the sources are part of the viewer.
 */
export function createProgram<U extends string>(
  gl: WebGL2RenderingContext,
  vertex: string,
  fragment: string,
  uniformNames: readonly U[],
): Program<U> {
  const handle = gl.createProgram();
  const shaders = [compile(gl, gl.VERTEX_SHADER, vertex), compile(gl, gl.FRAGMENT_SHADER, fragment)];
  for (const shader of shaders) {
    gl.attachShader(handle, shader);
  }
  gl.linkProgram(handle);
  for (const shader of shaders) {
    gl.detachShader(handle, shader);
    gl.deleteShader(shader);
  }
  if (gl.getProgramParameter(handle, gl.LINK_STATUS) !== true) {
    throw new ViewerBug(`program does not link: ${gl.getProgramInfoLog(handle) ?? ''}`);
  }
  const uniforms = Object.fromEntries(uniformNames.map((name) => [name, gl.getUniformLocation(handle, name)]));
  // The entries were made from exactly the names of U.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return { handle, uniforms: uniforms as Record<U, WebGLUniformLocation | null> };
}
