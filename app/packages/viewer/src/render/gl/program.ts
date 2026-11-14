// Shader programs, compiled and linked without blocking the main thread: a program is requested, the browser compiles
// it in the background, and the frames that follow ask whether it is done; until then they draw what is ready. The
// locations of a program's uniforms are looked up by name once it is linked.
import { ViewerBug } from '../../bug';

/** A linked program and the locations of its uniforms (none for a uniform the compiler removed as unused). */
export interface Program<U extends string> {
  readonly handle: WebGLProgram;
  readonly uniforms: Readonly<Record<U, WebGLUniformLocation | null>>;
}

/** The sources of a program and the names of its uniforms. The attribute locations are fixed in the sources. */
export interface ProgramSource<U extends string> {
  readonly vertex: string;
  readonly fragment: string;
  readonly uniforms: readonly U[];
}

/**
 * How many frames after the request the status of a program is first asked for when the browser has no
 * `KHR_parallel_shader_compile`: one, so that the frame of the request never waits for the compiler. The query of the
 * next frame waits for it then, as there is no way to ask without waiting.
 */
export const DEFERRED_FRAMES = 1;

/** A shader's source with numbered lines, for the message of a failed compile. */
function numbered(source: string): string {
  return source
    .split('\n')
    .map((line, i) => `${i + 1}: ${line}`)
    .join('\n');
}

/** Hands a shader to the compiler without asking for the result. */
function startShader(gl: WebGL2RenderingContext, type: GLenum, source: string): WebGLShader {
  const shader = gl.createShader(type);
  if (shader === null) {
    throw new ViewerBug('the context gave no shader object');
  }
  gl.shaderSource(shader, source);
  gl.compileShader(shader);
  return shader;
}

/** What the cache keeps of every request, whatever its uniforms. */
interface Resolvable {
  /** Looks at the request in frame `frame`; returns whether it is still being compiled afterwards. */
  resolve(frame: number): boolean;
  /** Releases the program, linked or not. */
  release(): void;
}

/**
 * A requested program: none while the browser compiles it, then linked. Invariant: once `program` is not none, it
 * stays the same until the request is released.
 */
export class ProgramRequest<U extends string> implements Resolvable {
  private readonly handle: WebGLProgram;
  private linked: Program<U> | null = null;
  private shaders: readonly [WebGLShader, WebGLShader] | null;
  private released = false;

  /** Starts the compilation; see [`ProgramCache.request`]. */
  constructor(
    private readonly gl: WebGL2RenderingContext,
    private readonly parallel: KHR_parallel_shader_compile | null,
    private readonly source: ProgramSource<U>,
    /** The frame of the request. */
    private readonly requested: number,
  ) {
    const handle = gl.createProgram();
    const shaders = [
      startShader(gl, gl.VERTEX_SHADER, source.vertex),
      startShader(gl, gl.FRAGMENT_SHADER, source.fragment),
    ] as const;
    for (const shader of shaders) {
      gl.attachShader(handle, shader);
    }
    gl.linkProgram(handle);
    this.shaders = shaders;
    this.handle = handle;
  }

  /** The linked program, or none while it is being compiled (or after it was released). */
  get program(): Program<U> | null {
    return this.linked;
  }

  /**
   * Asks whether the program is done, never in the frame of the request: with `KHR_parallel_shader_compile` by its
   * completion status, which does not wait; without it only from [`DEFERRED_FRAMES`] frames after the request on. Once
   * it is done, its link status and the locations of its uniforms are read.
   *
   * # Errors
   * Throws `ViewerBug` when a shader does not compile or the program does not link: the sources are part of the viewer.
   */
  resolve(frame: number): boolean {
    if (this.linked !== null || this.released) {
      return false;
    }
    const gl = this.gl;
    if (frame - this.requested < DEFERRED_FRAMES) {
      return true;
    }
    if (this.parallel !== null && gl.getProgramParameter(this.handle, this.parallel.COMPLETION_STATUS_KHR) !== true) {
      return true;
    }
    if (gl.getProgramParameter(this.handle, gl.LINK_STATUS) !== true) {
      throw new ViewerBug(this.failure());
    }
    this.releaseShaders();
    const uniforms = Object.fromEntries(
      this.source.uniforms.map((name) => [name, gl.getUniformLocation(this.handle, name)]),
    );
    // The entries were made from exactly the names of U.
    // oxlint-disable-next-line typescript/no-unsafe-type-assertion
    this.linked = { handle: this.handle, uniforms: uniforms as Record<U, WebGLUniformLocation | null> };
    return false;
  }

  /** The message of a program that does not link: the logs of the program and its shaders, with their sources. */
  private failure(): string {
    const gl = this.gl;
    const logs = (this.shaders ?? []).map((shader, i) => {
      const source = i === 0 ? this.source.vertex : this.source.fragment;
      const compiled = gl.getShaderParameter(shader, gl.COMPILE_STATUS) === true;
      return compiled ? '' : `shader does not compile: ${gl.getShaderInfoLog(shader) ?? ''}\n${numbered(source)}`;
    });
    return [`program does not link: ${gl.getProgramInfoLog(this.handle) ?? ''}`, ...logs].join('\n');
  }

  private releaseShaders(): void {
    for (const shader of this.shaders ?? []) {
      this.gl.detachShader(this.handle, shader);
      this.gl.deleteShader(shader);
    }
    this.shaders = null;
  }

  release(): void {
    if (this.released) {
      return;
    }
    this.releaseShaders();
    this.gl.deleteProgram(this.handle);
    this.linked = null;
    this.released = true;
  }
}

/**
 * The programs of a context, compiled in the background. A request hands the shaders to the compiler and links at
 * once, without asking for any status; [`ProgramCache.poll`], called at the start of every frame, asks the requests
 * that are still being compiled whether they are done (see [`ProgramRequest.resolve`]). A frame draws with the
 * programs that are linked and falls back to plainer ones for the others; while any is being compiled, the viewer asks
 * for another frame.
 *
 * Decision: the status is asked for in the frames, never where a program is requested, because a query of a program
 * that is still being compiled waits for the compiler (some hundred milliseconds for the shading of the faces when the
 * browser translates it to another shader language), and that wait would block the main thread.
 */
export class ProgramCache {
  private readonly parallel: KHR_parallel_shader_compile | null;
  private readonly requests: Resolvable[] = [];
  private frame = 0;
  private compiling = false;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.parallel = gl.getExtension('KHR_parallel_shader_compile');
  }

  /**
   * Requests a program: the compilation starts, and the request's program is none until a later poll found it done.
   *
   * # Cost
   * Two calls of the compiler and one of the linker are started; nothing waits for them.
   */
  request<U extends string>(source: ProgramSource<U>): ProgramRequest<U> {
    const request = new ProgramRequest(this.gl, this.parallel, source, this.frame);
    this.requests.push(request);
    this.compiling = true;
    return request;
  }

  /**
   * Starts a frame: asks every request that is still being compiled whether it is done, then counts the frame. A
   * request made before a poll is asked at the second poll after it at the earliest, so that at least one frame of the
   * browser lies between: the first frame of the viewer runs in the same task as its constructor, which requests most
   * programs.
   *
   * # Errors
   * Throws `ViewerBug` when a program does not compile or link.
   *
   * # Cost
   * One status query per request still being compiled; with `KHR_parallel_shader_compile` none of them waits.
   */
  poll(): void {
    let compiling = false;
    for (const request of this.requests) {
      if (request.resolve(this.frame)) {
        compiling = true;
      }
    }
    this.compiling = compiling;
    this.frame++;
  }

  /** Whether a requested program is still being compiled, so that another frame is needed to draw with it. */
  get pending(): boolean {
    return this.compiling;
  }

  /** Releases a program; its request is forgotten. */
  release(request: ProgramRequest<string>): void {
    const index = this.requests.indexOf(request);
    if (index >= 0) {
      this.requests.splice(index, 1);
    }
    request.release();
  }

  /** Releases every program. */
  dispose(): void {
    for (const request of this.requests) {
      request.release();
    }
    this.requests.length = 0;
    this.compiling = false;
  }
}

/**
 * Variants of one program, each requested on first use by its key (e.g. the features of the looks it shades), so that
 * a variant nobody needs is never compiled. Invariant: a key names one source; the variant of a key is requested once.
 */
export class ProgramVariants<U extends string> {
  private readonly variants = new Map<string, ProgramRequest<U>>();

  constructor(
    private readonly cache: ProgramCache,
    /** The source of the variant of a key. */
    private readonly sourceOf: (key: string) => ProgramSource<U>,
  ) {}

  /**
   * The variant of `key`, requested now if it was not: none while it is being compiled.
   *
   * # Cost
   * A map lookup; on the first use of a key, a request (see [`ProgramCache.request`]).
   */
  variant(key: string): Program<U> | null {
    let request = this.variants.get(key);
    if (request === undefined) {
      request = this.cache.request(this.sourceOf(key));
      this.variants.set(key, request);
    }
    return request.program;
  }
}
