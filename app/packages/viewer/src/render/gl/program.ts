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

/**
 * What looking at a request in a frame found: it is still being compiled, or a frame fell back from it and it is now
 * linked (`delivered`: that frame can be drawn better), or nothing a frame waits for happened (`settled`).
 */
export type Resolution = 'compiling' | 'delivered' | 'settled';

/** What the cache keeps of every request, whatever its uniforms. */
interface Resolvable {
  /** Looks at the request in frame `frame` and tells what it found. */
  resolve(frame: number): Resolution;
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
  /** Whether a frame asked for the program while it was being compiled, and so fell back from it. */
  private wanted = false;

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

  /**
   * The linked program, or none while it is being compiled (or after it was released). Asking while it is being
   * compiled makes the request `wanted`: its delivery is reported to [`ProgramCache.poll`].
   */
  get program(): Program<U> | null {
    if (this.linked === null) {
      this.wanted = true;
    }
    return this.linked;
  }

  /**
   * Asks whether the program is done, never in the frame of the request: with `KHR_parallel_shader_compile` by its
   * completion status, which does not wait; without it only from [`DEFERRED_FRAMES`] frames after the request on. Once
   * it is done, its link status and the locations of its uniforms are read. Tells whether it is still being compiled,
   * or was delivered to a frame that asked for it.
   *
   * # Errors
   * Throws `ViewerBug` when a shader does not compile or the program does not link: the sources are part of the viewer.
   */
  resolve(frame: number): Resolution {
    if (this.linked !== null || this.released) {
      return 'settled';
    }
    const gl = this.gl;
    if (frame - this.requested < DEFERRED_FRAMES) {
      return 'compiling';
    }
    if (this.parallel !== null && gl.getProgramParameter(this.handle, this.parallel.COMPLETION_STATUS_KHR) !== true) {
      return 'compiling';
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
    return this.wanted ? 'delivered' : 'settled';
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
   * programs. Returns whether a program became ready that an earlier frame asked for while it was being compiled (and
   * fell back from): only then does the frame already drawn differ from what a draw would show now.
   *
   * # Errors
   * Throws `ViewerBug` when a program does not compile or link.
   *
   * # Cost
   * One status query per request still being compiled; with `KHR_parallel_shader_compile` none of them waits.
   */
  poll(): boolean {
    let compiling = false;
    let delivered = false;
    for (const request of this.requests) {
      switch (request.resolve(this.frame)) {
        case 'compiling':
          compiling = true;
          break;
        case 'delivered':
          delivered = true;
          break;
        case 'settled':
          break;
      }
    }
    this.compiling = compiling;
    this.frame++;
    return delivered;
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

  /** Releases every variant requested; a variant asked for again is requested anew. */
  dispose(): void {
    for (const request of this.variants.values()) {
      this.cache.release(request);
    }
    this.variants.clear();
  }
}
