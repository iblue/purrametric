// A WebGL2 context for the tests of the renderer: it records the calls made of it and answers the queries a frame
// makes, without a GPU. Only test files import this module.

/** A shader object of the fake context, with its source. */
interface FakeShader {
  readonly kind: 'shader';
  source: string;
}

/** A program object of the fake context, with its shaders. */
interface FakeProgram {
  readonly kind: 'program';
  readonly shaders: FakeShader[];
}

/** A fence of the fake context. */
interface FakeFence {
  signaled: boolean;
}

/** How the fake context answers the queries of the programs. */
export interface FakeGlOptions {
  /** Whether the context has `KHR_parallel_shader_compile`. */
  readonly parallel: boolean;
  /** Whether the program with this fragment source is done, when its completion status is asked for. */
  readonly complete: (fragment: string) => boolean;
  /** Whether the program with this fragment source links, when its link status is asked for. */
  readonly links?: (fragment: string) => boolean;
}

/** A draw call of the fake context. */
export interface FakeDraw {
  /** The fragment source of the program that was current; empty without one. */
  readonly fragment: string;
  /** The width and height of the viewport set last; none before the first `viewport`. */
  readonly viewport: readonly [number, number] | null;
  /** The number of vertices drawn, or of instances for an instanced draw. */
  readonly count: number;
}

/** A write into a buffer or a texture of the fake context. */
export interface FakeUpload {
  /** The method that wrote: `bufferData` (new storage), `bufferSubData`, `copyBufferSubData`, `texSubImage2D`. */
  readonly method: 'bufferData' | 'bufferSubData' | 'copyBufferSubData' | 'texSubImage2D';
  /** The first byte written (for a texture: the first row). */
  readonly offset: number;
  /** The number of bytes written (for a texture: the number of rows). */
  readonly size: number;
}

/** A vector or an array of vectors given to a uniform of the fake context. */
export interface FakeUniform {
  /** The fragment source of the program that was current. */
  readonly fragment: string;
  readonly name: string;
  readonly values: readonly number[];
}

/** The storage of a renderbuffer made in the fake context. */
export interface FakeRenderbufferStorage {
  /** The samples per pixel asked for; 0 for one sample. */
  readonly samples: number;
  readonly width: number;
  readonly height: number;
}

/** The fake context and what it recorded. */
export interface FakeGl {
  readonly gl: WebGL2RenderingContext;
  /** The names of the methods called, in order. */
  readonly calls: string[];
  /** The fragment sources of the programs made current with `useProgram`, in order. */
  readonly used: string[];
  /** Every draw call in order: the fragment source of the current program and the size of the viewport then. */
  readonly drawn: FakeDraw[];
  /** Every write into a buffer or texture in order: what it wrote and where. */
  readonly uploads: FakeUpload[];
  /** Every storage given to a renderbuffer (`renderbufferStorageMultisample`), in order. */
  readonly renderbuffers: FakeRenderbufferStorage[];
  /** Every colour given to `clearColor`, in order. */
  readonly clearColors: (readonly [number, number, number, number])[];
  /** Every value given to a uniform with `uniform3fv` or `uniform4fv`, in order. */
  readonly uniforms: FakeUniform[];
  /** The answers to the queries; may be replaced between frames. */
  options: FakeGlOptions;
  /** Whether the fences made from now on stay unsignaled, as of a GPU that has not finished, until `finishFences`. */
  holdFences: boolean;
  /** Signals every fence made so far: the GPU has finished what it was given. */
  finishFences(): void;
}

/** The samples per pixel the fake context offers at most (`MAX_SAMPLES`): the least WebGL2 guarantees. */
export const FAKE_MAX_SAMPLES = 4;

/** The fragment source of a fake program: that of its second shader. */
function fragmentOf(program: FakeProgram): string {
  return program.shaders[1]?.source ?? '';
}

/**
 * A fake WebGL2 context. Constants (upper-case names) are distinct numbers; `create…` methods return fresh objects;
 * queries of programs answer as `options` says, shaders always compile, framebuffers are complete, fences have passed,
 * `MAX_SAMPLES` is `FAKE_MAX_SAMPLES` (every other parameter none); every other method does nothing.
 */
export function fakeGl(options: FakeGlOptions): FakeGl {
  const constants = new Map<string, number>();
  const constant = (name: string): number => {
    let value = constants.get(name);
    if (value === undefined) {
      value = constants.size + 1;
      constants.set(name, value);
    }
    return value;
  };
  const parallel = { COMPLETION_STATUS_KHR: constant('COMPLETION_STATUS_KHR') };
  const fences: FakeFence[] = [];
  const fake: Omit<FakeGl, 'gl'> = {
    calls: [],
    used: [],
    drawn: [],
    uploads: [],
    renderbuffers: [],
    clearColors: [],
    uniforms: [],
    options,
    holdFences: false,
    finishFences: () => {
      for (const fence of fences) {
        fence.signaled = true;
      }
    },
  };
  let current = '';
  let viewport: readonly [number, number] | null = null;
  const draw = (count: number): void => {
    fake.drawn.push({ fragment: current, viewport, count });
  };
  const setUniform = (location: { readonly name: string }, values: ArrayLike<number>): void => {
    fake.uniforms.push({ fragment: current, name: location.name, values: Array.from(values) });
  };
  const methods: Record<string, (...args: never[]) => unknown> = {
    getExtension: (name: string) => {
      if (name === 'KHR_parallel_shader_compile') {
        return fake.options.parallel ? parallel : null;
      }
      return {};
    },
    createShader: (): FakeShader => ({ kind: 'shader', source: '' }),
    shaderSource: (shader: FakeShader, source: string) => {
      shader.source = source;
    },
    createProgram: (): FakeProgram => ({ kind: 'program', shaders: [] }),
    attachShader: (program: FakeProgram, shader: FakeShader) => {
      program.shaders.push(shader);
    },
    getProgramParameter: (program: FakeProgram, parameter: number) => {
      if (parameter === parallel.COMPLETION_STATUS_KHR) {
        return fake.options.complete(fragmentOf(program));
      }
      if (parameter === constant('LINK_STATUS')) {
        return fake.options.links?.(fragmentOf(program)) ?? true;
      }
      return 0;
    },
    getShaderParameter: () => true,
    getProgramInfoLog: () => 'link log',
    getShaderInfoLog: () => '',
    getUniformLocation: (_program: FakeProgram, name: string) => ({ name }),
    uniform3fv: setUniform,
    uniform4fv: setUniform,
    useProgram: (program: FakeProgram | null) => {
      current = program === null ? '' : fragmentOf(program);
      if (program !== null) {
        fake.used.push(current);
      }
    },
    viewport: (_x: number, _y: number, width: number, height: number) => {
      viewport = [width, height];
    },
    bufferData: (_target: number, data: number | ArrayBufferView) => {
      fake.uploads.push({ method: 'bufferData', offset: 0, size: typeof data === 'number' ? data : data.byteLength });
    },
    bufferSubData: (_target: number, offset: number, data: ArrayBufferView) => {
      fake.uploads.push({ method: 'bufferSubData', offset, size: data.byteLength });
    },
    copyBufferSubData: (_read: number, _write: number, _from: number, to: number, size: number) => {
      fake.uploads.push({ method: 'copyBufferSubData', offset: to, size });
    },
    texSubImage2D: (_target: number, _level: number, _x: number, row: number, _width: number, rows: number) => {
      fake.uploads.push({ method: 'texSubImage2D', offset: row, size: rows });
    },
    drawArrays: (_mode: number, _first: number, count: number) => {
      draw(count);
    },
    drawElements: (_mode: number, count: number) => {
      draw(count);
    },
    drawArraysInstanced: (_mode: number, _first: number, _count: number, instances: number) => {
      draw(instances);
    },
    drawElementsInstanced: (_mode: number, _count: number, _type: number, _offset: number, instances: number) => {
      draw(instances);
    },
    checkFramebufferStatus: () => constant('FRAMEBUFFER_COMPLETE'),
    renderbufferStorageMultisample: (
      _target: number,
      samples: number,
      _format: number,
      width: number,
      height: number,
    ) => {
      fake.renderbuffers.push({ samples, width, height });
    },
    clearColor: (red: number, green: number, blue: number, alpha: number) => {
      fake.clearColors.push([red, green, blue, alpha]);
    },
    getParameter: (name: number) => (name === constant('MAX_SAMPLES') ? FAKE_MAX_SAMPLES : null),
    // The GPU of the fake is done at once, unless `holdFences` is set: then a fence passes at `finishFences`.
    fenceSync: (): FakeFence => {
      const fence = { signaled: !fake.holdFences };
      fences.push(fence);
      return fence;
    },
    getSyncParameter: (fence: FakeFence) => constant(fence.signaled ? 'SIGNALED' : 'UNSIGNALED'),
  };
  const gl = new Proxy(
    {},
    {
      get: (_target, key) => {
        if (typeof key !== 'string') {
          return undefined;
        }
        if (/^[A-Z0-9_]+$/.test(key)) {
          return constant(key);
        }
        return (...args: never[]) => {
          fake.calls.push(key);
          const method = methods[key];
          if (method !== undefined) {
            return method(...args);
          }
          return key.startsWith('create') ? {} : undefined;
        };
      },
    },
  );
  // The proxy answers every member of the interface: constants with numbers, methods with functions.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return Object.assign(fake, { gl: gl as WebGL2RenderingContext });
}
