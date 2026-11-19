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
  /** The answers to the queries; may be replaced between frames. */
  options: FakeGlOptions;
}

/** The fragment source of a fake program: that of its second shader. */
function fragmentOf(program: FakeProgram): string {
  return program.shaders[1]?.source ?? '';
}

/**
 * A fake WebGL2 context. Constants (upper-case names) are distinct numbers; `create…` methods return fresh objects;
 * queries of programs answer as `options` says, shaders always compile, framebuffers are complete, fences have passed;
 * every other method does nothing.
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
  const fake: Omit<FakeGl, 'gl'> = { calls: [], used: [], drawn: [], options };
  let current = '';
  let viewport: readonly [number, number] | null = null;
  const draw = (): void => {
    fake.drawn.push({ fragment: current, viewport });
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
    getUniformLocation: () => ({}),
    useProgram: (program: FakeProgram | null) => {
      current = program === null ? '' : fragmentOf(program);
      if (program !== null) {
        fake.used.push(current);
      }
    },
    viewport: (_x: number, _y: number, width: number, height: number) => {
      viewport = [width, height];
    },
    drawArrays: draw,
    drawElements: draw,
    drawArraysInstanced: draw,
    drawElementsInstanced: draw,
    checkFramebufferStatus: () => constant('FRAMEBUFFER_COMPLETE'),
    // The GPU of the fake is done at once: every fence has passed when it is asked.
    fenceSync: () => ({}),
    getSyncParameter: () => constant('SIGNALED'),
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
