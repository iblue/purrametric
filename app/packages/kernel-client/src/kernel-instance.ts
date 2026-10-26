// One instance of the kernel's WebAssembly module and its ABI. One instance is one session: it holds the part from the
// first request to its end. The module exports
//
//   memory                       the linear memory
//   pm_alloc(len: u32) -> u32    space for a request of `len` bytes
//   pm_request(ptr, len) -> u32  processes the request at `ptr` and returns the length of the reply
//   pm_reply() -> u32            the address of the reply
//   pm_build() -> u32            the address of the build version, UTF-8
//   pm_build_len() -> u32        its length
//
// and imports `env.pm_panic(ptr, len)`, called with the panic's message before the module traps. After a trap the
// instance is dead.

/** The exports the kernel's module must have. */
export interface KernelExports {
  readonly memory: WebAssembly.Memory;
  readonly pm_alloc: (len: number) => number;
  readonly pm_request: (ptr: number, len: number) => number;
  readonly pm_reply: () => number;
  readonly pm_build: () => number;
  readonly pm_build_len: () => number;
}

/** The names of the exported functions of the ABI. */
type ExportedFunction = Exclude<keyof KernelExports, 'memory'>;

/** Thrown when the module does not have the kernel's ABI: a mismatch of the module and the UI, never a model state. */
export class KernelAbiError extends Error {
  override readonly name = 'KernelAbiError';
}

/**
 * Thrown when the instance died during a request (a panic of the kernel or another trap).
 *
 * Invariant: `detail` is the panic's message or the trap's description, for developers only.
 */
export class KernelDied extends Error {
  override readonly name = 'KernelDied';

  /**
   * Creates the error.
   *
   * # Preconditions
   * None.
   */
  constructor(readonly detail: string) {
    super(detail);
  }
}

/** Receives the message of a panic from the module's import, before the module traps. */
export class PanicRecorder {
  #message: string | null = null;
  #memory: WebAssembly.Memory | null = null;

  /** The message of the last panic, if there was one. */
  get message(): string | null {
    return this.#message;
  }

  /**
   * Connects the recorder to the instance's memory, from which it reads the message.
   *
   * # Preconditions
   * Called once, right after instantiation.
   */
  attach(memory: WebAssembly.Memory): void {
    this.#memory = memory;
  }

  /**
   * Records the message of a panic: the UTF-8 text at `ptr` in the memory. The module's import `env.pm_panic`.
   *
   * # Preconditions
   * `ptr` and `len` lie within the attached memory.
   */
  record(ptr: number, len: number): void {
    this.#message = this.#memory ? decodeUtf8(this.#memory, ptr, len) : 'panic before the memory was attached';
  }

  /** The import object the module is instantiated with. */
  imports(): WebAssembly.Imports {
    return { env: { pm_panic: (ptr: number, len: number) => this.record(ptr, len) } };
  }
}

/**
 * The kernel's ABI on one instance of its module.
 *
 * Invariant: `#dead` is set once a call trapped; afterwards every request throws `KernelDied`.
 */
export class KernelInstance {
  readonly #exports: KernelExports;
  readonly #panics: PanicRecorder;
  #dead: string | null = null;

  /**
   * Wraps the exports of an instance.
   *
   * # Preconditions
   * `panics` is the recorder whose imports the instance was created with, attached to `exports.memory`.
   */
  constructor(exports: KernelExports, panics: PanicRecorder) {
    this.#exports = exports;
    this.#panics = panics;
  }

  /**
   * Compiles and instantiates the module from its bytes.
   *
   * # Errors
   * Throws `KernelAbiError` if the module lacks an export of the ABI, and WebAssembly's own errors if the bytes are
   * not a valid module.
   */
  static async instantiate(bytes: ArrayBuffer): Promise<KernelInstance> {
    const panics = new PanicRecorder();
    const { instance } = await WebAssembly.instantiate(bytes, panics.imports());
    const exports = kernelExports(instance.exports);
    panics.attach(exports.memory);
    return new KernelInstance(exports, panics);
  }

  /** The version of the kernel's build, e.g. its commit. */
  get build(): string {
    return decodeUtf8(this.#exports.memory, this.#exports.pm_build(), this.#exports.pm_build_len());
  }

  /**
   * Processes one request and returns a copy of the reply's envelope.
   *
   * # Errors
   * Throws `KernelDied` if the module traps (after a panic or otherwise), and on every call after that.
   *
   * # Cost
   * Two copies of the bytes: the request into the module's memory, the reply out of it (the reply must outlive the
   * next request, which overwrites it).
   */
  request(bytes: Uint8Array): ArrayBuffer {
    if (this.#dead !== null) {
      throw new KernelDied(this.#dead);
    }
    try {
      const exports = this.#exports;
      const ptr = exports.pm_alloc(bytes.length);
      new Uint8Array(exports.memory.buffer, ptr, bytes.length).set(bytes);
      const length = exports.pm_request(ptr, bytes.length);
      const reply = exports.pm_reply();
      return exports.memory.buffer.slice(reply, reply + length);
    } catch (error) {
      this.#dead = this.#panics.message ?? String(error);
      throw new KernelDied(this.#dead);
    }
  }
}

/**
 * Checks the exports of an instance against the ABI.
 *
 * # Errors
 * Throws `KernelAbiError` naming the first missing or mistyped export.
 */
export function kernelExports(exports: WebAssembly.Exports): KernelExports {
  const memory = exports['memory'];
  if (!(memory instanceof WebAssembly.Memory)) {
    throw new KernelAbiError('the module exports no memory');
  }
  return {
    memory,
    pm_alloc: exportedFunction(exports, 'pm_alloc'),
    pm_request: exportedFunction(exports, 'pm_request'),
    pm_reply: exportedFunction(exports, 'pm_reply'),
    pm_build: exportedFunction(exports, 'pm_build'),
    pm_build_len: exportedFunction(exports, 'pm_build_len'),
  };
}

/** An exported function of the ABI. Throws `KernelAbiError` if the module lacks it. */
function exportedFunction(exports: WebAssembly.Exports, name: ExportedFunction): (...args: number[]) => number {
  const value = exports[name];
  if (typeof value !== 'function') {
    throw new KernelAbiError(`the module does not export the function ${name}`);
  }
  // A function export of a WebAssembly instance takes and returns numbers (all parameters and results of the ABI are
  // u32); the ABI fixes their meaning.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return value as (...args: number[]) => number;
}

/** The UTF-8 text at an address of a memory. */
function decodeUtf8(memory: WebAssembly.Memory, ptr: number, len: number): string {
  return new TextDecoder().decode(new Uint8Array(memory.buffer, ptr, len));
}
