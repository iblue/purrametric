// One instance of the WebAssembly module of the earlier application's kernel, and its ABI. The module exports
//
//   memory                        the linear memory
//   fw_alloc(len: u32) -> u32     space for a request of `len` bytes
//   fw_request(ptr, len) -> u32   runs the request `{"id", "msg"}` (JSON, UTF-8) at `ptr`, returns the length of the reply
//   fw_reply() -> u32             the address of the reply, valid until the next request
//   fw_commit() -> u32            the address of the commit the kernel was built from, UTF-8
//   fw_commit_len() -> u32        its length
//
// and imports `env.fw_now()` (a monotonic clock in ms), `env.fw_unix_ms()` (ms since 1970) and
// `env.fw_panic(ptr, len)`, called with the message of a panic before the module traps. The reply is an envelope: the
// length of its header as a little-endian u32, then the header, the JSON `{"ok": true, "result": …}` or
// `{"ok": false, "error": "…"}`, then buffers this client does not read.

/** The exports the earlier kernel's module must have. */
export interface EarlierExports {
  readonly memory: WebAssembly.Memory;
  readonly fw_alloc: (len: number) => number;
  readonly fw_request: (ptr: number, len: number) => number;
  readonly fw_reply: () => number;
  readonly fw_commit: () => number;
  readonly fw_commit_len: () => number;
}

/** The names of the exported functions of the ABI. */
type ExportedFunction = Exclude<keyof EarlierExports, 'memory'>;

/** The bytes of the length that begins a reply's envelope. */
const HEADER_LENGTH_BYTES = 4;

/** The id of the one request an instance answers: the earlier kernel echoes none, any number does. */
const REQUEST_ID = 1;

/** Thrown when the module does not have the earlier kernel's ABI. */
export class EarlierAbiError extends Error {
  override readonly name = 'EarlierAbiError';
}

/**
 * Thrown when the instance died during a request (a panic of the earlier kernel or another trap).
 *
 * Invariant: `detail` is the panic's message or the trap's description, for developers only.
 */
export class EarlierDied extends Error {
  override readonly name = 'EarlierDied';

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

/** What the earlier kernel answers a message with: its result, or its error, a text for developers. */
export type EarlierAnswer =
  { readonly ok: true; readonly result: unknown } | { readonly ok: false; readonly error: string };

/** The clock the module asks its host for. */
export interface EarlierClock {
  /** A monotonic time in milliseconds. */
  now(): number;
  /** The milliseconds since 1970. */
  unixMs(): number;
}

/**
 * The earlier kernel's ABI on one instance of its module.
 *
 * Invariant: `#dead` is set once a call trapped; afterwards every request throws `EarlierDied`.
 */
export class EarlierInstance {
  readonly #exports: EarlierExports;
  readonly #panic: () => string | null;
  #dead: string | null = null;

  /**
   * Wraps the exports of an instance.
   *
   * # Preconditions
   * `panic` gives the message the instance last passed to its import `env.fw_panic`, none before the first.
   */
  constructor(exports: EarlierExports, panic: () => string | null) {
    this.#exports = exports;
    this.#panic = panic;
  }

  /**
   * Compiles and instantiates the module from its bytes.
   *
   * # Errors
   * Throws `EarlierAbiError` if the module lacks an export of the ABI, and WebAssembly's own errors if the bytes are
   * not a valid module.
   */
  static async instantiate(bytes: ArrayBuffer, clock: EarlierClock): Promise<EarlierInstance> {
    let memory: WebAssembly.Memory | null = null;
    let panic: string | null = null;
    const { instance } = await WebAssembly.instantiate(bytes, {
      env: {
        fw_now: () => clock.now(),
        fw_unix_ms: () => clock.unixMs(),
        fw_panic: (ptr: number, len: number) => {
          panic = memory ? decodeUtf8(memory, ptr, len) : 'panic before the memory was known';
        },
      },
    });
    const exports = earlierExports(instance.exports);
    memory = exports.memory;
    return new EarlierInstance(exports, () => panic);
  }

  /** The commit the earlier kernel was built from. */
  get commit(): string {
    return decodeUtf8(this.#exports.memory, this.#exports.fw_commit(), this.#exports.fw_commit_len());
  }

  /**
   * Runs one message of the earlier kernel's service and returns its answer.
   *
   * # Errors
   * Throws `EarlierDied` if the module traps (after a panic or otherwise) and on every call after that, and
   * `EarlierAbiError` for a reply that is no envelope of the earlier kernel.
   *
   * # Cost
   * The message is encoded and copied into the module's memory, the header of the reply decoded out of it.
   */
  request(message: Readonly<Record<string, unknown>>): EarlierAnswer {
    if (this.#dead !== null) {
      throw new EarlierDied(this.#dead);
    }
    const exports = this.#exports;
    const bytes = new TextEncoder().encode(JSON.stringify({ id: REQUEST_ID, msg: message }));
    let header: string;
    try {
      const ptr = exports.fw_alloc(bytes.length);
      new Uint8Array(exports.memory.buffer, ptr, bytes.length).set(bytes);
      const length = exports.fw_request(ptr, bytes.length);
      const reply = exports.fw_reply();
      if (length < HEADER_LENGTH_BYTES) {
        throw new EarlierAbiError('the reply is shorter than the length of its header');
      }
      const headerLength = new DataView(exports.memory.buffer, reply, HEADER_LENGTH_BYTES).getUint32(0, true);
      if (headerLength > length - HEADER_LENGTH_BYTES) {
        throw new EarlierAbiError('the header of the reply is longer than the reply');
      }
      header = decodeUtf8(exports.memory, reply + HEADER_LENGTH_BYTES, headerLength);
    } catch (error) {
      if (error instanceof EarlierAbiError) {
        throw error;
      }
      this.#dead = this.#panic() ?? String(error);
      throw new EarlierDied(this.#dead);
    }
    return earlierAnswer(header);
  }
}

/**
 * Checks the exports of an instance against the ABI.
 *
 * # Errors
 * Throws `EarlierAbiError` naming the first missing or mistyped export.
 */
export function earlierExports(exports: WebAssembly.Exports): EarlierExports {
  const memory = exports['memory'];
  if (!(memory instanceof WebAssembly.Memory)) {
    throw new EarlierAbiError('the module exports no memory');
  }
  return {
    memory,
    fw_alloc: exportedFunction(exports, 'fw_alloc'),
    fw_request: exportedFunction(exports, 'fw_request'),
    fw_reply: exportedFunction(exports, 'fw_reply'),
    fw_commit: exportedFunction(exports, 'fw_commit'),
    fw_commit_len: exportedFunction(exports, 'fw_commit_len'),
  };
}

/** An exported function of the ABI. Throws `EarlierAbiError` if the module lacks it. */
function exportedFunction(exports: WebAssembly.Exports, name: ExportedFunction): (...args: number[]) => number {
  const value = exports[name];
  if (typeof value !== 'function') {
    throw new EarlierAbiError(`the module does not export the function ${name}`);
  }
  // A function export of a WebAssembly instance takes and returns numbers (all parameters and results of the ABI are
  // u32); the ABI fixes their meaning.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return value as (...args: number[]) => number;
}

/**
 * The answer the header of a reply holds.
 *
 * # Errors
 * Throws `EarlierAbiError` for a header that is no JSON object with `ok` and its result or error.
 */
export function earlierAnswer(header: string): EarlierAnswer {
  let parsed: unknown;
  try {
    parsed = JSON.parse(header);
  } catch {
    throw new EarlierAbiError('the header of the reply is no JSON');
  }
  if (typeof parsed !== 'object' || parsed === null) {
    throw new EarlierAbiError('the header of the reply is no object');
  }
  const fields: { ok?: unknown; result?: unknown; error?: unknown } = parsed;
  if (fields.ok === true) {
    return { ok: true, result: fields.result };
  }
  if (fields.ok === false && typeof fields.error === 'string') {
    return { ok: false, error: fields.error };
  }
  throw new EarlierAbiError('the header of the reply says neither a result nor an error');
}

/** The UTF-8 text at an address of a memory. */
function decodeUtf8(memory: WebAssembly.Memory, ptr: number, len: number): string {
  return new TextDecoder().decode(new Uint8Array(memory.buffer, ptr, len));
}
