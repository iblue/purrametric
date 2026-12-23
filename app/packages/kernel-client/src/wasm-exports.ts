// What crosses the boundary of a WebAssembly module whose ABI speaks in u32: its exported functions and the texts in
// its memory. JavaScript receives an i32 as a signed number, so an address at or above 2 GiB arrives negative; here it
// becomes the address it stands for.

/**
 * The u32 a WebAssembly module means with an i32 that arrived in JavaScript.
 *
 * # Preconditions
 * `value` is an integer in the range of an i32 or of a u32; a value that is already unsigned stays as it is.
 */
export function unsigned(value: number): number {
  return value >>> 0;
}

/**
 * An exported function whose result is a u32, or null if the module exports no function `name`.
 *
 * # Preconditions
 * The ABI of the module gives the function u32 parameters and one u32 result.
 */
export function unsignedFunction(exports: WebAssembly.Exports, name: string): ((...args: number[]) => number) | null {
  const value = exports[name];
  if (typeof value !== 'function') {
    return null;
  }
  // A function export of a WebAssembly instance takes and returns numbers; the ABI fixes their meaning. A u32 argument
  // needs no conversion: WebAssembly takes a number modulo 2³².
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  const call = value as (...args: number[]) => number;
  return (...args) => unsigned(call(...args));
}

/**
 * The UTF-8 text of `len` bytes at the address `ptr` of a memory, both as the module passed them.
 *
 * # Preconditions
 * The bytes lie within the memory.
 *
 * # Cost
 * O(len).
 */
export function decodeUtf8(memory: WebAssembly.Memory, ptr: number, len: number): string {
  return new TextDecoder().decode(new Uint8Array(memory.buffer, unsigned(ptr), unsigned(len)));
}
