// The binary envelope of a reply (see the Rust crate pm-protocol, module envelope): a u32 length, a JSON header, and
// buffers aligned to BUFFER_ALIGNMENT. Buffer references in the header become typed array views on the received
// bytes, without copying.
import type { F32Buffer, U32Buffer } from './generated';

/** Alignment of every buffer in bytes, as in the kernel. */
export const BUFFER_ALIGNMENT = 8;

/** Size in bytes of the length that precedes the header. */
const HEADER_LENGTH_SIZE = 4;

/** A protocol type with every buffer reference replaced by the typed array it refers to. */
export type Revived<T> = T extends F32Buffer
  ? Float32Array<ArrayBuffer>
  : T extends U32Buffer
    ? Uint32Array<ArrayBuffer>
    : T extends object
      ? { readonly [K in keyof T]: Revived<T[K]> }
      : T;

/** Thrown when bytes are not a valid envelope: a bug on one of the two sides, never a state of the model. */
export class EnvelopeError extends Error {
  override readonly name = 'EnvelopeError';
}

/**
 * Decodes an envelope into its header, with every buffer reference turned into a view on `bytes`.
 *
 * The type parameter is the header's protocol type; the kernel guarantees that the header has it.
 */
export function decodeEnvelope<T>(bytes: ArrayBuffer): Revived<T> {
  if (bytes.byteLength < HEADER_LENGTH_SIZE) {
    throw new EnvelopeError(`envelope of ${bytes.byteLength} bytes has no header length`);
  }
  const headerLength = new DataView(bytes).getUint32(0, true);
  const headerEnd = HEADER_LENGTH_SIZE + headerLength;
  if (headerEnd > bytes.byteLength) {
    throw new EnvelopeError(`header of ${headerLength} bytes exceeds the envelope of ${bytes.byteLength} bytes`);
  }
  const header: unknown = JSON.parse(new TextDecoder().decode(new Uint8Array(bytes, HEADER_LENGTH_SIZE, headerLength)));
  const base = Math.ceil(headerEnd / BUFFER_ALIGNMENT) * BUFFER_ALIGNMENT;
  // The one trust boundary of the protocol: the kernel serializes the header from the same Rust types the TypeScript
  // types are generated from, so the parsed JSON has type T. Validating the whole header at runtime would repeat the
  // generated types as a second schema.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return revive(header, bytes, base) as Revived<T>;
}

/** Replaces buffer references in a parsed header by views on `bytes`, whose buffers start at `base`. */
function revive(value: unknown, bytes: ArrayBuffer, base: number): unknown {
  if (Array.isArray(value)) {
    return value.map((item) => revive(item, bytes, base));
  }
  if (value === null || typeof value !== 'object') {
    return value;
  }
  if (isBufferReference(value)) {
    return view(value, bytes, base);
  }
  return Object.fromEntries(Object.entries(value).map(([key, item]) => [key, revive(item, bytes, base)]));
}

/** Whether a parsed JSON object is a buffer reference, as the kernel writes it. */
function isBufferReference(value: object): value is F32Buffer | U32Buffer {
  if (!('$buffer' in value) || !('offset' in value) || !('len' in value)) {
    return false;
  }
  return (
    (value.$buffer === 'f32' || value.$buffer === 'u32') &&
    Number.isInteger(value.offset) &&
    Number.isInteger(value.len)
  );
}

/** The typed array a buffer reference refers to. */
function view(buffer: F32Buffer | U32Buffer, bytes: ArrayBuffer, base: number): Float32Array | Uint32Array {
  const offset = base + buffer.offset;
  const elementSize = buffer.$buffer === 'f32' ? Float32Array.BYTES_PER_ELEMENT : Uint32Array.BYTES_PER_ELEMENT;
  if (offset % BUFFER_ALIGNMENT !== 0 || offset + buffer.len * elementSize > bytes.byteLength) {
    throw new EnvelopeError(`buffer at ${buffer.offset} with ${buffer.len} elements lies outside the envelope`);
  }
  return buffer.$buffer === 'f32'
    ? new Float32Array(bytes, offset, buffer.len)
    : new Uint32Array(bytes, offset, buffer.len);
}
