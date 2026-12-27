// The binary envelope of a reply (see the Rust crate pm-protocol, module envelope): a u32 length, a JSON header, and
// buffers aligned to BUFFER_ALIGNMENT. Buffer references in the header become typed array views on the received
// bytes, without copying.
import type { F32Buffer, F64Buffer, U8Buffer, U32Buffer } from './generated';

/** Alignment of every buffer in bytes, as in the kernel. */
export const BUFFER_ALIGNMENT = 8;

/** Size in bytes of the length that precedes the header. */
const HEADER_LENGTH_SIZE = 4;

/** A protocol type with every buffer reference replaced by the typed array it refers to. */
export type Revived<T> = T extends F32Buffer
  ? Float32Array<ArrayBuffer>
  : T extends F64Buffer
    ? Float64Array<ArrayBuffer>
    : T extends U32Buffer
      ? Uint32Array<ArrayBuffer>
      : T extends U8Buffer
        ? Uint8Array<ArrayBuffer>
        : T extends object
          ? { readonly [K in keyof T]: Revived<T[K]> }
          : T;

/** A buffer reference of the header, of any element type. */
type BufferReference = F32Buffer | F64Buffer | U32Buffer | U8Buffer;

/** The size in bytes of an element of a buffer of each type. */
const ELEMENT_SIZE: Readonly<Record<BufferReference['$buffer'], number>> = {
  f32: Float32Array.BYTES_PER_ELEMENT,
  f64: Float64Array.BYTES_PER_ELEMENT,
  u32: Uint32Array.BYTES_PER_ELEMENT,
  u8: Uint8Array.BYTES_PER_ELEMENT,
};

/** Thrown when bytes are not a valid envelope: a bug on one of the two sides, never a state of the model. */
export class EnvelopeError extends Error {
  override readonly name = 'EnvelopeError';
}

/**
 * Encodes a header and its buffers as the kernel does: header length, JSON header, padding to `BUFFER_ALIGNMENT`,
 * buffers. The inverse of `decodeEnvelope`; the UI only receives envelopes, so the test doubles of the kernel write
 * theirs with it.
 *
 * # Preconditions
 * Buffer references in `header` have offsets relative to the start of `buffers`, each a multiple of
 * `BUFFER_ALIGNMENT`.
 *
 * # Cost
 * O(header + buffers); one allocation of the envelope.
 */
export function encodeEnvelope(header: object, buffers: Uint8Array = new Uint8Array(0)): ArrayBuffer {
  const json = new TextEncoder().encode(JSON.stringify(header));
  const base = alignedBase(HEADER_LENGTH_SIZE + json.length);
  const bytes = new Uint8Array(base + buffers.length);
  new DataView(bytes.buffer).setUint32(0, json.length, true);
  bytes.set(json, HEADER_LENGTH_SIZE);
  bytes.set(buffers, base);
  return bytes.buffer;
}

/** Where the buffers of an envelope start: the end of its header, rounded up to `BUFFER_ALIGNMENT`. */
function alignedBase(headerEnd: number): number {
  return Math.ceil(headerEnd / BUFFER_ALIGNMENT) * BUFFER_ALIGNMENT;
}

/**
 * Decodes an envelope into its header, with every buffer reference turned into a view on `bytes`.
 *
 * The type parameter is the header's protocol type; the kernel guarantees that the header has it.
 *
 * # Errors
 * Throws `EnvelopeError` when the bytes are no valid envelope.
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
  const base = alignedBase(headerEnd);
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
function isBufferReference(value: object): value is BufferReference {
  if (!('$buffer' in value) || !('offset' in value) || !('len' in value)) {
    return false;
  }
  return (
    typeof value.$buffer === 'string' &&
    Object.hasOwn(ELEMENT_SIZE, value.$buffer) &&
    Number.isInteger(value.offset) &&
    Number.isInteger(value.len)
  );
}

/** The typed array a buffer reference refers to. */
function view(
  buffer: BufferReference,
  bytes: ArrayBuffer,
  base: number,
): Float32Array | Float64Array | Uint32Array | Uint8Array {
  const offset = base + buffer.offset;
  if (offset % BUFFER_ALIGNMENT !== 0 || offset + buffer.len * ELEMENT_SIZE[buffer.$buffer] > bytes.byteLength) {
    throw new EnvelopeError(`buffer at ${buffer.offset} with ${buffer.len} elements lies outside the envelope`);
  }
  switch (buffer.$buffer) {
    case 'f32':
      return new Float32Array(bytes, offset, buffer.len);
    case 'f64':
      return new Float64Array(bytes, offset, buffer.len);
    case 'u32':
      return new Uint32Array(bytes, offset, buffer.len);
    case 'u8':
      return new Uint8Array(bytes, offset, buffer.len);
  }
}
