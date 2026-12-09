// Bytes in the JSON of a request: a string in Base64 (RFC 4648, section 4), as the kernel reads it.

/**
 * The bytes as a string in Base64, with padding.
 *
 * # Cost
 * O(bytes), in the engine's own encoder, without a string of the bytes beside the result.
 */
export function encodeBase64(bytes: Uint8Array): string {
  return bytes.toBase64();
}
