// Bytes in the JSON of a request: a string in Base64 (RFC 4648, section 4), as the kernel reads it.

/** How many bytes are turned into characters at a time: an engine takes only so many arguments of a call. */
const CHUNK = 0x8000;

/**
 * The bytes as a string in Base64.
 *
 * # Cost
 * O(bytes), with a string of the bytes beside the result.
 */
export function encodeBase64(bytes: Uint8Array): string {
  let characters = '';
  for (let at = 0; at < bytes.length; at += CHUNK) {
    characters += String.fromCharCode(...bytes.subarray(at, at + CHUNK));
  }
  return btoa(characters);
}
