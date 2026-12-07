// Cages as the kernel's views send them, and a writer that puts a reply into the bytes of an envelope, for the tests of
// the store.
import { BUFFER_ALIGNMENT, type ReplyBody, type Revived, type SubdView } from '@purrametric/protocol';
import { subdView } from '@purrametric/protocol/testing';

/** A point of a fixture cage. */
export type Point = readonly [number, number, number];

/**
 * The view that opens a cage of quads and triangles: the vertices at `points` with the numbers 1, 2, …, the faces as
 * lists of those numbers, and an edge for every pair of consecutive corners of a face (numbered in the order they first
 * occur), all as the one first view of a cage, which resets whatever is held.
 *
 * # Preconditions
 * Every face lists numbers of vertices; no edge occurs in two faces in the same direction.
 */
export function cageView(points: readonly Point[], faces: readonly (readonly number[])[]): Revived<SubdView> {
  const edges = new Map<string, readonly [number, number]>();
  for (const face of faces) {
    face.forEach((from, i) => {
      const to = face[(i + 1) % face.length] ?? from;
      const key = `${Math.min(from, to)}:${Math.max(from, to)}`;
      if (!edges.has(key)) {
        edges.set(key, [from, to]);
      }
    });
  }
  const ends = [...edges.values()];
  const boundary = (from: number, to: number) =>
    faces.filter((face) => face.some((a, i) => [a, face[(i + 1) % face.length]].every((v) => v === from || v === to)))
      .length === 1;
  const corners = faces.flat();
  const offsets = [0];
  for (const face of faces) {
    offsets.push((offsets[offsets.length - 1] ?? 0) + face.length);
  }
  return subdView({
    reset: true,
    vertices: {
      numbers: Uint32Array.from(points.map((_, i) => i + 1)),
      images: new Uint32Array(points.length),
      positions: Float32Array.from(points.flat()),
      flags: new Uint32Array(points.length),
    },
    edges: {
      numbers: Uint32Array.from(ends.map((_, i) => i + 1)),
      images: new Uint32Array(ends.length),
      vertices: Uint32Array.from(ends.flat()),
      vertexImages: new Uint32Array(ends.length * 2),
      sharpness: new Float32Array(ends.length),
      flags: Uint32Array.from(ends.map(([from, to]) => (boundary(from, to) ? 2 : 0))),
    },
    faces: {
      numbers: Uint32Array.from(faces.map((_, i) => i + 1)),
      images: new Uint32Array(faces.length),
      offsets: Uint32Array.from(offsets),
      corners: Uint32Array.from(corners),
      cornerImages: new Uint32Array(corners.length),
    },
    canUndo: false,
  });
}

/** The corners of two unit quads side by side in the plane z = 0, and the two faces on them. */
export const TWO_QUADS: { readonly points: readonly Point[]; readonly faces: readonly (readonly number[])[] } = {
  points: [
    [0, 0, 0],
    [1, 0, 0],
    [2, 0, 0],
    [0, 1, 0],
    [1, 1, 0],
    [2, 1, 0],
  ],
  faces: [
    [1, 2, 5, 4],
    [2, 3, 6, 5],
  ],
};

/** A mesh of the surface of one triangle on the face 1 of the cage, with the id `id`. */
export function triangleMesh(id: number, z = 0): Revived<SubdView>['surface'][number] {
  return {
    id,
    key: [1, 1],
    kind: 'rectangle',
    positions: Float32Array.of(0, 0, z, 1, 0, z, 0, 1, z),
    normals: Float32Array.of(0, 0, 1, 0, 0, 1, 0, 0, 1),
    triangles: Uint32Array.of(0, 1, 2),
    cageFaces: Uint32Array.of(1),
    cageFaceImages: Uint32Array.of(0),
  };
}

/** The bytes of the buffers of a reply and the reply with a reference in place of each typed array. */
export interface EncodedReply {
  readonly body: ReplyBody;
  readonly buffers: Uint8Array;
}

/** Whether a number is a multiple of the alignment of the buffers of an envelope. */
function aligned(n: number): number {
  return Math.ceil(n / BUFFER_ALIGNMENT) * BUFFER_ALIGNMENT;
}

/**
 * The reply as the kernel writes it: every typed array of `body` goes into the buffers, aligned as an envelope wants
 * them, and a reference to it stays in its place.
 *
 * # Preconditions
 * `body` holds plain data and typed arrays of floats and of unsigned integers only.
 */
export function encodedReply(body: Revived<ReplyBody>): EncodedReply {
  const chunks: Uint8Array[] = [];
  let size = 0;
  const put = (array: Float32Array | Uint32Array, kind: 'f32' | 'u32') => {
    const offset = size;
    const bytes = new Uint8Array(array.buffer, array.byteOffset, array.byteLength);
    chunks.push(bytes);
    size = aligned(size + bytes.length);
    chunks.push(new Uint8Array(size - offset - bytes.length));
    return { $buffer: kind, offset, len: array.length };
  };
  const walk = (value: unknown): unknown => {
    if (value instanceof Float32Array) {
      return put(value, 'f32');
    }
    if (value instanceof Uint32Array) {
      return put(value, 'u32');
    }
    if (Array.isArray(value)) {
      return value.map(walk);
    }
    if (value !== null && typeof value === 'object') {
      return Object.fromEntries(Object.entries(value).map(([key, item]) => [key, walk(item)]));
    }
    return value;
  };
  const encoded = walk(body);
  const buffers = new Uint8Array(size);
  let at = 0;
  for (const chunk of chunks) {
    buffers.set(chunk, at);
    at += chunk.length;
  }
  // The header is the reply with references where the arrays were; it has the type of the reply on the wire.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return { body: encoded as ReplyBody, buffers };
}
