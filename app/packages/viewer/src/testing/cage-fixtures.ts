// Cages and surface meshes for the tests of the cage layer, built as the store will hand them over: typed arrays with
// the ids of the caller. Only test files import this module.
import type { CageData, SubdSurfaceMesh, Vec3 } from '../api';

/** The id of the vertex, edge or face `i` of the cages made here: distinct ranges, so that a mix-up of kinds shows. */
export const vertexId = (i: number): number => 100 + i;
export const edgeId = (i: number): number => 200 + i;
export const faceId = (i: number): number => 300 + i;

/** The corners of the faces of a cube, as vertex indices; vertex i lies at (i & 1, (i >> 1) & 1, i >> 2) times the size. */
export const CUBE_FACES: readonly (readonly [number, number, number, number])[] = [
  [0, 2, 3, 1], // bottom, z = 0, outward −z
  [4, 5, 7, 6], // top, z = size
  [0, 1, 5, 4], // front, y = 0
  [2, 6, 7, 3], // back, y = size
  [0, 4, 6, 2], // left, x = 0
  [1, 3, 7, 5], // right, x = size
];

/**
 * A cube as a cage: 8 vertices, 12 smooth edges, 6 quad faces turning counter-clockwise seen from outside, with the
 * ids of this module, its corner at the origin.
 */
export function cubeCage(size = 10): CageData {
  const positions = new Float32Array(8 * 3);
  for (let i = 0; i < 8; i++) {
    positions.set([(i & 1) * size, ((i >> 1) & 1) * size, (i >> 2) * size], i * 3);
  }
  const edgeVertices: number[] = [];
  for (let a = 0; a < 8; a++) {
    for (const bit of [1, 2, 4]) {
      if ((a & bit) === 0) {
        edgeVertices.push(a, a | bit);
      }
    }
  }
  const edges = edgeVertices.length / 2;
  return {
    vertices: {
      ids: Uint32Array.from({ length: 8 }, (_, i) => vertexId(i)),
      positions,
      flags: new Uint8Array(8),
    },
    edges: {
      ids: Uint32Array.from({ length: edges }, (_, i) => edgeId(i)),
      vertices: Uint32Array.from(edgeVertices),
      kinds: new Uint8Array(edges),
      sharpness: new Float32Array(edges),
      flags: new Uint8Array(edges),
    },
    faces: {
      ids: Uint32Array.from(CUBE_FACES, (_, i) => faceId(i)),
      offsets: Uint32Array.from({ length: CUBE_FACES.length + 1 }, (_, i) => i * 4),
      corners: Uint32Array.from(CUBE_FACES.flat()),
      flags: new Uint8Array(CUBE_FACES.length),
    },
  };
}

/** The index of the edge between two vertices of the cube cage. */
export function cubeEdge(a: number, b: number): number {
  const cage = cubeCage();
  for (let e = 0; e < cage.edges.ids.length; e++) {
    const [from, to] = [cage.edges.vertices[e * 2], cage.edges.vertices[e * 2 + 1]];
    if ((from === a && to === b) || (from === b && to === a)) {
      return e;
    }
  }
  throw new Error(`no edge between ${a} and ${b}`);
}

/**
 * A flat grid of `n × n` quads in the plane z = 0, one unit each, as a cage: (n + 1)² vertices, 2 n (n + 1) smooth
 * edges and n² faces, with the ids of this module. A cage of 2 · 10⁴ edges is n = 100.
 */
export function gridCage(n: number): CageData {
  const side = n + 1;
  const positions = new Float32Array(side * side * 3);
  for (let j = 0; j < side; j++) {
    for (let i = 0; i < side; i++) {
      positions.set([i, j, 0], (j * side + i) * 3);
    }
  }
  const edgeVertices: number[] = [];
  for (let j = 0; j < side; j++) {
    for (let i = 0; i < side; i++) {
      if (i < n) {
        edgeVertices.push(j * side + i, j * side + i + 1);
      }
      if (j < n) {
        edgeVertices.push(j * side + i, (j + 1) * side + i);
      }
    }
  }
  const corners: number[] = [];
  for (let j = 0; j < n; j++) {
    for (let i = 0; i < n; i++) {
      corners.push(j * side + i, j * side + i + 1, (j + 1) * side + i + 1, (j + 1) * side + i);
    }
  }
  const vertices = side * side;
  const edges = edgeVertices.length / 2;
  const faces = n * n;
  return {
    vertices: {
      ids: Uint32Array.from({ length: vertices }, (_, i) => vertexId(i)),
      positions,
      flags: new Uint8Array(vertices),
    },
    edges: {
      ids: Uint32Array.from({ length: edges }, (_, i) => edgeId(i)),
      vertices: Uint32Array.from(edgeVertices),
      kinds: new Uint8Array(edges),
      sharpness: new Float32Array(edges),
      flags: new Uint8Array(edges),
    },
    faces: {
      ids: Uint32Array.from({ length: faces }, (_, i) => faceId(i)),
      offsets: Uint32Array.from({ length: faces + 1 }, (_, i) => i * 4),
      corners: Uint32Array.from(corners),
      flags: new Uint8Array(faces),
    },
  };
}

/**
 * A mesh of one quad with the corners `a`, `b`, `c`, `d` (counter-clockwise seen from outside, as two triangles),
 * every normal that of the quad's plane, lying on the cage face `cageFace`.
 */
export function quadMesh(id: number, corners: readonly [Vec3, Vec3, Vec3, Vec3], cageFace: number): SubdSurfaceMesh {
  const [a, b, c] = corners;
  const u: Vec3 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
  const v: Vec3 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
  const n: Vec3 = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
  const length = Math.hypot(...n);
  const normal = n.map((x) => x / length);
  return {
    id,
    positions: Float32Array.from(corners.flat()),
    normals: Float32Array.from([normal, normal, normal, normal].flat()),
    triangles: Uint32Array.from([0, 1, 2, 0, 2, 3]),
    cageFaces: Uint32Array.from([cageFace, cageFace]),
  };
}

/**
 * A mesh of `triangles` triangles (a strip of quads along x in the plane z = `z`, facing +z), all on the cage face
 * `cageFace`: for tests that need meshes of a size.
 */
export function stripMesh(id: number, triangles: number, cageFace: number, z = 0): SubdSurfaceMesh {
  const quads = Math.ceil(triangles / 2);
  const points = (quads + 1) * 2;
  const positions = new Float32Array(points * 3);
  const normals = new Float32Array(points * 3);
  for (let i = 0; i <= quads; i++) {
    positions.set([i, 0, z], i * 6);
    positions.set([i, 1, z], i * 6 + 3);
    normals.set([0, 0, 1, 0, 0, 1], i * 6);
  }
  const indices: number[] = [];
  for (let i = 0; i < quads && indices.length < triangles * 3; i++) {
    const [a, b, c, d] = [i * 2, i * 2 + 2, i * 2 + 3, i * 2 + 1];
    indices.push(a, b, c);
    if (indices.length < triangles * 3) {
      indices.push(a, c, d);
    }
  }
  return {
    id,
    positions,
    normals,
    triangles: Uint32Array.from(indices),
    cageFaces: new Uint32Array(triangles).fill(cageFace),
  };
}
