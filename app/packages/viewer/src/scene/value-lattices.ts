// The values of a face analysis over the triangles of a view's faces (see `FaceValues`), laid out for the shaders: one
// table of the triangles in the order of the corner records, and one of the nodes of all of them. The fragment shader
// lays the value of a pixel between the nodes (see `LATTICE_VALUE`); `latticeValue` does the same for the tests.
import type { NameId } from '@purrametric/protocol';

import type { FaceValues } from '../api';
import { check, element } from '../bug';

/** Numbers per triangle in the table of the triangles: 1 + the number of its first node (0: no values), its level. */
export const LATTICE_RECORD = 2;

/** The number of nodes of a triangle of level `level`: (2·level + 1)·(level + 1), 1 for level 0. */
export function latticeNodes(level: number): number {
  return (2 * level + 1) * (level + 1);
}

/** The values of the faces of a view laid out for the shaders. */
export interface LatticeLayout {
  /** Per triangle of the view, in the order of the corner records, its `LATTICE_RECORD` numbers. */
  readonly triangles: Uint32Array<ArrayBuffer>;
  /** The number of triangles. */
  readonly triangleCount: number;
  /** The numbers of the nodes, `components` per node. */
  readonly nodes: Float32Array<ArrayBuffer>;
  /** The number of nodes. */
  readonly nodeCount: number;
  /** The numbers per node. */
  readonly components: 2 | 3;
}

/** The faces of a view as their values are laid out: their triangles, whose corners are the corner records. */
export interface LatticeFaces {
  readonly cornerCount: number;
  readonly faces: readonly { readonly name: NameId; readonly triangles: ArrayLike<number> }[];
}

/** The nodes of `own` if it matches a mesh of `triangles` triangles: a level each, and the values of their nodes. */
function matchingNodes(own: FaceValues, triangles: number, components: number): number | null {
  if (own.levels.length !== triangles) {
    return null;
  }
  let nodes = 0;
  for (const level of own.levels) {
    nodes += latticeNodes(level);
  }
  return own.values.length === nodes * components ? nodes : null;
}

/**
 * The values of the faces of a view laid out for the shaders. A face without values, with values that do not match its
 * mesh, or whose nodes would not fit into `room` nodes with those of the faces before it, has none.
 *
 * # Cost
 * O(t + n) for t triangles and n nodes: two allocations of 8 bytes per triangle and 4 per number of a node.
 */
export function layOutLattices(
  geometry: LatticeFaces,
  values: ReadonlyMap<NameId, FaceValues>,
  components: 2 | 3,
  room: number,
): LatticeLayout {
  const placed: { readonly own: FaceValues; readonly triangle: number }[] = [];
  let nodeCount = 0;
  let triangleCount = 0;
  for (const face of geometry.faces) {
    const own = values.get(face.name);
    const count = face.triangles.length / 3;
    const nodes = own === undefined ? null : matchingNodes(own, count, components);
    if (own !== undefined && nodes !== null && nodeCount + nodes <= room) {
      placed.push({ own, triangle: triangleCount });
      nodeCount += nodes;
    }
    triangleCount += count;
  }
  check(triangleCount * 3 === geometry.cornerCount, 'the triangles of the faces are those of the corner records');
  const triangles = new Uint32Array(triangleCount * LATTICE_RECORD);
  const nodes = new Float32Array(nodeCount * components);
  let node = 0;
  for (const { own, triangle } of placed) {
    nodes.set(own.values, node * components);
    for (const [t, level] of own.levels.entries()) {
      triangles[(triangle + t) * LATTICE_RECORD] = node + 1;
      triangles[(triangle + t) * LATTICE_RECORD + 1] = level;
      node += latticeNodes(level);
    }
  }
  return { triangles, triangleCount, nodes, nodeCount, components };
}

/**
 * The numbers of a triangle at a place, as the shaders lay them between its nodes: the quadratic through the six nodes of
 * the small triangle the place lies in.
 *
 * # Preconditions
 * The triangle has values; `barycentric` are the weights of its corners at the place, which add up to 1.
 */
export function latticeValue(layout: LatticeLayout, triangle: number, barycentric: readonly number[]): number[] {
  const first = element(layout.triangles, triangle * LATTICE_RECORD) - 1;
  check(first >= 0, 'a triangle without values has none at any place');
  const m = element(layout.triangles, triangle * LATTICE_RECORD + 1);
  const at = (a: number, b: number): number[] => {
    const node = first + b * (2 * m + 1) - (b * (b - 1)) / 2 + a;
    return Array.from(layout.nodes.subarray(node * layout.components, (node + 1) * layout.components));
  };
  if (m === 0) {
    return at(0, 0);
  }
  const x = element(barycentric, 1) * m;
  const y = element(barycentric, 2) * m;
  const column = Math.min(Math.floor(x), m - 1);
  const row = Math.min(Math.floor(y), m - 1 - column);
  const turned = x - column + y - row > 1 && column + row + 2 <= m;
  const w1 = turned ? 1 - (x - column) : x - column;
  const w2 = turned ? 1 - (y - row) : y - row;
  const w0 = 1 - w1 - w2;
  const [a, b, sign] = turned ? [2 * column + 2, 2 * row + 2, -1] : [2 * column, 2 * row, 1];
  const terms: [number[], number][] = [
    [at(a, b), w0 * (2 * w0 - 1)],
    [at(a + 2 * sign, b), w1 * (2 * w1 - 1)],
    [at(a, b + 2 * sign), w2 * (2 * w2 - 1)],
    [at(a + sign, b), 4 * w0 * w1],
    [at(a + sign, b + sign), 4 * w1 * w2],
    [at(a, b + sign), 4 * w2 * w0],
  ];
  return Array.from({ length: layout.components }, (_, k) =>
    terms.reduce((sum, [node, weight]) => sum + element(node, k) * weight, 0),
  );
}
