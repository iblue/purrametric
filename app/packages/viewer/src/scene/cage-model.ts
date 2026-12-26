// The control cage as the viewer holds it: the caller's topology (kept as given), the positions and tags that
// `updateCage` changes (copied), the triangles of the faces, the neighbours of every vertex, and the lookup of an
// element by the id the caller gave it. Free of the GPU: the buffers of the cage and the picking read it.
import type { CageChanges, CageData } from '../api';
import { CAGE_EDGE_BOUNDARY, CAGE_EDGE_KINDS } from '../cage-flags';
import { check, element } from '../bug';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { MIN_POLYGON_CORNERS, polygonTriangleCount, triangulatePolygon } from '../math/polygon';

/** The coordinates of a position. */
const AXES = 3;

/** The vertices of an edge. */
const EDGE_ENDS = 2;

/** The corners of a triangle. */
const TRIANGLE_CORNERS = 3;

/** For each vertex the elements that use it, as one array of the elements and the start of each vertex's run in it. */
interface Neighbours {
  readonly start: Uint32Array;
  readonly list: Uint32Array;
}

/**
 * The neighbours of every vertex: element `e` appears in the run of every vertex `uses(e, k)` names for k below
 * `usesCount(e)`.
 *
 * # Cost
 * O(n + u) for n vertices and u uses.
 */
function neighbours(
  vertexCount: number,
  elementCount: number,
  usesCount: (e: number) => number,
  uses: (e: number, k: number) => number,
): Neighbours {
  const start = new Uint32Array(vertexCount + 1);
  for (let e = 0; e < elementCount; e++) {
    for (let k = 0; k < usesCount(e); k++) {
      start[uses(e, k) + 1] = element(start, uses(e, k) + 1) + 1;
    }
  }
  for (let v = 0; v < vertexCount; v++) {
    start[v + 1] = element(start, v + 1) + element(start, v);
  }
  const fill = start.slice(0, vertexCount);
  const list = new Uint32Array(element(start, vertexCount));
  for (let e = 0; e < elementCount; e++) {
    for (let k = 0; k < usesCount(e); k++) {
      const v = uses(e, k);
      list[element(fill, v)] = e;
      fill[v] = element(fill, v) + 1;
    }
  }
  return { start, list };
}

/** The ids of the elements of a kind and where each one is. */
function indexById(ids: Uint32Array, label: string): ReadonlyMap<number, number> {
  const index = new Map<number, number>();
  ids.forEach((id, i) => {
    check(!index.has(id), `cage ${label} id ${id} is used twice`);
    index.set(id, i);
  });
  return index;
}

/** The elements of a cage that a change touched, by index, each listed once in the order they were found. */
export interface CageDelta {
  /** Vertices that moved or changed their tags: their dots are written again. */
  readonly vertices: Uint32Array;
  /** Edges that have a moved end or changed tags: their lines are written again. */
  readonly edges: Uint32Array;
  /** Faces that have a moved corner: their triangles are written again. */
  readonly faces: Uint32Array;
  /** Faces that changed their tags: their states are written again. */
  readonly faceStates: Uint32Array;
}

/** Whether a change of a cage touched no element: the cage shows what it showed before. */
export function touchesNothing(delta: CageDelta): boolean {
  return (
    delta.vertices.length === 0 && delta.edges.length === 0 && delta.faces.length === 0 && delta.faceStates.length === 0
  );
}

/** What a change of a cage found out, collected without a set per kind. */
class Touched {
  private readonly stamp: Uint32Array;
  private readonly found: number[] = [];
  private generation = 0;

  constructor(count: number) {
    this.stamp = new Uint32Array(count);
  }

  /** Starts a new round: nothing is touched. */
  reset(): void {
    this.generation++;
    this.found.length = 0;
  }

  /** Marks element `e` as touched, once. */
  add(e: number): void {
    if (element(this.stamp, e) !== this.generation) {
      this.stamp[e] = this.generation;
      this.found.push(e);
    }
  }

  /** The elements touched in this round. */
  list(): Uint32Array {
    return Uint32Array.from(this.found);
  }
}

/**
 * The cage. Invariants (established by the constructor, which throws `ViewerBug` for data that violates them, and kept
 * by `applyChanges`): all arrays have the lengths `CageData` states; the ids of each kind are different; `triangles`
 * holds the triangulation of every face by the current positions, `triangleStart` the first triangle of each face.
 */
export class CageModel {
  readonly vertexCount: number;
  readonly edgeCount: number;
  readonly faceCount: number;
  /** The positions of the vertices, three coordinates each; the viewer's own copy. */
  readonly positions: Float32Array;
  /** The tags of the vertices (see `CAGE_VERTEX_CORNER`); the viewer's own copy. */
  readonly vertexFlags: Uint8Array;
  /** How much each vertex takes part in the next move of the selection, in [0, 1]; 0 in a cage just taken. */
  readonly vertexInfluence: Float32Array;
  readonly vertexIds: Uint32Array;
  /** The vertices of every edge, two each. */
  readonly edgeVertices: Uint32Array;
  readonly edgeIds: Uint32Array;
  /** The kinds of the edges (see `CAGE_EDGE_SMOOTH`); the viewer's own copy. */
  readonly edgeKinds: Uint8Array;
  /** The sharpness of the edges, in [0, 1]; the viewer's own copy. */
  readonly edgeSharpness: Float32Array;
  /** The tags of the edges (see `CAGE_IMAGE`); the viewer's own copy. */
  readonly edgeFlags: Uint8Array;
  readonly faceIds: Uint32Array;
  /** The start of every face's corners in `faceCorners`; one entry more than faces. */
  readonly faceOffsets: Uint32Array;
  readonly faceCorners: Uint32Array;
  /** The tags of the faces (see `CAGE_IMAGE`); the viewer's own copy. */
  readonly faceFlags: Uint8Array;
  /** The vertices of the triangles of all faces, three per triangle, the faces in order, each turning as its face. */
  readonly triangles: Uint32Array;
  /** The first triangle of every face in `triangles`; one entry more than faces. */
  readonly triangleStart: Uint32Array;
  /** The face of every triangle. */
  readonly triangleFaces: Uint32Array;
  private readonly vertexEdges: Neighbours;
  private readonly vertexFaces: Neighbours;
  private readonly vertexIndex: ReadonlyMap<number, number>;
  private readonly edgeIndex: ReadonlyMap<number, number>;
  private readonly faceIndex: ReadonlyMap<number, number>;
  private readonly touchedVertices: Touched;
  private readonly touchedEdges: Touched;
  private readonly touchedFaces: Touched;
  private readonly touchedFaceStates: Touched;
  private box: Bounds | null = null;
  private boxCurrent = false;
  private boundaries = 0;

  /**
   * Takes a cage.
   *
   * # Errors
   * Throws `ViewerBug` when an array has the wrong length, an index lies outside its array, a face has fewer than
   * three corners, an edge kind is unknown or two elements of a kind share an id.
   *
   * # Cost
   * O(n) for n elements, plus the triangulation of the faces (see `triangulatePolygon`).
   */
  constructor(cage: CageData) {
    const { vertices, edges, faces } = cage;
    this.vertexCount = vertices.ids.length;
    this.edgeCount = edges.ids.length;
    this.faceCount = faces.ids.length;
    const v = this.vertexCount;
    const e = this.edgeCount;
    const f = this.faceCount;
    check(vertices.positions.length === v * AXES, 'cage: three coordinates per vertex');
    check(vertices.flags.length === v, 'cage: one tag per vertex');
    check(edges.vertices.length === e * EDGE_ENDS, 'cage: two vertices per edge');
    check(edges.kinds.length === e && edges.sharpness.length === e && edges.flags.length === e, 'cage: edge tags');
    check(faces.offsets.length === f + 1 && faces.flags.length === f, 'cage: face offsets and tags');
    check(element(faces.offsets, 0) === 0, 'cage: the offsets of the faces start at 0');
    check(element(faces.offsets, f) === faces.corners.length, 'cage: the offsets of the faces end at the corners');
    check(
      edges.vertices.every((i) => i < v),
      'cage: an edge has a vertex beyond the vertices',
    );
    check(
      faces.corners.every((i) => i < v),
      'cage: a face has a corner beyond the vertices',
    );
    check(
      edges.kinds.every((kind) => kind < CAGE_EDGE_KINDS),
      'cage: an edge of an unknown kind',
    );
    let triangleCount = 0;
    for (let i = 0; i < f; i++) {
      const corners = element(faces.offsets, i + 1) - element(faces.offsets, i);
      check(corners >= MIN_POLYGON_CORNERS, `cage: face ${i} has ${corners} corners`);
      triangleCount += polygonTriangleCount(corners);
    }
    this.vertexIds = vertices.ids;
    this.positions = vertices.positions.slice();
    this.vertexFlags = vertices.flags.slice();
    this.vertexInfluence = new Float32Array(v);
    this.edgeIds = edges.ids;
    this.edgeVertices = edges.vertices;
    this.edgeKinds = edges.kinds.slice();
    this.edgeSharpness = edges.sharpness.map(clampedShare);
    this.edgeFlags = edges.flags.slice();
    this.faceIds = faces.ids;
    this.faceOffsets = faces.offsets;
    this.faceCorners = faces.corners;
    this.faceFlags = faces.flags.slice();
    this.vertexIndex = indexById(vertices.ids, 'vertex');
    this.edgeIndex = indexById(edges.ids, 'edge');
    this.faceIndex = indexById(faces.ids, 'face');
    this.vertexEdges = neighbours(
      v,
      e,
      () => EDGE_ENDS,
      (edge, k) => element(this.edgeVertices, edge * EDGE_ENDS + k),
    );
    this.vertexFaces = neighbours(
      v,
      f,
      (face) => element(this.faceOffsets, face + 1) - element(this.faceOffsets, face),
      (face, k) => element(this.faceCorners, element(this.faceOffsets, face) + k),
    );
    this.triangles = new Uint32Array(triangleCount * TRIANGLE_CORNERS);
    this.triangleStart = new Uint32Array(f + 1);
    this.triangleFaces = new Uint32Array(triangleCount);
    for (let i = 0; i < f; i++) {
      const corners = element(faces.offsets, i + 1) - element(faces.offsets, i);
      const first = element(this.triangleStart, i);
      this.triangleStart[i + 1] = first + polygonTriangleCount(corners);
      this.triangleFaces.fill(i, first, first + polygonTriangleCount(corners));
      this.triangulate(i);
    }
    this.boundaries = this.edgeKinds.reduce((n, kind) => n + (kind === CAGE_EDGE_BOUNDARY ? 1 : 0), 0);
    this.touchedVertices = new Touched(v);
    this.touchedEdges = new Touched(e);
    this.touchedFaces = new Touched(f);
    this.touchedFaceStates = new Touched(f);
  }

  /** The index of the vertex, edge or face with an id, or none. */
  indexOf(kind: 'vertex' | 'edge' | 'face', id: number): number | undefined {
    switch (kind) {
      case 'vertex':
        return this.vertexIndex.get(id);
      case 'edge':
        return this.edgeIndex.get(id);
      case 'face':
        return this.faceIndex.get(id);
    }
  }

  /** The box around the vertices, or none for a cage without vertices. */
  get bounds(): Bounds | null {
    if (!this.boxCurrent) {
      const builder = new BoundsBuilder();
      builder.addPoints(this.positions);
      this.box = builder.build();
      this.boxCurrent = true;
    }
    return this.box;
  }

  /** Whether the cage has a boundary edge: its surface is then a sheet, else a closed shell. */
  get isOpen(): boolean {
    return this.boundaries > 0;
  }

  /** The number of corners of a face. */
  cornerCount(face: number): number {
    return element(this.faceOffsets, face + 1) - element(this.faceOffsets, face);
  }

  /**
   * Applies changes of positions, influences and tags, retriangulating the faces with a moved corner, and tells which
   * elements they touch: an element given the position, the influence or the tags it has already is not touched, so that a change that leaves
   * the cage as it is touches nothing. Nothing changes if a change is not valid.
   *
   * # Errors
   * Throws `ViewerBug` when an index lies outside the cage, an array does not have as many entries as the indices
   * need, or an edge kind is unknown.
   *
   * # Cost
   * O(m · d) for m moved or influenced vertices with d edges and faces each, plus the triangulation of the faces touched.
   */
  applyChanges(changes: CageChanges): CageDelta {
    const { moved, vertexFlags, edgeTags, faceFlags, influence } = changes;
    if (moved !== undefined) {
      check(moved.positions.length === moved.indices.length * AXES, 'cage change: three coordinates per vertex');
      check(
        moved.indices.every((i) => i < this.vertexCount),
        'cage change: a moved vertex beyond the vertices',
      );
    }
    if (vertexFlags !== undefined) {
      check(vertexFlags.flags.length === vertexFlags.indices.length, 'cage change: one tag per vertex');
      check(
        vertexFlags.indices.every((i) => i < this.vertexCount),
        'cage change: a tagged vertex beyond the vertices',
      );
    }
    if (edgeTags !== undefined) {
      const n = edgeTags.indices.length;
      check(
        edgeTags.kinds.length === n && edgeTags.sharpness.length === n && edgeTags.flags.length === n,
        'cage change: edge tags',
      );
      check(
        edgeTags.indices.every((i) => i < this.edgeCount),
        'cage change: a tagged edge beyond the edges',
      );
      check(
        edgeTags.kinds.every((kind) => kind < CAGE_EDGE_KINDS),
        'cage change: an edge of an unknown kind',
      );
    }
    if (faceFlags !== undefined) {
      check(faceFlags.flags.length === faceFlags.indices.length, 'cage change: one tag per face');
      check(
        faceFlags.indices.every((i) => i < this.faceCount),
        'cage change: a tagged face beyond the faces',
      );
    }
    if (influence !== undefined) {
      check(influence.weights.length === influence.indices.length, 'cage change: one influence per vertex');
      check(
        influence.indices.every((i) => i < this.vertexCount),
        'cage change: an influence on a vertex beyond the vertices',
      );
    }
    this.touchedVertices.reset();
    this.touchedEdges.reset();
    this.touchedFaces.reset();
    this.touchedFaceStates.reset();
    if (moved !== undefined && moved.indices.length > 0) {
      moved.indices.forEach((vertex, k) => {
        let changed = false;
        for (let axis = 0; axis < AXES; axis++) {
          const coordinate = element(moved.positions, k * AXES + axis);
          changed ||= coordinate !== this.positions[vertex * AXES + axis];
          this.positions[vertex * AXES + axis] = coordinate;
        }
        if (!changed) {
          return;
        }
        this.boxCurrent = false;
        this.touchedVertices.add(vertex);
        this.forEachNeighbour(this.vertexEdges, vertex, (edge) => {
          this.touchedEdges.add(edge);
        });
        this.forEachNeighbour(this.vertexFaces, vertex, (face) => {
          this.touchedFaces.add(face);
        });
      });
      for (const face of this.touchedFaces.list()) {
        this.triangulate(face);
      }
    }
    vertexFlags?.indices.forEach((vertex, k) => {
      const flags = element(vertexFlags.flags, k);
      if (flags !== this.vertexFlags[vertex]) {
        this.vertexFlags[vertex] = flags;
        this.touchedVertices.add(vertex);
      }
    });
    influence?.indices.forEach((vertex, k) => {
      // As the array of the influences keeps it, in single precision.
      const weight = Math.fround(clampedShare(element(influence.weights, k)));
      if (weight !== this.vertexInfluence[vertex]) {
        this.vertexInfluence[vertex] = weight;
        this.touchedVertices.add(vertex);
        this.forEachNeighbour(this.vertexEdges, vertex, (edge) => {
          this.touchedEdges.add(edge);
        });
      }
    });
    edgeTags?.indices.forEach((edge, k) => {
      const kind = element(edgeTags.kinds, k);
      // As the array of sharpness keeps it, in single precision.
      const sharpness = Math.fround(clampedShare(element(edgeTags.sharpness, k)));
      const flags = element(edgeTags.flags, k);
      if (kind === this.edgeKinds[edge] && sharpness === this.edgeSharpness[edge] && flags === this.edgeFlags[edge]) {
        return;
      }
      this.boundaries -= element(this.edgeKinds, edge) === CAGE_EDGE_BOUNDARY ? 1 : 0;
      this.boundaries += kind === CAGE_EDGE_BOUNDARY ? 1 : 0;
      this.edgeKinds[edge] = kind;
      this.edgeSharpness[edge] = sharpness;
      this.edgeFlags[edge] = flags;
      this.touchedEdges.add(edge);
    });
    faceFlags?.indices.forEach((face, k) => {
      const flags = element(faceFlags.flags, k);
      if (flags !== this.faceFlags[face]) {
        this.faceFlags[face] = flags;
        this.touchedFaceStates.add(face);
      }
    });
    return {
      vertices: this.touchedVertices.list(),
      edges: this.touchedEdges.list(),
      faces: this.touchedFaces.list(),
      faceStates: this.touchedFaceStates.list(),
    };
  }

  /** Calls `visit` for every element in a vertex's run of `neighbours`. */
  private forEachNeighbour(of: Neighbours, vertex: number, visit: (element: number) => void): void {
    const end = element(of.start, vertex + 1);
    for (let i = element(of.start, vertex); i < end; i++) {
      visit(element(of.list, i));
    }
  }

  /** Writes the triangles of a face for the current positions. */
  private triangulate(face: number): void {
    triangulatePolygon(
      this.positions,
      this.faceCorners,
      element(this.faceOffsets, face),
      this.cornerCount(face),
      this.triangles,
      element(this.triangleStart, face) * TRIANGLE_CORNERS,
    );
  }
}

/** A share within [0, 1], e.g. a sharpness: what the caller gives beyond it is taken as the nearest end. */
function clampedShare(share: number): number {
  return Math.min(1, Math.max(0, share));
}
