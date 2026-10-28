// The geometry of one view assembled for drawing and picking: the corner records of all faces in one array, the edges
// and the sketches' curves as line segments (each edge once, though both its faces send it), the vertices, the
// sketches' regions, the construction planes, and the slots by which the GPU looks up each object's emphasis and
// material.
import type { NameId, PlaneDisplay, Revived } from '@purrametric/protocol';

import type { Vec3 } from '../api';
import { check, element } from '../bug';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { pointAt } from '../math/vec3';
import { SHEET_MATERIAL_INDEX, SOLID_MATERIAL_INDEX } from '../render/materials';
import { CORNER_SLOT, CORNER_STRIDE } from './face-corners';
import type { ViewState } from './view-state';

/** Floats per vertex of the line and region data: position and slot. */
export const SLOT_VERTEX_STRIDE = 4;

/** The offset of the slot in a vertex of the line and region data. */
export const SLOT_VERTEX_SLOT = 3;

/** Bytes per slot of the state data: the emphasis code and the material index. */
export const SLOT_STATE_BYTES = 2;

/** Vertices per line segment: a segment record is its start and its end, each of [`SLOT_VERTEX_STRIDE`] floats. */
export const SEGMENT_VERTICES = 2;

/** A triangle mesh as picking sees it. Invariant: `bounds` holds every point of `positions`. */
export interface MeshShape {
  /** `x, y, z` per point, world coordinates. */
  readonly positions: ArrayLike<number>;
  /** Three point indices per triangle. */
  readonly triangles: ArrayLike<number>;
  readonly bounds: Bounds | null;
}

/** A polyline as picking sees it. */
export interface PolylineShape {
  /** `x, y, z` per point, world coordinates. */
  readonly points: ArrayLike<number>;
}

/** A point as picking sees it. */
export interface PointShape {
  readonly point: Vec3;
}

/** A triangle mesh to pick: a face or a region. */
export interface PickMesh extends MeshShape {
  readonly name: NameId;
}

/** A polyline to pick: an edge or a sketch curve. */
export interface PickPolyline extends PolylineShape {
  readonly name: NameId;
}

/** A point to pick: a vertex. */
export interface PickPoint extends PointShape {
  readonly name: NameId;
}

/**
 * The numbering of a view's faces, edges and regions for the GPU, which finds an object's state by its slot.
 * Invariant: slots are 0 … `count − 1`, one per name; established by [`assembleViewGeometry`].
 */
export class SlotTable {
  /**
   * Creates the table of the names in slot order.
   *
   * # Preconditions
   * The names are distinct, and `materials` holds one index per name.
   */
  constructor(
    private readonly names: readonly NameId[],
    /** The material index per slot; 0 for objects other than faces. */
    private readonly materials: Uint8Array,
  ) {}

  /** The number of slots. */
  get count(): number {
    return this.names.length;
  }

  /**
   * Writes the state of every slot into `target`: its emphasis code (from `codeOf`), then its material index.
   *
   * # Preconditions
   * `target` holds at least `count · SLOT_STATE_BYTES` bytes.
   *
   * # Cost
   * O(n) for n slots, no allocation.
   */
  writeStates(target: Uint8Array, codeOf: (name: NameId) => number): void {
    check(target.length >= this.names.length * SLOT_STATE_BYTES, 'slot state target too short');
    this.names.forEach((name, slot) => {
      target[slot * SLOT_STATE_BYTES] = codeOf(name);
      target[slot * SLOT_STATE_BYTES + 1] = element(this.materials, slot);
    });
  }
}

/** A view's geometry, assembled. Invariant: every slot in the vertex data is a slot of `slots`. */
export interface ViewGeometry {
  /** The corner records of all faces' triangles (see `expandFaceCorners`), slots written. */
  readonly corners: Float32Array<ArrayBuffer>;
  /** The number of corner records, three per triangle. */
  readonly cornerCount: number;
  /** The edges as line segments, [`SEGMENT_VERTICES`] vertices of [`SLOT_VERTEX_STRIDE`] floats per segment. */
  readonly edgeSegments: Float32Array<ArrayBuffer>;
  readonly edgeSegmentCount: number;
  /** The sketches' curves as line segments, laid out as `edgeSegments`. */
  readonly curveSegments: Float32Array<ArrayBuffer>;
  readonly curveSegmentCount: number;
  /** The regions' triangles, three vertices of [`SLOT_VERTEX_STRIDE`] floats per triangle. */
  readonly regionVertices: Float32Array<ArrayBuffer>;
  readonly regionVertexCount: number;
  readonly faces: readonly PickMesh[];
  readonly edges: readonly PickPolyline[];
  readonly vertices: readonly PickPoint[];
  readonly regions: readonly PickMesh[];
  readonly curves: readonly PickPolyline[];
  readonly slots: SlotTable;
  /** The construction planes, drawn and picked with the base planes (see `PlaneShape`). */
  readonly planes: readonly Revived<PlaneDisplay>[];
  /** The box around the faces, or none without faces. */
  readonly faceBounds: Bounds | null;
  /** The box around faces, regions and sketch curves, or none if the view is empty. */
  readonly bounds: Bounds | null;
}

/** The box around the points of a packed `x, y, z` array, or none if it is empty. */
function boundsOf(values: ArrayLike<number>): Bounds | null {
  const builder = new BoundsBuilder();
  builder.addPoints(values);
  return builder.build();
}

/** The points of a mesh selected by indices, in their order, packed `x, y, z`. */
function gather(positions: ArrayLike<number>, indices: ArrayLike<number>): Float32Array<ArrayBuffer> {
  const out = new Float32Array(indices.length * 3);
  for (let i = 0; i < indices.length; i++) {
    const point = element(indices, i);
    for (let axis = 0; axis < 3; axis++) {
      out[i * 3 + axis] = element(positions, point * 3 + axis);
    }
  }
  return out;
}

/** The number of segments of polylines. */
export function segmentCount(polylines: readonly PolylineShape[]): number {
  let count = 0;
  for (const polyline of polylines) {
    count += Math.max(0, polyline.points.length / 3 - 1);
  }
  return count;
}

/** The segments of polylines, each polyline with the next slot of `names` (its name appended, its material solid). */
function polylineSegments(
  polylines: readonly PickPolyline[],
  names: NameId[],
  materials: number[],
): { readonly segments: Float32Array<ArrayBuffer>; readonly count: number } {
  const count = segmentCount(polylines);
  const segments = new Float32Array(count * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
  let vertex = 0;
  for (const polyline of polylines) {
    vertex = writeSegments(segments, vertex, polyline.points, names.length);
    names.push(polyline.name);
    materials.push(SOLID_MATERIAL_INDEX);
  }
  return { segments, count };
}

/** Writes the segments of a polyline with the slot into `out` from vertex `vertex` on; returns the next vertex. */
export function writeSegments(out: Float32Array, vertex: number, points: ArrayLike<number>, slot: number): number {
  let v = vertex;
  for (let i = 0; i + 1 < points.length / 3; i++) {
    for (let end = 0; end < SEGMENT_VERTICES; end++) {
      const base = v * SLOT_VERTEX_STRIDE;
      for (let axis = 0; axis < 3; axis++) {
        out[base + axis] = element(points, (i + end) * 3 + axis);
      }
      out[base + SLOT_VERTEX_SLOT] = slot;
      v++;
    }
  }
  return v;
}

/**
 * The geometry of a view for drawing and picking.
 *
 * Slots: the faces first in the view's order, then the edges, then the regions, then the sketch curves. An edge comes
 * from the first face that has it; the polylines of its other face lie at the same place within the edge's tolerance. A
 * vertex likewise.
 *
 * # Preconditions
 * Every face's body is among the view's bodies, and the edge and vertex indices lie within their face's points.
 *
 * # Errors
 * Throws `ViewerBug` when a face's body is missing.
 *
 * # Cost
 * O(c + e + r) for c corner records, e points of edges and sketch curves and r region triangles: one copy of the
 * corner records (64 bytes per corner), 32 bytes per segment, and a few allocations per object.
 */
export function assembleViewGeometry(view: ViewState): ViewGeometry {
  const solid = new Map(view.bodies.map((body) => [body.name, body.solid]));
  const names: NameId[] = [];
  const materials: number[] = [];

  let cornerFloats = 0;
  for (const entry of view.faces.values()) {
    cornerFloats += entry.corners.length;
  }
  const corners = new Float32Array(cornerFloats);
  const faces: PickMesh[] = [];
  const faceBounds = new BoundsBuilder();
  const edges: PickPolyline[] = [];
  const vertices: PickPoint[] = [];
  const seen = new Set<NameId>();
  let offset = 0;
  for (const entry of view.faces.values()) {
    const { mesh } = entry;
    const isSolid = solid.get(mesh.body);
    check(isSolid !== undefined, `face ${mesh.face} of body ${mesh.body}, which the view does not list`);
    const slot = names.length;
    names.push(mesh.face);
    materials.push(isSolid ? SOLID_MATERIAL_INDEX : SHEET_MATERIAL_INDEX);
    corners.set(entry.corners, offset);
    for (let record = offset; record < offset + entry.corners.length; record += CORNER_STRIDE) {
      corners[record + CORNER_SLOT] = slot;
    }
    offset += entry.corners.length;
    faces.push({ name: mesh.face, positions: mesh.positions, triangles: mesh.triangles, bounds: entry.bounds });
    faceBounds.addBounds(entry.bounds);
    for (const edge of mesh.edges) {
      if (!seen.has(edge.edge)) {
        seen.add(edge.edge);
        edges.push({ name: edge.edge, points: gather(mesh.positions, edge.indices) });
      }
    }
    for (const vertex of mesh.vertices) {
      if (!seen.has(vertex.vertex)) {
        seen.add(vertex.vertex);
        vertices.push({ name: vertex.vertex, point: pointAt(mesh.positions, vertex.index) });
      }
    }
  }

  const edgeLines = polylineSegments(edges, names, materials);

  const bounds = new BoundsBuilder();
  bounds.addBounds(faceBounds.build());
  const regions: PickMesh[] = [];
  const curves: PickPolyline[] = [];
  let regionCorners = 0;
  for (const sketch of view.sketches) {
    for (const region of sketch.regions) {
      const regionBounds = boundsOf(region.positions);
      regions.push({
        name: region.name,
        positions: region.positions,
        triangles: region.triangles,
        bounds: regionBounds,
      });
      bounds.addBounds(regionBounds);
      regionCorners += region.triangles.length;
    }
    for (const curve of sketch.curves) {
      curves.push({ name: curve.entity, points: curve.polyline });
      bounds.addPoints(curve.polyline);
    }
  }
  const regionVertices = new Float32Array(regionCorners * SLOT_VERTEX_STRIDE);
  let regionVertex = 0;
  for (const region of regions) {
    const slot = names.length;
    names.push(region.name);
    materials.push(SOLID_MATERIAL_INDEX);
    const points = gather(region.positions, region.triangles);
    for (let i = 0; i < region.triangles.length; i++) {
      const base = regionVertex * SLOT_VERTEX_STRIDE;
      for (let axis = 0; axis < 3; axis++) {
        regionVertices[base + axis] = element(points, i * 3 + axis);
      }
      regionVertices[base + SLOT_VERTEX_SLOT] = slot;
      regionVertex++;
    }
  }
  const curveLines = polylineSegments(curves, names, materials);

  return {
    corners,
    cornerCount: cornerFloats / CORNER_STRIDE,
    edgeSegments: edgeLines.segments,
    edgeSegmentCount: edgeLines.count,
    curveSegments: curveLines.segments,
    curveSegmentCount: curveLines.count,
    regionVertices,
    regionVertexCount: regionVertex,
    faces,
    edges,
    vertices,
    regions,
    curves,
    slots: new SlotTable(names, Uint8Array.from(materials)),
    planes: view.planes,
    faceBounds: faceBounds.build(),
    bounds: bounds.build(),
  };
}
