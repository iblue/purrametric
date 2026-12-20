// The geometry of one view assembled for drawing and picking: the corner records of all faces in one array, the edges,
// the sketches' curves and the construction curves as line segments (each edge once, though both its faces send it),
// the vertices, the sketches' regions, the construction planes and points, the holes of the cosmetic threads, and the
// slots by which the GPU looks up each object's emphasis, look and thread, and the body of each face.
import type { NameId, PlaneDisplay, Revived } from '@purrametric/protocol';

import type { Vec3 } from '../api';
import { check, element } from '../bug';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import type { TriangleTree } from '../math/triangle-tree';
import { pointAt } from '../math/vec3';
import { SHEET_LOOK_ROW, SOLID_LOOK_ROW } from '../render/looks';
import { CORNER_SLOT, CORNER_STRIDE } from './face-corners';
import type { ViewState } from './view-state';

/** Floats per vertex of the line and region data: position and slot. */
export const SLOT_VERTEX_STRIDE = 4;

/** The offset of the slot in a vertex of the line and region data. */
export const SLOT_VERTEX_SLOT = 3;

/**
 * Components per slot of the state data, each an unsigned 16-bit integer: the emphasis code, the row of the look in the
 * look table, the number of the hole of a thread the object lies on (0 for none, else its index in the thread table
 * plus 1), and the flags of the slot (see [`SLOT_FLAG_SHEET`]) with the number of the body of a face above them (see
 * [`SLOT_BODY_SHIFT`]).
 */
export const SLOT_STATE_COMPONENTS = 4;

/** The offset of the row of the look in the state of a slot. */
export const SLOT_STATE_LOOK = 1;

/** The offset of the number of the hole of a thread in the state of a slot. */
export const SLOT_STATE_THREAD = 2;

/** The offset of the flags in the state of a slot. */
export const SLOT_STATE_FLAGS = 3;

/** The flag of a face of a sheet, which a section does not cap: a sheet has no inside. */
export const SLOT_FLAG_SHEET = 1;

/**
 * The flag of a line drawn only while it is emphasized: a piece of a sketch curve or of an edge, which lies on its curve
 * or edge and shows only where it is hovered or chosen, while the curve or edge shows everywhere else.
 */
export const SLOT_FLAG_EMPHASIZED_ONLY = 2;

/**
 * The bit from which the flags component of a face's state holds the number of its body (see [`bodyNumber`]): the one
 * above the flags.
 */
export const SLOT_BODY_SHIFT = 2;

/**
 * How many numbers the bodies of a view share: those a 16-bit float holds exactly (the integers up to 2¹¹), in which
 * the passes that find faces lying on each other keep them, but the 0, which stands for the cap of a section.
 */
export const BODY_NUMBERS = 2047;

/**
 * The number of the body at `index` among the bodies of a view, by which the shaders tell the faces of one body from
 * those of another: 1 … [`BODY_NUMBERS`] in the view's order, beginning anew after the last, so that two bodies share
 * a number only in a view of more than [`BODY_NUMBERS`] bodies.
 *
 * # Preconditions
 * `index` is a non-negative integer.
 */
export function bodyNumber(index: number): number {
  return 1 + (index % BODY_NUMBERS);
}

/**
 * The most holes of threads a view holds: the numbers of two bytes but 0, which means none. A view with more draws the
 * threads of the first ones only.
 */
export const MAX_THREAD_HOLES = 0xffff;

/**
 * Floats per hole in the thread table, as the thread shader reads them in three texels: the start of the hole on its
 * axis and the pitch; the direction of the axis into the hole and the depth of the thread from the start; the direction
 * across the axis the turns are counted from and 1 if the thread ends at that depth (0 if it runs over its faces).
 */
export const THREAD_RECORD_FLOATS = 12;

/** Vertices per line segment: a segment record is its start and its end, each of [`SLOT_VERTEX_STRIDE`] floats. */
export const SEGMENT_VERTICES = 2;

/**
 * A triangle mesh as picking sees it. Invariant: `bounds` holds every point of `positions`; `tree`, if any, is the tree
 * of `positions` and `triangles`.
 */
export interface MeshShape {
  /** `x, y, z` per point, world coordinates. */
  readonly positions: ArrayLike<number>;
  /** Three point indices per triangle. */
  readonly triangles: ArrayLike<number>;
  readonly bounds: Bounds | null;
  /**
   * The tree of the triangles, by which a ray finds those near it; none for a mesh that changes in place (a cage),
   * whose triangles are tested one by one.
   */
  readonly tree: TriangleTree | null;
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

/** A face to pick, and whether it bounds a solid, so that its back seen through the cut of a section is a cap. */
export interface PickFace extends PickMesh {
  readonly solid: boolean;
}

/** A polyline to pick: an edge, a sketch curve, a piece of one or a construction curve. */
export interface PickPolyline extends PolylineShape {
  readonly name: NameId;
}

/**
 * A polyline to pick where pieces of sketch curves are pickable: a piece, or a curve without pieces, which is its own
 * only piece, with the kind its pick yields.
 */
export interface PiecePolyline extends PickPolyline {
  readonly kind: 'sketchPiece' | 'sketchCurve';
}

/**
 * A polyline to pick where pieces of edges are pickable: a piece, or an edge without pieces, which is its own only
 * piece, with the kind its pick yields.
 */
export interface EdgePiecePolyline extends PickPolyline {
  readonly kind: 'edgePiece' | 'edge';
}

/** A point to pick: a vertex. */
export interface PickPoint extends PointShape {
  readonly name: NameId;
}

/** The row of the look of a face by its name and whether it is a face of a sheet. */
export type LookRowOf = (name: NameId, sheet: boolean) => number;

/** The row of the default look of a face: that of solids or of sheets. */
export const defaultLookRow: LookRowOf = (_name, sheet) => (sheet ? SHEET_LOOK_ROW : SOLID_LOOK_ROW);

/**
 * Whether two tables of the rows of looks by slot (see [`SlotTable.lookRows`]) are the same, so that the slot states
 * written with one need not be written anew for the other.
 *
 * # Cost
 * O(n) for n slots.
 */
export function sameRows(a: Uint16Array, b: Uint16Array): boolean {
  if (a.length !== b.length) {
    return false;
  }
  for (let i = 0; i < a.length; i++) {
    if (a[i] !== b[i]) {
      return false;
    }
  }
  return true;
}

/**
 * The numbering of a view's faces, edges and regions for the GPU, which finds an object's state by its slot.
 * Invariant: slots are 0 … `count − 1`, one per name, the faces first; established by [`assembleViewGeometry`].
 */
export class SlotTable {
  /**
   * Creates the table of the names in slot order.
   *
   * # Preconditions
   * The names are distinct, the faces' names come first, and `flags`, `threads` and `bodies` hold one entry per name;
   * only a face has [`SLOT_FLAG_SHEET`].
   */
  constructor(
    private readonly names: readonly NameId[],
    /** The number of faces, whose slots come first. */
    readonly faceCount: number,
    /** The flags of every slot: [`SLOT_FLAG_SHEET`] for a face of a sheet, [`SLOT_FLAG_EMPHASIZED_ONLY`]. */
    private readonly flags: Uint8Array,
    /** The number of the hole of a thread per slot (see [`SLOT_STATE_COMPONENTS`]); 0 for objects without one. */
    private readonly threads: Uint16Array,
    /** The number of the body of a face per slot (see [`bodyNumber`]); 0 for objects that are no faces. */
    private readonly bodies: Uint16Array,
  ) {}

  /** The number of slots. */
  get count(): number {
    return this.names.length;
  }

  /**
   * The row of the look of every slot: of each face from `rowOf`, of every other object the default of solids (no
   * program reads it).
   *
   * # Cost
   * O(n) for n slots, one call of `rowOf` per face; one allocation of two bytes per slot.
   */
  lookRows(rowOf: LookRowOf): Uint16Array<ArrayBuffer> {
    const rows = new Uint16Array(this.names.length).fill(SOLID_LOOK_ROW);
    for (let slot = 0; slot < this.faceCount; slot++) {
      rows[slot] = rowOf(this.nameAt(slot), (element(this.flags, slot) & SLOT_FLAG_SHEET) !== 0);
    }
    return rows;
  }

  /** The name of a slot. */
  private nameAt(slot: number): NameId {
    const name = this.names[slot];
    check(name !== undefined, `no slot ${slot}`);
    return name;
  }

  /**
   * Writes the state of every slot into `target`: its emphasis code (from `codeOf`), the row of its look (from `rows`,
   * see [`SlotTable.lookRows`]), the number of the hole of its thread, and its flags with the number of its body.
   *
   * # Preconditions
   * `target` holds at least `count · SLOT_STATE_COMPONENTS` components; `rows` one per slot.
   *
   * # Cost
   * O(n) for n slots, no allocation.
   */
  writeStates(target: Uint16Array, codeOf: (name: NameId) => number, rows: Uint16Array): void {
    check(target.length >= this.names.length * SLOT_STATE_COMPONENTS, 'slot state target too short');
    check(rows.length === this.names.length, 'one look row per slot');
    this.names.forEach((name, slot) => {
      const base = slot * SLOT_STATE_COMPONENTS;
      target[base] = codeOf(name);
      target[base + SLOT_STATE_LOOK] = element(rows, slot);
      target[base + SLOT_STATE_THREAD] = element(this.threads, slot);
      target[base + SLOT_STATE_FLAGS] = (element(this.bodies, slot) << SLOT_BODY_SHIFT) | element(this.flags, slot);
    });
  }
}

/** A view's geometry, assembled. Invariant: every slot in the vertex data is a slot of `slots`. */
export interface ViewGeometry {
  /** The corner records of all faces' triangles (see `expandFaceCorners`), slots written. */
  readonly corners: Float32Array<ArrayBuffer>;
  /** The number of corner records, three per triangle. */
  readonly cornerCount: number;
  /**
   * The edges, then the pieces of edges as line segments, [`SEGMENT_VERTICES`] vertices of [`SLOT_VERTEX_STRIDE`] floats
   * per segment: the pieces drawn as the edges are, only while emphasized (see [`SLOT_FLAG_EMPHASIZED_ONLY`]), on their
   * edges.
   */
  readonly edgeSegments: Float32Array<ArrayBuffer>;
  readonly edgeSegmentCount: number;
  /**
   * The sketches' curves, then the construction curves, then the pieces of the sketches' curves as line segments, laid
   * out as `edgeSegments`: all are drawn alike, over the model, the pieces only while emphasized (see
   * [`SLOT_FLAG_EMPHASIZED_ONLY`]), on their curves.
   */
  readonly curveSegments: Float32Array<ArrayBuffer>;
  readonly curveSegmentCount: number;
  /** The regions' triangles, three vertices of [`SLOT_VERTEX_STRIDE`] floats per triangle. */
  readonly regionVertices: Float32Array<ArrayBuffer>;
  readonly regionVertexCount: number;
  /**
   * The holes of the cosmetic threads, [`THREAD_RECORD_FLOATS`] floats each, which the faces of a thread refer to by
   * their number in their slot state.
   */
  readonly threadHoles: Float32Array<ArrayBuffer>;
  readonly threadHoleCount: number;
  readonly faces: readonly PickFace[];
  readonly edges: readonly PickPolyline[];
  readonly vertices: readonly PickPoint[];
  readonly regions: readonly PickMesh[];
  readonly curves: readonly PickPolyline[];
  /**
   * What a pick of pieces of sketch curves takes: the pieces, and the curves without pieces, each its own only piece.
   */
  readonly pieces: readonly PiecePolyline[];
  /** What a pick of pieces of edges takes: the pieces, and the edges without pieces, each its own only piece. */
  readonly edgePieces: readonly EdgePiecePolyline[];
  /** The points of the sketches, also of construction geometry, which other features may pass through. */
  readonly sketchPoints: readonly PickPoint[];
  readonly slots: SlotTable;
  /** The number of bodies the faces belong to: faces lie on those of another body only in a view of two or more. */
  readonly faceBodies: number;
  /** The construction planes, drawn and picked with the base planes (see `PlaneShape`). */
  readonly planes: readonly Revived<PlaneDisplay>[];
  /** The construction points, drawn as rings over the model and picked as `point`. */
  readonly points: readonly PickPoint[];
  /**
   * The construction curves, drawn with the sketch curves (their segments follow those in `curveSegments`) and picked
   * as `curve`.
   */
  readonly constructionCurves: readonly PickPolyline[];
  /**
   * The named points of the construction curves (start, joints, end), drawn as dots where a field takes them and
   * picked as `curvePoint`.
   */
  readonly curvePoints: readonly PickPoint[];
  /** The box around the faces, or none without faces. */
  readonly faceBounds: Bounds | null;
  /**
   * The box around faces, regions, sketch curves and the construction points and curves, or none if the view is
   * empty.
   */
  readonly bounds: Bounds | null;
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

/** The segments of polylines, each polyline with the next slot of `names` (its name appended). */
function polylineSegments(
  polylines: readonly PickPolyline[],
  names: NameId[],
): { readonly segments: Float32Array<ArrayBuffer>; readonly count: number } {
  const count = segmentCount(polylines);
  const segments = new Float32Array(count * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
  let vertex = 0;
  for (const polyline of polylines) {
    vertex = writeSegments(segments, vertex, polyline.points, names.length);
    names.push(polyline.name);
  }
  return { segments, count };
}

/**
 * The thread table of a view: the record of every hole of its threads (see [`THREAD_RECORD_FLOATS`]) in their order,
 * and per face that carries a thread the number of its hole (its index plus 1), the first if it lies on several. At
 * most [`MAX_THREAD_HOLES`] holes.
 *
 * # Cost
 * O(h + f) for h holes and f faces of them: 48 bytes per hole, a map entry per face.
 */
function threadTable(view: ViewState): {
  readonly holes: Float32Array<ArrayBuffer>;
  readonly count: number;
  readonly ofFace: ReadonlyMap<NameId, number>;
} {
  const all = view.threads.flatMap((thread) => thread.holes.map((hole) => ({ thread: thread.thread, hole })));
  const count = Math.min(all.length, MAX_THREAD_HOLES);
  const holes = new Float32Array(count * THREAD_RECORD_FLOATS);
  const ofFace = new Map<NameId, number>();
  all.slice(0, count).forEach(({ thread, hole }, index) => {
    const depth = thread.extent.type === 'depth' ? thread.extent.depth : 0;
    const bounded = thread.extent.type === 'depth' ? 1 : 0;
    holes.set(
      [...hole.start, thread.pitch, ...hole.direction, depth, ...hole.radial, bounded],
      index * THREAD_RECORD_FLOATS,
    );
    for (const face of hole.faces) {
      if (!ofFace.has(face)) ofFace.set(face, index + 1);
    }
  });
  return { holes, count, ofFace };
}

/** A value per slot: those of the faces, 0 for every later slot (edges, regions, curves). */
function perSlot<A extends Uint8Array | Uint16Array>(ofFaces: readonly number[], out: A): A {
  out.set(ofFaces);
  return out;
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
 * Slots: the faces first in the view's order, then the edges, then the pieces of the edges, then the regions, then the
 * sketch curves, then the construction curves, then the pieces of the sketch curves. An edge comes from the first face
 * that has it; the polylines of its other face lie at the same place within the edge's tolerance. A vertex likewise. A
 * piece of an edge is assembled where its edge is. A face that carries a cosmetic thread refers to its hole in
 * the thread table; a face of two holes (merged by a later feature) to the first.
 *
 * With `selected`, only the named objects are assembled; a named face includes its boundary with the pieces of its
 * edges, and a named sketch its curves, their pieces and its regions. This selects received geometry, without recomputing any model geometry.
 *
 * # Preconditions
 * Every face's body is among the view's bodies, and the edge and vertex indices lie within their face's points.
 *
 * # Errors
 * Throws `ViewerBug` when a face's body is missing.
 *
 * # Cost
 * O(c + e + r) for c corner records, e points of edges, sketch curves, the pieces of both and construction curves and r
 * region triangles: one copy of the corner records (76 bytes per corner), 32 bytes per segment, and a few allocations per
 * object; 48 bytes per hole of a thread and a map of their faces.
 */
export function assembleViewGeometry(view: ViewState, selected?: ReadonlySet<NameId>): ViewGeometry {
  const bodyOf = new Map(
    view.bodies.map((body, index) => [body.name, { solid: body.solid, number: bodyNumber(index) }]),
  );
  const { holes: threadHoles, count: threadHoleCount, ofFace: holeOf } = threadTable(view);
  const names: NameId[] = [];
  const flags: number[] = [];
  const threads: number[] = [];
  const bodies: number[] = [];
  const shownBodies = new Set<NameId>();

  let cornerFloats = 0;
  for (const entry of view.faces.values()) {
    if (selected === undefined || selected.has(entry.mesh.face)) {
      cornerFloats += entry.corners.length;
    }
  }
  const corners = new Float32Array(cornerFloats);
  const faces: PickFace[] = [];
  const faceBounds = new BoundsBuilder();
  const edges: PickPolyline[] = [];
  const vertices: PickPoint[] = [];
  const seen = new Set<NameId>();
  let offset = 0;
  for (const entry of view.faces.values()) {
    const { mesh } = entry;
    const body = bodyOf.get(mesh.body);
    check(body !== undefined, `face ${mesh.face} of body ${mesh.body}, which the view does not list`);
    const isSolid = body.solid;
    const faceShown = selected === undefined || selected.has(mesh.face);
    if (faceShown) {
      const slot = names.length;
      names.push(mesh.face);
      flags.push(isSolid ? 0 : SLOT_FLAG_SHEET);
      threads.push(holeOf.get(mesh.face) ?? 0);
      bodies.push(body.number);
      shownBodies.add(mesh.body);
      corners.set(entry.corners, offset);
      for (let record = offset; record < offset + entry.corners.length; record += CORNER_STRIDE) {
        corners[record + CORNER_SLOT] = slot;
      }
      offset += entry.corners.length;
      faces.push({
        name: mesh.face,
        positions: mesh.positions,
        triangles: mesh.triangles,
        bounds: entry.bounds,
        tree: entry.tree,
        solid: isSolid,
      });
      faceBounds.addBounds(entry.bounds);
    }
    for (const edge of mesh.edges) {
      if (!seen.has(edge.edge) && (faceShown || selected.has(edge.edge))) {
        seen.add(edge.edge);
        edges.push({ name: edge.edge, points: gather(mesh.positions, edge.indices) });
      }
    }
    for (const vertex of mesh.vertices) {
      if (!seen.has(vertex.vertex) && (faceShown || selected.has(vertex.vertex))) {
        seen.add(vertex.vertex);
        vertices.push({ name: vertex.vertex, point: pointAt(mesh.positions, vertex.index) });
      }
    }
  }

  const faceCount = names.length;
  // The pieces of the edges shown, drawn with the edges; an edge without pieces is its own only piece.
  const edgePieceLines: PickPolyline[] = [];
  const edgePieces: EdgePiecePolyline[] = [];
  const shownEdges = new Set(edges.map((edge) => edge.name));
  for (const piece of view.edgePieces) {
    if (shownEdges.has(piece.edge) || selected?.has(piece.name) === true) {
      edgePieceLines.push({ name: piece.name, points: piece.polyline });
      edgePieces.push({ kind: 'edgePiece', name: piece.name, points: piece.polyline });
    }
  }
  const cutEdges = new Set(view.edgePieces.map((piece) => piece.edge));
  for (const edge of edges) {
    if (!cutEdges.has(edge.name)) {
      edgePieces.push({ kind: 'edge', name: edge.name, points: edge.points });
    }
  }
  const edgeLines = polylineSegments([...edges, ...edgePieceLines], names);
  const edgePieceSlots = { from: names.length - edgePieceLines.length, to: names.length };

  const bounds = new BoundsBuilder();
  bounds.addBounds(faceBounds.build());
  if (selected !== undefined) {
    for (const edge of edges) bounds.addPoints(edge.points);
    for (const vertex of vertices) bounds.addPoint(...vertex.point);
  }
  const regions: PickMesh[] = [];
  const curves: PickPolyline[] = [];
  const pieceLines: PickPolyline[] = [];
  const pieces: PiecePolyline[] = [];
  const sketchPoints: PickPoint[] = [];
  let regionCorners = 0;
  for (const sketch of view.sketches) {
    for (const region of sketch.regions) {
      if (selected !== undefined && !selected.has(sketch.feature) && !selected.has(region.name)) {
        continue;
      }
      const entry = view.regions.get(region.name);
      check(entry !== undefined, `region ${region.name} without its entry`);
      regions.push({
        name: region.name,
        positions: region.positions,
        triangles: region.triangles,
        bounds: entry.bounds,
        tree: entry.tree,
      });
      bounds.addBounds(entry.bounds);
      regionCorners += region.triangles.length;
    }
    const cut = new Set(sketch.pieces.map((piece) => piece.entity));
    for (const curve of sketch.curves) {
      if (selected !== undefined && !selected.has(sketch.feature) && !selected.has(curve.entity)) {
        continue;
      }
      // A curve of several pieces (the contours of a text) is drawn piece by piece under its one name.
      for (const polyline of curve.polylines) {
        curves.push({ name: curve.entity, points: polyline });
        if (!cut.has(curve.entity)) {
          pieces.push({ kind: 'sketchCurve', name: curve.entity, points: polyline });
        }
        bounds.addPoints(polyline);
      }
    }
    for (const piece of sketch.pieces) {
      if (selected !== undefined && !selected.has(sketch.feature) && !selected.has(piece.name)) {
        continue;
      }
      pieceLines.push({ name: piece.name, points: piece.polyline });
      pieces.push({ kind: 'sketchPiece', name: piece.name, points: piece.polyline });
      bounds.addPoints(piece.polyline);
    }
    if (selected === undefined || selected.has(sketch.feature)) {
      for (const { point, position } of sketch.points) {
        sketchPoints.push({ name: point, point: position });
      }
    }
  }
  const constructionPoints: PickPoint[] = [];
  for (const { name, position } of view.points) {
    if (selected === undefined || selected.has(name)) {
      constructionPoints.push({ name, point: position });
      bounds.addPoint(...position);
    }
  }
  const constructionCurves: PickPolyline[] = [];
  const curvePoints: PickPoint[] = [];
  for (const { name, polyline, points } of view.curves) {
    if (selected === undefined || selected.has(name)) {
      constructionCurves.push({ name, points: polyline });
      bounds.addPoints(polyline);
      for (const point of points) {
        curvePoints.push({ name: point.name, point: point.position });
      }
    }
  }
  const regionVertices = new Float32Array(regionCorners * SLOT_VERTEX_STRIDE);
  let regionVertex = 0;
  for (const region of regions) {
    const slot = names.length;
    names.push(region.name);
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
  const curveLines = polylineSegments([...curves, ...constructionCurves, ...pieceLines], names);
  const slotFlags = perSlot(flags, new Uint8Array(names.length));
  slotFlags.fill(SLOT_FLAG_EMPHASIZED_ONLY, edgePieceSlots.from, edgePieceSlots.to);
  slotFlags.fill(SLOT_FLAG_EMPHASIZED_ONLY, names.length - pieceLines.length);

  return {
    corners,
    cornerCount: cornerFloats / CORNER_STRIDE,
    edgeSegments: edgeLines.segments,
    edgeSegmentCount: edgeLines.count,
    curveSegments: curveLines.segments,
    curveSegmentCount: curveLines.count,
    regionVertices,
    regionVertexCount: regionVertex,
    threadHoles,
    threadHoleCount,
    faces,
    edges,
    vertices,
    regions,
    curves,
    pieces,
    edgePieces,
    sketchPoints,
    slots: new SlotTable(
      names,
      faceCount,
      slotFlags,
      perSlot(threads, new Uint16Array(names.length)),
      perSlot(bodies, new Uint16Array(names.length)),
    ),
    faceBodies: shownBodies.size,
    planes: selected === undefined ? view.planes : view.planes.filter((plane) => selected.has(plane.name)),
    points: constructionPoints,
    constructionCurves,
    curvePoints,
    faceBounds: faceBounds.build(),
    bounds: bounds.build(),
  };
}

/** The sides of the triangles of a view's faces as line segments, laid out as `ViewGeometry.edgeSegments`. */
export interface TriangleSides {
  readonly segments: Float32Array<ArrayBuffer>;
  readonly count: number;
}

/** The sides of a triangle: its corners 0 to 1, 1 to 2 and 2 to 0. */
const TRIANGLE_SIDES = [
  [0, 1],
  [1, 2],
  [2, 0],
] as const;

/**
 * The sides of the triangles of all faces of a view as line segments, each with the slot of its face, so that it shows
 * the mesh as the view holds it. A side two triangles of a face share is written once; a side on the boundary of a
 * face is written too, once per face at it, since the edge drawn over it hides it. Assembled apart from the view's
 * geometry, only for a display style that draws them, as they cost more memory than the edges.
 *
 * # Preconditions
 * `geometry` is assembled by `assembleViewGeometry`: the faces have the slots 0 … faces − 1 in their order, and their
 * triangles' indices lie within their points.
 *
 * # Cost
 * O(t) for t triangles: a set of the sides of each face while it is walked, and 32 bytes per side (about one and a half
 * sides per triangle in a fine mesh); one copy to trim the result.
 */
export function assembleTriangleSides(geometry: ViewGeometry): TriangleSides {
  let triangleCount = 0;
  for (const face of geometry.faces) {
    triangleCount += face.triangles.length / 3;
  }
  const most = new Float32Array(triangleCount * TRIANGLE_SIDES.length * SEGMENT_VERTICES * SLOT_VERTEX_STRIDE);
  let vertex = 0;
  geometry.faces.forEach((face, slot) => {
    const pointCount = face.positions.length / 3;
    const written = new Set<number>();
    for (let t = 0; t < face.triangles.length; t += 3) {
      for (const [from, to] of TRIANGLE_SIDES) {
        const a = element(face.triangles, t + from);
        const b = element(face.triangles, t + to);
        // The side as a number: its smaller point times the number of points plus its larger point.
        const side = Math.min(a, b) * pointCount + Math.max(a, b);
        if (written.has(side)) {
          continue;
        }
        written.add(side);
        for (let end = 0; end < SEGMENT_VERTICES; end++) {
          const point = end === 0 ? a : b;
          const base = vertex * SLOT_VERTEX_STRIDE;
          for (let axis = 0; axis < 3; axis++) {
            most[base + axis] = element(face.positions, point * 3 + axis);
          }
          most[base + SLOT_VERTEX_SLOT] = slot;
          vertex++;
        }
      }
    }
  });
  return { segments: most.slice(0, vertex * SLOT_VERTEX_STRIDE), count: vertex / SEGMENT_VERTICES };
}
