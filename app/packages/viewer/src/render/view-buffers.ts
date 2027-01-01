// The GPU's copy of a view (its faces, edges, regions and sketch curves with their slot states, the holes of its
// cosmetic threads, and the sides of the
// triangles of its faces where a display style draws them) and of the base planes and the construction planes.
import type { NameId } from '@purrametric/protocol';

import type { PlaneOwner, PlaneShape } from '../scene/plane-shapes';
import { planeCorners } from '../scene/plane-shapes';
import type { TriangleSides, ViewGeometry } from '../scene/view-geometry';
import { SEGMENT_VERTICES, SLOT_STATE_COMPONENTS, SLOT_VERTEX_SLOT, SLOT_VERTEX_STRIDE } from '../scene/view-geometry';
import {
  CornerValueBuffer,
  FloatTableTexture,
  LatticeTextures,
  SegmentBuffer,
  type SegmentSource,
  SlotStateTexture,
  type TriangleSource,
  VertexBuffer,
} from './gpu-buffers';
import { THREAD_RECORD_TEXELS } from './shaders/common';

/**
 * What a frame draws of a view: its faces with the slot states and the thread table they read, the values of the
 * strain tint per corner and those of the other face analyses over its triangles (none where the view has none), its edges, the sides of its triangles (those last uploaded), its
 * regions and its curves, and the number of bodies its faces belong to. A model view's buffers and an assembly's are
 * such views.
 */
export interface DrawnView {
  readonly faces: TriangleSource;
  readonly values: CornerValueBuffer | null;
  readonly lattices: LatticeTextures | null;
  readonly edges: SegmentSource;
  readonly triangleSides: SegmentSource;
  readonly regions: TriangleSource;
  readonly curves: SegmentSource;
  readonly states: SlotStateTexture;
  readonly threads: FloatTableTexture;
  readonly faceBodies: number;
}

/**
 * A view on the GPU. Invariant: the buffers hold the geometry last uploaded; the states match its slots. The sides of
 * the triangles are those last uploaded with `uploadTriangleSides`, which may belong to an earlier geometry: whoever
 * draws them uploads them for the geometry first.
 */
export class ViewBuffers implements DrawnView {
  readonly faces: VertexBuffer;
  readonly edges: SegmentBuffer;
  readonly triangleSides: SegmentBuffer;
  readonly regions: VertexBuffer;
  readonly curves: SegmentBuffer;
  readonly states: SlotStateTexture;
  readonly threads: FloatTableTexture;
  /** The values of the strain tint per corner of `faces`, those last uploaded with `uploadValues`. */
  readonly values: CornerValueBuffer;
  /** The values of the other face analyses over the triangles of `faces`, those last uploaded. */
  readonly lattices: LatticeTextures;
  private bodies = 0;

  constructor(gl: WebGL2RenderingContext) {
    this.faces = new VertexBuffer(gl, 'corners');
    this.values = new CornerValueBuffer(gl, this.faces);
    this.lattices = new LatticeTextures(gl);
    this.threads = new FloatTableTexture(gl, THREAD_RECORD_TEXELS);
    this.edges = new SegmentBuffer(gl);
    this.triangleSides = new SegmentBuffer(gl);
    this.regions = new VertexBuffer(gl, 'slotVertices');
    this.curves = new SegmentBuffer(gl);
    this.states = new SlotStateTexture(gl);
  }

  /** The number of bodies the uploaded faces belong to (see `ViewGeometry.faceBodies`); 0 before the first upload. */
  get faceBodies(): number {
    return this.bodies;
  }

  /**
   * Replaces the geometry; the states are those of `codeOf` (the emphasis code by name) and `rows` (the rows of the
   * looks by slot, see `SlotTable.lookRows`).
   *
   * # Cost
   * One upload of the corner records, edge segments, region vertices, curve segments, holes of threads and slot states.
   */
  upload(geometry: ViewGeometry, codeOf: (name: NameId) => number, rows: Uint16Array): void {
    this.faces.upload(geometry.corners, geometry.cornerCount);
    this.bodies = geometry.faceBodies;
    this.edges.upload(geometry.edgeSegments, geometry.edgeSegmentCount);
    this.regions.upload(geometry.regionVertices, geometry.regionVertexCount);
    this.curves.upload(geometry.curveSegments, geometry.curveSegmentCount);
    this.threads.upload(geometry.threadHoles, geometry.threadHoleCount);
    this.writeStates(geometry, codeOf, rows);
  }

  /**
   * Replaces the sides of the triangles; their slots are those of the faces of the uploaded geometry.
   *
   * # Cost
   * One upload of the segments.
   */
  uploadTriangleSides(sides: TriangleSides): void {
    this.triangleSides.upload(sides.segments, sides.count);
  }

  /**
   * Replaces the values of the strain tint per corner (see `expandCornerValues`) of the uploaded geometry.
   *
   * # Cost
   * One upload of 12 bytes per corner.
   */
  uploadValues(values: Float32Array<ArrayBuffer>, corners: number): void {
    this.values.upload(values, corners);
  }

  /** Replaces the slot states of the uploaded geometry; see [`ViewBuffers.upload`]. */
  writeStates(geometry: ViewGeometry, codeOf: (name: NameId) => number, rows: Uint16Array): void {
    this.states.write(geometry.slots.count, (target) => {
      geometry.slots.writeStates(target, codeOf, rows);
    });
  }

  /** Releases the GPU resources. */
  dispose(): void {
    this.faces.dispose();
    this.edges.dispose();
    this.triangleSides.dispose();
    this.regions.dispose();
    this.curves.dispose();
    this.states.dispose();
    this.threads.dispose();
    this.values.dispose();
    this.lattices.dispose();
  }
}

/** Writes a vertex of flat geometry: its position and slot. */
function putVertex(out: Float32Array, vertex: number, position: readonly number[], slot: number): void {
  out.set(position, vertex * SLOT_VERTEX_STRIDE);
  out[vertex * SLOT_VERTEX_STRIDE + SLOT_VERTEX_SLOT] = slot;
}

/** The base planes and the construction planes on the GPU: fills and borders, one slot per plane. */
export class PlaneBuffers {
  readonly fills: VertexBuffer;
  readonly borders: SegmentBuffer;
  readonly states: SlotStateTexture;

  constructor(gl: WebGL2RenderingContext) {
    this.fills = new VertexBuffer(gl, 'slotVertices');
    this.borders = new SegmentBuffer(gl);
    this.states = new SlotStateTexture(gl);
  }

  /**
   * Replaces the planes: two triangles and four border segments each; the states are those of `codeOf` (the emphasis
   * code by the owner of a plane).
   *
   * # Cost
   * O(n) for n planes.
   */
  upload(shapes: readonly PlaneShape[], codeOf: (owner: PlaneOwner) => number): void {
    const fillOrder = [0, 1, 2, 0, 2, 3] as const;
    const borderOrder = [0, 1, 1, 2, 2, 3, 3, 0] as const;
    const fills = new Float32Array(shapes.length * fillOrder.length * SLOT_VERTEX_STRIDE);
    const borders = new Float32Array(shapes.length * borderOrder.length * SLOT_VERTEX_STRIDE);
    shapes.forEach((shape, slot) => {
      const corners = planeCorners(shape);
      fillOrder.forEach((corner, i) => {
        putVertex(fills, slot * fillOrder.length + i, corners[corner], slot);
      });
      borderOrder.forEach((corner, i) => {
        putVertex(borders, slot * borderOrder.length + i, corners[corner], slot);
      });
    });
    this.fills.upload(fills, shapes.length * fillOrder.length);
    this.borders.upload(borders, (shapes.length * borderOrder.length) / SEGMENT_VERTICES);
    this.states.write(shapes.length, (target) => {
      shapes.forEach((shape, slot) => {
        target[slot * SLOT_STATE_COMPONENTS] = codeOf(shape.owner);
      });
    });
  }

  /** Releases the GPU resources. */
  dispose(): void {
    this.fills.dispose();
    this.borders.dispose();
    this.states.dispose();
  }
}
