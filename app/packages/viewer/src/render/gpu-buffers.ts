// The GPU's copies of the geometry: interleaved vertex buffers with their vertex arrays, the textures of the slot
// states through which the shaders look up each object's emphasis, look and thread, and the tables of floats the
// shaders read by record (the holes of the threads, the looks).
import {
  CORNER_NORMAL,
  CORNER_POSITION,
  CORNER_SIDE_0,
  CORNER_SIDE_1,
  CORNER_SIDE_2,
  CORNER_SIDE_FLOATS,
  CORNER_SLOT,
  CORNER_STRIDE,
} from '../scene/face-corners';
import {
  SEGMENT_VERTICES,
  SLOT_STATE_COMPONENTS,
  SLOT_STATE_FLAGS,
  SLOT_STATE_LOOK,
  SLOT_STATE_THREAD,
  SLOT_VERTEX_SLOT,
  SLOT_VERTEX_STRIDE,
} from '../scene/view-geometry';
import { check } from '../bug';
import { INSTANCE_FLOATS, INSTANCE_ROWS, INSTANCE_STATE } from '../scene/assembly-scene';
import { CORNER_VALUES } from '../scene/corner-values';
import { LATTICE_RECORD, type LatticeLayout } from '../scene/value-lattices';
import { createVertexArray, type VertexBinding } from './gl/resources';
import {
  ATTRIBUTE_INSTANCE,
  ATTRIBUTE_NORMAL,
  ATTRIBUTE_PLACEMENT_0,
  ATTRIBUTE_PLACEMENT_1,
  ATTRIBUTE_PLACEMENT_2,
  ATTRIBUTE_POSITION,
  ATTRIBUTE_SEGMENT_COLOR,
  ATTRIBUTE_SEGMENT_END,
  ATTRIBUTE_SEGMENT_WIDTH,
  ATTRIBUTE_SIDE_0,
  ATTRIBUTE_SIDE_1,
  ATTRIBUTE_SIDE_2,
  ATTRIBUTE_SLOT,
  ATTRIBUTE_VALUES,
  SLOT_TEXTURE_WIDTH,
} from './shaders/common';

/** The attributes of a corner record (see `expandFaceCorners`). */
const CORNER_ATTRIBUTES = [
  { location: ATTRIBUTE_POSITION, size: 3, offset: CORNER_POSITION },
  { location: ATTRIBUTE_NORMAL, size: 3, offset: CORNER_NORMAL },
  { location: ATTRIBUTE_SIDE_0, size: CORNER_SIDE_FLOATS, offset: CORNER_SIDE_0 },
  { location: ATTRIBUTE_SIDE_1, size: CORNER_SIDE_FLOATS, offset: CORNER_SIDE_1 },
  { location: ATTRIBUTE_SIDE_2, size: CORNER_SIDE_FLOATS, offset: CORNER_SIDE_2 },
  { location: ATTRIBUTE_SLOT, size: 1, offset: CORNER_SLOT },
] as const;

/** The attributes of a vertex of flat geometry: position and slot. */
const SLOT_VERTEX_ATTRIBUTES = [
  { location: ATTRIBUTE_POSITION, size: 3, offset: 0 },
  { location: ATTRIBUTE_SLOT, size: 1, offset: SLOT_VERTEX_SLOT },
] as const;

/**
 * The attributes of a line segment, read from each corner's copy of its record: its start with the slot (the start's
 * vertex record) and its end (the position of the end's vertex record; both ends carry the same slot).
 */
const SEGMENT_ATTRIBUTES = [
  { location: ATTRIBUTE_POSITION, size: 3, offset: 0 },
  { location: ATTRIBUTE_SLOT, size: 1, offset: SLOT_VERTEX_SLOT },
  { location: ATTRIBUTE_SEGMENT_END, size: 3, offset: SLOT_VERTEX_STRIDE },
] as const;

/** The floats of a segment record: its two vertex records. */
const SEGMENT_STRIDE = SEGMENT_VERTICES * SLOT_VERTEX_STRIDE;

/** The floats of the colour of a styled segment: red, green, blue and alpha. */
const SEGMENT_COLOR_FLOATS = 4;

/**
 * The floats of a styled segment record: the segment record, then the segment's own colour and its own width. A line
 * program that takes a segment's own style draws a segment not emphasized with these.
 */
export const STYLED_SEGMENT_STRIDE = SEGMENT_STRIDE + SEGMENT_COLOR_FLOATS + 1;

/** The offset of the colour of a styled segment record. */
export const STYLED_SEGMENT_COLOR = SEGMENT_STRIDE;

/** The offset of the width of a styled segment record. */
export const STYLED_SEGMENT_WIDTH = SEGMENT_STRIDE + SEGMENT_COLOR_FLOATS;

/** The attributes of a styled segment: those of a segment, and its own colour and width. */
const STYLED_SEGMENT_ATTRIBUTES = [
  ...SEGMENT_ATTRIBUTES,
  { location: ATTRIBUTE_SEGMENT_COLOR, size: SEGMENT_COLOR_FLOATS, offset: STYLED_SEGMENT_COLOR },
  { location: ATTRIBUTE_SEGMENT_WIDTH, size: 1, offset: STYLED_SEGMENT_WIDTH },
] as const;

/**
 * The corners of the quad a segment is drawn as: its record is stored once per corner, so that vertex `4k + c` is corner
 * `c` of segment `k`, which the line shader places by `gl_VertexID`.
 */
export const SEGMENT_QUAD_CORNERS = 4;

/**
 * The two triangles of a segment's quad, as corners among its `SEGMENT_QUAD_CORNERS` (corner bit 0: at the end, bit 1:
 * on the left side): 0–1–2 and 2–1–3 cover the quad.
 */
export const QUAD_TRIANGLE_CORNERS = [0, 1, 2, 2, 1, 3] as const;

/** The attributes of an instance record (see `INSTANCE_FLOATS`): the rows of its pose's matrix and its state. */
const INSTANCE_ATTRIBUTES = [
  { location: ATTRIBUTE_PLACEMENT_0, size: 4, offset: INSTANCE_ROWS[0] },
  { location: ATTRIBUTE_PLACEMENT_1, size: 4, offset: INSTANCE_ROWS[1] },
  { location: ATTRIBUTE_PLACEMENT_2, size: 4, offset: INSTANCE_ROWS[2] },
  { location: ATTRIBUTE_INSTANCE, size: 4, offset: INSTANCE_STATE },
] as const;

/**
 * Sets the values the vertex shaders read for the attributes of an instance where a vertex array does not read them
 * from a buffer: the identity as the pose, and a state that keeps the slots' own (see `INSTANCE_STATE`). Every draw
 * that is not instanced draws so. These values are state of the context, not of a vertex array, and nothing else sets
 * them: they are set once for the context.
 */
export function placeAtIdentity(gl: WebGL2RenderingContext): void {
  gl.vertexAttrib4f(ATTRIBUTE_PLACEMENT_0, 1, 0, 0, 0);
  gl.vertexAttrib4f(ATTRIBUTE_PLACEMENT_1, 0, 1, 0, 0);
  gl.vertexAttrib4f(ATTRIBUTE_PLACEMENT_2, 0, 0, 1, 0);
  gl.vertexAttrib4f(ATTRIBUTE_INSTANCE, 0, 0, 0, 0);
}

/**
 * The instance records of an instanced draw (see `INSTANCE_FLOATS`), which the vertex arrays of the buffers drawn per
 * instance read. Invariant: `count` records lie in the buffer.
 */
export class InstanceBuffer {
  readonly buffer: WebGLBuffer;
  private instances = 0;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.buffer = gl.createBuffer();
  }

  /** The number of instances. */
  get count(): number {
    return this.instances;
  }

  /**
   * Replaces the records with `count` records of `records`.
   *
   * # Preconditions
   * `records` holds exactly `count` records.
   *
   * # Errors
   * Throws `ViewerBug` otherwise.
   *
   * # Cost
   * One upload of 64 bytes per instance.
   */
  upload(records: Float32Array<ArrayBuffer>, count: number): void {
    check(records.length === count * INSTANCE_FLOATS, 'instance records of the wrong length');
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.bufferData(gl.ARRAY_BUFFER, records, gl.DYNAMIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.instances = count;
  }

  /** Releases the buffer. */
  dispose(): void {
    this.gl.deleteBuffer(this.buffer);
  }
}

/** The binding of a vertex array that reads the records of `instances` per instance; none for a draw not instanced. */
function instanceBindings(instances: InstanceBuffer | null): VertexBinding[] {
  return instances === null
    ? []
    : [{ buffer: instances.buffer, stride: INSTANCE_FLOATS, attributes: INSTANCE_ATTRIBUTES, perInstance: true }];
}

/** Which records a vertex buffer holds: corner records, or vertices of flat geometry. */
export type VertexLayout = 'corners' | 'slotVertices';

/**
 * What a frame draws as triangles with the bound program: a number of vertices (`count`, three per triangle) and the
 * draw itself. The vertex buffers of the faces and the pools of triangles are such sources.
 */
export interface TriangleSource {
  /** The number of vertices drawn. */
  readonly count: number;
  /** Draws all vertices as `mode` (e.g. triangles) with the bound program. */
  draw(mode: GLenum): void;
}

/**
 * One interleaved float buffer with its vertex array, the part vertex and segment buffers share. Invariant: `count`
 * records of `recordFloats` floats lie in the buffer, each `copies` times in a row, one vertex per copy.
 */
abstract class RecordBuffer {
  /** The buffer, which other vertex arrays may read alongside their own (see `CornerValueBuffer`). */
  readonly buffer: WebGLBuffer;
  /** The vertex array, bound for drawing. */
  protected readonly vertexArray: WebGLVertexArrayObject;
  private records = 0;
  /** The copies of the records patched last, kept for the next patch; empty while every record is stored once. */
  private patchCopies = new Float32Array(0);

  constructor(
    protected readonly gl: WebGL2RenderingContext,
    /** The floats of a record. */
    private readonly recordFloats: number,
    /** How many vertices read each record: it is stored that many times in a row. */
    private readonly copies: number,
    vertexArray: (buffer: WebGLBuffer) => WebGLVertexArrayObject,
  ) {
    this.buffer = gl.createBuffer();
    this.vertexArray = vertexArray(this.buffer);
  }

  /** The number of records in the buffer. */
  get count(): number {
    return this.records;
  }

  /**
   * Replaces the content with `count` records of `data`.
   *
   * # Cost
   * One upload of the data, `copies` times; with more than one copy one allocation of that size.
   */
  upload(data: Float32Array<ArrayBuffer>, count: number): void {
    const gl = this.gl;
    const stored = this.copies === 1 ? data : this.repeated(data, new Float32Array(data.length * this.copies));
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.bufferData(gl.ARRAY_BUFFER, stored, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.records = count;
  }

  /**
   * Overwrites the records from `first` on with the records of `data`, in place.
   *
   * # Preconditions
   * `data` holds whole records and they lie within the `count` records of the buffer.
   *
   * # Errors
   * Throws `ViewerBug` otherwise.
   *
   * # Cost
   * One upload of the data, `copies` times; an allocation only for a patch larger than every one before.
   */
  patch(first: number, data: Float32Array): void {
    const records = data.length / this.recordFloats;
    check(Number.isInteger(records) && first >= 0 && first + records <= this.records, 'patch beyond the records');
    let stored = data;
    if (this.copies !== 1) {
      const floats = data.length * this.copies;
      if (this.patchCopies.length < floats) {
        this.patchCopies = new Float32Array(floats);
      }
      stored = this.repeated(data, this.patchCopies.subarray(0, floats));
    }
    const gl = this.gl;
    const offset = first * this.copies * this.recordFloats * Float32Array.BYTES_PER_ELEMENT;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.bufferSubData(gl.ARRAY_BUFFER, offset, stored);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  /** Writes every record of `data` `copies` times in a row into `out`, which has room for exactly that; returns `out`. */
  private repeated<T extends Float32Array>(data: Float32Array, out: T): T {
    const size = this.recordFloats;
    for (let record = 0; record * size < data.length; record++) {
      const source = data.subarray(record * size, (record + 1) * size);
      for (let copy = 0; copy < this.copies; copy++) {
        out.set(source, (record * this.copies + copy) * size);
      }
    }
    return out;
  }

  /** Releases the buffer and the vertex array. */
  dispose(): void {
    this.gl.deleteVertexArray(this.vertexArray);
    this.gl.deleteBuffer(this.buffer);
  }
}

/**
 * A buffer of vertices: corner records or vertices of flat geometry, one record per vertex; drawn once, or once per
 * instance of `instances` if given.
 */
export class VertexBuffer extends RecordBuffer implements TriangleSource {
  constructor(
    gl: WebGL2RenderingContext,
    layout: VertexLayout,
    private readonly instances: InstanceBuffer | null = null,
  ) {
    super(gl, layout === 'corners' ? CORNER_STRIDE : SLOT_VERTEX_STRIDE, 1, (buffer) =>
      createVertexArray(gl, [
        layout === 'corners'
          ? { buffer, stride: CORNER_STRIDE, attributes: CORNER_ATTRIBUTES }
          : { buffer, stride: SLOT_VERTEX_STRIDE, attributes: SLOT_VERTEX_ATTRIBUTES },
        ...instanceBindings(instances),
      ]),
    );
  }

  /** Draws all vertices as `mode` (e.g. triangles) with the bound program, once per instance if instanced. */
  draw(mode: GLenum): void {
    const instances = this.instances?.count ?? 1;
    if (this.count === 0 || instances === 0) {
      return;
    }
    this.gl.bindVertexArray(this.vertexArray);
    if (this.instances === null) {
      this.gl.drawArrays(mode, 0, this.count);
    } else {
      this.gl.drawArraysInstanced(mode, 0, this.count, instances);
    }
    this.gl.bindVertexArray(null);
  }
}

/** What a frame draws as line segments with the bound line program: a number of segments and the draw itself. */
export interface SegmentSource {
  /** The number of segments drawn. */
  readonly count: number;
  /** Draws all segments with the bound program, the line program. */
  draw(): void;
}

/** Which records a segment buffer holds: segment records, or those with a colour and a width of their own. */
export type SegmentLayout = 'plain' | 'styled';

/**
 * A buffer of line segments, one record per segment (its two vertices, see `ViewGeometry.edgeSegments`), each drawn as
 * a quad of two triangles that the line shader places on the screen: the record is stored once per corner of the quad
 * (see `SEGMENT_QUAD_CORNERS`) and an index buffer makes the triangles, so that all segments are one draw of
 * triangles. With the layout `styled` a record carries also the segment's own colour and width (see
 * `STYLED_SEGMENT_STRIDE`), which a line program that takes them uses for a segment without emphasis. Invariant: the
 * index buffer holds the triangles of at least `count` segments.
 *
 * # Cost
 * Per segment its record four times (128 bytes plain, 208 styled) and six 32-bit indices (24 bytes, kept for the most
 * segments the buffer has held); one draw call for all segments.
 */
export class SegmentBuffer extends RecordBuffer implements SegmentSource {
  /** The indices of the quads' triangles, bound in the vertex array. */
  private readonly indices: WebGLBuffer;
  /** The segments whose triangles the index buffer holds. */
  private indexedSegments = 0;

  /** A buffer of segments of `layout`, drawn once, or once per instance of `instances` if given. */
  constructor(
    gl: WebGL2RenderingContext,
    layout: SegmentLayout = 'plain',
    private readonly instances: InstanceBuffer | null = null,
  ) {
    const styled = layout === 'styled';
    const stride = styled ? STYLED_SEGMENT_STRIDE : SEGMENT_STRIDE;
    const indices = gl.createBuffer();
    super(gl, stride, SEGMENT_QUAD_CORNERS, (buffer) =>
      createVertexArray(
        gl,
        [
          { buffer, stride, attributes: styled ? STYLED_SEGMENT_ATTRIBUTES : SEGMENT_ATTRIBUTES },
          ...instanceBindings(instances),
        ],
        indices,
      ),
    );
    this.indices = indices;
  }

  /**
   * Replaces the content with `count` segment records of `data`.
   *
   * # Cost
   * One upload of the records, four times, and one allocation of that size; the indices are written again only for
   * more segments than the buffer has held before.
   */
  override upload(data: Float32Array<ArrayBuffer>, count: number): void {
    super.upload(data, count);
    if (count <= this.indexedSegments) {
      return;
    }
    const perSegment = QUAD_TRIANGLE_CORNERS.length;
    const indices = new Uint32Array(count * perSegment);
    for (let segment = 0; segment < count; segment++) {
      QUAD_TRIANGLE_CORNERS.forEach((corner, k) => {
        indices[segment * perSegment + k] = segment * SEGMENT_QUAD_CORNERS + corner;
      });
    }
    const gl = this.gl;
    gl.bindVertexArray(this.vertexArray);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, indices, gl.STATIC_DRAW);
    gl.bindVertexArray(null);
    this.indexedSegments = count;
  }

  /** Draws all segments with the bound program, the line program, once per instance if instanced. */
  draw(): void {
    const instances = this.instances?.count ?? 1;
    if (this.count === 0 || instances === 0) {
      return;
    }
    const gl = this.gl;
    const indices = this.count * QUAD_TRIANGLE_CORNERS.length;
    gl.bindVertexArray(this.vertexArray);
    if (this.instances === null) {
      gl.drawElements(gl.TRIANGLES, indices, gl.UNSIGNED_INT, 0);
    } else {
      gl.drawElementsInstanced(gl.TRIANGLES, indices, gl.UNSIGNED_INT, 0, instances);
    }
    gl.bindVertexArray(null);
  }

  /** Releases the buffers and the vertex array. */
  override dispose(): void {
    super.dispose();
    this.gl.deleteBuffer(this.indices);
  }
}

/**
 * Values of the strain tint per corner record of a view's faces (see `expandCornerValues`), drawn with the corner
 * records through a vertex array of both buffers. Invariant: `count` corners lie in the buffer; they are those of the corner
 * buffer they were expanded for.
 */
export class CornerValueBuffer {
  private readonly buffer: WebGLBuffer;
  private readonly vertexArray: WebGLVertexArrayObject;
  private corners = 0;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    faces: VertexBuffer,
  ) {
    this.buffer = gl.createBuffer();
    this.vertexArray = createVertexArray(gl, [
      { buffer: faces.buffer, stride: CORNER_STRIDE, attributes: CORNER_ATTRIBUTES },
      {
        buffer: this.buffer,
        stride: CORNER_VALUES,
        attributes: [{ location: ATTRIBUTE_VALUES, size: CORNER_VALUES, offset: 0 }],
      },
    ]);
  }

  /** The number of corners. */
  get count(): number {
    return this.corners;
  }

  /**
   * Replaces the values with those of `count` corners.
   *
   * # Cost
   * One upload of 12 bytes per corner.
   */
  upload(values: Float32Array<ArrayBuffer>, count: number): void {
    check(values.length === count * CORNER_VALUES, 'corner values of the wrong length');
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.bufferData(gl.ARRAY_BUFFER, values, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.corners = count;
  }

  /** Draws the corners as triangles with their values, with the bound program. */
  draw(): void {
    if (this.corners === 0) {
      return;
    }
    this.gl.bindVertexArray(this.vertexArray);
    this.gl.drawArrays(this.gl.TRIANGLES, 0, this.corners);
    this.gl.bindVertexArray(null);
  }

  /** Releases the buffer and the vertex array. */
  dispose(): void {
    this.gl.deleteVertexArray(this.vertexArray);
    this.gl.deleteBuffer(this.buffer);
  }
}

/**
 * The states of the slots of a set of objects: a texture of four unsigned 16-bit integers per slot (emphasis code, row
 * of the look, number of the hole of a thread, flags; see `SLOT_STATE_COMPONENTS`), [`SLOT_TEXTURE_WIDTH`] slots per
 * row. Invariant: it holds at least one row.
 *
 * A change of emphasis (every hover) rewrites eight bytes per object instead of the vertex data.
 */
export class SlotStateTexture {
  /** The texture, read with `texelFetch` from an unsigned integer sampler. */
  readonly texture: WebGLTexture;
  private data = new Uint16Array(SLOT_TEXTURE_WIDTH * SLOT_STATE_COMPONENTS);
  /** The rows changed by `set` since the last upload, first and last; none while there are no such rows. */
  private dirty: { first: number; last: number } | null = null;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.texture = texelTexture(gl);
    this.write(0, () => undefined);
  }

  /**
   * Replaces the states of `count` slots with what `fill` writes into the given components (four per slot, see
   * `SlotTable.writeStates`); the rest are zero.
   *
   * # Cost
   * O(n) for n slots, an allocation only when the number of rows changes; one upload.
   */
  write(count: number, fill: (target: Uint16Array) => void): void {
    const rows = tableRows(count);
    const size = rows * SLOT_TEXTURE_WIDTH * SLOT_STATE_COMPONENTS;
    if (this.data.length === size) {
      this.data.fill(0);
    } else {
      this.data = new Uint16Array(size);
    }
    fill(this.data);
    this.dirty = null;
    const gl = this.gl;
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(
      gl.TEXTURE_2D,
      0,
      gl.RGBA16UI,
      SLOT_TEXTURE_WIDTH,
      rows,
      0,
      gl.RGBA_INTEGER,
      gl.UNSIGNED_SHORT,
      this.data,
    );
    gl.bindTexture(gl.TEXTURE_2D, null);
  }

  /**
   * The state of a slot as held here (not read back from the GPU): the components of `SLOT_STATE_COMPONENTS`, a view of
   * the copy.
   *
   * # Preconditions
   * The slot lies within the rows of the last [`SlotStateTexture.write`].
   *
   * # Errors
   * Throws `ViewerBug` for a slot beyond them.
   */
  state(slot: number): Uint16Array {
    const base = slot * SLOT_STATE_COMPONENTS;
    check(slot >= 0 && base + SLOT_STATE_COMPONENTS <= this.data.length, `slot ${slot} beyond the states`);
    return this.data.subarray(base, base + SLOT_STATE_COMPONENTS);
  }

  /**
   * Sets the state of one slot in the copy held here; it reaches the GPU with the next [`SlotStateTexture.flush`].
   *
   * # Preconditions
   * The slot lies within the rows of the last [`SlotStateTexture.write`].
   *
   * # Errors
   * Throws `ViewerBug` for a slot beyond them.
   *
   * # Cost
   * Constant, no allocation.
   */
  set(slot: number, emphasis: number, look: number, thread: number, flags: number): void {
    const base = slot * SLOT_STATE_COMPONENTS;
    check(slot >= 0 && base + SLOT_STATE_COMPONENTS <= this.data.length, `slot ${slot} beyond the states`);
    this.data[base] = emphasis;
    this.data[base + SLOT_STATE_LOOK] = look;
    this.data[base + SLOT_STATE_THREAD] = thread;
    this.data[base + SLOT_STATE_FLAGS] = flags;
    const row = Math.floor(slot / SLOT_TEXTURE_WIDTH);
    this.dirty =
      this.dirty === null
        ? { first: row, last: row }
        : { first: Math.min(this.dirty.first, row), last: Math.max(this.dirty.last, row) };
  }

  /**
   * Uploads the rows that `set` changed since the last upload, in one call; nothing if there are none.
   *
   * # Cost
   * One upload of 8 KB per row from the first to the last changed one.
   */
  flush(): void {
    const dirty = this.dirty;
    if (dirty === null) {
      return;
    }
    const rowFloats = SLOT_TEXTURE_WIDTH * SLOT_STATE_COMPONENTS;
    const gl = this.gl;
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texSubImage2D(
      gl.TEXTURE_2D,
      0,
      0,
      dirty.first,
      SLOT_TEXTURE_WIDTH,
      dirty.last - dirty.first + 1,
      gl.RGBA_INTEGER,
      gl.UNSIGNED_SHORT,
      this.data.subarray(dirty.first * rowFloats, (dirty.last + 1) * rowFloats),
    );
    gl.bindTexture(gl.TEXTURE_2D, null);
    this.dirty = null;
  }

  /** Releases the texture. */
  dispose(): void {
    this.gl.deleteTexture(this.texture);
  }
}

/** Makes a texture that shaders read texel by texel. */
function texelTexture(gl: WebGL2RenderingContext): WebGLTexture {
  const texture = gl.createTexture();
  gl.bindTexture(gl.TEXTURE_2D, texture);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
  gl.bindTexture(gl.TEXTURE_2D, null);
  return texture;
}

/**
 * The most texels a table of the shaders holds on this device: as many rows of [`SLOT_TEXTURE_WIDTH`] texels as its
 * textures may have.
 */
export function tableRoom(gl: WebGL2RenderingContext): number {
  return SLOT_TEXTURE_WIDTH * Number(gl.getParameter(gl.MAX_TEXTURE_SIZE));
}

/** The rows of a table of `texels` texels: at least one, as a texture has. */
function tableRows(texels: number): number {
  return Math.max(1, Math.ceil(texels / SLOT_TEXTURE_WIDTH));
}

/**
 * The values of a face analysis over the triangles of a view's faces (see `layOutLattices`) as two textures of
 * [`SLOT_TEXTURE_WIDTH`] texels per row: per triangle its first node and level (`uLatticeTriangles`), and the numbers of
 * the nodes (`uLatticeNodes`). Invariant: each holds at least one row; a triangle beyond those uploaded has no values.
 */
export class LatticeTextures {
  /** The table of the triangles, read with `texelFetch` from an unsigned integer sampler. */
  readonly triangles: WebGLTexture;
  /** The table of the nodes. */
  readonly nodes: WebGLTexture;

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.triangles = texelTexture(gl);
    this.nodes = texelTexture(gl);
    const none = { triangles: new Uint32Array(0), nodes: new Float32Array(0) };
    this.upload({ ...none, triangleCount: 0, nodeCount: 0, components: 2 });
  }

  /**
   * Replaces the values.
   *
   * # Preconditions
   * The triangles and the nodes fit into the tables of the device ([`tableRoom`]).
   *
   * # Cost
   * Two uploads and two allocations of whole rows: 8 bytes per triangle and 4 per number of a node.
   */
  upload(layout: LatticeLayout): void {
    const gl = this.gl;
    const triangleRows = tableRows(layout.triangleCount);
    const triangles = new Uint32Array(triangleRows * SLOT_TEXTURE_WIDTH * LATTICE_RECORD);
    triangles.set(layout.triangles);
    const nodeRows = tableRows(layout.nodeCount);
    const nodes = new Float32Array(nodeRows * SLOT_TEXTURE_WIDTH * layout.components);
    nodes.set(layout.nodes);
    const [inner, format] = layout.components === 2 ? [gl.RG32F, gl.RG] : [gl.RGB32F, gl.RGB];
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    const w = SLOT_TEXTURE_WIDTH;
    gl.bindTexture(gl.TEXTURE_2D, this.triangles);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RG32UI, w, triangleRows, 0, gl.RG_INTEGER, gl.UNSIGNED_INT, triangles);
    gl.bindTexture(gl.TEXTURE_2D, this.nodes);
    gl.texImage2D(gl.TEXTURE_2D, 0, inner, w, nodeRows, 0, format, gl.FLOAT, nodes);
    gl.bindTexture(gl.TEXTURE_2D, null);
  }

  /** Releases the textures. */
  dispose(): void {
    this.gl.deleteTexture(this.triangles);
    this.gl.deleteTexture(this.nodes);
  }
}

/** The floats of a texel of a float table: red, green, blue and alpha. */
const TEXEL_FLOATS = 4;

/**
 * A table of records of floats for the shaders (the holes of the threads of a view, the looks): a float texture of
 * `recordTexels` texels per record, read with `texelFetch`, [`SLOT_TEXTURE_WIDTH`] texels per row, a record's texels
 * following each other over the ends of rows. Invariant: it holds at least one row.
 */
export class FloatTableTexture {
  readonly texture: WebGLTexture;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    /** The texels of a record. */
    private readonly recordTexels: number,
  ) {
    this.texture = texelTexture(gl);
    this.upload(new Float32Array(0), 0);
  }

  /**
   * Replaces the table with `count` records of `records`.
   *
   * # Preconditions
   * `records` holds `count` records of `recordTexels` texels of four floats.
   *
   * # Cost
   * One allocation of the rows and one upload: 16 bytes per texel.
   */
  upload(records: Float32Array, count: number): void {
    check(records.length === count * this.recordTexels * TEXEL_FLOATS, 'float table of the wrong length');
    const rows = tableRows(count * this.recordTexels);
    const data = new Float32Array(rows * SLOT_TEXTURE_WIDTH * TEXEL_FLOATS);
    data.set(records);
    const gl = this.gl;
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA32F, SLOT_TEXTURE_WIDTH, rows, 0, gl.RGBA, gl.FLOAT, data);
    gl.bindTexture(gl.TEXTURE_2D, null);
  }

  /** Releases the texture. */
  dispose(): void {
    this.gl.deleteTexture(this.texture);
  }
}
