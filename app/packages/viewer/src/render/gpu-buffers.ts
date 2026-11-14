// The GPU's copies of the geometry: interleaved vertex buffers with their vertex arrays, the textures of the slot
// states through which the shaders look up each object's emphasis, look and thread, and the tables of floats the
// shaders read by record (the holes of the threads, the looks).
import {
  CORNER_NORMAL,
  CORNER_POSITION,
  CORNER_SIDE_0,
  CORNER_SIDE_1,
  CORNER_SIDE_2,
  CORNER_SLOT,
  CORNER_STRIDE,
} from '../scene/face-corners';
import { SEGMENT_VERTICES, SLOT_STATE_COMPONENTS, SLOT_VERTEX_SLOT, SLOT_VERTEX_STRIDE } from '../scene/view-geometry';
import { check } from '../bug';
import { CORNER_VALUES } from '../scene/corner-values';
import { createVertexArray } from './gl/resources';
import {
  ATTRIBUTE_NORMAL,
  ATTRIBUTE_POSITION,
  ATTRIBUTE_SEGMENT_END,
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
  { location: ATTRIBUTE_SIDE_0, size: 3, offset: CORNER_SIDE_0 },
  { location: ATTRIBUTE_SIDE_1, size: 3, offset: CORNER_SIDE_1 },
  { location: ATTRIBUTE_SIDE_2, size: 3, offset: CORNER_SIDE_2 },
  { location: ATTRIBUTE_SLOT, size: 1, offset: CORNER_SLOT },
] as const;

/** The attributes of a vertex of flat geometry: position and slot. */
const SLOT_VERTEX_ATTRIBUTES = [
  { location: ATTRIBUTE_POSITION, size: 3, offset: 0 },
  { location: ATTRIBUTE_SLOT, size: 1, offset: SLOT_VERTEX_SLOT },
] as const;

/**
 * The attributes of a line segment, read once per instance: its start with the slot (the start's vertex record) and
 * its end (the position of the end's vertex record; both ends carry the same slot).
 */
const SEGMENT_ATTRIBUTES = [
  { location: ATTRIBUTE_POSITION, size: 3, offset: 0 },
  { location: ATTRIBUTE_SLOT, size: 1, offset: SLOT_VERTEX_SLOT },
  { location: ATTRIBUTE_SEGMENT_END, size: 3, offset: SLOT_VERTEX_STRIDE },
] as const;

/** The floats of a segment record: its two vertex records. */
const SEGMENT_STRIDE = SEGMENT_VERTICES * SLOT_VERTEX_STRIDE;

/** The corners of the quad a segment is drawn as, a triangle strip the line shader places by `gl_VertexID`. */
export const SEGMENT_QUAD_CORNERS = 4;

/** Which records a vertex buffer holds: corner records, or vertices of flat geometry. */
export type VertexLayout = 'corners' | 'slotVertices';

/**
 * One interleaved float buffer with its vertex array, the part vertex and segment buffers share. Invariant: `count`
 * records lie in the buffer.
 */
abstract class RecordBuffer {
  /** The buffer, which other vertex arrays may read alongside their own (see `CornerValueBuffer`). */
  readonly buffer: WebGLBuffer;
  /** The vertex array, bound for drawing. */
  protected readonly vertexArray: WebGLVertexArrayObject;
  private records = 0;

  constructor(
    protected readonly gl: WebGL2RenderingContext,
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
   * One upload of the data.
   */
  upload(data: Float32Array<ArrayBuffer>, count: number): void {
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.records = count;
  }

  /** Releases the buffer and the vertex array. */
  dispose(): void {
    this.gl.deleteVertexArray(this.vertexArray);
    this.gl.deleteBuffer(this.buffer);
  }
}

/** A buffer of vertices: corner records or vertices of flat geometry, one record per vertex. */
export class VertexBuffer extends RecordBuffer {
  constructor(gl: WebGL2RenderingContext, layout: VertexLayout) {
    super(gl, (buffer) =>
      layout === 'corners'
        ? createVertexArray(gl, [{ buffer, stride: CORNER_STRIDE, attributes: CORNER_ATTRIBUTES }])
        : createVertexArray(gl, [{ buffer, stride: SLOT_VERTEX_STRIDE, attributes: SLOT_VERTEX_ATTRIBUTES }]),
    );
  }

  /** Draws all vertices as `mode` (e.g. triangles) with the bound program. */
  draw(mode: GLenum): void {
    if (this.count === 0) {
      return;
    }
    this.gl.bindVertexArray(this.vertexArray);
    this.gl.drawArrays(mode, 0, this.count);
    this.gl.bindVertexArray(null);
  }
}

/**
 * A buffer of line segments, one record per segment (its two vertices, see `ViewGeometry.edgeSegments`), each drawn as
 * an instance of a quad that the line shader places on the screen.
 *
 * Rejected: `gl.LINES`, which WebGL draws one device pixel wide and, depending on the platform, with or without
 * multisampling, so that edges looked thin and stepped; and expanding every segment into a quad of four vertices on the
 * processor, which would store each end four times instead of once.
 */
export class SegmentBuffer extends RecordBuffer {
  constructor(gl: WebGL2RenderingContext) {
    super(gl, (buffer) =>
      createVertexArray(gl, [{ buffer, stride: SEGMENT_STRIDE, attributes: SEGMENT_ATTRIBUTES, perInstance: true }]),
    );
  }

  /** Draws all segments with the bound program, the line program. */
  draw(): void {
    if (this.count === 0) {
      return;
    }
    const gl = this.gl;
    gl.bindVertexArray(this.vertexArray);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, SEGMENT_QUAD_CORNERS, this.count);
    gl.bindVertexArray(null);
  }
}

/**
 * Values of a face analysis per corner record of a view's faces (see `expandCornerValues`), drawn with the corner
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
 * A change of emphasis (every hover) rewrites eight bytes per object instead of the vertex data. Rejected: the state as
 * a vertex attribute, which a hover would rewrite for every corner of the view (a few megabytes for a large part); and
 * bytes, which would limit a view to 256 looks.
 */
export class SlotStateTexture {
  /** The texture, read with `texelFetch` from an unsigned integer sampler. */
  readonly texture: WebGLTexture;
  private data = new Uint16Array(SLOT_TEXTURE_WIDTH * SLOT_STATE_COMPONENTS);

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.bindTexture(gl.TEXTURE_2D, null);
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
    const rows = Math.max(1, Math.ceil(count / SLOT_TEXTURE_WIDTH));
    const size = rows * SLOT_TEXTURE_WIDTH * SLOT_STATE_COMPONENTS;
    if (this.data.length === size) {
      this.data.fill(0);
    } else {
      this.data = new Uint16Array(size);
    }
    fill(this.data);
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

  /** Releases the texture. */
  dispose(): void {
    this.gl.deleteTexture(this.texture);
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
    this.texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.bindTexture(gl.TEXTURE_2D, null);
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
    const rows = Math.max(1, Math.ceil((count * this.recordTexels) / SLOT_TEXTURE_WIDTH));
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
