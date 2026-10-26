// The GPU's copies of the geometry: interleaved vertex buffers with their vertex arrays, and the textures of the slot
// states through which the shaders look up each object's emphasis and material.
import {
  CORNER_NORMAL,
  CORNER_POSITION,
  CORNER_SIDE_0,
  CORNER_SIDE_1,
  CORNER_SIDE_2,
  CORNER_SLOT,
  CORNER_STRIDE,
} from '../scene/face-corners';
import { SLOT_STATE_BYTES, SLOT_VERTEX_SLOT, SLOT_VERTEX_STRIDE } from '../scene/view-geometry';
import { createVertexArray } from './gl/resources';
import {
  ATTRIBUTE_NORMAL,
  ATTRIBUTE_POSITION,
  ATTRIBUTE_SIDE_0,
  ATTRIBUTE_SIDE_1,
  ATTRIBUTE_SIDE_2,
  ATTRIBUTE_SLOT,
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

/** Which records a vertex buffer holds. */
export type VertexLayout = 'corners' | 'slotVertices';

/** One interleaved vertex buffer with its vertex array. Invariant: `count` records lie in the buffer. */
export class VertexBuffer {
  private readonly buffer: WebGLBuffer;
  /** The vertex array, bound for drawing. */
  readonly vertexArray: WebGLVertexArrayObject;
  private records = 0;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    layout: VertexLayout,
  ) {
    this.buffer = gl.createBuffer();
    this.vertexArray =
      layout === 'corners'
        ? createVertexArray(gl, this.buffer, CORNER_STRIDE, CORNER_ATTRIBUTES)
        : createVertexArray(gl, this.buffer, SLOT_VERTEX_STRIDE, SLOT_VERTEX_ATTRIBUTES);
  }

  /** The number of records (vertices) in the buffer. */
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

  /** Draws all records as `mode` (e.g. triangles or lines) with the bound program. */
  draw(mode: GLenum): void {
    if (this.records === 0) {
      return;
    }
    this.gl.bindVertexArray(this.vertexArray);
    this.gl.drawArrays(mode, 0, this.records);
    this.gl.bindVertexArray(null);
  }

  /** Releases the buffer and the vertex array. */
  dispose(): void {
    this.gl.deleteVertexArray(this.vertexArray);
    this.gl.deleteBuffer(this.buffer);
  }
}

/**
 * The states of the slots of a set of objects: a texture of two unsigned bytes per slot (emphasis code, material
 * index), [`SLOT_TEXTURE_WIDTH`] slots per row. Invariant: it holds at least one row.
 *
 * A change of emphasis (every hover) rewrites two bytes per object instead of the vertex data. Rejected: the state as
 * a vertex attribute, which a hover would rewrite for every corner of the view (a few megabytes for a large part).
 */
export class SlotStateTexture {
  /** The texture, read with `texelFetch` from an unsigned integer sampler. */
  readonly texture: WebGLTexture;
  private data = new Uint8Array(SLOT_TEXTURE_WIDTH * SLOT_STATE_BYTES);

  constructor(private readonly gl: WebGL2RenderingContext) {
    this.texture = gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    gl.bindTexture(gl.TEXTURE_2D, null);
    this.write(0, () => undefined);
  }

  /**
   * Replaces the states of `count` slots with what `fill` writes into the given bytes (two per slot, see
   * `SlotTable.writeStates`); the rest are zero.
   *
   * # Cost
   * O(n) for n slots, an allocation only when the number of rows changes; one upload.
   */
  write(count: number, fill: (target: Uint8Array) => void): void {
    const rows = Math.max(1, Math.ceil(count / SLOT_TEXTURE_WIDTH));
    const size = rows * SLOT_TEXTURE_WIDTH * SLOT_STATE_BYTES;
    if (this.data.length === size) {
      this.data.fill(0);
    } else {
      this.data = new Uint8Array(size);
    }
    fill(this.data);
    const gl = this.gl;
    gl.bindTexture(gl.TEXTURE_2D, this.texture);
    gl.pixelStorei(gl.UNPACK_ALIGNMENT, 1);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RG8UI, SLOT_TEXTURE_WIDTH, rows, 0, gl.RG_INTEGER, gl.UNSIGNED_BYTE, this.data);
    gl.bindTexture(gl.TEXTURE_2D, null);
  }

  /** Releases the texture. */
  dispose(): void {
    this.gl.deleteTexture(this.texture);
  }
}
