// A pool of triangles on the GPU for many meshes that change one by one: the cage's faces (flat shaded, one state per
// face) and the pieces of a SubD surface (millions of triangles). One buffer holds the meshes one after the other, one
// record per corner, so that the shading of the model's faces draws them unchanged; a mesh that changes is written
// where it lies, and the whole pool is drawn by one call.
import { check, element } from '../bug';
import { createVertexArray } from './gl/resources';
import type { TriangleSource } from './gpu-buffers';
import {
  ATTRIBUTE_NORMAL,
  ATTRIBUTE_POSITION,
  ATTRIBUTE_SIDE_0,
  ATTRIBUTE_SIDE_1,
  ATTRIBUTE_SIDE_2,
  ATTRIBUTE_SLOT,
} from './shaders/common';

/** The floats of the position and of the normal of a corner. */
const VECTOR_FLOATS = 3;

/** The floats of a corner record without a slot: position and normal. */
export const POOL_PLAIN_CORNER_FLOATS = 2 * VECTOR_FLOATS;

/** The floats of a corner record with a slot: position, normal and the slot of the mesh in its states. */
export const POOL_SLOTTED_CORNER_FLOATS = POOL_PLAIN_CORNER_FLOATS + 1;

/** The corners of a triangle: every mesh in the pool is a whole number of triangles. */
const TRIANGLE_CORNERS = 3;

/**
 * How much the pool grows when it is full, as a factor on its size: a growth by half keeps the copies of the whole
 * pool to a few over any number of added meshes, without taking much more memory than the meshes need.
 */
const GROWTH = 1.5;

/** The least size of a pool's buffer, in corners: enough for a few small meshes, so that the first ones need no growth. */
const MIN_CAPACITY = 1024;

/**
 * The share of the used range that may be holes (ranges of removed meshes) before the pool packs its meshes: beyond
 * it more than half of what the draw call goes over is wasted.
 */
const MAX_HOLE_SHARE = 0.5;

/** Where a mesh lies in the pool, in corners. */
interface Range {
  readonly first: number;
  readonly corners: number;
}

/**
 * A pool of triangle meshes by key. Invariants: the ranges of the meshes lie within `[0, top)`, do not overlap, and
 * begin and end at corners of whole triangles; what lies between them within `[0, top)` is zero (triangles without
 * area, which draw nothing); `top` ≤ the capacity of the buffer. Draws with the face programs: the sides and sags of the corner data are
 * zero (a mesh is shaded by its interpolated normals), and a pool without slots gives every corner slot 0.
 */
export class TrianglePool implements TriangleSource {
  private buffer: WebGLBuffer;
  private vertexArray: WebGLVertexArrayObject;
  private capacity = 0;
  private top = 0;
  private live = 0;
  private readonly ranges = new Map<number, Range>();
  private zeros = new Float32Array(0);
  private readonly cornerFloats: number;

  constructor(
    private readonly gl: WebGL2RenderingContext,
    /** Whether a corner carries the slot of its mesh in the states, else slot 0. */
    private readonly slotted: boolean,
  ) {
    this.cornerFloats = slotted ? POOL_SLOTTED_CORNER_FLOATS : POOL_PLAIN_CORNER_FLOATS;
    this.buffer = gl.createBuffer();
    this.vertexArray = this.makeVertexArray(this.buffer);
  }

  /** The floats of a corner record. */
  get floatsPerCorner(): number {
    return this.cornerFloats;
  }

  /** The number of corners drawn: those of the meshes and the holes between them. */
  get count(): number {
    return this.top;
  }

  /** The number of corners of the meshes in the pool. */
  get liveCorners(): number {
    return this.live;
  }

  /** The number of corners the buffer holds. */
  get capacityCorners(): number {
    return this.capacity;
  }

  /** The number of meshes in the pool. */
  get meshes(): number {
    return this.ranges.size;
  }

  /** Whether a mesh with the key is in the pool. */
  has(key: number): boolean {
    return this.ranges.has(key);
  }

  /** Where the mesh with the key lies, in corners from the start, or none. */
  firstCorner(key: number): number | undefined {
    return this.ranges.get(key)?.first;
  }

  /**
   * Removes every mesh and makes room for `corners` corners.
   *
   * # Cost
   * One allocation of the buffer on the GPU, none on the CPU.
   */
  clear(corners = 0): void {
    this.ranges.clear();
    this.top = 0;
    this.live = 0;
    this.allocate(Math.max(MIN_CAPACITY, corners));
  }

  /**
   * Replaces every mesh with the meshes of `data`, which follow each other: the mesh with the key `i` has `sizes[i]`
   * corners.
   *
   * # Preconditions
   * `data` holds the records of all the meshes in order; each size is a multiple of three.
   *
   * # Errors
   * Throws `ViewerBug` otherwise.
   *
   * # Cost
   * One upload of the data; no copy of it.
   */
  load(sizes: ArrayLike<number>, data: Float32Array): void {
    this.ranges.clear();
    let first = 0;
    for (let key = 0; key < sizes.length; key++) {
      const corners = element(sizes, key);
      check(corners % TRIANGLE_CORNERS === 0, 'a mesh of whole triangles');
      this.ranges.set(key, { first, corners });
      first += corners;
    }
    check(data.length === first * this.cornerFloats, 'a record per corner');
    const gl = this.gl;
    const fresh = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, fresh);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.replaceBuffer(fresh, first);
    this.top = first;
    this.live = first;
  }

  /**
   * Puts a mesh into the pool: in place if a mesh of the key with as many corners is there, else at the end (the old
   * one, if any, becomes a hole).
   *
   * # Preconditions
   * `data` holds `cornerCount` records of [`TrianglePool.floatsPerCorner`] floats from its start; `cornerCount` is a
   * multiple of three.
   *
   * # Errors
   * Throws `ViewerBug` otherwise.
   *
   * # Cost
   * One upload of the mesh; when the pool is full it grows (a copy of its content on the GPU), or packs its meshes
   * when over [`MAX_HOLE_SHARE`] of its range are holes.
   */
  set(key: number, data: Float32Array, cornerCount: number): void {
    check(cornerCount % TRIANGLE_CORNERS === 0, 'a mesh of whole triangles');
    check(data.length >= cornerCount * this.cornerFloats, 'a record per corner');
    const used = data.subarray(0, cornerCount * this.cornerFloats);
    const old = this.ranges.get(key);
    if (old?.corners === cornerCount) {
      this.write(old.first, used);
      return;
    }
    if (old !== undefined) {
      this.remove(key);
    }
    this.reserveAtEnd(cornerCount);
    this.write(this.top, used);
    this.ranges.set(key, { first: this.top, corners: cornerCount });
    this.top += cornerCount;
    this.live += cornerCount;
  }

  /**
   * Removes the mesh with the key; its range becomes a hole (zeros), or free space if it was the last.
   *
   * # Preconditions
   * The mesh is in the pool.
   *
   * # Errors
   * Throws `ViewerBug` otherwise.
   *
   * # Cost
   * One upload of zeros over the range, none if it was the last.
   */
  remove(key: number): void {
    const range = this.ranges.get(key);
    check(range !== undefined, `no mesh ${key} in the pool`);
    this.ranges.delete(key);
    this.live -= range.corners;
    if (range.first + range.corners === this.top) {
      this.top = range.first;
      return;
    }
    const floats = range.corners * this.cornerFloats;
    if (this.zeros.length < floats) {
      this.zeros = new Float32Array(floats);
    }
    this.write(range.first, this.zeros.subarray(0, floats));
  }

  /** Draws all corners, the holes too, as `mode` with the bound program. */
  draw(mode: GLenum): void {
    if (this.top === 0) {
      return;
    }
    const gl = this.gl;
    // What the corner records leave out is the same for every corner: no side data, and without slots the slot 0.
    gl.vertexAttrib4f(ATTRIBUTE_SIDE_0, 0, 0, 0, 0);
    gl.vertexAttrib4f(ATTRIBUTE_SIDE_1, 0, 0, 0, 0);
    gl.vertexAttrib4f(ATTRIBUTE_SIDE_2, 0, 0, 0, 0);
    if (!this.slotted) {
      gl.vertexAttrib1f(ATTRIBUTE_SLOT, 0);
    }
    gl.bindVertexArray(this.vertexArray);
    gl.drawArrays(mode, 0, this.top);
    gl.bindVertexArray(null);
  }

  /** Releases the buffer and the vertex array. */
  dispose(): void {
    this.gl.deleteVertexArray(this.vertexArray);
    this.gl.deleteBuffer(this.buffer);
  }

  private makeVertexArray(buffer: WebGLBuffer): WebGLVertexArrayObject {
    return createVertexArray(this.gl, [
      {
        buffer,
        stride: this.cornerFloats,
        attributes: [
          { location: ATTRIBUTE_POSITION, size: VECTOR_FLOATS, offset: 0 },
          { location: ATTRIBUTE_NORMAL, size: VECTOR_FLOATS, offset: VECTOR_FLOATS },
          ...(this.slotted ? [{ location: ATTRIBUTE_SLOT, size: 1, offset: POOL_PLAIN_CORNER_FLOATS }] : []),
        ],
      },
    ]);
  }

  /** Writes floats into the buffer at a corner. */
  private write(first: number, data: Float32Array): void {
    const gl = this.gl;
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.bufferSubData(gl.ARRAY_BUFFER, first * this.cornerFloats * Float32Array.BYTES_PER_ELEMENT, data);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
  }

  /** The bytes of a number of corners. */
  private bytes(corners: number): number {
    return corners * this.cornerFloats * Float32Array.BYTES_PER_ELEMENT;
  }

  /** Allocates a buffer of `corners` corners, zero, replacing the old one and its content. */
  private allocate(corners: number): void {
    const gl = this.gl;
    const fresh = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, fresh);
    gl.bufferData(gl.ARRAY_BUFFER, this.bytes(corners), gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.replaceBuffer(fresh, corners);
  }

  /** Makes `fresh` the buffer, with its vertex array; the old ones are released. */
  private replaceBuffer(fresh: WebGLBuffer, corners: number): void {
    this.gl.deleteVertexArray(this.vertexArray);
    this.gl.deleteBuffer(this.buffer);
    this.buffer = fresh;
    this.vertexArray = this.makeVertexArray(fresh);
    this.capacity = corners;
  }

  /** Makes room for `corners` corners after `top`: packs the meshes if holes waste much, else grows the buffer. */
  private reserveAtEnd(corners: number): void {
    const holes = this.top - this.live;
    if (holes > this.top * MAX_HOLE_SHARE) {
      this.pack();
    }
    if (this.top + corners > this.capacity) {
      this.grow(Math.max(this.top + corners, Math.ceil(this.capacity * GROWTH), MIN_CAPACITY));
    }
  }

  /** Copies the first `used` corners of the buffer into a new one of `capacity` corners, ranges kept. */
  private grow(capacity: number): void {
    const gl = this.gl;
    const fresh = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, fresh);
    gl.bufferData(gl.ARRAY_BUFFER, this.bytes(capacity), gl.STATIC_DRAW);
    gl.bindBuffer(gl.COPY_READ_BUFFER, this.buffer);
    gl.copyBufferSubData(gl.COPY_READ_BUFFER, gl.ARRAY_BUFFER, 0, 0, this.bytes(this.top));
    gl.bindBuffer(gl.COPY_READ_BUFFER, null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.replaceBuffer(fresh, capacity);
  }

  /** Moves the meshes together, in their order in the buffer, into a new buffer of the same size: no holes remain. */
  private pack(): void {
    const gl = this.gl;
    const fresh = gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, fresh);
    gl.bufferData(gl.ARRAY_BUFFER, this.bytes(this.capacity), gl.STATIC_DRAW);
    gl.bindBuffer(gl.COPY_READ_BUFFER, this.buffer);
    const ordered = [...this.ranges.entries()].toSorted(([, a], [, b]) => a.first - b.first);
    // Meshes that lie against each other are copied as one run.
    let runFrom = 0;
    let runTo = 0;
    let runCorners = 0;
    let to = 0;
    for (const [key, range] of ordered) {
      if (runCorners > 0 && runFrom + runCorners === range.first) {
        runCorners += range.corners;
      } else {
        this.copyRun(runFrom, runTo, runCorners);
        runFrom = range.first;
        runTo = to;
        runCorners = range.corners;
      }
      this.ranges.set(key, { first: to, corners: range.corners });
      to += range.corners;
    }
    this.copyRun(runFrom, runTo, runCorners);
    gl.bindBuffer(gl.COPY_READ_BUFFER, null);
    gl.bindBuffer(gl.ARRAY_BUFFER, null);
    this.top = to;
    this.replaceBuffer(fresh, this.capacity);
  }

  /** Copies `corners` corners from the buffer bound for reading to the one bound for writing; nothing for none. */
  private copyRun(from: number, to: number, corners: number): void {
    if (corners > 0) {
      const gl = this.gl;
      gl.copyBufferSubData(gl.COPY_READ_BUFFER, gl.ARRAY_BUFFER, this.bytes(from), this.bytes(to), this.bytes(corners));
    }
  }
}
