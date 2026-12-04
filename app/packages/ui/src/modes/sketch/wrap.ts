// The Faces of an open Surface Sketch as the sketch lies on them wrapped: the laid mesh the kernel sends, which gives
// every corner its point on the Faces and its point in the flat on the main turn, read in both directions. A point of
// the flat lies on the Faces where a triangle of the flat holds it, at the same weights of the triangle's corners on
// the Faces; a point on the Faces lies in the flat at the weights it has in its triangle there. Within a triangle both
// are affine, so a straight piece of the flat is straight on the Faces up to the sides of the triangles it crosses.
// The kernel decided every place; this only interpolates within its triangles, as the view does when it draws them.
import type { LaidFacesView, NameId, Revived } from '@purrametric/protocol';
import type { Vec3 } from '@purrametric/viewer/api';

import type { Planar } from './planar';

/**
 * How far below zero a weight of a corner may lie for a point still to count as inside a triangle of the flat: the
 * corners are single precision, whose rounding (a relative 6e-8) moves a side two triangles share by less, so that a
 * point on the side lies inside both and no gap opens between them.
 */
export const INSIDE_WEIGHT = 1e-6;

/**
 * The largest gap, as a share of a segment, between where it leaves one triangle and enters the next for the two to
 * count as one run on the Faces: the rounding of a side the triangles share (see [`INSIDE_WEIGHT`]).
 */
export const RUN_GAP = 1e-6;

/**
 * The side of the one cell of the grid of a flat without area (no triangles, or all of them on a line): any side
 * serves, as that cell holds every triangle.
 */
const DEGENERATE_CELL = 1;

/** A point of a straight piece of the flat on the Faces: `t` is its share of the piece from its start. */
export interface WrappedPoint {
  readonly t: number;
  /** Its point on the Faces, in world coordinates. */
  readonly point: Vec3;
}

/**
 * The Faces of an open Surface Sketch, laid into the flat on the main turn.
 *
 * Invariant (established by `Wrapping.of`): every triangle of the laid Faces is listed in each cell of the grid that its
 * box in the flat overlaps, and in no other; the grid covers the box of the main turn.
 */
export class Wrapping {
  /** The laid Faces. */
  readonly #faces: readonly Revived<LaidFacesView>['faces'][number][];
  /** Per triangle: the place of its Face in `#faces`. */
  readonly #faceOf: Uint32Array;
  /** Per triangle: its three corners, as indices into the corners of its Face. */
  readonly #corners: Uint32Array;
  /** The first triangle of each Face, by the place of the Face: a hit's triangle of a Face counts from it. */
  readonly #firstOf: ReadonlyMap<NameId, number>;
  /** The lower corner of the grid in the flat. */
  readonly #min: Planar;
  /** The side of a cell. */
  readonly #cell: number;
  readonly #columns: number;
  readonly #rows: number;
  /** The triangles in each cell, row by row. */
  readonly #cells: readonly (readonly number[])[];

  private constructor(faces: Revived<LaidFacesView>['faces']) {
    this.#faces = faces;
    let count = 0;
    const firstOf = new Map<NameId, number>();
    for (const face of faces) {
      firstOf.set(face.face, count);
      count += face.triangles.length / 3;
    }
    this.#firstOf = firstOf;
    this.#faceOf = new Uint32Array(count);
    this.#corners = new Uint32Array(3 * count);
    const min: [number, number] = [Infinity, Infinity];
    const max: [number, number] = [-Infinity, -Infinity];
    let triangle = 0;
    faces.forEach((face, place) => {
      for (let i = 0; i + 2 < face.triangles.length; i += 3, triangle += 1) {
        this.#faceOf[triangle] = place;
        for (let k = 0; k < 3; k += 1) {
          const corner = face.triangles[i + k] ?? 0;
          this.#corners[3 * triangle + k] = corner;
          const [x, y] = flatOf(face.flat, corner);
          min[0] = Math.min(min[0], x);
          min[1] = Math.min(min[1], y);
          max[0] = Math.max(max[0], x);
          max[1] = Math.max(max[1], y);
        }
      }
    });
    // About one triangle per cell: as many cells as triangles over the box, square ones.
    const width = count === 0 ? 0 : Math.max(max[0] - min[0], 0);
    const height = count === 0 ? 0 : Math.max(max[1] - min[1], 0);
    const area = width * height;
    const side = Math.max(width, height);
    this.#cell = area > 0 ? Math.sqrt(area / count) : side > 0 ? side : DEGENERATE_CELL;
    this.#min = count === 0 ? [0, 0] : min;
    this.#columns = Math.max(1, Math.ceil(width / this.#cell));
    this.#rows = Math.max(1, Math.ceil(height / this.#cell));
    const cells: number[][] = Array.from({ length: this.#columns * this.#rows }, () => []);
    for (let t = 0; t < count; t += 1) {
      const [lo, hi] = this.#boxOf(t);
      const [c0, r0] = this.#cellAt(lo);
      const [c1, r1] = this.#cellAt(hi);
      for (let r = r0; r <= r1; r += 1) {
        for (let c = c0; c <= c1; c += 1) {
          cells[r * this.#columns + c]?.push(t);
        }
      }
    }
    this.#cells = cells;
  }

  /**
   * The Faces `laid` laid into the flat, read for the sketch wrapped.
   *
   * # Cost
   * O(triangles) time and memory: the grid holds each triangle in about one cell.
   */
  static of(laid: Revived<LaidFacesView>): Wrapping {
    return new Wrapping(laid.faces);
  }

  /**
   * The point of the main turn of the flat that the point `point` on the Face `face` lies at, `point` lying in the
   * triangle `triangle` of the Face's laid mesh (by its place among the triangles of the Face, as the view hits it);
   * none for a Face the sketch does not lie on, a triangle the Face does not have, or one without area.
   *
   * # Cost
   * O(1).
   */
  flatAt(face: NameId, triangle: number, point: Vec3): Planar | null {
    const first = this.#firstOf.get(face);
    if (first === undefined || triangle < 0) {
      return null;
    }
    const t = first + triangle;
    if (t >= this.#faceOf.length || this.#faceOf[t] !== this.#faceOf[first]) {
      return null;
    }
    const laid = this.#cornersOf(t);
    const weights = weightsIn3d(
      laid.map((corner) => this.#positionOf(t, corner)),
      point,
    );
    if (weights === null) {
      return null;
    }
    return this.#flatAtWeights(t, weights);
  }

  /**
   * The point on the Faces at the point `q` of the main turn of the flat, by the first triangle that holds it; none
   * where no triangle does (beyond the Faces, or in a hole of them).
   *
   * # Cost
   * O(triangles in the cell of `q`, or of the cell at the border of the grid nearest to it): about one.
   */
  onFaces(q: Planar): Vec3 | null {
    const [column, row] = this.#cellAt(q);
    for (const t of this.#cells[row * this.#columns + column] ?? []) {
      const weights = this.#weightsInFlat(t, q);
      if (weights !== null && inside(weights)) {
        return this.#pointAtWeights(t, weights);
      }
    }
    return null;
  }

  /**
   * The straight piece of the main turn of the flat from `a` to `b` on the Faces, as runs of points: within a triangle
   * a run is straight, so it has a point where the piece enters a triangle and where it leaves it, and the runs break
   * where the piece leaves the Faces. A piece of no length is the one point `onFaces` gives, or none.
   *
   * # Cost
   * O(cells the piece crosses + triangles listed in them), a few allocations per triangle crossed.
   */
  runs(a: Planar, b: Planar): readonly (readonly WrappedPoint[])[] {
    if (a[0] === b[0] && a[1] === b[1]) {
      const point = this.onFaces(a);
      return point === null ? [] : [[{ t: 0, point }]];
    }
    const spans: { readonly t0: number; readonly t1: number; readonly triangle: number }[] = [];
    const seen = new Set<number>();
    for (const cell of this.#cellsAlong(a, b)) {
      for (const t of this.#cells[cell] ?? []) {
        if (seen.has(t)) {
          continue;
        }
        seen.add(t);
        const span = this.#clip(t, a, b);
        if (span !== null) {
          spans.push({ t0: span[0], t1: span[1], triangle: t });
        }
      }
    }
    spans.sort((x, y) => x.t0 - y.t0);
    const runs: WrappedPoint[][] = [];
    let run: WrappedPoint[] = [];
    let end = -Infinity;
    const at = (triangle: number, t: number): WrappedPoint => {
      const q: Planar = [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
      const weights = this.#weightsInFlat(triangle, q) ?? [1, 0, 0];
      return { t, point: this.#pointAtWeights(triangle, weights) };
    };
    for (const span of spans) {
      if (span.t1 <= end) {
        continue;
      }
      if (span.t0 > end + RUN_GAP && run.length > 0) {
        runs.push(run);
        run = [];
      }
      const start = Math.max(span.t0, end);
      if (run.length === 0 || start > end) {
        run.push(at(span.triangle, start));
      }
      run.push(at(span.triangle, span.t1));
      end = span.t1;
    }
    if (run.length > 0) {
      runs.push(run);
    }
    return runs;
  }

  /** The corners of the triangle `t`, as indices into the corners of its Face. */
  #cornersOf(t: number): readonly [number, number, number] {
    return [this.#corners[3 * t] ?? 0, this.#corners[3 * t + 1] ?? 0, this.#corners[3 * t + 2] ?? 0];
  }

  /** The laid Face of the triangle `t`. */
  #faceOfTriangle(t: number): Revived<LaidFacesView>['faces'][number] {
    const face = this.#faces[this.#faceOf[t] ?? 0];
    if (face === undefined) {
      throw new Error(`triangle ${t} belongs to a Face of the laid mesh`);
    }
    return face;
  }

  /** The point on the Face of a corner of the triangle `t`. */
  #positionOf(t: number, corner: number): Vec3 {
    const { positions } = this.#faceOfTriangle(t);
    return [positions[3 * corner] ?? 0, positions[3 * corner + 1] ?? 0, positions[3 * corner + 2] ?? 0];
  }

  /** The weights of the corners of the triangle `t` at `q` in the flat; none for a triangle without area. */
  #weightsInFlat(t: number, q: Planar): readonly [number, number, number] | null {
    const { flat } = this.#faceOfTriangle(t);
    const [p0, p1, p2] = this.#cornersOf(t).map((corner) => flatOf(flat, corner));
    if (p0 === undefined || p1 === undefined || p2 === undefined) {
      return null;
    }
    const area = cross2(p0, p1, p2);
    if (area === 0) {
      return null;
    }
    return [cross2(q, p1, p2) / area, cross2(p0, q, p2) / area, cross2(p0, p1, q) / area];
  }

  /** The point of the flat at the weights `weights` of the corners of the triangle `t`. */
  #flatAtWeights(t: number, weights: readonly [number, number, number]): Planar {
    const { flat } = this.#faceOfTriangle(t);
    let x = 0;
    let y = 0;
    this.#cornersOf(t).forEach((corner, k) => {
      const [cx, cy] = flatOf(flat, corner);
      x += (weights[k] ?? 0) * cx;
      y += (weights[k] ?? 0) * cy;
    });
    return [x, y];
  }

  /** The point on the Faces at the weights `weights` of the corners of the triangle `t`. */
  #pointAtWeights(t: number, weights: readonly [number, number, number]): Vec3 {
    const point = [0, 0, 0];
    this.#cornersOf(t).forEach((corner, k) => {
      const position = this.#positionOf(t, corner);
      for (let axis = 0; axis < 3; axis += 1) {
        point[axis] = (point[axis] ?? 0) + (weights[k] ?? 0) * (position[axis] ?? 0);
      }
    });
    return [point[0] ?? 0, point[1] ?? 0, point[2] ?? 0];
  }

  /**
   * The share of the piece from `a` to `b` inside the triangle `t` of the flat, as the shares where it enters and leaves
   * it within [0, 1]; none if it misses the triangle or only touches it.
   */
  #clip(t: number, a: Planar, b: Planar): readonly [number, number] | null {
    const { flat } = this.#faceOfTriangle(t);
    const corners = this.#cornersOf(t).map((corner) => flatOf(flat, corner));
    const [p0, p1, p2] = corners;
    if (p0 === undefined || p1 === undefined || p2 === undefined) {
      return null;
    }
    const area = cross2(p0, p1, p2);
    if (area === 0) {
      return null;
    }
    // Inside is to the left of each side of a counter-clockwise triangle, to the right of a clockwise one. The weights
    // at a and b against each side are affine along the piece, so each side bounds the share from one end.
    let lo = 0;
    let hi = 1;
    for (let k = 0; k < 3; k += 1) {
      const from = corners[k] ?? p0;
      const to = corners[(k + 1) % 3] ?? p0;
      const wa = cross2(from, to, a) / area;
      const wb = cross2(from, to, b) / area;
      const change = wb - wa;
      if (change === 0) {
        if (wa < -INSIDE_WEIGHT) {
          return null;
        }
        continue;
      }
      const crossing = (-INSIDE_WEIGHT - wa) / change;
      if (change > 0) {
        lo = Math.max(lo, crossing);
      } else {
        hi = Math.min(hi, crossing);
      }
    }
    return hi > lo ? [lo, hi] : null;
  }

  /** The box in the flat of the triangle `t`: its lower and upper corner. */
  #boxOf(t: number): readonly [Planar, Planar] {
    const { flat } = this.#faceOfTriangle(t);
    const points = this.#cornersOf(t).map((corner) => flatOf(flat, corner));
    const xs = points.map((p) => p[0]);
    const ys = points.map((p) => p[1]);
    return [
      [Math.min(...xs), Math.min(...ys)],
      [Math.max(...xs), Math.max(...ys)],
    ];
  }

  /** The column and row of the cell that holds `q`, the outer cells holding what lies beyond them. */
  #cellAt(q: Planar): readonly [number, number] {
    const column = Math.floor((q[0] - this.#min[0]) / this.#cell);
    const row = Math.floor((q[1] - this.#min[1]) / this.#cell);
    return [Math.min(Math.max(column, 0), this.#columns - 1), Math.min(Math.max(row, 0), this.#rows - 1)];
  }

  /** The cells the piece from `a` to `b` passes through, each once, by stepping from cell to cell along it. */
  #cellsAlong(a: Planar, b: Planar): readonly number[] {
    const cells: number[] = [];
    const [ax, ay] = [(a[0] - this.#min[0]) / this.#cell, (a[1] - this.#min[1]) / this.#cell];
    const [bx, by] = [(b[0] - this.#min[0]) / this.#cell, (b[1] - this.#min[1]) / this.#cell];
    // Only the part of the piece within the grid passes cells; it is found by the shares where it enters and leaves.
    const [dx, dy] = [bx - ax, by - ay];
    let lo = 0;
    let hi = 1;
    for (const [start, change, size] of [
      [ax, dx, this.#columns],
      [ay, dy, this.#rows],
    ] as const) {
      if (change === 0) {
        if (start < 0 || start > size) {
          return cells;
        }
        continue;
      }
      const [enter, leave] = [(0 - start) / change, (size - start) / change];
      lo = Math.max(lo, Math.min(enter, leave));
      hi = Math.min(hi, Math.max(enter, leave));
    }
    if (hi < lo) {
      return cells;
    }
    let column = cellOf(ax + lo * dx, this.#columns);
    let row = cellOf(ay + lo * dy, this.#rows);
    const lastColumn = cellOf(ax + hi * dx, this.#columns);
    const lastRow = cellOf(ay + hi * dy, this.#rows);
    const stepX = Math.sign(dx);
    const stepY = Math.sign(dy);
    // The share along the piece at which it crosses the next line of the grid in x and in y, and the share between two
    // such lines.
    let tx = nextLine(ax, dx, column, stepX);
    let ty = nextLine(ay, dy, row, stepY);
    const deltaX = stepX === 0 ? Infinity : Math.abs(1 / dx);
    const deltaY = stepY === 0 ? Infinity : Math.abs(1 / dy);
    const limit = this.#columns + this.#rows;
    for (let steps = 0; steps <= limit; steps += 1) {
      cells.push(row * this.#columns + column);
      if (column === lastColumn && row === lastRow) {
        break;
      }
      if (tx < ty) {
        column += stepX;
        tx += deltaX;
      } else {
        row += stepY;
        ty += deltaY;
      }
      if (column < 0 || column >= this.#columns || row < 0 || row >= this.#rows) {
        break;
      }
    }
    return cells;
  }
}

/** The cell of the grid at the coordinate `value` in cells, clamped to the `size` cells along it. */
function cellOf(value: number, size: number): number {
  return Math.min(Math.max(Math.floor(value), 0), size - 1);
}

/**
 * The share along a piece from `start` (in cells) changing by `change` over the piece at which it crosses the next
 * line of the grid from the cell `cell` in the direction `step` (its sign); none (infinity) if it does not move.
 */
function nextLine(start: number, change: number, cell: number, step: number): number {
  return step === 0 ? Infinity : (cell + (step > 0 ? 1 : 0) - start) / change;
}

/** The dot product of two vectors of space. */
function dot(u: readonly number[], v: readonly number[]): number {
  return (u[0] ?? 0) * (v[0] ?? 0) + (u[1] ?? 0) * (v[1] ?? 0) + (u[2] ?? 0) * (v[2] ?? 0);
}

/** The point in the flat of a corner: `x, y` per corner in `flat`. */
function flatOf(flat: ArrayLike<number>, corner: number): Planar {
  return [flat[2 * corner] ?? 0, flat[2 * corner + 1] ?? 0];
}

/** Twice the signed area of the triangle `a, b, c` of the plane: positive counter-clockwise. */
function cross2(a: Planar, b: Planar, c: Planar): number {
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

/** Whether weights of the corners of a triangle describe a point inside it (see [`INSIDE_WEIGHT`]). */
function inside(weights: readonly [number, number, number]): boolean {
  return weights.every((weight) => weight >= -INSIDE_WEIGHT);
}

/**
 * The weights of the corners `corners` of a triangle in space at a point of its plane; none for a triangle without
 * area.
 */
function weightsIn3d(corners: readonly Vec3[], point: Vec3): readonly [number, number, number] | null {
  const [c0, c1, c2] = corners;
  if (c0 === undefined || c1 === undefined || c2 === undefined) {
    return null;
  }
  const v0 = [c1[0] - c0[0], c1[1] - c0[1], c1[2] - c0[2]];
  const v1 = [c2[0] - c0[0], c2[1] - c0[1], c2[2] - c0[2]];
  const v2 = [point[0] - c0[0], point[1] - c0[1], point[2] - c0[2]];
  const [d00, d01, d11, d20, d21] = [dot(v0, v0), dot(v0, v1), dot(v1, v1), dot(v2, v0), dot(v2, v1)];
  const denominator = d00 * d11 - d01 * d01;
  if (denominator === 0) {
    return null;
  }
  const w1 = (d11 * d20 - d01 * d21) / denominator;
  const w2 = (d00 * d21 - d01 * d20) / denominator;
  return [1 - w1 - w2, w1, w2];
}
