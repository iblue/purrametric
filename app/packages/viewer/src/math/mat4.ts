// 4×4 matrices in column-major order, the layout WebGL's uniforms expect.
import type { Vec3 } from '../api';
import { element } from '../bug';

/** A 4×4 matrix, column-major: element (row r, column c) at index `c * 4 + r`. Invariant: 16 elements. */
export type Mat4 = Float32Array<ArrayBuffer>;

/** The number of rows and columns. */
const SIZE = 4;

/** The product `a · b` (first `b`, then `a`). */
export function multiply(a: Mat4, b: Mat4): Mat4 {
  const out = new Float32Array(SIZE * SIZE);
  for (let c = 0; c < SIZE; c++) {
    for (let r = 0; r < SIZE; r++) {
      let sum = 0;
      for (let k = 0; k < SIZE; k++) {
        sum += element(a, k * SIZE + r) * element(b, c * SIZE + k);
      }
      out[c * SIZE + r] = sum;
    }
  }
  return out;
}

/** The matrix with the given columns of the rotation and the translation `t`. */
export function fromColumns(x: Vec3, y: Vec3, z: Vec3, t: Vec3): Mat4 {
  return new Float32Array([x[0], x[1], x[2], 0, y[0], y[1], y[2], 0, z[0], z[1], z[2], 0, t[0], t[1], t[2], 1]);
}

/** The upper left 3×3 block, column-major, e.g. the rotation of a view matrix. */
export function rotationBlock(m: Mat4): Float32Array<ArrayBuffer> {
  const e = (i: number): number => element(m, i);
  return new Float32Array([e(0), e(1), e(2), e(4), e(5), e(6), e(8), e(9), e(10)]);
}

/**
 * The point `p` transformed by the matrix `m`, with w = 1 and without a perspective division: exact for the affine
 * matrices of the viewer (views, orthographic projections, the shadow's projection).
 *
 * # Cost
 * Constant; one allocation.
 */
export function transformPoint(m: Mat4, p: Vec3): Vec3 {
  const e = (i: number): number => element(m, i);
  return [
    e(0) * p[0] + e(4) * p[1] + e(8) * p[2] + e(12),
    e(1) * p[0] + e(5) * p[1] + e(9) * p[2] + e(13),
    e(2) * p[0] + e(6) * p[1] + e(10) * p[2] + e(14),
  ];
}
