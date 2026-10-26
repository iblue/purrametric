// Matrices applied to points, for the tests that check what a matrix does.
import type { Vec3 } from '../api';
import { element } from '../bug';
import type { Mat4 } from '../math/mat4';

/** The point `p` transformed by the column-major matrix `m` (w = 1, no perspective division). */
export function transformPoint(m: Mat4, p: Vec3): Vec3 {
  const e = (i: number): number => element(m, i);
  return [
    e(0) * p[0] + e(4) * p[1] + e(8) * p[2] + e(12),
    e(1) * p[0] + e(5) * p[1] + e(9) * p[2] + e(13),
    e(2) * p[0] + e(6) * p[1] + e(10) * p[2] + e(14),
  ];
}
