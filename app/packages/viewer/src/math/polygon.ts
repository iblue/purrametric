// Triangles of a polygon in space: how a face of a control cage (a polygon of three or more corners, planar or not) is
// split into the triangles that are drawn and hit by rays. The cage's faces are shown as they are, not as the
// kernel's tessellation of a surface, so the viewer triangulates them itself.
import { element } from '../bug';

/** The corners of a triangle. */
const TRIANGLE_CORNERS = 3;

/** The components of a point and of a vector. */
const AXES = 3;

/**
 * The least number of corners of a polygon: a polygon of fewer has no inside and no triangle.
 */
export const MIN_POLYGON_CORNERS = 3;

/**
 * The number of triangles a polygon of `corners` corners is cut into: every triangle beyond the first takes one corner
 * more.
 *
 * # Preconditions
 * `corners` ≥ [`MIN_POLYGON_CORNERS`].
 */
export function polygonTriangleCount(corners: number): number {
  return corners - (MIN_POLYGON_CORNERS - 1);
}

/** The vector from point `a` to point `b` of `positions` (indices of points), as three numbers. */
function between(positions: ArrayLike<number>, a: number, b: number): [number, number, number] {
  return [
    element(positions, b * AXES) - element(positions, a * AXES),
    element(positions, b * AXES + 1) - element(positions, a * AXES + 1),
    element(positions, b * AXES + 2) - element(positions, a * AXES + 2),
  ];
}

/** The scalar `(u × v) · n`. */
function turn(u: readonly number[], v: readonly number[], n: readonly number[]): number {
  return (
    (element(u, 1) * element(v, 2) - element(u, 2) * element(v, 1)) * element(n, 0) +
    (element(u, 2) * element(v, 0) - element(u, 0) * element(v, 2)) * element(n, 1) +
    (element(u, 0) * element(v, 1) - element(u, 1) * element(v, 0)) * element(n, 2)
  );
}

/**
 * The area vector of the polygon through the points `corners[first … first + count − 1]` of `positions`: twice the
 * area, along the normal that sees the corners counter-clockwise (Newell's sum, which is also right for a polygon that
 * is not planar: the normal of its mean plane).
 *
 * # Preconditions
 * `positions` holds `x, y, z` per point; the corners are indices of points of it.
 *
 * # Cost
 * O(n) for n corners, one allocation.
 */
export function polygonAreaVector(
  positions: ArrayLike<number>,
  corners: ArrayLike<number>,
  first: number,
  count: number,
): [number, number, number] {
  const area: [number, number, number] = [0, 0, 0];
  for (let i = 0; i < count; i++) {
    const p = element(corners, first + i) * AXES;
    const q = element(corners, first + ((i + 1) % count)) * AXES;
    const px = element(positions, p);
    const py = element(positions, p + 1);
    const pz = element(positions, p + 2);
    const qx = element(positions, q);
    const qy = element(positions, q + 1);
    const qz = element(positions, q + 2);
    area[0] += (py - qy) * (pz + qz);
    area[1] += (pz - qz) * (px + qx);
    area[2] += (px - qx) * (py + qy);
  }
  return area;
}

/** The squared distance between two points of `positions`. */
function squaredDistance(positions: ArrayLike<number>, a: number, b: number): number {
  const [x, y, z] = between(positions, a, b);
  return x * x + y * y + z * z;
}

/**
 * Whether the corner `b` of the polygon (between `a` and `c` in the remaining outline `outline`, all indices of points
 * of `positions`) is an ear: the triangle a, b, c turns the way the polygon does, and no other corner of the outline
 * lies in it or on its sides.
 */
function isEar(
  positions: ArrayLike<number>,
  outline: readonly number[],
  a: number,
  b: number,
  c: number,
  normal: readonly number[],
): boolean {
  const ab = between(positions, a, b);
  const bc = between(positions, b, c);
  if (turn(ab, bc, normal) <= 0) {
    return false;
  }
  for (const p of outline) {
    if (p === a || p === b || p === c) {
      continue;
    }
    const inside =
      turn(ab, between(positions, a, p), normal) >= 0 &&
      turn(bc, between(positions, b, p), normal) >= 0 &&
      turn(between(positions, c, a), between(positions, c, p), normal) >= 0;
    if (inside) {
      return false;
    }
  }
  return true;
}

/**
 * Splits the polygon through the points `corners[first … first + count − 1]` of `positions` into `count − 2` triangles
 * and writes the indices of their corners (points of `positions`, three per triangle, each triangle turning as the
 * polygon does) into `out` from `outFirst` on. The rule: the polygon is cut at its ears (a corner whose triangle with
 * its two neighbours lies inside the outline), the one with the shortest diagonal first, so that the triangles are as
 * round as the polygon allows; a quad is thus split along its shorter diagonal. A polygon that has no ear (folded onto
 * itself, or without area) is cut at its most convex corner instead, so that the result always has `count − 2`
 * triangles and the face is still drawn.
 *
 * # Preconditions
 * `count` ≥ [`MIN_POLYGON_CORNERS`]; the corners are indices of points of `positions` (`x, y, z` per point); `out`
 * holds `3 · (count − 2)` entries from `outFirst` on.
 *
 * # Cost
 * O(n³) in the worst case for n corners, with small allocations per step; none for a triangle.
 */
export function triangulatePolygon(
  positions: ArrayLike<number>,
  corners: ArrayLike<number>,
  first: number,
  count: number,
  out: { [index: number]: number },
  outFirst: number,
): void {
  if (count === TRIANGLE_CORNERS) {
    out[outFirst] = element(corners, first);
    out[outFirst + 1] = element(corners, first + 1);
    out[outFirst + 2] = element(corners, first + 2);
    return;
  }
  const outline: number[] = [];
  for (let i = 0; i < count; i++) {
    outline.push(element(corners, first + i));
  }
  const normal = polygonAreaVector(positions, corners, first, count);
  let written = outFirst;
  const emit = (a: number, b: number, c: number): void => {
    out[written++] = a;
    out[written++] = b;
    out[written++] = c;
  };
  while (outline.length > TRIANGLE_CORNERS) {
    const n = outline.length;
    let best = -1;
    let bestDiagonal = Infinity;
    let mostConvex = 0;
    let mostConvexTurn = -Infinity;
    for (let i = 0; i < n; i++) {
      const a = element(outline, (i + n - 1) % n);
      const b = element(outline, i);
      const c = element(outline, (i + 1) % n);
      const diagonal = squaredDistance(positions, a, c);
      if (diagonal < bestDiagonal && isEar(positions, outline, a, b, c, normal)) {
        best = i;
        bestDiagonal = diagonal;
      }
      const t = turn(between(positions, a, b), between(positions, b, c), normal);
      if (t > mostConvexTurn) {
        mostConvex = i;
        mostConvexTurn = t;
      }
    }
    const cut = best >= 0 ? best : mostConvex;
    emit(element(outline, (cut + n - 1) % n), element(outline, cut), element(outline, (cut + 1) % n));
    outline.splice(cut, 1);
  }
  emit(element(outline, 0), element(outline, 1), element(outline, 2));
}
