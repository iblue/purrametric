// The vertex data of a face's triangles for the GPU: one record per triangle corner, so that each triangle carries the
// normals at the middles of its own sides, from which the shaders lay the normal quadratically over it, and the sags of
// its sides, from which they tell how far the face's surface lies above the flat triangle.
//
// The kernel sends indexed meshes; the side data belong to triangles, not to points, so the records repeat a point
// once per triangle that has it (about seven times the memory of the indexed points).
import type { FaceMesh, Revived } from '@purrametric/protocol';

import { check, element } from '../bug';

// The layout of a corner record, in floats: position, the face's normal at the corner, the three sides (see
// [`expandFaceCorners`]) and the slot of the face in its view. Position and normal take three floats, a side four.

/** Offset of the corner's position, `x, y, z`, in its record. */
export const CORNER_POSITION = 0;
/** Offset of the face's unit normal at the corner, `x, y, z`. */
export const CORNER_NORMAL = 3;
/** Offset of the side from corner 0 to corner 1: its correction of the normal, `x, y, z`, and its sag. */
export const CORNER_SIDE_0 = 6;
/** Offset of the side from corner 1 to corner 2, laid out as the first. */
export const CORNER_SIDE_1 = 10;
/** Offset of the side from corner 2 to corner 0, laid out as the first. */
export const CORNER_SIDE_2 = 14;
/** Offset of the slot of the face in its view, one float that holds an integer. */
export const CORNER_SLOT = 18;

/** Floats per corner record. */
export const CORNER_STRIDE = 19;

/** Floats per side in a corner record: the correction of the normal and the sag. */
export const CORNER_SIDE_FLOATS = 4;

/** Offset of the sag in a side of a corner record. */
export const CORNER_SIDE_SAG = 3;

/**
 * The divisor of the sag of a chord: a chord of length l over an arc that turns by the angle φ lies l · φ / 8 below
 * the arc at its middle (to the third order in φ), and l · φ is the chord times the difference of the normals at its
 * ends.
 */
const SAG_DIVISOR = 8;

/** Corners per triangle. */
export const TRIANGLE_CORNERS = 3;

/**
 * The corner records of a face's triangles, three per triangle in the order of its corners, with the slot left 0 (the
 * view writes it when it assembles its faces).
 *
 * The side data of a triangle are the same at its three corners, for each side (corner 0 to 1, 1 to 2, 2 to 0):
 *
 * - The correction of the normal: the face's normal at the side's middle minus the mean of the normals at its ends. A
 *   shader that adds four times each correction, weighted by the product of the side's two barycentric coordinates, to
 *   the linearly interpolated normal meets the corner normals at the corners and the side normals at the sides'
 *   middles.
 * - The sag: how far the face's surface lies above the middle of the side along the normal, estimated from the ends
 *   and their normals as e · (n₁ − n₀) / 8 for the side e from p₀ to p₁ (exact for a circular arc to the third order
 *   of the angle it turns by, 0 for a flat face). A shader that adds four times each sag, weighted like the
 *   corrections, gets the height of the surface above the flat triangle: exact for every quadratic surface through
 *   the corners.
 *
 * # Preconditions
 * The mesh is consistent: `normals` as long as `positions` (three floats per point), three indices per triangle, each
 * below the number of points, and nine floats of `sideNormals` per triangle.
 *
 * # Errors
 * Throws `ViewerBug` when the mesh is inconsistent.
 *
 * # Cost
 * O(t) for t triangles; a single allocation of 228·t bytes (three records of `CORNER_STRIDE` floats per triangle).
 */
export function expandFaceCorners(mesh: Revived<FaceMesh>): Float32Array<ArrayBuffer> {
  return expandCorners(mesh, `face ${mesh.face}`);
}

/** A triangle mesh as corner records are made from it: the mesh of a face, or the triangles of a debug value. */
export interface CornerSource {
  /** `x, y, z` per point. */
  readonly positions: ArrayLike<number>;
  /** A unit normal per point, `x, y, z`. */
  readonly normals: ArrayLike<number>;
  /**
   * The normals at the middles of the sides, nine floats per triangle; none for a mesh whose normal is interpolated
   * linearly, whose side corrections are zero.
   */
  readonly sideNormals: ArrayLike<number> | null;
  /** Three point indices per triangle. */
  readonly triangles: ArrayLike<number>;
}

/**
 * The corner records of a mesh, as [`expandFaceCorners`]; `label` names the mesh in the errors.
 *
 * # Preconditions
 * As for [`expandFaceCorners`]; without side normals none are checked.
 *
 * # Errors
 * Throws `ViewerBug` when the mesh is inconsistent.
 *
 * # Cost
 * O(t) for t triangles; a single allocation of 228·t bytes (three records of `CORNER_STRIDE` floats per triangle).
 */
export function expandCorners(mesh: CornerSource, label: string): Float32Array<ArrayBuffer> {
  const { positions, normals, sideNormals, triangles } = mesh;
  const pointCount = positions.length / 3;
  const triangleCount = triangles.length / TRIANGLE_CORNERS;
  check(Number.isInteger(pointCount) && normals.length === positions.length, `${label}: normals per point`);
  check(Number.isInteger(triangleCount), `${label}: three indices per triangle`);
  check(
    sideNormals === null || sideNormals.length === triangles.length * 3,
    `${label}: three side normals per triangle`,
  );
  const out = new Float32Array(triangles.length * CORNER_STRIDE);
  for (let t = 0; t < triangleCount; t++) {
    const c0 = element(triangles, t * TRIANGLE_CORNERS);
    const c1 = element(triangles, t * TRIANGLE_CORNERS + 1);
    const c2 = element(triangles, t * TRIANGLE_CORNERS + 2);
    check(Math.max(c0, c1, c2) < pointCount, `${label}: triangle ${t} beyond its ${pointCount} points`);
    const record = t * TRIANGLE_CORNERS * CORNER_STRIDE;
    for (let side = 0; side < TRIANGLE_CORNERS; side++) {
      const start = nth(side, c0, c1, c2);
      const end = nth((side + 1) % TRIANGLE_CORNERS, c0, c1, c2);
      const sideOffset = CORNER_SIDE_0 + side * CORNER_SIDE_FLOATS;
      let turn = 0;
      for (let axis = 0; axis < 3; axis++) {
        const startNormal = element(normals, start * 3 + axis);
        const endNormal = element(normals, end * 3 + axis);
        const mean = (startNormal + endNormal) / 2;
        const correction =
          sideNormals === null ? 0 : element(sideNormals, (t * TRIANGLE_CORNERS + side) * 3 + axis) - mean;
        turn += (element(positions, end * 3 + axis) - element(positions, start * 3 + axis)) * (endNormal - startNormal);
        for (let corner = 0; corner < TRIANGLE_CORNERS; corner++) {
          out[record + corner * CORNER_STRIDE + sideOffset + axis] = correction;
        }
      }
      for (let corner = 0; corner < TRIANGLE_CORNERS; corner++) {
        out[record + corner * CORNER_STRIDE + sideOffset + CORNER_SIDE_SAG] = turn / SAG_DIVISOR;
      }
    }
    for (let corner = 0; corner < TRIANGLE_CORNERS; corner++) {
      const point = nth(corner, c0, c1, c2);
      const base = record + corner * CORNER_STRIDE;
      for (let axis = 0; axis < 3; axis++) {
        out[base + CORNER_POSITION + axis] = element(positions, point * 3 + axis);
        out[base + CORNER_NORMAL + axis] = element(normals, point * 3 + axis);
      }
    }
  }
  return out;
}

/** The corner `k` (0, 1 or 2) of a triangle with the corners `c0`, `c1`, `c2`, without building an array. */
function nth(k: number, c0: number, c1: number, c2: number): number {
  if (k === 0) {
    return c0;
  }
  return k === 1 ? c1 : c2;
}
