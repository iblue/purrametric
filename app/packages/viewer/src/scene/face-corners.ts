// The vertex data of a face's triangles for the GPU: one record per triangle corner, so that each triangle carries the
// normals at the middles of its own sides, from which the shaders lay the normal quadratically over it.
//
// The kernel sends indexed meshes; the side normals belong to triangles, not to points, so the records repeat a point
// once per triangle that has it (about six times the memory of the indexed points). Rejected: indexed drawing with the
// side normals looked up per triangle in a texture, which needs the triangle's index in the shader; WebGL2 has no
// gl_PrimitiveID.
import type { FaceMesh, Revived } from '@purrametric/protocol';

import { check, element } from '../bug';

// The layout of a corner record, in floats: position, the face's normal at the corner, the three side corrections (see
// [`expandFaceCorners`]) and the slot of the face in its view. Each vector takes three floats, so every offset is the
// one before plus three.

/** Offset of the corner's position, `x, y, z`, in its record. */
export const CORNER_POSITION = 0;
/** Offset of the face's unit normal at the corner, `x, y, z`. */
export const CORNER_NORMAL = 3;
/** Offset of the correction of the side from corner 0 to corner 1, `x, y, z`. */
export const CORNER_SIDE_0 = 6;
/** Offset of the correction of the side from corner 1 to corner 2, `x, y, z`. */
export const CORNER_SIDE_1 = 9;
/** Offset of the correction of the side from corner 2 to corner 0, `x, y, z`. */
export const CORNER_SIDE_2 = 12;
/** Offset of the slot of the face in its view, one float that holds an integer. */
export const CORNER_SLOT = 15;

/** Floats per corner record. */
export const CORNER_STRIDE = 16;

/** Corners per triangle. */
export const TRIANGLE_CORNERS = 3;

/**
 * The corner records of a face's triangles, three per triangle in the order of its corners, with the slot left 0 (the
 * view writes it when it assembles its faces).
 *
 * The side corrections of a triangle are the same at its three corners: for each side (corner 0 to 1, 1 to 2, 2 to 0)
 * the face's normal at the side's middle minus the mean of the normals at its ends. A shader that adds four times each
 * correction, weighted by the product of the side's two barycentric coordinates, to the linearly interpolated normal
 * meets the corner normals at the corners and the side normals at the sides' middles.
 *
 * # Preconditions
 * The mesh is consistent: `normals` as long as `positions` (three floats per point), three indices per triangle, each
 * below the number of points, and nine floats of `sideNormals` per triangle.
 *
 * # Errors
 * Throws `ViewerBug` when the mesh is inconsistent.
 *
 * # Cost
 * O(t) for t triangles; a single allocation of 192·t bytes (three records of `CORNER_STRIDE` floats per triangle).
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
 * O(t) for t triangles; a single allocation of 192·t bytes (three records of `CORNER_STRIDE` floats per triangle).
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
      const sideOffset = CORNER_SIDE_0 + side * 3;
      for (let axis = 0; axis < 3; axis++) {
        const mean = (element(normals, start * 3 + axis) + element(normals, end * 3 + axis)) / 2;
        const correction =
          sideNormals === null ? 0 : element(sideNormals, (t * TRIANGLE_CORNERS + side) * 3 + axis) - mean;
        for (let corner = 0; corner < TRIANGLE_CORNERS; corner++) {
          out[record + corner * CORNER_STRIDE + sideOffset + axis] = correction;
        }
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
