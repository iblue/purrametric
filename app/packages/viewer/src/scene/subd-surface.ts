// The surface of a cage as the viewer holds it: the meshes of its pieces by id, each with its box, for the GPU copy and
// for picking. Free of the GPU.
import type { SubdSurfaceMesh } from '../api';
import { check } from '../bug';
import type { Bounds } from '../math/bounds';
import { BoundsBuilder } from '../math/bounds';
import { TriangleTree } from '../math/triangle-tree';

/** The coordinates of a point and the corners of a triangle. */
const AXES = 3;
const TRIANGLE_CORNERS = 3;

/**
 * A mesh of the surface, checked; it is also a triangle mesh for picking (see `MeshShape`). Invariant: the arrays are
 * those of the mesh the caller gave, which are consistent (see `SubdSurfaceMesh`); `bounds` holds every point, none
 * without points; `tree` is the tree of the triangles.
 */
export interface SurfacePiece extends SubdSurfaceMesh {
  readonly bounds: Bounds | null;
  readonly tree: TriangleTree;
}

/**
 * Checks a mesh and finds its box.
 *
 * # Errors
 * Throws `ViewerBug` when `normals` is not as long as `positions`, a length is not a multiple of three, a triangle
 * has a corner beyond the points, or `cageFaces` has not one entry per triangle.
 *
 * # Cost
 * O(p + t) for p points and t triangles; no allocation but the box and the tree, which the first ray builds.
 */
export function checkedPiece(mesh: SubdSurfaceMesh): SurfacePiece {
  const points = mesh.positions.length / AXES;
  const triangles = mesh.triangles.length / TRIANGLE_CORNERS;
  const label = `surface mesh ${mesh.id}`;
  check(Number.isInteger(points) && mesh.normals.length === mesh.positions.length, `${label}: a normal per point`);
  check(Number.isInteger(triangles), `${label}: three indices per triangle`);
  check(mesh.cageFaces.length === triangles, `${label}: a cage face per triangle`);
  check(
    mesh.triangles.every((corner) => corner < points),
    `${label}: a triangle beyond its ${points} points`,
  );
  const bounds = new BoundsBuilder();
  bounds.addPoints(mesh.positions);
  return { ...mesh, bounds: bounds.build(), tree: new TriangleTree(mesh.positions, mesh.triangles) };
}

/**
 * The pieces of the surface, by id. Invariant: every piece is checked (see [`checkedPiece`]); the ids are different.
 */
export class SubdSurface {
  private readonly byId = new Map<number, SurfacePiece>();
  private list: readonly SurfacePiece[] | null = [];
  private box: Bounds | null | undefined = undefined;

  /** The pieces, in the order they were added. */
  get pieces(): readonly SurfacePiece[] {
    this.list ??= [...this.byId.values()];
    return this.list;
  }

  /** The piece with an id, or none. */
  get(id: number): SurfacePiece | undefined {
    return this.byId.get(id);
  }

  /** The box around all pieces, or none without points. */
  get bounds(): Bounds | null {
    if (this.box === undefined) {
      const builder = new BoundsBuilder();
      for (const piece of this.byId.values()) {
        builder.addBounds(piece.bounds);
      }
      this.box = builder.build();
    }
    return this.box;
  }

  /**
   * Replaces every piece with the given meshes.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent mesh or two meshes with one id; nothing changes then.
   */
  replaceAll(meshes: readonly SubdSurfaceMesh[]): readonly SurfacePiece[] {
    const pieces = new Map<number, SurfacePiece>();
    for (const mesh of meshes) {
      check(!pieces.has(mesh.id), `surface mesh id ${mesh.id} is used twice`);
      pieces.set(mesh.id, checkedPiece(mesh));
    }
    this.byId.clear();
    for (const [id, piece] of pieces) {
      this.byId.set(id, piece);
    }
    this.changed();
    return [...pieces.values()];
  }

  /**
   * Replaces the pieces with the ids of `changed` (adding new ones) and removes those of `removedIds`.
   *
   * # Errors
   * Throws `ViewerBug` for an inconsistent mesh, an id twice among `changed`, or a removed id that is no piece; nothing
   * changes then.
   */
  update(changed: readonly SubdSurfaceMesh[], removedIds: readonly number[]): readonly SurfacePiece[] {
    const pieces = new Map<number, SurfacePiece>();
    for (const mesh of changed) {
      check(!pieces.has(mesh.id), `surface mesh id ${mesh.id} is used twice`);
      pieces.set(mesh.id, checkedPiece(mesh));
    }
    for (const id of removedIds) {
      check(this.byId.has(id), `surface mesh ${id} is not shown`);
    }
    for (const id of removedIds) {
      this.byId.delete(id);
    }
    for (const [id, piece] of pieces) {
      this.byId.set(id, piece);
    }
    this.changed();
    return [...pieces.values()];
  }

  /** Forgets every piece. */
  clear(): void {
    this.byId.clear();
    this.changed();
  }

  private changed(): void {
    this.list = null;
    this.box = undefined;
  }
}
