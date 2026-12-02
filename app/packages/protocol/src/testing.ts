// Builders of protocol values for the tests of this package and of the packages above it.
// Only test files import this module (the lint rules forbid it elsewhere).
import type { Revived } from './envelope';
import type { FaceMesh, ModelView } from './generated';

/**
 * A face mesh without triangles, with the given edges and vertices, for tests that never look into the points.
 */
export function mesh(
  face: number,
  body: number,
  edges: readonly number[] = [],
  vertices: readonly number[] = [],
): Revived<FaceMesh> {
  const empty = new Float32Array(0);
  return {
    face,
    body,
    planar: true,
    feature: null,
    positions: empty,
    normals: empty,
    sideNormals: empty,
    triangles: new Uint32Array(0),
    edges: edges.map((edge) => ({
      edge,
      curve: 'line',
      indices: new Uint32Array(0),
      tangents: empty,
      curvatures: empty,
      middle: [0, 0, 0],
    })),
    vertices: vertices.map((vertex) => ({ vertex, index: 0 })),
  };
}

/** A change of the main view that, unless the partial says otherwise, adds and removes nothing. */
export function change(partial: Partial<Revived<ModelView>>): Revived<ModelView> {
  return {
    kind: 'Main',
    reset: false,
    bodies: [],
    faces: [],
    removedFaces: [],
    sketches: [],
    planes: [],
    points: [],
    curves: [],
    edgePieces: [],
    threads: [],
    looks: [],
    faceLooks: [],
    bounds: null,
    ...partial,
  };
}
