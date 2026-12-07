// Builders of protocol values for the tests of this package and of the packages above it.
// Only test files import this module (the lint rules forbid it elsewhere).
import type { Revived } from './envelope';
import type { FaceMesh, ModelView, SubdView } from './generated';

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

/**
 * A view of the open cage that, unless the partial says otherwise, lists nothing: no element, no mesh, nothing to
 * undo, no findings and no error, of the feature named 1.
 */
export function subdView(partial: Partial<Revived<SubdView>> = {}): Revived<SubdView> {
  const u32 = new Uint32Array(0);
  return {
    feature: 1,
    reset: false,
    vertices: { numbers: u32, images: u32, positions: new Float32Array(0), flags: u32 },
    edges: {
      numbers: u32,
      images: u32,
      vertices: u32,
      vertexImages: u32,
      sharpness: new Float32Array(0),
      flags: u32,
    },
    faces: { numbers: u32, images: u32, offsets: u32, corners: u32, cornerImages: u32 },
    removed: [],
    surface: [],
    removedSurface: [],
    density: 1,
    canUndo: false,
    canRedo: false,
    previewing: false,
    findings: {
      irregularVertices: 0,
      highestValence: 0,
      nonQuadFaces: 0,
      boundaryLoops: 0,
      automaticCorners: 0,
      cornerFrames: 0,
      refused: false,
    },
    error: null,
    ...partial,
  };
}
