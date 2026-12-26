import { describe, expect, it } from 'vitest';

import type { CageData } from '../api';
import { CAGE_EDGE_BOUNDARY, CAGE_EDGE_CREASE, CAGE_EDGE_KINDS, CAGE_IMAGE, CAGE_VERTEX_CORNER } from '../cage-flags';
import { ViewerBug } from '../bug';
import { cross, dot, pointAt, sub } from '../math/vec3';
import { cubeCage, cubeEdge, edgeId, faceId, quadMesh, vertexId } from '../testing/cage-fixtures';
import { CageModel, touchesNothing } from './cage-model';
import { checkedPiece, SubdSurface } from './subd-surface';

/** The model of a cage that `change` makes of the cube. */
function broken(change: (cage: CageData) => CageData): () => CageModel {
  return () => new CageModel(change(cubeCage()));
}

/** A square of unit size in the plane z = 0 as a mesh of the given id, on the cage face `face`. */
function unitQuad(id: number, face = 0) {
  return quadMesh(
    id,
    [
      [0, 0, 0],
      [1, 0, 0],
      [1, 1, 0],
      [0, 1, 0],
    ],
    face,
  );
}

describe('CageModel', () => {
  it('takes the cage of a cube: counts, triangles of the faces, lookup by id and the box', () => {
    const model = new CageModel(cubeCage());
    expect([model.vertexCount, model.edgeCount, model.faceCount]).toEqual([8, 12, 6]);
    // Six quads: two triangles each, the faces in order.
    expect(model.triangles.length).toBe(6 * 2 * 3);
    expect([...model.triangleStart]).toEqual([0, 2, 4, 6, 8, 10, 12]);
    expect([...model.triangleFaces]).toEqual([0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5]);
    expect(model.indexOf('vertex', vertexId(5))).toBe(5);
    expect(model.indexOf('edge', edgeId(11))).toBe(11);
    expect(model.indexOf('face', faceId(3))).toBe(3);
    expect(model.indexOf('face', vertexId(3))).toBeUndefined();
    expect(model.bounds).toEqual({ min: [0, 0, 0], max: [10, 10, 10] });
    expect(model.isOpen).toBe(false);
  });

  it('turns every triangle of a face as the face does: the cube faces point outward', () => {
    const model = new CageModel(cubeCage());
    const center = [5, 5, 5] as const;
    for (let t = 0; t < model.triangles.length / 3; t++) {
      const a = pointAt(model.positions, model.triangles[t * 3] ?? 0);
      const b = pointAt(model.positions, model.triangles[t * 3 + 1] ?? 0);
      const c = pointAt(model.positions, model.triangles[t * 3 + 2] ?? 0);
      expect(dot(cross(sub(b, a), sub(c, a)), sub(a, center))).toBeGreaterThan(0);
    }
  });

  it('refuses inconsistent cages with a ViewerBug', () => {
    expect(broken((c) => ({ ...c, vertices: { ...c.vertices, positions: new Float32Array(5) } }))).toThrow(ViewerBug);
    expect(
      broken((c) => ({ ...c, vertices: { ...c.vertices, ids: Uint32Array.from([1, 1, 2, 3, 4, 5, 6, 7]) } })),
    ).toThrow(/used twice/);
    expect(
      broken((c) => ({ ...c, edges: { ...c.edges, vertices: c.edges.vertices.map((v, i) => (i === 0 ? 8 : v)) } })),
    ).toThrow(/beyond the vertices/);
    expect(
      broken((c) => ({
        ...c,
        edges: { ...c.edges, kinds: c.edges.kinds.map((k, i) => (i === 0 ? CAGE_EDGE_KINDS : k)) },
      })),
    ).toThrow(/unknown kind/);
    // Offsets whose first face has two corners, and offsets that end short of the corners.
    expect(
      broken((c) => ({ ...c, faces: { ...c.faces, offsets: Uint32Array.from([0, 2, 4, 8, 12, 16, 24]) } })),
    ).toThrow(/2 corners/);
    expect(
      broken((c) => ({ ...c, faces: { ...c.faces, offsets: Uint32Array.from([0, 4, 8, 12, 16, 20, 23]) } })),
    ).toThrow(/end at the corners/);
  });

  it('holds its own copy of positions and tags: the caller may reuse its arrays', () => {
    const cage = cubeCage();
    const model = new CageModel(cage);
    cage.vertices.positions.fill(99);
    cage.edges.kinds.fill(CAGE_EDGE_CREASE);
    expect(model.positions[0]).toBe(0);
    expect(model.edgeKinds[0]).toBe(0);
  });

  it('takes the influence of a move: only its vertices and their edges are touched, and an equal one touches nothing', () => {
    const model = new CageModel(cubeCage());
    expect([...model.vertexInfluence]).toEqual(Array(8).fill(0));
    const influence = { indices: Uint32Array.from([7, 3]), weights: Float32Array.from([0.5, 4]) };
    const delta = model.applyChanges({ influence });
    expect(new Set(delta.vertices)).toEqual(new Set([3, 7]));
    const touched = [...delta.edges];
    expect(touched).toHaveLength(5);
    expect(touched.every((edge) => [0, 1].some((k) => [3, 7].includes(model.edgeVertices[2 * edge + k] ?? -1)))).toBe(
      true,
    );
    expect([delta.faces.length, delta.faceStates.length]).toEqual([0, 0]);
    // Beyond the whole of it, it is the whole.
    expect([model.vertexInfluence[7], model.vertexInfluence[3]]).toEqual([0.5, 1]);
    expect(touchesNothing(model.applyChanges({ influence }))).toBe(true);
    const beyond = { indices: Uint32Array.from([8]), weights: Float32Array.from([1]) };
    expect(() => model.applyChanges({ influence: beyond })).toThrow(ViewerBug);
    expect(() => model.applyChanges({ influence: { ...influence, weights: new Float32Array(1) } })).toThrow(ViewerBug);
  });

  it('applies a move: only the vertices, edges and faces that use the vertex are touched, and the faces are retriangulated', () => {
    const model = new CageModel(cubeCage());
    const before = model.triangles.slice();
    const delta = model.applyChanges({
      moved: { indices: Uint32Array.from([7]), positions: Float32Array.from([20, 20, 20]) },
    });
    expect([...delta.vertices]).toEqual([7]);
    // Vertex 7 has three edges and three faces.
    expect(delta.edges.length).toBe(3);
    expect(delta.faces.length).toBe(3);
    expect(delta.faceStates.length).toBe(0);
    expect([...model.positions.subarray(21, 24)]).toEqual([20, 20, 20]);
    expect(model.bounds).toEqual({ min: [0, 0, 0], max: [20, 20, 20] });
    // The faces that do not have the vertex keep their triangles.
    for (const face of [0, 2, 4]) {
      const first = (model.triangleStart[face] ?? 0) * 3;
      expect([...model.triangles.subarray(first, first + 6)]).toEqual([...before.subarray(first, first + 6)]);
    }
    for (const edge of delta.edges) {
      expect([model.edgeVertices[edge * 2], model.edgeVertices[edge * 2 + 1]]).toContain(7);
    }
  });

  it('lists an element once however many of its vertices move', () => {
    const model = new CageModel(cubeCage());
    const edge = cubeEdge(0, 1);
    const delta = model.applyChanges({
      moved: { indices: Uint32Array.from([0, 1]), positions: Float32Array.from([1, 1, 1, 9, 1, 1]) },
    });
    expect([...delta.edges].filter((e) => e === edge)).toEqual([edge]);
    expect(new Set(delta.faces).size).toBe(delta.faces.length);
    expect(new Set(delta.vertices).size).toBe(2);
  });

  it('applies tags and says which records they touch', () => {
    const model = new CageModel(cubeCage());
    const edge = cubeEdge(0, 1);
    const delta = model.applyChanges({
      vertexFlags: { indices: Uint32Array.from([3]), flags: Uint8Array.from([CAGE_VERTEX_CORNER]) },
      edgeTags: {
        indices: Uint32Array.from([edge]),
        kinds: Uint8Array.from([CAGE_EDGE_BOUNDARY]),
        sharpness: Float32Array.from([2]),
        flags: Uint8Array.from([CAGE_IMAGE]),
      },
      faceFlags: { indices: Uint32Array.from([2]), flags: Uint8Array.from([CAGE_IMAGE]) },
    });
    expect([...delta.vertices]).toEqual([3]);
    expect([...delta.edges]).toEqual([edge]);
    expect([...delta.faces]).toEqual([]);
    expect([...delta.faceStates]).toEqual([2]);
    expect(model.vertexFlags[3]).toBe(CAGE_VERTEX_CORNER);
    expect(model.edgeKinds[edge]).toBe(CAGE_EDGE_BOUNDARY);
    expect(model.edgeSharpness[edge]).toBe(1);
    expect(model.edgeFlags[edge]).toBe(CAGE_IMAGE);
    expect(model.faceFlags[2]).toBe(CAGE_IMAGE);
    expect(model.isOpen).toBe(true);
    model.applyChanges({
      edgeTags: {
        indices: Uint32Array.from([edge]),
        kinds: Uint8Array.from([CAGE_EDGE_CREASE]),
        sharpness: Float32Array.from([1]),
        flags: Uint8Array.from([0]),
      },
    });
    expect(model.isOpen).toBe(false);
  });

  it('touches no element given the position or the tags it has, and only the others of a change', () => {
    const model = new CageModel(cubeCage());
    const edge = cubeEdge(0, 1);
    const tags = {
      vertexFlags: { indices: Uint32Array.from([3]), flags: Uint8Array.from([CAGE_VERTEX_CORNER]) },
      edgeTags: {
        indices: Uint32Array.from([edge]),
        kinds: Uint8Array.from([CAGE_EDGE_CREASE]),
        sharpness: Float32Array.from([0.3]),
        flags: Uint8Array.from([CAGE_IMAGE]),
      },
      faceFlags: { indices: Uint32Array.from([2]), flags: Uint8Array.from([CAGE_IMAGE]) },
    };
    expect(touchesNothing(model.applyChanges(tags))).toBe(false);
    const box = model.bounds;
    // Vertex 7 lies at (10, 10, 10); vertex 0 moves.
    const again = model.applyChanges({
      ...tags,
      moved: { indices: Uint32Array.from([7, 0]), positions: Float32Array.from([10, 10, 10, -1, 0, 0]) },
    });
    expect([...again.vertices]).toEqual([0]);
    expect(again.edges.length).toBe(3);
    expect(again.faces.length).toBe(3);
    expect([...again.faceStates]).toEqual([]);
    expect(model.bounds).not.toEqual(box);
    expect(
      touchesNothing(
        model.applyChanges({
          ...tags,
          moved: { indices: Uint32Array.from([0]), positions: Float32Array.from([-1, 0, 0]) },
        }),
      ),
    ).toBe(true);
    expect(touchesNothing(model.applyChanges({}))).toBe(true);
  });

  it('changes nothing when a change is invalid', () => {
    const model = new CageModel(cubeCage());
    expect(() =>
      model.applyChanges({
        moved: { indices: Uint32Array.from([0, 8]), positions: new Float32Array(6) },
      }),
    ).toThrow(ViewerBug);
    expect(() =>
      model.applyChanges({ vertexFlags: { indices: Uint32Array.from([0]), flags: new Uint8Array(2) } }),
    ).toThrow(ViewerBug);
    expect(() =>
      model.applyChanges({
        edgeTags: {
          indices: Uint32Array.from([12]),
          kinds: new Uint8Array(1),
          sharpness: new Float32Array(1),
          flags: new Uint8Array(1),
        },
      }),
    ).toThrow(ViewerBug);
    expect(model.positions[0]).toBe(0);
  });

  it('handles a polygon of any size: a hexagon takes four triangles', () => {
    const hexagon: CageData = {
      vertices: {
        ids: Uint32Array.from([1, 2, 3, 4, 5, 6]),
        positions: Float32Array.from([1, 0, 0, 2, 1, 0, 1, 2, 0, -1, 2, 0, -2, 1, 0, -1, 0, 0]),
        flags: new Uint8Array(6),
      },
      edges: {
        ids: new Uint32Array(0),
        vertices: new Uint32Array(0),
        kinds: new Uint8Array(0),
        sharpness: new Float32Array(0),
        flags: new Uint8Array(0),
      },
      faces: {
        ids: Uint32Array.from([1]),
        offsets: Uint32Array.from([0, 6]),
        corners: Uint32Array.from([0, 1, 2, 3, 4, 5]),
        flags: new Uint8Array(1),
      },
    };
    const model = new CageModel(hexagon);
    expect(model.triangles.length).toBe(4 * 3);
    expect(model.cornerCount(0)).toBe(6);
  });
});

describe('SubdSurface', () => {
  it('checks a mesh and finds its box', () => {
    const piece = checkedPiece(unitQuad(7));
    expect(piece.bounds).toEqual({ min: [0, 0, 0], max: [1, 1, 0] });
    expect(() => checkedPiece({ ...unitQuad(7), normals: new Float32Array(3) })).toThrow(/normal per point/);
    expect(() => checkedPiece({ ...unitQuad(7), triangles: Uint32Array.from([0, 1, 4, 0, 2, 3]) })).toThrow(/beyond/);
    expect(() => checkedPiece({ ...unitQuad(7), cageFaces: new Uint32Array(1) })).toThrow(/cage face per triangle/);
    expect(() => checkedPiece({ ...unitQuad(7), triangles: Uint32Array.from([0, 1]) })).toThrow(ViewerBug);
  });

  it('holds pieces by id, replaces and removes them, and keeps everything on an invalid change', () => {
    const surface = new SubdSurface();
    expect(surface.bounds).toBeNull();
    surface.replaceAll([unitQuad(1), unitQuad(2)]);
    expect(surface.pieces.map((piece) => piece.id)).toEqual([1, 2]);
    expect(() => surface.replaceAll([unitQuad(1), unitQuad(1)])).toThrow(/used twice/);
    expect(surface.pieces.length).toBe(2);
    const moved = { ...unitQuad(2), positions: Float32Array.from([5, 5, 5, 6, 5, 5, 6, 6, 5, 5, 6, 5]) };
    const changed = surface.update([moved, unitQuad(3)], [1]);
    expect(changed.map((piece) => piece.id)).toEqual([2, 3]);
    expect(surface.pieces.map((piece) => piece.id)).toEqual([2, 3]);
    expect(surface.get(2)?.positions[0]).toBe(5);
    expect(surface.bounds).toEqual({ min: [0, 0, 0], max: [6, 6, 5] });
    expect(() => surface.update([unitQuad(9)], [42])).toThrow(/not shown/);
    expect(surface.get(9)).toBeUndefined();
    surface.clear();
    expect(surface.pieces).toEqual([]);
  });
});
