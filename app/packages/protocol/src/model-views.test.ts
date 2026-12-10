import { describe, expect, it } from 'vitest';

import type { Revived } from './envelope';
import type { FaceMesh } from './generated';
import { composeView, EMPTY_VIEW, meshObjectKind, sendsMeshOf, viewChanges } from './model-views';
import { change, subdView } from './testing';

/** A face mesh of one triangle with one edge. */
function mesh(face: number, body: number): Revived<FaceMesh> {
  return {
    face,
    body,
    planar: true,
    feature: null,
    positions: Float32Array.from([0, 0, 0, 1, 0, 0, 0, 1, 0]),
    normals: Float32Array.from([0, 0, 1, 0, 0, 1, 0, 0, 1]),
    sideNormals: new Float32Array(9),
    triangles: Uint32Array.from([0, 1, 2]),
    edges: [
      {
        edge: 100 + face,
        curve: 'line',
        indices: Uint32Array.from([0, 1]),
        tangents: Float32Array.from([1, 0, 0, 1, 0, 0]),
        curvatures: new Float32Array(2),
        middle: [0.5, 0, 0],
      },
    ],
    vertices: [{ vertex: 200 + face, index: 0 }],
  };
}

/** The buffers of the arrays of a mesh. */
function buffersOf(m: Revived<FaceMesh> | undefined): readonly (ArrayBufferLike | undefined)[] {
  return [
    m?.positions.buffer,
    m?.normals.buffer,
    m?.sideNormals.buffer,
    m?.triangles.buffer,
    m?.edges[0]?.indices.buffer,
    m?.edges[0]?.tangents.buffer,
    m?.edges[0]?.curvatures.buffer,
  ];
}

describe('composeView', () => {
  it('adds, replaces and removes faces, and keeps the order in which they first arrived', () => {
    const first = composeView(EMPTY_VIEW, change({ faces: [mesh(1, 9), mesh(2, 9), mesh(3, 9)] }));
    const second = composeView(first, change({ faces: [mesh(2, 8)], removedFaces: [1] }));
    expect([...second.faces.keys()]).toEqual([2, 3]);
    expect(second.faces.get(2)?.body).toBe(8);
    expect(second.faces.get(3)).toBe(first.faces.get(3));
    expect(first.faces.size).toBe(3);
  });

  it('drops everything on a reset', () => {
    const first = composeView(EMPTY_VIEW, change({ faces: [mesh(1, 9)] }));
    expect([...composeView(first, change({ reset: true, faces: [mesh(3, 9)] })).faces.keys()]).toEqual([3]);
  });

  it('takes the bodies, the sketches, the planes and the curves of the change as they are', () => {
    const bodies = [{ name: 9, solid: true, faces: [1] }];
    const frame = { origin: [0, 0, 5], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
    const planes = [{ name: 7, frame }];
    const curves = [
      { name: 8, polyline: Float32Array.from([0, 0, 0, 1, 0, 1]), middle: [0.5, 0, 0.5], points: [] },
    ] as const;
    const view = composeView(EMPTY_VIEW, change({ bodies, faces: [mesh(1, 9)], planes, curves }));
    expect(view.bodies).toBe(bodies);
    expect(view.planes).toBe(planes);
    expect(view.curves).toBe(curves);
    const next = composeView(view, change({}));
    expect(next.bodies).toEqual([]);
    expect(next.planes).toEqual([]);
    expect(next.curves).toEqual([]);
  });

  it('resolves the look of every face from the table of looks, and takes the bounds as they are', () => {
    const plain = {
      color: null,
      roughness: null,
      layer: null,
      buildDirection: null,
      axis: null,
      toolDiameter: null,
      scale: null,
    };
    const gold = { material: 'gold', ...plain };
    const wood = { material: 'wood', ...plain };
    const bounds = { min: [0, 0, 0], max: [1, 2, 3] } as const;
    const view = composeView(
      EMPTY_VIEW,
      change({
        faces: [mesh(1, 9), mesh(2, 9), mesh(3, 9)],
        looks: [gold, wood],
        faceLooks: [
          { face: 1, look: 1 },
          { face: 3, look: 0 },
        ],
        bounds,
      }),
    );
    expect([...view.looks]).toEqual([
      [1, wood],
      [3, gold],
    ]);
    expect(view.bounds).toBe(bounds);
    expect(composeView(view, change({})).looks.size).toBe(0);
    expect(() => composeView(EMPTY_VIEW, change({ looks: [gold], faceLooks: [{ face: 1, look: 1 }] }))).toThrow(
      'the look 1 of face 1 is no place among the 1 looks sent',
    );
  });

  it('copies the meshes, so that they hold nothing of the received envelope', () => {
    const received = mesh(1, 9);
    const kept = composeView(EMPTY_VIEW, change({ faces: [received] })).faces.get(1);
    expect(kept).toEqual(received);
    const before = buffersOf(received);
    buffersOf(kept).forEach((buffer, i) => expect(buffer).not.toBe(before[i]));
  });
});

describe('sendsMeshOf', () => {
  it('finds a face by its mesh, an edge on the boundary and a vertex at a corner of a mesh sent', () => {
    const sent = change({ faces: [mesh(1, 9)], removedFaces: [2] });
    expect([1, 101, 201].map((name) => sendsMeshOf(sent, name))).toEqual([true, true, true]);
    // A face removed, the body and the objects of meshes not sent are not shown anew.
    expect([2, 9, 3, 103].map((name) => sendsMeshOf(sent, name))).toEqual([false, false, false, false]);
    expect(sendsMeshOf(change({}), 1)).toBe(false);
  });
});

describe('meshObjectKind', () => {
  it('names a face by its mesh, an edge on the boundary and a vertex at a corner of a mesh, none for another name', () => {
    const view = composeView(EMPTY_VIEW, change({ faces: [mesh(1, 9)] }));
    expect([1, 101, 201, 9, 3].map((name) => meshObjectKind(view, name))).toEqual([
      'face',
      'edge',
      'vertex',
      null,
      null,
    ]);
  });
});

describe('viewChanges', () => {
  it('takes the views of a reply that carries them, and none of another', () => {
    const views = [change({ faces: [mesh(1, 9)] }), change({ kind: 'Base' })];
    expect(viewChanges({ type: 'views', views })).toBe(views);
    expect(viewChanges({ type: 'partFile', content: '' })).toEqual([]);
  });

  it('takes the views of the open cage and of its closing, which show what the cage is drawn among', () => {
    const views = [change({ kind: 'Base' })];
    expect(viewChanges({ type: 'subd', subd: subdView(), created: [], selection: [], deviation: null, views })).toBe(
      views,
    );
    expect(viewChanges({ type: 'subdClosed', part: null, views, around: null })).toBe(views);
  });
});
