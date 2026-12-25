import { change, mesh } from '@purrametric/protocol/testing';
import {
  type ComposedView,
  composeView,
  EMPTY_VIEW,
  EMPTY_VIEWS,
  type OccurrenceView,
  type Revived,
} from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import {
  type Neighbour,
  neighbourAt,
  neighbourOf,
  outsideObjects,
  outsidePolylines,
  type OutsideSource,
} from './outside';

/** The pose of a component moved along x, not turned. */
function movedBy(x: number): OccurrenceView['pose'] {
  return { origin: [x, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
}

/** A view of one face with an edge and a vertex, the edge from (0, 0, 0) to `length` along x. */
function faceWith(face: number, edge: number, vertex: number, length: number): ComposedView {
  const shown = mesh(face, 1, [edge], [vertex]);
  const positions = new Float32Array([0, 0, 0, length, 0, 0]);
  const edges = shown.edges.map((side) => ({ ...side, indices: new Uint32Array([0, 1]) }));
  return composeView(
    EMPTY_VIEW,
    change({
      bodies: [{ name: 1, solid: true, faces: [face] }],
      faces: [{ ...shown, positions, edges, vertices: [{ vertex, index: 1 }] }],
    }),
  );
}

/** The component at `path` of definition 7, at x = `x`, its face 10, edge 20 and vertex 30 known by `known`. */
function neighbour(path: readonly number[], x: number, known: readonly [number, number, number]): Neighbour {
  const occurrence: Revived<OccurrenceView> = {
    path,
    definition: 7,
    pose: movedBy(x),
    origin: { type: 'component', instance: 1 },
    fixed: false,
    state: null,
    suppressed: false,
    hidden: false,
    look: null,
    bodies: [],
  };
  const [face, edge, vertex] = known;
  return {
    occurrence,
    known: new Map([
      [10, face],
      [20, edge],
      [30, vertex],
    ]),
  };
}

/** The edited part with face 1, edge 2 and vertex 3, among components of definition 7. */
function around(neighbours: readonly Neighbour[]): OutsideSource {
  const view = {
    root: 0,
    definitions: [],
    occurrences: neighbours.map(({ occurrence }) => occurrence),
    patterns: [],
    mirrors: [],
    mates: [],
    explodes: [],
    exploded: null,
    problems: [],
    editing: { path: [5], definition: 1 },
    canUndo: false,
    canRedo: false,
  };
  return {
    views: { ...EMPTY_VIEWS, Base: faceWith(1, 2, 3, 4) },
    assembly: { view, meshes: new Map([[7, faceWith(10, 20, 30, 9)]]), placed: null },
    neighbours,
  };
}

describe('the objects outside the open sketch', () => {
  const first = neighbour([6], 100, [110, 120, 130]);
  const second = neighbour([8, 9], 200, [210, 220, 230]);
  const source = around([first, second]);

  it('are those of the model before it and those of the components it met, by the names it knows them by', () => {
    const objects = outsideObjects(source);
    expect([...objects.keys()].toSorted((a, b) => a - b)).toEqual([1, 2, 3, 110, 120, 130, 210, 220, 230]);
    expect(objects.get(110)).toMatchObject({ kind: 'face', planar: true });
    expect(objects.get(120)).toMatchObject({ kind: 'edge', curve: 'line' });
    expect(objects.get(130)).toMatchObject({ kind: 'vertex' });
  });

  it('are put together once for the same views and components', () => {
    expect(outsideObjects({ ...source })).toBe(outsideObjects(source));
    const held = outsideObjects(source);
    expect(outsideObjects({ ...source, neighbours: [first] })).not.toBe(held);
    expect(outsideObjects({ ...source, neighbours: [first] }).has(210)).toBe(false);
  });

  it('leave out a component whose definition is not shown, and objects the sketch knows by no name', () => {
    const { assembly } = source;
    const unseen = { ...source, assembly: assembly && { ...assembly, meshes: new Map() } };
    expect([...outsideObjects(unseen).keys()]).toEqual([1, 2, 3]);
    const partly = { ...first, known: new Map([[20, 120]]) };
    expect([...outsideObjects(around([partly])).keys()]).toEqual([1, 2, 3, 120]);
  });

  it('lie at the pose of their component, those of the model where they are', () => {
    expect(outsidePolylines(source, 2)).toEqual({ polylines: [[0, 0, 0, 4, 0, 0]], pose: null });
    expect(outsidePolylines(source, 120)).toEqual({ polylines: [[0, 0, 0, 9, 0, 0]], pose: movedBy(100) });
    expect(outsidePolylines(source, 230)).toEqual({ polylines: [[9, 0, 0]], pose: movedBy(200) });
    // The name in the definition is no name of the sketch's.
    expect(outsidePolylines(source, 20)).toBeNull();
  });

  it('tell the component they belong to', () => {
    expect([1, 2, 110, 120, 230, 20].map((name) => neighbourOf(source, name))).toEqual([
      null,
      null,
      [6],
      [6],
      [8, 9],
      null,
    ]);
    expect(neighbourAt(source.neighbours, [8, 9])).toBe(second);
    expect(neighbourAt(source.neighbours, [8])).toBeNull();
  });
});
