import type { ComposedView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import type { Placement, Pose, ShownAssembly } from '../api';
import { ViewerBug } from '../bug';
import { EMPHASIS_NONE, EMPHASIS_SELECTED } from '../emphasis';
import { frameToWorld } from '../math/frame';
import { composedView, sheetOnCube } from '../testing/fixtures';
import { look } from '../testing/looks';
import { AssemblyScene, INSTANCE_FLOATS, INSTANCE_ROWS, INSTANCE_STATE, layOutAssembly } from './assembly-scene';

const IDENTITY: Pose = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const SHIFTED: Pose = { ...IDENTITY, origin: [100, 0, 0] };
/** A quarter turn about z, then 50 along y. */
const TURNED: Pose = { origin: [0, 50, 0], x: [0, 1, 0], y: [-1, 0, 0], z: [0, 0, 1] };
const RED = look('paint', { color: [1, 0, 0] });

/** A definition of two bodies: a cube (body 1, faces 10 … 15) and a sheet on its bottom (body 5, face 50). */
function twoBodies(): ComposedView {
  return composedView(sheetOnCube());
}

function placement(definition: number, pose: Pose, change: Partial<Placement> = {}): Placement {
  return { definition, pose, bodies: [], emphasis: null, look: null, known: null, ...change };
}

function shown(view: ComposedView, placements: readonly Placement[]): ShownAssembly {
  return { definitions: new Map([[7, view]]), placements, role: 'model' };
}

/** The points of a definition (packed `x, y, z`) at `pose`, packed as well. */
function placedAt(points: readonly number[], pose: Pose): number[] {
  return Array.from({ length: points.length / 3 }, (_, i) =>
    frameToWorld(pose, [points[3 * i] ?? 0, points[3 * i + 1] ?? 0, points[3 * i + 2] ?? 0]),
  ).flat();
}

describe('AssemblyScene', () => {
  it('draws a definition body by body at every placement, a body moved on its own at its own pose', () => {
    const scene = new AssemblyScene();
    const moved = placement(7, SHIFTED, { bodies: [{ body: 5, pose: TURNED }] });
    expect(scene.set(shown(twoBodies(), [placement(7, IDENTITY), moved]))).toBe(true);
    const placed = scene.placed();
    expect(placed.map(({ unit }) => unit.body)).toEqual([1, 5]);
    expect(placed.map(({ unit }) => unit.geometry.faces.map((face) => face.name))).toEqual([
      [10, 11, 12, 13, 14, 15],
      [50],
    ]);
    expect(placed[0]?.instances).toEqual([
      { placement: 0, pose: IDENTITY },
      { placement: 1, pose: SHIFTED },
    ]);
    expect(placed[1]?.instances).toEqual([
      { placement: 0, pose: IDENTITY },
      { placement: 1, pose: TURNED },
    ]);
    expect(scene.role).toBe('model');
  });

  it('changes nothing for an equal assembly, and keeps the units of a definition whose view is the one shown', () => {
    const scene = new AssemblyScene();
    const view = twoBodies();
    scene.set(shown(view, [placement(7, IDENTITY)]));
    const units = scene.placed().map(({ unit }) => unit);
    const revision = scene.revision;
    expect(scene.set(shown(view, [placement(7, IDENTITY)]))).toBe(false);
    expect(scene.revision).toBe(revision);
    expect(scene.set(shown(view, [placement(7, SHIFTED, { emphasis: 'hover' })]))).toBe(true);
    expect(scene.placed().map(({ unit }) => unit)).toEqual(units);
    expect(scene.placed()[0]?.unit).toBe(units[0]);
    expect(scene.set(null)).toBe(true);
    expect(scene.placed()).toEqual([]);
    expect(scene.role).toBeNull();
  });

  it('bounds the faces at every pose drawn', () => {
    const scene = new AssemblyScene();
    scene.set(shown(twoBodies(), [placement(7, SHIFTED), placement(7, TURNED)]));
    // The cube at [100, 110] in x, and turned a quarter about z into [-10, 0] in x and [50, 60] in y.
    expect(scene.bounds()).toEqual({ min: [-10, 0, 0], max: [110, 60, 10] });
  });

  it('gives an edge a placement knows by a name of the caller where it lies, also in a body moved on its own', () => {
    const scene = new AssemblyScene();
    const view = twoBodies();
    // An edge of a body with its points in the definition, as the scene draws it there.
    scene.set(shown(view, [placement(7, IDENTITY)]));
    const edgeOf = (body: number) => {
      const edge = scene.placed().find(({ unit }) => unit.body === body)?.unit.geometry.edges[0];
      return { name: edge?.name ?? 0, points: Array.from(edge?.points ?? []) };
    };
    const [cubeEdge, sheetEdge] = [edgeOf(1), edgeOf(5)];
    const known = new Map([
      [cubeEdge.name, 901],
      [sheetEdge.name, 905],
      [10, 910],
    ]);
    scene.set(
      shown(view, [placement(7, IDENTITY), placement(7, SHIFTED, { bodies: [{ body: 5, pose: TURNED }], known })]),
    );
    const found = (name: number) => scene.knownEdge(name).map((edge) => [edge.name, Array.from(edge.points)]);
    expect(cubeEdge.points.length).toBeGreaterThanOrEqual(6);
    expect(found(901)).toEqual([[901, placedAt(cubeEdge.points, SHIFTED)]]);
    expect(found(905)).toEqual([[905, placedAt(sheetEdge.points, TURNED)]]);
    // A face is no edge, the name in the definition is no name of the caller's, and no placement knows the last.
    expect([910, cubeEdge.name, 999].map((name) => scene.knownEdge(name))).toEqual([[], [], []]);
  });

  it('gives the objects known by the names of the caller to be emphasized, a face with its boundary', () => {
    const scene = new AssemblyScene();
    const view = twoBodies();
    const top = view.faces.get(11);
    const edge = top?.edges[0]?.edge ?? 0;
    const vertex = top?.vertices[0]?.vertex ?? 0;
    const known = new Map([
      [11, 911],
      [edge, 902],
      [vertex, 903],
    ]);
    scene.set(shown(view, [placement(7, IDENTITY), placement(7, SHIFTED, { known })]));
    expect(scene.knownGeometry([11, edge, 999])).toBeNull();
    const face = scene.knownGeometry([911]);
    expect(face?.faces.map(({ name }) => name)).toEqual([911]);
    expect(face?.bounds).toEqual({ min: [100, 0, 10], max: [110, 10, 10] });
    const objects = scene.knownGeometry([902, 903]);
    expect(objects?.edges.map(({ name }) => name)).toContain(902);
    expect(objects?.vertices.map(({ name }) => name)).toContain(903);
    expect(objects?.vertices.find(({ name }) => name === 903)?.point[0]).toBeGreaterThanOrEqual(100);
    // The assembly changed: what was known is asked anew.
    scene.set(shown(view, [placement(7, IDENTITY)]));
    expect(scene.knownGeometry([911])).toBeNull();
    expect(scene.knownEdge(902)).toEqual([]);
  });

  it('shows the looks of its definitions and of its placements', () => {
    const scene = new AssemblyScene();
    const blue = look('paint', { color: [0, 0, 1] });
    const view = { ...twoBodies(), looks: new Map([[10, blue]]) };
    scene.set(shown(view, [placement(7, IDENTITY, { look: RED })]));
    expect(scene.looks()).toEqual([blue, RED]);
  });

  it('refuses a placement of a definition not shown and a body its definition does not have', () => {
    const scene = new AssemblyScene();
    expect(() => scene.set({ ...shown(twoBodies(), []), placements: [placement(8, IDENTITY)] })).toThrow(ViewerBug);
    const unknownBody = placement(7, IDENTITY, { bodies: [{ body: 99, pose: SHIFTED }] });
    expect(() => scene.set(shown(twoBodies(), [unknownBody]))).toThrow(ViewerBug);
  });
});

describe('layOutAssembly', () => {
  it('lays the units out one after the other, with the matrix and the state of every instance', () => {
    const scene = new AssemblyScene();
    const selected = placement(7, TURNED, { emphasis: 'selected', look: RED });
    scene.set(shown(twoBodies(), [placement(7, IDENTITY), selected]));
    const layout = layOutAssembly(scene.placed(), scene.placements, () => 3);
    const cubeSlots = scene.placed()[0]?.unit.geometry.slots.count ?? 0;
    expect(layout.units.map((unit) => unit.slotBase)).toEqual([0, cubeSlots]);
    expect(layout.slotCount).toBe(cubeSlots + (scene.placed()[1]?.unit.geometry.slots.count ?? 0));
    expect(layout.instanceCount).toBe(4);
    const records = layout.units[0]?.records ?? new Float32Array();
    expect(records).toHaveLength(2 * INSTANCE_FLOATS);
    // The second instance: the rows of the turned pose, each the row of its rotation and of its translation.
    const second = INSTANCE_FLOATS;
    expect([...records.subarray(second + INSTANCE_ROWS[0], second + INSTANCE_ROWS[0] + 4)]).toEqual([0, -1, 0, 0]);
    expect([...records.subarray(second + INSTANCE_ROWS[1], second + INSTANCE_ROWS[1] + 4)]).toEqual([1, 0, 0, 50]);
    expect([...records.subarray(second + INSTANCE_ROWS[2], second + INSTANCE_ROWS[2] + 4)]).toEqual([0, 0, 1, 0]);
    expect([...records.subarray(INSTANCE_STATE, INSTANCE_STATE + 4)]).toEqual([EMPHASIS_NONE, 0, 0, 1]);
    expect([...records.subarray(second + INSTANCE_STATE, second + INSTANCE_STATE + 4)]).toEqual([
      EMPHASIS_SELECTED,
      4,
      0,
      2,
    ]);
    const sheet = layout.units[1]?.records ?? new Float32Array();
    expect(sheet[INSTANCE_STATE + 2]).toBe(cubeSlots);
    expect(sheet[INSTANCE_STATE + 3]).toBe(3);
  });

  it('keeps the faces own looks where the look of a placement has no row', () => {
    const scene = new AssemblyScene();
    scene.set(shown(twoBodies(), [placement(7, IDENTITY, { look: RED })]));
    const layout = layOutAssembly(scene.placed(), scene.placements, () => null);
    expect(layout.units[0]?.records[INSTANCE_STATE + 1]).toBe(0);
  });
});
