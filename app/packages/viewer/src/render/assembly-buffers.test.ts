import { describe, expect, it } from 'vitest';

import type { Placement, Pose, ShownAssembly } from '../api';
import { type AssemblyUnit, AssemblyScene, layOutAssembly } from '../scene/assembly-scene';
import { defaultLookRow } from '../scene/view-geometry';
import { fakeGl } from '../testing/fake-gl';
import { composedView, cube, sheetOnCube } from '../testing/fixtures';
import { cubeFrame, drawFrame } from '../testing/frames';
import { AssemblyBuffers } from './assembly-buffers';
import { Renderer } from './renderer';
import { GHOST_FRAGMENT } from './shaders/surface';

const IDENTITY: Pose = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const SHIFTED: Pose = { ...IDENTITY, origin: [100, 0, 0] };

function placement(definition: number, pose: Pose, change: Partial<Placement> = {}): Placement {
  return { definition, pose, bodies: [], emphasis: null, look: null, known: null, ...change };
}

/** Definition 7, a cube and a sheet, and definition 8, a cube. */
const DEFINITIONS = new Map([
  [7, composedView(sheetOnCube())],
  [8, composedView({ bodies: [cube([0, 0, 0], [5, 5, 5]).body], faces: cube([0, 0, 0], [5, 5, 5]).faces })],
]);

/** The definitions at the placements given. */
function assembly(placements: readonly Placement[]): ShownAssembly {
  return { definitions: DEFINITIONS, placements, role: 'model' };
}

/** The rows of the default looks of a unit's slots. */
function rows(unit: AssemblyUnit): Uint16Array {
  return unit.geometry.slots.lookRows(defaultLookRow);
}

/** The scene of `shown` and its GPU copy on a fake context, laid out once. */
function uploaded(shown: ShownAssembly) {
  const fake = fakeGl({ parallel: true, complete: () => true });
  const scene = new AssemblyScene();
  scene.set(shown);
  const buffers = new AssemblyBuffers(fake.gl);
  buffers.upload(
    layOutAssembly(scene.placed(), scene.placements, () => null),
    rows,
    true,
  );
  return { fake, scene, buffers };
}

describe('AssemblyBuffers', () => {
  it('draws every unit once per instance, and counts a body per instance', () => {
    const { fake, buffers } = uploaded(assembly([placement(7, IDENTITY), placement(7, SHIFTED)]));
    expect(buffers.faceBodies).toBe(4);
    fake.drawn.length = 0;
    fake.calls.length = 0;
    buffers.faces.draw(fake.gl.TRIANGLES);
    buffers.edges.draw();
    // Two units (the cube and the sheet), each drawn in one instanced draw of its faces and one of its edges.
    expect(fake.calls.filter((call) => call === 'drawArraysInstanced')).toHaveLength(2);
    expect(fake.calls.filter((call) => call === 'drawElementsInstanced')).toHaveLength(2);
    expect(fake.drawn.map((draw) => draw.count)).toEqual([2, 2, 2, 2]);
    expect(buffers.regions.count).toBe(0);
    expect(buffers.curves.count).toBe(0);
    expect(buffers.values).toBeNull();
  });

  it('writes the slot states again only where the units or the looks changed', () => {
    const { fake, scene, buffers } = uploaded(assembly([placement(7, IDENTITY)]));
    fake.calls.length = 0;
    scene.set(assembly([placement(7, SHIFTED, { emphasis: 'hover' })]));
    buffers.upload(
      layOutAssembly(scene.placed(), scene.placements, () => null),
      rows,
      false,
    );
    expect(fake.calls).not.toContain('texImage2D');
    buffers.upload(
      layOutAssembly(scene.placed(), scene.placements, () => null),
      rows,
      true,
    );
    expect(fake.calls.filter((call) => call === 'texImage2D')).toHaveLength(1);
    fake.calls.length = 0;
    scene.set(assembly([placement(8, IDENTITY)]));
    buffers.upload(
      layOutAssembly(scene.placed(), scene.placements, () => null),
      rows,
      false,
    );
    expect(fake.calls.filter((call) => call === 'texImage2D')).toHaveLength(1);
    // The two units of definition 7 are released: four buffers each (instances, faces, edges, sides).
    expect(fake.calls.filter((call) => call === 'deleteBuffer').length).toBeGreaterThanOrEqual(8);
  });

  it('draws the sides of the triangles of every unit once they are uploaded', () => {
    const { buffers } = uploaded(assembly([placement(7, IDENTITY)]));
    expect(buffers.triangleSides.count).toBe(0);
    buffers.uploadTriangleSides();
    expect(buffers.triangleSides.count).toBeGreaterThan(0);
  });
});

describe('a frame with an assembly', () => {
  it('draws the context around the model as a ghost is drawn, and places the draws not instanced at the identity', () => {
    const fake = fakeGl({ parallel: true, complete: () => true });
    const renderer = new Renderer(fake.gl, 'full', 'light');
    expect(fake.calls.filter((call) => call === 'vertexAttrib4f')).toHaveLength(4);
    const scene = new AssemblyScene();
    scene.set({ ...assembly([placement(7, SHIFTED)]), role: 'context' });
    const context = new AssemblyBuffers(fake.gl);
    context.upload(
      layOutAssembly(scene.placed(), scene.placements, () => null),
      (unit) => unit.geometry.slots.lookRows(defaultLookRow),
      true,
    );
    const frame = { ...cubeFrame(fake.gl), context };
    drawFrame(renderer, frame);
    fake.used.length = 0;
    drawFrame(renderer, frame);
    expect(fake.used).toContain(GHOST_FRAGMENT);
    fake.used.length = 0;
    drawFrame(renderer, { ...frame, context: null });
    expect(fake.used).not.toContain(GHOST_FRAGMENT);
  });
});
