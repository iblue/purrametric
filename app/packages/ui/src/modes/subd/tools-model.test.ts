// The operations the tools that make a cage from the model and from round shapes build, and the tools that put the surface
// on the model: Disc to Torus, Extrude Curves to Loft, From Faces, Interpolate, Thicken, Pull and Match; and what Transform
// adds to its operation for the spaces and the extrusion of an Alt drag.
import type { BasePlaneView, Revived, SubdElement } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { WORLD_AXIS_FRAMES } from './frames';
import { toolById } from './tool-registry';
import { type BuildContext, defaultValues, selectedElements, type Values } from './tool';

const v = (number: number): Revived<SubdElement> => ({ kind: 'vertex', number, image: 0 });
const e = (number: number): Revived<SubdElement> => ({ kind: 'edge', number, image: 0 });
const f = (number: number): Revived<SubdElement> => ({ kind: 'face', number, image: 0 });

const TOP = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
const FRONT = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } as const;

const PLANES: readonly Revived<BasePlaneView>[] = [
  { plane: 'Top', frame: TOP },
  { plane: 'Front', frame: FRONT },
];

const CONTEXT: BuildContext = { basePlanes: PLANES, pivot: [1, 2, 3] };

/** The operations a tool builds with its defaults changed by `values`, for the elements. */
function ops(id: string, elements: Revived<SubdElement>[], values: Values = {}, context: BuildContext = CONTEXT) {
  const tool = toolById(id);
  return tool.build(selectedElements(elements), { ...defaultValues(tool), ...values }, context);
}

describe('the round primitives', () => {
  it('Disc has the frame of the plane, its radii and the faces around and the rings', () => {
    expect(ops('disc', [], { plane: 'Front', offset: 2, innerRadius: 3 })).toEqual([
      {
        type: 'disc',
        frame: { ...FRONT, origin: [0, -2, 0] },
        radius: 10,
        innerRadius: 3,
        facesAround: 16,
        rings: 2,
      },
    ]);
  });

  it('Cylinder has its size, the faces around and along, and the ends that are closed', () => {
    expect(ops('cylinder', [], { capTop: false, along: 4, height: 30 })).toEqual([
      {
        type: 'cylinder',
        frame: TOP,
        radius: 10,
        height: 30,
        faces: [16, 4],
        caps: { bottom: true, top: false },
        capRings: 2,
      },
    ]);
  });

  it('Cone ends in a tip by default and has the radii at its base and its top', () => {
    expect(ops('cone', [])).toEqual([
      {
        type: 'cone',
        frame: TOP,
        radii: [10, 0],
        height: 20,
        faces: [16, 2],
        caps: { bottom: true, top: true },
        capRings: 2,
      },
    ]);
    expect(ops('cone', [], { radiusTop: 4 })?.[0]).toMatchObject({ radii: [10, 4] });
  });

  it('Sphere, Quadball and Torus have their radii and their faces', () => {
    expect(ops('sphere', [])).toEqual([{ type: 'sphere', frame: TOP, radius: 10, faces: [16, 8] }]);
    expect(ops('quadball', [], { faces: 5 })).toEqual([{ type: 'quadball', frame: TOP, radius: 10, faces: 5 }]);
    expect(ops('torus', [], { minorRadius: 1 })).toEqual([
      { type: 'torus', frame: TOP, majorRadius: 10, minorRadius: 1, faces: [16, 8] },
    ]);
  });

  it('are made outside the mode, need nothing selected, and wait for the base planes', () => {
    for (const id of ['disc', 'cylinder', 'cone', 'sphere', 'quadball', 'torus']) {
      expect([id, toolById(id).creates]).toEqual([id, true]);
      expect([id, ops(id, [], {}, { basePlanes: [], pivot: null })]).toEqual([id, null]);
    }
  });
});

describe('the tools that take curves of the model', () => {
  it('build nothing before a curve is picked', () => {
    for (const id of ['extrudeCurves', 'revolve', 'pipe']) {
      expect([id, ops(id, [])]).toEqual([id, null]);
    }
    expect(ops('sweep', [], { profiles: [3] })).toBeNull();
    expect(ops('fromFaces', [])).toBeNull();
  });

  it('Extrude Curves moves the curves by the vector and has the faces along them and along the vector', () => {
    expect(ops('extrudeCurves', [], { curves: [7, 8], directionZ: 0, directionX: 1, distance: 12 })).toEqual([
      { type: 'extrudeCurves', curves: [7, 8], direction: [1, 0, 0], distance: 12, faces: [8, 4] },
    ]);
    expect(ops('extrudeCurves', [], { curves: [7], directionZ: 0 })).toBeNull();
  });

  it('Revolve turns the curves about an axis of the world through a point, a full turn by default', () => {
    expect(ops('revolve', [], { curves: [7], axis: 'x', axisOriginY: 5 })).toEqual([
      {
        type: 'revolve',
        curves: [7],
        axis: { origin: [0, 5, 0], direction: [1, 0, 0] },
        angle: 2 * Math.PI,
        faces: [8, 16],
      },
    ]);
    expect(WORLD_AXIS_FRAMES.x.z).toEqual([1, 0, 0]);
  });

  it('Sweep carries the profiles along the path, and a rail is complete with the point picked on it', () => {
    expect(ops('sweep', [], { profiles: [1], path: [2] })).toEqual([
      { type: 'sweep', profiles: [1], path: [2], rail: null, faces: [8, 8] },
    ]);
    expect(ops('sweep', [], { profiles: [1], path: [2], rail: [3] })).toBeNull();
    expect(ops('sweep', [], { profiles: [1], path: [2], rail: [3], markX: 4, markY: 5, markZ: 6, markSet: 1 })).toEqual(
      [{ type: 'sweep', profiles: [1], path: [2], rail: { curves: [3], mark: [4, 5, 6] }, faces: [8, 8] }],
    );
  });

  it('Pipe has its radius, its faces and the way each end closes', () => {
    expect(ops('pipe', [], { path: [2], end: 'round', radius: 1.5 })).toEqual([
      {
        type: 'pipe',
        path: [2],
        radius: 1.5,
        faces: [8, 8],
        ends: ['open', 'round'],
        capRings: 2,
      },
    ]);
  });

  it('Loft needs every section to hold a curve, in the order of the sections', () => {
    expect(ops('loft', [])).toBeNull();
    expect(ops('loft', [], { sections: [[1, 2], []] })).toBeNull();
    expect(ops('loft', [], { sections: [[1, 2], [3], [4]], closed: true })).toEqual([
      { type: 'loft', sections: [[1, 2], [3], [4]], faces: [8, 4], closed: true },
    ]);
  });

  it('From Faces has the faces picked and the faces along their two directions', () => {
    expect(ops('fromFaces', [], { faces: [9], first: 3 })).toEqual([{ type: 'fromFaces', faces: [9], counts: [3, 4] }]);
  });

  it('start with two empty sections for a loft and none elsewhere', () => {
    expect(defaultValues(toolById('loft'))['sections']).toEqual([[], []]);
    expect(defaultValues(toolById('revolve'))['curves']).toEqual([]);
  });
});

describe('the tools that work with the surface', () => {
  it('Interpolate runs at once on the selected vertices', () => {
    expect(toolById('interpolate').parameters).toEqual([]);
    expect(ops('interpolate', [v(1), v(2)])).toEqual([{ type: 'interpolate', vertices: [v(1), v(2)] }]);
  });

  it('Thicken takes the selected faces, the distance and what the walls and the sides are', () => {
    expect(ops('thicken', [f(1)], { distance: -3, bothSides: true, withSides: false })).toEqual([
      { type: 'thicken', faces: [f(1)], distance: -3, bothSides: true, withSides: false },
    ]);
  });

  it('Pull has the vertices, the mode, the offset and the faces and bodies picked, each once', () => {
    expect(ops('pull', [v(1)])).toBeNull();
    expect(ops('pull', [v(1), v(2)], { faces: [5, 6], bodies: [6, 7], mode: 'limit', offset: 0.5 })).toEqual([
      { type: 'pull', vertices: [v(1), v(2)], mode: 'limit', offset: 0.5, targets: [5, 6, 7] },
    ]);
  });

  it('Pull names its offset as one from the target, not from a plane: its parameters are no plane', () => {
    const offset = toolById('pull').parameters.find((parameter) => parameter.id === 'offset');
    expect(offset).toMatchObject({ kind: 'length', label: 'subd.param.targetOffset' });
    expect(toolById('pull').parameters.some((parameter) => parameter.id === 'plane')).toBe(false);
  });

  it('Match has the chain in the order selected, the target, the continuity and whether it is kept', () => {
    expect(ops('match', [v(3), v(1), v(2)])).toBeNull();
    expect(ops('match', [v(3), v(1), v(2)], { target: [4], continuity: 'g1', associative: true })).toEqual([
      { type: 'match', chain: [v(3), v(1), v(2)], target: [4], continuity: 'g1', associative: true },
    ]);
  });
});

describe('Transform in a space, and with the extrusion of an Alt drag', () => {
  it('asks the kernel for the world in the spaces with one set of axes and for the normal in the space Normal', () => {
    for (const [space, wire] of [
      ['world', 'world'],
      ['view', 'world'],
      ['selection', 'world'],
      ['normal', 'normal'],
    ] as const) {
      expect([space, ops('transform', [v(1)], { space, moveZ: 1 })?.[0]]).toMatchObject([space, { space: wire }]);
    }
  });

  it('turns and scales about the pivot where the manipulator stood, not about the centre of the selection', () => {
    const moved = ops('transform', [v(1)], {
      turn: 1,
      axisX: 0,
      axisY: 0,
      axisZ: 1,
      about: 'drag',
      pivotX: 7,
      pivotY: 8,
      pivotZ: 9,
      pivotSet: 1,
    });
    expect(moved?.[0]).toMatchObject({ motion: { type: 'rotation', pivot: [7, 8, 9] } });
    const kept = ops('transform', [v(1)], { turn: 1, about: 'z', pivotX: 7, pivotSet: 0 });
    expect(kept?.[0]).toMatchObject({ motion: { pivot: [1, 2, 3] } });
  });

  it('extrudes the faces by nothing first and moves what is left, in one batch', () => {
    const batch = ops('transform', [f(1)], { extrude: true, moveZ: 4 });
    expect(batch).toEqual([
      { type: 'extrudeFaces', faces: [f(1)], grouping: 'region', direction: { type: 'normal' }, distance: 0 },
      {
        type: 'transform',
        elements: { type: 'left' },
        motion: { type: 'translation', offset: [0, 0, 4] },
        soft: null,
        space: 'world',
      },
    ]);
  });

  it('extrudes boundary edges as well, moves what is left by every motion and builds nothing where nothing can be extruded', () => {
    const batch = ops('transform', [e(3)], { extrude: true, moveX: 1, turn: 0.5, about: 'z' });
    expect(batch?.map((op) => op.type)).toEqual(['extrudeEdges', 'transform', 'transform']);
    expect(batch?.slice(1)).toEqual([
      expect.objectContaining({ elements: { type: 'left' } }),
      expect.objectContaining({ elements: { type: 'left' } }),
    ]);
    expect(ops('transform', [v(1)], { extrude: true, moveX: 1 })).toBeNull();
    // Without an amount there is nothing to do, with or without the extrusion.
    expect(ops('transform', [f(1)], { extrude: true })).toBeNull();
  });
});
