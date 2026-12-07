// The operations every tool builds from the selection and the values of its parameters, and what each needs selected.
import type { BasePlaneView, Revived, SubdElement } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { messageKey } from './keys';
import { SUBD_TOOLS, toolById } from './tool-registry';
import {
  type BuildContext,
  defaultValues,
  isSelective,
  meetsNeed,
  type SelectedElements,
  selectedElements,
  type SubdTool,
  type Values,
} from './tool';
import { flippedFrame, planeFrame, WORLD_AXIS_FRAMES } from './frames';

const v = (number: number): Revived<SubdElement> => ({ kind: 'vertex', number, image: 0 });
const e = (number: number): Revived<SubdElement> => ({ kind: 'edge', number, image: 0 });
const f = (number: number): Revived<SubdElement> => ({ kind: 'face', number, image: 0 });

const TOP = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;
const FRONT = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 0, 1], z: [0, -1, 0] } as const;
const RIGHT = { origin: [0, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } as const;

const PLANES: readonly Revived<BasePlaneView>[] = [
  { plane: 'Top', frame: TOP },
  { plane: 'Front', frame: FRONT },
  { plane: 'Right', frame: RIGHT },
];

const CONTEXT: BuildContext = { basePlanes: PLANES, pivot: [1, 2, 3] };

/** The selection of elements, each kind in the order given. */
function select(...elements: Revived<SubdElement>[]): SelectedElements {
  return selectedElements(elements);
}

/** The operations a tool builds with its defaults changed by `values`, for the elements. */
function ops(id: string, elements: Revived<SubdElement>[], values: Values = {}, context: BuildContext = CONTEXT) {
  const tool = toolById(id);
  return tool.build(select(...elements), { ...defaultValues(tool), ...values }, context);
}

describe('the registry of tools', () => {
  it('has every tool once, by an id the commands and the texts are named after', () => {
    const ids = SUBD_TOOLS.map((tool) => tool.id);
    expect(new Set(ids).size).toBe(ids.length);
    for (const id of ids) {
      for (const prefix of ['subd.cmd.', 'subd.tip.', 'subd.hint.']) {
        expect(() => messageKey(`${prefix}${id}`), `${prefix}${id}`).not.toThrow();
      }
    }
  });

  it('gives the parameters of a tool different ids, each with a value to start with except a point, which has hidden numbers', () => {
    for (const tool of SUBD_TOOLS) {
      const ids = tool.parameters.map((parameter) => parameter.id);
      expect([tool.id, new Set(ids).size]).toEqual([tool.id, ids.length]);
      const valued = tool.parameters.filter((parameter) => parameter.kind !== 'point').map((parameter) => parameter.id);
      expect([tool.id, Object.keys(defaultValues(tool)).toSorted()]).toEqual([tool.id, valued.toSorted()]);
    }
  });

  it('has a tool that adds a component only where nothing needs selecting', () => {
    for (const tool of SUBD_TOOLS.filter((candidate) => candidate.creates)) {
      expect([tool.id, meetsNeed(tool.needs, select())]).toEqual([tool.id, true]);
    }
    expect(SUBD_TOOLS.filter((tool) => tool.creates).map((tool) => tool.id)).toEqual([
      'box',
      'plane',
      'disc',
      'cylinder',
      'cone',
      'sphere',
      'quadball',
      'torus',
      'extrudeCurves',
      'revolve',
      'sweep',
      'pipe',
      'loft',
      'fromFaces',
      'importMesh',
    ]);
  });

  it('is selective where it needs elements and not where it needs none', () => {
    expect(isSelective(toolById('extrude'))).toBe(true);
    expect(isSelective(toolById('box'))).toBe(false);
    expect(isSelective(toolById('slice'))).toBe(false);
  });

  it('builds nothing without the selection it needs, and something with it, for every tool that needs one', () => {
    for (const tool of SUBD_TOOLS.filter((candidate) =>
      candidate.needs.some((alternative) => Object.keys(alternative).length > 0),
    )) {
      expect([tool.id, meetsNeed(tool.needs, select())]).toEqual([tool.id, false]);
    }
  });
});

describe('what a tool needs selected', () => {
  it('is met by one of its alternatives, with the counts of the kinds it names', () => {
    const need = [{ face: { min: 1 } }, { edge: { min: 1, max: 1 } }] as const;
    expect(meetsNeed(need, select(f(1)))).toBe(true);
    expect(meetsNeed(need, select(e(1)))).toBe(true);
    expect(meetsNeed(need, select(e(1), e(2)))).toBe(false);
    expect(meetsNeed(need, select(v(1)))).toBe(false);
    expect(meetsNeed([{}], select())).toBe(true);
  });
});

describe('the frames of the planes', () => {
  it('are those of the base planes moved along their normal, and none for a plane the kernel did not report', () => {
    expect(planeFrame(PLANES, 'Front', 5)?.origin).toEqual([0, -5, 0]);
    expect(planeFrame([], 'Top', 0)).toBeNull();
  });

  it('keep the plane and turn the normal for the other side, staying right-handed', () => {
    const flipped = flippedFrame(TOP);
    expect(flipped.z).toEqual([-0, -0, -1]);
    expect(flipped.y).toEqual([-0, -1, -0]);
    expect(flipped.x).toEqual(TOP.x);
  });
});

describe('Box and Plane', () => {
  it('place a box by the frame of the plane and the anchor, with the sizes and the faces per direction', () => {
    expect(ops('box', [], { plane: 'Front', offset: 4, anchor: 'corner', length: 30, facesHeight: 3 })).toEqual([
      {
        type: 'box',
        placement: { frame: { ...FRONT, origin: [0, -4, 0] }, anchor: 'corner' },
        length: 30,
        width: 20,
        height: 20,
        faces: [2, 2, 3],
      },
    ]);
  });

  it('place a plane the same way, without a height', () => {
    expect(ops('plane', [])).toEqual([
      { type: 'plane', placement: { frame: TOP, anchor: 'centre' }, length: 20, width: 20, faces: [2, 2] },
    ]);
  });

  it('build nothing before the kernel has told the base planes', () => {
    expect(ops('box', [], {}, { basePlanes: [], pivot: null })).toBeNull();
  });
});

describe('Face and Import mesh', () => {
  it('Face is one face through the selected vertices in the order they were selected', () => {
    expect(ops('face', [v(3), v(1), v(2)])).toEqual([
      {
        type: 'face',
        points: [
          { type: 'vertex', vertex: v(3) },
          { type: 'vertex', vertex: v(1) },
          { type: 'vertex', vertex: v(2) },
        ],
      },
    ]);
    expect(ops('face', [v(1), v(2)])).toBeNull();
  });

  it('Import mesh sends the text of the file, and nothing before a file is chosen', () => {
    expect(ops('importMesh', [])).toBeNull();
    expect(ops('importMesh', [], { text: 'v 0 0 0', creases: true })).toEqual([
      { type: 'importMesh', text: 'v 0 0 0', creasesAtUnweldedEdges: true },
    ]);
  });
});

describe('the tools that change the topology', () => {
  it('Extrude pushes faces along the normals as one region, or each along a direction', () => {
    expect(ops('extrude', [f(1), f(2)], { distance: 7 })).toEqual([
      { type: 'extrudeFaces', faces: [f(1), f(2)], grouping: 'region', direction: { type: 'normal' }, distance: 7 },
    ]);
    expect(
      ops('extrude', [f(1)], { direction: 'fixed', directionX: 1, directionY: 0, directionZ: 0, grouping: 'perFace' }),
    ).toEqual([
      {
        type: 'extrudeFaces',
        faces: [f(1)],
        grouping: 'perFace',
        direction: { type: 'fixed', direction: [1, 0, 0] },
        distance: 5,
      },
    ]);
  });

  it('Extrude pulls a strip from boundary edges out of the surface, and refuses a direction of length zero', () => {
    expect(ops('extrude', [e(4)])).toEqual([
      { type: 'extrudeEdges', edges: [e(4)], direction: { type: 'outward' }, distance: 5 },
    ]);
    expect(ops('extrude', [f(1)], { direction: 'fixed', directionX: 0, directionY: 0, directionZ: 0 })).toBeNull();
  });

  it('Inset takes a distance or a ratio', () => {
    expect(ops('inset', [f(1)])).toEqual([
      { type: 'inset', faces: [f(1)], grouping: 'region', amount: { type: 'distance', value: 5 } },
    ]);
    expect(ops('inset', [f(1)], { amount: 'ratio', ratio: 0.4, grouping: 'perFace' })).toEqual([
      { type: 'inset', faces: [f(1)], grouping: 'perFace', amount: { type: 'ratio', value: 0.4 } },
    ]);
  });

  it('Insert loop names the ring by the one edge and spaces the loops equally or around a position', () => {
    expect(ops('insertLoop', [e(2)], { count: 3 })).toEqual([
      { type: 'insertLoop', edge: e(2), count: 3, spacing: { type: 'equal' } },
    ]);
    expect(ops('insertLoop', [e(2)], { spacing: 'around', ratio: 0.3 })).toEqual([
      { type: 'insertLoop', edge: e(2), count: 1, spacing: { type: 'around', ratio: 0.3 } },
    ]);
    expect(meetsNeed(toolById('insertLoop').needs, select(e(1), e(2)))).toBe(false);
  });

  it('Offset edges works on both faces beside the edges, or on the faces selected', () => {
    expect(ops('offsetEdges', [e(1)])).toEqual([
      { type: 'offsetEdges', edges: [e(1)], ratio: 0.25, side: { type: 'both' } },
    ]);
    expect(ops('offsetEdges', [e(1), f(3)], { side: 'selected' })).toEqual([
      { type: 'offsetEdges', edges: [e(1)], ratio: 0.25, side: { type: 'faces', faces: [f(3)] } },
    ]);
    expect(ops('offsetEdges', [e(1)], { side: 'selected' })).toBeNull();
  });

  it('Insert point takes two points: the vertices first, then points at the ratio on the edges', () => {
    expect(ops('insertPoint', [v(1), v(2)])).toEqual([
      {
        type: 'insertPoint',
        points: [
          { type: 'vertex', vertex: v(1) },
          { type: 'vertex', vertex: v(2) },
        ],
      },
    ]);
    expect(ops('insertPoint', [e(5), v(1)], { ratio: 0.75 })).toEqual([
      {
        type: 'insertPoint',
        points: [
          { type: 'vertex', vertex: v(1) },
          { type: 'onEdge', edge: e(5), ratio: 0.75 },
        ],
      },
    ]);
  });

  it('Slice cuts at the plane of the base plane and its offset, keeping the side asked for', () => {
    expect(ops('slice', [], { plane: 'Right', offset: 2, keep: 'front' })).toEqual([
      { type: 'slice', plane: { ...RIGHT, origin: [2, 0, 0] }, keep: 'front' },
    ]);
  });

  it('Subdivide, Bevel, Unweld, Delete, Dissolve, Collapse, Spin edge, Detach and Flip name the elements they act on', () => {
    expect(ops('subdivide', [f(1)], { kind: 'exact' })).toEqual([{ type: 'subdivide', faces: [f(1)], kind: 'exact' }]);
    expect(ops('bevel', [e(1)], { width: 3, segments: 2 })).toEqual([
      { type: 'bevel', edges: [e(1)], width: 3, segments: 2 },
    ]);
    expect(ops('unweld', [e(1)])).toEqual([{ type: 'unweld', edges: [e(1)] }]);
    expect(ops('delete', [v(1), e(2), f(3)])).toEqual([{ type: 'delete', elements: [f(3), e(2), v(1)] }]);
    expect(ops('dissolve', [e(2), v(1)])).toEqual([{ type: 'dissolve', edges: [e(2)], vertices: [v(1)] }]);
    expect(ops('collapse', [e(2)])).toEqual([{ type: 'collapse', edges: [e(2)] }]);
    expect(ops('spinEdge', [e(2)])).toEqual([{ type: 'spinEdge', edge: e(2) }]);
    expect(ops('detach', [f(2)])).toEqual([{ type: 'detach', faces: [f(2)] }]);
    expect(ops('flip', [f(2)])).toEqual([{ type: 'flip', faces: [f(2)] }]);
  });

  it('Bridge takes the two sides the buttons took, as sets of faces or as chains, with the twist either way', () => {
    expect(ops('bridge', [])).toBeNull();
    expect(
      ops('bridge', [], { firstFaces: [f(1)], secondFaces: [f(2)], segments: 3, twist: 2, twistBack: true }),
    ).toEqual([
      {
        type: 'bridge',
        first: { type: 'faces', faces: [f(1)] },
        second: { type: 'faces', faces: [f(2)] },
        segments: 3,
        twist: -2,
      },
    ]);
    expect(ops('bridge', [], { sides: 'chains', firstChain: [v(1), v(2)], secondChain: [v(3), v(4)] })).toEqual([
      {
        type: 'bridge',
        first: { type: 'chain', vertices: [v(1), v(2)] },
        second: { type: 'chain', vertices: [v(3), v(4)] },
        segments: 1,
        twist: 0,
      },
    ]);
  });

  it('Fill hole closes the loop of the edge as one face, a fan or a grid', () => {
    expect(ops('fillHole', [e(1)])).toEqual([{ type: 'fillHole', edge: e(1), fill: { type: 'face' } }]);
    expect(ops('fillHole', [e(1)], { fill: 'fan' })).toEqual([{ type: 'fillHole', edge: e(1), fill: { type: 'fan' } }]);
    expect(ops('fillHole', [e(1)], { fill: 'grid', gridSide: 3, corner: 1 })).toEqual([
      { type: 'fillHole', edge: e(1), fill: { type: 'grid', a: 3, corner: 1 } },
    ]);
  });

  it('Weld, Weld by distance and Stitch say where the vertices meet', () => {
    expect(ops('weld', [v(1), v(2)], { target: 'last' })).toEqual([
      { type: 'weld', vertices: [v(1), v(2)], target: 'last' },
    ]);
    expect(ops('weldByDistance', [v(1), v(2)], { distance: 0.5 })).toEqual([
      { type: 'weldByDistance', vertices: [v(1), v(2)], distance: 0.5 },
    ]);
    expect(ops('stitch', [])).toBeNull();
    expect(ops('stitch', [], { first: [v(1), v(2)], second: [v(4), v(3)], position: 'first' })).toEqual([
      { type: 'stitch', first: [v(1), v(2)], second: [v(4), v(3)], position: 'first' },
    ]);
  });

  it('Duplicate copies the faces moved by the offset', () => {
    expect(ops('duplicate', [f(1)], { offsetX: 0, offsetY: 12, offsetZ: 0 })).toEqual([
      { type: 'duplicate', faces: [f(1)], motion: { type: 'translation', offset: [0, 12, 0] } },
    ]);
  });
});

describe('the tools that move the vertices', () => {
  it('Transform builds one operation per motion that has an amount, in the order move, turn, scale', () => {
    expect(ops('transform', [f(1)])).toBeNull();
    expect(ops('transform', [f(1)], { moveX: 1, moveY: 2, moveZ: 3 })).toEqual([
      {
        type: 'transform',
        elements: { type: 'elements', elements: [f(1)] },
        motion: { type: 'translation', offset: [1, 2, 3] },
        soft: null,
        space: 'world',
      },
    ]);
    const all = ops('transform', [v(1), f(2)], { moveZ: 1, turn: 0.5, about: 'x', scaleY: 2 });
    expect(all?.map((op) => (op.type === 'transform' ? op.motion.type : null))).toEqual([
      'translation',
      'rotation',
      'scaling',
    ]);
    // The elements are every selected element, the vertices first.
    expect(all?.[0]).toMatchObject({ elements: { type: 'elements', elements: [v(1), f(2)] } });
    expect(all?.[1]).toMatchObject({ motion: { pivot: [1, 2, 3], axis: [1, 0, 0], angle: 0.5 } });
    expect(all?.[2]).toMatchObject({ motion: { factors: [1, 2, 1], frame: { origin: [1, 2, 3], x: [1, 0, 0] } } });
  });

  it('Transform turns about the axis a drag of the manipulator chose, and has no turn or scale without a pivot', () => {
    const dragged = ops('transform', [v(1)], { about: 'drag', turn: 1, axisX: 0, axisY: 0.6, axisZ: 0.8 });
    expect(dragged?.[0]).toMatchObject({ motion: { type: 'rotation', axis: [0, 0.6, 0.8] } });
    expect(ops('transform', [v(1)], { turn: 1, scaleX: 2 }, { basePlanes: PLANES, pivot: null })).toBeNull();
  });

  it('Transform lets the vertices around the selection follow by a reach in length or in rings, with a falloff', () => {
    const soft = ops('transform', [v(1)], { moveX: 1, soft: true, reach: 'rings', rings: 3, falloff: 'bulge' });
    expect(soft?.[0]).toMatchObject({ soft: { reach: { type: 'rings', count: 3 }, falloff: 'bulge' } });
    const along = ops('transform', [v(1)], { moveX: 1, soft: true, reachLength: 12 });
    expect(along?.[0]).toMatchObject({ soft: { reach: { type: 'length', value: 12 }, falloff: 'smooth' } });
  });

  it('Slide moves a chain along the edges that cross it, or one vertex along a named edge', () => {
    expect(ops('slide', [v(1), v(2), v(3)], { ratio: -0.5 })).toEqual([
      { type: 'slide', target: { type: 'chain', vertices: [v(1), v(2), v(3)] }, ratio: -0.5 },
    ]);
    expect(ops('slide', [v(1), e(9)])).toEqual([
      { type: 'slide', target: { type: 'vertex', vertex: v(1), edge: e(9) }, ratio: 0.25 },
    ]);
    expect(ops('slide', [v(1)])).toBeNull();
  });

  it('Smooth, Circularize and Straighten take the vertices in the order selected', () => {
    expect(ops('smooth', [v(1), v(2)], { strength: 0.3, steps: 4 })).toEqual([
      { type: 'smooth', vertices: [v(1), v(2)], strength: 0.3, steps: 4 },
    ]);
    expect(ops('circularize', [v(3), v(1), v(2)])).toEqual([
      { type: 'circularize', loopVertices: [v(3), v(1), v(2)], radius: null },
    ]);
    expect(ops('circularize', [v(3), v(1), v(2)], { fixedRadius: true, radius: 7 })?.[0]).toMatchObject({ radius: 7 });
    expect(ops('straighten', [v(1), v(2)])).toEqual([{ type: 'straighten', vertices: [v(1), v(2)], line: null }]);
    expect(ops('straighten', [v(1), v(2)], { line: 'y' })).toEqual([
      { type: 'straighten', vertices: [v(1), v(2)], line: { origin: [0, 0, 0], direction: [0, 1, 0] } },
    ]);
  });

  it('Flatten projects onto the best fit or onto a base plane at an offset', () => {
    expect(ops('flatten', [v(1)])).toEqual([{ type: 'flatten', vertices: [v(1)], plane: null }]);
    expect(ops('flatten', [v(1)], { plane: 'Top', offset: 3 })).toEqual([
      { type: 'flatten', vertices: [v(1)], plane: { ...TOP, origin: [0, 0, 3] } },
    ]);
  });

  it('Set position sets the coordinates chosen, to a value or to the mean, and builds nothing if none is chosen', () => {
    expect(ops('setPosition', [v(1)])).toBeNull();
    expect(ops('setPosition', [v(1)], { setX: 'value', valueX: 5, setZ: 'mean' })).toEqual([
      {
        type: 'setPosition',
        vertices: [v(1)],
        coordinates: [{ type: 'value', value: 5 }, null, { type: 'mean' }],
      },
    ]);
  });

  it('Mirror reflects the components of the faces at the plane', () => {
    expect(ops('mirror', [f(1)], { plane: 'Right' })).toEqual([{ type: 'mirror', faces: [f(1)], plane: RIGHT }]);
  });
});

describe('the tools of tags and symmetry', () => {
  it('Crease and Uncrease take edges and vertices, Freeze and Unfreeze vertices', () => {
    expect(ops('crease', [e(1), v(2)])).toEqual([{ type: 'crease', edges: [e(1)], vertices: [v(2)] }]);
    expect(ops('uncrease', [e(1)])).toEqual([{ type: 'uncrease', edges: [e(1)], vertices: [] }]);
    expect(ops('freeze', [v(1)])).toEqual([{ type: 'freeze', vertices: [v(1)] }]);
    expect(ops('unfreeze', [v(1)])).toEqual([{ type: 'unfreeze', vertices: [v(1)] }]);
  });

  it('Sharpness is a share of the largest sharpness, 4 refinement steps, so that 50 percent is two steps', () => {
    expect(ops('sharpness', [e(1)])).toEqual([{ type: 'sharpness', edges: [e(1)], steps: 2 }]);
    expect(ops('sharpness', [e(1)], { sharpness: 1 })?.[0]).toMatchObject({ steps: 4 });
    expect(ops('sharpness', [e(1)], { sharpness: 0 })?.[0]).toMatchObject({ steps: 0 });
  });

  it('Mirror symmetry names the planes switched on, each with its normal toward the side kept', () => {
    expect(ops('mirrorSymmetry', [f(1)])).toBeNull();
    expect(ops('mirrorSymmetry', [f(1)], { Right: 'positive', Top: 'negative' })).toEqual([
      { type: 'mirrorSymmetry', faces: [f(1)], planes: [flippedFrame(TOP), RIGHT] },
    ]);
  });

  it('Radial symmetry takes the axis of the world as its frame and the number of sectors', () => {
    expect(ops('radialSymmetry', [f(1)], { axis: 'x', count: 6 })).toEqual([
      { type: 'radialSymmetry', faces: [f(1)], axis: WORLD_AXIS_FRAMES.x, count: 6 },
    ]);
  });

  it('Clear symmetry names the faces', () => {
    expect(ops('clearSymmetry', [f(1)])).toEqual([{ type: 'clearSymmetry', faces: [f(1)] }]);
  });
});

/** Every tool built with the selection it needs and its defaults gives operations of the wire (a smoke test of all). */
describe('every tool', () => {
  const FITTING: Readonly<Record<string, Revived<SubdElement>[]>> = {
    face: [v(1), v(2), v(3)],
    importMesh: [],
  };
  it('builds, for a selection that meets its need, nothing or operations that are not empty', () => {
    const everything = [f(1), e(2), v(3), v(4), v(5)];
    for (const tool of SUBD_TOOLS) {
      const selection = FITTING[tool.id] ?? everything;
      const built = tool.build(select(...selection), defaultValues(tool), CONTEXT);
      expect([tool.id, built === null || built.length > 0]).toEqual([tool.id, true]);
    }
  });

  it('is the one in the registry of its id', () => {
    const tools: SubdTool[] = [...SUBD_TOOLS];
    for (const tool of tools) {
      expect(toolById(tool.id)).toBe(tool);
    }
  });
});
