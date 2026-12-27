// Tests of the nets of a Freeform in the 3D view: which net takes picks, how a click picks control points with and
// without modifiers, the frame of the manipulator at the picked points in the axes of the entry a drag changes, which
// handle the pointer takes, and what is drawn.
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { type FreeformReport, newEntry, newFreeform } from '../features/freeform-feature';
import { BASE_COLOR } from './control-points';
import { draggedPage, pointerAt } from './dragged-page.fixture';
import {
  editableNet,
  type FaceNet,
  freeformNetsController,
  netFrame,
  netHandleAt,
  netPoint,
  type PageNets,
  paintNets,
  PICKED_COLOR,
  pickedAfter,
} from './freeform-nets';
import { type Projection, WORLD_FRAME_AXES } from './manipulator';
import { MARK_COLOR, MARK_HOVER_COLOR } from './knob';

/** The view from above, ten pixels per millimetre: the world's x to the right, its y up the screen. */
const TOP_VIEW: Projection = (point) => ({ x: 10 * point[0], y: -10 * point[1] });

/** The size of a CSS pixel on the model in `TOP_VIEW`, in mm. */
const PIXEL = 0.1;

/** The frame of the base net everywhere: along U the world's y, across it against x, the normal up. */
const SURFACE_FRAME: readonly [
  readonly [number, number, number],
  readonly [number, number, number],
  readonly [number, number, number],
] = [
  [0, 1, 0],
  [-1, 0, 0],
  [0, 0, 1],
];

/** A net of 2 × 3 control points 10 apart, i along y and j along x, its border bound but the point (1, 1). */
const NET: FaceNet = {
  face: 7,
  direction: 11,
  degree: [1, 2],
  spans: [1, 1],
  deviation: 0,
  counts: [2, 3],
  nodes: [
    [0, 0, 0],
    [10, 0, 0],
    [20, 0, 0],
    [0, 10, 0],
    [10, 10, 0],
    [20, 10, 0],
  ],
  base: [
    [0, 0, 0],
    [10, 0, 0],
    [20, 0, 0],
    [0, 10, 0],
    [10, 10, 0],
    [20, 10, 0],
  ],
  bound: [true, true, true, true, false, true],
  frames: [SURFACE_FRAME, SURFACE_FRAME, SURFACE_FRAME, SURFACE_FRAME, SURFACE_FRAME, SURFACE_FRAME],
  edges: [],
  entries: [],
};

/** The report of the one face. */
const REPORT: FreeformReport = { faces: [NET], cuts: [] };

/** The page of one face without entries. */
const FOUND: PageNets = { spec: newFreeform([7]), report: REPORT };

describe('editableNet', () => {
  it('is the net of the one face of the draft, none with several and none of a split face', () => {
    expect(editableNet(FOUND)).toBe(NET);
    const two: FreeformReport = { ...REPORT, faces: [NET, NET] };
    expect(editableNet({ spec: newFreeform([7, 8]), report: two })).toBeNull();
    const split: FreeformReport = { ...two, cuts: [{ face: 7, edge: 30, vertices: [31], angle: null, sharp: false }] };
    expect(editableNet({ spec: newFreeform([7]), report: split })).toBeNull();
  });
});

describe('netPoint and pickedAfter', () => {
  it('numbers the nodes row by row', () => {
    expect(netPoint(NET, 0)).toEqual([0, 0]);
    expect(netPoint(NET, 4)).toEqual([1, 1]);
    expect(netPoint(NET, 5)).toEqual([1, 2]);
  });

  it('picks the node alone, adds or removes it with the modifier, its row with Alt and its column with both', () => {
    expect(pickedAfter(NET, [0, 1], 4, false, false)).toEqual([4]);
    expect(pickedAfter(NET, [0, 1], 4, true, false)).toEqual([0, 1, 4]);
    expect(pickedAfter(NET, [0, 1], 1, true, false)).toEqual([0]);
    expect(pickedAfter(NET, [], 4, false, true)).toEqual([3, 4, 5]);
    expect(pickedAfter(NET, [], 4, true, true)).toEqual([1, 4]);
  });
});

describe('netFrame', () => {
  it('stands at the middle of the picked points, in the axes of the world without an entry', () => {
    expect(netFrame(FOUND, NET, [3, 5])).toEqual({ origin: [10, 10, 0], axes: WORLD_FRAME_AXES });
    expect(netFrame(FOUND, NET, [])).toBeNull();
  });

  it('takes the axes of the entry a drag changes: the frame of the surface, or the axes of its plane', () => {
    const spec = newFreeform([7]);
    const entry = newEntry(NET, [[1, 1]]);
    const surface = { ...spec, edits: [{ ...entry, frame: { type: 'surface' as const } }] };
    expect(netFrame({ spec: surface, report: REPORT }, NET, [4])?.axes).toEqual(SURFACE_FRAME);
    const planeAxes: FaceNet['entries'][number] = {
      moved: [4],
      kept: 1,
      replaced: false,
      axes: [
        [0, 0, 1],
        [1, 0, 0],
        [0, 1, 0],
      ],
    };
    const plane = {
      ...spec,
      edits: [
        { ...entry, frame: { type: 'plane' as const, plane: { type: 'base' as const, plane: 'Front' as const } } },
      ],
    };
    const reported: FreeformReport = { ...REPORT, faces: [{ ...NET, entries: [planeAxes] }] };
    expect(netFrame({ spec: plane, report: reported }, reported.faces[0] ?? NET, [4])?.axes).toEqual(planeAxes.axes);
  });
});

describe('netHandleAt', () => {
  it('takes the knob nearest the pointer, else a handle of the manipulator at the picked points', () => {
    expect(netHandleAt(TOP_VIEW, PIXEL, FOUND, [], { x: 101, y: -99 })).toEqual({ kind: 'knob', node: 4 });
    // The arrow along x of the manipulator at the point (1, 1), away from every knob.
    expect(netHandleAt(TOP_VIEW, PIXEL, FOUND, [4], { x: 150, y: -100 })).toEqual({
      kind: 'manipulator',
      handle: { kind: 'move', axis: 0 },
    });
    expect(netHandleAt(TOP_VIEW, PIXEL, FOUND, [], { x: 150, y: -100 })).toBeNull();
    // With several faces no net takes the pointer.
    expect(
      netHandleAt(TOP_VIEW, PIXEL, { spec: newFreeform([7, 8]), report: REPORT }, [], { x: 101, y: -99 }),
    ).toBeNull();
  });
});

/** The colours the knobs are filled in, with `picked` picked and `hot` hovered; the manipulator fills after them. */
function knobs(picked: readonly number[], hot: number | null): readonly string[] {
  const filled: string[] = [];
  const methods = { fillStyle: '', fill: () => filled.push(methods.fillStyle) };
  paintNets(
    { context: silentContext(methods), project: TOP_VIEW, pixel: PIXEL, occluded: () => false },
    FOUND,
    picked,
    hot,
    null,
    null,
  );
  return filled.slice(0, NET.nodes.length);
}

/** The number of strokes drawn with `picked` picked. */
function strokes(picked: readonly number[]): number {
  let count = 0;
  const methods = { stroke: () => (count += 1) };
  paintNets(
    { context: silentContext(methods), project: TOP_VIEW, pixel: PIXEL, occluded: () => false },
    FOUND,
    picked,
    null,
    null,
    null,
  );
  return count;
}

describe('paintNets', () => {
  it('fills bound knobs grey, picked ones in the colour of the selection and the hovered one in that of the hover', () => {
    expect(knobs([], null)).toEqual([BASE_COLOR, BASE_COLOR, BASE_COLOR, BASE_COLOR, MARK_COLOR, BASE_COLOR]);
    expect(knobs([4, 5], 0)).toEqual([
      MARK_HOVER_COLOR,
      BASE_COLOR,
      BASE_COLOR,
      BASE_COLOR,
      PICKED_COLOR,
      PICKED_COLOR,
    ]);
  });

  it('draws the rows and columns of the net, and the manipulator at the picked points on top', () => {
    expect(strokes([])).toBeGreaterThanOrEqual(2 + 3);
    expect(strokes([4])).toBeGreaterThan(strokes([]));
  });
});

describe('freeformNetsController', () => {
  it('picks a control point by a press alone, and adds one entry by a drag of it', () => {
    const page = draggedPage(FOUND.spec, { freeform: REPORT });
    const handles = freeformNetsController(page);
    const edits = () => {
      const now = page.shown();
      return now.type === 'freeform' ? now.edits : [];
    };
    handles.pointerDown(pointerAt(10, 10));
    handles.pointerMove(pointerAt(10, 10));
    handles.pointerUp();
    expect(edits()).toEqual([]);
    handles.pointerDown(pointerAt(10, 10));
    handles.pointerMove(pointerAt(10, 30));
    handles.pointerMove(pointerAt(30, 50));
    handles.pointerUp();
    expect(edits()).toEqual([{ ...newEntry(NET, [[1, 1]]), offset: [20, 40, 0] }]);
    handles.dispose();
  });
});
