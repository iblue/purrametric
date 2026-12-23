import { describe, expect, it } from 'vitest';

import { CHAMFER_TOOL, type ChamferOptions, DEFAULT_CHAMFER } from './chamfer-tool';
import { lookupSketch, type ViewGeometry } from './sketch-model';
import { LINE_1, TEST_SKETCH, TOOL_CONTEXT } from './sketch.fixture';
import type { SketchPosition } from '@purrametric/store';
import { instantiate, NO_PREVIEW, type ToolContext, type ToolEvent } from './tools';

/** The corner of the sketch of these tests at (10, 0): the end of line 1000 along x and of line 1001 up to (10, 5). */
const CORNER = 2;
const LINE_UP = 1001;

/** The test sketch with one more entity at point 2, or two. */
function sketchWith(...geometries: readonly ViewGeometry[]) {
  return lookupSketch({
    ...TEST_SKETCH,
    entities: [
      ...TEST_SKETCH.entities,
      ...geometries.map((geometry, index) => ({
        name: LINE_UP + index,
        geometry,
        construction: false,
        defined: false,
        polylines: [],
        derivation: null,
        copy: null,
      })),
    ],
  });
}

const UP: ViewGeometry = { type: 'line', start: CORNER, end: 5 };

/** The tools' context on the sketch with the corner. */
function context(options: Partial<ChamferOptions> = {}, lookup = sketchWith(UP)): ToolContext {
  return { ...TOOL_CONTEXT, lookup, chamfer: { ...DEFAULT_CHAMFER, ...options } };
}

/** The pointer on a point of the sketch, itself at `position`. */
function onPoint(type: 'down' | 'move', point: number, position: SketchPosition): ToolEvent {
  return {
    type,
    input: {
      snap: {
        position,
        target: { kind: 'point', point, turn: 0 },
        inference: null,
        alignments: [],
        paths: [],
        guideOrigins: [],
      },
      position,
      hit: { kind: 'point', name: point, turn: 0 },
      screen: { x: 0, y: 0 },
      toggle: false,
    },
  };
}

/** The operation that cuts the corner with a first line and a size. */
function chamfer(first: number, size: object) {
  return { type: 'chamfer', corner: { type: 'name', name: CORNER }, first: { type: 'name', name: first }, size };
}

/** The effects that cut the corner with a first line as the page measures it at first. */
function cuts(first: number) {
  return [{ type: 'batch', ops: [chamfer(first, { type: 'equal', distance: DEFAULT_CHAMFER.first })] }];
}

/** What a click on the corner sends, with the pointer beside it. */
function click(position: SketchPosition, tools: ToolContext) {
  return instantiate(CHAMFER_TOOL).handle(onPoint('down', CORNER, position), tools);
}

describe('CHAMFER_TOOL', () => {
  it('sends the numbers of the chosen way', () => {
    const numbers = { first: 1.5, second: 4, angle: 0.5 };
    const beside: SketchPosition = [9.9, 0, 0];
    const sent = (way: ChamferOptions['way']) => click(beside, context({ ...numbers, way }));
    expect(sent('equal')).toEqual([{ type: 'batch', ops: [chamfer(LINE_1, { type: 'equal', distance: 1.5 })] }]);
    expect(sent('distances')).toEqual([
      { type: 'batch', ops: [chamfer(LINE_1, { type: 'distances', first: 1.5, second: 4 })] },
    ]);
    expect(sent('distanceAngle')).toEqual([
      { type: 'batch', ops: [chamfer(LINE_1, { type: 'distanceAngle', distance: 1.5, angle: 0.5 })] },
    ]);
  });

  it('puts the first distance on the line the pointer is nearer to, or on the other one when swapped', () => {
    const size = { type: 'equal', distance: DEFAULT_CHAMFER.first };
    const onLine: SketchPosition = [9.8, 0.05, 0];
    const onUp: SketchPosition = [9.95, 0.2, 0];
    for (const [position, swapped, first] of [
      [onLine, false, LINE_1],
      [onUp, false, LINE_UP],
      [onLine, true, LINE_UP],
      [onUp, true, LINE_1],
    ] as const) {
      expect(click(position, context({ swapped }))).toEqual([{ type: 'batch', ops: [chamfer(first, size)] }]);
    }
  });

  it('previews what the click would send, marks the corner, and leaves on escape', () => {
    const tool = instantiate(CHAMFER_TOOL);
    const at: SketchPosition = [9.8, 0, 0];
    const move = onPoint('move', CORNER, at);
    expect(tool.handle(move, context())).toEqual([]);
    const snap = move.type === 'move' ? move.input.snap : null;
    if (!snap) {
      throw new Error('the pointer is on a point');
    }
    expect(tool.draft(snap, context())).toEqual([chamfer(LINE_1, { type: 'equal', distance: DEFAULT_CHAMFER.first })]);
    expect(tool.preview(snap)).toEqual({ ...NO_PREVIEW, picked: [CORNER] });
    expect(tool.marksSnap()).toBe(true);
    expect(tool.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });

  it('stays on the corner whose preview cuts its lines back, until the chamfer is made or the pointer leaves', () => {
    // As the kernel previews it: the lines end at points 70 and 71, and the corner is a point beside them.
    const free = { defined: false, derivation: null, copy: null };
    const drawn = sketchWith({ type: 'line', start: 71, end: 5 }).sketch;
    const previewed = lookupSketch({
      ...drawn,
      points: [
        ...drawn.points,
        { name: 70, position: [8, 0, 0], ...free },
        { name: 71, position: [10, 2, 0], ...free },
      ],
      entities: [
        ...drawn.entities.filter(({ name }) => name !== LINE_1),
        { name: LINE_1, geometry: { type: 'line', start: 1, end: 70 }, construction: false, polylines: [], ...free },
      ],
    });
    const tool = instantiate(CHAMFER_TOOL);
    tool.handle(onPoint('move', CORNER, [9.8, 0, 0]), context());
    // The nearer line is still told by the pointer, in the preview as well.
    expect(tool.handle(onPoint('down', CORNER, [9.95, 0.2, 0]), context({}, previewed))).toEqual(cuts(LINE_UP));
    expect(tool.handle(onPoint('down', CORNER, [9.8, 0, 0]), context({}, previewed))).toEqual(cuts(LINE_1));
    tool.handle({ type: 'applied', created: [[]] }, context({}, previewed));
    expect(tool.handle(onPoint('down', CORNER, [9.8, 0, 0]), context({}, previewed))).toEqual([]);
  });

  it('takes no corner with an arc, no end alone and no branch', () => {
    const arc: ViewGeometry = { type: 'arc', center: 9, start: CORNER, mid: 11, end: 12 };
    const lookups = [sketchWith(arc), sketchWith(), sketchWith(UP, { type: 'line', start: CORNER, end: 7 })];
    for (const lookup of lookups) {
      const tool = instantiate(CHAMFER_TOOL);
      expect(tool.handle(onPoint('down', CORNER, [9.8, 0, 0]), context({}, lookup))).toEqual([]);
      expect(tool.marksSnap()).toBe(false);
    }
  });

  it('cuts two ends the kernel pairs as one corner', () => {
    // Line 1001 starts at a point 70 of its own, which the kernel says lies on point 2.
    const free = { defined: false, derivation: null, copy: null };
    const { sketch } = sketchWith({ type: 'line', start: 70, end: 5 });
    const lookup = lookupSketch({
      ...sketch,
      points: [
        ...sketch.points.filter(({ name }) => name !== CORNER),
        { name: CORNER, position: [10, 0, 0], cornerPartner: 70, ...free },
        { name: 70, position: [10, 0, 0], cornerPartner: CORNER, ...free },
      ],
    });
    expect(click([9.95, 0.2, 0], context({}, lookup))).toEqual([
      { type: 'batch', ops: [chamfer(LINE_UP, { type: 'equal', distance: DEFAULT_CHAMFER.first })] },
    ]);
  });
});
