import type { Revived, SketchEntityView, SnapKindView } from '@purrametric/protocol';
import { named, type Op, type SketchPosition, turned } from '@purrametric/store';
import { assert, describe, expect, it } from 'vitest';

import {
  ARC_TOOL,
  CENTER_RECTANGLE_TOOL,
  type Clicks,
  CIRCLE_TOOL,
  CONTROL_POINT_SPLINE_TOOL,
  ELLIPSE_TOOL,
  LINE_TOOL,
  POINT_TOOL,
  POLYGON_TOOL,
  RECTANGLE_TOOL,
  SLOT_TOOL,
  SPLINE_TOOL,
  TANGENT_ARC_TOOL,
  TEXT_TOOL,
  THREE_POINT_ARC_TOOL,
} from './drawing-tools';
import {
  BRIDGE_TOOL,
  DIMENSION_TOOL,
  EXTEND_TOOL,
  FILLET_TOOL,
  INSERT_SPLINE_POINT_TOOL,
  SELECT_TOOL,
  SPLIT_TOOL,
  TRIM_TOOL,
} from './editing-tools';
import { dimensionBatch } from '../../components/DimensionEditor';
import { type Candidate, OFFSET_PAGE } from './dimensions';
import { lookupSketch, type ViewGeometry } from './sketch-model';
import {
  LINE_1,
  MODEL,
  MODEL_LOOKUP,
  PARALLEL,
  RATIO,
  RATIO_SKETCH,
  ROUND_LOOKUP,
  SURFACE_LOOKUP,
  TEST_LOOKUP,
  TEST_SKETCH,
  TOOL_CONTEXT,
  SPATIAL_SKETCH,
  TEST_OUTSIDE,
  withFreeformOf,
  withOwnOffset,
} from './sketch.fixture';
import { type WorkPlane, workPlaneAt } from './space';
import type { SketchHit, Snap, SnapTarget } from './snap';
import {
  DEFAULT_BRIDGE_END,
  DEFAULT_POLYGON_SIDES,
  DEFAULT_SPLINE_DEGREE,
  DEFAULT_TEXT_FONT,
  instantiate,
  NO_PREVIEW,
  type SketchTool,
  type ToolContext,
  type ToolEffect,
  type ToolEvent,
  type ToolInput,
  type ToolInstance,
} from './tools';

/** The text the text tool places. */
const NEW_TEXT = TOOL_CONTEXT.text;

function context(construction = false): ToolContext {
  return { ...TOOL_CONTEXT, construction };
}

/** The tools' context in a view in which two positions up to 3 apart are the same click. */
function shaky(): ToolContext {
  return { ...context(), sameClick: (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]) <= 3 };
}

/** The tools' context with the model before the sketch. */
function modelContext(): ToolContext {
  return { ...context(), lookup: MODEL_LOOKUP };
}

function free(x: number, y: number, inference: Snap['inference'] = null): Snap {
  return { position: [x, y, 0], target: { kind: 'free' }, inference, alignments: [], paths: [], guideOrigins: [] };
}

function snapped(x: number, y: number, target: SnapTarget): Snap {
  return { position: [x, y, 0], target, inference: null, alignments: [], paths: [], guideOrigins: [] };
}

function event(
  type: 'down' | 'move' | 'up' | 'doubleClick',
  snap: Snap | null,
  hit: SketchHit | null = null,
): ToolEvent {
  const position: SketchPosition | null = snap?.position ?? null;
  return {
    type,
    input: { snap, position, hit, screen: { x: position?.[0] ?? 0, y: position?.[1] ?? 0 }, toggle: false },
  };
}

/** Feeds events to a tool and collects its effects. */
function run<S>(tool: SketchTool<S>, events: readonly ToolEvent[], tools = context()) {
  const instance = instantiate(tool);
  const effects: ToolEffect[] = [];
  for (const next of events) {
    effects.push(...instance.handle(next, tools));
  }
  return { instance, effects };
}

/** The batches the effects send. */
function batches(effects: readonly ToolEffect[]): (readonly Op[])[] {
  return effects.flatMap((effect) => (effect.type === 'batch' ? [effect.ops] : []));
}

/** The operations that each end of a drag among the effects takes with it. */
function dropped(effects: readonly ToolEffect[]): (readonly Op[])[] {
  return effects.flatMap((effect) => (effect.type === 'endDrag' ? [effect.ops] : []));
}

/** The only batch the effects send. */
function batch(effects: readonly ToolEffect[]): readonly Op[] {
  const all = batches(effects);
  expect(all).toHaveLength(1);
  return all[0] ?? [];
}

const created = (op: number) => ({ type: 'created', op, index: 0 }) as const;
const name = (value: number) => ({ type: 'name', name: value }) as const;

/** A hit on a point. */
function point(value: number): SketchHit {
  return { kind: 'point', name: value, turn: 0 };
}

/** A hit on a curve. */
function curve(value: number): SketchHit {
  return { kind: 'curve', name: value, turn: 0, position: [0, 0, 0] };
}

describe('LINE_TOOL', () => {
  it('draws a segment between two clicks as one batch', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 3))]);
    expect(batch(effects)).toEqual([
      { type: 'addPoint', position: [0, 0, 0] },
      { type: 'addPoint', position: [5, 3, 0] },
      { type: 'addEntity', geometry: { type: 'line', start: created(0), end: created(1) }, construction: false },
    ]);
  });

  it('continues the chain at the end the kernel named', () => {
    const { effects, instance } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 0))]);
    expect(batches(effects)).toHaveLength(1);
    instance.handle({ type: 'applied', created: [[10], [11], [12]] }, context());
    const next = instance.handle(event('down', free(5, 5)), context());
    expect(batch(next)).toEqual([
      { type: 'addPoint', position: [5, 5, 0] },
      { type: 'addEntity', geometry: { type: 'line', start: name(11), end: created(0) }, construction: false },
    ]);
  });

  it('goes on from where the refused segment started', () => {
    const { instance } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 0))]);
    instance.handle({ type: 'refused' }, context());
    expect(instance.anchor()).toEqual([0, 0, 0]);
    instance.handle(event('down', free(5, 3)), context());
    instance.handle({ type: 'applied', created: [[2], [5], [1000]] }, context());
    // Also where it would have ended the chain.
    instance.handle(event('down', snapped(20, 0, { kind: 'point', point: 7, turn: 0 })), context());
    expect(instance.anchor()).toBeNull();
    instance.handle({ type: 'refused' }, context());
    expect(instance.anchor()).toEqual([5, 3, 0]);
  });

  it('goes on from the last end the sketch holds after an undo, and from the later one again after a redo', () => {
    // Two segments, from the free start (0, 0) over the point 2 at (10, 0) to a point 90 the test sketch does not hold.
    const { instance } = run(LINE_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      { type: 'applied', created: [[1], [2], [1000]] },
      event('down', free(20, 9)),
      { type: 'applied', created: [[90], [91]] },
    ]);
    expect(instance.anchor()).toEqual([20, 9, 0]);
    instance.revise(TEST_LOOKUP);
    expect(instance.anchor()).toEqual([10, 0, 0]);
    const added = {
      name: 90,
      position: [20, 8, 0],
      defined: false,
      derivation: null,
      copy: null,
      instance: null,
    } as const;
    instance.revise(lookupSketch({ ...TEST_SKETCH, points: [...TEST_SKETCH.points, added] }));
    expect(instance.anchor()).toEqual([20, 8, 0]);
    instance.revise(lookupSketch({ ...TEST_SKETCH, points: [], entities: [] }));
    expect(instance.anchor()).toEqual([0, 0, 0]);
    instance.revise(TEST_LOOKUP);
    // The next segment starts at the point the chain went back to, and the undone end is forgotten.
    expect(batch(instance.handle(event('down', free(30, 5)), context())).at(-1)).toMatchObject({
      geometry: { type: 'line', start: name(2), end: created(0) },
    });
    instance.handle({ type: 'refused' }, context());
    expect(instance.anchor()).toEqual([10, 0, 0]);
  });

  it('constrains a segment drawn along the horizontal of its start', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 0, { kind: 'horizontal' }))]);
    expect(batch(effects).at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'horizontalLine', line: created(2) },
    });
  });

  it('reuses an existing point and ends the chain on it', () => {
    const { effects, instance } = run(LINE_TOOL, [
      event('down', free(0, 0)),
      event('down', snapped(10, 0, { kind: 'point', point: 2, turn: 0 })),
    ]);
    expect(batch(effects).at(-1)).toMatchObject({ geometry: { type: 'line', end: name(2) } });
    expect(instance.anchor()).toBeNull();
  });

  it('puts a point snapped onto a curve on the curve, in the same batch', () => {
    const { effects } = run(LINE_TOOL, [
      event('down', snapped(5, 0, { kind: 'curve', curve: LINE_1, turn: 0 })),
      event('down', free(5, 5)),
    ]);
    expect(batch(effects)[1]).toEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: created(0), curve: name(LINE_1) },
    });
  });

  it('ignores a second click at the start, also by a hand that shakes', () => {
    expect(run(LINE_TOOL, [event('down', free(1, 1)), event('down', free(1, 1))]).effects).toEqual([]);
    const shaking = [event('down', free(1, 1)), event('down', free(3, 2)), event('doubleClick', free(3, 2))];
    expect(run(LINE_TOOL, shaking, shaky()).effects).toEqual([]);
    expect(
      batches(run(LINE_TOOL, [event('down', free(1, 1)), event('down', free(9, 2))], shaky()).effects),
    ).toHaveLength(1);
  });

  it('drops the started segment on Escape and leaves the tool on a second Escape', () => {
    const { effects, instance } = run(LINE_TOOL, [event('down', free(1, 1)), { type: 'escape' }]);
    expect(effects).toEqual([]);
    expect(instance.anchor()).toBeNull();
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });

  it('previews the segment to the pointer', () => {
    const { instance } = run(LINE_TOOL, [event('down', free(0, 0))]);
    expect(instance.preview(free(4, 0, { kind: 'horizontal' }))).toMatchObject({
      segments: [
        [
          [0, 0, 0],
          [4, 0, 0],
        ],
      ],
    });
  });

  it('draws construction geometry when asked to', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(1, 1))], context(true));
    expect(batch(effects).at(-1)).toMatchObject({ construction: true });
  });
});

/** The operation of a shape on two new points 0 and 1, with the rest of its fields. */
function shapeOn(shape: object, construction = false) {
  return { type: 'addShape', shape, construction };
}

const FIRST_TWO = [
  { type: 'addPoint', position: [0, 0, 0] },
  { type: 'addPoint', position: [4, 3, 0] },
];

describe('RECTANGLE_TOOL', () => {
  it('has the kernel construct a rectangle on its two corners', () => {
    const ops = batch(run(RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 3))]).effects);
    expect(ops).toEqual([...FIRST_TWO, shapeOn({ type: 'rectangle', first: created(0), opposite: created(1) })]);
  });

  it('joins a point it was snapped to', () => {
    const { effects } = run(RECTANGLE_TOOL, [
      event('down', free(0, 0)),
      event('down', snapped(4, 3, { kind: 'point', point: 2, turn: 0 })),
    ]);
    expect(batch(effects).at(-1)).toEqual(shapeOn({ type: 'rectangle', first: created(0), opposite: name(2) }));
  });

  it('ignores a click on its first corner', () => {
    expect(run(RECTANGLE_TOOL, [event('down', free(1, 1)), event('down', free(1, 1))]).effects).toEqual([]);
  });
});

describe('a tool that ends in a shape', () => {
  const clicks = [event('down', free(0, 0)), event('down', free(4, 3))];

  it('offers as a draft the batch a click at the pointer sends', () => {
    const { instance } = run(CIRCLE_TOOL, clicks.slice(0, 1));
    const { effects } = run(CIRCLE_TOOL, clicks);
    expect(instance.draft(free(4, 3), context())).toEqual(batch(effects));
  });

  it('offers no draft before its last click or at its last click', () => {
    const { instance } = run(SLOT_TOOL, clicks.slice(0, 1));
    expect(instance.draft(free(4, 3), context())).toBeNull();
    instance.handle(clicks[1] ?? event('down', null), context());
    expect(instance.draft(free(4, 3), context())).toBeNull();
    expect(instance.draft(free(4, 5), context())).not.toBeNull();
  });

  it('takes a click beside the last one by a hand that shakes for the same click', () => {
    const { instance, effects } = run(SLOT_TOOL, [event('down', free(0, 0)), event('down', free(2, 1))], shaky());
    expect(effects).toEqual([]);
    expect(instance.anchor()).toEqual([0, 0, 0]);
    expect(run(CIRCLE_TOOL, clicks.slice(0, 1), shaky()).instance.draft(free(2, 1), shaky())).toBeNull();
  });

  it('keeps its clicks where an undo takes what they snapped to, as free positions', () => {
    const { instance } = run(RECTANGLE_TOOL, [event('down', snapped(4, 5, { kind: 'point', point: 90, turn: 0 }))]);
    instance.revise(TEST_LOOKUP);
    expect(batch(instance.handle(event('down', free(8, 9)), context())).slice(0, 2)).toEqual([
      { type: 'addPoint', position: [4, 5, 0] },
      { type: 'addPoint', position: [8, 9, 0] },
    ]);
  });

  it('starts over only when the kernel applied its batch', () => {
    const { instance } = run(CIRCLE_TOOL, clicks);
    instance.handle({ type: 'refused' }, context());
    expect(batch(instance.handle(event('down', free(9, 9)), context())).at(-1)).toMatchObject({
      shape: { type: 'circle', on: [9, 9, 0] },
    });
    instance.handle({ type: 'applied', created: [[1], [2], [3]] }, context());
    expect(instance.handle(event('down', free(9, 9)), context())).toEqual([]);
    expect(instance.draft(free(1, 1), context())).not.toBeNull();
  });

  it('drops its clicks on Escape and leaves the tool on a second Escape', () => {
    const { effects, instance } = run(SLOT_TOOL, [event('down', free(0, 0)), { type: 'escape' }]);
    expect(effects).toEqual([]);
    expect(instance.anchor()).toBeNull();
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });

  it('hands construction geometry on', () => {
    expect(batch(run(CIRCLE_TOOL, clicks, context(true)).effects).at(-1)).toMatchObject({ construction: true });
  });
});

describe('CENTER_RECTANGLE_TOOL', () => {
  it('has the kernel construct a rectangle on its centre and a corner', () => {
    expect(batch(run(CENTER_RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 3))]).effects)).toEqual([
      ...FIRST_TWO,
      shapeOn({ type: 'centerRectangle', center: created(0), corner: created(1) }),
    ]);
  });

  it('centres the rectangle on a point it was snapped to', () => {
    const { effects } = run(CENTER_RECTANGLE_TOOL, [
      event('down', snapped(0, 0, { kind: 'point', point: 2, turn: 0 })),
      event('down', free(4, 3)),
    ]);
    expect(batch(effects).at(-1)).toEqual(shapeOn({ type: 'centerRectangle', center: name(2), corner: created(0) }));
  });
});

describe('SLOT_TOOL', () => {
  it('has the kernel construct a slot on its centres from the point that sets the width', () => {
    const ops = batch(
      run(SLOT_TOOL, [event('down', free(0, 0)), event('down', free(4, 3)), event('down', free(3, 2))]).effects,
    );
    expect(ops).toEqual([
      ...FIRST_TWO,
      shapeOn({ type: 'slot', first: created(0), second: created(1), width: [3, 2, 0] }),
    ]);
  });

  it('aligns the centres as the second was snapped along the first', () => {
    const { effects } = run(SLOT_TOOL, [
      event('down', free(0, 0)),
      event('down', free(0, 10, { kind: 'vertical' })),
      event('down', free(2, 5)),
    ]);
    expect(batch(effects)[2]).toEqual({
      type: 'addConstraint',
      constraint: { type: 'verticalPoints', a: created(0), b: created(1) },
    });
  });

  it('uses the existing points it was snapped to as centres', () => {
    const { effects } = run(SLOT_TOOL, [
      event('down', snapped(0, 0, { kind: 'point', point: 2, turn: 0 })),
      event('down', snapped(10, 0, { kind: 'point', point: 3, turn: 0 })),
      event('down', free(3, 2)),
    ]);
    expect(batch(effects)).toEqual([shapeOn({ type: 'slot', first: name(2), second: name(3), width: [3, 2, 0] })]);
  });

  it('aligns the pointer with the first centre while the second is placed', () => {
    const { instance } = run(SLOT_TOOL, [event('down', free(1, 2))]);
    expect(instance.anchor()).toEqual([1, 2, 0]);
  });

  it('shows the axis itself and leaves the outline to the kernel', () => {
    const { instance } = run(SLOT_TOOL, [event('down', free(0, 0))]);
    expect(instance.preview(free(10, 0, { kind: 'horizontal' }))).toMatchObject({
      segments: [
        [
          [0, 0, 0],
          [10, 0, 0],
        ],
      ],
    });
    instance.handle(event('down', free(10, 0)), context());
    expect(instance.preview(free(5, 2))).toEqual(NO_PREVIEW);
  });
});

describe('CIRCLE_TOOL', () => {
  it('has the kernel construct a circle through the second click', () => {
    const { effects } = run(CIRCLE_TOOL, [event('down', free(1, 1)), event('down', free(4, 5))]);
    expect(batch(effects).at(-1)).toEqual(shapeOn({ type: 'circle', center: created(0), on: [4, 5, 0] }));
  });

  it('puts a point it was snapped to on the circle', () => {
    const { effects } = run(CIRCLE_TOOL, [
      event('down', free(0, 0)),
      event('down', snapped(10, 0, { kind: 'point', point: 2, turn: 0 })),
    ]);
    expect(batch(effects).at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: name(2), curve: created(1) },
    });
  });
});

describe('POLYGON_TOOL', () => {
  it('has the kernel construct a polygon of the chosen number of sides, kept where its corner was placed', () => {
    const { effects } = run(POLYGON_TOOL, [
      event('down', snapped(0, 0, { kind: 'point', point: 50, turn: 0 })),
      event('down', free(8, 0, { kind: 'horizontal' })),
    ]);
    expect(batch(effects)).toEqual([
      { type: 'addPoint', position: [8, 0, 0] },
      { type: 'addConstraint', constraint: { type: 'horizontalPoints', a: name(50), b: created(0) } },
      shapeOn({ type: 'polygon', center: name(50), corner: created(0), sides: DEFAULT_POLYGON_SIDES }),
    ]);
  });
});

describe('ELLIPSE_TOOL', () => {
  it('has the kernel construct an ellipse from its centre, the end of a semi-axis and its width', () => {
    const { effects } = run(ELLIPSE_TOOL, [
      event('down', free(1, 1)),
      event('down', free(9, 2)),
      event('down', free(4, 5)),
    ]);
    expect(batch(effects)).toEqual([
      { type: 'addPoint', position: [1, 1, 0] },
      { type: 'addPoint', position: [9, 2, 0] },
      shapeOn({ type: 'ellipse', center: created(0), major: created(1), width: [4, 5, 0] }),
    ]);
  });

  it('keeps a semi-axis on the horizontal it was placed on, and is built on existing points', () => {
    const { effects } = run(ELLIPSE_TOOL, [
      event('down', snapped(0, 0, { kind: 'point', point: 50, turn: 0 })),
      event('down', free(8, 0, { kind: 'horizontal' })),
      event('down', free(4, 5)),
    ]);
    expect(batch(effects)).toEqual([
      { type: 'addPoint', position: [8, 0, 0] },
      { type: 'addConstraint', constraint: { type: 'horizontalPoints', a: name(50), b: created(0) } },
      shapeOn({ type: 'ellipse', center: name(50), major: created(0), width: [4, 5, 0] }),
    ]);
  });

  it('shows the semi-axis itself, offers the ellipse as a draft, and keeps its clicks when it is refused', () => {
    const { instance } = run(ELLIPSE_TOOL, [event('down', free(0, 0))]);
    expect(instance.preview(free(8, 0))).toMatchObject({
      segments: [
        [
          [0, 0, 0],
          [8, 0, 0],
        ],
      ],
    });
    instance.handle(event('down', free(8, 0)), context());
    const draft = instance.draft(free(4, 5), context());
    expect(batch(instance.handle(event('down', free(4, 5)), context()))).toEqual(draft);
    instance.handle({ type: 'refused' }, context());
    expect(instance.draft(free(4, 5), context())).toEqual(draft);
    instance.handle({ type: 'applied', created: [] }, context());
    expect(instance.draft(free(4, 5), context())).toBeNull();
  });
});

/** The operation of an arc on two new points 0 and 1. */
function centerArc(fields: object) {
  return shapeOn({
    type: 'centerArc',
    center: created(0),
    start: created(1),
    end: null,
    normal: [0, 0, 1],
    ...fields,
  });
}

describe('an undo while a tool holds clicks', () => {
  it('takes the points of a spline back one by one', () => {
    const { instance } = run(SPLINE_TOOL, [
      event('down', free(0, 0)),
      event('down', free(4, 3)),
      event('down', free(8, 0)),
      event('down', free(12, 9)),
    ]);
    instance.goBack(context());
    expect(instance.canGoBack()).toBe(true);
    // The spline goes on from the point before.
    expect(instance.anchor()).toEqual([8, 0, 0]);
    instance.handle(event('down', free(12, 1)), context());
    const places = batch(instance.handle({ type: 'enter' }, context())).flatMap((op) =>
      op.type === 'addPoint' ? [op.position] : [],
    );
    expect(places).toEqual([
      [0, 0, 0],
      [4, 3, 0],
      [8, 0, 0],
      [12, 1, 0],
    ]);
    for (let clicks = 4; clicks > 0; clicks -= 1) {
      expect(instance.canGoBack()).toBe(true);
      instance.goBack(context());
    }
    expect(instance.canGoBack()).toBe(false);
    // Nothing is left to take back, which changes nothing.
    instance.goBack(context());
    expect(instance.draft(free(1, 1), context())).toBeNull();
  });

  it('takes back the start of an arc, then its centre', () => {
    const { instance } = run(ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('move', free(0, 10)),
    ]);
    instance.goBack(context());
    expect(instance.held()).toEqual([0, 0, 0]);
    expect(instance.draft(free(0, 10), context())).toBeNull();
    // Another start, around the same centre.
    instance.handle(event('down', free(5, 0)), context());
    instance.handle(event('move', free(4, 3)), context());
    expect(batch(instance.handle(event('down', free(0, 5)), context())).slice(0, 2)).toEqual([
      { type: 'addPoint', position: [0, 0, 0] },
      { type: 'addPoint', position: [5, 0, 0] },
    ]);
    instance.goBack(context());
    instance.goBack(context());
    expect(instance.held()).toBeNull();
    expect(instance.canGoBack()).toBe(false);
  });

  it('takes back the corner of a rectangle and the first pick of a bridge', () => {
    const rectangle = run(RECTANGLE_TOOL, [event('down', free(0, 0))]).instance;
    rectangle.goBack(context());
    expect(rectangle.draft(free(4, 3), context())).toBeNull();
    const bridge = run(BRIDGE_TOOL, [
      event('down', null, { kind: 'curve', name: LINE_1, position: [2, 0, 0], turn: 0 }),
    ]).instance;
    expect(bridge.canGoBack()).toBe(true);
    bridge.goBack(context());
    expect(bridge.preview(null)).toEqual(NO_PREVIEW);
  });

  it('takes back the first start of a line, and leaves the ends of its segments to the undo of the sketch', () => {
    const { instance } = run(LINE_TOOL, [event('down', free(0, 0))]);
    expect(instance.canGoBack()).toBe(true);
    instance.goBack(context());
    expect(instance.anchor()).toBeNull();
    const chain = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 0))]).instance;
    expect(chain.canGoBack()).toBe(false);
    chain.goBack(context());
    expect(chain.anchor()).toEqual([5, 0, 0]);
  });

  it('has nothing to take back where every click is sent', () => {
    expect(run(POINT_TOOL, [event('down', free(1, 1))]).instance.canGoBack()).toBe(false);
  });
});

describe('ARC_TOOL', () => {
  it('has the kernel construct the arc in the direction the pointer swept', () => {
    const { effects } = run(ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('move', free(7, 7)),
      event('move', free(0, 10)),
      event('down', free(0, 5)),
    ]);
    expect(batch(effects).at(-1)).toEqual(centerArc({ towards: [0, 5, 0], counterclockwise: true }));
  });

  it('draws the other way round when the pointer sweeps clockwise', () => {
    const { effects } = run(ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('move', free(7, -7)),
      event('down', free(0, -10)),
    ]);
    expect(batch(effects).at(-1)).toEqual(centerArc({ towards: [0, -10, 0], counterclockwise: false }));
  });

  it('ends on a point it was snapped to', () => {
    const { effects } = run(ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('down', snapped(0, 10, { kind: 'point', point: 2, turn: 0 })),
    ]);
    expect(batch(effects).at(-1)).toEqual(centerArc({ towards: [0, 10, 0], end: name(2), counterclockwise: true }));
  });

  it('draws nothing before the pointer moved around the centre or after a full turn', () => {
    const start = [event('down', free(0, 0)), event('down', free(10, 0))];
    expect(batches(run(ARC_TOOL, [...start, event('down', free(10, 0))]).effects)).toEqual([]);
    const turn = [free(0, 10), free(-10, 0), free(0, -10), free(10, -1)].map((snap) => event('move', snap));
    expect(
      batches(run(ARC_TOOL, [...start, ...turn, event('move', free(10, 1)), event('down', free(10, 1))]).effects),
    ).toEqual([]);
  });

  it('offers as a draft what a click at the pointer sends, and stays when the kernel refuses it', () => {
    const { instance } = run(ARC_TOOL, [event('down', free(0, 0)), event('down', free(10, 0))]);
    const draft = instance.draft(free(0, 10), context());
    expect(batch(instance.handle(event('down', free(0, 10)), context()))).toEqual(draft);
    instance.handle({ type: 'refused' }, context());
    expect(instance.draft(free(0, 10), context())).toEqual(draft);
    instance.handle({ type: 'applied', created: [] }, context());
    expect(instance.draft(free(0, 10), context())).toBeNull();
  });

  it('shows the radius itself', () => {
    const { instance } = run(ARC_TOOL, [event('down', free(0, 0)), event('down', free(10, 0))]);
    expect(instance.preview(free(0, 10)).segments).toEqual([
      [
        [0, 0, 0],
        [10, 0, 0],
      ],
    ]);
  });
});

describe('THREE_POINT_ARC_TOOL', () => {
  it('goes on from its last click, where the work plane of a 3D sketch lies', () => {
    const [start, end] = [free(0, 0), free(8, 3)];
    const { instance } = run(THREE_POINT_ARC_TOOL, [event('down', start)]);
    expect(instance.held()).toEqual(start.position);
    instance.handle(event('down', end), context());
    expect([instance.anchor(), instance.held()]).toEqual([null, end.position]);
  });

  it('has the kernel construct the arc from the start to the end through the third point', () => {
    const { effects } = run(THREE_POINT_ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(4, 3)),
      event('move', free(3, 5)),
      event('down', free(0, 10)),
    ]);
    expect(batch(effects)).toEqual([
      ...FIRST_TWO,
      shapeOn({ type: 'arcThrough', start: created(0), end: created(1), through: [0, 10, 0] }),
    ]);
  });

  it('joins snapped points and puts a third point it was snapped to on the arc', () => {
    const { effects } = run(THREE_POINT_ARC_TOOL, [
      event('down', snapped(10, 0, { kind: 'point', point: 2, turn: 0 })),
      event('down', free(-10, 0)),
      event('down', snapped(0, 10, { kind: 'point', point: 5, turn: 0 })),
    ]);
    const ops = batch(effects);
    expect(ops.at(-2)).toMatchObject({ shape: { type: 'arcThrough', start: name(2) } });
    expect(ops.at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: name(5), curve: created(1) },
    });
  });

  it('ignores a click at the start and leaves a line of three points to the kernel', () => {
    const { effects, instance } = run(THREE_POINT_ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(0, 0)),
      event('down', free(10, 0)),
    ]);
    expect(effects).toEqual([]);
    expect(batch(instance.handle(event('down', free(5, 0)), context())).at(-1)).toMatchObject({
      shape: { type: 'arcThrough', through: [5, 0, 0] },
    });
  });
});

describe('SPLINE_TOOL', () => {
  const open = { type: 'open', start: null, end: null } as const;

  it('ends an open spline through its clicks on a double click', () => {
    const { effects } = run(SPLINE_TOOL, [
      event('down', free(0, 0)),
      event('down', free(4, 3)),
      event('down', free(8, 0)),
      event('doubleClick', free(8, 0)),
    ]);
    expect(batch(effects)).toEqual([
      { type: 'addPoint', position: [0, 0, 0] },
      { type: 'addPoint', position: [4, 3, 0] },
      { type: 'addPoint', position: [8, 0, 0] },
      {
        type: 'addEntity',
        geometry: {
          type: 'interpolatingSpline',
          points: [created(0), created(1), created(2)],
          ends: open,
          nodes: null,
        },
        construction: false,
      },
    ]);
  });

  it('ends an open spline through its clicks on Escape, as Enter does, and drops what follows the pointer', () => {
    const clicks = [event('down', free(0, 0)), event('down', free(4, 3)), event('move', free(9, 9))];
    const escaped = run(SPLINE_TOOL, [...clicks, { type: 'escape' }]);
    expect(batch(escaped.effects)).toEqual(batch(run(SPLINE_TOOL, [...clicks, { type: 'enter' }]).effects));
    expect(batch(escaped.effects).at(-1)).toMatchObject({
      geometry: { type: 'interpolatingSpline', points: [created(0), created(1)], ends: open },
    });
    escaped.instance.handle({ type: 'applied', created: [] }, context());
    expect(escaped.instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });

  it('drops a single click on Escape, then leaves', () => {
    const { effects, instance } = run(SPLINE_TOOL, [event('down', free(0, 0)), { type: 'escape' }]);
    expect(effects).toEqual([]);
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });

  it('closes on a click on its first point and shares a point it snapped to', () => {
    const { effects } = run(SPLINE_TOOL, [
      event('down', snapped(0, 0, { kind: 'point', point: 2, turn: 0 })),
      event('down', free(4, 0)),
      event('down', free(2, 3)),
      event('down', free(0, 0)),
    ]);
    expect(batch(effects).at(-1)).toEqual({
      type: 'addEntity',
      geometry: {
        type: 'interpolatingSpline',
        points: [name(2), created(0), created(1)],
        ends: { type: 'closed' },
        nodes: null,
      },
      construction: false,
    });
  });

  it('drafts the spline that would end at the pointer, and sends nothing before two points', () => {
    const instance = instantiate<Clicks>(SPLINE_TOOL);
    expect(instance.draft(free(1, 1), context())).toBeNull();
    expect(instance.handle({ type: 'enter' }, context())).toEqual([]);
    instance.handle(event('down', free(0, 0)), context());
    expect(instance.draft(free(5, 2), context())?.at(-1)).toMatchObject({
      geometry: { type: 'interpolatingSpline', points: [created(0), created(1)], ends: open, nodes: null },
    });
    expect(instance.draft(free(0, 0), context())).toBeNull();
  });
});

describe.each([
  ['SPLINE_TOOL', SPLINE_TOOL],
  ['CONTROL_POINT_SPLINE_TOOL', CONTROL_POINT_SPLINE_TOOL],
])('%s between its clicks', (_, tool) => {
  it('keeps showing what is drawn while the pointer rests on the last click or is outside the view', () => {
    const { instance } = run<Clicks>(tool, [event('down', free(0, 0))]);
    // One click is no spline yet: the tool marks it itself.
    expect(instance.draft(free(0, 0), context())).toBeNull();
    expect(instance.draft(null, context())).toBeNull();
    expect(instance.preview(free(0, 0)).points).toEqual([[0, 0, 0]]);
    instance.handle(event('down', free(4, 3)), context());
    instance.handle(event('down', free(8, 0)), context());
    const onLast = instance.draft(free(8, 0), context());
    expect(onLast).toEqual(batch(instance.handle({ type: 'enter' }, context())));
    expect(instance.draft(null, context())).toEqual(onLast);
    expect(instance.draft(free(12, 1), context())).toHaveLength(5);
  });
});

/** The tools' context with a chosen degree of a spline by control points. */
const ofDegree = (splineDegree: number): ToolContext => ({ ...context(), splineDegree });
/** The spline by control points on the points created by the first `n` operations. */
const byControlPoints = (n: number, degree: number, closed: boolean) => ({
  type: 'addEntity',
  geometry: {
    type: 'controlPointSpline',
    points: Array.from({ length: n }, (_, op) => created(op)),
    degree,
    closed,
    knots: null,
  },
  construction: false,
});
/** Clicks at distinct free positions, zigzagging along x. */
const zigzag = (n: number) => Array.from({ length: n }, (_, i) => event('down', free(4 * i, i % 2)));

/** The last operation of the spline by control points on `n` zigzag clicks ended by Enter, of a chosen degree. */
const ended = (n: number, chosen: number) =>
  batch(run(CONTROL_POINT_SPLINE_TOOL, [...zigzag(n), { type: 'enter' }], ofDegree(chosen)).effects).at(-1);

describe('CONTROL_POINT_SPLINE_TOOL', () => {
  it('ends an open spline on its clicks on a double click, of the chosen degree', () => {
    const { effects } = run(CONTROL_POINT_SPLINE_TOOL, [...zigzag(5), event('doubleClick', free(16, 0))]);
    expect(batch(effects)).toEqual([
      ...[0, 4, 8, 12, 16].map((x, i) => ({ type: 'addPoint', position: [x, i % 2, 0] })),
      byControlPoints(5, DEFAULT_SPLINE_DEGREE, false),
    ]);
  });

  it('gives a spline of few points their number less one as its degree: a line, a parabola, a cubic', () => {
    expect(ended(2, DEFAULT_SPLINE_DEGREE)).toEqual(byControlPoints(2, 1, false));
    expect(ended(3, DEFAULT_SPLINE_DEGREE)).toEqual(byControlPoints(3, 2, false));
    expect(ended(4, 7)).toEqual(byControlPoints(4, 3, false));
    expect(ended(9, 7)).toEqual(byControlPoints(9, 7, false));
  });

  it('ends a spline of degree 1 or 2 with the click that completes its one span, as Enter would there', () => {
    for (const degree of [1, 2]) {
      const { effects } = run(CONTROL_POINT_SPLINE_TOOL, zigzag(degree + 1), ofDegree(degree));
      const entered = run(CONTROL_POINT_SPLINE_TOOL, [...zigzag(degree + 1), { type: 'enter' }], ofDegree(3));
      expect(batch(effects)).toEqual(batch(entered.effects));
      expect(batch(effects).at(-1)).toEqual(byControlPoints(degree + 1, degree, false));
    }
    // A cubic takes more points.
    expect(run(CONTROL_POINT_SPLINE_TOOL, zigzag(4), ofDegree(3)).effects).toEqual([]);
  });

  it('closes on a click on its first point after four points, with the degree they allow', () => {
    const closing = [...zigzag(4), event('down', free(0, 0))];
    expect(batch(run(CONTROL_POINT_SPLINE_TOOL, closing).effects).at(-1)).toEqual(byControlPoints(4, 3, true));
    expect(batch(run(CONTROL_POINT_SPLINE_TOOL, closing, ofDegree(5)).effects).at(-1)).toEqual(
      byControlPoints(4, 3, true),
    );
  });

  it('takes a click on its first point as one more point before four points, as the spline tool does before three', () => {
    const { effects, instance } = run(CONTROL_POINT_SPLINE_TOOL, [...zigzag(3), event('down', free(0, 0))]);
    expect(effects).toEqual([]);
    expect(batch(instance.handle({ type: 'enter' }, context())).at(-1)).toEqual(byControlPoints(4, 3, false));
  });

  it('drafts the spline that would end at the pointer, and sends nothing before two points', () => {
    const instance = instantiate<Clicks>(CONTROL_POINT_SPLINE_TOOL);
    expect(instance.draft(free(1, 1), context())).toBeNull();
    expect(instance.handle({ type: 'enter' }, context())).toEqual([]);
    instance.handle(event('down', free(0, 0)), context());
    expect(instance.draft(free(5, 2), context())?.at(-1)).toEqual(byControlPoints(2, 1, false));
    expect(instance.draft(free(0, 0), context())).toBeNull();
  });

  it('ends on Escape as on Enter, and leaves without clicks', () => {
    const escaped = run(CONTROL_POINT_SPLINE_TOOL, [...zigzag(3), { type: 'escape' }]);
    expect(batch(escaped.effects)).toEqual(
      batch(run(CONTROL_POINT_SPLINE_TOOL, [...zigzag(3), { type: 'enter' }]).effects),
    );
    escaped.instance.handle({ type: 'applied', created: [] }, context());
    expect(escaped.instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });
});

describe('TEXT_TOOL', () => {
  /** The test sketch with a text 530. */
  const lookup = lookupSketch({
    ...TEST_SKETCH,
    entities: [
      ...TEST_SKETCH.entities,
      {
        name: 530,
        geometry: { type: 'text', origin: 3, top: 5, text: 'Ab', font: DEFAULT_TEXT_FONT },
        construction: false,
        defined: false,
        polylines: [],
        derivation: null,
        copy: null,
        instance: null,
      },
    ],
  });
  const onText: SketchHit = { kind: 'curve', name: 530, turn: 0, position: [1, 5, 0] };
  const withText = (selection: readonly number[]) => ({ ...context(), lookup, selection });

  it('places a text with one click, as it drafts it, and lets the user type it', () => {
    const instance = instantiate(TEXT_TOOL);
    const placed = [
      { type: 'addPoint', position: [1, 2, 0] },
      shapeOn({ type: 'text', origin: created(0), ...NEW_TEXT }),
    ];
    expect(instance.draft(free(1, 2), context())).toEqual(placed);
    expect(instance.preview(free(1, 2))).toEqual(NO_PREVIEW);
    expect(batch(instance.handle(event('down', free(1, 2)), context()))).toEqual(placed);
    // Nothing is drafted on top of what is being placed.
    expect(instance.draft(free(1, 2), context())).toBeNull();
    expect(instance.handle({ type: 'applied', created: [[70], [71, 72]] }, context())).toEqual([
      { type: 'editText', text: 71 },
    ]);
  });

  it('begins on an existing point', () => {
    const { effects } = run(TEXT_TOOL, [event('down', snapped(10, 0, { kind: 'point', point: 2, turn: 0 }))]);
    expect(batch(effects)).toEqual([shapeOn({ type: 'text', origin: name(2), ...NEW_TEXT })]);
  });

  it('can place again after the kernel refused a text', () => {
    const instance = instantiate(TEXT_TOOL);
    instance.handle(event('down', free(1, 2)), context());
    instance.handle({ type: 'refused' }, context());
    expect(instance.draft(free(1, 2), context())).not.toBeNull();
  });

  it('lets the user type a text that is clicked, and ends that with a click or Escape without placing another', () => {
    const instance = instantiate(TEXT_TOOL);
    const none = { type: 'select', names: [], toggle: false };
    expect(instance.handle(event('down', free(1, 5), onText), withText([]))).toEqual([{ type: 'editText', text: 530 }]);
    expect(instance.draft(free(8, 8), withText([530]))).toBeNull();
    expect(instance.handle(event('down', free(8, 8)), withText([530]))).toEqual([none]);
    expect(instance.handle({ type: 'escape' }, withText([530]))).toEqual([none]);
    expect(instance.handle({ type: 'escape' }, withText([]))).toEqual([{ type: 'exitTool' }]);
  });

  it('drafts none over a text, which a click takes there, and goes on beside it', () => {
    const instance = instantiate(TEXT_TOOL);
    instance.handle(event('move', free(1, 5), onText), withText([]));
    expect(instance.draft(free(1, 5), withText([]))).toBeNull();
    expect(instance.marksSnap()).toBe(false);
    instance.handle(event('move', free(9, 9)), withText([]));
    expect(instance.draft(free(9, 9), withText([]))).not.toBeNull();
    expect(instance.marksSnap()).toBe(true);
  });

  it('is what a double click on a text with the selection does', () => {
    const { effects } = run(SELECT_TOOL, [event('doubleClick', free(1, 5), onText)], withText([]));
    expect(effects).toEqual([{ type: 'editText', text: 530 }]);
  });
});

describe('POINT_TOOL', () => {
  it('places a point entity on a new point', () => {
    expect(batch(run(POINT_TOOL, [event('down', free(2, 2))]).effects)).toEqual([
      { type: 'addPoint', position: [2, 2, 0] },
      { type: 'addEntity', geometry: { type: 'point', point: created(0) }, construction: false },
    ]);
  });
});

describe('TRIM_TOOL', () => {
  it('trims the entity under the pointer at the click', () => {
    const hit: SketchHit = { kind: 'curve', name: LINE_1, turn: 0, position: [3, 0, 0] };
    expect(batch(run(TRIM_TOOL, [event('down', free(3, 0), hit)]).effects)).toEqual([
      { type: 'trim', entity: name(LINE_1), pick: [3, 0, 0] },
    ]);
  });

  it('does nothing beside the entities', () => {
    expect(run(TRIM_TOOL, [event('down', free(3, 9))]).effects).toEqual([]);
  });

  it('trims no edge of the model, which is no entity of the sketch', () => {
    const hit: SketchHit = { kind: 'curve', name: MODEL.line, turn: 0, position: [3, 9, 0] };
    expect(run(TRIM_TOOL, [event('down', free(3, 9), hit)], modelContext()).effects).toEqual([]);
  });
});

/** An entity of the user on a geometry, as the kernel sends it. */
const splineEntity = (entity: number, geometry: ViewGeometry): Revived<SketchEntityView> => ({
  name: entity,
  geometry,
  construction: false,
  defined: false,
  polylines: [],
  derivation: null,
  copy: null,
  instance: null,
});

describe('INSERT_SPLINE_POINT_TOOL', () => {
  /** The test sketch with a spline 520 through points 1, 2 and 5 and a spline 521 by control points 3, 7, 9 and 12. */
  const lookup = lookupSketch({
    ...TEST_SKETCH,
    entities: [
      ...TEST_SKETCH.entities,
      splineEntity(520, { type: 'interpolatingSpline', points: [1, 2, 5], ends: { type: 'closed' }, nodes: null }),
      splineEntity(521, { type: 'controlPointSpline', points: [3, 7, 9, 12], degree: 3, closed: false, knots: null }),
    ],
  });
  const withSplines = (): ToolContext => ({ ...context(), lookup });
  const clickOn = (entity: number) =>
    run(
      INSERT_SPLINE_POINT_TOOL,
      [event('down', free(4, 1), { kind: 'curve', name: entity, turn: 0, position: [4, 1, 0] })],
      withSplines(),
    );

  it('inserts a point into the spline of either kind under the pointer, where it is clicked', () => {
    for (const spline of [520, 521]) {
      expect(batch(clickOn(spline).effects)).toEqual([
        { type: 'insertSplinePoint', entity: name(spline), position: [4, 1, 0] },
      ]);
    }
  });

  it('lets the kernel say that another curve takes none', () => {
    expect(batch(clickOn(LINE_1).effects)).toEqual([
      { type: 'insertSplinePoint', entity: name(LINE_1), position: [4, 1, 0] },
    ]);
  });

  it('inserts none on a point or beside the entities, and leaves on Escape', () => {
    expect(run(INSERT_SPLINE_POINT_TOOL, [event('down', free(0, 0), point(1))], withSplines()).effects).toEqual([]);
    expect(run(INSERT_SPLINE_POINT_TOOL, [event('down', free(3, 9))], withSplines()).effects).toEqual([]);
    expect(run(INSERT_SPLINE_POINT_TOOL, [{ type: 'escape' }], withSplines()).effects).toEqual([{ type: 'exitTool' }]);
  });
});

/** The test sketch with a point 60 on line 1000 at (4, 0), the middle of line 4 as well. */
const WITH_POINT_ON_LINES = lookupSketch({
  ...TEST_SKETCH,
  points: [
    ...TEST_SKETCH.points,
    { name: 60, position: [4, 0, 0], defined: false, derivation: null, copy: null, instance: null },
  ],
  constraints: [
    ...TEST_SKETCH.constraints,
    { name: 61, constraint: { type: 'pointOnCurve', point: 60, curve: LINE_1 }, dimension: null },
    { name: 62, constraint: { type: 'midpoint', point: 60, curve: 4 }, dimension: null },
    { name: 63, constraint: { type: 'pointOnCurve', point: 60, curve: 6 }, dimension: null },
  ],
});

/** The new point between the two pieces of the split that is operation 0. */
const between = { type: 'created', op: 0, index: 2 } as const;
/** The split of line 1000 at a position. */
const splitLine = (position: SketchPosition) => ({
  type: 'split',
  entity: name(LINE_1),
  at: { type: 'nearest', position },
});
/** A click on line 1000 with the pointer snapped. */
const onLine = (snap: Snap) => event('down', snap, curve(LINE_1));

/** What a click on line 1000 sends, snapped to a target. */
const splitSnappedTo = (target: SnapTarget) => batch(run(SPLIT_TOOL, [onLine(snapped(5, 0, target))]).effects);

/** A free line of a sketch on two of its points. */
function lineOf(entity: number, start: number, end: number): Revived<SketchEntityView> {
  return {
    name: entity,
    geometry: { type: 'line', start, end },
    construction: false,
    defined: false,
    polylines: [],
    derivation: null,
    copy: null,
    instance: null,
  };
}

describe('FILLET_TOOL', () => {
  /** The test sketch with a line 1001 from the end 2 of line 1000 to point 7: point 2 is a corner of two lines. */
  const cornered = lookupSketch({
    ...TEST_SKETCH,
    entities: [...TEST_SKETCH.entities, lineOf(1001, 2, 7)],
  });
  const withCorner = (): ToolContext => ({ ...context(), lookup: cornered, filletRadius: 3 });
  const fillet = { type: 'fillet', corner: name(2), radius: 3 };
  /** What a tool drafts with the pointer moved onto a point of a sketch, by the snap to it. */
  const draftOn = (id: number, lookup: ToolContext['lookup'], tool = instantiate(FILLET_TOOL)) => {
    const at = snapped(10, 0, { kind: 'point', point: id, turn: 0 });
    const tools = { ...withCorner(), lookup };
    tool.handle(event('move', at, point(id)), tools);
    return tool.draft(at, tools);
  };

  it('rounds a clicked corner of two lines with the radius of its page', () => {
    const { effects } = run(
      FILLET_TOOL,
      [event('down', snapped(10, 0, { kind: 'point', point: 2, turn: 0 }), point(2))],
      withCorner(),
    );
    expect(batch(effects)).toEqual([fillet]);
  });

  it('marks no corner with a curve taken from the model, and lets the kernel say on a click why it stays', () => {
    const { sketch } = cornered;
    const derived = sketch.entities.map((entity) => (entity.name === 1001 ? { ...entity, derivation: 90 } : entity));
    const tools = { ...withCorner(), lookup: lookupSketch({ ...sketch, entities: derived }) };
    const at = snapped(10, 0, { kind: 'point', point: 2, turn: 0 });
    const { instance, effects } = run(FILLET_TOOL, [event('move', at, point(2))], tools);
    expect([effects, instance.draft(at, tools), instance.marksSnap()]).toEqual([[], null, false]);
    expect(batch(instance.handle(event('down', at, point(2)), tools))).toEqual([fillet]);
  });

  it('lets the kernel say why a corner stays at which curves of the model end besides two of the user', () => {
    const { sketch } = cornered;
    const boundary = [
      { ...lineOf(1002, 2, 5), derivation: 90 },
      { ...lineOf(1003, 9, 2), derivation: 90 },
    ];
    const beside = (more: readonly Revived<SketchEntityView>[]) => ({
      ...withCorner(),
      lookup: lookupSketch({ ...sketch, entities: [...sketch.entities, ...more] }),
    });
    const at = snapped(10, 0, { kind: 'point', point: 2, turn: 0 });
    const click = event('down', at, point(2));
    const { instance, effects } = run(FILLET_TOOL, [event('move', at, point(2))], beside(boundary));
    expect([effects, instance.draft(at, beside(boundary)), instance.marksSnap()]).toEqual([[], null, false]);
    expect(batch(instance.handle(click, beside(boundary)))).toEqual([fillet]);
    // A third line of the user makes it no corner at all.
    expect(run(FILLET_TOOL, [click], beside([lineOf(1002, 2, 5)])).effects).toEqual([]);
  });

  it('offers the two ends of an arc at a corner and excludes its centre and middle', () => {
    const arc = {
      name: 1002,
      geometry: { type: 'arc', center: 5, start: 2, mid: 9, end: 7 } as const,
      construction: false,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    };
    const lookup = lookupSketch({ ...TEST_SKETCH, entities: [...TEST_SKETCH.entities, arc] });
    expect(draftOn(2, lookup)).toEqual([fillet]);
    expect(draftOn(5, lookup)).toBeNull();
    expect(draftOn(9, lookup)).toBeNull();
  });

  it('offers a separate endpoint only when the kernel reports a partner', () => {
    // Line 1001 starts at point 12 instead, which only the kernel can say lies on point 2.
    const apart = lookupSketch({
      ...TEST_SKETCH,
      entities: [...TEST_SKETCH.entities.filter(({ geometry }) => geometry.type !== 'arc'), lineOf(1001, 12, 3)],
    });
    const paired = lookupSketch({
      ...apart.sketch,
      points: apart.sketch.points.map((p) => (p.name === 2 ? { ...p, cornerPartner: 12 } : p)),
    });
    expect(draftOn(2, apart)).toBeNull();
    expect(draftOn(2, paired)).toEqual([fillet]);
  });

  it('takes no end of a single line and no point of a circle for a corner', () => {
    const { effects, instance } = run(
      FILLET_TOOL,
      [event('down', snapped(0, 5, { kind: 'point', point: 3, turn: 0 }), point(3)), event('down', null, point(7))],
      withCorner(),
    );
    expect(effects).toEqual([]);
    expect(instance.draft(snapped(0, 5, { kind: 'point', point: 3, turn: 0 }), withCorner())).toBeNull();
  });

  it('drafts the fillet of the corner under the pointer for the kernel to preview, and leaves on escape', () => {
    const instance = instantiate(FILLET_TOOL);
    expect(draftOn(2, cornered, instance)).toEqual([fillet]);
    instance.handle(event('move', free(4, 4)), withCorner());
    expect(instance.draft(free(4, 4), withCorner())).toBeNull();
    expect(instance.handle({ type: 'escape' }, withCorner())).toEqual([{ type: 'exitTool' }]);
  });

  it('stays on the corner whose preview cuts its lines back, and takes a click there', () => {
    // As the kernel previews it: the two lines end at other points, and the corner is a point on neither.
    const previewed = lookupSketch({ ...TEST_SKETCH, entities: [lineOf(LINE_1, 1, 10), lineOf(1001, 12, 7)] });
    const instance = instantiate(FILLET_TOOL);
    expect(draftOn(2, cornered, instance)).toEqual([fillet]);
    expect(draftOn(2, previewed, instance)).toEqual([fillet]);
    const at = snapped(10, 0, { kind: 'point', point: 2, turn: 0 });
    const down = event('down', at, point(2));
    expect(batch(instance.handle(down, { ...withCorner(), lookup: previewed }))).toEqual([fillet]);
    // Once it is made, the point that stays there is no corner.
    instance.handle({ type: 'applied', created: [[]] }, withCorner());
    expect(draftOn(2, previewed, instance)).toBeNull();
  });
});

describe('SPLIT_TOOL', () => {
  it('splits a line where it is clicked, and an arc', () => {
    expect(batch(run(SPLIT_TOOL, [onLine(free(3, 0.2))]).effects)).toEqual([splitLine([3, 0.2, 0])]);
    expect(batch(run(SPLIT_TOOL, [event('down', free(30, 2), curve(8))]).effects)).toEqual([
      { type: 'split', entity: name(8), at: { type: 'nearest', position: [30, 2, 0] } },
    ]);
  });

  it('keeps what the point between the pieces snapped to, but nothing with the curve that is split', () => {
    const line = splitLine([5, 0, 0]);
    expect(splitSnappedTo({ kind: 'curve', curve: LINE_1, turn: 0 })).toEqual([line]);
    expect(splitSnappedTo({ kind: 'midpoint', line: LINE_1, turn: 0 })).toEqual([line]);
    for (const [curveA, curveB] of [
      [LINE_1, 4],
      [4, LINE_1],
    ] as const) {
      expect(splitSnappedTo(offered({ type: 'intersection', curveA, curveB, turn: 0 }))).toEqual([
        line,
        { type: 'addConstraint', constraint: { type: 'pointOnCurve', point: between, curve: name(4) } },
      ]);
    }
  });

  it('splits at a point every line the point lies on, but no circle', () => {
    const tools = { ...context(), lookup: WITH_POINT_ON_LINES };
    expect(batch(run(SPLIT_TOOL, [event('down', free(4, 0), point(60))], tools).effects)).toEqual([
      { type: 'split', entity: name(LINE_1), at: { type: 'at', point: name(60) } },
      { type: 'split', entity: name(4), at: { type: 'at', point: name(60) } },
    ]);
    // The middle of the arc 8 lies on it; the ends of line 1000 do not lie between its ends.
    expect(batch(run(SPLIT_TOOL, [event('down', free(30, 2), point(11))]).effects)).toEqual([
      { type: 'split', entity: name(8), at: { type: 'at', point: name(11) } },
    ]);
    expect(run(SPLIT_TOOL, [event('down', free(0, 0), point(1))]).effects).toEqual([]);
  });

  it('splits no circle, no edge of the model and nothing beside the entities, and marks no snap there', () => {
    for (const hit of [curve(6), curve(MODEL.line), null]) {
      const { effects, instance } = run(SPLIT_TOOL, [event('move', free(3, 9), hit)], modelContext());
      expect(instance.marksSnap()).toBe(false);
      expect([...effects, ...instance.handle(event('down', free(3, 9), hit), modelContext())]).toEqual([]);
    }
    expect(run(SPLIT_TOOL, [event('move', free(3, 0), curve(LINE_1))]).instance.marksSnap()).toBe(true);
  });

  it('is left on Escape', () => {
    expect(run(SPLIT_TOOL, [{ type: 'escape' }]).effects).toEqual([{ type: 'exitTool' }]);
  });
});

/** A click on a line along the x axis at x, line 1000 if none is named. */
const near = (x: number, value = LINE_1): ToolEvent =>
  event('down', free(x, 0), { kind: 'curve', name: value, turn: 0, position: [x, 0, 0] });
/** The extension of line 1000 at an end to a target. */
const extend = (end: number, target: number) => ({
  type: 'extend',
  entity: name(LINE_1),
  end: name(end),
  target: name(target),
});

describe('EXTEND_TOOL', () => {
  it('extends the end of a line nearer to the first click to the curve of the second', () => {
    expect(batch(run(EXTEND_TOOL, [near(8), event('down', free(5, 5), curve(4))]).effects)).toEqual([extend(2, 4)]);
    expect(batch(run(EXTEND_TOOL, [near(1), event('down', free(5, 5), curve(6))]).effects)).toEqual([extend(1, 6)]);
  });

  it('extends to an edge of the model', () => {
    const { effects } = run(EXTEND_TOOL, [near(8), event('down', free(20, 9), curve(MODEL.circle))], modelContext());
    expect(batch(effects)).toEqual([extend(2, MODEL.circle)]);
  });

  it('extends an open spline of either kind, and picks no end of a closed one', () => {
    const splines: readonly ViewGeometry[] = [
      {
        type: 'interpolatingSpline',
        points: [3, 9, 5],
        ends: { type: 'open', start: null, end: null },
        nodes: null,
      },
      { type: 'controlPointSpline', points: [3, 7, 9, 5], degree: 3, closed: false, knots: null },
      { type: 'interpolatingSpline', points: [3, 9, 5], ends: { type: 'closed' }, nodes: null },
      { type: 'controlPointSpline', points: [3, 7, 9, 5], degree: 3, closed: true, knots: null },
    ];
    const extensions = splines.map((geometry) => {
      const entities = TEST_SKETCH.entities.map((entity) => (entity.name === 4 ? { ...entity, geometry } : entity));
      const tools = { ...context(), lookup: lookupSketch({ ...TEST_SKETCH, entities }) };
      expect(instantiate(EXTEND_TOOL).prefers(tools)?.(4)).toBe(geometry === splines[0] || geometry === splines[1]);
      return run(EXTEND_TOOL, [nearLine4(8), event('down', free(5, 5), curve(6))], tools).effects;
    });
    const extended = { type: 'extend', entity: name(4), end: name(5), target: name(6) };
    expect(extensions.slice(0, 2).map((effects) => batch(effects))).toEqual([[extended], [extended]]);
    expect(extensions.slice(2)).toEqual([[], []]);
  });

  it('picks an end by its point where only one line, arc or spline ends', () => {
    const { effects } = run(EXTEND_TOOL, [event('down', free(10, 0), point(2)), event('down', free(5, 5), curve(4))]);
    expect(batch(effects)).toEqual([extend(2, 4)]);
    // Lines 1000 and 4 both end in point 2: neither is meant.
    const shared = lookupSketch({
      ...TEST_SKETCH,
      entities: TEST_SKETCH.entities.map((entity) =>
        entity.name === 4 ? { ...entity, geometry: { type: 'line', start: 2, end: 5 } } : entity,
      ),
    });
    const tools = { ...context(), lookup: shared };
    const { instance } = run(EXTEND_TOOL, [event('down', free(10, 0), point(2))], tools);
    expect(instance.preview(null)).toEqual(NO_PREVIEW);
  });

  it('picks no end of a circle or an edge of the model', () => {
    for (const hit of [curve(6), curve(MODEL.line)]) {
      const { instance } = run(EXTEND_TOOL, [event('down', free(3, 9), hit)], modelContext());
      expect(instance.preview(null)).toEqual(NO_PREVIEW);
    }
  });

  it('picks the other end on a click on the picked curve, and keeps the end on a click on nothing', () => {
    const { instance } = run(EXTEND_TOOL, [near(8), near(1), event('down', free(5, 9))]);
    expect(instance.preview(null)).toEqual({ ...NO_PREVIEW, picked: [LINE_1, 1] });
  });

  it('offers the extension to the curve under the pointer as a draft, also while the end lies there', () => {
    const { instance } = run(EXTEND_TOOL, [near(8)]);
    const draft = () => instance.draft(free(5, 5), context());
    expect(draft()).toBeNull();
    instance.handle(event('move', free(5, 5), curve(4)), context());
    expect(draft()).toEqual([extend(2, 4)]);
    instance.handle(event('move', free(5, 5), point(2)), context());
    expect(draft()).toEqual([extend(2, 4)]);
    expect(batch(instance.handle(event('down', free(5, 5), point(2)), context()))).toEqual([extend(2, 4)]);
    instance.handle(event('move', free(5, 9)), context());
    expect(draft()).toBeNull();
    instance.handle(event('move', free(5, 0), curve(LINE_1)), context());
    expect(draft()).toBeNull();
  });

  it('keeps the end when the kernel refuses, drops it when it applied, and is left on the second Escape', () => {
    const { instance } = run(EXTEND_TOOL, [near(8), event('down', free(5, 5), curve(4))]);
    instance.handle({ type: 'refused' }, context());
    expect(instance.preview(null).picked).toEqual([LINE_1, 2]);
    instance.handle({ type: 'applied', created: [[70]] }, context());
    expect(instance.preview(null)).toEqual(NO_PREVIEW);
    instance.handle(near(8), context());
    expect(instance.handle({ type: 'escape' }, context())).toEqual([]);
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });
});

/** A click on line 4, which runs along y = 5 from point 3 at x = 0 to point 5 at x = 10, at x. */
const nearLine4 = (x: number): ToolEvent =>
  event('down', free(x, 5), { kind: 'curve', name: 4, turn: 0, position: [x, 5, 0] });

/** An end of a bridge at an end point of its curve, as the operation names it. */
const endAt = (entity: number, end: number, continuity: 'G0' | 'G1' | 'G2' | 'G3', tension: number) => ({
  curve: name(entity),
  contact: { type: 'end', point: name(end) },
  continuity,
  tension,
});

/** An end of a bridge inside its curve where it was hit, as the operation names it. */
const inside = (
  entity: number,
  position: [number, number, number],
  flip: boolean,
  continuity: 'G0' | 'G1' | 'G2' | 'G3',
  tension: number,
) => ({ curve: name(entity), contact: { type: 'near', position, flip }, continuity, tension });

/** A click on point `n`, at (x, y). */
const at = (n: number, x: number, y: number): ToolEvent => event('down', free(x, y), point(n));

/** The tools' context with other options of the bridge than the defaults: G2 with tension 1.5 flipped, then G0. */
function bridgeContext(): ToolContext {
  return {
    ...context(),
    bridgeEnds: [
      { continuity: 'G2', tension: 1.5, flip: true },
      { continuity: 'G0', tension: 1, flip: false },
    ],
  };
}

/**
 * Which of `objects` a click with the tool means, by default a line of the user, a line taken from the model, a circle
 * and an arc.
 */
function preferredBy(tool: ToolInstance, objects: readonly number[] = [LINE_1, 4, 6, 8]): readonly number[] {
  const entities = TEST_SKETCH.entities.map((entity) => (entity.name === 4 ? { ...entity, derivation: 90 } : entity));
  const prefers = tool.prefers({ ...context(), lookup: lookupSketch({ ...TEST_SKETCH, entities }) });
  return objects.filter((object) => prefers?.(object) === true);
}

describe('the tools that change a curve', () => {
  it('prefer the curves of the user of the kinds they take to those of the model', () => {
    expect(preferredBy(instantiate(TRIM_TOOL))).toEqual([LINE_1, 6, 8]);
    expect(preferredBy(instantiate(SPLIT_TOOL))).toEqual([LINE_1, 8]);
    const extending = instantiate(EXTEND_TOOL);
    expect(preferredBy(extending)).toEqual([LINE_1, 8]);
    // Once the end is picked, the curve to extend to may be any other.
    extending.handle(onLine(free(9, 0)), context());
    expect(preferredBy(extending)).toEqual([4, 6, 8]);
    expect(instantiate(DIMENSION_TOOL).prefers(context())).toBeNull();
  });

  it('mean a point only where it says something to them, so that near it the curve is taken', () => {
    // The ends of the line, the centre and the middle of the arc, and the origin.
    const points = [1, 2, 9, 11, 50];
    expect(preferredBy(instantiate(TRIM_TOOL), points)).toEqual([]);
    // Split takes a point for the place, and inserting one means none beside one that is there.
    expect(preferredBy(instantiate(SPLIT_TOOL), points)).toEqual(points);
    expect(preferredBy(instantiate(INSERT_SPLINE_POINT_TOOL), points)).toEqual(points);
    const extending = instantiate(EXTEND_TOOL);
    expect(preferredBy(extending, points)).toEqual([1, 2]);
    // The end that is picked, which the preview puts on the target.
    extending.handle(onLine(free(9, 0)), context());
    expect(preferredBy(extending, points)).toEqual([1]);
  });
});

/** A click on an edge of the model at (30, 4). */
function onEdge(edge: number): ToolEvent {
  return event('down', free(30, 4), { kind: 'curve', name: edge, turn: 0, position: [30, 4, 0] });
}

describe('BRIDGE_TOOL', () => {
  it('bridges two end points with the continuity and the tension of the page', () => {
    const { effects } = run(BRIDGE_TOOL, [at(2, 10, 0), at(3, 0, 5)], bridgeContext());
    expect(batch(effects)).toEqual([{ type: 'bridge', ends: [endAt(LINE_1, 2, 'G2', 1.5), endAt(4, 3, 'G0', 1)] }]);
    // The defaults: tangent with the natural tension at both ends.
    const { continuity, tension } = DEFAULT_BRIDGE_END;
    expect(batch(run(BRIDGE_TOOL, [at(1, 0, 0), at(5, 10, 5)]).effects)).toEqual([
      { type: 'bridge', ends: [endAt(LINE_1, 1, continuity, tension), endAt(4, 5, continuity, tension)] },
    ]);
  });

  it('touches a curve inside where a click hits it, with the flip of the page', () => {
    const { effects } = run(BRIDGE_TOOL, [near(8), nearLine4(1)], bridgeContext());
    expect(batch(effects)).toEqual([
      { type: 'bridge', ends: [inside(LINE_1, [8, 0, 0], true, 'G2', 1.5), inside(4, [1, 5, 0], false, 'G0', 1)] },
    ]);
    // Inside the first curve, at an end point of the second.
    expect(batch(run(BRIDGE_TOOL, [near(4), at(5, 10, 5)]).effects)).toEqual([
      { type: 'bridge', ends: [inside(LINE_1, [4, 0, 0], false, 'G1', 1), endAt(4, 5, 'G1', 1)] },
    ]);
  });

  it('touches an edge of the model where a click hits it, but no full circle', () => {
    expect(batch(run(BRIDGE_TOOL, [at(2, 10, 0), onEdge(MODEL.line)], modelContext()).effects)).toEqual([
      { type: 'bridge', ends: [endAt(LINE_1, 2, 'G1', 1), inside(MODEL.line, [30, 4, 0], false, 'G1', 1)] },
    ]);
    expect(batches(run(BRIDGE_TOOL, [at(2, 10, 0), onEdge(MODEL.circle)], modelContext()).effects)).toEqual([]);
  });

  it('picks an end by its point where only one curve with ends ends there, and nothing on a circle', () => {
    const arcEnd = event('down', free(28, 0), point(12));
    expect(batch(run(BRIDGE_TOOL, [arcEnd, at(2, 10, 0)]).effects)).toEqual([
      { type: 'bridge', ends: [endAt(8, 12, 'G1', 1), endAt(LINE_1, 2, 'G1', 1)] },
    ]);
    const shared = lookupSketch({
      ...TEST_SKETCH,
      entities: TEST_SKETCH.entities.map((entity) =>
        entity.name === 4 ? { ...entity, geometry: { type: 'line', start: 2, end: 5 } } : entity,
      ),
    });
    const tools = { ...context(), lookup: shared };
    expect(run(BRIDGE_TOOL, [at(2, 10, 0)], tools).instance.preview(null)).toEqual(NO_PREVIEW);
    const { instance } = run(BRIDGE_TOOL, [event('down', free(20, 3), curve(6))], modelContext());
    expect(instance.preview(null)).toEqual(NO_PREVIEW);
  });

  it('takes the nearer end of a spline through points that is hit beside it, as it has no place inside', () => {
    const spline = {
      type: 'interpolatingSpline' as const,
      points: [3, 5],
      ends: { type: 'open' as const, start: null, end: null },
      nodes: null,
    };
    const entities = TEST_SKETCH.entities.map((entity) =>
      entity.name === 4 ? { ...entity, geometry: spline } : entity,
    );
    const tools = { ...context(), lookup: lookupSketch({ ...TEST_SKETCH, entities }) };
    expect(batch(run(BRIDGE_TOOL, [at(2, 10, 0), nearLine4(1)], tools).effects)).toEqual([
      { type: 'bridge', ends: [endAt(LINE_1, 2, 'G1', 1), endAt(4, 3, 'G1', 1)] },
    ]);
  });

  it('takes the second end while the bridge to it is previewed, which ends there as well', () => {
    const { instance } = run(BRIDGE_TOOL, [at(2, 10, 0), event('move', free(0, 5), point(3))]);
    const line = TEST_SKETCH.entities.find((entity) => entity.name === LINE_1);
    assert(line);
    const bridge = { ...line, name: 999, geometry: { type: 'line' as const, start: 2, end: 3 } };
    const shown = lookupSketch({ ...TEST_SKETCH, entities: [...TEST_SKETCH.entities, bridge], previewed: [999] });
    const effects = instance.handle(at(3, 0, 5), { ...context(), lookup: shown });
    expect(batch(effects)).toEqual([{ type: 'bridge', ends: [endAt(LINE_1, 2, 'G1', 1), endAt(4, 3, 'G1', 1)] }]);
  });

  it('refuses a second pick of the same end, and takes the other end of the same curve', () => {
    const { instance, effects } = run(BRIDGE_TOOL, [at(2, 10, 0), at(2, 10, 0)]);
    expect(effects).toEqual([]);
    expect(instance.preview(null)).toEqual({ ...NO_PREVIEW, picked: [LINE_1, 2] });
    expect(batch(instance.handle(at(1, 0, 0), context()))).toEqual([
      { type: 'bridge', ends: [endAt(LINE_1, 2, 'G1', 1), endAt(LINE_1, 1, 'G1', 1)] },
    ]);
  });

  it('keeps the first contact on a click on nothing, and marks the curve of a contact inside it', () => {
    const { instance, effects } = run(BRIDGE_TOOL, [at(2, 10, 0), event('down', free(5, 9))]);
    expect(effects).toEqual([]);
    expect(instance.preview(null).picked).toEqual([LINE_1, 2]);
    expect(run(BRIDGE_TOOL, [near(4)]).instance.preview(null).picked).toEqual([LINE_1]);
  });

  it('offers the bridge to the contact under the pointer as a draft, with the options of the page', () => {
    const { instance } = run(BRIDGE_TOOL, [at(2, 10, 0)], bridgeContext());
    const draft = () => instance.draft(free(5, 5), bridgeContext());
    expect(draft()).toBeNull();
    instance.handle(
      event('move', free(1, 5), { kind: 'curve', name: 4, turn: 0, position: [1, 5, 0] }),
      bridgeContext(),
    );
    expect(draft()).toEqual([
      { type: 'bridge', ends: [endAt(LINE_1, 2, 'G2', 1.5), inside(4, [1, 5, 0], false, 'G0', 1)] },
    ]);
    instance.handle(event('move', free(10, 0), point(2)), bridgeContext());
    expect(draft()).toBeNull();
    instance.handle(event('move', free(5, 9)), bridgeContext());
    expect(draft()).toBeNull();
    // Nothing before the first contact is picked.
    const fresh = run(BRIDGE_TOOL, [event('move', free(1, 5), curve(4))]).instance;
    expect(fresh.draft(free(1, 5), context())).toBeNull();
  });

  it('keeps the first contact when the kernel refuses, is ready for the next once applied, and is left on Escape', () => {
    const { instance } = run(BRIDGE_TOOL, [at(2, 10, 0), at(3, 0, 5)]);
    instance.handle({ type: 'refused' }, context());
    expect(instance.preview(null).picked).toEqual([LINE_1, 2]);
    instance.handle({ type: 'applied', created: [[70]] }, context());
    expect(instance.preview(null)).toEqual(NO_PREVIEW);
    instance.handle(at(2, 10, 0), context());
    expect(instance.handle({ type: 'escape' }, context())).toEqual([]);
    expect(instance.preview(null)).toEqual(NO_PREVIEW);
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });
});

describe('EXTEND_TOOL in space', () => {
  it('measures the nearer end in space, where a 3D sketch has its points', () => {
    const raised = lookupSketch({
      ...TEST_SKETCH,
      points: TEST_SKETCH.points.map((p) => (p.name === 2 ? { ...p, position: [3, 0, 8] } : p)),
    });
    const { instance } = run(EXTEND_TOOL, [near(4)], { ...context(), lookup: raised });
    // In the plane point 2 lies nearer to the click; in space point 1 does.
    expect(instance.preview(null).picked).toEqual([LINE_1, 1]);
  });
});

/** Picks of objects on the main turn. */
const onMain = (...objects: number[]) => objects.map((object) => ({ name: object, turn: 0 }));

/** The kernel's candidates of line 1000 from (0, 0) to (10, 0): its aligned and horizontal length. */
const LINE_CANDIDATES: readonly Candidate[] = (['pointPointDistance', 'horizontalDistance'] as const).map((type) => ({
  constraint: { type, a: name(1), b: name(2), value: 10 },
  dimension: {
    value: 10,
    geometry: { type: 'linear', a: [0, 0, 0], b: [10, 0, 0], axis: type === 'horizontalDistance' ? [1, 0, 0] : null },
    anchor: [5, 0, 0],
    label: null,
    expression: null,
  },
}));

/** What the dimension tool does and shows when it is chosen with a selection. */
function begun(selection: readonly number[], tools = context()) {
  const instance = instantiate(DIMENSION_TOOL);
  return { effects: instance.begin({ ...tools, selection }), picked: instance.preview(null).picked };
}

/** That the dimension tool took over what was selected as its picks. */
function taken(...names: number[]) {
  return {
    effects: [
      { type: 'select', names: [], toggle: false },
      { type: 'measure', picks: onMain(...names) },
    ],
    picked: names,
  };
}

describe('DIMENSION_TOOL', () => {
  it('asks the kernel what a pick allows, and shows what the pointer points at with its label there', () => {
    const { instance, effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      { type: 'candidates', picks: onMain(LINE_1), candidates: LINE_CANDIDATES },
      event('move', free(5, 4)),
    ]);
    expect(effects).toEqual([{ type: 'measure', picks: onMain(LINE_1) }]);
    const preview = instance.preview(null);
    expect(preview.picked).toEqual([LINE_1]);
    expect(preview.dimension?.candidate.constraint.type).toBe('horizontalDistance');
    expect(preview.dimension?.label).toEqual([5, 4, 0]);
  });

  it('places the dimension on a click beside the geometry and then opens the editor of its value', () => {
    const { instance, effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      { type: 'candidates', picks: onMain(LINE_1), candidates: LINE_CANDIDATES },
      event('move', free(12, 3)),
      event('down', free(12, 3)),
    ]);
    expect(batch(effects)).toEqual([
      {
        type: 'addConstraint',
        constraint: { type: 'pointPointDistance', a: name(1), b: name(2), value: 10 },
      },
      { type: 'setLabel', constraint: created(0), label: [7, 3, 0] },
    ]);
    // Constraint 14 of the test sketch stands for the dimension the batch created.
    expect(instance.handle({ type: 'applied', created: [[14], []] }, context())).toEqual([
      {
        type: 'dimension',
        place: { kind: 'view', at: { x: 12, y: 3 } },
        draft: {
          target: { kind: 'existing', constraint: 14 },
          title: 'dimension.title.length',
          unit: 'length',
          range: 'positive',
          value: 10,
          expression: null,
        },
      },
    ]);
    expect(instance.preview(null).picked).toEqual([]);
  });

  it('begins with the one or two points and curves that were selected, and lets the selection go', () => {
    expect(begun([LINE_1])).toEqual(taken(LINE_1));
    expect(begun([3, LINE_1])).toEqual(taken(3, LINE_1));
    expect(begun([3, MODEL.line], modelContext())).toEqual(taken(3, MODEL.line));
    // More than a dimension measures, and what it does not: a constraint, a face.
    for (const selection of [[], [1, 2, 3], [14], [LINE_1, 14]]) {
      expect(begun(selection)).toEqual({ effects: [], picked: [] });
    }
    expect(begun([MODEL.face], modelContext())).toEqual({ effects: [], picked: [] });
  });

  it('takes a second pick and measures both, and places on any click after two picks', () => {
    const { effects } = run(DIMENSION_TOOL, [
      event('down', free(0, 5), point(3)),
      { type: 'candidates', picks: onMain(3), candidates: [] },
      event('down', free(5, 0), curve(LINE_1)),
      { type: 'candidates', picks: onMain(3, LINE_1), candidates: LINE_CANDIDATES.slice(0, 1) },
      event('down', free(20, 20), point(5)),
    ]);
    expect(effects.filter((e) => e.type === 'measure')).toEqual([
      { type: 'measure', picks: onMain(3) },
      { type: 'measure', picks: onMain(3, LINE_1) },
    ]);
    expect(batches(effects)).toHaveLength(1);
  });

  it('ignores the candidates of picks it no longer has, and places nothing without candidates', () => {
    const { instance, effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      event('down', free(0, 5), point(3)),
      { type: 'candidates', picks: onMain(LINE_1), candidates: LINE_CANDIDATES },
      event('down', free(30, 30)),
    ]);
    expect(instance.preview(null).dimension).toBeNull();
    expect(batches(effects)).toEqual([]);
  });

  it('picks an edge of the model and no face of it', () => {
    const { effects } = run(
      DIMENSION_TOOL,
      [event('down', free(3, 9), { kind: 'face', name: MODEL.face }), event('down', free(3, 9), curve(MODEL.line))],
      modelContext(),
    );
    expect(effects).toEqual([{ type: 'measure', picks: onMain(MODEL.line) }]);
  });

  it('drops its picks on escape, then leaves', () => {
    const { effects } = run(DIMENSION_TOOL, [event('down', free(0, 0), point(1))]);
    expect(effects).toHaveLength(1);
    const instance = instantiate(DIMENSION_TOOL);
    instance.handle(event('down', free(0, 0), point(1)), context());
    expect(instance.handle({ type: 'escape' }, context())).toEqual([]);
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });
});

/** What the end of the drag of the point 7 to (6, 5) on a target takes with it. */
function slidTo(target: SnapTarget, tools: ToolContext): (readonly Op[])[] {
  const [there, hit] = [snapped(6, 5, target), point(7)];
  return dropped(
    run(SELECT_TOOL, [event('down', free(20, 0), hit), event('move', there), event('up', there)], tools).effects,
  );
}

describe('SELECT_TOOL', () => {
  it('selects what was clicked and clears the selection on empty space', () => {
    const { effects } = run(SELECT_TOOL, [
      event('down', free(5, 0), { kind: 'curve', name: LINE_1, turn: 0, position: [5, 0, 0] }),
      event('up', free(5, 0)),
      event('down', free(50, 50)),
    ]);
    expect(effects).toEqual([
      { type: 'select', names: [LINE_1], toggle: false },
      { type: 'select', names: [], toggle: false },
    ]);
  });

  it('drags a pressed point once the pointer moved far enough and ends the drag on release', () => {
    const { effects } = run(SELECT_TOOL, [
      event('down', free(10, 0), { kind: 'point', name: 2, turn: 0 }),
      event('move', free(11, 0)),
      event('move', free(20, 0)),
      event('up', free(20, 0)),
      event('move', free(30, 0)),
    ]);
    expect(effects.filter((effect) => effect.type === 'drag' || effect.type === 'endDrag')).toEqual([
      { type: 'drag', point: 2, target: [20, 0, 0] },
      { type: 'endDrag', ops: [] },
    ]);
  });

  it('drags an entity from where it was grabbed and ends the drag on release', () => {
    const { effects } = run(SELECT_TOOL, [
      event('down', free(5, 0), { kind: 'curve', name: LINE_1, turn: 0, position: [5, 0, 0] }),
      event('move', free(5, 4)),
      event('up', free(5, 4)),
    ]);
    expect(effects.filter((effect) => effect.type !== 'select')).toEqual([
      { type: 'dragEntity', entity: LINE_1, grab: [5, 0, 0], target: [5, 4, 0] },
      { type: 'endDrag', ops: [] },
    ]);
  });

  it('moves things from where it took hold of them, and after another work plane from where they are', () => {
    const pressedPoint = run(SELECT_TOOL, [event('down', free(10, 0), { kind: 'point', name: 2, turn: 0 })]).instance;
    expect(pressedPoint.held()).toEqual([10, 0, 0]);
    pressedPoint.handle(event('move', free(20, 0)), context());
    expect(pressedPoint.held()).toEqual([10, 0, 0]);
    // The kernel has the point at (18, 1, 0) by then: the constraints keep it off the pointer.
    const points = TEST_SKETCH.points.map((p) => (p.name === 2 ? { ...p, position: [18, 1, 0] as const } : p));
    pressedPoint.takePlane(lookupSketch({ ...TEST_SKETCH, points }));
    expect(pressedPoint.held()).toEqual([18, 1, 0]);

    const pressedCurve = run(SELECT_TOOL, [
      event('down', free(5, 0), { kind: 'curve', name: LINE_1, turn: 0, position: [5, 0, 0] }),
    ]).instance;
    pressedCurve.takePlane(TEST_LOOKUP);
    expect(pressedCurve.held()).toEqual([5, 0, 0]);
    pressedCurve.handle(event('move', free(7, 9)), context());
    pressedCurve.takePlane(TEST_LOOKUP);
    expect(pressedCurve.held()).toEqual([7, 9, 0]);
    // The drag still counts from where the curve was grabbed.
    expect(pressedCurve.handle(event('move', free(7, 12)), context())).toEqual([
      { type: 'dragEntity', entity: LINE_1, grab: [5, 0, 0], target: [7, 12, 0] },
    ]);
    const nothing = instantiate(SELECT_TOOL);
    nothing.takePlane(TEST_LOOKUP);
    expect(nothing.held()).toBeNull();
    expect(nothing.way()).toBeNull();
  });

  it('keeps a point of a 3D sketch on the way of its drag until it is let go on an object', () => {
    // The point 3 of the sketch under the pointer, 40 mm behind the work plane the drag goes on.
    const behind: Snap = { ...snapped(20, 0, { kind: 'point', point: 3, turn: 0 }), position: [20, 0, 40] };
    const input: ToolInput = {
      snap: behind,
      position: [20, 0, 0],
      hit: null,
      screen: { x: 20, y: 0 },
      drag: { way: 'plane', place: [20, 1, 0] },
      toggle: false,
    };
    const { instance } = run(SELECT_TOOL, [event('down', free(10, 0), { kind: 'point', name: 2, turn: 0 })]);
    expect(instance.way()).toBe('open');
    expect(instance.handle({ type: 'move', input }, context())).toEqual([
      { type: 'drag', point: 2, target: [20, 1, 0] },
    ]);
    expect(instance.way()).toBe('plane');
    expect(instance.handle({ type: 'up', input }, context())).toEqual([
      { type: 'drag', point: 2, target: [20, 0, 40] },
      { type: 'endDrag', ops: [expect.objectContaining({ type: 'mergePoints' })] },
    ]);
  });

  it('selects what the sketch took from the model and the origin, which cannot move, but drags neither', () => {
    const derived = { ...TEST_SKETCH.points[1], name: 2, position: [10, 0, 0], derivation: 90 } as const;
    const lookup = lookupSketch({
      ...TEST_SKETCH,
      points: TEST_SKETCH.points.map((held) => (held.name === 2 ? { ...held, ...derived } : held)),
      entities: TEST_SKETCH.entities.map((held) => (held.name === 4 ? { ...held, derivation: 90 } : held)),
    });
    for (const [hit, object] of [
      [point(2), 2],
      [point(TEST_SKETCH.origin), TEST_SKETCH.origin],
      [curve(4), 4],
    ] as const) {
      const events = [event('down', free(10, 0), hit), event('move', free(40, 9)), event('up', free(40, 9))];
      expect(run(SELECT_TOOL, events, { ...context(), lookup }).effects).toEqual([
        { type: 'select', names: [object], toggle: false },
      ]);
    }
  });

  it('adds no relation again that a dragged point has, e.g. with the curve it slides along', () => {
    const slides = { name: 80, constraint: { type: 'pointOnCurve', point: 7, curve: 4 }, dimension: null } as const;
    const lookup = lookupSketch({ ...TEST_SKETCH, constraints: [...TEST_SKETCH.constraints, slides] });
    const target = { kind: 'curve', curve: 4, turn: 0 } as const;
    expect(slidTo(target, context()).flat()).toHaveLength(1);
    expect(slidTo(target, { ...context(), lookup })).toEqual([[]]);
    // The middle of the line is a relation it has not.
    expect(slidTo({ kind: 'midpoint', line: 4, turn: 0 }, { ...context(), lookup }).flat()).toHaveLength(1);
  });

  it('selects objects of the model but drags none of them', () => {
    const { effects } = run(
      SELECT_TOOL,
      [
        event('down', free(3, 9), point(MODEL.vertex)),
        event('move', free(20, 20)),
        event('up', free(20, 20)),
        event('down', free(3, 9), { kind: 'face', name: MODEL.face }),
        event('move', free(30, 30)),
        event('up', free(30, 30)),
        event('down', free(3, 9), point(MODEL.splineEnd)),
        event('move', free(30, 30)),
      ],
      modelContext(),
    );
    expect(effects).toEqual([
      { type: 'select', names: [MODEL.vertex], toggle: false },
      { type: 'select', names: [MODEL.face], toggle: false },
      { type: 'select', names: [MODEL.splineEnd], toggle: false },
    ]);
  });

  it('does not end a drag that never started', () => {
    const { effects } = run(SELECT_TOOL, [event('down', free(10, 0), point(2)), event('up', free(10, 0))]);
    expect(effects.some((effect) => effect.type === 'endDrag')).toBe(false);
  });

  it('drags the label of a dimension and places it where it is let go, as the offset from the anchor', () => {
    const { instance, effects } = run(SELECT_TOOL, [
      event('down', free(5, -3), { kind: 'label', constraint: 14 }),
      event('move', free(9, -6)),
    ]);
    expect(instance.preview(null).movedLabel).toEqual({ constraint: 14, label: [9, -6, 0] });
    const released = instance.handle(event('up', free(9, -6)), context());
    expect(batch([...effects, ...released])).toEqual([{ type: 'setLabel', constraint: name(14), label: [4, -6, 0] }]);
  });

  it('edits the value of a dimension on a double click on its label', () => {
    const { effects } = run(SELECT_TOOL, [event('doubleClick', free(5, 1), { kind: 'label', constraint: 14 })]);
    expect(effects).toEqual([
      {
        type: 'dimension',
        place: { kind: 'view', at: { x: 5, y: 1 } },
        draft: {
          target: { kind: 'existing', constraint: 14 },
          title: 'dimension.title.length',
          unit: 'length',
          range: 'positive',
          value: 10,
          expression: null,
        },
      },
    ]);
  });

  it('edits a distance ratio on a double click on its label like any other dimension, as a factor', () => {
    const tools = { ...context(), lookup: lookupSketch(RATIO_SKETCH) };
    const click = event('doubleClick', free(5, -3), { kind: 'label', constraint: RATIO });
    const draft = {
      target: { kind: 'existing', constraint: RATIO },
      title: 'dimension.title.factor',
      unit: 'factor',
      range: 'positive',
      value: 0.5,
      expression: null,
    };
    expect(run(SELECT_TOOL, [click], tools).effects).toEqual([
      { type: 'dimension', place: { kind: 'view', at: { x: 5, y: -3 } }, draft },
    ]);
    const [effect] = run(SELECT_TOOL, [click], tools).effects;
    if (effect?.type !== 'dimension') {
      throw new Error('a double click on a dimension edits it');
    }
    expect(dimensionBatch(effect.draft, '1.5')).toEqual([{ type: 'setValue', constraint: name(RATIO), value: 1.5 }]);
    // A ratio has no unit of length and is above 0.
    expect(dimensionBatch(effect.draft, '2 mm')).toBeNull();
    expect(dimensionBatch(effect.draft, '0')).toBeNull();
  });

  it('take the curves of an offset, which become ones of the user, and leave those of another derivation', () => {
    const tools = [
      instantiate(TRIM_TOOL),
      instantiate(SPLIT_TOOL),
      instantiate(INSERT_SPLINE_POINT_TOOL),
      instantiate(EXTEND_TOOL),
    ];
    const preferred = (type: 'offset' | 'convert') => {
      const lookup = lookupSketch(withFreeformOf(type));
      return tools.map((tool) => {
        const prefers = tool.prefers({ ...context(), lookup });
        return [PARALLEL, 4].filter((object) => prefers?.(object) === true);
      });
    };
    expect(preferred('offset')).toEqual([[PARALLEL, 4], [PARALLEL, 4], [PARALLEL], [PARALLEL, 4]]);
    expect(preferred('convert')).toEqual([[], [], [], []]);
  });

  it('extends a freeform curve of an offset at the end nearer to the click', () => {
    const tools = { ...context(), lookup: lookupSketch(withFreeformOf('offset')) };
    const on = event('down', free(9, 5.5), { kind: 'curve', name: PARALLEL, turn: 0, position: [9, 5.5, 0] });
    const { effects } = run(EXTEND_TOOL, [on, event('down', free(5, 5), curve(6))], tools);
    expect(batch(effects)).toEqual([{ type: 'extend', entity: name(PARALLEL), end: name(5), target: name(6) }]);
  });

  it('edits the distance of an offset on its page on a double click on one of its entities, and nothing else', () => {
    const derivation = 50;
    const line = TEST_SKETCH.entities.find((e) => e.name === LINE_1);
    if (!line) {
      throw new Error('the test sketch has its first line');
    }
    const offset = lookupSketch({
      ...TEST_SKETCH,
      entities: [...TEST_SKETCH.entities.filter((e) => e !== line), { ...line, derivation }],
      derivations: [
        {
          name: derivation,
          kind: { type: 'offset', distance: -2 },
          sources: [MODEL.face],
          construction: false,
          held: false,
          link: null,
        },
      ],
    });
    const click = event('doubleClick', free(5, 0), { kind: 'curve', name: LINE_1, turn: 0, position: [5, 0, 0] });
    expect(run(SELECT_TOOL, [click], { ...context(), lookup: offset }).effects).toEqual([
      {
        type: 'dimension',
        place: OFFSET_PAGE,
        draft: {
          target: { kind: 'existingOffset', derivation },
          title: 'dimension.title.offset',
          unit: 'length',
          range: 'positive',
          value: -2,
          expression: null,
        },
      },
    ]);
    // A line of the user has no distance to edit.
    expect(run(SELECT_TOOL, [click]).effects).toEqual([]);
  });
});

/** The batch of a line from (0, 0) to a snap. */
const lineTo = (end: Snap) => batch(run(LINE_TOOL, [event('down', free(0, 0)), event('down', end)]).effects);

/** The constraints of a batch. */
const constraintsOf = (ops: readonly Op[]) => ops.flatMap((op) => (op.type === 'addConstraint' ? [op.constraint] : []));

const offered = (kind: Revived<SnapKindView>, turn = 0): SnapTarget => ({ kind: 'offered', offered: kind, turn });

/** A free position on the path from an end of the curve 7. */
const onPath = (straight: boolean): Snap => ({ ...free(5, 3), paths: [{ curve: 7, turn: 0, straight }] });

describe('what a snap means', () => {
  it('puts a point on both curves of an intersection', () => {
    const ops = lineTo(snapped(5, 0, offered({ type: 'intersection', curveA: 7, curveB: 8, turn: 0 })));
    expect(constraintsOf(ops)).toEqual([
      { type: 'pointOnCurve', point: created(1), curve: named(7) },
      { type: 'pointOnCurve', point: created(1), curve: named(8) },
    ]);
  });

  it('puts a point on a quadrant level with the centre', () => {
    const ops = lineTo(snapped(5, 0, offered({ type: 'quadrant', curve: 7, axis: 'vertical' })));
    expect(constraintsOf(ops)).toEqual([
      { type: 'pointOnCurve', point: created(1), curve: named(7) },
      { type: 'verticalPoints', a: created(1), b: { type: 'pointOf', curve: 7, role: 'center' } },
    ]);
  });

  it('makes a line tangent at a tangent point', () => {
    const ops = lineTo(snapped(5, 0, offered({ type: 'tangent', curve: 7 })));
    const constraints = constraintsOf(ops);
    expect(constraints).toHaveLength(2);
    expect(constraints[0]).toEqual({ type: 'pointOnCurve', point: created(1), curve: named(7) });
    expect(constraints[1]).toMatchObject({ type: 'tangent', curveB: named(7) });
  });

  it('makes a line perpendicular at the foot on a line', () => {
    const constraints = constraintsOf(lineTo(snapped(5, 0, offered({ type: 'foot', curve: 7, round: false }))));
    expect(constraints[1]).toMatchObject({ type: 'perpendicular', curveB: named(7) });
  });

  it('makes a line perpendicular at the foot on a circle', () => {
    const constraints = constraintsOf(lineTo(snapped(5, 0, offered({ type: 'foot', curve: 7, round: true }))));
    expect(constraints).toHaveLength(2);
    expect(constraints[0]).toEqual({ type: 'pointOnCurve', point: created(1), curve: named(7) });
    expect(constraints[1]).toMatchObject({ type: 'perpendicular', curveB: named(7) });
  });

  it('puts a point on the middle of an edge', () => {
    const constraints = constraintsOf(lineTo(snapped(5, 0, offered({ type: 'midpoint', curve: 7 }))));
    expect(constraints).toEqual([{ type: 'midpoint', point: created(1), curve: named(7) }]);
  });

  it('starts a line on the centre, the middle or an outermost point of an edge, a point of its reference geometry', () => {
    for (const [offer, role] of [
      [{ type: 'center', curve: 7 }, 'center'],
      [{ type: 'arcMiddle', curve: 7 }, 'mid'],
      [{ type: 'outermost', curve: 7, end: 'start' }, 'start'],
      [{ type: 'outermost', curve: 7, end: 'end' }, 'end'],
    ] as const) {
      const ops = lineTo(snapped(5, 0, offered(offer)));
      const line = ops.find((op) => op.type === 'addEntity');
      expect(line).toMatchObject({ geometry: { end: { type: 'pointOf', curve: 7, role } } });
      expect(ops.filter((op) => op.type === 'addPoint')).toHaveLength(1);
    }
  });

  it('starts a line where a curve of the model pierces the plane, named by the place', () => {
    const ops = lineTo(snapped(5, 0, offered({ type: 'pierce', curve: 7 })));
    const end = { type: 'pierce', curve: 7, near: { type: 'place', at: [5, 0, 0] } };
    expect(ops.find((op) => op.type === 'addEntity')).toMatchObject({ geometry: { end } });
    expect(constraintsOf(ops)).toEqual([]);
  });

  it('makes the relations of how a line lies from its start', () => {
    for (const [inference, expected] of [
      [
        { kind: 'parallel', curve: 7, turn: 0 },
        { type: 'parallel', lineB: named(7) },
      ],
      [
        { kind: 'perpendicular', curve: 7, turn: 0 },
        { type: 'perpendicular', curveB: named(7) },
      ],
      [
        { kind: 'tangent', curve: 7, turn: 0 },
        { type: 'tangent', curveB: named(7) },
      ],
    ] as const) {
      expect(constraintsOf(lineTo(free(5, 0, inference)))[0]).toMatchObject(expected);
    }
  });

  it('keeps a point on the extension of a line, and on the tangent path of an arc makes no relation', () => {
    expect(constraintsOf(lineTo(onPath(true)))).toEqual([{ type: 'pointOnCurve', point: created(1), curve: named(7) }]);
    expect(constraintsOf(lineTo(onPath(false)))).toEqual([]);
  });

  it('ends an arc around a centre on the extension of a line', () => {
    const clicks = [event('down', free(0, 0)), event('down', free(5, 0)), event('move', free(0, 5))];
    const end = { ...onPath(true), position: [0, 5, 0] as const };
    const ops = batch(run(ARC_TOOL, [...clicks, event('down', end)]).effects);
    expect(ops.at(-1)).toMatchObject({ type: 'addShape', shape: { end: { type: 'created' } } });
    expect(constraintsOf(ops)).toMatchObject([{ type: 'pointOnCurve', curve: named(7) }]);
    // Free, or on the tangent path of an arc, it only takes a direction.
    const direction = batch(
      run(ARC_TOOL, [...clicks, event('down', { ...onPath(false), position: [0, 5, 0] })]).effects,
    );
    expect(direction.at(-1)).toMatchObject({ type: 'addShape', shape: { end: null } });
  });

  it('makes no relation on the angle raster', () => {
    expect(constraintsOf(lineTo(free(5, 5, { kind: 'angle' })))).toEqual([]);
  });

  it('relates a point to every point it is aligned with', () => {
    const end: Snap = {
      ...free(5, 3),
      alignments: [
        { axis: 'horizontal', point: 8, turn: 0 },
        { axis: 'vertical', point: 9, turn: 0 },
      ],
    };
    expect(constraintsOf(lineTo(end))).toEqual([
      { type: 'horizontalPoints', a: created(1), b: named(8) },
      { type: 'verticalPoints', a: created(1), b: named(9) },
    ]);
  });

  it('keeps both relations of an end on a curve along a guide', () => {
    const end: Snap = { ...snapped(0, 5, { kind: 'curve', curve: 7, turn: 0 }), inference: { kind: 'vertical' } };
    const constraints = constraintsOf(lineTo(end));
    expect(constraints[0]).toEqual({ type: 'pointOnCurve', point: created(1), curve: named(7) });
    expect(constraints[1]).toMatchObject({ type: 'verticalLine' });
  });

  it('ends the chain on a curve, an edge and what the kernel offers, and goes on from a free position', () => {
    const endsOn = (end: Snap) => run(LINE_TOOL, [event('down', free(0, 0)), event('down', end)]).instance.anchor();
    expect(endsOn(snapped(5, 0, { kind: 'curve', curve: 7, turn: 0 }))).toBeNull();
    expect(endsOn(snapped(5, 0, { kind: 'midpoint', line: 7, turn: 0 }))).toBeNull();
    expect(endsOn(snapped(5, 0, offered({ type: 'tangent', curve: 7 })))).toBeNull();
    expect(endsOn(free(5, 0))).toEqual([5, 0, 0]);
  });

  it('tells where a line starts, for the directions from there', () => {
    const fromPoint = run(LINE_TOOL, [event('down', snapped(0, 0, { kind: 'point', point: 3, turn: 0 }))]).instance;
    expect(fromPoint.lineFrom()).toEqual({ point: { name: 3, turn: 0 }, curves: [] });
    const fromNothing = run(LINE_TOOL, [event('down', free(0, 0))]).instance;
    expect(fromNothing.lineFrom()).toEqual({ point: null, curves: [] });
    const fromCurve = run(LINE_TOOL, [event('down', snapped(0, 0, { kind: 'curve', curve: 7, turn: 0 }))]).instance;
    expect(fromCurve.lineFrom()).toEqual({ point: null, curves: [{ name: 7, turn: 0 }] });
    const fromCrossing = run(LINE_TOOL, [
      event('down', snapped(0, 0, offered({ type: 'intersection', curveA: 7, curveB: 8, turn: 0 }))),
    ]).instance;
    expect(fromCrossing.lineFrom()).toEqual({
      point: null,
      curves: [
        { name: 7, turn: 0 },
        { name: 8, turn: 0 },
      ],
    });
    expect(instantiate(LINE_TOOL).lineFrom()).toBeNull();
    expect(instantiate(CIRCLE_TOOL).lineFrom()).toBeNull();
  });
});

/** Point 2 pressed at (10, 0), dragged to a snap and let go there. */
const dragTo = (target: Snap) =>
  run(SELECT_TOOL, [event('down', free(10, 0), point(2)), event('move', target), event('up', target)]).effects;

/** Whether the entities 530, 531 and 532 are excluded in a sketch of `entities` while its point 3 is dragged. */
const excludedWith = (entities: readonly Revived<SketchEntityView>[]): readonly boolean[] => {
  const lookup = lookupSketch({ ...TEST_SKETCH, entities });
  const { instance } = run(SELECT_TOOL, [event('down', free(10, 0), point(3))], { ...context(), lookup });
  return [530, 531, 532].map((leg) => instance.excluded(lookup)(leg, 0));
};

describe('dragging onto a snap', () => {
  it('pulls the point to the snapped position', () => {
    const effects = dragTo(snapped(40, 0, { kind: 'point', point: 1, turn: 0 }));
    expect(effects).toContainEqual({ type: 'drag', point: 2, target: [40, 0, 0] });
  });

  it('merges the point into an existing point with the end of the drag, as one step', () => {
    const effects = dragTo(snapped(40, 0, { kind: 'point', point: 1, turn: 0 }));
    expect(dropped(effects)).toEqual([[{ type: 'mergePoints', keep: named(1), remove: named(2) }]]);
    expect(batches(effects)).toEqual([]);
  });

  it('puts the point on a curve it is let go on', () => {
    expect(dropped(dragTo(snapped(40, 0, { kind: 'curve', curve: 7, turn: 0 })))).toEqual([
      [{ type: 'addConstraint', constraint: { type: 'pointOnCurve', point: named(2), curve: named(7) } }],
    ]);
  });

  it('makes no relation where it is let go free', () => {
    expect(dropped(dragTo(free(40, 40)))).toEqual([[]]);
  });

  it('excludes the point, its entities and their other points while it is pressed', () => {
    const { instance } = run(SELECT_TOOL, [event('down', free(10, 0), point(2))]);
    const excluded = instance.excluded(TEST_LOOKUP);
    expect(excluded(2, 0)).toBe(true);
    expect(excluded(LINE_1, 0)).toBe(true);
    expect(excluded(1, 0)).toBe(true);
    expect(excluded(4, 0)).toBe(false);
    expect(instantiate(SELECT_TOOL).excluded(TEST_LOOKUP)(2, 0)).toBe(false);
  });

  it('excludes the legs of the curve the point is on', () => {
    const legs = (pairs: readonly (readonly [number, number])[]) =>
      pairs.map(([start, end], i) => ({
        ...splineEntity(530 + i, { type: 'line', start, end }),
        construction: true,
      }));
    const spline = splineEntity(520, {
      type: 'controlPointSpline',
      points: [3, 7, 9, 12],
      degree: 3,
      closed: false,
      knots: null,
    });
    const conic = splineEntity(521, { type: 'conic', start: 3, end: 9, apex: 7, shoulder: 12 });
    const ofSpline = legs([
      [3, 7],
      [7, 9],
      [9, 12],
    ]);
    expect(excludedWith([spline, ...ofSpline])).toEqual([true, true, true]);
    // Without the spline only the line on the point goes with it.
    expect(excludedWith(ofSpline)).toEqual([true, false, false]);
    const ofConic = legs([
      [3, 7],
      [9, 7],
    ]);
    expect(excludedWith([conic, ...ofConic])).toEqual([true, true, false]);
  });

  it('excludes the curves the sketch holds the point on, which go with it', () => {
    const points = TEST_SKETCH.points.map((p) => (p.name === 2 ? { ...p, heldOn: [4] } : p));
    const lookup = lookupSketch({ ...TEST_SKETCH, points });
    const { instance } = run(SELECT_TOOL, [event('down', free(10, 0), point(2))], { ...context(), lookup });
    const excluded = instance.excluded(lookup);
    expect([excluded(4, 0), excluded(4, 1), excluded(7, 0)]).toEqual([true, true, false]);
  });

  it('excludes the offset that goes along with its curve, and for a point of the offset what this is taken from', () => {
    const own = withOwnOffset();
    const points = own.points.map((p) => (p.name === 3 ? { ...p, derivation: 90 } : p));
    const lookup = lookupSketch({ ...own, points });
    const excludedAt = (pressed: number) => {
      const { instance } = run(SELECT_TOOL, [event('down', free(10, 0), point(pressed))], { ...context(), lookup });
      const excluded = instance.excluded(lookup);
      return [6, 7, 4, PARALLEL, 3, LINE_1].filter((object) => excluded(object, 0));
    };
    // The centre of the circle the offset is taken from, a point of the offset, and one of neither.
    expect(excludedAt(7)).toEqual([6, 7, 4, PARALLEL, 3]);
    expect(excludedAt(3)).toEqual([6, 7, 4, PARALLEL, 3]);
    expect(excludedAt(2)).toEqual([LINE_1]);
  });

  it('keeps the alignments with the points the sketch holds level with it', () => {
    const points = TEST_SKETCH.points.map((p) => {
      switch (p.name) {
        case 1:
          return { ...p, sameY: 1 };
        case 2:
          return { ...p, sameX: 2, sameY: 1 };
        case 3:
          return { ...p, sameX: 2 };
        default:
          return p;
      }
    });
    const lookup = lookupSketch({ ...TEST_SKETCH, points });
    const { instance } = run(SELECT_TOOL, [event('down', free(10, 0), point(2))], { ...context(), lookup });
    const keeps = instance.keepsLevel(lookup);
    expect([1, 3, 5].map((other) => keeps('horizontal', other))).toEqual([true, false, false]);
    expect([1, 3, 5].map((other) => keeps('vertical', other))).toEqual([false, true, false]);
    // A point that is level with none keeps nothing, and neither does the tool while nothing is pressed.
    const alone = run(SELECT_TOOL, [event('down', free(10, 0), point(2))]).instance.keepsLevel(TEST_LOOKUP);
    expect(alone('horizontal', 1)).toBe(false);
    expect(instantiate(SELECT_TOOL).keepsLevel(lookup)('horizontal', 1)).toBe(false);
  });

  it('marks the snap only while dragging a point or a curve', () => {
    expect(instantiate(SELECT_TOOL).marksSnap()).toBe(false);
    const { instance } = run(SELECT_TOOL, [event('down', free(10, 0), point(2))]);
    expect(instance.marksSnap()).toBe(false);
    instance.handle(event('move', free(40, 0)), context());
    expect(instance.marksSnap()).toBe(true);
    const onCurve = run(SELECT_TOOL, [
      event('down', free(5, 0), { kind: 'curve', name: LINE_1, turn: 0, position: [5, 0, 0] }),
      event('move', free(5, 40)),
    ]).instance;
    expect(onCurve.marksSnap()).toBe(true);
    // A curve goes with the pointer and takes nothing under it.
    expect(onCurve.snapScope()).toEqual({ kind: 'nothing' });
    expect(instance.snapScope()).toEqual({ kind: 'everything' });
    expect(instantiate(TRIM_TOOL).marksSnap()).toBe(false);
    expect(instantiate(DIMENSION_TOOL).marksSnap()).toBe(false);
    expect(instantiate(LINE_TOOL).marksSnap()).toBe(true);
  });
});

describe('what a tool lets the pointer snap to', () => {
  it('draws the chord of a 3-point arc like a line, between its first two clicks only', () => {
    const tool = instantiate<Clicks>(THREE_POINT_ARC_TOOL);
    expect(tool.lineFrom()).toBeNull();
    tool.handle(event('down', snapped(0, 0, { kind: 'curve', curve: 7, turn: 0 })), context());
    expect(tool.lineFrom()).toEqual({ point: null, curves: [{ name: 7, turn: 0 }] });
    tool.handle(event('down', free(5, 0)), context());
    expect(tool.lineFrom()).toBeNull();
  });

  it('starts the chord of a 3-point arc at the point it snapped to', () => {
    const tool = instantiate<Clicks>(THREE_POINT_ARC_TOOL);
    tool.handle(event('down', snapped(0, 0, { kind: 'point', point: 3, turn: 0 })), context());
    expect(tool.lineFrom()).toEqual({ point: { name: 3, turn: 0 }, curves: [] });
  });

  it('fixes the end of an arc to its circle once its centre and start are placed', () => {
    const tool = instantiate(ARC_TOOL);
    expect(tool.snapScope()).toEqual({ kind: 'everything' });
    tool.handle(event('down', free(1, 1)), context());
    expect(tool.snapScope()).toEqual({ kind: 'everything' });
    tool.handle(event('down', free(4, 5)), context());
    expect(tool.snapScope()).toEqual({ kind: 'circle', center: [1, 1, 0], radius: 5 });
  });

  it('excludes the start of an arc from its end', () => {
    const tool = instantiate(ARC_TOOL);
    tool.handle(event('down', free(1, 1)), context());
    tool.handle(event('down', snapped(4, 5, { kind: 'point', point: 3, turn: 1 })), context());
    const excluded = tool.excluded(TEST_LOOKUP);
    // The start on the turn it was found on; its copies on other turns lie elsewhere.
    expect([excluded(3, 1), excluded(3, 0), excluded(2, 1)]).toEqual([true, false, false]);
  });

  it('takes only points for a click that sets a value, not for one that places a point', () => {
    for (const [tool, placing] of [
      [CIRCLE_TOOL, 1],
      [THREE_POINT_ARC_TOOL, 2],
      [SLOT_TOOL, 2],
    ] as const) {
      const instance = instantiate<Clicks>(tool);
      for (let click = 0; click < placing; click++) {
        expect(instance.snapScope()).toEqual({ kind: 'everything' });
        instance.handle(event('down', free(click * 10, 3)), context());
      }
      expect(instance.snapScope()).toEqual({ kind: 'points' });
    }
    const rectangle = instantiate<Clicks>(RECTANGLE_TOOL);
    rectangle.handle(event('down', free(0, 3)), context());
    expect(rectangle.snapScope()).toEqual({ kind: 'everything' });
  });
});

/** The shape and the constraints of the arc from a start to (20, 20), on a line from (0, 0) to (10, 0) at the origin. */
const arcFrom = (start: Snap, end: Snap = free(20, 20)) => {
  const ops = batch(run(TANGENT_ARC_TOOL, [event('down', start), event('down', end)]).effects);
  return { shape: ops.find((op) => op.type === 'addShape'), constraints: constraintsOf(ops) };
};

/** The context in a 3D sketch on the work plane `plane`. */
const inSpace = (plane: WorkPlane): ToolContext => ({
  ...TOOL_CONTEXT,
  plane: workPlaneAt(plane, [0, 0, 0]),
  lookup: lookupSketch(SPATIAL_SKETCH, TEST_OUTSIDE),
});

/** A free position in space. */
const freeInSpace = (position: SketchPosition): Snap => ({ ...free(0, 0), position });

describe('the arcs of a 3D sketch', () => {
  it('sweeps an arc on the work plane, and anew from its start on another one', () => {
    const tool = instantiate(ARC_TOOL);
    const [center, start] = [freeInSpace([5, 0, 0]), freeInSpace([5, 10, 0])];
    tool.handle(event('down', center), inSpace('yz'));
    expect(tool.held()).toEqual([5, 0, 0]);
    tool.handle(event('down', start), inSpace('yz'));
    // Beyond a half turn, from y through z.
    for (const position of [
      [5, 0, 10],
      [5, -10, 1],
    ] as const) {
      tool.handle(event('move', freeInSpace(position)), inSpace('yz'));
    }
    const arc = tool.draft(freeInSpace([5, -1, -10]), inSpace('yz'))?.at(-1);
    expect(arc).toMatchObject({ shape: { counterclockwise: true, normal: [1, 0, 0], towards: [5, -1, -10] } });
    const other = tool.draft(freeInSpace([15, 0, 0]), inSpace('xy'))?.at(-1);
    expect(other).toMatchObject({ shape: { counterclockwise: false, normal: [0, 0, 1] } });
  });

  it('goes on from the end of a line along it, and from no other place', () => {
    const end = snapped(10, 0, { kind: 'point', point: 2, turn: 0 });
    const { instance } = run(TANGENT_ARC_TOOL, []);
    instance.handle(event('down', end), inSpace('zx'));
    expect(instance.held()).toEqual(end.position);
    const ops = instance.draft(freeInSpace([20, 3, 8]), inSpace('zx')) ?? [];
    expect(ops.find((op) => op.type === 'addShape')).toMatchObject({
      shape: { type: 'tangentArc', start: named(2), tangent: [1, 0, 0] },
    });
    expect(constraintsOf(ops).at(-1)).toMatchObject({ type: 'tangent', curveB: named(LINE_1) });
    const middle = instantiate(TANGENT_ARC_TOOL);
    middle.handle(event('down', snapped(5, 0, { kind: 'curve', curve: LINE_1, turn: 0 })), inSpace('zx'));
    expect(middle.draft(freeInSpace([20, 3, 8]), inSpace('zx'))).toBeNull();
  });
});

describe('TANGENT_ARC_TOOL', () => {
  it('starts nothing on a click in the open', () => {
    const { instance, effects } = run(TANGENT_ARC_TOOL, [event('down', free(5, 5)), event('down', free(9, 9))]);
    expect(effects).toEqual([]);
    expect(instance.draft(free(9, 9), context())).toBeNull();
  });

  it('runs on from the end of a line, away from the line, wherever its end lies', () => {
    const ahead = arcFrom(snapped(10, 0, { kind: 'point', point: 2, turn: 0 }));
    expect(ahead.shape).toMatchObject({ shape: { type: 'tangentArc', start: named(2), tangent: [1, 0, 0] } });
    const behind = arcFrom(snapped(10, 0, { kind: 'point', point: 2, turn: 0 }), free(-5, 5));
    expect(behind.shape).toMatchObject({ shape: { tangent: [1, 0, 0] } });
    expect(ahead.constraints.at(-1)).toMatchObject({ type: 'tangent', curveB: named(LINE_1) });
  });

  it('leaves the middle of a line either way, as the pointer chooses, staying on the line', () => {
    const middle = snapped(5, 0, { kind: 'curve', curve: LINE_1, turn: 0 });
    expect(arcFrom(middle).shape).toMatchObject({ shape: { tangent: [1, 0, 0] } });
    expect(arcFrom(middle, free(-5, 5)).shape).toMatchObject({ shape: { tangent: [-1, -0, -0] } });
    const { constraints } = arcFrom(middle);
    expect(constraints[0]).toMatchObject({ type: 'pointOnCurve', curve: named(LINE_1) });
    expect(constraints.at(-1)).toMatchObject({ type: 'tangent', curveB: named(LINE_1) });
  });

  it('leaves a circle along its tangent at any place', () => {
    // The circle 6 of the test sketch around the point 7.
    const center = TEST_LOOKUP.position(7) ?? [0, 0, 0];
    const start = snapped(center[0] + 3, center[1], { kind: 'curve', curve: 6, turn: 0 });
    const { shape, constraints } = arcFrom(start, free(center[0] + 3, center[1] + 8));
    expect(shape).toMatchObject({ shape: { tangent: [expect.closeTo(0), expect.closeTo(1), 0] } });
    expect(constraints.at(-1)).toMatchObject({ type: 'tangent', curveB: named(6) });
  });

  it('starts nothing on the centre of an edge, which lies on no curve', () => {
    const centre = snapped(0, 0, offered({ type: 'center', curve: MODEL.circle }));
    const { effects } = run(TANGENT_ARC_TOOL, [event('down', centre), event('down', free(9, 9))], modelContext());
    expect(effects).toEqual([]);
  });

  it('makes the relations of what the end snapped to', () => {
    const { constraints } = arcFrom(
      snapped(10, 0, { kind: 'point', point: 2, turn: 0 }),
      snapped(20, 20, { kind: 'curve', curve: 6, turn: 0 }),
    );
    expect(constraints).toContainEqual({ type: 'pointOnCurve', point: created(0), curve: named(6) });
  });

  it('takes no second click on its start, and starts over after an arc', () => {
    const start = snapped(10, 0, { kind: 'point', point: 2, turn: 0 });
    const { instance, effects } = run(TANGENT_ARC_TOOL, [event('down', start), event('down', start)]);
    expect(effects).toEqual([]);
    instance.handle({ type: 'applied', created: [] }, context());
    expect(instance.draft(free(20, 20), context())).toBeNull();
  });

  it('leaves its start out of what the end can snap to', () => {
    const { instance } = run(TANGENT_ARC_TOOL, [event('down', snapped(10, 0, { kind: 'point', point: 2, turn: 0 }))]);
    const excluded = instance.excluded(TEST_LOOKUP);
    expect([excluded(2, 0), excluded(2, 1), excluded(3, 0)]).toEqual([true, false, false]);
  });

  it('drops its start on Escape, and leaves the tool on a second', () => {
    const { instance } = run(TANGENT_ARC_TOOL, [event('down', snapped(10, 0, { kind: 'point', point: 2, turn: 0 }))]);
    expect(instance.handle({ type: 'escape' }, context())).toEqual([]);
    expect(instance.draft(free(20, 20), context())).toBeNull();
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });
});

/** The tools' context in the Surface Sketch whose turns lie 40 apart along x. */
function surfaceContext(): ToolContext {
  return { ...context(), lookup: SURFACE_LOOKUP };
}

/** A hit on a point or a curve found on a turn, a curve where it is hit there. */
const seenPoint = (object: number, turn: number): SketchHit => ({ kind: 'point', name: object, turn });
const seenCurve = (object: number, turn: number, position: SketchPosition): SketchHit => ({
  kind: 'curve',
  name: object,
  turn,
  position,
});

/** The batches of the point 2 pressed one turn on, at (50, 0), dragged to (42, 3) on a target and let go there. */
const letGoOn = (target: SnapTarget) =>
  dropped(
    run(
      SELECT_TOOL,
      [
        event('down', free(50, 0), seenPoint(2, 1)),
        event('move', snapped(42, 3, target)),
        event('up', snapped(42, 3, target)),
      ],
      surfaceContext(),
    ).effects,
  );

describe('the tools on the turns of a Surface Sketch', () => {
  it('starts a line at the copy of a point found on another turn, where the line is drawn', () => {
    const start = snapped(50, 0, { kind: 'point', point: 2, turn: 1 });
    const ops = batch(run(LINE_TOOL, [event('down', start), event('down', free(60, 5))], surfaceContext()).effects);
    expect(ops).toContainEqual({
      type: 'addEntity',
      geometry: { type: 'line', start: turned(named(2), 1), end: created(0) },
      construction: false,
    });
  });

  it('relates a new point to the copies of what it snapped to, on the turns they were found on', () => {
    expect(constraintsOf(lineTo(snapped(45, 0, { kind: 'curve', curve: 7, turn: 1 })))).toEqual([
      { type: 'pointOnCurve', point: created(1), curve: turned(named(7), 1) },
    ]);
    expect(constraintsOf(lineTo(snapped(45, 5, { kind: 'midpoint', line: 4, turn: -1 })))).toEqual([
      { type: 'midpoint', point: created(1), curve: turned(named(4), -1) },
    ]);
    // Offered on turn 2, the curve 8 one turn back from the curve 7.
    const crossing = offered({ type: 'intersection', curveA: 7, curveB: 8, turn: -1 }, 2);
    expect(constraintsOf(lineTo(snapped(5, 0, crossing)))).toEqual([
      { type: 'pointOnCurve', point: created(1), curve: turned(named(7), 2) },
      { type: 'pointOnCurve', point: created(1), curve: turned(named(8), 1) },
    ]);
    const quadrant = offered({ type: 'quadrant', curve: 6, axis: 'horizontal' }, -1);
    expect(constraintsOf(lineTo(snapped(-20, 3, quadrant)))).toEqual([
      { type: 'pointOnCurve', point: created(1), curve: turned(named(6), -1) },
      {
        type: 'horizontalPoints',
        a: created(1),
        b: { type: 'onTurn', of: { type: 'pointOf', curve: 6, role: 'center' }, turn: -1 },
      },
    ]);
  });

  it('aligns a new point with a point and follows a path on the turns they were found on', () => {
    const guided: Snap = {
      ...free(45, 5),
      alignments: [{ axis: 'horizontal', point: 3, turn: 1 }],
      paths: [{ curve: 4, turn: -1, straight: true }],
    };
    expect(constraintsOf(lineTo(guided))).toEqual([
      { type: 'horizontalPoints', a: created(1), b: turned(named(3), 1) },
      { type: 'pointOnCurve', point: created(1), curve: turned(named(4), -1) },
    ]);
  });

  it('relates a new line to the copies of what it follows and of what it ends on', () => {
    // The line comes after its two points, and after the relation of its end where that is on a curve.
    const [line, lineToCurve] = [created(2), created(3)];
    const [copyOfLine, copyOfCircle] = [turned(named(4), 1), turned(named(6), 1)];
    expect(constraintsOf(lineTo(free(45, 9, { kind: 'parallel', curve: 4, turn: 1 })))).toEqual([
      { type: 'parallel', lineA: line, lineB: copyOfLine },
    ]);
    expect(constraintsOf(lineTo(free(45, 9, { kind: 'tangent', curve: 6, turn: 1 })))).toEqual([
      { type: 'tangent', curveA: line, curveB: copyOfCircle },
    ]);
    const endingOn = (kind: SnapKindView) => constraintsOf(lineTo(snapped(45, 5, offered(kind, 1)))).slice(1);
    expect(endingOn({ type: 'tangent', curve: 6 })).toEqual([
      { type: 'tangent', curveA: lineToCurve, curveB: copyOfCircle },
    ]);
    expect(constraintsOf(lineTo(free(45, 9, { kind: 'perpendicular', curve: 6, turn: 1 })))).toEqual([
      { type: 'perpendicular', curveA: line, curveB: copyOfCircle },
    ]);
    expect(endingOn({ type: 'foot', curve: 4, round: false })).toEqual([
      { type: 'perpendicular', curveA: lineToCurve, curveB: copyOfLine },
    ]);
    expect(endingOn({ type: 'foot', curve: 6, round: true })).toEqual([
      { type: 'perpendicular', curveA: lineToCurve, curveB: copyOfCircle },
    ]);
  });

  it('draws a circle through the copy of a point it is clicked on', () => {
    const through = snapped(50, 0, { kind: 'point', point: 2, turn: 1 });
    const drawn = run(CIRCLE_TOOL, [event('down', free(45, 9)), event('down', through)], surfaceContext());
    expect(constraintsOf(batch(drawn.effects))).toEqual([
      { type: 'pointOnCurve', point: turned(named(2), 1), curve: created(1) },
    ]);
  });

  it('drags a point found on another turn by moving the point itself by as much', () => {
    const { effects } = run(
      SELECT_TOOL,
      [event('down', free(50, 0), seenPoint(2, 1)), event('move', free(55, 3))],
      surfaceContext(),
    );
    expect(effects).toContainEqual({ type: 'drag', point: 2, target: [15, 3, 0] });
  });

  it('drags a curve found on another turn by moving the curve itself by as much', () => {
    const { effects } = run(
      SELECT_TOOL,
      [event('down', free(-35, 0), seenCurve(LINE_1, -1, [-35, 0, 0])), event('move', free(-30, 4))],
      surfaceContext(),
    );
    expect(effects).toContainEqual({ type: 'dragEntity', entity: LINE_1, grab: [5, 0, 0], target: [10, 4, 0] });
  });

  it('relates a point let go on another turn to what it meets there, counted from that turn', () => {
    // The point 3 on the same turn is the point itself; on the main turn one turn back.
    expect(letGoOn({ kind: 'point', point: 3, turn: 1 })).toEqual([
      [{ type: 'mergePoints', keep: named(3), remove: named(2) }],
    ]);
    expect(letGoOn({ kind: 'point', point: 3, turn: 0 })).toEqual([
      [{ type: 'mergePoints', keep: turned(named(3), -1), remove: named(2) }],
    ]);
    expect(letGoOn({ kind: 'curve', curve: 6, turn: 1 })).toEqual([
      [{ type: 'addConstraint', constraint: { type: 'pointOnCurve', point: named(2), curve: named(6) } }],
    ]);
    expect(letGoOn({ kind: 'curve', curve: 6, turn: 2 })).toEqual([
      [{ type: 'addConstraint', constraint: { type: 'pointOnCurve', point: named(2), curve: turned(named(6), 1) } }],
    ]);
  });

  it('keeps a dragged point off what moves with it on every turn, and off what it collapses on its own', () => {
    const { instance } = run(SELECT_TOOL, [event('down', free(50, 0), seenPoint(2, 1))], surfaceContext());
    const excluded = instance.excluded(SURFACE_LOOKUP);
    expect([excluded(2, 0), excluded(2, -1), excluded(LINE_1, 0), excluded(LINE_1, -1)]).toEqual([
      true,
      true,
      true,
      true,
    ]);
    // The other end of the line: on the point's own turn it would collapse the line, elsewhere it closes a ring.
    expect([excluded(1, 1), excluded(1, 0), excluded(4, 1)]).toEqual([true, false, false]);
  });

  it('trims and splits a curve found on another turn where the curve itself lies', () => {
    const hit = seenCurve(LINE_1, 1, [45, 0, 0]);
    expect(batch(run(TRIM_TOOL, [event('down', free(45, 0), hit)], surfaceContext()).effects)).toEqual([
      { type: 'trim', entity: named(LINE_1), pick: [5, 0, 0] },
    ]);
    const split = (target: SnapTarget) =>
      batch(run(SPLIT_TOOL, [event('down', snapped(46, 0, target), hit)], surfaceContext()).effects);
    expect(split({ kind: 'free' })).toEqual([
      { type: 'split', entity: named(LINE_1), at: { type: 'nearest', position: [6, 0, 0] } },
    ]);
    // What the new point snapped to is counted from the turn of the curve.
    expect(split({ kind: 'curve', curve: 6, turn: 0 })).toEqual([
      { type: 'split', entity: named(LINE_1), at: { type: 'nearest', position: [6, 0, 0] } },
      {
        type: 'addConstraint',
        constraint: { type: 'pointOnCurve', point: between, curve: turned(named(6), -1) },
      },
    ]);
  });

  it('extends an end found on another turn to the copy of a curve as it lies to the end where both are seen', () => {
    const pick = event('down', free(48, 0), seenCurve(LINE_1, 1, [48, 0, 0]));
    const to = (target: SketchHit) =>
      batch(run(EXTEND_TOOL, [pick, event('down', free(45, 5), target)], surfaceContext()).effects);
    expect(to(seenCurve(4, 1, [45, 5, 0]))).toEqual([extend(2, 4)]);
    expect(to(seenCurve(4, 0, [5, 5, 0]))).toEqual([
      { type: 'extend', entity: named(LINE_1), end: named(2), target: turned(named(4), -1) },
    ]);
    // The picked line on another turn is its copy there.
    expect(to(seenCurve(LINE_1, 2, [85, 0, 0]))).toEqual([
      { type: 'extend', entity: named(LINE_1), end: named(2), target: turned(named(LINE_1), 1) },
    ]);
  });

  it('bridges the copies of the curves it touches on their turns, where it is drawn', () => {
    const { effects } = run(BRIDGE_TOOL, [
      event('down', free(50, 0), seenPoint(2, 1)),
      event('down', free(-35, 5), seenCurve(4, -1, [-35, 5, 0])),
    ]);
    const [first, second] = batch(effects).flatMap((op) => (op.type === 'bridge' ? op.ends : []));
    expect([first?.curve, first?.contact]).toEqual([
      turned(named(LINE_1), 1),
      { type: 'end', point: turned(named(2), 1) },
    ]);
    expect([second?.curve, second?.contact]).toEqual([
      turned(named(4), -1),
      { type: 'near', position: [-35, 5, 0], flip: DEFAULT_BRIDGE_END.flip },
    ]);
  });

  it('picks an object for a dimension on the turn it is found on, and the same object on two turns twice', () => {
    const { effects } = run(
      DIMENSION_TOOL,
      [event('down', free(10, 0), seenPoint(2, 0)), event('down', free(50, 0), seenPoint(2, 1))],
      surfaceContext(),
    );
    expect(effects).toEqual([
      { type: 'measure', picks: [{ name: 2, turn: 0 }] },
      {
        type: 'measure',
        picks: [
          { name: 2, turn: 0 },
          { name: 2, turn: 1 },
        ],
      },
    ]);
    // The same object on the same turn is no second pick.
    const again = run(
      DIMENSION_TOOL,
      [event('down', free(50, 0), seenPoint(2, 1)), event('down', free(50, 0), seenPoint(2, 1))],
      surfaceContext(),
    );
    expect(again.effects.filter((effect) => effect.type === 'measure')).toHaveLength(1);
  });

  it('places a dimension across turns on the references the kernel gave it, with the copy on its turn', () => {
    const across: Candidate = {
      constraint: { type: 'pointPointDistance', a: named(2), b: turned(named(2), 1), value: 40 },
      dimension: {
        value: 40,
        geometry: { type: 'linear', a: [10, 0, 0], b: [50, 0, 0], axis: null },
        anchor: [30, 0, 0],
        label: null,
        expression: null,
      },
    };
    const picks = [
      { name: 2, turn: 0 },
      { name: 2, turn: 1 },
    ];
    const { effects } = run(
      DIMENSION_TOOL,
      [
        event('down', free(10, 0), seenPoint(2, 0)),
        event('down', free(50, 0), seenPoint(2, 1)),
        { type: 'candidates', picks, candidates: [across] },
        event('down', free(30, 5)),
      ],
      surfaceContext(),
    );
    expect(batch(effects)).toEqual([
      { type: 'addConstraint', constraint: across.constraint },
      { type: 'setLabel', constraint: created(0), label: [0, 5, 0] },
    ]);
  });

  it('leaves a point found on another turn of the round sketch along the turned line, tangent to its copy', () => {
    const tools = { ...context(), lookup: ROUND_LOOKUP };
    // The end 2 of the line 1000 at (10, 0) lies at (0, 10) one turn on, where the line runs along +y.
    const start = snapped(0, 10, { kind: 'point', point: 2, turn: 1 });
    const ops = batch(run(TANGENT_ARC_TOOL, [event('down', start), event('down', free(-5, 15))], tools).effects);
    expect(constraintsOf(ops)).toContainEqual({
      type: 'tangent',
      curveA: created(1),
      curveB: turned(named(LINE_1), 1),
    });
    const arc = ops.find((op) => op.type === 'addShape');
    expect(arc?.type === 'addShape' && arc.shape.type === 'tangentArc' && arc.shape.tangent.map(Math.round)).toEqual([
      0, 1, 0,
    ]);
  });
});
