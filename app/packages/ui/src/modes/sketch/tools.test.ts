import type { Op, SketchPosition } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import {
  ARC_TOOL,
  arcThrough,
  CENTER_RECTANGLE_TOOL,
  CIRCLE_TOOL,
  circleThrough,
  LINE_TOOL,
  POINT_TOOL,
  RECTANGLE_TOOL,
  SLOT_TOOL,
  slotLayout,
  THREE_POINT_ARC_TOOL,
} from './drawing-tools';
import { DIMENSION_TOOL, SELECT_TOOL, TRIM_TOOL } from './editing-tools';
import { type Candidate, OFFSET_PAGE } from './dimensions';
import { lookupSketch } from './sketch-model';
import { LINE_1, MODEL, MODEL_LOOKUP, TEST_LOOKUP, TEST_SKETCH } from './sketch.fixture';
import type { SketchHit, Snap, SnapTarget } from './snap';
import { instantiate, NO_PREVIEW, type SketchTool, type ToolContext, type ToolEffect, type ToolEvent } from './tools';

function context(construction = false): ToolContext {
  return { construction, lookup: TEST_LOOKUP };
}

/** The tools' context with the model before the sketch. */
function modelContext(): ToolContext {
  return { construction: false, lookup: MODEL_LOOKUP };
}

function free(x: number, y: number, inference: Snap['inference'] = null): Snap {
  return { position: [x, y, 0], target: { kind: 'free' }, inference };
}

function snapped(x: number, y: number, target: SnapTarget): Snap {
  return { position: [x, y, 0], target, inference: null };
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
  return { kind: 'point', name: value };
}

/** A hit on a curve. */
function curve(value: number): SketchHit {
  return { kind: 'curve', name: value, position: [0, 0, 0] };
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

  it('ends the chain when the batch was refused', () => {
    const { instance } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 0))]);
    instance.handle({ type: 'refused' }, context());
    expect(instance.anchor()).toBeNull();
  });

  it('constrains a segment drawn along the horizontal of its start', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 0, 'horizontal'))]);
    expect(batch(effects).at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'horizontalLine', line: created(2) },
    });
  });

  it('reuses an existing point and ends the chain on it', () => {
    const { effects, instance } = run(LINE_TOOL, [
      event('down', free(0, 0)),
      event('down', snapped(10, 0, { kind: 'point', point: 2 })),
    ]);
    expect(batch(effects).at(-1)).toMatchObject({ geometry: { type: 'line', end: name(2) } });
    expect(instance.anchor()).toBeNull();
  });

  it('puts a point snapped onto a curve on the curve, in the same batch', () => {
    const { effects } = run(LINE_TOOL, [
      event('down', snapped(5, 0, { kind: 'curve', curve: LINE_1 })),
      event('down', free(5, 5)),
    ]);
    expect(batch(effects)[1]).toEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: created(0), curve: name(LINE_1) },
    });
  });

  it('ignores a second click at the start', () => {
    expect(run(LINE_TOOL, [event('down', free(1, 1)), event('down', free(1, 1))]).effects).toEqual([]);
  });

  it('drops the started segment on Escape and leaves the tool on a second Escape', () => {
    const { effects, instance } = run(LINE_TOOL, [event('down', free(1, 1)), { type: 'escape' }]);
    expect(effects).toEqual([]);
    expect(instance.anchor()).toBeNull();
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });

  it('previews the segment to the pointer', () => {
    const { instance } = run(LINE_TOOL, [event('down', free(0, 0))]);
    expect(instance.preview(free(4, 0, 'horizontal'))).toMatchObject({
      segments: [
        [
          [0, 0, 0],
          [4, 0, 0],
        ],
      ],
      inference: { kind: 'horizontal', at: [4, 0, 0] },
    });
  });

  it('draws construction geometry when asked to', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(1, 1))], context(true));
    expect(batch(effects).at(-1)).toMatchObject({ construction: true });
  });
});

describe('RECTANGLE_TOOL', () => {
  it('draws four lines with horizontal and vertical constraints in one batch', () => {
    const ops = batch(run(RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 3))]).effects);
    expect(ops.flatMap((op) => (op.type === 'addPoint' ? [op.position] : []))).toEqual([
      [0, 0, 0],
      [4, 0, 0],
      [4, 3, 0],
      [0, 3, 0],
    ]);
    expect(ops.filter((op) => op.type === 'addEntity')).toHaveLength(4);
    expect(ops.flatMap((op) => (op.type === 'addConstraint' ? [op.constraint] : []))).toEqual([
      { type: 'horizontalLine', line: created(4) },
      { type: 'verticalLine', line: created(6) },
      { type: 'horizontalLine', line: created(8) },
      { type: 'verticalLine', line: created(10) },
    ]);
  });

  it('draws nothing for corners on one horizontal', () => {
    expect(run(RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 0))]).effects).toEqual([]);
  });
});

describe('CENTER_RECTANGLE_TOOL', () => {
  it('draws the rectangle of the rectangle tool through the corner and its opposite', () => {
    const ops = batch(run(CENTER_RECTANGLE_TOOL, [event('down', free(1, 1)), event('down', free(5, 4))]).effects);
    const general = batch(run(RECTANGLE_TOOL, [event('down', free(-3, -2)), event('down', free(5, 4))]).effects);
    expect(ops.slice(0, general.length)).toEqual(general);
  });

  it('adds the diagonals as construction lines and the centre as the midpoint of the first', () => {
    const ops = batch(run(CENTER_RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 3))]).effects);
    expect(ops.slice(12)).toEqual([
      { type: 'addEntity', geometry: { type: 'line', start: created(0), end: created(2) }, construction: true },
      { type: 'addEntity', geometry: { type: 'line', start: created(1), end: created(3) }, construction: true },
      { type: 'addPoint', position: [0, 0, 0] },
      { type: 'addConstraint', constraint: { type: 'midpoint', point: created(14), line: created(12) } },
    ]);
  });

  it('centres the rectangle on a point it was snapped to', () => {
    const { effects } = run(CENTER_RECTANGLE_TOOL, [
      event('down', snapped(0, 0, { kind: 'point', point: 2 })),
      event('down', free(4, 3)),
    ]);
    expect(batch(effects).at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'midpoint', point: name(2), line: created(12) },
    });
  });

  it('draws the sides as construction geometry when asked to, the diagonals always', () => {
    const ops = batch(
      run(CENTER_RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 3))], context(true)).effects,
    );
    expect(ops.flatMap((op) => (op.type === 'addEntity' ? [op.construction] : []))).toEqual([
      true,
      true,
      true,
      true,
      true,
      true,
    ]);
  });

  it('draws nothing for a corner on the horizontal of the centre', () => {
    expect(run(CENTER_RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 0))]).effects).toEqual([]);
  });

  it('previews the sides and the diagonals', () => {
    const { instance } = run(CENTER_RECTANGLE_TOOL, [event('down', free(0, 0))]);
    expect(instance.preview(free(2, 1)).segments).toEqual([
      [
        [-2, -1, 0],
        [2, -1, 0],
      ],
      [
        [2, -1, 0],
        [2, 1, 0],
      ],
      [
        [2, 1, 0],
        [-2, 1, 0],
      ],
      [
        [-2, 1, 0],
        [-2, -1, 0],
      ],
      [
        [-2, -1, 0],
        [2, 1, 0],
      ],
      [
        [2, -1, 0],
        [-2, 1, 0],
      ],
    ]);
  });
});

/** A position of the sketch's plane that matches up to rounding. */
function close(x: number, y: number) {
  return [expect.closeTo(x), expect.closeTo(y), 0];
}

describe('slotLayout', () => {
  it('puts the sides at the distance of the width point from the axis, tangent to the arcs', () => {
    const layout = slotLayout([0, 0, 0], [3, 4, 0], [-4, 3, 0]);
    expect(layout?.radius).toBeCloseTo(5);
    expect(layout?.corners).toEqual([close(-4, 3), close(-1, 7), close(7, 1), close(4, -3)]);
    expect(layout?.mids).toEqual([close(6, 8), close(-3, -4)]);
    expect(layout?.axis).toBeCloseTo(Math.atan2(4, 3));
  });

  it('measures the width across the axis, not from a centre', () => {
    expect(slotLayout([0, 0, 0], [10, 0, 0], [25, -2, 0])?.radius).toBe(2);
  });

  it('lays out nothing for coinciding centres or a width point on the axis', () => {
    expect(slotLayout([1, 1, 0], [1, 1, 0], [3, 3, 0])).toBeNull();
    expect(slotLayout([0, 0, 0], [10, 0, 0], [4, 0, 0])).toBeNull();
  });
});

describe('SLOT_TOOL', () => {
  it('draws two lines and two arcs, tangent at four shared points, with equal radii, in one batch', () => {
    const ops = batch(
      run(SLOT_TOOL, [event('down', free(0, 0)), event('down', free(10, 0)), event('down', free(3, 2))]).effects,
    );
    expect(ops).toEqual([
      { type: 'addPoint', position: [0, 0, 0] },
      { type: 'addPoint', position: [10, 0, 0] },
      { type: 'addPoint', position: [0, 2, 0] },
      { type: 'addPoint', position: [10, 2, 0] },
      { type: 'addPoint', position: [10, -2, 0] },
      { type: 'addPoint', position: [0, -2, 0] },
      { type: 'addPoint', position: [12, 0, 0] },
      { type: 'addPoint', position: [-2, 0, 0] },
      { type: 'addEntity', geometry: { type: 'line', start: created(2), end: created(3) }, construction: false },
      {
        type: 'addEntity',
        geometry: { type: 'arc', center: created(1), start: created(3), mid: created(6), end: created(4) },
        construction: false,
      },
      { type: 'addEntity', geometry: { type: 'line', start: created(4), end: created(5) }, construction: false },
      {
        type: 'addEntity',
        geometry: { type: 'arc', center: created(0), start: created(5), mid: created(7), end: created(2) },
        construction: false,
      },
      { type: 'addConstraint', constraint: { type: 'tangent', curveA: created(8), curveB: created(9) } },
      { type: 'addConstraint', constraint: { type: 'tangent', curveA: created(9), curveB: created(10) } },
      { type: 'addConstraint', constraint: { type: 'tangent', curveA: created(10), curveB: created(11) } },
      { type: 'addConstraint', constraint: { type: 'tangent', curveA: created(11), curveB: created(8) } },
      { type: 'addConstraint', constraint: { type: 'equalRadius', a: created(11), b: created(9) } },
    ]);
  });

  it('aligns the centres as the second was snapped along the first', () => {
    const { effects } = run(SLOT_TOOL, [
      event('down', free(0, 0)),
      event('down', free(0, 10, 'vertical')),
      event('down', free(2, 5)),
    ]);
    expect(batch(effects)[2]).toEqual({
      type: 'addConstraint',
      constraint: { type: 'verticalPoints', a: created(0), b: created(1) },
    });
  });

  it('uses the existing points it was snapped to as centres', () => {
    const { effects } = run(SLOT_TOOL, [
      event('down', snapped(0, 0, { kind: 'point', point: 2 })),
      event('down', snapped(10, 0, { kind: 'point', point: 3 })),
      event('down', free(3, 2)),
    ]);
    expect(batch(effects)).toContainEqual({
      type: 'addEntity',
      geometry: { type: 'arc', center: name(3), start: created(1), mid: created(4), end: created(2) },
      construction: false,
    });
  });

  it('draws nothing for a second centre on the first or a width point on the axis', () => {
    expect(run(SLOT_TOOL, [event('down', free(1, 1)), event('down', free(1, 1))]).effects).toEqual([]);
    const { effects, instance } = run(SLOT_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('down', free(4, 0)),
    ]);
    expect(effects).toEqual([]);
    expect(instance.anchor()).toBeNull();
  });

  it('aligns the pointer with the first centre while the second is placed', () => {
    const { instance } = run(SLOT_TOOL, [event('down', free(1, 2))]);
    expect(instance.anchor()).toEqual([1, 2, 0]);
  });

  it('previews the axis, then the outline with its half circles', () => {
    const { instance } = run(SLOT_TOOL, [event('down', free(0, 0))]);
    expect(instance.preview(free(10, 0)).segments).toEqual([
      [
        [0, 0, 0],
        [10, 0, 0],
      ],
    ]);
    instance.handle(event('down', free(10, 0)), context());
    const preview = instance.preview(free(5, 2));
    expect(preview.segments).toHaveLength(2);
    expect(preview.arcs).toEqual([
      { center: [10, 0, 0], radius: 2, from: Math.PI / 2, sweep: -Math.PI },
      { center: [0, 0, 0], radius: 2, from: -Math.PI / 2, sweep: -Math.PI },
    ]);
  });

  it('drops the centres on Escape and leaves the tool on a second Escape', () => {
    const { effects, instance } = run(SLOT_TOOL, [event('down', free(0, 0)), { type: 'escape' }]);
    expect(effects).toEqual([]);
    expect(instance.anchor()).toBeNull();
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
  });
});

describe('CIRCLE_TOOL', () => {
  it('draws a circle with the radius to the second click', () => {
    const { effects } = run(CIRCLE_TOOL, [event('down', free(1, 1)), event('down', free(4, 5))]);
    expect(batch(effects).at(-1)).toMatchObject({ geometry: { type: 'circle', radius: 5 } });
  });

  it('puts a point it was snapped to on the circle', () => {
    const { effects } = run(CIRCLE_TOOL, [
      event('down', free(0, 0)),
      event('down', snapped(10, 0, { kind: 'point', point: 2 })),
    ]);
    expect(batch(effects).at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: name(2), curve: created(1) },
    });
  });
});

describe('ARC_TOOL', () => {
  it('draws an arc in the direction the pointer swept, with a point in its middle', () => {
    const { effects } = run(ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('move', free(7, 7)),
      event('move', free(0, 10)),
      event('down', free(0, 5)),
    ]);
    const ops = batch(effects);
    const points = ops.flatMap((op) => (op.type === 'addPoint' ? [op.position] : []));
    const [, , end, mid] = points;
    expect(end?.[0]).toBeCloseTo(0);
    expect(end?.[1]).toBeCloseTo(10);
    expect(mid?.[0]).toBeCloseTo(10 * Math.SQRT1_2);
    expect(mid?.[1]).toBeCloseTo(10 * Math.SQRT1_2);
    expect(ops.at(-1)).toEqual({
      type: 'addEntity',
      geometry: { type: 'arc', center: created(0), start: created(1), mid: created(3), end: created(2) },
      construction: false,
    });
  });

  it('draws the other way round when the pointer sweeps clockwise', () => {
    const { effects } = run(ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('move', free(7, -7)),
      event('down', free(0, -10)),
    ]);
    const mid = batch(effects).flatMap((op) => (op.type === 'addPoint' ? [op.position] : []))[3];
    expect(mid?.[1]).toBeLessThan(0);
  });
});

describe('circleThrough and arcThrough', () => {
  it('find the circle through three points, and none through three on a line', () => {
    const circle = circleThrough([1, 0, 0], [0, 1, 0], [-1, 0, 0]);
    expect(circle?.center[0]).toBeCloseTo(0);
    expect(circle?.center[1]).toBeCloseTo(0);
    expect(circle?.radius).toBeCloseTo(1);
    const shifted = circleThrough([12, 5, 0], [7, 10, 0], [2, 5, 0]);
    expect(shifted?.center[0]).toBeCloseTo(7);
    expect(shifted?.center[1]).toBeCloseTo(5);
    expect(shifted?.radius).toBeCloseTo(5);
    expect(circleThrough([0, 0, 0], [1, 1, 0], [2, 2, 0])).toBeNull();
  });

  it('run the arc from the start to the end the way through the third point', () => {
    const up = arcThrough([1, 0, 0], [-1, 0, 0], [0, 1, 0]);
    expect(up?.from).toBeCloseTo(0);
    expect(up?.sweep).toBeCloseTo(Math.PI);
    const down = arcThrough([1, 0, 0], [-1, 0, 0], [0, -1, 0]);
    expect(down?.sweep).toBeCloseTo(-Math.PI);
    const long = arcThrough([1, 0, 0], [0, 1, 0], [0, -1, 0]);
    expect(long?.sweep).toBeCloseTo(-1.5 * Math.PI, 5);
  });
});

describe('THREE_POINT_ARC_TOOL', () => {
  it('draws an arc from the start to the end through the third point, with its centre and middle', () => {
    const { effects } = run(THREE_POINT_ARC_TOOL, [
      event('down', free(10, 0)),
      event('down', free(-10, 0)),
      event('move', free(3, 5)),
      event('down', free(0, 10)),
    ]);
    const ops = batch(effects);
    const points = ops.flatMap((op) => (op.type === 'addPoint' ? [op.position] : []));
    const [center, start, end, mid] = points;
    expect(center?.[0]).toBeCloseTo(0);
    expect(center?.[1]).toBeCloseTo(0);
    expect(start).toEqual([10, 0, 0]);
    expect(end).toEqual([-10, 0, 0]);
    expect(mid?.[0]).toBeCloseTo(0);
    expect(mid?.[1]).toBeCloseTo(10);
    expect(ops.at(-1)).toEqual({
      type: 'addEntity',
      geometry: { type: 'arc', center: created(0), start: created(1), mid: created(3), end: created(2) },
      construction: false,
    });
  });

  it('bulges to the side of the third point', () => {
    const { effects } = run(THREE_POINT_ARC_TOOL, [
      event('down', free(10, 0)),
      event('down', free(-10, 0)),
      event('down', free(0, -4)),
    ]);
    const mid = batch(effects).flatMap((op) => (op.type === 'addPoint' ? [op.position] : []))[3];
    expect(mid?.[0]).toBeCloseTo(0);
    expect(mid?.[1]).toBeCloseTo(-4);
  });

  it('joins snapped points and puts a third point it was snapped to on the arc', () => {
    const { effects } = run(THREE_POINT_ARC_TOOL, [
      event('down', snapped(10, 0, { kind: 'point', point: 2 })),
      event('down', free(-10, 0)),
      event('down', snapped(0, 10, { kind: 'point', point: 5 })),
    ]);
    const ops = batch(effects);
    expect(ops.at(-2)).toMatchObject({ geometry: { type: 'arc', start: name(2) } });
    expect(ops.at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: name(5), curve: created(3) },
    });
  });

  it('draws nothing through three points on a line or on a click at the start, and Escape drops the points', () => {
    const { effects, instance } = run(THREE_POINT_ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('down', free(5, 0)),
    ]);
    expect(batches(effects)).toEqual([]);
    expect(instance.preview(free(5, 3)).arcs).toHaveLength(1);
    expect(instance.handle({ type: 'escape' }, context())).toEqual([]);
    expect(instance.preview(free(5, 3))).toEqual(NO_PREVIEW);
    expect(instance.handle({ type: 'escape' }, context())).toEqual([{ type: 'exitTool' }]);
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
    const hit: SketchHit = { kind: 'curve', name: LINE_1, position: [3, 0, 0] };
    expect(batch(run(TRIM_TOOL, [event('down', free(3, 0), hit)]).effects)).toEqual([
      { type: 'trim', entity: name(LINE_1), pick: [3, 0, 0] },
    ]);
  });

  it('does nothing beside the entities', () => {
    expect(run(TRIM_TOOL, [event('down', free(3, 9))]).effects).toEqual([]);
  });

  it('trims no edge of the model, which is no entity of the sketch', () => {
    const hit: SketchHit = { kind: 'curve', name: MODEL.line, position: [3, 9, 0] };
    expect(run(TRIM_TOOL, [event('down', free(3, 9), hit)], modelContext()).effects).toEqual([]);
  });
});

/** The kernel's candidates of line 1000 from (0, 0) to (10, 0): its aligned and horizontal length. */
const LINE_CANDIDATES: readonly Candidate[] = (['pointPointDistance', 'horizontalDistance'] as const).map((type) => ({
  constraint: { type, a: 1, b: 2, value: 10 },
  dimension: {
    value: 10,
    geometry: { type: 'linear', a: [0, 0], b: [10, 0], axis: type === 'horizontalDistance' ? [1, 0] : null },
    anchor: [5, 0],
    label: null,
  },
}));

describe('DIMENSION_TOOL', () => {
  it('asks the kernel what a pick allows, and shows what the pointer points at with its label there', () => {
    const { instance, effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      { type: 'candidates', picks: [LINE_1], candidates: LINE_CANDIDATES },
      event('move', free(5, 4)),
    ]);
    expect(effects).toEqual([{ type: 'measure', picks: [LINE_1] }]);
    const preview = instance.preview(null);
    expect(preview.picked).toEqual([LINE_1]);
    expect(preview.dimension?.candidate.constraint.type).toBe('horizontalDistance');
    expect(preview.dimension?.label).toEqual([5, 4, 0]);
  });

  it('places the dimension on a click beside the geometry and then opens the editor of its value', () => {
    const { instance, effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      { type: 'candidates', picks: [LINE_1], candidates: LINE_CANDIDATES },
      event('move', free(12, 3)),
      event('down', free(12, 3)),
    ]);
    expect(batch(effects)).toEqual([
      {
        type: 'addConstraint',
        constraint: { type: 'pointPointDistance', a: name(1), b: name(2), value: 10 },
      },
      { type: 'setLabel', constraint: created(0), label: [7, 3] },
    ]);
    // Constraint 14 of the test sketch stands for the dimension the batch created.
    expect(instance.handle({ type: 'applied', created: [[14], []] }, context())).toEqual([
      {
        type: 'dimension',
        place: { kind: 'view', at: { x: 12, y: 3 } },
        draft: { target: { kind: 'existing', constraint: 14 }, unit: 'length', value: 10 },
      },
    ]);
    expect(instance.preview(null).picked).toEqual([]);
  });

  it('takes a second pick and measures both, and places on any click after two picks', () => {
    const { effects } = run(DIMENSION_TOOL, [
      event('down', free(0, 5), point(3)),
      { type: 'candidates', picks: [3], candidates: [] },
      event('down', free(5, 0), curve(LINE_1)),
      { type: 'candidates', picks: [3, LINE_1], candidates: LINE_CANDIDATES.slice(0, 1) },
      event('down', free(20, 20), point(5)),
    ]);
    expect(effects.filter((e) => e.type === 'measure')).toEqual([
      { type: 'measure', picks: [3] },
      { type: 'measure', picks: [3, LINE_1] },
    ]);
    expect(batches(effects)).toHaveLength(1);
  });

  it('ignores the candidates of picks it no longer has, and places nothing without candidates', () => {
    const { instance, effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      event('down', free(0, 5), point(3)),
      { type: 'candidates', picks: [LINE_1], candidates: LINE_CANDIDATES },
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
    expect(effects).toEqual([{ type: 'measure', picks: [MODEL.line] }]);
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

describe('SELECT_TOOL', () => {
  it('selects what was clicked and clears the selection on empty space', () => {
    const { effects } = run(SELECT_TOOL, [
      event('down', free(5, 0), { kind: 'curve', name: LINE_1, position: [5, 0, 0] }),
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
      event('down', free(10, 0), { kind: 'point', name: 2 }),
      event('move', free(11, 0)),
      event('move', free(20, 0)),
      event('up', free(20, 0)),
      event('move', free(30, 0)),
    ]);
    expect(effects.filter((effect) => effect.type === 'drag' || effect.type === 'endDrag')).toEqual([
      { type: 'drag', point: 2, target: [20, 0, 0] },
      { type: 'endDrag' },
    ]);
  });

  it('drags an entity from where it was grabbed and ends the drag on release', () => {
    const { effects } = run(SELECT_TOOL, [
      event('down', free(5, 0), { kind: 'curve', name: LINE_1, position: [5, 0, 0] }),
      event('move', free(5, 4)),
      event('up', free(5, 4)),
    ]);
    expect(effects.filter((effect) => effect.type !== 'select')).toEqual([
      { type: 'dragEntity', entity: LINE_1, grab: [5, 0, 0], target: [5, 4, 0] },
      { type: 'endDrag' },
    ]);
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
      ],
      modelContext(),
    );
    expect(effects).toEqual([
      { type: 'select', names: [MODEL.vertex], toggle: false },
      { type: 'select', names: [MODEL.face], toggle: false },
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
    expect(batch([...effects, ...released])).toEqual([{ type: 'setLabel', constraint: name(14), label: [4, -6] }]);
  });

  it('edits the value of a dimension on a double click on its label', () => {
    const { effects } = run(SELECT_TOOL, [event('doubleClick', free(5, 1), { kind: 'label', constraint: 14 })]);
    expect(effects).toEqual([
      {
        type: 'dimension',
        place: { kind: 'view', at: { x: 5, y: 1 } },
        draft: { target: { kind: 'existing', constraint: 14 }, unit: 'length', value: 10 },
      },
    ]);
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
        { name: derivation, kind: { type: 'offset', distance: -2 }, sources: [MODEL.face], construction: false },
      ],
    });
    const click = event('doubleClick', free(5, 0), { kind: 'curve', name: LINE_1, position: [5, 0, 0] });
    expect(run(SELECT_TOOL, [click], { construction: false, lookup: offset }).effects).toEqual([
      {
        type: 'dimension',
        place: OFFSET_PAGE,
        draft: { target: { kind: 'existingOffset', derivation }, unit: 'length', value: -2 },
      },
    ]);
    // A line of the user has no distance to edit.
    expect(run(SELECT_TOOL, [click]).effects).toEqual([]);
  });
});
