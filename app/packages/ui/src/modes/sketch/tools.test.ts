import type { Op, SketchPosition } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { ARC_TOOL, CIRCLE_TOOL, LINE_TOOL, POINT_TOOL, RECTANGLE_TOOL } from './drawing-tools';
import { DIMENSION_TOOL, SELECT_TOOL, TRIM_TOOL } from './editing-tools';
import { LINE_1, TEST_LOOKUP } from './sketch.fixture';
import type { SketchHit, Snap, SnapTarget } from './snap';
import { instantiate, type SketchTool, type ToolContext, type ToolEffect, type ToolEvent } from './tools';

function context(construction = false): ToolContext {
  return { construction, lookup: TEST_LOOKUP };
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
});

describe('DIMENSION_TOOL', () => {
  it('dimensions the diameter of a circle at once', () => {
    const { effects } = run(DIMENSION_TOOL, [event('down', free(23, 0), curve(6))]);
    expect(effects).toMatchObject([
      {
        type: 'dimension',
        draft: { target: { kind: 'new', constraint: { type: 'diameter', circle: name(6) } }, unit: 'length', value: 6 },
      },
    ]);
  });

  it('dimensions the radius of an arc', () => {
    const { effects } = run(DIMENSION_TOOL, [event('down', free(32, 0), curve(8))]);
    expect(effects).toMatchObject([
      { draft: { target: { constraint: { type: 'radius', circle: name(8) } }, value: 2 } },
    ]);
  });

  it('dimensions the length of a line on a click beside it', () => {
    const { effects } = run(DIMENSION_TOOL, [event('down', free(5, 0), curve(LINE_1)), event('down', free(5, 2))]);
    expect(effects).toMatchObject([
      { draft: { target: { constraint: { type: 'pointPointDistance', a: name(1), b: name(2) } }, value: 10 } },
    ]);
  });

  it('dimensions the distance of a point from a line', () => {
    const { effects } = run(DIMENSION_TOOL, [
      event('down', free(0, 5), point(3)),
      event('down', free(5, 0), curve(LINE_1)),
    ]);
    expect(effects).toMatchObject([
      {
        draft: { target: { constraint: { type: 'pointLineDistance', point: name(3), line: name(LINE_1) } }, value: 5 },
      },
    ]);
  });

  it('dimensions the distance of two parallel lines', () => {
    const { effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      event('down', free(5, 5), curve(4)),
    ]);
    expect(effects).toMatchObject([{ draft: { target: { constraint: { type: 'lineLineDistance' } }, value: 5 } }]);
  });

  it('shows what it picked so far', () => {
    const { instance } = run(DIMENSION_TOOL, [event('down', free(0, 0), point(1))]);
    expect(instance.preview(null).picked).toEqual([1]);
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

  it('does not end a drag that never started', () => {
    const { effects } = run(SELECT_TOOL, [event('down', free(10, 0), point(2)), event('up', free(10, 0))]);
    expect(effects.some((effect) => effect.type === 'endDrag')).toBe(false);
  });

  it('edits the value of a dimension on a double click on its label', () => {
    const { effects } = run(SELECT_TOOL, [event('doubleClick', free(5, 1), { kind: 'label', constraint: 14 })]);
    expect(effects).toEqual([
      {
        type: 'dimension',
        at: { x: 5, y: 1 },
        draft: { target: { kind: 'existing', constraint: 14 }, unit: 'length', value: 10 },
      },
    ]);
  });
});
