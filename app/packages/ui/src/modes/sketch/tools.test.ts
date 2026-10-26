import type { SketchAction, SketchPosition } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { ARC_TOOL, CIRCLE_TOOL, LINE_TOOL, POINT_TOOL, RECTANGLE_TOOL } from './drawing-tools';
import { DIMENSION_TOOL, SELECT_TOOL, TRIM_TOOL } from './editing-tools';
import { LINE_1, TEST_LOOKUP } from './sketch.fixture';
import type { SketchHit, Snap, SnapTarget } from './snap';
import { instantiate, type SketchTool, type ToolContext, type ToolEffect, type ToolEvent } from './tools';

/** A context whose tickets count from 1. */
function context(construction = false): ToolContext {
  let next = 1;
  return { ticket: () => ({ ticket: next++ }), construction, lookup: TEST_LOOKUP };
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

/** The actions of all effects. */
function actionsOf(effects: readonly ToolEffect[]): SketchAction[] {
  return effects.flatMap((effect) => (effect.type === 'actions' ? [...effect.actions] : []));
}

describe('LINE_TOOL', () => {
  it('draws a segment between two clicks with new points', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 3))]);
    expect(actionsOf(effects)).toEqual([
      { type: 'addPoint', ticket: { ticket: 1 }, position: [0, 0, 0] },
      { type: 'addPoint', ticket: { ticket: 2 }, position: [5, 3, 0] },
      {
        type: 'addEntity',
        ticket: { ticket: 3 },
        geometry: { type: 'line', start: { ticket: 1 }, end: { ticket: 2 } },
        construction: false,
      },
    ]);
  });

  it('continues the chain at the end of the last segment without creating it again', () => {
    const { effects } = run(LINE_TOOL, [
      event('down', free(0, 0)),
      event('down', free(5, 0)),
      event('down', free(5, 5)),
    ]);
    const actions = actionsOf(effects);
    expect(actions.filter((action) => action.type === 'addPoint')).toHaveLength(3);
    expect(actions.at(-1)).toMatchObject({ geometry: { type: 'line', start: { ticket: 2 } } });
  });

  it('constrains a segment drawn along the horizontal of its start', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(0, 0)), event('down', free(5, 0, 'horizontal'))]);
    expect(actionsOf(effects).at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'horizontalLine', line: { ticket: 3 } },
    });
  });

  it('reuses an existing point and ends the chain on it', () => {
    const { effects, instance } = run(LINE_TOOL, [
      event('down', free(0, 0)),
      event('down', snapped(10, 0, { kind: 'point', point: 2 })),
    ]);
    expect(actionsOf(effects).at(-1)).toMatchObject({ geometry: { type: 'line', end: { name: 2 } } });
    expect(instance.anchor()).toBeNull();
  });

  it('puts a point snapped onto a curve on the curve', () => {
    const { effects } = run(LINE_TOOL, [
      event('down', snapped(5, 0, { kind: 'curve', curve: LINE_1 })),
      event('down', free(5, 5)),
    ]);
    expect(actionsOf(effects)).toContainEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: { ticket: 1 }, curve: { name: LINE_1 } },
    });
  });

  it('ignores a second click at the start', () => {
    const { effects } = run(LINE_TOOL, [event('down', free(1, 1)), event('down', free(1, 1))]);
    expect(effects).toEqual([]);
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
    expect(actionsOf(effects).at(-1)).toMatchObject({ construction: true });
  });
});

describe('RECTANGLE_TOOL', () => {
  it('draws four lines with horizontal and vertical constraints', () => {
    const { effects } = run(RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 3))]);
    const actions = actionsOf(effects);
    expect(actions.filter((action) => action.type === 'addPoint').map((action) => action.position)).toEqual([
      [0, 0, 0],
      [4, 0, 0],
      [4, 3, 0],
      [0, 3, 0],
    ]);
    expect(actions.filter((action) => action.type === 'addEntity')).toHaveLength(4);
    const constraints = actions.flatMap((action) => (action.type === 'addConstraint' ? [action.constraint.type] : []));
    expect(constraints).toEqual(['horizontalLine', 'verticalLine', 'horizontalLine', 'verticalLine']);
  });

  it('draws nothing for corners on one horizontal', () => {
    expect(run(RECTANGLE_TOOL, [event('down', free(0, 0)), event('down', free(4, 0))]).effects).toEqual([]);
  });
});

describe('CIRCLE_TOOL', () => {
  it('draws a circle with the radius to the second click', () => {
    const { effects } = run(CIRCLE_TOOL, [event('down', free(1, 1)), event('down', free(4, 5))]);
    expect(actionsOf(effects).at(-1)).toMatchObject({ geometry: { type: 'circle', radius: 5 } });
  });

  it('puts a point it was snapped to on the circle', () => {
    const { effects } = run(CIRCLE_TOOL, [
      event('down', free(0, 0)),
      event('down', snapped(10, 0, { kind: 'point', point: 2 })),
    ]);
    expect(actionsOf(effects).at(-1)).toEqual({
      type: 'addConstraint',
      constraint: { type: 'pointOnCurve', point: { name: 2 }, curve: { ticket: 2 } },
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
    const actions = actionsOf(effects);
    const points = actions.flatMap((action) => (action.type === 'addPoint' ? [action.position] : []));
    const [, , end, mid] = points;
    expect(end?.[0]).toBeCloseTo(0);
    expect(end?.[1]).toBeCloseTo(10);
    expect(mid?.[0]).toBeCloseTo(10 * Math.SQRT1_2);
    expect(mid?.[1]).toBeCloseTo(10 * Math.SQRT1_2);
    expect(actions.at(-1)).toMatchObject({ geometry: { type: 'arc' } });
  });

  it('draws the other way round when the pointer sweeps clockwise', () => {
    const { effects } = run(ARC_TOOL, [
      event('down', free(0, 0)),
      event('down', free(10, 0)),
      event('move', free(7, -7)),
      event('down', free(0, -10)),
    ]);
    const mid = actionsOf(effects).flatMap((action) => (action.type === 'addPoint' ? [action.position] : []))[3];
    expect(mid?.[1]).toBeLessThan(0);
  });
});

describe('POINT_TOOL', () => {
  it('places a point entity on a new point', () => {
    const { effects } = run(POINT_TOOL, [event('down', free(2, 2))]);
    expect(actionsOf(effects)).toEqual([
      { type: 'addPoint', ticket: { ticket: 1 }, position: [2, 2, 0] },
      { type: 'addEntity', ticket: null, geometry: { type: 'point', point: { ticket: 1 } }, construction: false },
    ]);
  });
});

describe('TRIM_TOOL', () => {
  it('trims the entity under the pointer at the click', () => {
    const hit: SketchHit = { kind: 'curve', name: LINE_1, position: [3, 0, 0] };
    expect(actionsOf(run(TRIM_TOOL, [event('down', free(3, 0), hit)]).effects)).toEqual([
      { type: 'operation', op: { type: 'trim', entity: LINE_1, pick: [3, 0, 0] } },
    ]);
  });

  it('does nothing beside the entities', () => {
    expect(run(TRIM_TOOL, [event('down', free(3, 9))]).effects).toEqual([]);
  });
});

/** A hit on a point. */
function point(name: number): SketchHit {
  return { kind: 'point', name };
}

/** A hit on a curve. */
function curve(name: number): SketchHit {
  return { kind: 'curve', name, position: [0, 0, 0] };
}

describe('DIMENSION_TOOL', () => {
  it('dimensions the diameter of a circle at once', () => {
    const { effects } = run(DIMENSION_TOOL, [event('down', free(23, 0), curve(6))]);
    expect(effects).toMatchObject([
      { type: 'dimension', draft: { constraint: { type: 'diameter', circle: 6, value: 6 }, unit: 'length' } },
    ]);
  });

  it('dimensions the radius of an arc', () => {
    const { effects } = run(DIMENSION_TOOL, [event('down', free(32, 0), curve(8))]);
    expect(effects).toMatchObject([{ draft: { constraint: { type: 'radius', circle: 8, value: 2 } } }]);
  });

  it('dimensions the length of a line on a click beside it', () => {
    const { effects } = run(DIMENSION_TOOL, [event('down', free(5, 0), curve(LINE_1)), event('down', free(5, 2))]);
    expect(effects).toMatchObject([{ draft: { constraint: { type: 'pointPointDistance', a: 1, b: 2, value: 10 } } }]);
  });

  it('dimensions the distance of a point from a line', () => {
    const { effects } = run(DIMENSION_TOOL, [
      event('down', free(0, 5), point(3)),
      event('down', free(5, 0), curve(LINE_1)),
    ]);
    expect(effects).toMatchObject([
      { draft: { constraint: { type: 'pointLineDistance', point: 3, line: LINE_1, value: 5 } } },
    ]);
  });

  it('dimensions the distance of two parallel lines', () => {
    const { effects } = run(DIMENSION_TOOL, [
      event('down', free(5, 0), curve(LINE_1)),
      event('down', free(5, 5), curve(4)),
    ]);
    expect(effects).toMatchObject([{ draft: { constraint: { type: 'lineLineDistance', value: 5 } } }]);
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

  it('drags a pressed point once the pointer moved far enough', () => {
    const { effects } = run(SELECT_TOOL, [
      event('down', free(10, 0), { kind: 'point', name: 2 }),
      event('move', free(11, 0)),
      event('move', free(20, 0)),
      event('up', free(20, 0)),
      event('move', free(30, 0)),
    ]);
    expect(effects.filter((effect) => effect.type === 'drag')).toEqual([
      { type: 'drag', point: 2, target: [20, 0, 0] },
    ]);
  });

  it('edits a dimension on a double click on its label', () => {
    const { effects } = run(SELECT_TOOL, [event('doubleClick', free(5, 1), { kind: 'label', constraint: 14 })]);
    expect(effects).toMatchObject([
      { type: 'dimension', replaces: 14, draft: { constraint: { type: 'pointPointDistance', value: 10 } } },
    ]);
  });
});
