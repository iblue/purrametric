// A line perpendicular to a circle or an arc, as a user makes it: by selecting both, and by the direction that is
// offered from a point on the curve. Checked on the solved geometry the kernel reports: the line runs through the centre.
import type { Page } from '@playwright/test';

import { appUrl, choose, expect, settled, snapshot, test } from './fixtures';
import {
  addCircle,
  addLine,
  addToSelection,
  BLOCK,
  clickAt,
  clickWorld,
  constraintTypes,
  drawnKinds,
  expectAt,
  lines,
  measureView,
  openSketch,
  openSketchOnBlock,
  type Position,
  ROUND_BLOCK,
  SOLVED,
  worldToPage,
} from './sketch';

/** An arc of radius 25 whose ends, middle and `on`, another place on it, lie at whole coordinates. */
const ARC = { center: [10, 5], start: [-5, 25], through: [17, 29], on: [25, 25], end: [30, 20] } as const;

/** A circle around a place off the origin, so that a point on it at 3, 4, 5 is level with nothing. */
const CIRCLE = { center: [10, 5], radius: 15 } as const;

/** Adds the arc `ARC` as a batch, without any relation. */
async function addArc(page: Page): Promise<void> {
  await page.evaluate(async ({ start, through, end }) => {
    await window.purrametric?.actions.editSketch([
      { type: 'addPoint', position: [start[0], start[1], 0] },
      { type: 'addPoint', position: [end[0], end[1], 0] },
      {
        type: 'addShape',
        shape: {
          type: 'arcThrough',
          start: { type: 'created', op: 0, index: 0 },
          end: { type: 'created', op: 1, index: 0 },
          through: [through[0], through[1], 0],
        },
        construction: false,
      },
    ]);
  }, ARC);
  await settled(page);
}

/** The last line of the open sketch, as solved. */
async function lastLine(page: Page): Promise<readonly [start: Position, end: Position]> {
  const line = (await lines(page)).at(-1);
  if (!line) {
    throw new Error('a line was drawn');
  }
  return line;
}

/** How far a position lies off the straight line through a line, in mm. */
function off([start, end]: readonly [Position, Position], at: Position): number {
  const [dx, dy] = [end[0] - start[0], end[1] - start[1]];
  return Math.abs(dx * (at[1] - start[1]) - dy * (at[0] - start[0])) / Math.hypot(dx, dy);
}

test('a line from the end of an arc is made perpendicular to it by selecting both', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addArc(page);
  await choose(page, 'tool.line');
  await clickAt(page, toPage, ARC.start);
  // Neither along the arc nor across it.
  await clickAt(page, toPage, [-30, 32]);
  await page.keyboard.press('Escape');
  await choose(page, 'tool.select');
  expect(await drawnKinds(page)).toEqual(['arc', 'line']);
  expect(await constraintTypes(page)).toEqual([]);
  expect(off(await lastLine(page), ARC.center)).toBeGreaterThan(1);

  await addToSelection(page, toPage, [-17.5, 28.5]);
  await addToSelection(page, toPage, ARC.on);
  expect((await snapshot(page)).selection).toHaveLength(2);
  await choose(page, 'constraint.perpendicular');
  await expect.poll(() => constraintTypes(page)).toEqual(['perpendicular']);
  await settled(page);
  const { points, entities } = await page.evaluate(() => {
    const sketch = window.purrametric?.store.getState().sketch;
    return { points: sketch?.points ?? [], entities: sketch?.entities ?? [] };
  });
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  const at = (name: number | undefined): Position => {
    const position = points.find((point) => point.name === name)?.position;
    return position ? [position[0], position[1]] : [Number.NaN, Number.NaN];
  };
  const [center, start] = arc?.type === 'arc' ? [at(arc.center), at(arc.start)] : [];
  if (!center || !start) {
    throw new Error('the arc is there');
  }
  const line = await lastLine(page);
  expectAt(line[0], start);
  expect(off(line, center)).toBeLessThan(SOLVED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a line drawn from the end of an arc is offered the direction across it', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addArc(page);
  await choose(page, 'tool.line');
  await clickAt(page, toPage, ARC.end);
  // On along the radius, a pixel beside it.
  await clickAt(page, toPage, [42, 29], [1, -1]);
  expect(await constraintTypes(page)).toEqual(['perpendicular']);
  const line = await lastLine(page);
  expectAt(line[0], ARC.end);
  expect(off(line, ARC.center)).toBeLessThan(SOLVED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a line drawn from anywhere on a circle is offered the direction across it', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, CIRCLE.center, CIRCLE.radius);
  await choose(page, 'tool.line');
  // From a place at 3, 4, 5 on the circle, on along the radius.
  await clickAt(page, toPage, [19, 17]);
  await clickAt(page, toPage, [25, 25], [1, 1]);
  expect(await constraintTypes(page)).toEqual(['pointOnCurve', 'perpendicular']);
  expect(off(await lastLine(page), CIRCLE.center)).toBeLessThan(SOLVED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a line drawn to its foot on a circle stands across it', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, CIRCLE.center, CIRCLE.radius);
  await choose(page, 'tool.line');
  // The foot lies on the way to the centre, at 3, 4, 5.
  await clickAt(page, toPage, [31, -23]);
  await clickAt(page, toPage, [19, -7], [1, 1]);
  expect(await constraintTypes(page)).toEqual(['pointOnCurve', 'perpendicular']);
  expect(off(await lastLine(page), CIRCLE.center)).toBeLessThan(SOLVED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a line stands across a circular edge of the model, drawn from it or by selecting both', async ({
  page,
  kernel,
}) => {
  await openSketchOnBlock(page, appUrl(kernel), BLOCK.height, 'round');
  const { center, radius } = ROUND_BLOCK;
  // Places on the edge at 3, 4, 5, and beside it along the radius there.
  const at = (x: number, y: number, factor = 1) =>
    [center[0] + (x * radius * factor) / 5, center[1] + (y * radius * factor) / 5, BLOCK.height] as const;
  await choose(page, 'tool.line');
  await clickWorld(page, at(-3, -4));
  await clickWorld(page, at(-3, -4, 1.3), [1, 1]);
  await page.keyboard.press('Escape');
  await choose(page, 'tool.select');
  expect(await constraintTypes(page)).toEqual(['pointOnCurve', 'perpendicular']);
  expect(off(await lastLine(page), center)).toBeLessThan(SOLVED);

  // Another line, beside the block, which runs past the axis.
  await addLine(page, [36, 10], [52, 14]);
  const line = await worldToPage(page, [44, 12, BLOCK.height]);
  const edge = await worldToPage(page, at(3, 4));
  await addToSelection(page, () => line, [44, 12]);
  await addToSelection(page, () => edge, [at(3, 4)[0], at(3, 4)[1]]);
  expect((await snapshot(page)).selection).toHaveLength(2);
  await choose(page, 'constraint.perpendicular');
  await expect.poll(() => constraintTypes(page)).toEqual(['pointOnCurve', 'perpendicular', 'perpendicular']);
  await settled(page);
  expect(off(await lastLine(page), center)).toBeLessThan(SOLVED);
  expect((await snapshot(page)).notices).toEqual([]);
});
