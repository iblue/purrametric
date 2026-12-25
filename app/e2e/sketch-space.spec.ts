// A 3D sketch as a user meets it: what the pointer takes hold of goes where the pointer goes, from every side and on
// every work plane, and what is drawn links to the middles and the centres of the model. Checked against what the
// kernel reported: the curves of the open sketch, projected onto the screen as the view shows them.
import type { Page } from '@playwright/test';

import { appUrl, choose, expect, settled, snapshot, test } from './fixtures';
import {
  BLOCK,
  clickWorld,
  openSketchOnBlock,
  ROUND_BLOCK,
  SOLVED,
  turnView,
  type WorldPoint,
  worldToPage,
} from './sketch';

/** A way of the pointer on the screen, in pixels. */
interface Way {
  readonly x: number;
  readonly y: number;
}

/** How far from the pointer what it holds may be seen, in pixels: less than the width of a drawn curve. */
const UNDER_POINTER_PX = 1;

/** The ways the pointer takes what it holds along: no axis of the frame runs along one of them on the screen. */
const WAYS: readonly Way[] = [
  { x: 47, y: -31 },
  { x: -38, y: -44 },
];

/** What a test asks the kernel to draw in the open sketch. */
type Ops = Parameters<NonNullable<Window['purrametric']>['actions']['editSketch']>[0];

/** Draws in the open sketch and returns the names the last operation created. */
async function draw(page: Page, ops: Ops): Promise<readonly number[]> {
  const names = await page.evaluate(async (batch) => {
    await window.purrametric?.actions.editSketch(batch);
    return window.purrametric?.store.getState().sketch?.created.at(-1) ?? [];
  }, ops);
  await settled(page);
  expect((await snapshot(page)).notices).toEqual([]);
  return names;
}

/** The operation that puts a point into the sketch. */
function pointAt(position: WorldPoint): Ops[number] {
  return { type: 'addPoint', position: [...position] };
}

/** The first object the operation `op` of the batch creates. */
function created(op: number) {
  return { type: 'created', op, index: 0 } as const;
}

/** The way from a place of the page to the drawn curve `entity` of the open sketch, in pixels, by its segments. */
async function wayToCurve(page: Page, entity: number, at: Way): Promise<number> {
  const curve = await page.evaluate((name) => {
    const [viewer, sketch] = [window.purrametricViewer, window.purrametric?.store.getState().sketch];
    const polylines = sketch?.entities.find((candidate) => candidate.name === name)?.polylines ?? [];
    return polylines.map((polyline) =>
      Array.from({ length: polyline.length / 3 }, (_, i) =>
        viewer?.project([polyline[3 * i] ?? 0, polyline[3 * i + 1] ?? 0, polyline[3 * i + 2] ?? 0]),
      ).filter((point) => point !== undefined && point !== null),
    );
  }, entity);
  const box = await page.locator('section.viewport canvas').first().boundingBox();
  if (!box) {
    throw new Error('the 3D view has a canvas');
  }
  const [px, py] = [at.x - box.x, at.y - box.y];
  const ways = curve.flatMap((points) =>
    points.slice(1).map((to, i) => {
      const from = points[i] ?? to;
      const [dx, dy] = [to.x - from.x, to.y - from.y];
      const squared = dx * dx + dy * dy;
      const s = squared === 0 ? 0 : Math.min(1, Math.max(0, ((px - from.x) * dx + (py - from.y) * dy) / squared));
      return Math.hypot(from.x + s * dx - px, from.y + s * dy - py);
    }),
  );
  return Math.min(...ways);
}

/** Moves the pointer to a place of the page as a hand does, and waits until the page shows what the kernel answered. */
async function movePointer(page: Page, to: Way): Promise<void> {
  await page.mouse.move(to.x, to.y, { steps: 5 });
  await settled(page);
}

/** The position of a point of the open sketch. */
async function positionOf(page: Page, point: number): Promise<WorldPoint> {
  const position = await page.evaluate((name) => {
    const at = window.purrametric?.store.getState().sketch?.points.find((candidate) => candidate.name === name);
    return at ? ([...at.position] as [number, number, number]) : null;
  }, point);
  if (!position) {
    throw new Error('the sketch has the point');
  }
  return position;
}

/** The kinds of curves a drag takes hold of, each drawn beside the block and grabbed at a place on it. */
const CURVES: readonly { readonly kind: string; readonly ops: Ops; readonly grab: WorldPoint }[] = [
  {
    kind: 'a line',
    ops: [
      pointAt([-20, -60, 10]),
      pointAt([20, -40, 30]),
      {
        type: 'addEntity',
        geometry: { type: 'line', start: created(0), end: created(1) },
        construction: false,
      },
    ],
    grab: [-10, -55, 15],
  },
  {
    kind: 'a spline',
    ops: [
      pointAt([-30, -60, 0]),
      pointAt([-10, -50, 25]),
      pointAt([10, -65, 10]),
      pointAt([30, -45, 30]),
      {
        type: 'addEntity',
        geometry: {
          type: 'interpolatingSpline',
          points: [created(0), created(1), created(2), created(3)],
          ends: { type: 'open', start: null, end: null },
          nodes: null,
        },
        construction: false,
      },
    ],
    grab: [-10, -50, 25],
  },
  {
    // Half a circle about (0, −55, 15) of radius 10 in the plane y = −55.
    kind: 'an arc',
    ops: [
      pointAt([0, -55, 15]),
      pointAt([10, -55, 15]),
      pointAt([0, -55, 25]),
      pointAt([-10, -55, 15]),
      {
        type: 'addEntity',
        geometry: { type: 'arc', center: created(0), start: created(1), mid: created(2), end: created(3) },
        construction: false,
      },
    ],
    grab: [-6, -55, 23],
  },
];

for (const { kind, ops, grab } of CURVES) {
  test(`${kind} of a 3D sketch stays under the pointer that drags it, on every work plane`, async ({
    page,
    kernel,
  }) => {
    await openSketchOnBlock(page, appUrl(kernel), 'in space');
    await turnView(page, 70, -60);
    const [curve] = await draw(page, ops);
    if (curve === undefined) {
      throw new Error('the curve was drawn');
    }
    const at = await worldToPage(page, grab);
    await movePointer(page, at);
    expect(await wayToCurve(page, curve, at), 'the pointer is on the curve').toBeLessThan(UNDER_POINTER_PX);
    await page.mouse.down();
    // Held, it takes a position as it is: an axis through the place grabbed would draw it onto itself.
    await page.keyboard.down('Control');
    // The pointer goes on through the three work planes and back to the first, the button held.
    const drag = async (from: Way, way: Way): Promise<Way> => {
      const to = { x: from.x + way.x, y: from.y + way.y };
      await movePointer(page, to);
      expect(await wayToCurve(page, curve, to), 'the curve is under the pointer').toBeLessThan(UNDER_POINTER_PX);
      await page.keyboard.press('Tab');
      await settled(page);
      return to;
    };
    const to = await [...WAYS, ...WAYS].reduce(async (from, way) => drag(await from, way), Promise.resolve<Way>(at));
    await page.mouse.up();
    await page.keyboard.up('Control');
    await settled(page);
    expect(await wayToCurve(page, curve, to), 'the curve stays where it was let go').toBeLessThan(UNDER_POINTER_PX);
    expect((await snapshot(page)).notices).toEqual([]);
  });
}

test('a rounded corner of a 3D sketch moves as a whole and keeps its radius', async ({ page, kernel }) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  const line = (start: number, end: number): Ops[number] => ({
    type: 'addEntity',
    geometry: { type: 'line', start: created(start), end: created(end) },
    construction: false,
  });
  await draw(page, [
    pointAt([-30, -60, 0]),
    pointAt([0, -60, 30]),
    pointAt([30, -40, 0]),
    line(0, 1),
    line(1, 2),
    { type: 'fillet', corner: created(1), radius: 8 },
  ]);
  const arcOf = () =>
    page.evaluate(() => {
      const sketch = window.purrametric?.store.getState().sketch;
      const at = (name: number) => sketch?.points.find((point) => point.name === name)?.position ?? [0, 0, 0];
      const arc = sketch?.entities.find(({ geometry }) => geometry.type === 'arc');
      if (arc?.geometry.type !== 'arc') {
        throw new Error('the corner is rounded');
      }
      const [center, mid] = [at(arc.geometry.center), at(arc.geometry.mid)];
      const [cx, cy, cz] = center;
      const [mx, my, mz] = mid;
      return { name: arc.name, mid: [mx, my, mz] as const, radius: Math.hypot(mx - cx, my - cy, mz - cz) };
    });
  const before = await arcOf();
  const at = await worldToPage(page, before.mid);
  await movePointer(page, at);
  await page.mouse.down();
  await page.keyboard.down('Control');
  const to = { x: at.x + 40, y: at.y - 35 };
  await movePointer(page, to);
  const after = await arcOf();
  expect(Math.abs(after.radius - before.radius)).toBeLessThan(SOLVED);
  expect(await wayToCurve(page, after.name, to)).toBeLessThan(UNDER_POINTER_PX);
  await page.mouse.up();
  await page.keyboard.up('Control');
  await settled(page);
});

/** The objects of the model a line of a 3D sketch begins on: a block, the kind of the point, and where that is. */
const LINKED: readonly { readonly what: string; readonly shape: 'box' | 'round'; readonly place: WorldPoint }[] = [
  {
    what: 'the centre of a round edge',
    shape: 'round',
    place: [ROUND_BLOCK.center[0], ROUND_BLOCK.center[1], BLOCK.height],
  },
  { what: 'the middle of a straight edge', shape: 'box', place: [BLOCK.x, 0, BLOCK.height] },
];

for (const { what, shape, place } of LINKED) {
  test(`a line of a 3D sketch links to ${what} of the model`, async ({ page, kernel }) => {
    await openSketchOnBlock(page, appUrl(kernel), 'in space', shape);
    await turnView(page, 70, -60);
    await choose(page, 'tool.line');
    await clickWorld(page, place, [2, 1]);
    await clickWorld(page, [BLOCK.x + 30, -30, BLOCK.height + 20]);
    const { start, links } = await page.evaluate(() => {
      const sketch = window.purrametric?.store.getState().sketch;
      const line = sketch?.entities.findLast(({ geometry }) => geometry.type === 'line');
      if (line?.geometry.type !== 'line') {
        throw new Error('the line was drawn');
      }
      return { start: line.geometry.start, links: sketch?.derivations.length };
    });
    const at = await positionOf(page, start);
    expect(Math.hypot(at[0] - place[0], at[1] - place[1], at[2] - place[2])).toBeLessThan(SOLVED);
    expect(links, 'the sketch took the edge').toBe(1);
    expect((await snapshot(page)).notices).toEqual([]);
  });
}
