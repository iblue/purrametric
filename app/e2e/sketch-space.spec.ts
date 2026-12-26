// A 3D sketch as a user meets it: what the pointer takes hold of goes where the pointer goes, from every side and on
// every work plane, and what is drawn links to the middles and the centres of the model. Checked against what the
// kernel reported: the curves of the open sketch, projected onto the screen as the view shows them.
import type { Page } from '@playwright/test';

import { appUrl, choose, expect, settled, snapshot, test, viewShown } from './fixtures';
import {
  BLOCK,
  clickWorld,
  enter,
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

/** How near a place of the solved sketch is to where it is expected, in digits after the point. */
const DIGITS = 5;

/** How near two places are to each other that are rounded to `DIGITS` themselves: one digit less. */
const COMPARED_DIGITS = DIGITS - 1;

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

test('an arc through three points of a 3D sketch lies on the work plane through its ends', async ({ page, kernel }) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  await choose(page, 'tool.threePointArc');
  // Along the front Edge of the top of the block, and out at that height.
  await clickWorld(page, [BLOCK.x, -BLOCK.y, BLOCK.height]);
  await clickWorld(page, [-BLOCK.x, -BLOCK.y, BLOCK.height]);
  await clickWorld(page, [0, -BLOCK.y - 15, BLOCK.height]);
  const arc = await page.evaluate(() => {
    const sketch = window.purrametric?.store.getState().sketch;
    const entity = sketch?.entities.findLast(({ geometry }) => geometry.type === 'arc');
    return entity?.geometry.type === 'arc'
      ? sketch?.points.find(({ name }) => entity.geometry.type === 'arc' && name === entity.geometry.mid)?.position
      : null;
  });
  expect(arc?.[2]).toBeCloseTo(BLOCK.height, DIGITS);
  expect(Math.abs((arc?.[1] ?? 0) + BLOCK.y + 15)).toBeLessThan(1);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a point of a 3D sketch changes its height only where the drag sets out along z', async ({ page, kernel }) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  // Beside the block, so that the pointer meets no edge of it.
  const [x, y, z]: WorldPoint = [-70, -60, 5];
  const [point] = await draw(page, [pointAt([x, y, z])]);
  if (point === undefined) {
    throw new Error('the point was drawn');
  }
  const pointerTo = async (place: WorldPoint) => movePointer(page, await worldToPage(page, place));

  // On the work plane first, then across the axis z through where the drag began: seen there, but 30 mm above it.
  await pointerTo([x, y, z]);
  await page.mouse.down();
  await pointerTo([x - 25, y + 10, z]);
  await pointerTo([x, y, z + 30]);
  expect((await positionOf(page, point))[2]).toBeCloseTo(z, DIGITS);
  await pointerTo([x + 25, y + 10, z]);
  expect((await positionOf(page, point))[2]).toBeCloseTo(z, DIGITS);
  await pointerTo([x, y, z]);
  await page.mouse.up();
  await settled(page);

  // Up along z: let go there, it keeps the height, and the next drag goes on the plane at that height.
  const [fromX, fromY, fromZ] = await positionOf(page, point);
  await pointerTo([fromX, fromY, fromZ]);
  await page.mouse.down();
  await pointerTo([fromX, fromY, fromZ + 30]);
  await page.mouse.up();
  await settled(page);
  const up = await positionOf(page, point);
  expect(up[0]).toBeCloseTo(fromX, DIGITS);
  expect(up[1]).toBeCloseTo(fromY, DIGITS);
  expect(Math.abs(up[2] - fromZ - 30)).toBeLessThan(1);
  await pointerTo(up);
  await page.mouse.down();
  await pointerTo([fromX - 25, fromY + 10, up[2]]);
  await page.mouse.up();
  await settled(page);
  const aside = await positionOf(page, point);
  expect(Math.hypot(aside[0] - fromX + 25, aside[1] - fromY - 10)).toBeLessThan(1);
  expect(aside[2]).toBeCloseTo(up[2], DIGITS);
  expect((await snapshot(page)).notices).toEqual([]);
});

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

/** The entities of the open sketch of the kind `type`, by name in the order they were made. */
async function entitiesOf(page: Page, type: 'line' | 'arc'): Promise<readonly number[]> {
  return page.evaluate((kind) => {
    const entities = window.purrametric?.store.getState().sketch?.entities ?? [];
    return entities.filter(({ geometry }) => geometry.type === kind).map(({ name }) => name);
  }, type);
}

/** A coordinate rounded to `DIGITS`; the 0 makes a negative zero a positive one. */
function rounded(value: number): number {
  return Number(value.toFixed(DIGITS)) + 0;
}

/**
 * Where the lines of the open sketch start, preview or not, but for construction geometry: rounded to `DIGITS`, in the
 * order of y, then of the distance from z = 0, then of x.
 */
async function startsOfLines(page: Page): Promise<readonly WorldPoint[]> {
  const starts = await page.evaluate(() => {
    const sketch = window.purrametric?.store.getState().sketch;
    return (sketch?.entities ?? []).flatMap(({ geometry, construction }) => {
      const start = geometry.type === 'line' && !construction ? geometry.start : null;
      const at = sketch?.points.find(({ name }) => name === start)?.position;
      return at ? [[at[0], at[1], at[2]] as const] : [];
    });
  });
  return starts
    .map(([x, y, z]): WorldPoint => [rounded(x), rounded(y), rounded(z)])
    .toSorted(([ax, ay, az], [bx, by, bz]) => ay - by || Math.abs(az) - Math.abs(bz) || ax - bx);
}

/** The arc of an arc of the open sketch, in radians: twice the angle from its start to its middle about its centre. */
async function sweepOf(page: Page, arc: number): Promise<number> {
  return page.evaluate((name) => {
    const sketch = window.purrametric?.store.getState().sketch;
    const geometry = sketch?.entities.find((entity) => entity.name === name)?.geometry;
    if (geometry?.type !== 'arc') {
      throw new Error('it is an arc');
    }
    const at = (point: number) => sketch?.points.find((candidate) => candidate.name === point)?.position ?? [0, 0, 0];
    const [cx, cy, cz] = at(geometry.center);
    const [a, b] = [geometry.start, geometry.mid].map((point) => {
      const [x, y, z] = at(point);
      return [x - cx, y - cy, z - cz] as const;
    });
    if (!a || !b) {
      throw new Error('an arc has a start and a middle');
    }
    const cosine = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (Math.hypot(...a) * Math.hypot(...b));
    return 2 * Math.acos(Math.min(1, Math.max(-1, cosine)));
  }, arc);
}

test('arcs of a 3D sketch are drawn through three places, around a centre and on from a line', async ({
  page,
  kernel,
}) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  await choose(page, 'tool.threePointArc');
  // What is clicked is seen where the pointer is, whatever plane it lies on.
  const clicks: readonly WorldPoint[] = [
    [-30, -60, 0],
    [30, -60, 0],
    [5, -60, 25],
  ];
  for (const place of clicks) {
    // oxlint-disable-next-line no-await-in-loop
    await clickWorld(page, place);
  }
  const [through] = await entitiesOf(page, 'arc');
  if (through === undefined) {
    throw new Error('the arc was drawn');
  }
  for (const place of clicks) {
    // oxlint-disable-next-line no-await-in-loop
    expect(await wayToCurve(page, through, await worldToPage(page, place))).toBeLessThan(UNDER_POINTER_PX);
  }

  // Around a centre on the plane x = 60, which Tab chooses: along y first, then up along z, a quarter.
  await choose(page, 'tool.arc');
  await page.keyboard.press('Tab');
  await clickWorld(page, [60, 0, 10]);
  const middle = await worldToPage(page, [60, 0, 10]);
  await page.keyboard.down('Control');
  await clickWorld(page, [60, 20, 10]);
  await clickWorld(page, [60, 0, 30]);
  await page.keyboard.up('Control');
  const around = (await entitiesOf(page, 'arc')).at(-1);
  if (around === undefined || around === through) {
    throw new Error('the second arc was drawn');
  }
  expect(Math.abs((await sweepOf(page, around)) - Math.PI / 2)).toBeLessThan(0.05);
  expect(await wayToCurve(page, around, middle), 'its centre is off it').toBeGreaterThan(10 * UNDER_POINTER_PX);

  // On from the end of a line, along the line.
  await page.keyboard.press('Escape');
  await page.keyboard.press('Escape');
  await draw(page, [
    pointAt([-60, 0, 0]),
    pointAt([-60, 20, 20]),
    { type: 'addEntity', geometry: { type: 'line', start: created(0), end: created(1) }, construction: false },
  ]);
  await choose(page, 'tool.tangentArc');
  await clickWorld(page, [-60, 20, 20]);
  await clickWorld(page, [-60, 50, 0]);
  expect(await entitiesOf(page, 'arc')).toHaveLength(3);
  const tangents = await page.evaluate(
    () =>
      window.purrametric?.store.getState().sketch?.constraints.filter(({ constraint }) => constraint.type === 'tangent')
        .length,
  );
  expect(tangents).toBe(1);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('curves of a 3D sketch are trimmed, split and extended at what meets them in space', async ({ page, kernel }) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  const line = (start: number): Ops[number] => ({
    type: 'addEntity',
    geometry: { type: 'line', start: created(start), end: created(start + 1) },
    construction: false,
  });
  // Half a circle about (0, −60, 0) of radius 30 in the plane y = −60; a line that meets it at 90 degrees; one that
  // ends 10 mm before the first.
  await draw(page, [
    pointAt([0, -60, 0]),
    pointAt([30, -60, 0]),
    pointAt([0, -60, 30]),
    pointAt([-30, -60, 0]),
    {
      type: 'addEntity',
      geometry: { type: 'arc', center: created(0), start: created(1), mid: created(2), end: created(3) },
      construction: false,
    },
    pointAt([0, -80, 30]),
    pointAt([0, -30, 30]),
    line(5),
    pointAt([-40, -40, 30]),
    pointAt([-10, -40, 30]),
    line(8),
  ]);
  await choose(page, 'tool.trim');
  await clickWorld(page, [-30 * Math.SQRT1_2, -60, 30 * Math.SQRT1_2]);
  const [arc, ...others] = await entitiesOf(page, 'arc');
  if (arc === undefined) {
    throw new Error('a piece of the arc is left');
  }
  expect(others).toEqual([]);
  expect(Math.abs((await sweepOf(page, arc)) - Math.PI / 2)).toBeLessThan(SOLVED);

  await choose(page, 'tool.split');
  await clickWorld(page, [30 * Math.SQRT1_2, -60, 30 * Math.SQRT1_2]);
  expect(await entitiesOf(page, 'arc')).toHaveLength(2);

  await choose(page, 'tool.extend');
  await clickWorld(page, [-15, -40, 30]);
  await clickWorld(page, [0, -45, 30]);
  const ends = await page.evaluate(() => {
    const points = window.purrametric?.store.getState().sketch?.points ?? [];
    return points.map(({ position: [x, y, z] }) => [x, y, z] as const);
  });
  const met = ends.some(([x, y, z]) => Math.hypot(x, y + 40, z - 30) < SOLVED);
  expect(met, 'the line ends on the one it was extended to').toBe(true);
  expect((await snapshot(page)).notices).toEqual([]);
});

/** Where the lines of the open sketch that are no construction start, in cylinder coordinates about the edge picked. */
async function ringAboutEdge(page: Page) {
  return (await startsOfLines(page)).map((at) => {
    const [x, y] = [at[0] - BLOCK.x, at[1] + BLOCK.y];
    return { at, radius: Math.hypot(x, y), angle: Math.atan2(y, x), height: at[2] };
  });
}

test('a pattern repeats a curve of a 3D sketch along x and up an edge of the block', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  await draw(page, [
    pointAt([40, -40, 0]),
    pointAt([48, -48, 6]),
    { type: 'addEntity', geometry: { type: 'line', start: created(0), end: created(1) }, construction: false },
  ]);
  await choose(page, 'tool.linearPattern');
  await clickWorld(page, [44, -44, 3]);
  await expect
    .poll(() => startsOfLines(page))
    .toEqual([
      [40, -40, 0],
      [50, -40, 0],
    ]);

  // Up along an edge of the block that stands on Top, and in a second direction along y.
  await page.getByRole('listbox', { name: 'Direction', exact: true }).click();
  await clickWorld(page, [BLOCK.x, -BLOCK.y, 7]);
  await enter(page, 'Distance', 12);
  await enter(page, 'Instances', 3);
  await page.getByRole('checkbox', { name: 'Second direction', exact: true }).check();
  await enter(page, 'Distance', 15, 1);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('preview.png') });
  const every = (await startsOfLines(page)).map(([x, y, z]) => [x, y, Math.abs(z)]);
  expect(every).toEqual([-40, -25].flatMap((y) => [0, 12, 24].map((z) => [40, y, z])));

  // The marker of an instance stands where the instance is: a click leaves it out.
  const markers = await page.evaluate(
    () =>
      window.purrametric?.store
        .getState()
        .sketch?.patterns.flatMap(({ instances }) => instances.map(({ position: [x, y, z] }) => [x, y, z] as const)) ??
      [],
  );
  const last = markers.at(-1);
  if (!last) {
    throw new Error('the page shows the instances');
  }
  await clickWorld(page, last);
  await expect.poll(async () => (await startsOfLines(page)).length).toBe(5);
  await page.locator('.pm-ok').click();
  await settled(page);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('made.png') });
  expect(await startsOfLines(page)).toHaveLength(5);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a circular pattern of a 3D sketch turns about an edge of the block, by an angle, and follows a drag', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  await draw(page, [
    pointAt([40, -40, 0]),
    pointAt([48, -48, 6]),
    { type: 'addEntity', geometry: { type: 'line', start: created(0), end: created(1) }, construction: false },
  ]);
  await choose(page, 'tool.circularPattern');
  await clickWorld(page, [44, -44, 3]);
  // No line stands out as the axis: until one is picked there is nothing to make.
  expect(await startsOfLines(page)).toEqual([[40, -40, 0]]);
  await expect(page.locator('.pm-ok')).toBeDisabled();
  await page.getByRole('listbox', { name: 'Axis', exact: true }).click();
  await clickWorld(page, [BLOCK.x, -BLOCK.y, 7]);
  // A full turn: from (10, −20) beside the edge through a quarter each.
  await expect
    .poll(async () => (await startsOfLines(page)).map((at) => at.join()).toSorted())
    .toEqual(
      [
        [40, -40, 0],
        [50, -10, 0],
        [20, 0, 0],
        [10, -30, 0],
      ]
        .map((at) => at.join())
        .toSorted(),
    );
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('full-turn.png') });

  // Three of them, 40° from each to the next.
  await page.getByRole('combobox', { name: 'Spacing', exact: true }).selectOption({ label: 'To the next' });
  await enter(page, 'Angle', 40);
  await enter(page, 'Instances', 3);
  await page.locator('.pm-ok').click();
  await settled(page);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('angle.png') });
  expect((await snapshot(page)).notices).toEqual([]);
  const ring = await ringAboutEdge(page);
  expect(ring).toHaveLength(3);
  for (const { radius, height } of ring) {
    expect(radius).toBeCloseTo(Math.hypot(10, 20), COMPARED_DIGITS);
    expect(height).toBeCloseTo(0, DIGITS);
  }

  // What the pointer takes of the third one goes with it, the others follow, the axis and the angle stay.
  await choose(page, 'tool.select');
  const [seed, , third] = ring;
  if (!seed || !third) {
    throw new Error('the ring has three instances');
  }
  const from = await worldToPage(page, third.at);
  await page.mouse.move(from.x, from.y, { steps: 5 });
  await page.mouse.down();
  await movePointer(page, { x: from.x + 40, y: from.y + 25 });
  await page.mouse.up();
  await settled(page);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('dragged.png') });
  const dragged = await ringAboutEdge(page);
  expect(dragged).toHaveLength(3);
  const [first, second, last] = dragged;
  if (!first || !second || !last) {
    throw new Error('the ring still has three instances');
  }
  const held = await worldToPage(page, last.at);
  expect(Math.hypot(held.x - from.x - 40, held.y - from.y - 25)).toBeLessThan(UNDER_POINTER_PX);
  for (const [one, next] of [
    [first, second],
    [second, last],
  ] as const) {
    expect(next.radius).toBeCloseTo(one.radius, COMPARED_DIGITS);
    expect(next.height).toBeCloseTo(one.height, COMPARED_DIGITS);
    const turned = (next.angle - one.angle + 2 * Math.PI) % (2 * Math.PI);
    expect(Math.min(turned, 2 * Math.PI - turned)).toBeCloseTo((40 / 180) * Math.PI, COMPARED_DIGITS);
  }
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await settled(page);
  expect(await ringAboutEdge(page)).toEqual(ring);

  // Dissolved, every line is one of its own where it is, and the step is gone.
  const lines = await startsOfLines(page);
  await clickWorld(page, third.at);
  await page.getByRole('button', { name: /^Dissolve the pattern/ }).click();
  await settled(page);
  expect(await startsOfLines(page)).toEqual(lines);
  expect(
    await page.evaluate(() => {
      const sketch = window.purrametric?.store.getState().sketch;
      return {
        patterns: sketch?.patterns.length,
        instances: sketch?.entities.filter(({ instance }) => instance !== null).length,
        arcs: sketch?.entities.filter(({ geometry }) => geometry.type === 'arc').length,
      };
    }),
  ).toEqual({ patterns: 0, instances: 0, arcs: 0 });
  expect((await snapshot(page)).notices).toEqual([]);
});
