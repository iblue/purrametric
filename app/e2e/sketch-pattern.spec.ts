// The patterns of the sketcher, as a user meets them: the page with the preview of the kernel at every change,
// instances skipped by their markers, one step of the history, the step as geometry with its dimension, an instance
// dragged and trimmed, the page of a pattern that exists, a chain that closes, the direction of an edge, and the
// pattern after the part was saved and opened. Checked against what the kernel reported (the sketch in the store),
// never against pixels.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';
import type { Op } from '@purrametric/store';

import {
  appUrl,
  choose,
  downloadPart,
  expect,
  fileCommand,
  openFile,
  settled,
  snapshot,
  test,
  viewShown,
} from './fixtures';
import {
  addCircle,
  addLine,
  addToSelection,
  BLOCK,
  clickAt,
  clickWorld,
  enter,
  field,
  lines,
  measureView,
  openSketch,
  openSketchOnBlock,
  type Position,
  ROUND_BLOCK,
  type ToPage,
} from './sketch';

/** How near a place of the solved sketch is to where it is expected, in digits after the point. */
const DIGITS = 5;

/**
 * What the open sketch has now, preview or not: the centres of its circles but those of construction geometry, from
 * left to right, rounded to `DIGITS`, and what else counts. A preview has no regions.
 */
async function content(page: Page) {
  return page.evaluate((digits) => {
    const sketch = window.purrametric?.store.getState().sketch;
    if (!sketch) {
      throw new Error('a sketch is open');
    }
    // The 0 makes a negative zero a positive one.
    const rounded = (value: number) => Number(value.toFixed(digits)) + 0;
    const at = (name: number) => sketch.points.find((point) => point.name === name)?.position ?? [0, 0, 0];
    const centers = sketch.entities
      .flatMap(({ geometry, construction }) =>
        geometry.type === 'circle' && !construction ? [at(geometry.center)] : [],
      )
      .map(([x, y]): [number, number] => [rounded(x), rounded(y)])
      .toSorted(([ax, ay], [bx, by]) => ax - bx || ay - by);
    return {
      centers,
      entities: sketch.entities.length,
      points: sketch.points.length,
      regions: sketch.regions.length,
      previewed: sketch.previewed.length,
      patterns: sketch.patterns.length,
      markers: sketch.patterns.flatMap(({ instances }) => instances.map(({ position }) => position)),
      skipped: sketch.patterns.flatMap(({ skipped }) => skipped.map(({ first, second }) => [first, second])),
    };
  }, DIGITS);
}

/** Expects the circles of the sketch at `places`, from left to right, once the kernel answered. */
async function expectCircles(page: Page, places: readonly Position[]): Promise<void> {
  await expect
    .poll(async () => (await content(page)).centers)
    .toEqual(places.map(([x, y]) => [Number(x.toFixed(DIGITS)), Number(y.toFixed(DIGITS))]));
}

/** The title of the section the page of a pattern begins with. */
const PAGE = 'What to pattern';

/** Chooses an option of the list `label` of the page. */
async function option(page: Page, label: string, chosen: string, at = 0): Promise<void> {
  await page.getByRole('combobox', { name: label, exact: true }).nth(at).selectOption({ label: chosen });
  await settled(page);
}

/** Selects the entity at `at` and opens the page of a new pattern of it. */
async function patternOf(
  page: Page,
  toPage: ToPage,
  at: Position,
  tool: 'linearPattern' | 'circularPattern' | 'curvePattern',
) {
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, at);
  await choose(page, `tool.${tool}`);
  await expect(page.getByText(PAGE)).toBeVisible();
  await settled(page);
}

/** Presses OK on the page and waits until it closed. */
async function ok(page: Page): Promise<void> {
  await page.locator('.pm-ok').click();
  await expect(page.getByText(PAGE)).toBeHidden();
  await settled(page);
}

test('a circle becomes a grid as previewed, an instance left out by its marker, in one step', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [-40, -20], 6);
  const before = await content(page);
  await patternOf(page, toPage, [-34, -20], 'linearPattern');

  // The page previews before the pointer moves; every number is previewed as it is typed.
  await expectCircles(page, [
    [-40, -20],
    [-30, -20],
  ]);
  await enter(page, 'Distance', 25);
  await enter(page, 'Instances', 4);
  await page.getByRole('checkbox', { name: 'Second direction', exact: true }).check();
  await enter(page, 'Distance', 30, 1);
  await expect.poll(async () => (await content(page)).centers).toHaveLength(8);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('preview.png') });

  // A click on the marker of an instance leaves it out, a second one brings it back.
  await clickAt(page, toPage, [10, 10]);
  await expect.poll(async () => (await content(page)).centers).toHaveLength(7);
  expect((await content(page)).skipped).toEqual([[3, 2]]);
  await clickAt(page, toPage, [10, 10]);
  await expect.poll(async () => (await content(page)).centers).toHaveLength(8);
  await clickAt(page, toPage, [10, 10]);
  await expect.poll(async () => (await content(page)).centers).toHaveLength(7);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('skipped.png') });

  const preview = await content(page);
  await ok(page);
  const made = await content(page);
  expect(made).toEqual({ ...preview, previewed: 0, regions: 7 });
  await expectCircles(page, [
    [-40, -20],
    [-40, 10],
    [-15, -20],
    [-15, 10],
    [10, -20],
    [35, -20],
    [35, 10],
  ]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('made.png') });

  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(() => content(page)).toEqual(before);
  await page.getByRole('button', { name: 'Redo', exact: true }).click();
  await expect.poll(() => content(page)).toEqual(made);

  // The seed is what is dragged with its instances, and an instance drags its seed along.
  await choose(page, 'tool.select');
  const [from, to] = [toPage([-15, -20]), toPage([-15, -35])];
  await page.mouse.move(from.x, from.y, { steps: 3 });
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 6 });
  await page.mouse.up();
  await settled(page);
  const dragged = (await content(page)).centers;
  expect(dragged).toHaveLength(7);
  expect(dragged[0]?.[1]).toBeLessThan(-30);
  expect(dragged[2]?.[1]).toBeCloseTo(dragged[0]?.[1] ?? 0, DIGITS);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a row is spread over its whole length, and its spacing is changed at the dimension of its step', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [-40, 0], 5);
  await patternOf(page, toPage, [-35, 0], 'linearPattern');
  await enter(page, 'Instances', 5);
  // The instances stay where they are while the page shows the length of the row instead of the step.
  await option(page, 'Spacing', 'To the last');
  await expect(field(page, 'Distance')).toHaveValue('40');
  await enter(page, 'Distance', 80);
  await ok(page);
  await expectCircles(page, [
    [-40, 0],
    [-20, 0],
    [0, 0],
    [20, 0],
    [40, 0],
  ]);
  // A double click on an instance opens the page of the pattern, with the number of the dimension of its step.
  await choose(page, 'tool.select');
  const on = toPage([20, 5]);
  await page.mouse.dblclick(on.x, on.y);
  await expect(page.getByText(PAGE)).toBeVisible();
  await expect(field(page, 'Distance')).toHaveValue('80');
  await expect(field(page, 'Instances')).toHaveValue('5');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('existing.png') });
  await enter(page, 'Instances', 3);
  await enter(page, 'Distance', 60);
  await expectCircles(page, [
    [-40, 0],
    [-10, 0],
    [20, 0],
  ]);
  // Cancel drops both, and so does Escape in the view, on the page a double click on the step opened, away from the
  // mark of its direction.
  await page.locator('.pm-cancel').click();
  await expect(page.getByText(PAGE)).toBeHidden();
  await expect.poll(async () => (await content(page)).centers).toHaveLength(5);
  const step = toPage([-30, 0]);
  await page.mouse.dblclick(step.x, step.y);
  await expect(page.getByText(PAGE)).toBeVisible();
  await enter(page, 'Instances', 4);
  await expect.poll(async () => (await content(page)).centers).toHaveLength(4);
  await clickAt(page, toPage, [-70, 40]);
  await page.keyboard.press('Escape');
  await expect(page.getByText(PAGE)).toBeHidden();
  await expect.poll(async () => (await content(page)).centers).toHaveLength(5);
  // The edit button on the page of a selection opens it as well: here that of an instance.
  await clickAt(page, toPage, [20, 5]);
  await page.getByRole('button', { name: 'Edit the pattern', exact: true }).click();
  await enter(page, 'Instances', 3);
  await enter(page, 'Distance', 60);
  await ok(page);
  await expectCircles(page, [
    [-40, 0],
    [-10, 0],
    [20, 0],
  ]);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a circle is spread about a point, over the full turn and by an angle', async ({ page, kernel }, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [40, 0], 6);
  await patternOf(page, toPage, [46, 0], 'circularPattern');
  await expectCircles(page, [
    [-40, 0],
    [0, -40],
    [0, 40],
    [40, 0],
  ]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('full-turn.png') });
  // Another centre by a click; the field of the centre takes it from the start.
  await addCenter(page, [10, 0]);
  await clickAt(page, toPage, [10, 0]);
  await expectCircles(page, [
    [-20, 0],
    [10, -30],
    [10, 30],
    [40, 0],
  ]);
  await option(page, 'Spacing', 'To the next');
  await expect(field(page, 'Angle')).toHaveValue('90');
  await enter(page, 'Angle', 60);
  await enter(page, 'Instances', 2);
  await expectCircles(page, [
    [25, 30 * Math.sin(Math.PI / 3)],
    [40, 0],
  ]);
  await page.getByRole('button', { name: 'Reverse direction', exact: true }).click();
  await expectCircles(page, [
    [25, -30 * Math.sin(Math.PI / 3)],
    [40, 0],
  ]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('angle.png') });
  await ok(page);
  expect((await content(page)).regions).toBe(2);
  expect((await snapshot(page)).notices).toEqual([]);
});

/** The place at an angle in degrees on the circle about the origin with the radius `radius`. */
function around(radius: number, degrees: number): Position {
  const angle = (degrees * Math.PI) / 180;
  return [radius * Math.cos(angle), radius * Math.sin(angle)];
}

/** What the operation `op` of an edit made. */
const made = (op: number) => ({ type: 'created' as const, op, index: 0 });

/** Adds the arc about the origin from the angle 0 over a quarter turn without the pointer. */
async function addQuarter(page: Page, radius: number): Promise<void> {
  const places: Position[] = [[0, 0], around(radius, 0), around(radius, 45), around(radius, 90)];
  const ops: Op[] = [
    ...places.map(([x, y]): Op => ({ type: 'addPoint', position: [x, y, 0] })),
    {
      type: 'addEntity',
      geometry: { type: 'arc', center: made(0), start: made(1), mid: made(2), end: made(3) },
      construction: false,
    },
  ];
  await page.evaluate(async (edit) => {
    await window.purrametric?.actions.editSketch(edit);
  }, ops);
  await settled(page);
}

test('a circle is spread along an arc, evenly and by a distance, turned with it and shifted', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // The circle is wide enough for a click on it to lie beyond the reach of its centre.
  const [radius, beside, size] = [40, 55, 10];
  await addQuarter(page, radius);
  await addCircle(page, [beside, 0], size);
  const before = await content(page);
  await patternOf(page, toPage, [beside + size, 0], 'curvePattern');
  // No curve is proposed: the box of the curve waits for the click.
  await expect(page.locator('.pm-ok')).toBeDisabled();
  await clickAt(page, toPage, around(radius, 20));
  await enter(page, 'Instances', 3);
  await expectCircles(page, [around(beside, 90), around(beside, 45), around(beside, 0)]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('along-an-arc.png') });

  // Shifted, the seed keeps its way from the start of the arc.
  await option(page, 'Orientation', 'As the original');
  const shifted = (degrees: number): Position => {
    const [x, y] = around(radius, degrees);
    return [x + beside - radius, y];
  };
  await expectCircles(page, [shifted(90), shifted(45), shifted(0)]);
  await option(page, 'Orientation', 'Turned with the curve');

  // A sixth of a half turn from one to the next, and from the other end of the arc clockwise.
  await option(page, 'Spacing', 'By a distance');
  await field(page, 'Distance').fill(`=${radius} * pi / 6`);
  await expectCircles(page, [around(beside, 60), around(beside, 30), around(beside, 0)]);
  await page.getByRole('checkbox', { name: 'From the end of the curve', exact: true }).check();
  await expectCircles(page, [around(beside, -60), around(beside, -30), around(beside, 0)]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('from-its-end.png') });
  const preview = await content(page);
  await ok(page);
  const pattern = await content(page);
  expect(pattern).toEqual({ ...preview, previewed: 0, regions: pattern.regions });

  // A click on an instance opens the page as it was left.
  const { x, y } = toPage([beside * 0.5 + size, -beside * Math.sin(Math.PI / 3)]);
  await choose(page, 'tool.select');
  await page.mouse.dblclick(x, y);
  await expect(page.getByText(PAGE)).toBeVisible();
  await expect(field(page, 'Instances')).toHaveValue('3');
  await expect(page.getByRole('checkbox', { name: 'From the end of the curve', exact: true })).toBeChecked();
  await enter(page, 'Instances', 2);
  await expectCircles(page, [around(beside, -30), around(beside, 0)]);
  await ok(page);
  const undo = page.getByRole('button', { name: 'Undo', exact: true });
  await undo.click();
  await expect.poll(() => content(page)).toEqual(pattern);
  await undo.click();
  await expect.poll(() => content(page)).toEqual(before);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('the curve of a pattern is trimmed at one of its instances, and only the instances move', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // The seed stands on the start of the line it goes along, so that every instance stands on that line.
  const [left, right, height] = [-45, 45, 15];
  await addLine(page, [left, 0], [right, 0]);
  await addLine(page, [left, 0], [left, height]);
  await patternOf(page, toPage, [left, height / 2], 'curvePattern');
  await clickAt(page, toPage, [0, 0]);
  await enter(page, 'Instances', 4);
  await ok(page);
  const drawn = async () =>
    (await lines(page))
      .map((line) => line.map((at) => at.map((value) => Number(value.toFixed(DIGITS)) + 0)))
      .toSorted(([[ax = 0] = [], [bx = 0] = []], [[cx = 0] = [], [dx = 0] = []]) => ax - cx || bx - dx);
  const upright = (x: number) => [
    [x, 0],
    [x, height],
  ];
  const along = (to: number) => [
    [left, 0],
    [to, 0],
  ];
  const whole = [upright(left), along(right), upright(-15), upright(15), upright(right)];
  await expect.poll(drawn).toEqual(whole);

  // Beyond the third instance: the line ends there, and the four instances share what is left of it.
  await choose(page, 'tool.trim');
  await clickAt(page, toPage, [30, 0]);
  await expect.poll(drawn).toEqual([upright(left), along(15), upright(-25), upright(-5), upright(15)]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('trimmed-curve.png') });
  expect((await snapshot(page)).notices).toEqual([]);
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(drawn).toEqual(whole);
});

/** Adds a point entity without the pointer, under an open page. */
async function addCenter(page: Page, [x, y]: Position): Promise<void> {
  await page.evaluate(
    async ([px, py]) => {
      await window.purrametric?.actions.editSketch([
        { type: 'addPoint', position: [px, py, 0] },
        {
          type: 'addEntity',
          geometry: { type: 'point', point: { type: 'created', op: 0, index: 0 } },
          construction: false,
        },
      ]);
    },
    [x, y] as const,
  );
  await settled(page);
}

test('an undo under the page takes what was picked away, and the page goes on', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [-40, 0], 5);
  await addCircle(page, [-40, 30], 5);
  await patternOf(page, toPage, [-35, 30], 'linearPattern');
  await expect.poll(async () => (await content(page)).centers).toHaveLength(3);
  await page
    .locator('section.viewport canvas')
    .first()
    .focus()
    .catch(() => undefined);
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expectCircles(page, [[-40, 0]]);
  await expect(page.getByText(PAGE)).toBeVisible();
  await expect(page.locator('.pm-ok')).toBeDisabled();
  // Its field takes the clicks once it is activated.
  await page.getByRole('listbox', { name: 'Entities', exact: true }).click();
  await clickAt(page, toPage, [-35, 0]);
  await expectCircles(page, [
    [-40, 0],
    [-30, 0],
  ]);
  await ok(page);
  expect((await content(page)).patterns).toBe(1);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('an instance is trimmed alone, deleted and brought back, saved and opened, and follows its seed', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [-40, 0], 8);
  // A line across the third circle, to trim it at.
  await page.evaluate(async () => {
    const ops: Op[] = [
      { type: 'addPoint', position: [20, -20, 0] },
      { type: 'addPoint', position: [20, 20, 0] },
      {
        type: 'addEntity',
        geometry: {
          type: 'line',
          start: { type: 'created', op: 0, index: 0 },
          end: { type: 'created', op: 1, index: 0 },
        },
        construction: false,
      },
    ];
    await window.purrametric?.actions.editSketch(ops);
  });
  await patternOf(page, toPage, [-32, 0], 'linearPattern');
  await enter(page, 'Distance', 30);
  await enter(page, 'Instances', 4);
  await ok(page);
  await choose(page, 'tool.trim');
  await clickAt(page, toPage, [28, 0]);
  const kinds = () =>
    page.evaluate(() =>
      (window.purrametric?.store.getState().sketch?.entities ?? []).map(({ geometry }) => geometry.type).toSorted(),
    );
  await expect.poll(kinds).toEqual(['arc', 'circle', 'circle', 'circle', 'line', 'line']);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('trimmed.png') });

  // An instance that is deleted is left out, and comes back by its marker on the page.
  await choose(page, 'tool.select');
  await clickAt(page, toPage, [-10, 8]);
  await page.keyboard.press('Delete');
  await expect.poll(async () => (await content(page)).skipped).toEqual([[2, 1]]);
  await addToSelection(page, toPage, [-32, 0]);
  await page.getByRole('button', { name: 'Edit the pattern', exact: true }).click();
  await expect(page.getByText(PAGE)).toBeVisible();
  await clickAt(page, toPage, [-10, 0]);
  await ok(page);
  await expect.poll(async () => (await content(page)).skipped).toEqual([]);

  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await fileCommand(page, 'Save');
  await page.getByRole('textbox', { name: 'Name', exact: true }).press('Enter');
  const file = testInfo.outputPath('pattern.purr');
  await downloadPart(page, file);
  await openFile(page, { name: 'pattern.purr', mimeType: 'application/json', buffer: await readFile(file) });
  await expect.poll(async () => (await snapshot(page)).features).toHaveLength(1);
  await page.getByRole('treeitem', { name: 'Sketch 1', exact: true }).dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await expect.poll(async () => (await snapshot(page)).notices).toEqual([]);
  const again = await measureView(page);
  expect(await kinds()).toEqual(['arc', 'circle', 'circle', 'circle', 'line', 'line']);
  // The seed takes another radius by its rim, below, where no mark of a relation lies on it; its instances follow, the
  // piece of the user on the third as well.
  await choose(page, 'tool.select');
  const [from, to] = [again([-40, -8]), again([-40, -12])];
  await page.mouse.move(from.x, from.y, { steps: 3 });
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 6 });
  await page.mouse.up();
  await settled(page);
  const radii = await page.evaluate(() =>
    (window.purrametric?.store.getState().sketch?.entities ?? []).flatMap(({ geometry }) =>
      geometry.type === 'circle' ? [geometry.radius] : [],
    ),
  );
  expect(radii).toHaveLength(3);
  for (const radius of radii) {
    expect(radius).toBeCloseTo(radii[0] ?? 0, DIGITS);
    expect(radius).toBeGreaterThan(10);
  }
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('opened.png') });
});

test('a pattern runs along an edge of a body', async ({ page, kernel }, testInfo) => {
  const { x, height } = BLOCK;
  await openSketchOnBlock(page, appUrl(kernel), height);
  await addCircle(page, [-15, -10], 3);
  await choose(page, 'tool.linearPattern');
  await expect(page.getByText(PAGE)).toBeVisible();
  // Without a selection the entities are clicked first, then the edge x = 30 is the direction.
  await clickWorld(page, [-12, -10, height]);
  await expect.poll(async () => (await content(page)).centers).toHaveLength(2);
  await page.getByRole('listbox', { name: 'Direction', exact: true }).click();
  await clickWorld(page, [x, 7, height], [1, 0]);
  await expect
    .poll(async () => (await content(page)).centers.map(([cx, cy]) => [Math.round(cx), Math.round(Math.abs(cy + 10))]))
    .toEqual([
      [-15, 0],
      [-15, 10],
    ]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('along-an-edge.png') });
  await ok(page);
  expect((await content(page)).patterns).toBe(1);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a pattern goes about the centre of a circular edge of a body', async ({ page, kernel }, testInfo) => {
  const { height } = BLOCK;
  const { center, radius } = ROUND_BLOCK;
  await openSketchOnBlock(page, appUrl(kernel), height, 'round');
  await addCircle(page, [center[0] + 12, 0], 3);
  await choose(page, 'tool.circularPattern');
  await expect(page.getByText(PAGE)).toBeVisible();
  await clickWorld(page, [center[0] + 15, 0, height]);
  // Four about the origin, until the edge is clicked for its centre.
  await expect.poll(async () => (await content(page)).centers).toHaveLength(4);
  await page.getByRole('listbox', { name: 'Centre', exact: true }).click();
  const diagonal = radius * Math.SQRT1_2;
  await clickWorld(page, [center[0] + diagonal, center[1] + diagonal, height]);
  await expectCircles(page, [
    [center[0] - 12, 0],
    [center[0], -12],
    [center[0], 12],
    [center[0] + 12, 0],
  ]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('about-an-edge.png') });
  await ok(page);
  expect((await content(page)).patterns).toBe(1);
  expect((await snapshot(page)).notices).toEqual([]);
});

/** The places of a row of `count` along x, 10 apart, from (−40, −20). */
function row(count: number): readonly Position[] {
  return Array.from({ length: count }, (_, i): Position => [-40 + 10 * i, -20]);
}

test('the number of instances follows a variable, until a number is typed', async ({ page, kernel }, testInfo) => {
  await openSketch(page, appUrl(kernel));
  // The variables are those of the part, which is edited with no sketch open.
  const exit = async () => {
    await page.getByRole('button', { name: 'Exit sketch' }).first().click();
    await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  };
  const holes = (count: number) =>
    page.evaluate(
      async (expression) => window.purrametric?.actions.setVariables([{ name: 'holes', expression }], []),
      String(count),
    );
  const reopen = async () => {
    await page.getByRole('treeitem', { name: 'Sketch 1', exact: true }).dblclick();
    await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
    return measureView(page);
  };
  await exit();
  await holes(3);
  const toPage = await reopen();
  await addCircle(page, [-40, -20], 6);
  await patternOf(page, toPage, [-34, -20], 'linearPattern');
  const count = field(page, 'Instances');
  await count.fill('=holes / 2');
  await expect(page.locator('.pm-error')).toContainText('A number of instances is whole');
  await expect(page.locator('.pm-ok')).toBeDisabled();
  await count.fill('=holes + 1');
  await expectCircles(page, row(4));
  await field(page, 'Distance').click();
  await expect(count).toHaveValue('4');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('driven.png') });
  await ok(page);
  await exit();
  await holes(5);
  const again = await reopen();
  await expectCircles(page, row(6));

  // The page shows the expression where the user edits it; a plain number takes its place.
  await choose(page, 'tool.select');
  const { x, y } = again([-30 + 6, -20]);
  await page.mouse.dblclick(x, y);
  await expect(page.getByText(PAGE)).toBeVisible();
  await count.click();
  await expect(count).toHaveValue('=holes + 1');
  await count.fill('2');
  await expectCircles(page, row(2));
  await ok(page);
  await exit();
  await holes(8);
  await reopen();
  await expectCircles(page, row(2));
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a refused pattern says why on its page, and Enter in the view makes one that is whole', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [-40, 0], 5);
  await patternOf(page, toPage, [-35, 0], 'linearPattern');
  await page.getByRole('checkbox', { name: 'Second direction', exact: true }).check();
  await enter(page, 'Instances', 40);
  await enter(page, 'Instances', 40, 1);
  await expect(page.getByText('A pattern has from 1 to 1,000 instances (1,600 asked for).')).toBeVisible();
  await expect(page.locator('.pm-ok')).toBeDisabled();
  await expectCircles(page, [[-40, 0]]);
  await page.screenshot({ path: testInfo.outputPath('refused.png') });
  await enter(page, 'Instances', 2);
  await enter(page, 'Instances', 1, 1);
  await expect.poll(async () => (await content(page)).centers).toHaveLength(2);
  await expect(page.locator('.pm-ok')).toBeEnabled();
  // The view has the keys once it was clicked: beside everything, which picks nothing.
  await clickAt(page, toPage, [-70, 40]);
  await page.keyboard.press('Enter');
  await expect(page.getByText(PAGE)).toBeHidden();
  await expect.poll(async () => (await content(page)).patterns).toBe(1);
  expect((await snapshot(page)).notices).toEqual([]);
});

/** Chooses the linear pattern for what is selected and presses Enter at once: the sketch has `patterns` then. */
async function enterMakes(page: Page, patterns: number): Promise<void> {
  await choose(page, 'tool.linearPattern');
  await expect(page.getByText(PAGE)).toBeVisible();
  await settled(page);
  await page.keyboard.press('Enter');
  await expect(page.getByText(PAGE)).toBeHidden();
  await expect(page.getByRole('menu')).toHaveCount(0);
  await expect.poll(async () => (await content(page)).patterns).toBe(patterns);
}

test('Enter makes the pattern right after its tool was chosen, from the menu of its panel and from its button', async ({
  page,
  kernel,
}) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [-40, 0], 5);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [-35, 0]);
  // The first time the tool is in the menu, the second time it is the first button of the panel. What the first
  // pattern repeats is selected again once its page closed.
  await enterMakes(page, 1);
  await enterMakes(page, 2);
  expect((await snapshot(page)).notices).toEqual([]);
});
