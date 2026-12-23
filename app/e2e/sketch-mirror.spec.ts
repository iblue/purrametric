// The mirror tool of the sketcher, as a user meets it: what is selected before it or picked in it, the preview of the
// kernel over a line against what the click makes, clicks faster than the kernel answers, Escape at every stage, undo and
// redo also in the middle of the tool, a line of an earlier sketch and an edge of a body, and the images after the part
// was saved and opened. Checked against what the kernel reported (the sketch in
// the store), never against pixels.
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
  constraintTypes,
  expectAt,
  lines,
  measureView,
  openSketch,
  openSketchOnBlock,
  openSketchView,
  type Position,
  type ToPage,
} from './sketch';

/** Half a contour right of the axis x = 0, from the axis over two corners back to it. */
const HALF: readonly Position[] = [
  [0, -30],
  [50, -30],
  [32, 40],
  [0, 40],
];

/** A place on each line of the half, away from its points. */
const ON_HALF: readonly Position[] = [
  [25, -30],
  [41, 5],
  [16, 40],
];

/** The circle inside the half: its centre and its radius. */
const HOLE = { center: [20, 0] as Position, radius: 10 };

/** What the tool asks for next. */
const PICK_ENTITIES = 'Click the entities to mirror; a second click takes one out.';
const PICK_LINE = 'Click the line to mirror at.';

/** What the operation `op` of a batch creates. */
function createdBy(op: number) {
  return { type: 'created', op, index: 0 } as const;
}

/** Adds the axis, a line from (0, −70) to (0, 70), then the half contour on shared points and the circle in it. */
async function drawHalf(page: Page): Promise<void> {
  await addLine(page, [0, -70], [0, 70]);
  // The operations 0 to 3 add the corners, the next ones the lines between them.
  const ops: Op[] = [
    ...HALF.map(([x, y]) => ({ type: 'addPoint', position: [x, y, 0] }) as const),
    ...HALF.slice(1).map(
      (_, i) =>
        ({
          type: 'addEntity',
          geometry: { type: 'line', start: createdBy(i), end: createdBy(i + 1) },
          construction: false,
        }) as const,
    ),
  ];
  await page.evaluate(async (batch) => {
    await window.purrametric?.actions.editSketch(batch);
  }, ops);
  await settled(page);
  await addCircle(page, HOLE.center, HOLE.radius);
}

/** A position mirrored at the straight line through two others. */
function mirrored([x, y]: Position, [[ax, ay], [bx, by]]: readonly [Position, Position]): Position {
  const [dx, dy] = [bx - ax, by - ay];
  const along = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy);
  return [2 * (ax + along * dx) - x, 2 * (ay + along * dy) - y];
}

/** Selects the half contour and the circle in it. */
async function selectHalf(page: Page, toPage: ToPage): Promise<void> {
  await choose(page, 'tool.select');
  for (const at of [...ON_HALF, [HOLE.center[0] + HOLE.radius, HOLE.center[1]] as const]) {
    // One click after the other, as a hand clicks.
    // oxlint-disable-next-line no-await-in-loop
    await addToSelection(page, toPage, at);
  }
  await settled(page);
}

/** What the open sketch has, without its names: its points and its entities by kind, and how many relations. */
async function content(page: Page) {
  const { points, entities, constraints } = await openSketchView(page);
  return {
    points: points.map(({ position }) => position),
    entities: entities.map(({ geometry }) => geometry.type),
    relations: constraints.length,
  };
}

/** The tool, the selection and the regions the page shows now. */
function shown(page: Page) {
  return page.evaluate(() => {
    const state = window.purrametric?.store.getState();
    return {
      selected: [...(state?.selection ?? [])],
      regions: state?.sketch?.regions.length ?? 0,
      previewed: state?.sketch?.previewed.length ?? 0,
    };
  });
}

/** Moves the pointer over a position of the sketch and waits for the kernel. */
async function pointAt(page: Page, toPage: ToPage, at: Position): Promise<void> {
  const { x, y } = toPage(at);
  await page.mouse.move(x, y, { steps: 4 });
  await settled(page);
}

test('half a contour selected before the tool is mirrored to a whole one, as previewed', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await drawHalf(page);
  await selectHalf(page, toPage);
  const before = await content(page);
  await page.screenshot({ path: testInfo.outputPath('selected.png') });

  // With a selection the tool asks for the line at once; over the line the kernel previews every image.
  await choose(page, 'tool.mirror');
  await expect(page.getByText(PICK_LINE)).toBeVisible();
  await pointAt(page, toPage, [0, 60]);
  await expect.poll(async () => (await shown(page)).previewed).toBeGreaterThan(0);
  const preview = await content(page);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('preview.png') });
  // Beside the line nothing is previewed.
  await pointAt(page, toPage, [-60, 60]);
  await expect.poll(() => content(page)).toEqual(before);

  await clickAt(page, toPage, [0, 60]);
  const made = await content(page);
  expect(made).toEqual(preview);
  expect(made.entities).toHaveLength(before.entities.length + 4);
  // Two corners, and the centre of the circle: the ends on the line are shared.
  expect(made.points).toHaveLength(before.points.length + 3);
  const all = await lines(page);
  expectAt(all.at(-3)?.[1], [-50, -30]);
  expectAt(all.at(-2)?.[1], [-32, 40]);
  expect((await constraintTypes(page)).toSorted()).toEqual([
    'equalRadius',
    'pointOnCurve',
    'pointOnCurve',
    'symmetric',
    'symmetric',
    'symmetric',
  ]);
  // The images are the selection and the tool is left. The line divides the contour: a region on each side of it around
  // its hole, and the two holes.
  const after = await shown(page);
  expect(after.selected).toHaveLength(4);
  expect(after.regions).toBe(4);
  await expect(page.getByText(PICK_LINE)).toBeHidden();
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('made.png') });

  // One step back and forth.
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(() => content(page)).toEqual(before);
  await page.getByRole('button', { name: 'Redo', exact: true }).click();
  await expect.poll(() => content(page)).toEqual(made);

  // The image follows the source when it is dragged, about the axis, which is free as well and gives way.
  await choose(page, 'tool.select');
  const [from, to] = [toPage([50, -30]), toPage([60, -40])];
  await page.mouse.move(from.x, from.y, { steps: 3 });
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 6 });
  await page.mouse.up();
  await settled(page);
  const dragged = await lines(page);
  const [axis, source, image] = [dragged[0], dragged[1]?.[1], dragged.at(-3)?.[1]];
  if (!axis || !source) {
    throw new Error('the axis and the source are lines of the sketch');
  }
  expect(source[0]).toBeGreaterThan(56);
  expectAt(image, mirrored(source, axis));
  expect((await snapshot(page)).notices).toEqual([]);
});

test('entities are picked in the mirror tool, and escape goes back one stage at a time', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await drawHalf(page);
  const before = await content(page);

  // Without a selection the clicks pick; the button and Enter wait for something to mirror.
  await choose(page, 'tool.mirror');
  await expect(page.getByText(PICK_ENTITIES)).toBeVisible();
  const next = page.getByRole('button', { name: 'Pick the mirror line', exact: true });
  await expect(next).toBeDisabled();
  await clickAt(page, toPage, [25, -30]);
  await clickAt(page, toPage, [0, 60]);
  expect((await shown(page)).selected).toHaveLength(2);
  // The axis was meant as the line: a second click takes it out again.
  await clickAt(page, toPage, [0, 60]);
  expect((await shown(page)).selected).toHaveLength(1);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('picking.png') });

  // On to the line, and back by escape, which keeps what was picked.
  await page.keyboard.press('Enter');
  await expect(page.getByText(PICK_LINE)).toBeVisible();
  await pointAt(page, toPage, [0, 62]);
  await expect.poll(async () => (await shown(page)).previewed).toBeGreaterThan(0);
  await page.keyboard.press('Escape');
  await expect(page.getByText(PICK_ENTITIES)).toBeVisible();
  await expect.poll(() => content(page)).toEqual(before);
  expect((await shown(page)).selected).toHaveLength(1);
  // Escape once more leaves the tool, with nothing made.
  await page.keyboard.press('Escape');
  await expect(page.getByText(PICK_ENTITIES)).toBeHidden();
  expect(await content(page)).toEqual(before);

  // Chosen again with the selection it kept, the button goes back to the entities and on to the line.
  await choose(page, 'tool.mirror');
  await expect(page.getByText(PICK_LINE)).toBeVisible();
  await page.getByRole('button', { name: 'Change the entities', exact: true }).click();
  await expect(page.getByText(PICK_ENTITIES)).toBeVisible();
  await clickAt(page, toPage, [16, 40]);
  await next.click();
  await clickAt(page, toPage, [0, 60]);
  expect((await content(page)).entities).toHaveLength(before.entities.length + 2);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('entities are mirrored at a line of an earlier sketch, saved, opened and mirrored again without doubling', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  await addLine(page, [5, -40], [5, 40]);
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  const toPage = await measureView(page);
  await addCircle(page, [25, 10], 6);
  await addLine(page, [5, -10], [30, -20]);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [31, 10]);
  await addToSelection(page, toPage, [17.5, -15]);
  await choose(page, 'tool.mirror');
  await clickAt(page, toPage, [5, 30]);
  const made = await openSketchView(page);
  // The line of the earlier sketch as reference geometry, the two sources and their images.
  expect(made.entities.map(({ geometry }) => geometry.type).toSorted()).toEqual([
    'circle',
    'circle',
    'line',
    'line',
    'line',
  ]);
  const circles = made.entities.flatMap(({ geometry }) => (geometry.type === 'circle' ? [geometry] : []));
  const image = circles.at(-1);
  expectAt(made.points.find(({ name }) => name === image?.center)?.position, [-15, 10]);
  expect(image?.radius).toBeCloseTo(6, 6);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('at-the-model.png') });

  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await fileCommand(page, 'Save');
  await page.getByRole('textbox', { name: 'Name', exact: true }).press('Enter');
  const file = testInfo.outputPath('mirrored.purr');
  await downloadPart(page, file);
  await openFile(page, { name: 'mirrored.purr', mimeType: 'application/json', buffer: await readFile(file) });
  await expect.poll(async () => (await snapshot(page)).features).toHaveLength(2);
  await page.getByRole('treeitem', { name: 'Sketch 2', exact: true }).dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  // The message that the part was opened lies over the view until it goes.
  await expect.poll(async () => (await snapshot(page)).notices).toEqual([]);
  const again = await measureView(page);
  const opened = await openSketchView(page);
  expect(opened.entities.map(({ geometry }) => geometry.type)).toEqual(
    made.entities.map(({ geometry }) => geometry.type),
  );
  expect(opened.constraints).toHaveLength(made.constraints.length);
  // Mirrored once more, every image is there already: the message says so, and there is nothing to undo.
  await choose(page, 'tool.select');
  await addToSelection(page, again, [31, 10]);
  await addToSelection(page, again, [17.5, -15]);
  await choose(page, 'tool.mirror');
  await clickAt(page, again, [5, 30]);
  await expect(page.getByText('What is selected is mirrored at', { exact: false })).toBeVisible();
  expect((await openSketchView(page)).entities).toHaveLength(opened.entities.length);
  await page.screenshot({ path: testInfo.outputPath('mirrored-already.png') });
  await expect(page.getByRole('button', { name: 'Undo', exact: true }).first()).toBeDisabled();
});

test('an edge outside the sketch is no source: the message says to convert it', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  await addLine(page, [20, -20], [30, 25]);
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  const toPage = await measureView(page);
  await addLine(page, [0, -40], [0, 40]);
  await choose(page, 'tool.mirror');
  await clickAt(page, toPage, [25, 2.5]);
  await page.keyboard.press('Enter');
  await clickAt(page, toPage, [0, 30]);
  await expect(page.getByText('Take it into the sketch with Convert entities first')).toBeVisible();
  expect((await openSketchView(page)).entities).toHaveLength(1);
  // The tool waits with what was picked; escape drops it stage by stage.
  await expect(page.getByText(PICK_LINE)).toBeVisible();
});

/** Clicks at a position of the sketch without waiting for anything, as a hand that knows where it goes. */
async function clickFast(page: Page, toPage: ToPage, at: Position): Promise<void> {
  const { x, y } = toPage(at);
  await page.mouse.move(x, y);
  await page.mouse.down();
  await page.mouse.up();
}

test('clicks faster than the kernel answers pick, mirror once and leave the tool', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await drawHalf(page);
  const before = await content(page);
  await choose(page, 'tool.mirror');
  for (const at of ON_HALF) {
    // oxlint-disable-next-line no-await-in-loop
    await clickFast(page, toPage, at);
  }
  await page.keyboard.press('Enter');
  // A double click on the line: its second click comes before the images are there, or once the tool is left.
  await clickFast(page, toPage, [0, 60]);
  await clickFast(page, toPage, [0, 60]);
  await expect.poll(async () => (await content(page)).entities.length).toBe(before.entities.length + 3);
  await settled(page);
  await expect(page.getByText(PICK_LINE)).toBeHidden();
  // One step: a single undo takes everything back.
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(() => content(page)).toEqual(before);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('an undo in the middle of the tool takes the entity away that was to be mirrored', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [0, -70], [0, 70]);
  await addLine(page, [20, -10], [60, 30]);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [40, 10]);
  await choose(page, 'tool.mirror');
  await pointAt(page, toPage, [0, 50]);
  await expect.poll(async () => (await lines(page)).length).toBe(3);
  // The line drawn last goes, with its selection and the preview of its image, and the tool asks for entities again.
  await page.keyboard.press('Control+z');
  await expect.poll(async () => (await lines(page)).length).toBe(1);
  await expect(page.getByText(PICK_ENTITIES)).toBeVisible();
  expect((await shown(page)).selected).toEqual([]);
  // Back again it can be picked and mirrored.
  await page.keyboard.press('Control+y');
  await expect.poll(async () => (await lines(page)).length).toBe(2);
  await clickAt(page, toPage, [40, 10]);
  await page.keyboard.press('Enter');
  await clickAt(page, toPage, [0, 50]);
  const [, , image] = await lines(page);
  expectAt(image?.[0], [-20, -10]);
  expectAt(image?.[1], [-60, 30]);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('entities are mirrored at an edge of a body', async ({ page, kernel }, testInfo) => {
  const { x, height } = BLOCK;
  await openSketchOnBlock(page, appUrl(kernel), height);
  // Beside the block, whose edge x = 30 is the axis.
  await addLine(page, [40, -10], [55, 15]);
  await choose(page, 'tool.mirror');
  await clickWorld(page, [47.5, 2.5, height]);
  await expect.poll(async () => (await shown(page)).selected).toHaveLength(1);
  await page.keyboard.press('Enter');
  await clickWorld(page, [x, 7, height], [1, 0]);
  const { entities, points } = await openSketchView(page);
  const drawn = await lines(page);
  // The source, the edge taken in as reference geometry, and the image.
  expect(entities).toHaveLength(3);
  expect(points).toHaveLength(7);
  expectAt(drawn[2]?.[0], [2 * x - 40, -10]);
  expectAt(drawn[2]?.[1], [2 * x - 55, 15]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('at-an-edge.png') });
  expect((await snapshot(page)).notices).toEqual([]);
});
