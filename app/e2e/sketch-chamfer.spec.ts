// The tools that cut a corner of the sketch, as a user meets them, above all the chamfer: the preview of the kernel at a
// corner against what the click makes, clicks after the pointer wandered over the corner and faster than the kernel
// answers, an undo in the middle of the tool, the three ways to measure it with the side the first number lies on, Escape, undo and redo, the relation of
// an equal chamfer in the list of the page, and the chamfer after the part was saved and opened. Checked against what
// the kernel reported (the sketch in the store), never against pixels.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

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
  addToSelection,
  clickAt,
  constraintTypes,
  lines,
  measureView,
  openSketch,
  openSketchView,
  type Position,
  SOLVED,
  type ToPage,
} from './sketch';

/** The corner the tests cut: the upper right one of a rectangle from (−60, −40) to (60, 40). */
const CORNER: Position = [60, 40];

/** Where the pointer is on the corner, in pixels: towards the upper side of the rectangle, or towards its right side. */
const ON_TOP: Position = [-5, 1];
const ON_RIGHT: Position = [-1, 5];

/** Draws the rectangle with its tool. */
async function drawRectangle(page: Page, toPage: ToPage): Promise<void> {
  await choose(page, 'tool.rect');
  await clickAt(page, toPage, [-CORNER[0], -CORNER[1]]);
  await clickAt(page, toPage, CORNER);
  expect((await openSketchView(page)).entities).toHaveLength(4);
}

/** Moves the pointer onto the corner, beside it by pixels, and waits for the kernel. */
async function pointAtCorner(page: Page, toPage: ToPage, beside: Position): Promise<void> {
  const { x, y } = toPage(CORNER);
  await page.mouse.move(x + beside[0], y + beside[1], { steps: 4 });
  await settled(page);
}

/** The ends of the last line of the open sketch: the chamfer, from its first to its second line. */
async function chamfer(page: Page): Promise<readonly [Position, Position]> {
  const last = (await lines(page)).at(-1);
  if (!last) {
    throw new Error('the sketch has lines');
  }
  return last;
}

/** How far two positions lie apart. */
function distance(a: Position, b: Position): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1]);
}

/** Where the corner lies from which the tests measure: the point of the sketch nearest to where it was clicked. */
async function cornerAt(page: Page): Promise<Position> {
  const { points } = await openSketchView(page);
  const nearest = points
    .map(({ position }) => position)
    .toSorted((a, b) => distance(a, CORNER) - distance(b, CORNER))[0];
  if (!nearest) {
    throw new Error('the sketch has points');
  }
  return nearest;
}

/** Waits until the kernel shows the chamfer that cuts as much off the upper side of the corner and off its right side. */
async function cutsOff(page: Page, [upper, right]: Position): Promise<void> {
  const [x, y] = await cornerAt(page);
  await expect
    .poll(async () => {
      const ends = await chamfer(page);
      const [onUpper, onRight]: readonly [Position, Position] = [
        [x - upper, y],
        [x, y - right],
      ];
      return [onUpper, onRight].every((place) => ends.some((end) => distance(end, place) < SOLVED));
    })
    .toBe(true);
}

/** The regions of the open sketch. */
function regions(page: Page): Promise<number> {
  return page.evaluate(() => window.purrametric?.store.getState().sketch?.regions.length ?? 0);
}

test('a corner is cut by an equal distance as previewed, undone and redone, and its relation is removed', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await drawRectangle(page, toPage);
  const before = await openSketchView(page);
  await choose(page, 'tool.chamfer');
  await page.getByRole('textbox', { name: 'Offset', exact: true }).fill('15');
  await pointAtCorner(page, toPage, ON_TOP);
  await expect.poll(async () => (await lines(page)).length).toBe(5);
  await cutsOff(page, [15, 15]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('preview.png') });
  // Off the corner nothing is previewed.
  const off = toPage([0, 0]);
  await page.mouse.move(off.x, off.y, { steps: 3 });
  await expect.poll(async () => (await lines(page)).length).toBe(4);

  await clickAt(page, toPage, CORNER, ON_TOP);
  const made = await openSketchView(page);
  expect(made.entities).toHaveLength(5);
  await cutsOff(page, [15, 15]);
  expect((await constraintTypes(page)).slice(before.constraints.length).toSorted()).toEqual([
    'equalDistance',
    'pointOnCurve',
    'pointOnCurve',
    'pointPointDistance',
  ]);
  expect(await regions(page)).toBe(1);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('made.png') });

  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(async () => (await openSketchView(page)).entities.length).toBe(4);
  await page.getByRole('button', { name: 'Redo', exact: true }).click();
  await expect.poll(async () => (await openSketchView(page)).entities.length).toBe(5);

  // Escape leaves the tool, and nothing is previewed at a corner any more.
  await page.keyboard.press('Escape');
  await expect(page.getByRole('combobox', { name: 'Measure', exact: true })).toBeHidden();

  // The sharp corner is a point that lists the relations on it, the equal distance among them, which can go.
  await addToSelection(page, toPage, CORNER);
  const relation = page.getByRole('listitem').filter({ hasText: 'Equal distance' });
  await expect(relation).toHaveCount(1);
  await page.screenshot({ path: testInfo.outputPath('relations.png') });
  await relation.getByRole('button', { name: 'Delete constraint', exact: true }).click();
  await expect.poll(() => constraintTypes(page)).not.toContain('equalDistance');
  expect((await snapshot(page)).notices).toEqual([]);
});

test('two distances and a distance with an angle lie on the side of the pointer, swapped on the other', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await drawRectangle(page, toPage);
  await choose(page, 'tool.chamfer');
  await page.getByRole('combobox', { name: 'Measure', exact: true }).selectOption('distances');
  await page.getByRole('textbox', { name: 'Offset 1', exact: true }).fill('10');
  await page.getByRole('textbox', { name: 'Offset 2', exact: true }).fill('30');
  await pointAtCorner(page, toPage, ON_TOP);
  await expect.poll(async () => (await lines(page)).length).toBe(5);
  await cutsOff(page, [10, 30]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('two-distances.png') });
  await pointAtCorner(page, toPage, ON_RIGHT);
  await cutsOff(page, [30, 10]);
  await page.getByRole('button', { name: 'Swap sides', exact: true }).click();
  await pointAtCorner(page, toPage, ON_RIGHT);
  await cutsOff(page, [10, 30]);
  await page.getByRole('button', { name: 'Swap sides', exact: true }).click();

  await page.getByRole('combobox', { name: 'Measure', exact: true }).selectOption('distanceAngle');
  await page.getByRole('textbox', { name: 'Angle', exact: true }).fill('30');
  await clickAt(page, toPage, CORNER, ON_TOP);
  await cutsOff(page, [10, 10 * Math.tan(Math.PI / 6)]);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('distance-and-angle.png') });
  expect((await snapshot(page)).notices).toEqual([]);

  // Saved and opened, the chamfer keeps its dimensions.
  const made = await openSketchView(page);
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await fileCommand(page, 'Save');
  await page.getByRole('textbox', { name: 'Name', exact: true }).press('Enter');
  const file = testInfo.outputPath('chamfered.purr');
  await downloadPart(page, file);
  await openFile(page, { name: 'chamfered.purr', mimeType: 'application/json', buffer: await readFile(file) });
  await page.getByRole('treeitem', { name: 'Sketch 1', exact: true }).dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  expect((await openSketchView(page)).constraints.map(({ type }) => type)).toEqual(
    made.constraints.map(({ type }) => type),
  );
  await cutsOff(page, [10, 10 * Math.tan(Math.PI / 6)]);
});

test('a chamfer longer than a side is refused with a message', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await drawRectangle(page, toPage);
  await choose(page, 'tool.chamfer');
  await page.getByRole('textbox', { name: 'Offset', exact: true }).fill('90');
  await clickAt(page, toPage, CORNER, ON_TOP);
  expect((await openSketchView(page)).entities).toHaveLength(4);
  expect((await snapshot(page)).notices).toHaveLength(1);
});

/** Wanders over the corner in steps smaller than a pixel apart, as a hand that comes to rest there. */
async function wanderOverCorner(page: Page, toPage: ToPage, steps: number): Promise<void> {
  const { x, y } = toPage(CORNER);
  for (let k = 0; k < steps; k += 1) {
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.move(x - 3 + 0.5 * (k % 4), y + 1);
    // oxlint-disable-next-line no-await-in-loop
    await settled(page);
  }
}

for (const { tool, field, cuts } of [
  { tool: 'tool.fillet', field: 'Radius', cuts: 'arc' },
  { tool: 'tool.chamfer', field: 'Offset', cuts: 'line' },
] as const) {
  test(`${tool} keeps its preview while the pointer rests on the corner, and takes the click`, async ({
    page,
    kernel,
  }) => {
    await openSketch(page, appUrl(kernel));
    const toPage = await measureView(page);
    await drawRectangle(page, toPage);
    await choose(page, tool);
    await page.getByRole('textbox', { name: field, exact: true }).fill('12');
    // The preview takes the corner from its lines: after an even and after an odd number of moves it is still there.
    for (const steps of [1, 2, 3, 4]) {
      // oxlint-disable-next-line no-await-in-loop
      await wanderOverCorner(page, toPage, steps);
      // oxlint-disable-next-line no-await-in-loop
      await expect.poll(async () => (await openSketchView(page)).entities.length).toBe(5);
    }
    await page.mouse.down();
    await page.mouse.up();
    await expect.poll(() => page.evaluate(() => window.purrametric?.store.getState().sketch?.previewed.length)).toBe(0);
    const { entities } = await openSketchView(page);
    expect(entities.map(({ geometry }) => geometry.type)).toEqual(['line', 'line', 'line', 'line', cuts]);
    expect((await snapshot(page)).notices).toEqual([]);
  });
}

test('every corner is cut by clicks faster than the kernel answers, and one again after an undo', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await drawRectangle(page, toPage);
  await choose(page, 'tool.chamfer');
  await page.getByRole('textbox', { name: 'Offset', exact: true }).fill('10');
  const [x, y] = CORNER;
  for (const corner of [CORNER, [-x, y], [-x, -y], [x, -y]] as const) {
    const at = toPage(corner);
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.move(at.x, at.y);
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.down();
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.up();
  }
  await expect.poll(async () => (await openSketchView(page)).entities.length).toBe(8);
  await settled(page);
  expect(await regions(page)).toBe(1);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('four-corners.png') });
  // The pointer rests on the last corner: undone, it is previewed there again, and a click cuts it again.
  await page.keyboard.press('Control+z');
  await expect
    .poll(() => page.evaluate(() => window.purrametric?.store.getState().sketch?.previewed.length ?? 0))
    .toBeGreaterThan(0);
  await page.mouse.down();
  await page.mouse.up();
  await settled(page);
  expect((await openSketchView(page)).entities).toHaveLength(8);
  expect(await regions(page)).toBe(1);
  expect((await snapshot(page)).notices).toEqual([]);
});
