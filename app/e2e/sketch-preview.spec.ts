// The preview of the drawing tools in the sketcher, as a user sees it: the shape under the pointer comes from the kernel
// (the UI sends only the clicks), once for every tool that has a shape, and it stays quick on a sketch of many
// entities, because it runs per pointer move through a solve of the whole sketch. Checked against what the kernel
// reported (the sketch in the store) and the time of the requests, never against pixels.
import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test } from './fixtures';

/** How long the page may take to connect to the kernel, in ms: the worker compiles the module first. */
const CONNECT_TIMEOUT = 30_000;

/** The tools and how many clicks each takes before the pointer alone shapes the last parameter. */
const TOOLS = [
  { label: 'Circle', clicks: 1 },
  { label: 'Slot', clicks: 2 },
  { label: 'Arc', clicks: 2 },
  { label: '3-point arc', clicks: 2 },
] as const;

/** Where the first click of a tool goes, in pixels from the centre of the 3D view. */
const ROW_START = { x: 40, y: -160 } as const;

/** How far apart the clicks of one tool lie, in pixels. */
const CLICK_STEP = 50;

/** The circles of the large sketch: as many as a dense plate of holes has on one sketch. */
const LARGE_SKETCH_CIRCLES = 300;

/** The spacing of their centres in mm, and the radius of each: apart, on a grid of ten columns. */
const GRID_SPACING = 10;
const GRID_COLUMNS = 10;
const CIRCLE_RADIUS = 3;

/** How many previews are timed. */
const TIMED_PREVIEWS = 20;

/**
 * The time one preview may take on the large sketch, in ms: a pointer sends a move every 16 ms, and superseded previews
 * are dropped, so a preview of half a second still follows the pointer, in steps. Tests run on a loaded machine.
 */
const PREVIEW_BUDGET = 500;

/** The centre of the 3D view in page coordinates. */
async function viewCentre(page: Page): Promise<{ x: number; y: number }> {
  const box = await page.locator('section.viewport canvas').first().boundingBox();
  if (!box) {
    throw new Error('the 3D view has a canvas');
  }
  return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
}

/** Moves to an offset from the centre of the 3D view, as a hand would. */
async function moveTo(page: Page, offset: { readonly x: number; readonly y: number }): Promise<void> {
  const centre = await viewCentre(page);
  await page.mouse.move(centre.x + offset.x, centre.y + offset.y, { steps: 4 });
}

/** The number of curves of the open sketch as the kernel reported it, previews included. */
function curves(page: Page): Promise<number> {
  return page.evaluate(() => window.purrametric?.store.getState().sketch?.entities.length ?? 0);
}

/** Opens the page, starts a new part and a sketch on Top. */
async function openSketch(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features).toEqual([]);
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
}

/** Clicks the 3D view at an offset from its centre. */
async function clickAt(page: Page, offset: { readonly x: number; readonly y: number }): Promise<void> {
  await moveTo(page, offset);
  await page.mouse.down();
  await page.mouse.up();
}

for (const { label, clicks } of TOOLS) {
  test(`the kernel previews the shape of the tool ${label} under the pointer`, async ({ page, kernel }) => {
    await openSketch(page, appUrl(kernel));
    await page.getByRole('button', { name: label, exact: true }).click();
    const at = (step: number) => ({ x: ROW_START.x + step * CLICK_STEP, y: ROW_START.y });
    const before = await curves(page);
    await clickAt(page, at(0));
    if (clicks > 1) {
      await clickAt(page, at(1));
    }
    // Only the pointer now: what the kernel shows beyond the sketch is the preview.
    await moveTo(page, { x: at(clicks).x, y: at(clicks).y - CLICK_STEP / 2 });
    await expect.poll(() => curves(page)).toBeGreaterThan(before);
    // Moved on, the preview follows and does not pile up, and the last click makes it the shape.
    const shown = await curves(page);
    await moveTo(page, { x: at(clicks).x, y: at(clicks).y + CLICK_STEP / 2 });
    await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
    expect(await curves(page)).toBe(shown);
    await page.mouse.down();
    await page.mouse.up();
    await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
    expect(await curves(page)).toBe(shown);
    expect((await snapshot(page)).notices).toEqual([]);
  });
}

test('a preview stays quick on a sketch of many entities', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const times = await page.evaluate(
    async ({ circles, spacing, columns, radius, previews }) => {
      const app = window.purrametric;
      if (!app) {
        throw new Error('the development build exposes the app');
      }
      const centre = (i: number): [number, number, number] => [
        (i % columns) * spacing,
        Math.floor(i / columns) * spacing,
        0,
      ];
      const shape = (op: number, i: number, r: number) =>
        [
          { type: 'addPoint', position: centre(i) },
          {
            type: 'addShape',
            construction: false,
            shape: {
              type: 'circle',
              center: { type: 'created', op, index: 0 },
              on: [centre(i)[0] + r, centre(i)[1], 0],
            },
          },
        ] as const;
      const ops = Array.from({ length: circles }, (_, i) => shape(2 * i, i, radius)).flat();
      const result = await app.actions.editSketch(ops);
      if (result.kind !== 'ok') {
        throw new Error(`the large sketch is refused: ${JSON.stringify(result)}`);
      }
      const measured: number[] = [];
      for (let k = 1; k <= previews; k++) {
        const start = performance.now();
        // One after the other: the time of each is what is measured.
        // oxlint-disable-next-line no-await-in-loop
        await app.actions.previewSketch(shape(0, circles + k, radius));
        measured.push(performance.now() - start);
      }
      await app.actions.endSketchPreview();
      return measured;
    },
    {
      circles: LARGE_SKETCH_CIRCLES,
      spacing: GRID_SPACING,
      columns: GRID_COLUMNS,
      radius: CIRCLE_RADIUS,
      previews: TIMED_PREVIEWS,
    },
  );
  const sorted = times.toSorted((a, b) => a - b);
  const median = sorted[Math.floor(sorted.length / 2)] ?? Number.POSITIVE_INFINITY;
  console.log(
    `preview on ${LARGE_SKETCH_CIRCLES} circles (${kernel}): median ${median.toFixed(1)} ms, max ${sorted.at(-1)?.toFixed(1)} ms`,
  );
  expect(median).toBeLessThan(PREVIEW_BUDGET);
});
