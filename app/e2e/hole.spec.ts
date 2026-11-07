// The hole as a user meets it, against the real kernel: a box with a point in a sketch below it, the feature started
// from the Features tab, the point picked in the 3D view, a cosmetic thread turned on, its faces listed on the page and
// the thread drawn in the ghost and in the full preview, the diameter changed, confirmed, saved and opened again, and
// opened on its page again. Every step is checked against
// what the kernel reported.
import { readFile } from 'node:fs/promises';

import type { Locator, Page } from '@playwright/test';

import { appUrl, choosePreviewMode, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The scan for the point of the hole: pixels either side of the middle of the view, and between two probes. */
const SCAN_REACH = 320;
const SCAN_STEP = 4;
/** The faces of the box before the hole. */
const BOX_FACES = 6;
/** Where the point of the hole lies in its sketch on Top, in mm: the middle of the 20 × 10 rectangle of the box. */
const POINT_AT = [10, 5] as const;

/**
 * The box of the part tests (a 20 × 10 rectangle on Top extruded by 10 mm) with a third feature: a sketch on Top with a
 * point in the middle of the rectangle, written in the kernel's file format as a saved part has it.
 */
async function boxWithAPoint(): Promise<Buffer> {
  const content = await readFile(new URL('../../kernel/parts/extrude/blind/box.part.json', import.meta.url), 'utf8');
  const part: {
    names: unknown[];
    counters: { kind: number; next: number }[];
    features: unknown[];
    rollback: number;
  } = JSON.parse(content);
  /** The stored values of the tokens of a sketch and of a point of a sketch. */
  const sketchToken = 1;
  const pointToken = 51;
  const sketch = part.names.length;
  const point = sketch + 1;
  part.names.push(
    { type: 'numbered', owner: null, kind: sketchToken, number: 2 },
    { type: 'numbered', owner: sketch, kind: pointToken, number: 1 },
  );
  part.counters = part.counters.map((counter) =>
    counter.kind === sketchToken ? { ...counter, next: counter.next + 1 } : counter,
  );
  part.features.push({
    type: 'sketch',
    name: sketch,
    suppressed: false,
    hidden: false,
    placement: { type: 'base', plane: 'Top' },
    flip: false,
    sketch: {
      counters: [{ kind: pointToken, next: 2 }],
      nextPiece: 1,
      points: [{ name: point, position: POINT_AT }],
      entities: [],
      constraints: [],
    },
  });
  part.rollback = part.features.length;
  return Buffer.from(JSON.stringify(part));
}

/** What the page holds of the open hole. */
async function draftHole(page: Page) {
  return page.evaluate(() => {
    const { mode } = window.purrametric?.store.getState() ?? {};
    return mode?.kind === 'editFeature' && mode.draft.spec.type === 'hole' ? mode.draft.spec : null;
  });
}

/** Waits for the preview of the open page to show what the draft holds now. */
async function previewShown(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
}

/** Shows the preview of the open page in `mode` and takes a picture of the view into `path`. */
async function previewPicture(page: Page, canvas: Locator, mode: 'Ghost' | 'Full', path: string): Promise<Buffer> {
  await choosePreviewMode(page, mode);
  await previewShown(page);
  return canvas.screenshot({ path });
}

/** The number of threads and of their faces of the main view. */
async function mainThreads(page: Page): Promise<{ readonly threads: number; readonly faces: number }> {
  return page.evaluate(() => {
    const threads = window.purrametric?.store.getState().views.Main.threads ?? [];
    return { threads: threads.length, faces: threads.reduce((sum, thread) => sum + thread.faces.length, 0) };
  });
}

/** Moves the pointer over the view until it hovers the point of the hole's sketch; returns where. */
async function pointAtThePoint(page: Page): Promise<{ readonly x: number; readonly y: number }> {
  const found = await page.evaluate(
    ({ reach, step }) => {
      const app = window.purrametric;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const state = app.store.getState();
      // The sketch of the point is the last one; its point other than the origin is the one of the hole.
      const points = state.views.Main.sketches.at(-1)?.points ?? [];
      const target = points.find((point) => point.position.some((value) => value !== 0));
      if (target === undefined) throw new Error('the point of the sketch');
      const bounds = overlay.getBoundingClientRect();
      for (let dy = -reach; dy <= reach; dy += step) {
        for (let dx = -reach; dx <= reach; dx += step) {
          const position = { x: bounds.x + bounds.width / 2 + dx, y: bounds.y + bounds.height / 2 + dy };
          overlay.dispatchEvent(
            new PointerEvent('pointermove', { bubbles: true, pointerId: 1, clientX: position.x, clientY: position.y }),
          );
          if (app.store.getState().hover === target.point) return position;
        }
      }
      return null;
    },
    { reach: SCAN_REACH, step: SCAN_STEP },
  );
  if (found === null) throw new Error('the point of the sketch in the view');
  return found;
}

test('a hole is drilled at a point of a sketch, threaded, saved, opened and edited again', async ({
  page,
  kernel,
}, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const chooser = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await chooser).setFiles({ name: 'box.purr', mimeType: 'application/json', buffer: await boxWithAPoint() });
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(3);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);

  // Started from the Features tab, the hole waits for its point, which is picked in the 3D view.
  await page.getByRole('button', { name: 'Hole', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('editFeature');
  expect((await draftHole(page))?.locations).toEqual([]);
  const at = await pointAtThePoint(page);
  await page.mouse.click(at.x, at.y);
  await expect.poll(async () => (await draftHole(page))?.locations.length).toBe(1);
  await previewShown(page);
  expect((await snapshot(page)).previewFaces, 'the preview has the bore').toBeGreaterThan(BOX_FACES);

  // The ghost and the full preview without a thread, to tell the thread in them below.
  await page.addStyleTag({ content: 'section.viewport canvas.overlay { opacity: 0; }' });
  // The block filling the view, without the base planes around it, so that the turns of the thread are far wider than
  // a pixel.
  await page.getByRole('button', { name: 'Base planes', exact: true }).click();
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  const canvas = page.locator('section.viewport canvas').first();
  const plainGhost = await previewPicture(page, canvas, 'Ghost', testInfo.outputPath('plain-ghost.png'));
  const plainFull = await previewPicture(page, canvas, 'Full', testInfo.outputPath('plain-full.png'));

  // A thread, whose faces the page lists from the preview, and a diameter the preview follows.
  await page.getByRole('checkbox', { name: 'Cosmetic thread', exact: true }).check();
  expect((await draftHole(page))?.thread).toEqual({
    majorDiameter: 6,
    pitch: 1,
    extent: { type: 'full' },
    designation: null,
  });
  await previewShown(page);
  const threaded = page.getByRole('listbox', { name: 'Threaded faces', exact: true }).getByRole('option');
  await expect.poll(async () => threaded.count()).toBeGreaterThan(0);
  // The thread shows in both previews: the relief of its turns on its faces.
  const threadedFull = await previewPicture(page, canvas, 'Full', testInfo.outputPath('threaded-full.png'));
  expect(threadedFull.equals(plainFull), 'the thread in the full preview').toBe(false);
  const threadedGhost = await previewPicture(page, canvas, 'Ghost', testInfo.outputPath('threaded-ghost.png'));
  expect(threadedGhost.equals(plainGhost), 'the thread in the ghost').toBe(false);
  await page.getByRole('textbox', { name: 'Diameter', exact: true }).fill('4.2');
  expect((await draftHole(page))?.shape.diameter).toBe(4.2);
  await previewShown(page);

  // Confirmed: the part has the hole, and the main view its thread.
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const built = await snapshot(page);
  expect(built.features.at(-1)).toMatchObject({ type: 'hole', status: 'ok' });
  expect(built.faces).toBeGreaterThan(BOX_FACES);
  const threads = await mainThreads(page);
  expect(threads.threads).toBe(1);
  expect(threads.faces).toBeGreaterThan(0);

  // Saved and opened again, with its thread.
  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save', exact: true }).click();
  const file = testInfo.outputPath('hole.purr');
  await (await download).saveAs(file);
  const saved = await readFile(file);
  const reopen = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await reopen).setFiles({ name: 'hole.purr', mimeType: 'application/json', buffer: saved });
  await expect.poll(async () => (await snapshot(page)).features.at(-1)?.type).toBe('hole');
  await expect.poll(async () => (await snapshot(page)).faces).toBe(built.faces);
  expect(await mainThreads(page)).toEqual(threads);

  // Opened on its page again with what it holds.
  await page.getByRole('treeitem', { name: 'Hole 1', exact: true }).dblclick();
  expect(await draftHole(page)).toMatchObject({ shape: { diameter: 4.2 }, thread: { majorDiameter: 6 } });
  await previewShown(page);
  await page.locator('.pm-cancel').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
});
