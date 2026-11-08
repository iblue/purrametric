// The loft as a user meets it, against the real kernel: a part with two sketches, one on Top and one on a plane above
// it, lofted into a frustum; the loft opened on its page with its connectors, deleted, built again from the regions
// picked in the 3D view in order, undone and redone, saved and opened again. Every step is checked against what the
// kernel reported.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The scan for a region of a sketch: pixels either side of the middle of the view, and between two probes. */
const SCAN_REACH = 320;
const SCAN_STEP = 6;
/** The faces of the frustum: two caps and four planar sides. */
const FRUSTUM_FACES = 6;
/** The sections of the loft: a rectangle on Top and one on the plane above it. */
const SECTIONS = 2;

/** What the open page holds of the regions and the start of the loft; none if no loft is open. */
async function draftLoft(page: Page): Promise<{ readonly regions: readonly number[]; readonly start: number | null }> {
  return page.evaluate(() => {
    const { mode } = window.purrametric?.store.getState() ?? {};
    if (mode?.kind !== 'editFeature' || mode.draft.spec.type !== 'loft') {
      throw new Error('the page of a loft is open');
    }
    return { regions: mode.draft.spec.regions, start: mode.draft.spec.start };
  });
}

/** The connections of the connectors the preview of the open page shows, one entry per connector; none without. */
async function previewedConnectors(page: Page): Promise<readonly (number | null)[] | null> {
  return page.evaluate(() => {
    const { mode } = window.purrametric?.store.getState() ?? {};
    const preview = mode?.kind === 'editFeature' ? mode.draft.preview : null;
    return preview?.status === 'shown' ? (preview.connectors?.connectors.map((c) => c.connection) ?? null) : null;
  });
}

/** Waits for the preview of the open page to show what the draft holds now. */
async function previewShown(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
}

/** Moves the pointer over the view until it hovers the region `region`; returns where. */
async function pointAtRegion(page: Page, region: number): Promise<{ readonly x: number; readonly y: number }> {
  const found = await page.evaluate(
    ({ reach, step, target }) => {
      const app = window.purrametric;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const bounds = overlay.getBoundingClientRect();
      for (let dy = -reach; dy <= reach; dy += step) {
        for (let dx = -reach; dx <= reach; dx += step) {
          const at = { x: bounds.x + bounds.width / 2 + dx, y: bounds.y + bounds.height / 2 + dy };
          overlay.dispatchEvent(
            new PointerEvent('pointermove', { bubbles: true, pointerId: 1, clientX: at.x, clientY: at.y }),
          );
          if (app.store.getState().hover === target) return at;
        }
      }
      return null;
    },
    { reach: SCAN_REACH, step: SCAN_STEP, target: region },
  );
  if (found === null) throw new Error(`the region ${region} in the view`);
  return found;
}

/** Picks the region `region` in the view by clicking where the pointer hovers it. */
async function clickRegion(page: Page, region: number): Promise<void> {
  const at = await pointAtRegion(page, region);
  await page.mouse.click(at.x, at.y);
}

test('a loft between two sketches is opened, built again from picked regions, undone and saved', async ({
  page,
  kernel,
}, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(
    new URL('../../kernel/parts/loft/frustum-between-two-rectangles.part.json', import.meta.url),
  );
  const chooser = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await chooser).setFiles({ name: 'loft.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(FRUSTUM_FACES);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'loft', status: 'ok' });

  // Opened on its page with its sections and its start.
  await page.getByRole('treeitem', { name: 'Loft 1', exact: true }).dblclick();
  const opened = await draftLoft(page);
  expect(opened.regions).toHaveLength(SECTIONS);
  expect(opened.start).not.toBeNull();
  await previewShown(page);
  // Its connectors come with the preview, one per corner of the rectangles, none of them a connection.
  expect(await previewedConnectors(page)).toEqual([null, null, null, null]);
  await expect(page.getByRole('button', { name: 'Reset connections', exact: true })).toBeDisabled();
  await page.locator('.pm-cancel').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');

  // Deleted: the sketches show their regions again.
  await page.getByRole('treeitem', { name: 'Loft 1', exact: true }).click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(0);
  const regions = (await snapshot(page)).regions;
  expect(regions).toHaveLength(SECTIONS);

  // Built again: the regions picked in the 3D view in the order of the sections, the bottom one first.
  await page.getByRole('button', { name: 'Loft', exact: true }).click();
  expect(await draftLoft(page)).toEqual({ regions: [], start: null });
  const [bottom, top] = regions;
  if (bottom === undefined || top === undefined) throw new Error('two regions');
  await clickRegion(page, bottom);
  await clickRegion(page, top);
  expect(await draftLoft(page)).toEqual({ regions: [bottom, top], start: null });
  await previewShown(page);
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await expect.poll(async () => (await snapshot(page)).faces).toBe(FRUSTUM_FACES);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'loft', status: 'ok' });

  // Undone and redone.
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(0);
  await page.getByRole('button', { name: 'Redo', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(FRUSTUM_FACES);

  // Saved and opened again.
  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save', exact: true }).click();
  const file = testInfo.outputPath('loft.purr');
  await (await download).saveAs(file);
  const saved = await readFile(file);
  const reopen = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await reopen).setFiles({ name: 'loft.purr', mimeType: 'application/json', buffer: saved });
  await expect.poll(async () => (await snapshot(page)).features.at(-1)?.type).toBe('loft');
  await expect.poll(async () => (await snapshot(page)).faces).toBe(FRUSTUM_FACES);
});
