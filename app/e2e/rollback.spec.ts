// Dragging the rollback marker across several features must keep its pointer capture and show the kernel's model at
// the committed position, including removing every face and rolling forward to the final hole again. The part is two
// sketches, each consumed by its extrusion, so the tree shows the two extrusions at the top (positions 1 and 3) with
// their sketches inside, and dropped before an extrusion the bar rolls back its sketch too.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, expect, moveToFeature, snapshot, startDrag, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;

/** The faces of the rectangular block before the hole is cut. */
const BOX_FACES = 6;

/** The rollback position the kernel has applied. */
async function rollback(page: Page): Promise<number | null> {
  return page.evaluate(() => window.purrametric?.store.getState().part?.rollback ?? null);
}

test('one drag crosses several features and the model follows rollback and roll forward', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(new URL('../../kernel/parts/extrude/through-all/hole.part.json', import.meta.url));
  const chooser = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await chooser).setFiles({ name: 'rollback.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(() => rollback(page)).toBe(4);
  const complete = await snapshot(page);
  expect(complete.bodies).toBe(1);
  expect(complete.faces).toBeGreaterThan(BOX_FACES);
  const bar = page.getByRole('separator', { name: 'Rollback bar' });

  await startDrag(page, bar);
  await moveToFeature(page, 3);
  await expect(bar.locator('..')).toHaveAttribute('data-feature-index', '3');
  await moveToFeature(page, 1);
  await expect(bar.locator('..')).toHaveAttribute('data-feature-index', '1');
  expect(await rollback(page)).toBe(4);
  await page.mouse.up();
  await expect.poll(() => rollback(page)).toBe(0);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(0);
  expect((await snapshot(page)).bodies).toBe(0);

  await startDrag(page, bar);
  await moveToFeature(page, 1, true);
  await page.mouse.up();
  await expect.poll(() => rollback(page)).toBe(2);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  expect((await snapshot(page)).bodies).toBe(1);

  await startDrag(page, bar);
  await moveToFeature(page, 1, true);
  await expect(bar.locator('..')).toHaveAttribute('data-feature-index', '3');
  await moveToFeature(page, 3, true);
  await page.mouse.up();
  await expect.poll(() => rollback(page)).toBe(4);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(complete.faces);
  expect((await snapshot(page)).facesOfBodies).toBe(complete.facesOfBodies);
  expect((await snapshot(page)).features.every((feature) => feature.status === 'ok')).toBe(true);
});
