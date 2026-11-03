// Dragging the rollback marker across several features must keep its pointer capture and show the kernel's model at
// the committed position, including removing every face and rolling forward to the final hole again.
import { readFile } from 'node:fs/promises';

import type { Locator, Page } from '@playwright/test';

import { appUrl, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;

/** The faces of the rectangular block before the hole is cut. */
const BOX_FACES = 6;

/** Moves the captured pointer to the upper or lower quarter of a feature row. */
async function moveToFeature(page: Page, index: number, after = false): Promise<void> {
  const bounds = await page.locator(`[data-feature-index="${index}"] .tree-row`).boundingBox();
  if (!bounds) {
    throw new Error('the feature row is visible');
  }
  await page.mouse.move(bounds.x + bounds.width / 2, bounds.y + bounds.height * (after ? 0.75 : 0.25));
}

/** Starts a drag on the rollback bar as a user would, retaining the button until the caller releases it. */
async function startDrag(page: Page, bar: Locator): Promise<void> {
  const bounds = await bar.boundingBox();
  if (!bounds) {
    throw new Error('the rollback bar is visible');
  }
  await page.mouse.move(bounds.x + bounds.width / 2, bounds.y + bounds.height / 2);
  await page.mouse.down();
}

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
  await moveToFeature(page, 2);
  await expect(bar.locator('..')).toHaveAttribute('data-feature-index', '2');
  await moveToFeature(page, 1);
  await expect(bar.locator('..')).toHaveAttribute('data-feature-index', '1');
  await moveToFeature(page, 0);
  await expect(bar.locator('..')).toHaveAttribute('data-feature-index', '0');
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
  await moveToFeature(page, 2, true);
  await expect(bar.locator('..')).toHaveAttribute('data-feature-index', '3');
  await moveToFeature(page, 3, true);
  await page.mouse.up();
  await expect.poll(() => rollback(page)).toBe(4);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(complete.faces);
  expect((await snapshot(page)).facesOfBodies).toBe(complete.facesOfBodies);
  expect((await snapshot(page)).features.every((feature) => feature.status === 'ok')).toBe(true);
});
