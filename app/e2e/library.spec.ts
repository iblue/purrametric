// The parts the browser stores, as a user meets them, against the real kernel and the browser's IndexedDB: a part
// opened from a file is named after it and saved under that name, survives a reload with its name, opens from the
// library, is renamed in the title bar with its entry, a new part is named when it is first saved, and a stored part is
// removed. Every step is checked against what the store and the library's dialog show.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, expect, openFile, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;

/** The faces of the box the test opens. */
const BOX_FACES = 6;

/** Opens the page and waits for the kernel. */
async function start(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
}

/** The names the library's dialog lists, the most recently stored first; closes the dialog again. */
async function listed(page: Page): Promise<string[]> {
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  const dialog = page.getByRole('dialog');
  await expect(dialog).toBeVisible();
  await expect(dialog.getByText(/Reading the stored parts/)).toHaveCount(0);
  const names = await dialog.locator('.library-name').allTextContents();
  await page.keyboard.press('Escape');
  await expect(dialog).toHaveCount(0);
  return names;
}

test('parts are stored in the browser by name, survive a reload, open, are renamed and removed', async ({
  page,
  kernel,
}) => {
  await start(page, appUrl(kernel));
  const title = page.getByTitle('Click to rename the part.');
  await expect(title).toHaveText('Unnamed part');
  expect(await listed(page)).toEqual([]);

  // A file opened: the part is named after it, and saved under that name without a question.
  const content = await readFile(new URL('../../kernel/parts/extrude/blind/box.part.json', import.meta.url));
  await openFile(page, { name: 'box.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await expect(title).toHaveText('box');
  await page.keyboard.press('Control+S');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name: 'box', stored: true });
  await expect(page.getByText('“box” is stored in the browser.')).toBeVisible();

  // Reloaded: the part comes back from the autosave with its name, and the library still holds it.
  await start(page, appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  expect((await snapshot(page)).document).toEqual({ name: 'box', stored: true });
  expect(await listed(page)).toEqual(['box']);

  // A new part, then the stored one opened from the library, which marks it as the open part.
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(0);
  await expect(title).toHaveText('Unnamed part');
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await page.getByRole('dialog').getByText('box', { exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  expect((await snapshot(page)).document).toEqual({ name: 'box', stored: true });
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await expect(page.getByRole('dialog').getByRole('listitem')).toContainText(['open']);
  await page.keyboard.press('Escape');

  // Renamed in the title bar: the entry is renamed with it.
  await title.click();
  await page.getByRole('textbox', { name: 'Name of the part', exact: true }).fill('Lid');
  await page.keyboard.press('Enter');
  await expect(title).toHaveText('Lid');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name: 'Lid', stored: true });
  expect(await listed(page)).toEqual(['Lid']);

  // A new part, named when it is first saved, with a name no stored part has.
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  await expect(title).toHaveText('Unnamed part');
  await page.getByRole('button', { name: 'Save', exact: true }).click();
  const field = page.getByRole('textbox', { name: 'Name', exact: true });
  await expect(field).toHaveValue('Part 1');
  await field.press('Enter');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name: 'Part 1', stored: true });
  expect(await listed(page)).toEqual(['Part 1', 'Lid']);

  // Removed after a question: the part that was stored under the name is no longer stored.
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Remove “Part 1”', exact: true }).click();
  await expect(page.getByRole('dialog').locator('.library-name')).toHaveText(['Lid']);
  await page.keyboard.press('Escape');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name: 'Part 1', stored: false });

  // Reloaded once more: the library kept what it holds.
  await start(page, appUrl(kernel));
  expect(await listed(page)).toEqual(['Lid']);
});
