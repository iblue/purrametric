// What the end-to-end tests of assemblies share: the left column where the pages and the trees are, a part of the
// kernel's parts stored in the browser's library, and a stored part inserted into the assembly at the origin.
import { readFile } from 'node:fs/promises';

import type { Locator, Page } from '@playwright/test';

import { choose, expect, openFile, snapshot } from './fixtures';

/** The left column, where the pages of the feature settings and the trees are. */
export function leftColumn(page: Page): Locator {
  return page.locator('aside.left');
}

/** Opens the part file `file` of the kernel's parts as `name` and stores it in the library. */
export async function storePart(page: Page, file: string, name: string): Promise<void> {
  const content = await readFile(new URL(`../../kernel/parts/${file}`, import.meta.url));
  await openFile(page, { name: `${name}.purr`, mimeType: 'application/json', buffer: content });
  await page.keyboard.press('Control+S');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name, stored: true });
}

/**
 * Inserts the part `name` of the library at the origin, taken from the list of the library: once the assembly holds
 * the part, the page lists it among the definitions in the assembly as well.
 */
export async function insert(page: Page, name: string): Promise<void> {
  await choose(page, 'insertComponent');
  const library = leftColumn(page).getByRole('listbox', { name: 'Library', exact: true });
  await library.getByRole('option', { name, exact: true }).click();
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}
