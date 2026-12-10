// An assembly as a user builds it, against the real kernel and the browser's library: a part stored in the library is
// inserted into a new assembly as a component, the component is moved by a shift typed on its page, the bill of
// materials lists it, and the assembly, named as an assembly, is stored and opened again with the component where it
// was moved to.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, choose, expect, openFile, settled, snapshot, test } from './fixtures';

/** The shift the test moves the component by along x, in mm. */
const SHIFT = 30;

/** What the test reads of the assembly the store holds: the labels of its definitions and its top occurrences. */
interface AssemblyRead {
  readonly definitions: readonly string[];
  readonly components: readonly { readonly path: readonly number[]; readonly origin: readonly number[] }[];
}

/** The assembly the store holds, none while it holds a part. */
function assemblyOf(page: Page): Promise<AssemblyRead | null> {
  return page.evaluate((): AssemblyRead | null => {
    const assembly = window.purrametric?.store.getState().assembly ?? null;
    return assembly === null
      ? null
      : {
          definitions: assembly.view.definitions.map((definition) => definition.label),
          components: assembly.view.occurrences
            .filter((occurrence) => occurrence.path.length === 1)
            .map((occurrence) => ({ path: occurrence.path, origin: occurrence.pose.origin })),
        };
  });
}

/** The left column, where the pages of the feature settings and the trees are. */
function leftColumn(page: Page) {
  return page.locator('aside.left');
}

/** Opens the page and waits for the kernel. */
async function start(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
}

test('a stored part is inserted into an assembly, moved, counted, and the assembly stored and opened again', async ({
  page,
  kernel,
}) => {
  await start(page, appUrl(kernel));

  // A part in the library to insert.
  const content = await readFile(new URL('../../kernel/parts/extrude/blind/box.part.json', import.meta.url));
  await openFile(page, { name: 'box.purr', mimeType: 'application/json', buffer: content });
  await page.keyboard.press('Control+S');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name: 'box', stored: true });

  // A new assembly: the tab Assembly takes the place of those of a part.
  page.once('dialog', (question) => void question.accept());
  await page.getByRole('button', { name: 'New Assembly', exact: true }).click();
  await expect.poll(async () => (await assemblyOf(page))?.components).toEqual([]);
  await expect(page.getByRole('tab', { name: 'Assembly', exact: true })).toHaveAttribute('aria-selected', 'true');
  await expect(page.getByTitle('Click to rename the assembly.')).toHaveText('Unnamed assembly');

  // Insert Component: the part chosen from the library, placed at the origin by OK.
  await choose(page, 'insertComponent');
  await leftColumn(page).getByRole('option', { name: 'box', exact: true }).click();
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await assemblyOf(page))?.components.map((c) => c.origin)).toEqual([[0, 0, 0]]);
  await expect(page.getByRole('treeitem', { name: /box<1>/ })).toBeVisible();

  // Move Component: the component selected in the tree, shifted along x by a value typed on the page.
  await page.getByRole('treeitem', { name: /box<1>/ }).click();
  await choose(page, 'moveComponent');
  await leftColumn(page).getByRole('textbox', { name: 'X', exact: true }).fill(String(SHIFT));
  await leftColumn(page).getByRole('button', { name: 'Move', exact: true }).click();
  await expect.poll(async () => (await assemblyOf(page))?.components.map((c) => c.origin)).toEqual([[SHIFT, 0, 0]]);
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');

  // The bill of materials lists the part once.
  await choose(page, 'bom');
  const dialog = page.getByRole('dialog');
  await expect(dialog.getByRole('row', { name: /box/ })).toContainText(['1']);
  await page.keyboard.press('Escape');
  await expect(dialog).toHaveCount(0);

  // Stored under a name, a new part, and the assembly opened again from the library.
  await page.keyboard.press('Control+S');
  const name = page.getByRole('textbox', { name: 'Name', exact: true });
  await expect(name).toHaveValue('Assembly 1');
  await name.fill('Machine');
  await name.press('Enter');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name: 'Machine', stored: true });
  page.once('dialog', (question) => void question.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  await expect.poll(() => assemblyOf(page)).toBeNull();
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await page.getByRole('dialog').getByText('Machine', { exact: true }).click();
  await settled(page);
  await expect.poll(async () => (await assemblyOf(page))?.components.map((c) => c.origin)).toEqual([[SHIFT, 0, 0]]);
  expect((await assemblyOf(page))?.definitions).toContain('box');
});
