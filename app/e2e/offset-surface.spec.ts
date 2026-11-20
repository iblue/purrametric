// Offset Surface as a user meets it, against the real kernel: a block is opened, and from the Surfaces tab one of its
// faces, picked in the 3D view, is offset as a new surface body, to the side it faces and, flipped, behind it. Every
// step is checked against what the kernel reported.
import { readFile } from 'node:fs/promises';

import { appUrl, bodies, clickFirstShown, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The faces of a block. */
const FACES = 6;

/** The part: a block of 20 by 10 by 10 with the offset of its six faces, a surface body around it. */
const PART = new URL('../../kernel/parts/offset/faces-of-a-block-as-a-box-around-it.part.json', import.meta.url);

test('a face picked in the view is offset as a surface body to either side', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'offset'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(2);

  // Without the offset of the file the block is alone.
  const features = (await snapshot(page)).features.length;
  await page.getByRole('treeitem', { name: 'Offset surface 1', exact: true }).click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(features - 1);
  const [block] = await bodies(page);
  if (block === undefined) throw new Error('the block');
  expect(block.solid).toBe(true);
  expect(block.faces).toHaveLength(FACES);

  // The command stands on the Surfaces tab alone; a face the view shows is picked.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Offset surface', exact: true })).toHaveCount(0);
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Offset surface', exact: true }).click();
  const chosen = page.getByRole('listbox', { name: 'Faces to offset', exact: true });
  await clickFirstShown(page, block.faces);
  await expect(chosen.getByRole('option')).toHaveCount(1);
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');

  // Flipped it lies behind the face, inside the block: the kernel builds it all the same.
  await page.getByRole('button', { name: 'Reverse direction', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');

  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'offsetSurface', status: 'ok' });
  const built = await bodies(page);
  expect(built).toHaveLength(2);
  expect(built[0]?.solid).toBe(true);
  expect(built[1]?.solid).toBe(false);
  expect(built[1]?.faces).toHaveLength(1);
});
