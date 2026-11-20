// Thicken as a user meets it, against the real kernel: the walls of an open box, a surface body, are thickened from
// the Surfaces tab by picking one of their faces in the 3D view, in front of the faces and then on both sides. Every
// step is checked against what the kernel reported.
import { readFile } from 'node:fs/promises';

import { appUrl, bodies, clickFirstShown, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The walls of the open box. */
const WALLS = 4;
/** The faces of the thickened walls: four per side of the walls, and the flat rings at the top and at the bottom. */
const SOLID_FACES = 10;

/** The part: four walls around a rectangle of 20 by 10, 10 high, thickened by 2 in front of their faces. */
const PART = new URL('../../kernel/parts/thicken/walls-of-an-open-box-in-front.part.json', import.meta.url);

test('a surface body picked in the view becomes a solid of a thickness', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'thicken'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);
  expect((await bodies(page))[0]?.solid).toBe(true);

  // Without the thickening of the file the walls are a surface body.
  const features = (await snapshot(page)).features.length;
  await page.getByRole('treeitem', { name: 'Thicken 1', exact: true }).click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(features - 1);
  const [walls] = await bodies(page);
  if (walls === undefined) throw new Error('the walls');
  expect(walls.solid).toBe(false);
  expect(walls.faces).toHaveLength(WALLS);

  // The command stands on the Surfaces tab alone; the walls are picked by a face the view shows.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Thicken', exact: true })).toHaveCount(0);
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Thicken', exact: true }).click();
  const chosen = page.getByRole('listbox', { name: 'Surfaces to thicken', exact: true });
  await clickFirstShown(page, walls.faces);
  await expect(chosen.getByRole('option')).toHaveCount(1);
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');

  // On both sides the kernel builds the solid as well.
  const side = page.getByRole('combobox', { name: 'Side', exact: true });
  await expect(side).toHaveValue('front');
  await side.selectOption('both');
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');

  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'thicken', status: 'ok' });
  const built = await bodies(page);
  expect(built).toHaveLength(1);
  expect(built[0]?.solid).toBe(true);
  expect(built[0]?.faces).toHaveLength(SOLID_FACES);
});
