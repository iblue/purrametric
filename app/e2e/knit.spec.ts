// Knit as a user meets it, against the real kernel: four walls and a lid on their rim are opened, two surface bodies,
// and knit from the Surfaces tab by picking a face of each in the 3D view. As a solid it fails, because the box is open
// at the ground, and says so; as a surface body it gives one body. Every step is checked against what the kernel
// reported.
import { readFile } from 'node:fs/promises';

import { appUrl, bodies, clickFirstShown, clickObject, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The faces of the open box: four walls and the lid. */
const FACES = 5;

/** The part: four walls over a rectangle of 20 by 10, 10 high, and a planar surface on the edges of their rim. */
const PART = new URL('../../kernel/parts/planar/lid-on-the-rim-of-four-walls.part.json', import.meta.url);

test('surface bodies picked in the view are knit, into a solid only where they close', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'knit'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(2);
  const [walls, lid] = await bodies(page);
  if (walls === undefined || lid === undefined) throw new Error('two bodies');
  expect(walls.faces).toHaveLength(FACES - 1);
  expect(lid.faces).toHaveLength(1);

  // The command stands on the Surfaces tab alone; a face of each body is picked: the lid, and a wall the view shows.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Knit', exact: true })).toHaveCount(0);
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Knit', exact: true }).click();
  const chosen = page.getByRole('listbox', { name: 'Surfaces to knit', exact: true });
  await clickObject(page, lid.faces[0] ?? -1);
  await expect(chosen.getByRole('option')).toHaveCount(1);
  await clickFirstShown(page, walls.faces);
  await expect(chosen.getByRole('option')).toHaveCount(2);

  // A new knit makes a surface body; asked for a solid, the open box is none, and the page says why.
  const result = page.getByRole('combobox', { name: 'Result', exact: true });
  await expect(result).toHaveValue('sheet');
  await result.selectOption('solid');
  await expect(page.getByText(/do not close/)).toBeVisible();

  // As a surface body the two are one body of five faces, under the name of the body picked first.
  await result.selectOption('sheet');
  await expect(page.getByText(/do not close/)).toHaveCount(0);
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'knit', status: 'ok' });
  const knitted = await bodies(page);
  expect(knitted).toHaveLength(1);
  expect(knitted[0]?.solid).toBe(false);
  expect(knitted[0]?.faces).toHaveLength(FACES);
});
