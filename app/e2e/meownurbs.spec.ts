// meowNURBS as a user meets it, against the real kernel: four walls with a lid on their rim are opened, the lid is
// deleted, and the four edges of the rim are picked into the boundary of a fill from the Surfaces tab. Every piece
// shows its continuity as a tag at its middle in the 3D view; a click on a tag steps the continuity of its piece, as
// the choice in its row on the page does.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, clickObject, CURVE_SCAN_STEP, expect, pointAtMarker, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The height of the walls, where their rim lies, in mm. */
const HEIGHT = 10;

/** The part: four walls over a rectangle of 20 by 10, 10 high, and a planar surface on the edges of their rim. */
const PART = new URL('../../kernel/parts/planar/lid-on-the-rim-of-four-walls.part.json', import.meta.url);

/** The edges of the main view whose points all lie at the height `z`, each once. */
async function edgesAtHeight(page: Page, z: number): Promise<readonly number[]> {
  return page.evaluate((height) => {
    const nearby = 1e-3;
    const found = new Set<number>();
    for (const face of window.purrametric?.store.getState().views.Main.faces.values() ?? []) {
      for (const edge of face.edges) {
        const level = [...edge.indices].every(
          (index) => Math.abs((face.positions[3 * index + 2] ?? 0) - height) < nearby,
        );
        if (level) found.add(edge.edge);
      }
    }
    return [...found];
  }, z);
}

/** The continuity of each piece of the boundary of the open meowNURBS page, by piece; none on another page. */
async function continuities(page: Page): Promise<Readonly<Record<number, string>> | null> {
  return page.evaluate(() => {
    const mode = window.purrametric?.store.getState().mode;
    const spec = mode?.kind === 'editFeature' ? mode.draft.spec : null;
    return spec?.type === 'meowNurbs'
      ? Object.fromEntries(spec.boundary.map(({ piece, continuity }) => [piece, continuity]))
      : null;
  });
}

test('a click on the tag of a piece of the boundary steps its continuity', async ({ page, kernel }, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'planar'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(2);
  const features = (await snapshot(page)).features.length;
  await page.getByRole('treeitem', { name: 'Planar surface 1', exact: true }).click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(features - 1);

  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'meowNURBS', exact: true }).click();
  const rim = await edgesAtHeight(page, HEIGHT);
  expect(rim).toHaveLength(4);
  const boundary = page.getByRole('listbox', { name: 'Boundary', exact: true });
  for (const [picked, edge] of rim.entries()) {
    // One after the other: each pick changes what the page shows for the next.
    // oxlint-disable-next-line no-await-in-loop
    await clickObject(page, edge, CURVE_SCAN_STEP);
    // oxlint-disable-next-line no-await-in-loop
    await expect(boundary.getByRole('option')).toHaveCount(picked + 1);
  }
  expect(await continuities(page)).toEqual(Object.fromEntries(rim.map((edge) => [edge, 'G0'])));
  await page.screenshot({ path: testInfo.outputPath('tags.png') });

  // The tag of the first piece takes the click, not the edge under it: the piece stays, one level up.
  const [first, ...others] = rim;
  if (first === undefined) throw new Error('a piece of the rim');
  const tag = await pointAtMarker(page, first);
  await page.mouse.click(tag.x, tag.y);
  await expect
    .poll(() => continuities(page))
    .toEqual({
      ...Object.fromEntries(others.map((edge) => [edge, 'G0'])),
      [first]: 'G1',
    });
  await expect(boundary.getByRole('option')).toHaveCount(rim.length);
  await page.screenshot({ path: testInfo.outputPath('tag-clicked.png') });
});
