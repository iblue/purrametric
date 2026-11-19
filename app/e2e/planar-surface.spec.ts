// Planar Surface as a user meets it, against the real kernel: four walls with a lid on their rim are opened, the lid
// is deleted and made again from the Surfaces tab by picking the four edges of the rim in the 3D view. Every step is
// checked against what the kernel reported.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, clickObject, CURVE_SCAN_STEP, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The height of the walls, where their rim lies, in mm. */
const HEIGHT = 10;
/** The rectangle the walls stand over, along x and along y, in mm. */
const FOOTPRINT = [20, 10] as const;
/** How many digits after the point a coordinate of a mesh agrees with the model: the meshes are single precision. */
const MESH_DIGITS = 3;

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

/** The faces of the main view whose points all lie at the height `z`: per face its extent along x and along y. */
async function facesAtHeight(page: Page, z: number): Promise<readonly (readonly [number, number])[]> {
  return page.evaluate((height) => {
    const nearby = 1e-3;
    const boxes: [number, number][] = [];
    for (const face of window.purrametric?.store.getState().views.Main.faces.values() ?? []) {
      let [lowX, highX, lowY, highY, level] = [Infinity, -Infinity, Infinity, -Infinity, face.positions.length > 0];
      for (let i = 0; i < face.positions.length; i += 3) {
        const [x, y, at] = [face.positions[i] ?? 0, face.positions[i + 1] ?? 0, face.positions[i + 2] ?? 0];
        [lowX, highX, lowY, highY] = [Math.min(lowX, x), Math.max(highX, x), Math.min(lowY, y), Math.max(highY, y)];
        level &&= Math.abs(at - height) < nearby;
      }
      if (level) boxes.push([highX - lowX, highY - lowY]);
    }
    return boxes;
  }, z);
}

/** Accepts the open page and waits for the model. */
async function accept(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

test('the edges of a rim picked in the view bound a planar surface', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'planar'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(2);

  // Without the planar surface the walls are open: no face lies at their rim.
  const features = (await snapshot(page)).features.length;
  const feature = page.getByRole('treeitem', { name: 'Planar surface 1', exact: true });
  await feature.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(features - 1);
  expect((await snapshot(page)).bodies).toBe(1);
  expect(await facesAtHeight(page, HEIGHT)).toHaveLength(0);

  // The command stands on the Surfaces tab alone; the four edges of the rim are picked one by one.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Planar surface', exact: true })).toHaveCount(0);
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Planar surface', exact: true }).click();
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
  await accept(page);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'planarSurface', status: 'ok' });

  // The lid is a body of its own over the whole opening; the walls are what they were.
  expect((await snapshot(page)).bodies).toBe(2);
  const lids = await facesAtHeight(page, HEIGHT);
  expect(lids).toHaveLength(1);
  expect(lids[0]?.[0]).toBeCloseTo(FOOTPRINT[0], MESH_DIGITS);
  expect(lids[0]?.[1]).toBeCloseTo(FOOTPRINT[1], MESH_DIGITS);
});
