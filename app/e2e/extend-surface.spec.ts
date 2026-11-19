// Extend Surface as a user meets it, against the real kernel: a surface body with its upper edge extended is opened,
// the extension is deleted and made again from the Surfaces tab by picking the edge in the 3D view, with a distance
// typed in, and then opened again and given another distance. Every step is checked against what the kernel reported.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, clickObject, CURVE_SCAN_STEP, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The height of the wall before it is extended, in mm. */
const HEIGHT = 10;
/** The distances the test extends by, in mm: the first typed into the new feature, the second into the opened one. */
const DISTANCES = [8, 3] as const;
/** How many digits after the point a coordinate of a mesh agrees with the model: the meshes are single precision. */
const MESH_DIGITS = 3;

/** The part: a sheet in the plane y = 0, 10 high along z, its upper edge extended by 5. */
const PART = new URL('../../kernel/parts/extend/top-of-a-wall.part.json', import.meta.url);

/** The range along z of the meshes of the faces of the main view. */
async function extentAlongZ(page: Page): Promise<readonly [number, number]> {
  return page.evaluate(() => {
    let [low, high] = [Infinity, -Infinity];
    for (const face of window.purrametric?.store.getState().views.Main.faces.values() ?? []) {
      for (let i = 2; i < face.positions.length; i += 3) {
        const z = face.positions[i] ?? 0;
        [low, high] = [Math.min(low, z), Math.max(high, z)];
      }
    }
    return [low, high] as const;
  });
}

/** The edge of the main view whose points all lie at the height `z`. */
async function edgeAtHeight(page: Page, z: number): Promise<number> {
  const found = await page.evaluate((height) => {
    const nearby = 1e-3;
    for (const face of window.purrametric?.store.getState().views.Main.faces.values() ?? []) {
      for (const edge of face.edges) {
        const level = [...edge.indices].every(
          (index) => Math.abs((face.positions[3 * index + 2] ?? 0) - height) < nearby,
        );
        if (level) return edge.edge;
      }
    }
    return null;
  }, z);
  if (found === null) throw new Error(`an edge at the height ${z}`);
  return found;
}

/** Accepts the open page and waits for the model. */
async function accept(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

test('the edge of a surface picked in the view is extended by the distance typed in', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'extend'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);

  // Without its extension the wall is as high as it was extruded.
  const features = (await snapshot(page)).features.length;
  const feature = page.getByRole('treeitem', { name: 'Extend surface 1', exact: true });
  await feature.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(features - 1);
  expect((await extentAlongZ(page))[1]).toBeCloseTo(HEIGHT, MESH_DIGITS);

  // The command stands on the Surfaces tab alone; the upper edge is picked and the distance typed in.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Extend surface', exact: true })).toHaveCount(0);
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Extend surface', exact: true }).click();
  await clickObject(page, await edgeAtHeight(page, HEIGHT), CURVE_SCAN_STEP);
  await expect(page.getByRole('listbox', { name: 'Edges to extend', exact: true }).getByRole('option')).toHaveCount(1);
  const distance = page.getByRole('textbox', { name: 'Distance', exact: true });
  await distance.fill('0');
  await expect(distance).toHaveAttribute('aria-invalid', 'true');
  await distance.fill(String(DISTANCES[0]));
  await accept(page);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'extendSurface', status: 'ok' });
  expect((await snapshot(page)).bodies).toBe(1);
  const extended = await extentAlongZ(page);
  expect(extended[0]).toBeCloseTo(0, MESH_DIGITS);
  expect(extended[1]).toBeCloseTo(HEIGHT + DISTANCES[0], MESH_DIGITS);

  // Opened again and given another distance. The new extension has a number of its own.
  await page.getByRole('treeitem', { name: 'Extend surface 2', exact: true }).dblclick();
  await page.getByRole('textbox', { name: 'Distance', exact: true }).fill(String(DISTANCES[1]));
  await accept(page);
  expect((await extentAlongZ(page))[1]).toBeCloseTo(HEIGHT + DISTANCES[1], MESH_DIGITS);
});
