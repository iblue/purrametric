// Trim Surface as a user meets it, against the real kernel: two surface bodies that cross are opened, the trim of the
// first at the second is deleted and made again from the Surfaces tab by picking both in the 3D view, and then set to
// keep the other side. Every step is checked against what the kernel reported.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, clickObject, expect, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** Where the second sheet crosses the first, along x, and the ends of the first there, in mm. */
const CUT = 5;
const WALL_ENDS = [-15, 15] as const;
/** How far a coordinate of a mesh may lie from where the model has it, in mm: the meshes are single precision. */
const MESH_TOLERANCE = 1e-4;

/** The part: a sheet in the plane y = 0 and a sheet across it in the plane x = 5, the first trimmed at the second. */
const PART = new URL('../../kernel/parts/trim/sheet-at-a-sheet-across-it.part.json', import.meta.url);

/** The part: the same sheet in the plane y = 0, trimmed at a construction plane 5 beyond Right. */
const PLANE_PART = new URL('../../kernel/parts/trim/sheet-at-a-plane.part.json', import.meta.url);

/** The bodies of the main view in its order, each with its first face. */
async function bodies(page: Page): Promise<readonly { readonly name: number; readonly face: number }[]> {
  return page.evaluate(() =>
    (window.purrametric?.store.getState().views.Main.bodies ?? []).map((body) => ({
      name: body.name,
      face: body.faces[0] ?? -1,
    })),
  );
}

/** The range along x of the mesh of the face `face` of the main view. */
async function extentAlongX(page: Page, face: number): Promise<readonly [number, number]> {
  return page.evaluate((name) => {
    const positions = window.purrametric?.store.getState().views.Main.faces.get(name)?.positions ?? [];
    let [low, high] = [Infinity, -Infinity];
    for (let i = 0; i < positions.length; i += 3) {
      const x = positions[i] ?? 0;
      [low, high] = [Math.min(low, x), Math.max(high, x)];
    }
    return [low, high] as const;
  }, face);
}

/** Accepts the open page and waits for the model. */
async function accept(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

test('a surface is trimmed at a surface picked in the view, on either side of it', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'trim'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(2);

  // Without its trim the wall is whole again.
  const feature = page.getByRole('treeitem', { name: 'Trim surface 1', exact: true });
  await feature.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(4);
  const [wall, across] = await bodies(page);
  if (wall === undefined || across === undefined) throw new Error('two bodies');
  const whole = await extentAlongX(page, wall.face);
  expect(whole[0]).toBeCloseTo(WALL_ENDS[0], 3);
  expect(whole[1]).toBeCloseTo(WALL_ENDS[1], 3);

  // The command stands on the Surfaces tab alone; the wall is picked to trim, the sheet across it to trim at.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect(page.getByRole('button', { name: 'Trim surface', exact: true })).toHaveCount(0);
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Trim surface', exact: true }).click();
  await clickObject(page, wall.face);
  await page.getByRole('listbox', { name: 'Trim tool', exact: true }).click();
  await clickObject(page, across.face);
  await expect(page.getByRole('listbox', { name: 'Surfaces to trim', exact: true }).getByRole('option')).toHaveCount(1);
  await expect(page.getByRole('listbox', { name: 'Trim tool', exact: true }).getByRole('option')).toHaveCount(1);
  await accept(page);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'trimSurface', status: 'ok' });
  expect((await snapshot(page)).bodies).toBe(2);
  const front = await extentAlongX(page, wall.face);
  // One of the two pieces: from the cut to an end of the wall.
  const ahead = Math.abs(front[0] - CUT) < MESH_TOLERANCE;
  expect(front[ahead ? 1 : 0]).toBeCloseTo(WALL_ENDS[ahead ? 1 : 0], 3);
  expect(front[ahead ? 0 : 1]).toBeCloseTo(CUT, 3);

  // Opened again and set to keep what lies behind the tool: the other piece. The new trim has a number of its own.
  await page.getByRole('treeitem', { name: 'Trim surface 2', exact: true }).dblclick();
  await page.getByRole('combobox', { name: 'Keep', exact: true }).selectOption('behind');
  await accept(page);
  const behind = await extentAlongX(page, wall.face);
  expect(behind[ahead ? 0 : 1]).toBeCloseTo(WALL_ENDS[ahead ? 0 : 1], 3);
  expect(behind[ahead ? 1 : 0]).toBeCloseTo(CUT, 3);
});

test('a surface is trimmed at a plane picked into the field of the tool', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PLANE_PART);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'trim'), content.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);

  // Without its trim the wall is whole again.
  const feature = page.getByRole('treeitem', { name: 'Trim surface 1', exact: true });
  await feature.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(3);
  const [wall] = await bodies(page);
  if (wall === undefined) throw new Error('a body');

  // The wall is picked to trim; the plane is picked in the tree into the field of the tool as it opens, for bodies:
  // the tool becomes that plane without a change of its kind first, and its field stays the active one.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Trim surface', exact: true }).click();
  await clickObject(page, wall.face);
  await page.getByRole('listbox', { name: 'Trim tool', exact: true }).click();
  await page.getByRole('tab', { name: 'Feature tree', exact: true }).click();
  await page.getByRole('treeitem', { name: 'Plane 1', exact: true }).click();
  await page.getByRole('tab', { name: 'Feature settings', exact: true }).click();
  await expect(page.getByRole('combobox', { name: 'Trim at', exact: true })).toHaveValue('plane');
  const plane = page.getByRole('listbox', { name: 'Trim plane', exact: true });
  await expect(plane.getByRole('option')).toHaveCount(1);
  await expect(plane).toHaveClass(/active/);
  await accept(page);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'trimSurface', status: 'ok' });

  // In front of the plane, which faces +x: from the cut to the end of the wall.
  const front = await extentAlongX(page, wall.face);
  expect(front[0]).toBeCloseTo(CUT, 3);
  expect(front[1]).toBeCloseTo(WALL_ENDS[1], 3);
});
