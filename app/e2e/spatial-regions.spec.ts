// The regions of a 3D sketch as a user meets them: a flat contour in space shows a region that is picked and extruded as
// that of a sketch in a plane, upward at first; one that is not flat shows none, and Extrude says how far it is off.
import type { Page } from '@playwright/test';

import { appUrl, clickObject, expect, settled, snapshot, test, viewShown } from './fixtures';
import { BLOCK, openSketchOnBlock, turnView, type WorldPoint } from './sketch';

/** The height the contour lies at in mm, clear of the block. */
const HEIGHT = BLOCK.height + 30;

/** The length of a new extrusion in mm, which the page proposes. */
const LENGTH = 10;

/** The corners of a rectangle at `HEIGHT`, clockwise seen from above, so that the normal of its contour points down. */
const CORNERS: readonly WorldPoint[] = [
  [-20, -10, HEIGHT],
  [-20, 10, HEIGHT],
  [20, 10, HEIGHT],
  [20, -10, HEIGHT],
];

/** What the operation `op` of a batch made. */
const created = (op: number) => ({ type: 'created', op, index: 0 }) as const;

/** Draws the closed polygon through `corners` in the open 3D sketch and leaves the sketch. */
async function drawContour(page: Page, corners: readonly WorldPoint[]): Promise<void> {
  const sides = corners.map((_, i) => ({ start: created(i), end: created((i + 1) % corners.length) }));
  await page.evaluate(
    ([points, lines]) =>
      window.purrametric?.actions.editSketch([
        ...points.map((position) => ({ type: 'addPoint', position }) as const),
        ...lines.map(
          (ends) => ({ type: 'addEntity', geometry: { type: 'line', ...ends }, construction: false }) as const,
        ),
      ]),
    [corners.map(([x, y, z]): [number, number, number] => [x, y, z]), sides] as const,
  );
  await settled(page);
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  await viewShown(page);
}

test('a flat contour of a 3D sketch is picked and extruded, upward at first', async ({ page, kernel }) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  await turnView(page, 70, -60);
  await drawContour(page, CORNERS);
  const [region, ...others] = (await snapshot(page)).regions;
  if (region === undefined) {
    throw new Error('the contour bounds a region');
  }
  expect(others).toEqual([]);
  // The sketch that was closed stays selected with its region, which the new feature takes.
  expect((await snapshot(page)).selection).toEqual([region]);
  await page.getByRole('button', { name: 'Extrude', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  // Picked in the view the region leaves the profile, and picked once more it is back.
  await clickObject(page, region);
  await expect.poll(async () => (await snapshot(page)).preview).toBe('none');
  await clickObject(page, region);
  // The contour lies clear of the block, so there is nothing to add it to.
  await page.getByRole('radio', { name: 'New body', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  const extruded = await snapshot(page);
  expect(extruded.features.at(-1)).toMatchObject({ type: 'extrude', status: 'ok', length: LENGTH });
  expect(extruded.bodies).toBe(2);
  expect(extruded.top).toBeCloseTo(HEIGHT + LENGTH, 5);
  expect(extruded.notices).toEqual([]);
});

test('Extrude says how far a contour of a 3D sketch is off a plane', async ({ page, kernel }) => {
  await openSketchOnBlock(page, appUrl(kernel), 'in space');
  // One corner 4 mm up: the corners lie 1 mm beside the plane halfway.
  await drawContour(
    page,
    CORNERS.map(([x, y, z], i) => [x, y, i === 2 ? z + 4 : z] as const),
  );
  expect((await snapshot(page)).regions).toEqual([]);
  await page.getByRole('button', { name: 'Extrude', exact: true }).click();
  await expect(page.getByText(/A closed contour of 3D Sketch 1 is not flat.* 1 mm off a plane/)).toBeVisible();
});
