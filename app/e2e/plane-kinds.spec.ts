// The ways to make a construction plane, as a user takes them: chosen from the list of the page, their objects picked
// in the 3D view, each plane built by the real kernel. Checked against what the kernel reported.
import type { Page } from '@playwright/test';

import { appUrl, expect, type Snapshot, snapshot, test } from './fixtures';

/** An offset from the centre of the 3D view, in pixels. */
interface ViewOffset {
  readonly x: number;
  readonly y: number;
}

/**
 * Where the rectangle is drawn, in pixels from the centre of the 3D view: two opposite corners right of and above the
 * centre, away from the origin and the axes the sketcher snaps to.
 */
const FIRST_CLICK: ViewOffset = { x: 40, y: -40 };
const SECOND_CLICK: ViewOffset = { x: 160, y: -120 };

/** How long the page may take to connect to the kernel, in ms: the worker compiles the module first. */
const CONNECT_TIMEOUT = 30_000;

/** Clicks the 3D view at an offset from its centre, after moving there, as a hand would. */
async function clickView(page: Page, offset: ViewOffset): Promise<void> {
  const box = await page.locator('section.viewport canvas').first().boundingBox();
  if (!box) {
    throw new Error('the 3D view has a canvas');
  }
  const [x, y] = [box.x + box.width / 2 + offset.x, box.y + box.height / 2 + offset.y];
  await page.mouse.move(x, y, { steps: 4 });
  await page.mouse.click(x, y);
}

/** Waits until the kernel has answered everything sent so far, then reads the store. */
async function settled(page: Page): Promise<Snapshot> {
  await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
  return snapshot(page);
}

/**
 * Where the corners of the rectangle lie on the screen, from the last corner to the corner beside the first and the
 * first: the view looks straight down at the origin in its centre, and the last click is where the last corner lies.
 * The first click is no measure of its corner: the view may still be turning to the sketch then.
 */
async function cornersOnScreen(page: Page): Promise<readonly ViewOffset[]> {
  const corners = await page.evaluate(() => {
    const sketch = window.purrametric?.store.getState().views.Main.sketches[0];
    return (sketch?.points ?? []).map(({ position: [x, y] }) => ({ x, y }));
  });
  const last = corners.reduce((a, b) => (b.x + b.y > a.x + a.y ? b : a));
  const pixelsPerMillimetre = SECOND_CLICK.x / last.x;
  const onScreen = ({ x, y }: ViewOffset) => ({ x: x * pixelsPerMillimetre, y: -y * pixelsPerMillimetre });
  const nearest = corners.reduce((a, b) => (b.x > 0 && b.x + b.y < a.x + a.y ? b : a), last);
  return [onScreen(last), onScreen({ x: last.x, y: nearest.y }), onScreen(nearest)];
}

/** Opens the page of a new plane and chooses how it is made, by the label the list shows in English. */
async function newPlaneOfKind(page: Page, kind: string): Promise<void> {
  await page.getByRole('button', { name: 'Plane', exact: true }).click();
  await page.getByRole('combobox', { name: 'Made', exact: true }).selectOption({ label: kind });
}

/** Confirms the page and expects the last feature to be a plane the kernel built. */
async function confirmedPlane(page: Page): Promise<void> {
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const { features } = await settled(page);
  expect(features.at(-1)).toMatchObject({ type: 'plane', status: 'ok' });
}

test('a plane of every way that takes picks is built from a sketch, the base planes and the origin', async ({
  page,
  kernel,
}) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  expect((await settled(page)).features).toEqual([]);

  // A rectangle on Top gives the corners and the sides to pick.
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await page.getByRole('button', { name: 'Rectangle', exact: true }).click();
  await clickView(page, FIRST_CLICK);
  await clickView(page, SECOND_CLICK);
  await expect.poll(async () => (await snapshot(page)).sketchRegions).toBe(1);
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  const [last, beside, first] = await cornersOnScreen(page);
  if (last === undefined || beside === undefined || first === undefined) {
    throw new Error('a rectangle has its corners');
  }
  const onSide = { x: (first.x + beside.x) / 2, y: first.y };

  // In the middle of two base planes and parallel through the origin: complete as they start.
  await newPlaneOfKind(page, 'In the middle');
  await confirmedPlane(page);
  await newPlaneOfKind(page, 'Parallel through a point');
  await confirmedPlane(page);

  // Through three corners of the rectangle, each in its field.
  await newPlaneOfKind(page, 'Through three points');
  await expect(page.locator('.pm-ok')).toBeDisabled();
  await page.getByRole('listbox', { name: 'First point', exact: true }).click();
  await clickView(page, first);
  await page.getByRole('listbox', { name: 'Second point', exact: true }).click();
  await clickView(page, beside);
  await page.getByRole('listbox', { name: 'Third point', exact: true }).click();
  await clickView(page, last);
  await confirmedPlane(page);

  // Perpendicular to a side, through the origin; the first field takes the pick.
  await newPlaneOfKind(page, 'Perpendicular to a line');
  await expect(page.locator('.pm-ok')).toBeDisabled();
  await clickView(page, onSide);
  await confirmedPlane(page);

  // Through a side at an angle, from its line alone.
  await newPlaneOfKind(page, 'Through a line at an angle');
  await clickView(page, onSide);
  await expect(page.getByLabel('Angle')).toHaveValue('90');
  await confirmedPlane(page);

  expect((await settled(page)).features.map((feature) => feature.status)).toEqual(Array(6).fill('ok'));
});
