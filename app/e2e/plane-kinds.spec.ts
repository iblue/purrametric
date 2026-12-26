// The ways to make a construction plane, as a user takes them: chosen from the list of the page, their objects picked
// in the 3D view, each plane built by the real kernel. Checked against what the kernel reported.
import type { Page } from '@playwright/test';

import { appUrl, expect, fileCommand, type Snapshot, snapshot, test } from './fixtures';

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

/** Where the corners of the rectangle and the middle of its side between the last two lie on the screen. */
interface DrawnRectangle {
  readonly last: ViewOffset;
  readonly beside: ViewOffset;
  readonly first: ViewOffset;
  readonly onSide: ViewOffset;
}

/** Opens the app with a new part that holds a rectangle on Top, whose corners and sides are there to pick. */
async function partWithRectangle(page: Page, kernel: Parameters<typeof appUrl>[0]): Promise<DrawnRectangle> {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await fileCommand(page, 'New');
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
  return { last, beside, first, onSide: { x: (first.x + beside.x) / 2, y: first.y } };
}

test('a plane of every way that takes picks is built from a sketch, the base planes and the origin', async ({
  page,
  kernel,
}) => {
  const { last, beside, first, onSide } = await partWithRectangle(page, kernel);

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

  // In the plane two sides that meet lie in together; one side alone lies in many planes.
  await newPlaneOfKind(page, 'In the plane of curves');
  await clickView(page, onSide);
  await expect(page.getByRole('alert')).toBeVisible();
  await clickView(page, { x: beside.x, y: (beside.y + last.y) / 2 });
  await expect(page.getByRole('listbox', { name: 'Curves', exact: true }).getByRole('option')).toHaveCount(2);
  await confirmedPlane(page);

  expect((await settled(page)).features.map((feature) => feature.status)).toEqual(Array(7).fill('ok'));
});

/** The definition the open page of a plane holds, and the number of objects in its list of picks, none without one. */
async function openPlane(page: Page) {
  await settled(page);
  return page.evaluate(() => {
    const mode = window.purrametric?.store.getState().mode;
    if (mode?.kind !== 'editFeature' || mode.draft.spec.type !== 'plane') {
      throw new Error('the page of a plane is open');
    }
    const { spec, picks } = mode.draft;
    return { definition: spec.definition, picks: picks?.objects.length ?? null };
  });
}

test('a new plane is made of the objects picked in any order, also of those selected before', async ({
  page,
  kernel,
}) => {
  const { last, beside, first, onSide } = await partWithRectangle(page, kernel);
  const plane = page.getByRole('button', { name: 'Plane', exact: true });
  const chosen = page.locator('.pm-row', { hasText: 'Chosen' });
  const ways = page.getByRole('combobox', { name: 'Made', exact: true });
  const picks = page.getByRole('listbox', { name: 'Picked objects', exact: true }).getByRole('option');

  // Without a pick it lies above Top and can be confirmed.
  await plane.click();
  await expect(ways).toHaveValue('automatic');
  await expect(picks).toHaveCount(0);
  await expect(chosen).toContainText('Parallel at a distance');
  await expect(page.locator('.pm-ok')).toBeEnabled();

  // A corner alone makes none; with a side through it the plane stands on the side at that corner.
  await clickView(page, last);
  await expect(picks).toHaveCount(1);
  await expect(page.locator('.pm-note')).toContainText('make no plane');
  await expect(page.locator('.pm-ok')).toBeDisabled();
  await clickView(page, onSide);
  await expect(picks).toHaveCount(2);
  await expect(chosen).toContainText('Perpendicular to a line');
  // The corner lies off the side: the plane through both is offered as well, and holds the same objects.
  await expect(ways.locator('optgroup').first().locator('option')).toHaveText([
    'Perpendicular to a line',
    'Through a line at an angle',
  ]);
  await ways.selectOption({ label: 'Through a line at an angle' });
  expect((await openPlane(page)).picks).toBeNull();
  await expect(page.getByLabel('Angle')).toHaveValue('0');
  await expect(page.getByRole('listbox', { name: 'Line', exact: true }).getByRole('option')).toHaveCount(1);
  await expect(page.getByRole('listbox', { name: 'Measured from', exact: true }).getByRole('option')).toHaveCount(1);
  await ways.selectOption({ label: 'Automatic' });
  await expect(picks).toHaveCount(2);
  await expect(chosen).toContainText('Perpendicular to a line');
  await confirmedPlane(page);

  // Three corners of a body selected in the model make the plane through them as the page opens.
  await page.getByRole('button', { name: 'Extrude', exact: true }).first().click();
  await clickView(page, { x: (first.x + last.x) / 2, y: (first.y + last.y) / 2 });
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  await clickView(page, first);
  await page.keyboard.down('Control');
  await clickView(page, beside);
  await clickView(page, last);
  await page.keyboard.up('Control');
  expect((await snapshot(page)).selection).toHaveLength(3);
  await plane.click();
  await expect(chosen).toContainText('Through three points');
  await confirmedPlane(page);

  // An existing plane opens with the way it was made and a field for each object.
  await page
    .getByRole('treeitem', { name: 'Plane 2' })
    .or(page.getByText('Plane 2', { exact: true }))
    .first()
    .dblclick();
  await expect(ways).toHaveValue('threePoints');
  expect((await openPlane(page)).definition.type).toBe('threePoints');
  await page.keyboard.press('Escape');
});

test('a side and then its corner fill both fields of a plane perpendicular to a line, without a click on a field', async ({
  page,
  kernel,
}) => {
  const { beside, onSide } = await partWithRectangle(page, kernel);
  await newPlaneOfKind(page, 'Perpendicular to a line');
  await clickView(page, onSide);
  await expect(page.getByRole('listbox', { name: 'Line', exact: true }).getByRole('option')).toHaveCount(1);
  // The corner is an end of the picked side: the pick goes to the next field instead of taking the side out again.
  await clickView(page, beside);
  const { definition } = await openPlane(page);
  expect(definition.type === 'normalToLine' && definition.line).toEqual(expect.any(Number));
  expect(definition.type === 'normalToLine' && definition.point.type).toBe('on');
  await confirmedPlane(page);
  // The plane is drawn around the corner, not around the origin of the world.
  const drawn = await page.evaluate(() => window.purrametric?.store.getState().views.Main.planes.at(-1));
  expect(drawn?.place?.reach).toBeCloseTo(0);
  const distance = Math.hypot(...(drawn?.place?.centre ?? [0, 0, 0]));
  expect(distance).toBeGreaterThan(Math.hypot(...(drawn?.frame.origin ?? [])));
});
