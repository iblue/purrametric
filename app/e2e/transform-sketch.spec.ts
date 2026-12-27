// Transform Sketch as a user meets it, against the real kernel: a sketch is moved by an arrow of the handles of the
// page, and removing the feature takes the move back; a sketch is copied and pasted with the keyboard, dragged into
// place, edited as a sketch of its own and kept without its source; a linked copy follows its source. Every step is
// checked against what the kernel reported.
import type { Locator, Page } from '@playwright/test';

import { appUrl, awaited, choose, expect, settled, snapshot, test } from './fixtures';
import { addCircle, openSketch, openSketchView, SOLVED } from './sketch';
import { dragArrowAlong, finishSketch, type Point } from './subd';

/** The radius of the circle of the source, in mm: seen whole in the view of a new part. */
const RADIUS = 10;

/** The draft of the open page of a Transform Sketch and the frame of its handles, as the store holds them. */
interface Editing {
  readonly result: string;
  readonly shift: Point;
  readonly manipulator: { readonly origin: Point; readonly x: Point; readonly y: Point; readonly z: Point } | null;
  readonly status: string | null;
  /** What the preview draws as the change, by the names of the objects. */
  readonly changed: readonly number[];
}

/** What the page of a Transform Sketch holds now. */
function editing(page: Page): Promise<Editing> {
  return page.evaluate((): Editing => {
    const state = window.purrametric?.store.getState();
    if (state?.mode.kind !== 'editFeature' || state.mode.draft.spec.type !== 'transformSketch') {
      throw new Error('the page of a Transform Sketch');
    }
    const { spec, preview } = state.mode.draft;
    const shown = preview.status === 'shown' ? preview : null;
    const frame = shown?.manipulator ?? null;
    return {
      result: spec.result,
      shift: [...spec.motion.shift],
      manipulator:
        frame === null ? null : { origin: [...frame.origin], x: [...frame.x], y: [...frame.y], z: [...frame.z] },
      status: shown?.feature?.status.type ?? null,
      changed: [...(shown?.changedObjects ?? [])],
    };
  });
}

/** Where the sketches of the model lie and how many curves each has, by the names of their features. */
function sketches(
  page: Page,
): Promise<readonly { readonly feature: number; readonly origin: Point; readonly curves: number }[]> {
  return page.evaluate(() =>
    (window.purrametric?.store.getState().views.Main.sketches ?? []).map((sketch) => ({
      feature: sketch.feature,
      origin: [...sketch.frame.origin] as [number, number, number],
      curves: sketch.curves.length,
    })),
  );
}

/** The row of the feature tree with the name `name`. */
function row(page: Page, name: string): Locator {
  return page.getByRole('treeitem').filter({ has: page.getByText(name, { exact: true }) });
}

/** Opens a new part with a sketch on Top that holds a circle about its origin. */
async function circleOnTop(page: Page, url: string): Promise<void> {
  await openSketch(page, url);
  await addCircle(page, [0, 0], RADIUS);
  await finishSketch(page);
  expect(await sketches(page)).toMatchObject([{ origin: [0, 0, 0], curves: 1 }]);
}

/** Drags the arrow along x of the handles of the open page once the kernel says where they stand: the shift. */
async function dragAlongX(page: Page): Promise<number> {
  const { manipulator, shift } = await awaited(async () => {
    const now = await editing(page);
    return now.manipulator === null ? null : { manipulator: now.manipulator, shift: now.shift };
  });
  await dragArrowAlong(page, manipulator.origin, manipulator.x);
  await expect.poll(async () => (await editing(page)).shift[0]).toBeGreaterThan(shift[0]);
  await expect.poll(async () => (await editing(page)).status).toBe('ok');
  const moved = (await editing(page)).shift;
  expect(moved.slice(1)).toEqual([0, 0]);
  expect(Number.isInteger(moved[0]), `a whole step: ${moved[0]}`).toBe(true);
  // The handles follow the shift with the preview.
  await expect
    .poll(async () => ((await editing(page)).manipulator?.origin[0] ?? Number.NaN) - manipulator.origin[0])
    .toBeCloseTo((moved[0] - shift[0]) * manipulator.x[0], 6);
  return moved[0];
}

/** Applies the open page and waits for the model. */
async function accept(page: Page): Promise<void> {
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

test('a sketch is moved by a handle, and removing the feature takes the move back', async ({ page, kernel }) => {
  await circleOnTop(page, appUrl(kernel));
  await row(page, 'Sketch 1').click();
  await choose(page, 'transformSketch');
  expect((await editing(page)).result).toBe('move');
  const shift = await dragAlongX(page);
  // The preview draws the sketch where it will lie.
  const drawn = (await sketches(page)).map(({ feature }) => feature);
  await expect.poll(async () => (await editing(page)).changed).toEqual(drawn);
  await accept(page);

  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'transformSketch', status: 'ok' });
  const moved = await sketches(page);
  expect(moved).toHaveLength(1);
  expect(Math.abs(moved[0]?.origin[0] ?? 0)).toBeCloseTo(shift, 6);
  await expect(row(page, 'Transform Sketch 1').locator('.tree-note')).toHaveText('(moves Sketch 1)');

  // A double click opens the page again with the shift it has.
  await row(page, 'Transform Sketch 1').dblclick();
  await expect.poll(async () => (await editing(page)).shift[0]).toBe(shift);
  await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');

  await row(page, 'Transform Sketch 1').click();
  await page.keyboard.press('Delete');
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(1);
  expect(await sketches(page)).toMatchObject([{ origin: [0, 0, 0], curves: 1 }]);
});

test('a sketch is copied and pasted, dragged into place, edited as its own and kept without its source', async ({
  page,
  kernel,
}) => {
  await circleOnTop(page, appUrl(kernel));
  await row(page, 'Sketch 1').click();
  await page.keyboard.press('Control+c');
  await page.keyboard.press('Control+v');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('editFeature');
  expect((await editing(page)).result).toBe('copy');
  const shift = await dragAlongX(page);
  await accept(page);

  const both = await sketches(page);
  expect(both.map(({ curves }) => curves)).toEqual([1, 1]);
  expect(both[0]?.origin).toEqual([0, 0, 0]);
  expect(Math.abs(both[1]?.origin[0] ?? 0)).toBeCloseTo(shift, 6);
  await expect(row(page, 'Transform Sketch 1').locator('.tree-note')).toHaveText('(copy of Sketch 1)');

  // The copy opens in the sketcher with the circle of its source, and what is drawn there is only in the copy.
  await row(page, 'Transform Sketch 1').click({ button: 'right' });
  await page.locator('.ctx-menu [data-command="editSketch"]').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  const opened = await openSketchView(page);
  expect(opened.entities.map(({ geometry }) => geometry.type)).toEqual(['circle']);
  await addCircle(page, [0, 0], RADIUS / 2);
  await finishSketch(page);
  expect((await sketches(page)).map(({ curves }) => curves)).toEqual([1, 2]);

  // The copy needs nothing of its source: it stays as it is where the source is removed.
  await row(page, 'Sketch 1').click();
  await page.keyboard.press('Delete');
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(1);
  expect((await snapshot(page)).features[0]).toMatchObject({ type: 'transformSketch', status: 'ok' });
  const [left] = await sketches(page);
  expect(left?.curves).toBe(2);
  expect(Math.abs(left?.origin[0] ?? 0)).toBeCloseTo(shift, 6);
});

test('a linked copy follows its source and is not edited itself', async ({ page, kernel }) => {
  await circleOnTop(page, appUrl(kernel));
  await row(page, 'Sketch 1').click();
  await choose(page, 'transformSketch');
  await page.getByRole('radio', { name: 'Linked copy', exact: true }).click();
  await expect.poll(async () => (await editing(page)).result).toBe('link');
  await dragAlongX(page);
  await accept(page);
  await expect(row(page, 'Transform Sketch 1').locator('.tree-note')).toHaveText('(follows Sketch 1)');
  await row(page, 'Transform Sketch 1').click({ button: 'right' });
  await expect(page.locator('.ctx-menu [data-command="transformSketch"]')).toBeVisible();
  await expect(page.locator('.ctx-menu [data-command="editSketch"]')).toBeDisabled();
  await page.keyboard.press('Escape');

  // A second circle in the source appears in the linked copy as well.
  await row(page, 'Sketch 1').dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await settled(page);
  await addCircle(page, [0, 0], RADIUS / 2);
  const { points } = await openSketchView(page);
  expect(points.every(({ position }) => position.every((x) => Math.abs(x) <= RADIUS + SOLVED))).toBe(true);
  await finishSketch(page);
  expect((await sketches(page)).map(({ curves }) => curves)).toEqual([2, 2]);
  expect((await snapshot(page)).features.map(({ status }) => status)).toEqual(['ok', 'ok']);
});
