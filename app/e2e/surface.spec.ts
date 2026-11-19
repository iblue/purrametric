// Surfaces as a user meets them, against the real kernel: the loft of a part switched on its page from a solid to a
// surface and back, which keeps its side faces and loses or gains its caps; and a loft through open chains of curves
// picked in the 3D view, whose preview shows the side edges at the ends of the chains as fixed connectors. Every step
// is checked against what the kernel reported.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, clickObject, CURVE_SCAN_STEP, expect, openFile, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The faces of the frustum: two caps and four planar sides. */
const FRUSTUM_FACES = 6;
/** The faces of the frustum as a surface: its four sides without the caps. */
const FRUSTUM_SIDES = 4;
/** The faces of the loft through two chains of two lines each. */
const CHAIN_FACES = 2;
/** The lines of a chain picked in each sketch: two sides of its rectangle that share a corner. */
const CHAIN_LINES = 2;

/** Whether each body of the main view is a solid. */
async function solids(page: Page): Promise<readonly boolean[]> {
  return page.evaluate(() => (window.purrametric?.store.getState().views.Main.bodies ?? []).map((body) => body.solid));
}

/** The first curves of every sketch the open page shows as its input, `count` per sketch in the order of the sketch. */
async function inputCurves(page: Page, count: number): Promise<readonly (readonly number[])[]> {
  return page.evaluate((take) => {
    const state = window.purrametric?.store.getState();
    if (state?.mode.kind !== 'editFeature') throw new Error('a page of a feature is open');
    return state.views[state.mode.draft.reference].sketches.map((sketch) =>
      sketch.curves.slice(0, take).map((curve) => curve.entity),
    );
  }, count);
}

/** What the open page of a loft holds: its profile, what it builds, and which connectors of its preview are fixed. */
async function draftLoft(page: Page): Promise<{
  readonly profile: readonly number[];
  readonly result: string;
  readonly fixed: readonly boolean[] | null;
}> {
  return page.evaluate(() => {
    const { mode } = window.purrametric?.store.getState() ?? {};
    if (mode?.kind !== 'editFeature' || mode.draft.spec.type !== 'loft') {
      throw new Error('the page of a loft is open');
    }
    const { preview, spec } = mode.draft;
    const connectors = preview.status === 'shown' ? preview.connectors : null;
    return {
      profile: spec.profile,
      result: spec.result.type,
      fixed: connectors?.connectors.map((connector) => connector.fixed) ?? null,
    };
  });
}

/** Waits for the preview of the open page to show what the draft holds now. */
async function previewShown(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
}

/** Accepts the open page and waits for the model. */
async function accept(page: Page): Promise<void> {
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

test('a loft is switched to a surface and back, and lofted through open chains of curves', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(
    new URL('../../kernel/parts/loft/frustum-between-two-rectangles.part.json', import.meta.url),
  );
  await openFile(page, { name: 'loft.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(FRUSTUM_FACES);
  expect(await solids(page)).toEqual([true]);

  // Switched to a surface on its page: the operation goes, the sides stay without the caps.
  const loft = page.getByRole('treeitem', { name: 'Loft 1', exact: true });
  await loft.dblclick();
  await expect(page.getByRole('radiogroup', { name: 'Operation', exact: true })).toBeVisible();
  await page.getByRole('radio', { name: 'Surface', exact: true }).click();
  await expect(page.getByRole('radiogroup', { name: 'Operation', exact: true })).toHaveCount(0);
  expect((await draftLoft(page)).result).toBe('surface');
  await previewShown(page);
  await accept(page);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(FRUSTUM_SIDES);
  expect(await solids(page)).toEqual([false]);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'loft', status: 'ok' });

  // And back to a solid.
  await loft.dblclick();
  await page.getByRole('radio', { name: 'Solid', exact: true }).click();
  await previewShown(page);
  await accept(page);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(FRUSTUM_FACES);
  expect(await solids(page)).toEqual([true]);

  // Deleted, and built again as a surface through two lines of each rectangle, picked in the 3D view.
  await loft.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(0);
  await page.getByRole('button', { name: 'Loft', exact: true }).click();
  await page.getByRole('radio', { name: 'Surface', exact: true }).click();
  const chains = await inputCurves(page, CHAIN_LINES);
  expect(chains.map((chain) => chain.length)).toEqual([CHAIN_LINES, CHAIN_LINES]);
  for (const line of chains.flat()) {
    // The picks follow each other: every one moves the one pointer of the page.
    // oxlint-disable-next-line no-await-in-loop
    await clickObject(page, line, CURVE_SCAN_STEP);
  }
  expect((await draftLoft(page)).profile).toEqual(chains.flat());
  await previewShown(page);
  // The side edges through the ends of the chains are fixed, the one through the corner between them moves.
  expect((await draftLoft(page)).fixed).toEqual([true, false, true]);
  await accept(page);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(CHAIN_FACES);
  expect(await solids(page)).toEqual([false]);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'loft', status: 'ok' });
});
