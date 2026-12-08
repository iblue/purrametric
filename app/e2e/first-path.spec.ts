// The first path through every layer, as a user takes it: a new part, a sketch on the base plane Top, a rectangle,
// the sketch closed, its region picked, an extrusion blind by 10 mm that consumes and hides the sketch, the length
// changed to 20 mm with a preview (typed, then stepped by the wheel over its field), the sketch shown inside the
// extrusion and hidden again, the part named and downloaded, the page reloaded and the file opened again. Every step is
// checked against what the kernel reported (the part and the model views in the store), never against pixels.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { choosePreviewMode, appUrl, expect, openFile, type Snapshot, snapshot, test, viewShown } from './fixtures';

/** The length of the extrusion as the page proposes it, in mm. */
const FIRST_LENGTH = 10;

/** The length it is changed to, in mm. */
const SECOND_LENGTH = 20;

/** One notch of a mouse wheel turned away from the user, in pixels of `WheelEvent.deltaY`: a step up. */
const WHEEL_NOTCH_UP = -100;

/** The faces of a box: the extrusion of a rectangle. */
const BOX_FACES = 6;

/**
 * Where the rectangle is drawn, in pixels from the centre of the 3D view: two opposite corners right of and above
 * the centre, away from the origin and the axes the sketcher snaps to.
 */
const FIRST_CORNER = { x: 40, y: -40 } as const;
const SECOND_CORNER = { x: 160, y: -120 } as const;

/** How far the kernel's model may be from what a check expects, in mm: the meshes are sent as `f32`. */
const LENGTH_TOLERANCE = 1e-4;

/** How long the page may take to connect to the kernel, in ms: the worker compiles the module first. */
const CONNECT_TIMEOUT = 30_000;

/** The centre of the 3D view in page coordinates. */
async function viewCentre(page: Page): Promise<{ x: number; y: number }> {
  const box = await page.locator('section.viewport canvas').first().boundingBox();
  if (!box) {
    throw new Error('the 3D view has a canvas');
  }
  return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
}

/** Clicks the 3D view at an offset from its centre, after moving there, as a hand would. */
async function clickView(page: Page, offset: { readonly x: number; readonly y: number }): Promise<void> {
  const centre = await viewCentre(page);
  await page.mouse.move(centre.x + offset.x, centre.y + offset.y, { steps: 4 });
  await page.mouse.click(centre.x + offset.x, centre.y + offset.y);
}

/** Waits until the kernel has answered everything sent so far, then reads the store. */
async function settled(page: Page): Promise<Snapshot> {
  await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
  return snapshot(page);
}

/** What must be the same after saving and opening: everything but the numbers of the names, which are per session. */
function persistent(state: Snapshot) {
  return {
    features: state.features,
    bodies: state.bodies,
    faces: state.faces,
    regions: state.regions.length,
    top: state.top,
  };
}

/** Opens the page and waits for the kernel. */
async function start(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  await expect.poll(async () => (await snapshot(page)).features).toBeDefined();
}

test('a sketched rectangle becomes a box, changes its length and survives saving and opening', async ({
  page,
  kernel,
}, testInfo) => {
  await start(page, appUrl(kernel));

  // A new part.
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  expect((await settled(page)).features).toEqual([]);

  // A sketch on Top, the plane the page proposes when nothing is selected.
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  expect((await settled(page)).features).toEqual([
    { type: 'sketch', status: 'ok', plane: 'Top', length: null, hidden: false },
  ]);

  // A rectangle: two opposite corners; the kernel solves it and finds its region.
  await page.getByRole('button', { name: 'Rectangle', exact: true }).click();
  await clickView(page, FIRST_CORNER);
  await clickView(page, SECOND_CORNER);
  await expect.poll(async () => (await snapshot(page)).sketchRegions).toBe(1);

  // The sketch closed: the main view shows its region.
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const closed = await settled(page);
  expect(closed.regions).toHaveLength(1);
  expect(closed.features[0]?.status).toBe('ok');

  // The region picked in the 3D view, between the corners.
  await clickView(page, { x: (FIRST_CORNER.x + SECOND_CORNER.x) / 2, y: (FIRST_CORNER.y + SECOND_CORNER.y) / 2 });
  await expect.poll(async () => (await snapshot(page)).selection).toEqual(closed.regions);

  // Extrude, blind by the proposed length, previewed while the page is open, then applied.
  await page.getByRole('button', { name: 'Extrude', exact: true }).click();
  await expect(page.getByLabel('Depth')).toHaveValue(String(FIRST_LENGTH));
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  expect((await snapshot(page)).previewFaces).toBe(BOX_FACES);
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const extruded = await settled(page);
  // The extrusion consumes its sketch: hidden, the main view leaves its region out.
  expect(extruded.features).toEqual([
    { type: 'sketch', status: 'ok', plane: 'Top', length: null, hidden: true },
    { type: 'extrude', status: 'ok', plane: null, length: FIRST_LENGTH, hidden: false },
  ]);
  expect(extruded.regions).toEqual([]);
  expect(extruded.bodies).toBe(1);
  expect(extruded.faces).toBe(BOX_FACES);
  expect(extruded.facesOfBodies).toBe(BOX_FACES);
  expect(extruded.top).toBeCloseTo(FIRST_LENGTH, -Math.log10(LENGTH_TOLERANCE));
  const row = page.getByRole('treeitem', { name: 'Extrude 1', exact: true });
  await expect(row).toBeVisible();
  await expect(row.locator('.tree-err')).toHaveCount(0);
  // The tree holds the sketch inside the extrusion, closed.
  const sketchRow = page.getByRole('treeitem', { name: 'Sketch 1', exact: true });
  await expect(sketchRow).toHaveCount(0);
  await expect(row).toHaveAttribute('aria-expanded', 'false');

  // The length changed to 20 on the feature's page, typed one short and stepped up a millimetre by the wheel over the
  // field: the preview follows, OK applies it.
  await row.dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('editFeature');
  const depth = page.getByLabel('Depth');
  await depth.fill(String(SECOND_LENGTH - 1));
  await depth.hover();
  await page.mouse.wheel(0, WHEEL_NOTCH_UP);
  await expect(depth).toHaveValue(String(SECOND_LENGTH));
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  const previewed = await settled(page);
  expect(previewed.previewFaces).toBe(BOX_FACES);
  expect(previewed.features[1]?.length).toBe(FIRST_LENGTH);
  // Ghost is an overlay on the applied box; None makes no preview requests and Full renders the proposed box.
  const previewMode = page.getByRole('combobox', { name: 'Preview', exact: true });
  await expect(previewMode).toHaveText('Ghost');
  const modelCanvas = page.locator('section.viewport canvas').first();
  await page.addStyleTag({ content: 'section.viewport canvas.overlay { opacity: 0; }' });
  await viewShown(page);
  const ghostImage = await modelCanvas.screenshot({ path: testInfo.outputPath('ghost.png') });
  await choosePreviewMode(page, 'None');
  const previewRequests = () =>
    page.evaluate(
      () => window.purrametric?.store.getState().requestLog.filter((entry) => entry.type === 'preview').length ?? 0,
    );
  const beforeNone = await previewRequests();
  await depth.fill(String(SECOND_LENGTH + 1));
  await depth.fill(String(SECOND_LENGTH));
  expect(await previewRequests()).toBe(beforeNone);
  expect((await snapshot(page)).preview).toBe('none');
  await viewShown(page);
  const noneImage = await modelCanvas.screenshot({ path: testInfo.outputPath('none.png') });
  expect(ghostImage.equals(noneImage)).toBe(false);
  await choosePreviewMode(page, 'Full');
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await viewShown(page);
  const fullImage = await modelCanvas.screenshot({ path: testInfo.outputPath('full.png') });
  expect(fullImage.equals(noneImage)).toBe(false);
  expect(fullImage.equals(ghostImage)).toBe(false);
  await testInfo.attach('ghost-preview', { body: ghostImage, contentType: 'image/png' });
  await testInfo.attach('full-preview', { body: fullImage, contentType: 'image/png' });
  await choosePreviewMode(page, 'Ghost');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const changed = await settled(page);
  expect(changed.features[1]).toEqual({
    type: 'extrude',
    status: 'ok',
    plane: null,
    length: SECOND_LENGTH,
    hidden: false,
  });
  expect(changed.faces).toBe(BOX_FACES);
  expect(changed.top).toBeCloseTo(SECOND_LENGTH, -Math.log10(LENGTH_TOLERANCE));

  expect(changed.notices).toEqual([]);

  // The consumed sketch shown from its context menu inside the opened extrusion, to go on working with it, and hidden
  // again: the main view shows its region and leaves it out again, the body stays.
  await row.locator('.tree-toggle').click();
  await expect(sketchRow).toBeVisible();
  await sketchRow.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Show sketch' }).click();
  await expect.poll(async () => (await settled(page)).features[0]?.hidden).toBe(false);
  expect((await settled(page)).regions).toHaveLength(1);
  await sketchRow.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Hide sketch' }).click();
  await expect.poll(async () => (await settled(page)).features[0]?.hidden).toBe(true);
  const hidden = await settled(page);
  expect(hidden.regions).toEqual([]);
  expect(hidden.faces).toBe(BOX_FACES);

  // While the extrusion is edited, its hidden sketch is shown in the source view, and its region is highlighted from
  // there.
  await row.dblclick();
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  const baseRegions = () =>
    page.evaluate(() =>
      (window.purrametric?.store.getState().views.Base.sketches ?? []).flatMap((sketch) => sketch.regions),
    );
  await expect.poll(async () => (await baseRegions()).length).toBe(1);
  const sourceRegion = page.getByRole('listbox', { name: 'Regions', exact: true }).getByRole('option');
  // The pointer leaves the row first: a hovered row lights what its feature was made from, the region included.
  await page
    .getByRole('listbox', { name: 'Regions', exact: true })
    .locator('..')
    .hover({ position: { x: 0, y: 0 } });
  await expect.poll(() => page.evaluate(() => window.purrametric?.store.getState().hover ?? null)).toBeNull();
  await viewShown(page);
  const beforeHover = await modelCanvas.screenshot();
  await sourceRegion.hover();
  await expect.poll(() => page.evaluate(() => window.purrametric?.store.getState().hover ?? null)).not.toBeNull();
  await viewShown(page);
  const hoveredImage = await modelCanvas.screenshot({ path: testInfo.outputPath('hover.png') });
  expect(hoveredImage.equals(beforeHover)).toBe(false);
  await testInfo.attach('hidden-region-hover', { body: hoveredImage, contentType: 'image/png' });
  await page.locator('.pm-cancel').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');

  // Downloaded as a file, named first, since the part has no name yet.
  expect((await snapshot(page)).document).toEqual({ name: null, stored: false });
  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Download', exact: true }).click();
  await page.getByRole('textbox', { name: 'Name', exact: true }).fill('Plate');
  await page.getByRole('dialog').getByRole('button', { name: 'Download', exact: true }).click();
  const file = testInfo.outputPath('part.purr');
  await (await download).saveAs(file);
  expect((await download).suggestedFilename()).toBe('Plate.purr');
  expect(JSON.parse(await readFile(file, 'utf8'))).toMatchObject({ format: 'purrametric-part' });
  expect((await snapshot(page)).document).toEqual({ name: 'Plate', stored: false });

  // Reloaded: a new session restores the part from the autosave, with its name.
  await start(page, appUrl(kernel));
  await expect.poll(async () => persistent(await settled(page))).toEqual(persistent(hidden));
  expect((await snapshot(page)).document).toEqual({ name: 'Plate', stored: false });

  // A new part, unnamed, then the file opened: the same part again, named after the file.
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  expect((await settled(page)).features).toEqual([]);
  expect((await snapshot(page)).document).toEqual({ name: null, stored: false });
  await openFile(page, file);
  await expect.poll(async () => persistent(await settled(page))).toEqual(persistent(hidden));
  expect((await snapshot(page)).notices).toEqual(['opened']);
  expect((await snapshot(page)).document).toEqual({ name: 'part', stored: false });
});
