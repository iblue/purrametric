// The complete study on a cantilever, from Face picks through accepting a result and re-opening its tree.

import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, bodies, choose, downloadPart, expect, openFile, settled, snapshot, test, viewShown } from './fixtures';
import { worldToPage } from './sketch';
import { cage } from './subd';

/** The standard box is 20 mm long in X and 10 mm on its two short sides. */
const BOX = new URL('../../kernel/parts/extrude/blind/box.part.json', import.meta.url);
const HALF_LENGTH = 10;
const HALF_WIDTH = 5;
const BOX_FACES = 6;
/** The box fits in an isometric frame this high, with some space on all sides. */
const FRAME_HEIGHT = 32;

/** Looks at the end of the bar from outside and picks the centre of its Face. */
async function pickEnd(page: Page, sign: -1 | 1): Promise<void> {
  const centre = [HALF_LENGTH * (1 + sign), HALF_WIDTH, HALF_WIDTH] as const;
  await page.evaluate(
    ({ origin, side }) => {
      window.purrametricViewer?.lookAt({ origin, x: [0, side, 0], y: [0, 0, 1], z: [side, 0, 0] });
    },
    { origin: centre, side: sign },
  );
  await viewShown(page);
  const at = await worldToPage(page, centre);
  await page.mouse.click(at.x, at.y);
}

/**
 * How long a test that runs a whole study may take, in ms. A study does a fixed amount of work, so a loaded machine
 * makes it longer and not coarser: the shortest one ends after half a minute on an idle machine, and this leaves it
 * six times as long.
 */
const STUDY_TEST = 180_000;

/** Chooses the shortest explicit budget, which still runs every stage of a study. */
async function setBudget(page: Page) {
  const time = page.getByRole('slider', { name: 'Computing time' });
  await expect(time).toHaveAttribute('aria-valuetext', '2 min');
  await time.press('Home');
  await time.press('ArrowRight');
  await expect(time).toHaveAttribute('aria-valuetext', '15 s');
  const loss = page.getByRole('slider', { name: 'Smoothing stiffness loss' });
  await loss.press('ArrowLeft');
  await expect(loss).toHaveAttribute('aria-valuetext', '2.5 %');
  await expect(page.getByText('Minimum feature size', { exact: true })).toBeVisible();
}

test('a topology study builds a second solid, plots both results and retains its inputs', async ({
  page,
  kernel,
}, info) => {
  test.setTimeout(STUDY_TEST);
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await openFile(page, { name: 'box.purr', mimeType: 'application/json', buffer: await readFile(BOX) });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await viewShown(page);
  const iso = await page.evaluate(() => window.purrametricViewer?.camera());
  if (!iso) throw new Error('an isometric view of the box');
  await choose(page, 'optimizeTopology');
  await setBudget(page);
  await expect(page.getByText('Maximize stiffness')).toBeVisible();
  const run = page.getByRole('button', { name: 'Run optimization' });
  const accept = page.locator('.pm-ok');
  await expect(run).toBeDisabled();
  await expect(accept).toBeDisabled();
  await expect(page.getByRole('slider', { name: 'Grid resolution' })).toHaveCount(0);
  await expect(page.getByRole('combobox', { name: 'Resolution' })).toHaveCount(0);
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('setup.png') });
  await page.getByRole('button', { name: /Fixtures/ }).click();
  await pickEnd(page, -1);
  await page.getByRole('button', { name: /Loads/ }).click();
  await pickEnd(page, 1);
  await expect(run).toBeEnabled();
  await page.evaluate((camera) => window.purrametricViewer?.setCamera(camera), {
    ...iso,
    target: [HALF_LENGTH, HALF_WIDTH, HALF_WIDTH] as const,
    height: FRAME_HEIGHT,
  });
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('loads.png') });
  await run.click();
  const progress = page.locator('.opt-progress');
  await expect(progress).toContainText('Est. remaining');
  await expect(progress.locator('strong')).toHaveText('Finding load paths');
  await expect(progress).toContainText(/Iteration \d+/);
  await expect(progress).toContainText('Change in compliance');
  await expect(progress.locator('.opt-scale').last()).toContainText('100%');
  await expect
    .poll(() =>
      page.evaluate(() => {
        const mode = window.purrametric?.store.getState().mode;
        if (mode?.kind !== 'editFeature' || mode.draft.preview.status !== 'pending') return 0;
        return mode.draft.preview.optimization?.mesh?.triangles.length ?? 0;
      }),
    )
    .toBeGreaterThan(0);
  await page.screenshot({ path: info.outputPath('progress.png') });
  await progress.getByRole('button', { name: 'Stop' }).click();
  await expect(progress).toBeHidden();
  await expect(accept).toBeDisabled();
  expect(await bodies(page)).toHaveLength(1);
  await run.click();
  const result = page.locator('.opt-results');
  await expect(result.or(page.locator('.pm-error').first())).toBeVisible();
  await expect(page.locator('.pm-error')).toHaveCount(0);
  await expect(result).toBeVisible();
  await expect(accept).toBeEnabled();
  const showCage = page.getByRole('checkbox', { name: 'Show control cage' });
  await showCage.check();
  await expect(page.locator('.opt-review')).toContainText('Final cage');
  const step = page.getByRole('slider', { name: 'Cage fitting step' });
  await step.press('Home');
  await expect(page.locator('.opt-review')).toContainText('Trial cage');
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('trial.png') });
  await showCage.uncheck();
  const legend = page.locator('.opt-legend');
  await expect(legend).toContainText('von Mises');
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('stress.png') });
  await legend.getByRole('button', { name: 'Displacement' }).click();
  await expect(legend).toContainText('Total displacement');
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('displacement.png') });
  await accept.click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await viewShown(page);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'optimizeTopology', status: 'ok' });
  const solids = await bodies(page);
  expect(solids.map((b) => b.solid)).toEqual([true, true]);
  const report = await page.evaluate(() => window.purrametric?.store.getState().part?.features.at(-1)?.optimization);
  if (!report) throw new Error('a regenerated study report');
  expect(report.mass / report.best.originalMass).toBeLessThanOrEqual(0.6);
  expect(report.best.stress).toBeGreaterThan(0);
  expect(report.best.displacement).toBeGreaterThan(0);
  expect(report.controlPoints).toBeGreaterThan(0);
  expect(report.volume).toBeGreaterThan(0);
  expect(report.stress999).toBeLessThanOrEqual(report.best.stress);
  expect(report.fixtureArea).toBeGreaterThan(0);
  expect(report.loadDisplacement).toBeGreaterThan(0);
  expect(report.history.length).toBeGreaterThan(1);
  await legend.getByRole('button', { name: 'Displacement' }).click();
  await expect(legend).toBeHidden();
  await downloadPart(page, info.outputPath('cantilever.purr'));
  const branch = page.locator('.tree-row').filter({ hasText: 'Optimize Topology' });
  await branch.locator('.tree-toggle').click();
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('accepted.png') });
  await page.locator('.tree-row').filter({ hasText: 'SubD result' }).dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  const opened = await cage(page);
  expect(opened.faces.length).toBeGreaterThan(0);
  expect(opened.error).toBeNull();
  expect(opened.findings.boundaryLoops).toEqual(0);
  await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await expect.poll(async () => (await bodies(page)).length).toBe(2);
  if ((await branch.getAttribute('aria-expanded')) === 'false') await branch.locator('.tree-toggle').click();
  const loads = page.locator('.tree-row').filter({ hasText: 'Loads' });
  await loads.locator('.tree-toggle').click();
  await page.locator('.tree-row').filter({ hasText: 'Force' }).click();
  await expect(page.getByRole('textbox', { name: 'Magnitude' })).toHaveValue('100');
  await expect(run).toBeEnabled();
  await expect(accept).toBeDisabled();
});

/** The disc before its chamfer, with concentric circles on Top. */
const RING = new URL('../../kernel/parts/chamfer/ring.part.json', import.meta.url);
const RING_FEATURES = 2;
const INNER_RADIUS = 5;
const OUTER_RADIUS = 10;
const THICKNESS = 4;
const RING_FACES = 4;
const REPEATS = 6;

/** The long leg of a 3-4-5 triangle is vertical. Both walls are visible. */
async function wheelView(page: Page): Promise<void> {
  const horizontal = 3 / 5;
  const vertical = 4 / 5;
  await page.evaluate(
    ({ origin, h, v, height }) => {
      const viewer = window.purrametricViewer;
      if (!viewer) throw new Error('an open viewer');
      viewer.lookAt({ origin, x: [1, 0, 0], y: [0, v, h], z: [0, -h, v] });
      viewer.setCamera({ ...viewer.camera(), target: origin, height: height });
    },
    { origin: [0, 0, THICKNESS / 2] as const, h: horizontal, v: vertical, height: FRAME_HEIGHT },
  );
  await viewShown(page);
}

test('rotational guides show the six sectors of a wheel under a moment', async ({ page, kernel }, info) => {
  test.setTimeout(STUDY_TEST);
  const part: { features: [{ hidden: boolean }, unknown, unknown]; rollback: number } = JSON.parse(
    await readFile(RING, 'utf8'),
  );
  part.features[0].hidden = true;
  const buffer = Buffer.from(
    JSON.stringify({ ...part, features: part.features.slice(0, RING_FEATURES), rollback: RING_FEATURES }),
  );
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await openFile(page, { name: 'wheel.purr', mimeType: 'application/json', buffer });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(RING_FACES);
  await wheelView(page);
  await choose(page, 'optimizeTopology');
  await setBudget(page);
  await page.getByRole('button', { name: /Shape constraints/ }).click();
  await page.getByRole('button', { name: 'Rotational symmetry', exact: true }).click();
  await expect
    .poll(() =>
      page.evaluate(
        () =>
          window.purrametric?.store
            .getState()
            .evaluations.optimizationGuides?.shown?.value.guides?.lines.filter((line) => line.mark === 'sector').length,
      ),
    )
    .toBe(REPEATS);
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('sectors.png') });
  await page.getByRole('button', { name: 'Extrusion', exact: true }).click();
  const pick = async (y: number, z: number) => {
    await viewShown(page);
    const at = await worldToPage(page, [0, y, z]);
    await page.mouse.click(at.x, at.y);
  };
  await page.getByRole('button', { name: /Fixtures/ }).click();
  await pick(INNER_RADIUS, THICKNESS / 2);
  await page.getByRole('button', { name: /Loads/ }).click();
  await page.getByRole('combobox', { name: 'Load', exact: true }).selectOption('torque');
  await pick(-OUTER_RADIUS, THICKNESS / 2);
  await page.getByRole('combobox', { name: 'Direction' }).selectOption('circle');
  await pick(-OUTER_RADIUS, THICKNESS);
  const run = page.getByRole('button', { name: 'Run optimization' });
  await expect(run).toBeEnabled();
  await page.screenshot({ path: info.outputPath('torque.png') });
  await run.click();
  const result = page.locator('.opt-results');
  await expect(result.or(page.locator('.pm-error').first())).toBeVisible();
  await expect(page.locator('.pm-error')).toHaveCount(0);
  await expect(result).toBeVisible();
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('wheel-stress.png') });
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await page.locator('.opt-legend').getByRole('button', { name: 'Stress', exact: true }).click();
  await viewShown(page);
  await page.screenshot({ path: info.outputPath('wheel.png') });
  const saved = info.outputPath('wheel.purr');
  await downloadPart(page, saved);
  await page.reload();
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await openFile(page, saved);
  await expect.poll(async () => (await bodies(page)).length).toBe(2);
  const solved = await page.evaluate(() => window.purrametric?.store.getState().part?.features.at(-1));
  expect(solved?.status).toMatchObject({ type: 'ok' });
  expect(solved?.spec).toMatchObject({
    study: {
      timeSeconds: 15,
      stiffnessLoss: 2.5,
      resolution: { type: 'adaptive' },
      shapes: [{ type: 'rotation', count: REPEATS }, { type: 'extrude' }],
      loads: [{ loading: { type: 'circle', edge: expect.any(Number) } }],
    },
  });
});

test('the test server can capture an unaccepted optimization from its bug dialog', async ({ page, kernel }) => {
  const refused = 400;
  const path = '/debug/bug-report';
  // A malformed report reaches the real endpoint without creating a report on disk.
  expect((await page.request.post(path, { data: {} })).status()).toBe(refused);
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await openFile(page, { name: 'box.purr', mimeType: 'application/json', buffer: await readFile(BOX) });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await choose(page, 'optimizeTopology');
  await setBudget(page);
  await page.getByRole('button', { name: 'Report a bug' }).click();
  const note = 'The selection in my study';
  await page.locator('.bug-note').fill(note);
  const directory = 'bug-reports/test';
  await page.route(path, (route) => route.fulfill({ body: directory }));
  const posted = page.waitForRequest(path);
  await page.getByRole('button', { name: 'Save report' }).click();
  const data: unknown = JSON.parse((await posted).postData() ?? 'null');
  expect(data).toMatchObject({ note, attempted: expect.stringContaining('optimizeTopology') });
  await expect(page.locator('.bug-written')).toContainText(directory);
});

test('an unfinished setup stays editable after reload, and a failed study can be saved and corrected', async ({
  page,
  kernel,
}, info) => {
  test.setTimeout(STUDY_TEST);
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await openFile(page, { name: 'box.purr', mimeType: 'application/json', buffer: await readFile(BOX) });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await viewShown(page);
  await choose(page, 'optimizeTopology');
  await setBudget(page);
  const save = page.getByRole('button', { name: 'Save setup', exact: true });
  const run = page.getByRole('button', { name: 'Run optimization' });
  await expect(run).toBeDisabled();
  await save.click();
  const editing = async () => (await snapshot(page)).mode;
  await expect.poll(editing).toBe('model');
  // The model appears as soon as the edit returns. Its queued autosave must finish before the page is discarded.
  await settled(page);
  await page.reload();
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const branch = page.locator('.tree-row').filter({ hasText: 'Optimize Topology' });
  await branch.locator('.tree-toggle').click();
  await page.getByText('Setup saved · Run to generate a body').click();
  await expect(run).toBeDisabled();
  await page.getByRole('button', { name: /Fixtures/ }).click();
  await pickEnd(page, -1);
  await page.getByRole('button', { name: /Loads/ }).click();
  await pickEnd(page, -1);
  await expect(run).toBeEnabled();
  await run.click();
  await expect(page.locator('.pm-error').first()).toBeVisible();
  await save.click();
  await expect.poll(editing).toBe('model');
  expect(await bodies(page)).toHaveLength(1);
  const saved = info.outputPath('setup.purr');
  await downloadPart(page, saved);
  await openFile(page, saved);
  await expect.poll(async () => (await bodies(page)).length).toBe(1);
  const study = await page.evaluate(() => window.purrametric?.store.getState().part?.features.at(-1));
  expect(study?.spec).toMatchObject({
    study: { deferred: true, fixtures: [[expect.any(Number)]], loads: [{ faces: [expect.any(Number)] }] },
  });
  await branch.dblclick();
  await expect(run).toBeEnabled();
  await page.getByRole('button', { name: /Loads/ }).click();
  await pickEnd(page, -1);
  await pickEnd(page, 1);
  await run.click();
  await expect(page.locator('.opt-results')).toBeVisible();
  await page.locator('.pm-ok').click();
  await expect.poll(editing).toBe('model');
  expect(await bodies(page)).toHaveLength(2);
  const current = await page.evaluate(() => window.purrametric?.store.getState().part?.features.at(-1));
  expect(current?.spec).toMatchObject({ study: { deferred: false } });
  expect(current?.optimization).toBeTruthy();
});
