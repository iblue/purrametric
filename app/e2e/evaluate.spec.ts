// The tools of the Evaluate tab as a user meets them, against the real kernel, on a cube with every edge rounded: each
// tool once on, its answer from the kernel checked and the view kept as a screenshot. Switching on an analysis of the
// faces or a look must not block the page: its shaders compile in the background.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, choose, expect, snapshot, test } from './fixtures';

// The analyses and the looks are switched on over the full shading, whose programs must not block the page.
test.use({ rendering: 'full' });

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;

/** How long the kernel may take for an evaluation of the whole cube, in ms. */
const EVALUATION_TIMEOUT = 30_000;

/**
 * The longest task the page may run while an analysis or a look is switched on, in ms: the browser's own threshold of a
 * long task is 50 ms; a shader that is compiled or linked on the main thread takes hundreds.
 */
const LONG_TASK_MS = 50;

/** The cube with every edge rounded: planar, cylindrical and spherical faces, and tangent edges between them. */
const PART = new URL('../../kernel/parts/fillet/every-edge-of-a-cube.part.json', import.meta.url);

declare global {
  interface Window {
    /** The durations of the long tasks the page ran since the observer started, in ms. */
    longTasks?: number[];
  }
}

/** Starts recording the long tasks of the page. */
async function recordLongTasks(page: Page): Promise<void> {
  await page.addInitScript(() => {
    window.longTasks = [];
    new PerformanceObserver((list) => {
      for (const entry of list.getEntries()) {
        window.longTasks?.push(entry.duration);
      }
    }).observe({ type: 'longtask', buffered: true });
  });
}

/** The long tasks recorded so far, and forgets them. */
async function takeLongTasks(page: Page): Promise<number[]> {
  return page.evaluate(() => window.longTasks?.splice(0) ?? []);
}

/** Whether the page's WebGL compiles shaders in parallel, so that no query of a program waits for the compiler. */
async function compilesInParallel(page: Page): Promise<boolean> {
  return page.evaluate(
    () => document.createElement('canvas').getContext('webgl2')?.getExtension('KHR_parallel_shader_compile') != null,
  );
}

/** Whether the evaluation of a kind has an answer of the kernel, without a refusal. */
async function evaluated(page: Page, kind: string): Promise<string> {
  return page.evaluate((asked) => {
    const evaluations: Record<string, { pending: boolean; value: unknown; error: unknown } | null> =
      window.purrametric?.store.getState().evaluations ?? {};
    const evaluation = evaluations[asked];
    if (!evaluation) return 'none';
    if (evaluation.pending) return 'pending';
    return evaluation.value !== null ? 'answered' : 'refused';
  }, kind);
}

/** Opens a tool of the Evaluate tab by the id of its command. */
async function openTool(page: Page, command: string): Promise<void> {
  await choose(page, command);
}

test('every Evaluate tool works on a rounded cube, and analyses switch on without blocking the page', async ({
  page,
  kernel,
}, testInfo) => {
  await recordLongTasks(page);
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(PART);
  await page.getByRole('tab', { name: 'Evaluate', exact: true }).click();
  // The part is opened through the store, which the development build exposes: the dialogs are tested elsewhere.
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'cube'), content.toString());
  await expect.poll(async () => (await snapshot(page)).faces).toBeGreaterThan(6);
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  const faces = await page.evaluate(() => [...(window.purrametric?.store.getState().views.Main.faces.keys() ?? [])]);
  const shoot = async (name: string) => {
    const path = testInfo.outputPath(`${name}.png`);
    await page.locator('section.viewport').screenshot({ path });
    await testInfo.attach(name, { path, contentType: 'image/png' });
  };
  const parallel = await compilesInParallel(page);
  await takeLongTasks(page);

  await openTool(page, 'zebra');
  await page.waitForTimeout(1000);
  const zebraTasks = await takeLongTasks(page);
  await shoot('zebra');

  await openTool(page, 'draft');
  await shoot('draft');

  await openTool(page, 'curvature');
  await expect.poll(() => evaluated(page, 'curvatureMap'), { timeout: EVALUATION_TIMEOUT }).toBe('answered');
  await shoot('curvature');

  await openTool(page, 'section');
  await page.getByRole('radio', { name: 'Right', exact: true }).click();
  await shoot('section');
  // The section and the curvature map are switched off from the view, where their names stand while they are on.
  await page.locator('.hud-chip').getByRole('button', { name: 'Switch off' }).first().click();
  await page.locator('.hud-chip').getByRole('button', { name: 'Switch off' }).first().click();
  await expect(page.locator('.hud-chip')).toHaveCount(0);

  await openTool(page, 'continuity');
  await expect.poll(() => evaluated(page, 'continuity'), { timeout: EVALUATION_TIMEOUT }).toBe('answered');
  await expect(page.getByRole('table', { name: 'Edges' })).toBeVisible();
  await shoot('continuity');

  await page.evaluate((picked) => window.purrametric?.actions.select(picked), faces.slice(0, 2));
  await openTool(page, 'measure');
  await expect.poll(() => evaluated(page, 'measure'), { timeout: EVALUATION_TIMEOUT }).toBe('answered');
  await expect(page.getByRole('table', { name: 'Between both' })).toBeVisible();
  await shoot('measure');

  // A circular edge of a round: its comb has teeth of the same length, 1/r.
  await page.evaluate(() => {
    const view = window.purrametric?.store.getState().views.Main;
    const arc = [...(view?.faces.values() ?? [])].flatMap((face) => face.edges).find((edge) => edge.curve === 'circle');
    window.purrametric?.actions.select(arc === undefined ? [] : [arc.edge]);
  });
  await openTool(page, 'comb');
  await expect.poll(() => evaluated(page, 'comb'), { timeout: EVALUATION_TIMEOUT }).toBe('answered');
  await shoot('comb');

  await page.evaluate(() => window.purrametric?.actions.select([]));
  await openTool(page, 'appearance');
  await takeLongTasks(page);
  await page.getByRole('tab', { name: 'Glass', exact: true }).click();
  await page.getByRole('button', { name: /Glass, tinted/ }).click();
  await page.waitForTimeout(1000);
  const appearanceTasks = await takeLongTasks(page);
  // A look of the library is applied at once: the part stores it, and it comes back with the part after a reload.
  const looks = () => page.evaluate(() => window.purrametric?.store.getState().views.Main.looks.size ?? 0);
  await expect.poll(looks).toBe(faces.length);
  await shoot('appearance');

  await page.reload();
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  await expect.poll(looks).toBe(faces.length);

  testInfo.annotations.push({
    type: 'long tasks',
    description: `zebra ${JSON.stringify(zebraTasks)}, appearance ${JSON.stringify(appearanceTasks)}`,
  });
  // Without parallel compilation, a query of a program waits for the compiler in the frame after its request; that is
  // the browser's limit, not the viewer's.
  if (parallel) {
    expect(zebraTasks.filter((duration) => duration > LONG_TASK_MS)).toEqual([]);
    expect(appearanceTasks.filter((duration) => duration > LONG_TASK_MS)).toEqual([]);
  }
});
