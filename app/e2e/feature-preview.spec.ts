// Feature previews keep the sharp input shaded and pickable; the new faces of the proposal are a separate ghost over it.
import { readFile } from 'node:fs/promises';

import { appUrl, choosePreviewMode, expect, snapshot, test } from './fixtures';

/** A worker may compile its module on the first connection. */
const CONNECT_TIMEOUT = 30_000;
/** A sparse scan across the fitted block crosses original and proposed edge projections. */
const SCAN_HALF_WIDTH = 240;
const SCAN_ROW_OFFSET = 60;
const SCAN_STEP = 8;
/** The fillet rounds the four sides of the lid's rim, each with one blend. */
const BLENDS_OF_THE_LID = 4;

test('None and Ghost keep the original input and only its edges can be picked', async ({ page, kernel }, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(new URL('../../kernel/parts/fillet/lid-of-a-block.part.json', import.meta.url));
  const chooser = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await chooser).setFiles({ name: 'original.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).features.length).toBe(3);
  await page.getByRole('treeitem', { name: 'Fillet 1', exact: true }).dblclick();
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  const mode = page.getByRole('combobox', { name: 'Preview', exact: true });
  await expect(mode).toHaveText('Ghost');
  const input = await page.evaluate(() => {
    const state = window.purrametric?.store.getState();
    if (state?.mode.kind !== 'editFeature' || state.mode.draft.preview.status !== 'shown')
      throw new Error('a shown preview');
    return {
      source: state.mode.draft.reference,
      faces: state.views.Base.faces.size,
      edges: [...new Set([...state.views.Base.faces.values()].flatMap((face) => face.edges.map((edge) => edge.edge)))],
      changed: state.mode.draft.preview.changedObjects.length,
      previewFaces: state.views.Preview.faces.size,
    };
  });
  expect(input.source).toBe('Base');
  expect(input.faces).toBe(6);
  expect(input.edges).toHaveLength(12);
  expect(input.changed, 'only the blends, not the faces they trim').toBe(BLENDS_OF_THE_LID);
  expect(input.previewFaces).toBeGreaterThan(input.changed);
  await page.addStyleTag({ content: 'section.viewport canvas.overlay { opacity: 0; }' });
  const canvas = page.locator('section.viewport canvas').first();
  await choosePreviewMode(page, 'None');
  const before = await page.evaluate(
    () => window.purrametric?.store.getState().requestLog.filter((entry) => entry.type === 'preview').length,
  );
  const none = await canvas.screenshot({ path: testInfo.outputPath('original-none.png') });
  expect(await page.evaluate(() => window.purrametric?.store.getState().mode)).toMatchObject({
    draft: { reference: 'Base', previewMode: 'none' },
  });
  expect(
    await page.evaluate(
      () => window.purrametric?.store.getState().requestLog.filter((entry) => entry.type === 'preview').length,
    ),
  ).toBe(before);
  await choosePreviewMode(page, 'Ghost');
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  const ghost = await canvas.screenshot({ path: testInfo.outputPath('original-ghost.png') });
  expect(ghost.equals(none)).toBe(false);
  const scan = await page.evaluate(
    ({ halfWidth, rowOffset, step }) => {
      const app = window.purrametric;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const bounds = overlay.getBoundingClientRect();
      const source = app.store.getState().views.Base;
      const original = new Set([
        ...source.faces.keys(),
        ...[...source.faces.values()].flatMap((face) => face.edges.map((edge) => edge.edge)),
      ]);
      const originalEdges = new Set([...source.faces.values()].flatMap((face) => face.edges.map((edge) => edge.edge)));
      let edgeHits = 0;
      const foreign: number[] = [];
      for (const row of [-rowOffset, 0, rowOffset]) {
        for (let x = -halfWidth; x <= halfWidth; x += step) {
          overlay.dispatchEvent(
            new PointerEvent('pointermove', {
              bubbles: true,
              pointerId: 1,
              clientX: bounds.x + bounds.width / 2 + x,
              clientY: bounds.y + bounds.height / 2 + row,
            }),
          );
          const name = app.store.getState().hover;
          if (name !== null && !original.has(name)) foreign.push(name);
          if (name !== null && originalEdges.has(name)) edgeHits++;
        }
      }
      return { edgeHits, foreign };
    },
    { halfWidth: SCAN_HALF_WIDTH, rowOffset: SCAN_ROW_OFFSET, step: SCAN_STEP },
  );
  expect(scan.foreign).toEqual([]);
  expect(scan.edgeHits).toBeGreaterThan(0);
  await choosePreviewMode(page, 'Full');
  const full = await canvas.screenshot({ path: testInfo.outputPath('full.png') });
  expect(full.equals(ghost)).toBe(false);
});
