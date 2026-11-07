// The chamfer as a user meets it, against the real kernel: an edge of a box picked in the 3D view, the feature started
// from its context menu, a value changed, the kind of its measure changed, its sides swapped in the preview, confirmed,
// saved and opened again, undone and redone, and rolled back over. Every step is checked against what the kernel reported.
import { readFile, writeFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, choosePreviewMode, expect, moveToFeature, snapshot, startDrag, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The scan for an edge of the box: pixels either side of the middle of the view, and between two probes. */
const SCAN_REACH = 320;
const SCAN_STEP = 6;
/** The faces of the box before the chamfer, and after it with one more. */
const BOX_FACES = 6;
const CHAMFERED_FACES = BOX_FACES + 1;

/** What the page holds of the measure of the first set of the open chamfer. */
async function draftMeasure(page: Page): Promise<unknown> {
  return page.evaluate(() => {
    const { mode } = window.purrametric?.store.getState() ?? {};
    return mode?.kind === 'editFeature' && mode.draft.spec.type === 'chamfer' ? mode.draft.spec.sets[0]?.measure : null;
  });
}

/** Waits for the preview of the open page to show what the draft holds now. */
async function previewShown(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
}

/** Moves the pointer over the view until it hovers an edge; returns where. */
async function pointAtAnEdge(page: Page): Promise<{ readonly x: number; readonly y: number }> {
  const found = await page.evaluate(
    ({ reach, step }) => {
      const app = window.purrametric;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const bounds = overlay.getBoundingClientRect();
      const state = app.store.getState();
      const edges = new Set(
        [...state.views.Main.faces.values()].flatMap((face) => face.edges.map((edge) => edge.edge)),
      );
      for (let dy = -reach; dy <= reach; dy += step) {
        for (let dx = -reach; dx <= reach; dx += step) {
          const at = { x: bounds.x + bounds.width / 2 + dx, y: bounds.y + bounds.height / 2 + dy };
          overlay.dispatchEvent(
            new PointerEvent('pointermove', { bubbles: true, pointerId: 1, clientX: at.x, clientY: at.y }),
          );
          const hover = app.store.getState().hover;
          if (hover !== null && edges.has(hover)) return at;
        }
      }
      return null;
    },
    { reach: SCAN_REACH, step: SCAN_STEP },
  );
  if (found === null) throw new Error('an edge of the box in the view');
  return found;
}

test('a chamfer is placed on an edge, measured, swapped, saved, opened, undone and rolled back', async ({
  page,
  kernel,
}, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(new URL('../../kernel/parts/extrude/blind/box.part.json', import.meta.url));
  const chooser = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await chooser).setFiles({ name: 'box.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);

  // Placed on an edge from its context menu.
  const edge = await pointAtAnEdge(page);
  await page.mouse.click(edge.x, edge.y, { button: 'right' });
  await page.getByRole('menuitem', { name: 'Chamfer', exact: true }).click();
  expect(await draftMeasure(page)).toEqual({ type: 'equal', width: 1 });
  await previewShown(page);
  await expect(page.getByRole('combobox', { name: 'Preview', exact: true })).toHaveText('Ghost');
  expect((await snapshot(page)).faces, 'the ghost keeps the model as it was').toBe(BOX_FACES);

  // A value, which the preview follows; one that cannot be taken is marked and leaves the preview as it is.
  await page.getByRole('textbox', { name: 'Offset', exact: true }).fill('2');
  expect(await draftMeasure(page)).toEqual({ type: 'equal', width: 2 });
  await previewShown(page);
  await page.getByRole('textbox', { name: 'Offset', exact: true }).fill('-1');
  await expect(page.getByRole('textbox', { name: 'Offset', exact: true })).toHaveAttribute('aria-invalid', 'true');
  expect(await draftMeasure(page)).toEqual({ type: 'equal', width: 2 });
  await page.getByRole('textbox', { name: 'Offset', exact: true }).fill('2');

  // The kinds of the measure keep what they can.
  const kind = page.getByRole('combobox', { name: 'Measure', exact: true });
  await kind.selectOption('offsetAngle');
  await previewShown(page);
  const angle = page.getByRole('textbox', { name: 'Angle', exact: true });
  await angle.fill('90');
  await expect(angle).toHaveAttribute('aria-invalid', 'true');
  await angle.fill('30');
  await expect(angle).toHaveAttribute('aria-invalid', 'false');
  await previewShown(page);
  await kind.selectOption('twoOffsets');
  expect(await draftMeasure(page)).toEqual({ type: 'twoOffsets', first: 2, second: 2, flip: false });
  await page.getByRole('textbox', { name: 'Offset 2', exact: true }).fill('4');
  await previewShown(page);

  // The side shows in the full preview.
  await choosePreviewMode(page, 'Full');
  await previewShown(page);
  await page.addStyleTag({ content: 'section.viewport canvas.overlay { opacity: 0; }' });
  const canvas = page.locator('section.viewport canvas').first();
  const plain = await canvas.screenshot({ path: testInfo.outputPath('plain.png') });
  await page.getByRole('button', { name: 'Swap sides', exact: true }).click();
  expect(await draftMeasure(page)).toEqual({ type: 'twoOffsets', first: 2, second: 4, flip: true });
  await previewShown(page);
  await expect
    .poll(async () => (await canvas.screenshot({ path: testInfo.outputPath('swapped.png') })).equals(plain), {
      message: 'the other side of the chord shows',
    })
    .toBe(false);

  // Confirmed, saved and opened again.
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const built = await snapshot(page);
  expect(built.features.at(-1)).toMatchObject({ type: 'chamfer', status: 'ok' });
  expect(built.faces).toBe(CHAMFERED_FACES);
  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Save', exact: true }).click();
  const file = testInfo.outputPath('chamfer.purr');
  await (await download).saveAs(file);
  const saved = await readFile(file);
  await writeFile(testInfo.outputPath('chamfer.json'), saved);
  const reopen = page.waitForEvent('filechooser');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await (await reopen).setFiles({ name: 'chamfer.purr', mimeType: 'application/json', buffer: saved });
  await expect.poll(async () => (await snapshot(page)).features.at(-1)?.type).toBe('chamfer');
  await expect.poll(async () => (await snapshot(page)).faces).toBe(CHAMFERED_FACES);

  // Opened on its page again with what it holds.
  await page.getByRole('treeitem', { name: 'Chamfer 1', exact: true }).dblclick();
  expect(await draftMeasure(page)).toEqual({ type: 'twoOffsets', first: 2, second: 4, flip: true });
  await previewShown(page);
  await page.locator('.pm-cancel').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');

  // Removed and back by undo and redo.
  await page.getByRole('treeitem', { name: 'Chamfer 1', exact: true }).click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(CHAMFERED_FACES);

  // Rolled back over and forward.
  const bar = page.getByRole('separator', { name: 'Rollback bar' });
  await startDrag(page, bar);
  await moveToFeature(page, 2);
  await page.mouse.up();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await startDrag(page, bar);
  await moveToFeature(page, 2, true);
  await page.mouse.up();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(CHAMFERED_FACES);
});
