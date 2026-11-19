// Delete Face and Delete Body as a user meets them, against the real kernel: a box whose top was deleted is opened as
// an open sheet, the feature is opened on its page and deleted, a face is deleted again by picking it in the 3D view,
// the body that remains is deleted, and the last step is undone. Every step is checked against what the kernel
// reported.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, AREA_SCAN_STEP, expect, openFile, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** The faces of the box, and of the box without one of them. */
const BOX_FACES = 6;
const OPEN_BOX_FACES = 5;
/** How far either side of the middle of the view the scan for a face probes, in pixels. */
const SCAN_REACH = 200;

/** Whether each body of the main view is a solid. */
async function solids(page: Page): Promise<readonly boolean[]> {
  return page.evaluate(() => (window.purrametric?.store.getState().views.Main.bodies ?? []).map((body) => body.solid));
}

/** What the draft of the open page holds as its parameters and its display mode. */
async function draft(page: Page): Promise<{ readonly spec: unknown; readonly previewMode: string } | null> {
  return page.evaluate(() => {
    const { mode } = window.purrametric?.store.getState() ?? {};
    return mode?.kind === 'editFeature' ? { spec: mode.draft.spec, previewMode: mode.draft.previewMode } : null;
  });
}

/** Picks a face of the model the open page builds on: moves the pointer over the view until it hovers one, and clicks. */
async function clickAnyFace(page: Page): Promise<void> {
  const found = await page.evaluate(
    ({ reach, pace }) => {
      const app = window.purrametric;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const bounds = overlay.getBoundingClientRect();
      for (let dy = -reach; dy <= reach; dy += pace) {
        for (let dx = -reach; dx <= reach; dx += pace) {
          const at = { x: bounds.x + bounds.width / 2 + dx, y: bounds.y + bounds.height / 2 + dy };
          overlay.dispatchEvent(
            new PointerEvent('pointermove', { bubbles: true, pointerId: 1, clientX: at.x, clientY: at.y }),
          );
          const state = app.store.getState();
          const view = state.views[state.mode.kind === 'editFeature' ? state.mode.draft.reference : 'Main'];
          if (state.hover !== null && view.faces.has(state.hover)) return at;
        }
      }
      return null;
    },
    { reach: SCAN_REACH, pace: AREA_SCAN_STEP },
  );
  if (found === null) throw new Error('a face in the view');
  await page.mouse.click(found.x, found.y);
}

/** Accepts the open page and waits for the model. */
async function accept(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

test('a face and then the body are deleted by picking them, and the features open on their pages', async ({
  page,
  kernel,
}) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(new URL('../../kernel/parts/delete/box-without-its-top.part.json', import.meta.url));
  await openFile(page, { name: 'box.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(OPEN_BOX_FACES);
  expect(await solids(page)).toEqual([false]);

  // Opened on its page: one face, and the result in full, since a ghost has nothing new to show.
  const feature = page.getByRole('treeitem', { name: 'Delete face 1', exact: true });
  await feature.dblclick();
  expect(await draft(page)).toMatchObject({ spec: { type: 'deleteFace' }, previewMode: 'full' });
  await expect(page.getByRole('listbox', { name: 'Faces', exact: true }).getByRole('option')).toHaveCount(1);
  await page.locator('.pm-cancel').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');

  // Deleted as a feature: the box is whole and a solid again.
  await feature.click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Delete feature', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  expect(await solids(page)).toEqual([true]);

  // A face picked in the view goes: what remains is a sheet.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await page.getByRole('button', { name: 'Delete face', exact: true }).click();
  await clickAnyFace(page);
  await accept(page);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(OPEN_BOX_FACES);
  expect(await solids(page)).toEqual([false]);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'deleteFace', status: 'ok' });

  // The body, picked by one of its faces, goes as a whole; undone, the sheet is back.
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();
  await page.getByRole('button', { name: 'Delete body', exact: true }).click();
  await clickAnyFace(page);
  await accept(page);
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(0);
  expect((await snapshot(page)).features.at(-1)).toMatchObject({ type: 'deleteBody', status: 'ok' });
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).faces).toBe(OPEN_BOX_FACES);
});
