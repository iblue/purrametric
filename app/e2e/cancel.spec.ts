// Cancelling a long operation of the native kernel from the busy badge, as a user meets it: the edit of a fillet to
// 8 mm on the bottom edge of a blind hole in a threaded cup, whose page first reads the input of the feature and then
// previews the edit, which takes seconds. Whichever of the two runs when the user clicks Cancel, the badge ends at once,
// the preview is not computed, and the session goes on with the part as it was.
import { readFile } from 'node:fs/promises';

import { appUrl, expect, snapshot, test } from './fixtures';

/** How long the page may stay busy after the click, in ms: the kernel stops at its next check, which lies far below. */
const STOPPED_WITHIN_MS = 3000;

/** How long opening the cup may take, in ms: it regenerates the thread and meshes it finely, a few seconds. */
const OPENED_WITHIN_MS = 60_000;

/** The radius of the fillet of the part as it is saved, in mm. */
const SAVED_RADIUS = 3;

/** The radius the edit asks for, in mm, whose preview takes seconds. */
const EDITED_RADIUS = 8;

test('the busy badge cancels the opening of a slow feature page of the native kernel, and the session goes on', async ({
  page,
  kernel,
}) => {
  test.skip(kernel !== 'http', 'the worker is ended instead, which restores the part');
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const content = await readFile(new URL('files/threaded-cup-with-a-hole.part.json', import.meta.url), 'utf8');
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'cup'), content);
  await expect.poll(async () => (await snapshot(page)).busy, { timeout: OPENED_WITHIN_MS }).toBe(false);
  await page.evaluate((radius) => {
    const app = window.purrametric;
    if (!app) throw new Error('the app on the window');
    const state = app.store.getState();
    const features = state.part?.features ?? [];
    const fillet = features.at(-1);
    const extrudes = features.filter((feature) => feature.spec.type === 'extrude').map((feature) => feature.name);
    const faces = (role: string) =>
      [...state.names]
        .filter(([, body]) => body.type === 'created' && body.creator === extrudes[1] && body.role === role)
        .map(([id]) => id);
    const [side, end] = [faces('Side'), faces('End')];
    const bottom = [...state.names].find(
      ([, body]) =>
        body.type === 'edge' && body.faces.some((f) => side.includes(f)) && body.faces.some((f) => end.includes(f)),
    )?.[0];
    const set = fillet?.spec.type === 'fillet' ? fillet.spec.sets[0] : undefined;
    if (fillet?.spec.type !== 'fillet' || set === undefined || bottom === undefined) {
      throw new Error('the fillet of the cup and the bottom edge of its hole');
    }
    app.actions.beginFeature(
      { ...fillet.spec, sets: [{ ...set, targets: [bottom], size: radius }] },
      fillet.name,
      true,
    );
  }, EDITED_RADIUS);
  const cancel = page.locator('.busy-cancel');
  await expect(cancel).toBeVisible();
  await cancel.click();
  await expect.poll(async () => (await snapshot(page)).busy, { timeout: STOPPED_WITHIN_MS }).toBe(false);
  await expect(page.getByText('Cancelled.', { exact: true })).toBeVisible();
  const preview = await page.evaluate(() => {
    const { mode } = window.purrametric?.store.getState() ?? {};
    return mode?.kind === 'editFeature' ? mode.draft.preview.status : null;
  });
  expect(preview).toBe('none');
  // The session goes on: closing the page asks the kernel again, and the part is the one opened.
  await page.evaluate(() => window.purrametric?.actions.cancelFeature());
  await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
  const radius = await page.evaluate(() => {
    const fillet = window.purrametric?.store.getState().part?.features.at(-1);
    return fillet?.spec.type === 'fillet' ? fillet.spec.sets[0]?.size : null;
  });
  expect(radius).toBe(SAVED_RADIUS);
  expect((await snapshot(page)).connection).toBe('ready');
});
