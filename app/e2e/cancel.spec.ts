// Cancelling a long operation of the native kernel from the busy badge, as a user meets it: the page of the thread of a
// threaded cup, a Sweep along a helix cut from the cup, which first reads the input of the feature and then previews
// the Sweep, cutting the thread from the cup again, which takes seconds. Whichever of the two runs when the user clicks
// Cancel, the badge ends at once, the preview is not computed, and the session goes on with the part as it was.
import { readFile } from 'node:fs/promises';

import { appUrl, expect, snapshot, test } from './fixtures';

/** How long the page may stay busy after the click, in ms: the kernel stops at its next check, which lies far below. */
const STOPPED_WITHIN_MS = 3000;

/** How long opening the cup may take, in ms: it regenerates the thread and meshes it finely, a few seconds. */
const OPENED_WITHIN_MS = 60_000;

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
  const opened = (await snapshot(page)).features;
  await page.evaluate(() => {
    const app = window.purrametric;
    const thread = app?.store.getState().part?.features.find((feature) => feature.spec.type === 'sweep');
    if (app === undefined || thread === undefined) throw new Error('the Sweep of the thread of the cup');
    app.actions.beginFeature(thread.spec, thread.name, true);
  });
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
  expect((await snapshot(page)).features).toEqual(opened);
  expect((await snapshot(page)).connection).toBe('ready');
});
