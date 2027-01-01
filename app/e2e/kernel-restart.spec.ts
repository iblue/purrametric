// A kernel that dies on the preview of a feature, as a user meets it: the part comes back, the page of the feature opens
// again with its values and says what happened, and nothing asks for the same preview again, not even a reload of the
// page. The death is made in the test, on the way to the kernel, so that it does not depend on a bug of the kernel: the
// worker of the WebAssembly kernel reports a panic in place of an answer, and the native kernel answers the preview with
// a failure of the server, after which it does not know the session any more.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import type { TestOptions } from './fixtures';
import { appUrl, expect, snapshot, test } from './fixtures';

/** The part: the walls of an open box, thickened by its last feature. */
const PART = new URL('../../kernel/parts/thicken/walls-of-an-open-box-in-front.part.json', import.meta.url);

/**
 * How long nothing may happen until the restarts count as ended, in ms: a restart of the loop this test is about took a
 * quarter of a second, so that several would have run.
 */
const QUIET_MS = 1500;

/** The HTTP status the server answers a request with whose handling panicked. */
const PANICKED = 500;

/** How long a click on the button that connects again may take, in ms, before the state of the page is looked at anew. */
const CLICK_MS = 1000;

/** Makes the kernel of the page die on every preview, also after a reload. */
async function dieOnPreviews(page: Page, kernel: TestOptions['kernel']): Promise<void> {
  if (kernel === 'wasm') {
    await page.addInitScript(() => {
      // oxlint-disable-next-line typescript/unbound-method -- called with the worker as `this` below.
      const post = Worker.prototype.postMessage;
      Worker.prototype.postMessage = function (this: Worker, message: unknown, ...rest: unknown[]) {
        const bytes =
          typeof message === 'object' && message !== null && 'bytes' in message && message.bytes instanceof ArrayBuffer
            ? new TextDecoder().decode(message.bytes)
            : '';
        if (bytes.includes('"body":{"type":"preview"')) {
          const data = { type: 'died', detail: 'panicked in a test' };
          setTimeout(() => this.dispatchEvent(new MessageEvent('message', { data })), 0);
          return;
        }
        Reflect.apply(post, this, [message, ...rest]);
      };
    });
    return;
  }
  const dead = new Set<string>();
  await page.route('**/api/kernel', async (route) => {
    const request = route.request();
    const headers = request.headers();
    const session = headers['x-session'] ?? '';
    if ((request.postData() ?? '').includes('"body":{"type":"preview"')) {
      dead.add(session);
      await route.fulfill({ status: PANICKED, body: 'the request panicked' });
    } else {
      // A session of another name is one the server does not know, as the dead one is.
      await route.continue(dead.has(session) ? { headers: { ...headers, 'x-session': `${session}-dead` } } : {});
    }
  });
}

/** The previews sent since the page loaded, as the log of the requests has them, and the page's draft. */
function previews(page: Page) {
  return page.evaluate(() => {
    const state = window.purrametric?.store.getState();
    const sent = state?.requestLog.filter(({ type, sentAt }) => type === 'preview' && sentAt !== null) ?? [];
    const draft = state?.mode.kind === 'editFeature' ? state.mode.draft : null;
    const spec = draft?.spec.type === 'thicken' ? draft.spec : null;
    return { sent: sent.length, status: draft?.preview.status ?? null, spec };
  });
}

/**
 * Waits until the page is back after the preview ended the kernel. The kernel as WebAssembly is started anew by the page
 * itself. That the session of the native kernel is gone the page learns from the next request: from one that waited
 * behind the preview, or, where none did, from the one the user makes by asking to connect again.
 */
async function comesBack(page: Page): Promise<void> {
  await expect(async () => {
    let state = await snapshot(page);
    if (state.connection === 'unreachable') {
      await page.getByRole('button', { name: 'Try again', exact: true }).click({ timeout: CLICK_MS });
      state = await snapshot(page);
    }
    expect(state).toMatchObject({ connection: 'ready', preview: 'lost' });
  }).toPass();
}

test('a preview that ends the kernel is asked for once, and the page comes back with its values', async ({
  page,
  kernel,
}) => {
  await dieOnPreviews(page, kernel);
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const content = await readFile(PART, 'utf8');
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'thicken'), content);
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);
  const opened = (await snapshot(page)).features;
  await page.getByRole('treeitem', { name: 'Thicken 1', exact: true }).dblclick();
  await comesBack(page);
  await page.waitForTimeout(QUIET_MS);
  const after = await previews(page);
  expect(after).toMatchObject({ sent: 1, status: 'lost' });
  expect(after.spec).not.toBeNull();
  expect((await snapshot(page)).connection).toBe('ready');
  expect((await snapshot(page)).features).toEqual(opened);
  await expect(page.getByText('The kernel stopped while it computed the preview of these values.')).toBeVisible();

  // A reload brings the page back, still without the preview.
  await page.reload();
  await expect.poll(async () => (await previews(page)).status).toBe('lost');
  await page.waitForTimeout(QUIET_MS);
  expect(await previews(page)).toMatchObject({ sent: 0, status: 'lost' });
  expect((await snapshot(page)).features).toEqual(opened);

  // The application works: the page closes, and the part is as it was.
  await page.locator('.pm-cancel').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  expect((await snapshot(page)).features).toEqual(opened);
});
