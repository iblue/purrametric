// The X-Ray as a user meets it, against the real kernel: a Face on a NURBS Surface is selected in the view, the panel
// tells its degree, spans and control points, the net is drawn over the model in the colours of its two directions, and
// a control point is picked in the list and in the view.
import type { Page } from '@playwright/test';

import { appUrl, choose, clickObject, expect, openFile, snapshot, test, viewShown } from './fixtures';

/** A lofted sheet, and in front of it a Surface filled between four curves: the last Face, a whole NURBS patch. */
const PART = 'meownurbs/a-g0-fill-of-four-curves-of-sketches-meets-them.part.json';

/** How far a channel of a pixel may lie from the colour of a line that is one pixel wide and smoothed at its sides. */
const COLOR_REACH = 40;

/** The number of pixels of the overlay in the colour `rgb`, up to the smoothing of thin lines. */
function pixelsOf(page: Page, rgb: readonly [number, number, number]): Promise<number> {
  return page.evaluate(
    ([color, reach]) => {
      const canvas = document.querySelector<HTMLCanvasElement>('canvas.overlay');
      const pixels = canvas?.getContext('2d')?.getImageData(0, 0, canvas.width, canvas.height).data ?? [];
      let count = 0;
      for (let at = 0; at < pixels.length; at += 4) {
        // The overlay is transparent between its marks, and a line thinner than a pixel is drawn in part: from a quarter
        // of the full opacity the colour of a pixel is that of its line.
        const drawn = (pixels[at + 3] ?? 0) > 64;
        if (drawn && color.every((channel, c) => Math.abs((pixels[at + c] ?? 0) - channel) <= reach)) {
          count += 1;
        }
      }
      return count;
    },
    [rgb, COLOR_REACH] as const,
  );
}

/** The colours of the lines along U and V as the X-Ray draws them. */
const ALONG_U = [0x7b, 0x1f, 0xa2] as const;
const ALONG_V = [0x00, 0x79, 0x6b] as const;

test('the X-Ray shows the numbers and the net of a NURBS face', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await openFile(page, new URL(`../../kernel/parts/${PART}`, import.meta.url).pathname);
  await viewShown(page);
  await page.getByRole('tab', { name: 'Evaluate', exact: true }).click();
  await choose(page, 'xray');
  await expect(page.getByText('Select a face, an edge or a vertex.')).toBeVisible();

  const face = await page.evaluate(() =>
    [...(window.purrametric?.store.getState().views.Main.faces.keys() ?? [])].at(-1),
  );
  if (face === undefined) {
    throw new Error('the part has a face');
  }
  // The view draws marks of its own in similar colours, e.g. the axes of the origin.
  const before = { u: await pixelsOf(page, ALONG_U), v: await pixelsOf(page, ALONG_V) };
  await clickObject(page, face);
  await expect(page.getByText('NURBS surface', { exact: true })).toBeVisible();
  await expect(page.getByText('the whole patch', { exact: true })).toBeVisible();
  const table = page.locator('.xray-table').filter({ has: page.getByRole('columnheader', { name: 'U', exact: true }) });
  await expect(table.getByRole('row', { name: /^Degree/ })).toBeVisible();
  await expect(table.getByRole('row', { name: /^Spans/ })).toBeVisible();

  // The list has a row for every control point of the net.
  const [along = 0, across = 0] = await page.evaluate(
    () => window.purrametric?.store.getState().evaluations.xray?.value?.xray.net?.counts ?? [],
  );
  const list = page.getByRole('list', { name: 'Control points' });
  await expect(list.getByRole('listitem').first()).toHaveAttribute('aria-setsize', String(along * across));

  await viewShown(page);
  await expect.poll(() => pixelsOf(page, ALONG_U)).toBeGreaterThan(before.u + 100);
  await expect.poll(() => pixelsOf(page, ALONG_V)).toBeGreaterThan(before.v + 100);

  // A point picked in the list, then another one in the view: the list marks it, the Face stays selected.
  const row = list.getByRole('button').nth(1);
  await row.click();
  await expect(row).toHaveAttribute('aria-pressed', 'true');
  const last = along * across - 1;
  const at = await page.evaluate((node) => {
    const points = window.purrametric?.store.getState().evaluations.xray?.value?.xray.net?.points;
    const [x = 0, y = 0, z = 0] = points?.subarray(3 * node, 3 * node + 3) ?? [];
    return window.purrametricViewer?.project([x, y, z]) ?? null;
  }, last);
  if (at === null) {
    throw new Error('the last control point lies in front of the camera');
  }
  await page.locator('canvas.overlay').click({ position: at });
  await expect(list.locator('[aria-pressed="true"]')).toHaveCount(1);
  await expect(list.locator(`[aria-posinset="${String(last + 1)}"] button`)).toHaveAttribute('aria-pressed', 'true');
  expect((await snapshot(page)).selection).toEqual([face]);

  // Switched off, the net is gone and the list stays.
  await page.getByRole('switch', { name: 'Show the control points in the view' }).click();
  await expect.poll(() => pixelsOf(page, ALONG_U)).toBe(before.u);
  await expect(list).toBeVisible();

  // An Edge of the Face by its link: its Curve is told by its kind, with the Face beside it.
  await page.getByRole('list', { name: 'Loops' }).getByRole('button').first().click();
  await expect(page.getByText('Joint of the faces')).toBeVisible();
  await expect(page.getByRole('list', { name: 'Faces', exact: true }).getByRole('button')).toHaveCount(1);
});
