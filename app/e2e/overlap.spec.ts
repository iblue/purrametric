// Faces of two bodies that lie on each other as a user sees them, against the real kernel and a real WebGL context: a
// cylinder extruded up to a lofted sheet ends on it, and the view shows its end and the sheet in stripes of both
// instead of the one the depth buffer happens to keep. Checked in the pixels of the view, since no value of the kernel
// tells what the shaders draw; the measure knows the stripes by their rhythm, not by the colours of the looks.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test } from './fixtures';

// The stripes are measured in the colours of the full shading.
test.use({ rendering: 'full' });

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;
/** How long the view may take to show the stripes, in ms: the programs of the shading compile in the background. */
const DRAW_TIMEOUT = 20_000;
/** The width of a stripe in pixels, as the viewer draws them at a pixel ratio of 1. */
const STRIPE_PIXELS = 4;
/** The least difference of a colour component (of 255) between two looks in neighbouring stripes. */
const STRIPE_CONTRAST = 24;
/** The most difference of a colour component (of 255) between two pixels of one look two stripes apart. */
const SAME_LOOK = 8;
/**
 * The fewest pixels in the rhythm of the stripes for the end of the cylinder to count as striped: a third of the some
 * six thousand the measure finds in the ellipse it shows as in the fitted view.
 */
const MIN_STRIPED = 2000;
/**
 * The most pixels in that rhythm a view without faces on each other may show: the measure finds some fifteen where
 * the marks of the view (the axes, the icons) happen to repeat.
 */
const MAX_PLAIN = 100;

/** The part of the cylinder that ends on a lofted sheet, and one whose faces lie nowhere on each other. */
const ON_A_SHEET = new URL(
  '../../kernel/parts/bugs/report-125233-extrude-up-to-next-at-a-lofted-sheet.part.json',
  import.meta.url,
);
const OPEN_BOX = new URL('../../kernel/parts/delete/box-without-its-top.part.json', import.meta.url);

/**
 * How many pixels of the view lie in the rhythm of the stripes: the pixel one stripe to the right and the one a stripe
 * below show another look, the pixels two stripes to the right the same look again and three stripes to the right the
 * other one. An edge or a letter, which also differs from what lies beside it, does not repeat like that.
 */
async function stripedPixels(page: Page): Promise<number> {
  const shot = await page.locator('section.viewport').screenshot();
  return page.evaluate(
    async ({ png, stripe, contrast, same }) => {
      const bytes = Uint8Array.from(atob(png), (c) => c.charCodeAt(0));
      const bitmap = await createImageBitmap(new Blob([bytes], { type: 'image/png' }));
      const context = new OffscreenCanvas(bitmap.width, bitmap.height).getContext('2d');
      if (context === null) throw new Error('a 2D context');
      context.drawImage(bitmap, 0, 0);
      const { data, width, height } = context.getImageData(0, 0, bitmap.width, bitmap.height);
      /** The largest difference of a colour component between the pixels at two offsets from (x, y). */
      const difference = (x: number, y: number, a: readonly [number, number], b: readonly [number, number]): number => {
        let most = 0;
        for (let c = 0; c < 3; c++) {
          const first = data[((y + a[1]) * width + x + a[0]) * 4 + c] ?? 0;
          const second = data[((y + b[1]) * width + x + b[0]) * 4 + c] ?? 0;
          most = Math.max(most, Math.abs(first - second));
        }
        return most;
      };
      let count = 0;
      for (let y = 0; y + stripe < height; y++) {
        for (let x = 0; x + 3 * stripe < width; x++) {
          const striped =
            difference(x, y, [0, 0], [stripe, 0]) >= contrast &&
            difference(x, y, [0, 0], [2 * stripe, 0]) <= same &&
            difference(x, y, [stripe, 0], [3 * stripe, 0]) <= same &&
            difference(x, y, [stripe, 0], [0, stripe]) <= same;
          if (striped) count += 1;
        }
      }
      return count;
    },
    { png: shot.toString('base64'), stripe: STRIPE_PIXELS, contrast: STRIPE_CONTRAST, same: SAME_LOOK },
  );
}

test('the end of a cylinder on a sheet shows in stripes of both bodies', async ({ page, kernel }) => {
  const errors: string[] = [];
  page.on('pageerror', (error) => errors.push(error.message));
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');

  // No faces on each other: nothing in the view has the rhythm of the stripes.
  const box = await readFile(OPEN_BOX);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'box'), box.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect.poll(() => stripedPixels(page), { timeout: DRAW_TIMEOUT }).toBeLessThan(MAX_PLAIN);

  // The sheet and the cylinder that ends on it: the end is striped.
  const part = await readFile(ON_A_SHEET);
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'cylinder'), part.toString());
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(2);
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await expect.poll(() => stripedPixels(page), { timeout: DRAW_TIMEOUT }).toBeGreaterThan(MIN_STRIPED);

  // Every program of the shading linked: a shader that does not compile is an error of the page.
  expect(errors).toEqual([]);
});
