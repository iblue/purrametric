// The theme of the application as a user meets it: the page follows the theme of the system, the title bar overrides it
// at once for the page and the 3D view alike, and the choice holds when the page loads again.
import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test, viewShown } from './fixtures';

/** The middle of the range of an 8-bit channel: a background below it is dark, one above it light. */
const MIDDLE = 127.5;

/** What the page and the 3D view show in their backgrounds. */
interface Shown {
  readonly page: 'light' | 'dark';
  readonly view: 'light' | 'dark';
}

/** Reads the theme off the colours on the screen: the background of the left column, and of a corner of the 3D view. */
async function shown(page: Page): Promise<Shown> {
  await viewShown(page);
  const picture = await page.locator('section.viewport').screenshot();
  const [column, corner] = await page.evaluate(async (png) => {
    const canvas = document.createElement('canvas');
    canvas.width = 1;
    canvas.height = 1;
    const context = canvas.getContext('2d', { willReadFrequently: true });
    const left = document.querySelector('.left');
    if (!context || !left) {
      throw new Error('the page has a left column and canvases a 2D context');
    }
    /** The mean of the three channels of the pixel of the canvas. */
    const brightness = () => {
      const [r = 0, g = 0, b = 0] = context.getImageData(0, 0, 1, 1).data;
      return (r + g + b) / 3;
    };
    context.fillStyle = getComputedStyle(left).backgroundColor;
    context.fillRect(0, 0, 1, 1);
    const ofColumn = brightness();
    const response = await fetch(`data:image/png;base64,${png}`);
    context.drawImage(await createImageBitmap(await response.blob()), 0, 0);
    return [ofColumn, brightness()] as const;
  }, picture.toString('base64'));
  return { page: column < MIDDLE ? 'dark' : 'light', view: corner < MIDDLE ? 'dark' : 'light' };
}

test('the theme follows the system until the title bar chooses one, which a reload keeps', async ({ page, kernel }) => {
  await page.emulateMedia({ colorScheme: 'dark' });
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const theme = page.getByRole('combobox', { name: 'Theme', exact: true });
  await expect(theme).toHaveValue('system');
  expect(await shown(page)).toEqual({ page: 'dark', view: 'dark' });

  // The system changes while the page is open.
  await page.emulateMedia({ colorScheme: 'light' });
  expect(await shown(page)).toEqual({ page: 'light', view: 'light' });

  // The user's choice holds against the system, and after the page has loaded again.
  await theme.selectOption({ label: 'Dark theme' });
  expect(await shown(page)).toEqual({ page: 'dark', view: 'dark' });
  await page.reload();
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await expect(theme).toHaveValue('dark');
  expect(await shown(page)).toEqual({ page: 'dark', view: 'dark' });
});
