// The view selector in the real view: Space shows the cube around the scene, the pointer finds its faces, a click turns
// the view, Alt reaches the side at the back, and the navigation keeps turning the view while it is shown.
import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test } from './fixtures';

/** How long the page may take to connect to the kernel, in ms: the worker compiles the module first. */
const CONNECT_TIMEOUT = 30_000;

/** A place on the canvas clear of the HUD and of the selector, in CSS pixels from its top left corner. */
const CANVAS_CORNER = { x: 20, y: 80 };

/**
 * Where the side at the front lies from the centre of the cube in the isometric view, as a direction on the screen:
 * to the left and, half as far, down.
 */
const TOWARDS_FRONT = { x: -Math.sqrt(3) / 2, y: 1 / 2 };

/** How far apart the pointer looks for a face, in CSS pixels: far less than the smallest face is wide. */
const SEARCH_STEP = 8;

/** How far from the centre the pointer looks for a face at most, in CSS pixels: half a small view. */
const SEARCH_REACH = 400;

/** An orbit with the middle button, in CSS pixels: far beyond what stays a click. */
const ORBIT_DRAG = { x: 90, y: 30 };

/** The centre of the 3D view in page coordinates. */
async function viewCentre(page: Page): Promise<{ x: number; y: number }> {
  const box = await page.locator('canvas.overlay').boundingBox();
  if (!box) {
    throw new Error('the 3D view has a canvas');
  }
  return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
}

/**
 * Moves the pointer from `centre` towards the side at the front, step by step, until the selector's tag names the face
 * under it `name`; returns whether it came to such a face within `SEARCH_REACH`.
 */
async function findFace(
  page: Page,
  centre: { readonly x: number; readonly y: number },
  name: string,
  reach = 0,
): Promise<boolean> {
  if (reach > SEARCH_REACH) {
    return false;
  }
  await page.mouse.move(centre.x + TOWARDS_FRONT.x * reach, centre.y + TOWARDS_FRONT.y * reach);
  const tag = page.getByRole('tooltip');
  if ((await tag.count()) === 1 && (await tag.textContent()) === name) {
    return true;
  }
  return findFace(page, centre, name, reach + SEARCH_STEP);
}

/** Opens the page, waits for the kernel and gives the 3D view the focus. */
async function start(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  await page.locator('canvas.overlay').click({ position: CANVAS_CORNER });
}

test.describe('with motion', () => {
  // The view turns while the pointer rests over it: the tag follows the face that comes under it.
  test.use({ reducedMotion: 'no-preference' });

  test('Space shows the selector, a click on a face turns the view, Alt reaches the back', async ({ page, kernel }) => {
    await start(page, appUrl(kernel));
    const button = page.getByRole('button', { name: 'View selector', exact: true });
    const tag = page.getByRole('tooltip');
    await expect(button).toHaveAttribute('aria-pressed', 'false');
    await page.keyboard.press('Space');
    await expect(button).toHaveAttribute('aria-pressed', 'true');

    // From the isometric view the pointer finds the side at the front to the lower left of the cube's centre.
    const centre = await viewCentre(page);
    expect(await findFace(page, centre, 'Front')).toBe(true);
    await page.mouse.down();
    await page.mouse.up();
    await expect(button).toHaveAttribute('aria-pressed', 'false');
    await expect(tag).toHaveCount(0);

    // Seen from the front, that side is in the middle of the view and the side at the back behind it.
    // The pointer rests while the view still turns: the tag follows the face that comes under it.
    await page.mouse.move(centre.x, centre.y);
    await page.keyboard.press('Space');
    await expect(button).toHaveAttribute('aria-pressed', 'true');
    await expect(tag).toHaveText('Front');
    await page.keyboard.down('Alt');
    await expect(tag).toHaveText('Back');
    await page.keyboard.up('Alt');
    await expect(tag).toHaveText('Front');

    // Alt and a click reach through the side in front and turn the view to the one at the back.
    await page.keyboard.down('Alt');
    await expect(tag).toHaveText('Back');
    await page.mouse.down();
    await page.mouse.up();
    await page.keyboard.up('Alt');
    await expect(button).toHaveAttribute('aria-pressed', 'false');
    await page.keyboard.press('Space');
    await expect(tag).toHaveText('Back');

    // The middle button turns the view under the selector, which stays; Escape puts it away.
    await page.mouse.down({ button: 'middle' });
    await page.mouse.move(centre.x + ORBIT_DRAG.x, centre.y + ORBIT_DRAG.y, { steps: 5 });
    await page.mouse.up({ button: 'middle' });
    await expect(button).toHaveAttribute('aria-pressed', 'true');
    await page.keyboard.press('Escape');
    await expect(button).toHaveAttribute('aria-pressed', 'false');
    await expect(tag).toHaveCount(0);

    // A click beside the faces puts it away as well, without selecting anything.
    const selection = (await snapshot(page)).selection;
    await page.keyboard.press('Space');
    await expect(button).toHaveAttribute('aria-pressed', 'true');
    await page.locator('canvas.overlay').click({ position: CANVAS_CORNER });
    await expect(button).toHaveAttribute('aria-pressed', 'false');
    expect((await snapshot(page)).selection).toEqual(selection);
  });
});

test('Space stays a character in a field, and Escape in the selector keeps the page of a feature', async ({
  page,
  kernel,
}) => {
  await start(page, appUrl(kernel));
  await page.getByRole('button', { name: 'Plane', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('editFeature');
  const distance = page.getByRole('textbox', { name: 'Distance', exact: true });
  await distance.fill('10');
  await distance.press('End');
  await page.keyboard.press('Space');
  await page.keyboard.type('+ 2');
  await expect(distance).toHaveValue('10 + 2');
  const button = page.getByRole('button', { name: 'View selector', exact: true });
  await expect(button).toHaveAttribute('aria-pressed', 'false');
  await page.locator('canvas.overlay').focus();
  await page.keyboard.press('Space');
  await expect(button).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('Escape');
  await expect(button).toHaveAttribute('aria-pressed', 'false');
  expect((await snapshot(page)).mode).toBe('editFeature');
});
