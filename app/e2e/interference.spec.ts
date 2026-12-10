// Interference detection of a part as a user meets it, against the real kernel: two cylinders of radius 10 crossing at
// right angles, each a body of its own, share the solid both walls bound. Calculate lists the pair with its volume,
// choosing the pair draws the region the kernel sends, and the view is kept as a screenshot.
import { readFile } from 'node:fs/promises';

import { appUrl, bodies, choose, expect, snapshot, test, viewShown } from './fixtures';

/** Two cylinders of radius 10 about z and about x, each 40 long and centred on the origin, added in the part file. */
const PART = new URL('../../kernel/parts/boolean/crossing/equal-cylinders-added.part.json', import.meta.url);

/** The radius of the cylinders, in mm. */
const RADIUS = 10;

/** The volume two cylinders of one radius share when their axes cross at right angles: 16/3 · r³, in mm³. */
const SHARED_VOLUME = (16 / 3) * RADIUS ** 3;

/**
 * How far the volume the kernel measures may lie from the closed form, relative to it: a millionth, above the accuracy
 * of the measure (a billionth of the cube of the region's diagonal, some 4·10⁻⁵ mm³ here), so that only a wrong region
 * fails it.
 */
const VOLUME_ACCURACY = 1e-6;

/** The part file with the second extrusion making a body of its own instead of adding to the first. */
async function crossingCylinders(): Promise<string> {
  const part: { features: { type: string; operation?: unknown }[] } = JSON.parse((await readFile(PART)).toString());
  const extrusions = part.features.filter((feature) => feature.type === 'extrude');
  const second = extrusions[1];
  if (second === undefined) {
    throw new Error('the part has two extrusions');
  }
  second.operation = 'newBody';
  return JSON.stringify(part);
}

test('interference detection lists two crossing cylinders with the volume they share and shows it', async ({
  page,
  kernel,
}, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const content = await crossingCylinders();
  // The part is opened through the store, which the build for the tests exposes: the dialogs are tested elsewhere.
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'cylinders'), content);
  await expect.poll(async () => (await bodies(page)).length).toBe(2);
  await page.getByRole('tab', { name: 'Evaluate', exact: true }).click();
  await choose(page, 'interference');
  await page.getByRole('button', { name: 'Calculate', exact: true }).click();

  const table = page.getByRole('table', { name: 'Interferences (1)' });
  await expect(table).toBeVisible();
  const volume = await page.evaluate(() => {
    const meeting =
      window.purrametric?.store.getState().evaluations.interference?.value?.interference.pairs[0]?.meeting;
    return meeting?.type === 'interference' ? meeting.volume : null;
  });
  expect(Math.abs((volume ?? 0) - SHARED_VOLUME)).toBeLessThan(SHARED_VOLUME * VOLUME_ACCURACY);

  await table.getByRole('row').first().click();
  await expect
    .poll(() =>
      page.evaluate(() => {
        const region = window.purrametric?.store.getState().evaluations.interferenceRegion;
        return region?.value?.region.shared.length ?? null;
      }),
    )
    .toBeGreaterThan(0);
  await viewShown(page);
  const path = testInfo.outputPath('interference.png');
  await page.locator('section.viewport').screenshot({ path });
  await testInfo.attach('interference', { path, contentType: 'image/png' });
});
