// Interference detection as a user meets it, against the real kernel. In a part: two cylinders of radius 10 crossing
// at right angles, each a body of its own, share the solid both walls bound. In an assembly: a plate and a pin, both
// inserted at the origin, share the quarter of the pin standing over the plate's corner. Calculate lists the pair with
// its volume, choosing the pair draws the region the kernel sends, and the view is kept as a screenshot.
import { readFile } from 'node:fs/promises';

import { insert, leftColumn, storePart } from './assembly';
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

/** The radius of the pin, in mm; it stands about z through its origin and reaches 5 mm below and above it. */
const PIN_RADIUS = 5;

/** The thickness of the plate, in mm: it lies from z = 0 up, with a corner at the origin. */
const PLATE_THICKNESS = 3;

/**
 * The volume the pin, inserted at the origin, shares with the plate inserted there too: the quarter of its disc over
 * the plate's corner, as thick as the plate, in mm³.
 */
const PIN_IN_PLATE = ((Math.PI * PIN_RADIUS ** 2) / 4) * PLATE_THICKNESS;

test('interference detection of an assembly lists the pin standing in the corner of the plate and shows the region', async ({
  page,
  kernel,
}, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await storePart(page, 'extrude/blind/plate-with-hole.part.json', 'plate');
  await storePart(page, 'extrude/symmetric/cylinder.part.json', 'pin');
  page.once('dialog', (question) => void question.accept());
  await page.getByRole('button', { name: 'New Assembly', exact: true }).click();
  await insert(page, 'plate');
  await insert(page, 'pin');

  // Every component is checked: the plate and the pin, both at the origin, share the quarter of the pin's disc. The
  // notices so far are those of the parts opened and stored.
  const told = (await snapshot(page)).notices;
  await choose(page, 'assemblyInterference');
  await leftColumn(page).getByRole('button', { name: 'Calculate', exact: true }).click();
  const table = leftColumn(page).getByRole('table', { name: 'Interferences (1)' });
  await expect(table.getByRole('rowheader')).toHaveText('plate<1> and pin<1>');
  const volume = await page.evaluate(() => {
    const mode = window.purrametric?.store.getState().mode;
    const open = mode?.kind === 'assembly' && mode.page.kind === 'interference' ? mode.page : null;
    const meeting = open?.check?.answer?.pairs[0]?.meeting;
    return meeting?.type === 'interference' ? meeting.volume : null;
  });
  expect(Math.abs((volume ?? 0) - PIN_IN_PLATE)).toBeLessThan(PIN_IN_PLATE * VOLUME_ACCURACY);

  // The pair chosen: the kernel sends its region, which the view draws; neither the check nor the region told the
  // user anything.
  await table.getByRole('row').first().click();
  await expect(table.getByRole('row').first()).toHaveAttribute('aria-selected', 'true');
  await expect(leftColumn(page).getByText('Fetching the region…')).toHaveCount(0);
  expect((await snapshot(page)).notices).toEqual(told);
  // The view fitted to the two, so that the screenshot shows the region at a size one can see.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await viewShown(page);
  const path = testInfo.outputPath('assembly-interference.png');
  await page.locator('section.viewport').screenshot({ path });
  await testInfo.attach('assembly-interference', { path, contentType: 'image/png' });
});
