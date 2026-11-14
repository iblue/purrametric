// The export of a part as a STEP file as a user meets it, against the real kernel: a loft opened from a file is
// exported from the title bar, and the browser is offered the STEP file named after the part, with the header, the
// product and the solid named as the tree names its body.
import { readFile } from 'node:fs/promises';

import { appUrl, expect, openFile, snapshot, test } from './fixtures';

/** How long a worker may take to connect while compiling the WebAssembly module, in ms. */
const CONNECT_TIMEOUT = 30_000;

test('a part is exported as a STEP file named after it', async ({ page, kernel }, testInfo) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  const content = await readFile(
    new URL('../../kernel/parts/loft/circle-against-a-crescent.part.json', import.meta.url),
  );
  await openFile(page, { name: 'crescent.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);
  await expect(page.getByTitle('Click to rename the part.')).toHaveText('crescent');

  const download = page.waitForEvent('download');
  await page.getByRole('button', { name: 'Export STEP', exact: true }).click();
  const done = await download;
  expect(done.suggestedFilename()).toBe('crescent.step');
  const file = testInfo.outputPath('crescent.step');
  await done.saveAs(file);
  const text = await readFile(file, 'utf8');
  expect(text.startsWith('ISO-10303-21;\nHEADER;\n')).toBe(true);
  expect(text).toMatch(/FILE_NAME\('crescent\.step','\d{4}-\d\d-\d\dT[\d:.]+Z',/);
  expect(text).toContain("FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));");
  expect(text).toContain("PRODUCT('crescent','crescent',");
  expect(text).toMatch(/MANIFOLD_SOLID_BREP\('Body of Loft 1',#\d+\);/);
  expect(text).toContain('B_SPLINE_SURFACE_WITH_KNOTS');
  expect(text.trimEnd().endsWith('END-ISO-10303-21;')).toBe(true);
});
