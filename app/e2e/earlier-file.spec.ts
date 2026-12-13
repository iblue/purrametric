// A part file of the earlier application, as a user opens it, against the real kernel: a located file opens as its
// translation, named after the file; a translation that stops opens the part as far as it went and tells where it
// ended and why; a file as the earlier application saved it is located first, by the kernel of that application,
// which the page loads for it; a file that kernel does not take does not open, and the part before it stays.
import type { Page } from '@playwright/test';

import { appUrl, chooseFile, expect, openFile, snapshot, test } from './fixtures';

/** The faces of the box the old part builds. */
const BOX_FACES = 6;

/** The old features of a box of 20 × 10 × 5: a rectangle on the old front plane, extruded. */
function oldBox(): unknown[] {
  return [
    {
      id: 'F1',
      type: 'sketch',
      plane: { kind: 'std', id: 'front' },
      points: [
        { id: 'p1', x: 0, y: 0 },
        { id: 'p2', x: 20, y: 0 },
        { id: 'p3', x: 20, y: 10 },
        { id: 'p4', x: 0, y: 10 },
      ],
      entities: [
        { id: 'e1', type: 'line', p1: 'p1', p2: 'p2' },
        { id: 'e2', type: 'line', p1: 'p2', p2: 'p3' },
        { id: 'e3', type: 'line', p1: 'p3', p2: 'p4' },
        { id: 'e4', type: 'line', p1: 'p4', p2: 'p1' },
      ],
      constraints: [],
    },
    { id: 'F2', type: 'extrude', op: 'add', end: 'blind', depth: 5, sketch: 'F1' },
  ];
}

/** An old feature this kernel has no counterpart for, which the user named "Groove". */
const PIPE_CUT = { id: 'F3', type: 'pipeCut', name: 'Groove', radius: 1, edges: [], faces: [] };

/** An old fillet of the edge between the top of the box and its first side. */
const FILLET = {
  id: 'F4',
  type: 'fillet',
  radius: 1,
  edges: [{ faces: ['F2.C1', 'F2.S.e1'], at: [10, 0, 5] }],
};

/**
 * The file `name` of the earlier application with `features`: located by the earlier kernel (its marker and its
 * kind), or as the earlier application saved it.
 */
function oldFile(name: string, features: readonly unknown[], isLocated: boolean) {
  const saved = { format: 'formwerk-part', version: 1, features };
  const document = isLocated ? { ...saved, kind: 'part', located: { version: 1 } } : saved;
  return { name, mimeType: 'application/json', buffer: Buffer.from(JSON.stringify(document)) };
}

/** Opens the page and waits for the kernel. */
async function start(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
}

test('a located file of the earlier application opens as its translation, as far as it goes', async ({
  page,
  kernel,
}) => {
  await start(page, appUrl(kernel));
  const title = page.getByTitle('Click to rename the part.');

  // Every feature is translated: the box, named after the file.
  await openFile(page, oldFile('bracket.fwpart', oldBox(), true));
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await expect(title).toHaveText('bracket');
  expect((await snapshot(page)).features.map((feature) => [feature.type, feature.status])).toEqual([
    ['sketch', 'ok'],
    ['extrude', 'ok'],
  ]);
  await expect(page.getByText(/The translation of/)).toHaveCount(0);

  // A feature without a counterpart: the part is the box before it, and a notice says where the translation ended,
  // why, and that the feature after it is not translated.
  await openFile(page, oldFile('groove.fwpart', [...oldBox(), PIPE_CUT, FILLET], true));
  await expect(title).toHaveText('groove');
  await expect(
    page.getByText(
      'The translation of the file ended at its feature 3, “Groove”. ' +
        'This application has no counterpart yet for that feature or for one of its options. ' +
        'The feature after it is not translated.',
    ),
  ).toBeVisible();
  expect((await snapshot(page)).features.map((feature) => feature.type)).toEqual(['sketch', 'extrude']);
  expect((await snapshot(page)).faces).toBe(BOX_FACES);
});

test('a file as the earlier application saved it is located by the kernel of that application', async ({
  page,
  kernel,
}) => {
  await start(page, appUrl(kernel));
  const title = page.getByTitle('Click to rename the part.');

  // The page loads the earlier kernel, which regenerates the box and writes where its references resolve to; the
  // located file opens as its translation.
  const located = page.waitForResponse((response) => response.url().endsWith('/earlier/kernel.wasm'));
  await openFile(page, oldFile('saved.fwpart', oldBox(), false));
  expect((await located).ok()).toBe(true);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);
  await expect(title).toHaveText('saved');
  expect((await snapshot(page)).features.map((feature) => [feature.type, feature.status])).toEqual([
    ['sketch', 'ok'],
    ['extrude', 'ok'],
  ]);

  // What is no part of the earlier application its kernel does not take: the user reads why, and the box stays.
  await chooseFile(page, {
    name: 'broken.fwpart',
    mimeType: 'application/json',
    buffer: Buffer.from(JSON.stringify({ format: 'formwerk-part', version: 1, features: 'none' })),
  });
  await expect(page.getByText(/The kernel of the earlier application does not take this file/)).toBeVisible();
  await expect(title).toHaveText('saved');
  expect((await snapshot(page)).faces).toBe(BOX_FACES);
});
