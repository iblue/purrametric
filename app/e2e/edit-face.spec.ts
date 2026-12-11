// Edit Face: a face of a solid is shifted by an arrow of the manipulator of its page, which stands where the kernel
// reports it with the preview, and turned by a typed angle; the motion is confirmed and built.
import { readFile } from 'node:fs/promises';

import { appUrl, choose, clickFirstShown, expect, openFile, snapshot, test } from './fixtures';
import { dragArrowAlong, type Point } from './subd';

/** The faces of the box. */
const BOX_FACES = 6;

/** The motion of the draft of the open page and the frame of its manipulator, as the store holds them. */
interface Editing {
  readonly faces: readonly number[];
  readonly shift: readonly [number, number, number];
  readonly angle: number;
  readonly manipulator: { readonly origin: Point; readonly z: Point } | null;
  readonly status: string | null;
}

/** What the page of Edit Face holds now. */
function editing(page: Parameters<typeof snapshot>[0]): Promise<Editing> {
  return page.evaluate((): Editing => {
    const state = window.purrametric?.store.getState();
    if (state?.mode.kind !== 'editFeature' || state.mode.draft.spec.type !== 'moveFace') {
      throw new Error('the page of Edit Face');
    }
    const { spec, preview } = state.mode.draft;
    const shown = preview.status === 'shown' ? preview : null;
    const frame = shown?.manipulator ?? null;
    return {
      faces: [...spec.faces],
      shift: [...spec.motion.shift],
      angle: spec.motion.angle,
      manipulator: frame === null ? null : { origin: [...frame.origin], z: [...frame.z] },
      status: shown?.feature?.status.type ?? null,
    };
  });
}

test('a face of a box is raised by an arrow of its manipulator and tilted by an angle', async ({ page, kernel }) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const content = await readFile(new URL('../../kernel/parts/extrude/blind/box.part.json', import.meta.url));
  await openFile(page, { name: 'box.purr', mimeType: 'application/json', buffer: content });
  await expect.poll(async () => (await snapshot(page)).faces).toBe(BOX_FACES);

  // The page opens without a face; the first face of the box the view shows is picked.
  await choose(page, 'moveFace');
  await expect(page.getByText('Edit face').first()).toBeVisible();
  const faces = await page.evaluate(() => [...(window.purrametric?.store.getState().views.Main.faces.keys() ?? [])]);
  await clickFirstShown(page, faces);
  await expect.poll(async () => (await editing(page)).faces.length).toBe(1);

  // Nothing moves yet, and the kernel tells where the manipulator stands: at the middle of the face.
  await expect.poll(async () => (await editing(page)).manipulator).not.toBeNull();
  const before = await editing(page);
  expect(before.shift).toEqual([0, 0, 0]);
  expect(before.status).toBe('ok');
  const frame = before.manipulator;
  if (frame === null) throw new Error('the frame of the manipulator');

  // The blue arrow points along the normal of the face: a drag along it shifts the face out of the material, in
  // whole millimetres, and the manipulator follows with the next preview.
  await dragArrowAlong(page, frame.origin, frame.z);
  await expect.poll(async () => (await editing(page)).shift[2]).toBeGreaterThan(0);
  const raised = await editing(page);
  expect(raised.shift[0]).toBe(0);
  expect(raised.shift[1]).toBe(0);
  expect(Number.isInteger(raised.shift[2]), `a whole step: ${raised.shift[2]}`).toBe(true);
  await expect
    .poll(async () => {
      const now = (await editing(page)).manipulator;
      return now === null
        ? null
        : now.origin.map((value, i) => value - (frame.origin[i] ?? 0) - raised.shift[2] * (frame.z[i] ?? 0));
    })
    .toEqual([expect.closeTo(0, 6), expect.closeTo(0, 6), expect.closeTo(0, 6)]);
  expect((await editing(page)).status).toBe('ok');

  // A turn about an axis in the face, typed.
  await page.getByRole('combobox', { name: 'Turn about', exact: true }).selectOption('x');
  await page.getByRole('textbox', { name: 'Angle', exact: true }).fill('10');
  await expect.poll(async () => (await editing(page)).angle).toBeCloseTo(Math.PI / 18, 9);
  await expect.poll(async () => (await editing(page)).status).toBe('ok');

  // Confirmed: the box keeps its faces, with the one moved.
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const built = await snapshot(page);
  expect(built.features.at(-1)).toMatchObject({ type: 'moveFace', status: 'ok' });
  expect(built.faces).toBe(BOX_FACES);
});
