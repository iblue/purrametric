// A finished SubD body as any other solid of the part, against the real kernel: a SubD box is finished, a cylinder is
// extruded across its bottom from a sketch, and a Boolean subtracts the cylinder from the box. Every step is checked against
// what the kernel reported (the part and the model views in the store), never against pixels.
import { appUrl, bodies, expect, snapshot, test, settled } from './fixtures';
import { addCircle, openSketchView } from './sketch';
import { choose, createBox, startNewPart } from './subd';

/** The radius of the cylinder, in mm: well inside the 20 mm of the box. */
const CYLINDER_RADIUS = 3;

/** The total depth of the cylinder, in mm: 15 mm either side of the bottom of the box, which is 20 mm high. */
const CYLINDER_DEPTH = 30;

test('a finished SubD body is subtracted from by an extruded cylinder', async ({ page, kernel }) => {
  await startNewPart(page, appUrl(kernel));
  await createBox(page);
  await choose(page, 'finishSubd');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const box = await snapshot(page);
  expect(box.bodies).toBe(1);
  expect(await bodies(page)).toMatchObject([{ solid: true }]);
  const boxFaces = box.faces;

  // A circle in a sketch on Top, around the middle of the box, extruded across its bottom as a body of its own.
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await addCircle(page, [0, 0], CYLINDER_RADIUS);
  await expect.poll(async () => (await snapshot(page)).sketchRegions).toBe(1);
  expect((await openSketchView(page)).entities).toHaveLength(1);
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  const regions = (await snapshot(page)).regions;
  expect(regions).toHaveLength(1);
  await page.evaluate((names) => window.purrametric?.actions.select([...names]), regions);
  await page.getByRole('button', { name: 'Extrude', exact: true }).click();
  // As a body of its own: the extrusion would otherwise merge with the box it meets.
  await page.getByRole('radio', { name: 'New body', exact: true }).click();
  // Symmetric about the sketch plane, so that its ends lie off the faces of the box: a cap in the bottom of the box
  // would coincide with it.
  await page.getByLabel('End condition').selectOption({ label: 'Mid plane' });
  const depth = page.getByLabel('Total depth');
  await depth.fill(String(CYLINDER_DEPTH));
  await depth.blur();
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  const both = await bodies(page);
  expect(both).toHaveLength(2);
  expect(both.map((body) => body.solid)).toEqual([true, true]);

  // The Boolean takes the cylinder from the box: one solid body with the wall of the pocket added to its faces.
  const [target, tool] = await page.evaluate(
    () => window.purrametric?.store.getState().views.Main.bodies.map((body) => body.name) ?? [],
  );
  if (target === undefined || tool === undefined) {
    throw new Error('the part has two bodies');
  }
  await page.evaluate(
    async ([targetName, toolName]) => {
      await window.purrametric?.actions.edit({
        type: 'insert',
        spec: {
          type: 'boolean',
          operation: { type: 'subtract', targets: [targetName], tools: [toolName], keepTools: false },
        },
        expressions: [],
      });
    },
    [target, tool] as const,
  );
  await settled(page);
  const holed = await snapshot(page);
  expect(holed.features.map((feature) => [feature.type, feature.status])).toEqual([
    ['subd', 'ok'],
    ['sketch', 'ok'],
    ['extrude', 'ok'],
    ['boolean', 'ok'],
  ]);
  expect(holed.bodies).toBe(1);
  expect(await bodies(page)).toMatchObject([{ solid: true }]);
  expect(holed.faces).toBeGreaterThan(boxFaces);
});
