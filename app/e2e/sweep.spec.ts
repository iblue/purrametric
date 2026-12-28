// The sweep along a spline of a 3D sketch as a user meets it, against the real kernel: a circle on Top swept along a
// spline through many points, picked in the 3D view, turning with it and keeping its direction; and along one that
// comes back past its start, which is refused with the reason.
import type { Page } from '@playwright/test';

import { appUrl, choose, clickFirstShown, clickObject, expect, fileCommand, settled, snapshot, test } from './fixtures';
import type { WorldPoint } from './sketch';

/** The radius of the circle that is swept, in mm. */
const RADIUS = 3;

/** The faces of a circle swept along one curve: the wall and the two ends. */
const SWEPT_FACES = 3;

/** The points of a spline that rises from the middle of Top and swings from side to side. */
const SWINGING: readonly WorldPoint[] = Array.from({ length: 24 }, (_, i) => [
  i === 0 ? 0 : 12 * Math.sin(i / 2),
  i === 0 ? 0 : 9 * Math.cos(i / 3) - 9,
  8 * i,
]);

/** The points of a spline that rises from the middle of Top and comes back down 4 mm beside where it rose. */
const RETURNING: readonly WorldPoint[] = [
  [0, 0, 0],
  [0, 0, 20],
  [0, 12, 36],
  [0, 26, 34],
  [0, 26, 18],
  [0, 4, 12],
  [0, -20, 12],
];

/** Starts a new part with a circle about the origin on Top and a spline through `points` in a 3D sketch. */
async function drawCircleAndSpline(page: Page, url: string, points: readonly WorldPoint[]): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await fileCommand(page, 'New');
  await settled(page);
  await page.evaluate(
    async ([radius, places]) => {
      const app = window.purrametric;
      if (!app) {
        throw new Error('the build for the tests exposes the app');
      }
      const { actions, store } = app;
      type Spec = Extract<Parameters<typeof actions.edit>[0], { readonly type: 'insert' }>['spec'];
      const open = async (spec: Spec) => {
        await actions.edit({ type: 'insert', spec, expressions: [] });
        const feature = store.getState().part?.features.at(-1)?.name;
        if (feature === undefined) {
          throw new Error('the feature was inserted');
        }
        await actions.openSketch(feature);
      };
      await open({ type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false });
      await actions.editSketch([
        { type: 'addPoint', position: [0, 0, 0] },
        {
          type: 'addShape',
          shape: { type: 'circle', center: { type: 'created', op: 0, index: 0 }, on: [radius, 0, 0] },
          construction: false,
        },
      ]);
      await actions.finishSketch();
      await open({ type: 'spatialSketch' });
      await actions.editSketch([
        ...places.map((position) => ({ type: 'addPoint', position: [...position] }) as const),
        {
          type: 'addEntity',
          geometry: {
            type: 'interpolatingSpline',
            points: places.map((_, op) => ({ type: 'created', op, index: 0 }) as const),
            ends: { type: 'open', start: null, end: null },
            nodes: null,
          },
          construction: false,
        },
      ]);
      await actions.finishSketch();
    },
    [RADIUS, points] as const,
  );
  await settled(page);
  expect((await snapshot(page)).notices).toEqual([]);
}

/** Opens a sweep, picks the circle and then the spline in the 3D view, and waits for what the kernel says of it. */
async function sweepCircleAlongSpline(page: Page): Promise<void> {
  const [region] = (await snapshot(page)).regions;
  const splines = await page.evaluate(() =>
    (window.purrametric?.store.getState().views.Main.sketches ?? []).flatMap(({ curves }) =>
      curves.filter(({ curve }) => curve === 'nurbs').map(({ entity }) => entity),
    ),
  );
  if (region === undefined) {
    throw new Error('the circle has a region');
  }
  await choose(page, 'sweep');
  await clickObject(page, region);
  await page.getByRole('listbox', { name: 'Path' }).click();
  await clickFirstShown(page, splines);
  await settled(page);
}

test('a circle is swept along a spline of a 3D sketch through many points', async ({ page, kernel }) => {
  await drawCircleAndSpline(page, appUrl(kernel), SWINGING);
  await sweepCircleAlongSpline(page);
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const swept = await snapshot(page);
  expect(swept.features.at(-1)).toMatchObject({ type: 'sweep', status: 'ok' });
  expect(swept.faces).toBe(SWEPT_FACES);
  const height = SWINGING.at(-1)?.[2] ?? 0;
  expect(swept.top).toBeGreaterThanOrEqual(height);
  expect(swept.top).toBeLessThan(height + RADIUS);
});

test('a circle that keeps its direction ends level at the height of the spline, without a twist to set', async ({
  page,
  kernel,
}) => {
  await drawCircleAndSpline(page, appUrl(kernel), SWINGING);
  await sweepCircleAlongSpline(page);
  await expect(page.getByLabel('Twist')).toBeVisible();
  await expect(page.getByRole('listbox', { name: 'Direction' })).toBeVisible();
  await page.getByRole('combobox', { name: 'Orientation' }).selectOption({ label: 'Keeps its direction' });
  await expect(page.getByLabel('Twist')).toHaveCount(0);
  await expect(page.getByRole('listbox', { name: 'Direction' })).toHaveCount(0);
  await settled(page);
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const swept = await snapshot(page);
  expect(swept.features.at(-1)).toMatchObject({ type: 'sweep', status: 'ok' });
  expect(swept.faces).toBe(SWEPT_FACES);
  // The circle at the end lies in a plane parallel to Top, so nothing of it is higher than the spline.
  expect(swept.top).toBeCloseTo(SWINGING.at(-1)?.[2] ?? 0, 4);
});

test('a circle that keeps its direction does not follow a spline that comes back down', async ({ page, kernel }) => {
  await drawCircleAndSpline(page, appUrl(kernel), RETURNING);
  await sweepCircleAlongSpline(page);
  await page.getByRole('combobox', { name: 'Orientation' }).selectOption({ label: 'Keeps its direction' });
  await expect(page.locator('.pm-error')).toContainText('runs along the plane of the profile');
});

test('a sweep that would run through itself is refused with the reason', async ({ page, kernel }) => {
  await drawCircleAndSpline(page, appUrl(kernel), RETURNING);
  await sweepCircleAlongSpline(page);
  await expect(page.locator('.pm-error')).toContainText('the path comes closer to itself than the profile is wide');
});
