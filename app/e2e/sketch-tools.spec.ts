// The tools and relations of the sketcher that change what is drawn, as a user meets them: the ellipse, split, extend,
// collinear and symmetric. Checked against what the kernel reported (the sketch in the store), never against pixels.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';
import type { Op } from '@purrametric/store';

import { appUrl, choose, CURVE_SCAN_STEP, expect, pointAtObject, snapshot, test, settled } from './fixtures';
import {
  addCircle,
  addLine,
  addToSelection,
  clickAt,
  constraintTypes,
  drawnKinds,
  enter,
  expectAt,
  lines,
  measureView,
  openSketch,
  openSketchView,
  type Position,
  SOLVED,
  type ToPage,
} from './sketch';

test('an ellipse is drawn from its centre, the end of a semi-axis and its width', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await choose(page, 'tool.ellipse');
  await clickAt(page, toPage, [10, 10]);
  await clickAt(page, toPage, [40, 10]);
  await clickAt(page, toPage, [20, 25]);
  const { points, entities } = await openSketchView(page);
  const geometry = entities.at(-1)?.geometry;
  if (geometry?.type !== 'ellipse') {
    throw new Error('an ellipse was drawn');
  }
  const at = (name: number) => points.find((point) => point.name === name)?.position ?? [0, 0];
  const [center, major, minor] = [at(geometry.center), at(geometry.major), at(geometry.minor)];
  const along = [major[0] - center[0], major[1] - center[1]] as const;
  const across = [minor[0] - center[0], minor[1] - center[1]] as const;
  expect(Math.abs(along[0] * across[0] + along[1] * across[1])).toBeLessThan(SOLVED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a line is split where it is clicked, and at the crossing of two lines on both', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 10], [40, 10]);
  await choose(page, 'tool.split');
  await clickAt(page, toPage, [-25, 10]);
  expect(await lines(page)).toHaveLength(2);
  expect(await constraintTypes(page)).toEqual(['collinear']);
  // Off the middle of the piece it crosses, which would snap first, and off the axes of the origin.
  await addLine(page, [20, -20], [20, 60]);
  // At the crossing: the horizontal line is split, its new point on the vertical one.
  await clickAt(page, toPage, [20, 10], [2, 0]);
  const pieces = await lines(page);
  expect(pieces).toHaveLength(4);
  const crossing = pieces.find(([start]) => Math.hypot(start[0] - 20, start[1] - 10) < 1);
  expectAt(crossing?.[0], [20, 10]);
  expect((await constraintTypes(page)).toSorted()).toEqual(['collinear', 'collinear', 'pointOnCurve']);
  // The new point now splits the vertical line it lies on.
  await clickAt(page, toPage, [20, 10]);
  expect(await lines(page)).toHaveLength(5);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a line is extended at the clicked end to the clicked curve, with a preview over it', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 10], [0, 10]);
  await addLine(page, [35, -20], [35, 50]);
  await choose(page, 'tool.extend');
  await clickAt(page, toPage, [-5, 10]);
  // Beside the curve nothing changes; over it the kernel previews the extension.
  const { x, y } = toPage([35, 30]);
  await page.mouse.move(x, y, { steps: 3 });
  await expect.poll(async () => (await lines(page))[0]?.[1][0]).toBeCloseTo(35, 6);
  const beside = toPage([20, 35]);
  await page.mouse.move(beside.x, beside.y, { steps: 3 });
  await expect.poll(async () => (await lines(page))[0]?.[1][0]).toBeCloseTo(0, 6);
  await clickAt(page, toPage, [35, 30]);
  const [extended] = await lines(page);
  expectAt(extended?.[0], [-30, 10]);
  expectAt(extended?.[1], [35, 10]);
  expect(await constraintTypes(page)).toEqual(['pointOnCurve']);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a spline is extended at the clicked end to the clicked line, and what it was stays', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [45, -40], [45, 40]);
  // A spline over three fit points with natural ends, from which it goes straight on.
  await choose(page, 'tool.spline');
  await clickAt(page, toPage, [-30, 0]);
  await clickAt(page, toPage, [0, 20]);
  await clickAt(page, toPage, [30, 0]);
  await page.keyboard.press('Enter');
  const spline = async () => {
    const { entities, points } = await openSketchView(page);
    const curve = entities.find(({ geometry }) => geometry.type === 'interpolatingSpline')?.geometry;
    const at = new Map(points.map((point) => [point.name, point.position]));
    return curve?.type === 'interpolatingSpline' ? curve.points.map((point) => at.get(point)) : [];
  };
  await expect.poll(async () => (await spline()).length).toBe(3);
  const drawn = await spline();
  const relations = await constraintTypes(page);
  await choose(page, 'tool.extend');
  await clickAt(page, toPage, [28, 2]);
  // Over the line the kernel previews the extension, and it stays while the pointer rests there.
  const { x, y } = toPage([45, -10]);
  await page.mouse.move(x, y, { steps: 3 });
  await expect.poll(async () => (await spline()).length).toBe(4);
  await page.mouse.move(x, y + 2, { steps: 2 });
  await expect.poll(async () => (await spline()).length).toBe(4);
  await clickAt(page, toPage, [45, -10]);
  const fit = await spline();
  expect(fit).toHaveLength(4);
  expect(fit.slice(0, 3)).toEqual(drawn);
  expect(fit[3]?.[0]).toBeCloseTo(45, 6);
  expect(await constraintTypes(page)).toEqual([...relations, 'pointOnCurve']);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('an extension that meets its target nowhere is refused with a message', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 10], [0, 10]);
  await addCircle(page, [30, 40], 10);
  await choose(page, 'tool.extend');
  await clickAt(page, toPage, [-5, 10]);
  await clickAt(page, toPage, [30, 30]);
  expectAt((await lines(page))[0]?.[1], [0, 10]);
  expect((await snapshot(page)).notices).toHaveLength(1);
});

test('two lines become collinear', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 10], [-10, 12]);
  await addLine(page, [10, 14], [30, 12]);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [-22, 10.8]);
  await addToSelection(page, toPage, [23, 12.7]);
  await choose(page, 'constraint.collinear');
  await expect.poll(() => constraintTypes(page)).toEqual(['collinear']);
  const [first, second] = await lines(page);
  if (!first || !second) {
    throw new Error('two lines were added');
  }
  const [start, end] = first;
  const [dx, dy] = [end[0] - start[0], end[1] - start[1]];
  for (const [x, y] of second) {
    expect(Math.abs(dx * (y - start[1]) - dy * (x - start[0])) / Math.hypot(dx, dy)).toBeLessThan(SOLVED);
  }
});

test('two points become mirror images at a line', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // The axis, and a line on each side whose upper ends are mirrored.
  await addLine(page, [0, -30], [0, 45]);
  await addLine(page, [-30, 5], [-22, 30]);
  await addLine(page, [28, 5], [18, 33]);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [-22, 30]);
  await addToSelection(page, toPage, [18, 33]);
  await addToSelection(page, toPage, [0, 20]);
  await choose(page, 'constraint.symmetric');
  await expect.poll(() => constraintTypes(page)).toEqual(['symmetric']);
  const [axis, left, right] = await lines(page);
  if (!axis || !left || !right) {
    throw new Error('three lines were added');
  }
  const [a, b] = [left[1], right[1]];
  const along = [axis[1][0] - axis[0][0], axis[1][1] - axis[0][1]] as const;
  const length = Math.hypot(along[0], along[1]);
  const across = [b[0] - a[0], b[1] - a[1]] as const;
  expect(Math.abs(across[0] * along[0] + across[1] * along[1]) / length).toBeLessThan(SOLVED);
  const middle = [(a[0] + b[0]) / 2 - axis[0][0], (a[1] + b[1]) / 2 - axis[0][1]] as const;
  expect(Math.abs(along[0] * middle[1] - along[1] * middle[0]) / length).toBeLessThan(SOLVED);
});

test('a point of a spline and a drawn point are deleted, and the spline goes on', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  const fit: readonly Position[] = [
    [-30, 10],
    [-10, 30],
    [15, 8],
    [35, 25],
  ];
  await page.evaluate(async (positions) => {
    await window.purrametric?.actions.editSketch([
      ...positions.map(([x, y]) => ({ type: 'addPoint' as const, position: [x, y, 0] as [number, number, number] })),
      {
        type: 'addEntity',
        geometry: {
          type: 'interpolatingSpline',
          points: positions.map((_, op) => ({ type: 'created' as const, op, index: 0 })),
          ends: { type: 'open', start: null, end: null },
          nodes: null,
        },
        construction: false,
      },
    ]);
  }, fit);
  await choose(page, 'tool.point');
  await clickAt(page, toPage, [10, -20]);
  const drawn = await openSketchView(page);
  expect(drawn.entities.map(({ geometry }) => geometry.type)).toEqual(['interpolatingSpline', 'point']);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [10, -20]);
  await page.keyboard.press('Delete');
  await expect.poll(async () => (await openSketchView(page)).entities.length).toBe(1);
  await addToSelection(page, toPage, [-10, 30]);
  await page.keyboard.press('Delete');
  await expect.poll(async () => (await openSketchView(page)).points.length).toBe(4);
  const [spline] = (await openSketchView(page)).entities;
  expect(spline?.geometry.type === 'interpolatingSpline' && spline.geometry.points).toHaveLength(3);
  expect((await snapshot(page)).notices).toEqual([]);
});

/** The object of the operation `op` of the batch itself. */
const created = (op: number) => ({ type: 'created' as const, op, index: 0 });

/**
 * Halfway between the first two fit points (-30, 0) and (0, 30) of the natural spline that goes on to (30, 0): x runs
 * evenly, y as 30 (3u - u³) / 2 up to the middle.
 */
const ON_SPLINE: Position = [-15, 20.625];

test('a spline is split where it is clicked and trimmed at a line through its fit point', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  const points: readonly Position[] = [
    [-30, 0],
    [0, 30],
    [30, 0],
    [0, 10],
  ];
  await page.evaluate(
    async (batch) => {
      await window.purrametric?.actions.editSketch(batch);
    },
    [
      ...points.map(([x, y]): Op => ({ type: 'addPoint', position: [x, y, 0] })),
      {
        type: 'addEntity',
        geometry: {
          type: 'interpolatingSpline',
          points: [created(0), created(1), created(2)],
          ends: { type: 'open', start: null, end: null },
          nodes: null,
        },
        construction: false,
      } satisfies Op,
      {
        type: 'addEntity',
        geometry: { type: 'line', start: created(3), end: created(1) },
        construction: false,
      } satisfies Op,
    ],
  );
  const splines = async () =>
    (await openSketchView(page)).entities.flatMap(({ geometry }) =>
      geometry.type === 'interpolatingSpline' ? [geometry.points.length] : [],
    );
  await choose(page, 'tool.split');
  await clickAt(page, toPage, [0, 30]);
  await expect.poll(splines).toEqual([2, 2]);
  await page.evaluate(() => window.purrametric?.actions.undoSketch());
  await expect.poll(splines).toEqual([3]);
  await choose(page, 'tool.trim');
  await clickAt(page, toPage, ON_SPLINE);
  await expect.poll(splines).toEqual([2]);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a polygon has the number of sides of the page of its tool', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await choose(page, 'tool.polygon');
  await page.getByRole('textbox', { name: 'Sides', exact: true }).fill('5');
  await clickAt(page, toPage, [15, 10]);
  await clickAt(page, toPage, [35, 18]);
  const sides = await lines(page);
  expect(sides).toHaveLength(5);
  const lengths = sides.map(([start, end]) => Math.hypot(end[0] - start[0], end[1] - start[1]));
  for (const length of lengths) {
    expect(Math.abs(length - (lengths[0] ?? 0))).toBeLessThan(SOLVED);
  }
  expect((await snapshot(page)).notices).toEqual([]);
});

/**
 * Draws an open spline on Top, makes a plane normal to it at its start and opens a sketch there, which looks along the
 * spline; resolves with the names of the spline and its start point and where that lies in the open sketch.
 */
async function sketchAcrossSplineStart(
  page: Page,
  url: string,
): Promise<{ readonly spline: number; readonly start: number; readonly at: Position }> {
  await openSketch(page, url);
  const toPage = await measureView(page);
  await choose(page, 'tool.spline');
  for (const at of [
    [-30, 10],
    [0, 30],
    [25, -5],
  ] as const) {
    // One click after the other, as a hand clicks.
    // oxlint-disable-next-line no-await-in-loop
    await clickAt(page, toPage, at);
  }
  await page.keyboard.press('Enter');
  await expect.poll(() => drawnKinds(page)).toEqual(['interpolatingSpline']);
  const [spline] = (await openSketchView(page)).entities;
  const start = spline?.geometry.type === 'interpolatingSpline' ? spline.geometry.points[0] : undefined;
  if (!spline || start === undefined) {
    throw new Error('a spline starts at its first fit point');
  }
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const at = await page.evaluate(
    async ([curve, reference]) => {
      const app = window.purrametric;
      if (!app) throw new Error('the build for the tests exposes the app');
      const inserted = async (spec: Parameters<typeof app.actions.beginFeature>[0]) => {
        await app.actions.edit({ type: 'insert', spec, expressions: [] });
        const feature = app.store.getState().part?.features.at(-1);
        if (feature?.status.type !== 'ok') throw new Error('the feature is built');
        return feature.name;
      };
      const plane = await inserted({
        type: 'plane',
        definition: { type: 'normalToCurve', curve, point: { type: 'on', reference } },
        flip: false,
      });
      const sketch = await inserted({ type: 'sketch', placement: { type: 'on', reference: plane }, flip: false });
      await app.actions.openSketch(sketch);
      const state = app.store.getState();
      const frame = state.sketch?.frame;
      const world = state.views.Base.sketches.flatMap(({ points }) => points).find(({ point }) => point === reference);
      if (!frame || !world) throw new Error('the sketch is open, and the model before it has the start of the spline');
      const along = (axis: readonly [number, number, number]) =>
        axis.reduce((sum, c, i) => sum + c * ((world.position[i] ?? 0) - (frame.origin[i] ?? 0)), 0);
      return [along(frame.x), along(frame.y)] as const;
    },
    [spline.name, start] as const,
  );
  return { spline: spline.name, start, at };
}

/** Where the circle of the polygon drawn last has its centre, and what the sketch takes from outside, by source. */
async function polygonCentre(page: Page): Promise<{ readonly at: Position | undefined; readonly sources: number[] }> {
  const { points, entities } = await openSketchView(page);
  const circle = entities.findLast(({ geometry }) => geometry.type === 'circle')?.geometry;
  const centre = circle?.type === 'circle' ? circle.center : undefined;
  const sources = await page.evaluate(
    () => window.purrametric?.store.getState().sketch?.derivations.flatMap((derivation) => derivation.sources) ?? [],
  );
  return { at: points.find(({ name }) => name === centre)?.position, sources };
}

test('the centre of a polygon is put on the start of a spline of an earlier sketch', async ({ page, kernel }) => {
  const { start, at } = await sketchAcrossSplineStart(page, appUrl(kernel));
  const toPage = await measureView(page);
  const centre: Position = [at[0] - 13, at[1] - 11];
  await choose(page, 'tool.polygon');
  await clickAt(page, toPage, centre);
  await clickAt(page, toPage, [centre[0] + 7, centre[1] + 3]);
  expect((await polygonCentre(page)).sources).toEqual([]);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, centre);
  await addToSelection(page, toPage, at);
  expect((await snapshot(page)).selection).toContain(start);
  await choose(page, 'constraint.coincident');
  await expect.poll(async () => (await polygonCentre(page)).sources).toEqual([start]);
  expectAt((await polygonCentre(page)).at, at);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('the centre of a polygon is put where a spline of an earlier sketch pierces the plane', async ({
  page,
  kernel,
}) => {
  const { spline, at } = await sketchAcrossSplineStart(page, appUrl(kernel));
  const toPage = await measureView(page);
  const centre: Position = [at[0] - 13, at[1] - 11];
  await choose(page, 'tool.polygon');
  await clickAt(page, toPage, centre);
  await clickAt(page, toPage, [centre[0] + 7, centre[1] + 3]);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, centre);
  const onSpline = await pointAtObject(page, spline, CURVE_SCAN_STEP);
  await page.keyboard.down('Shift');
  await page.mouse.click(onSpline.x, onSpline.y);
  await page.keyboard.up('Shift');
  expect((await snapshot(page)).selection).toContain(spline);
  await choose(page, 'constraint.pierce');
  await expect.poll(async () => (await polygonCentre(page)).sources).toEqual([spline]);
  expectAt((await polygonCentre(page)).at, at);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a polygon is drawn around the start of a spline of an earlier sketch', async ({ page, kernel }) => {
  const { start, at } = await sketchAcrossSplineStart(page, appUrl(kernel));
  const toPage = await measureView(page);
  await choose(page, 'tool.polygon');
  await clickAt(page, toPage, at, [2, 2]);
  await clickAt(page, toPage, [at[0] + 7, at[1] + 3]);
  await expect.poll(async () => (await polygonCentre(page)).sources).toEqual([start]);
  expectAt((await polygonCentre(page)).at, at);
  expect((await snapshot(page)).notices).toEqual([]);
});

/** The requests of the page that the kernel refused or that failed otherwise, by kind. */
function failedRequests(page: Page): Promise<readonly string[]> {
  return page.evaluate(
    () =>
      window.purrametric?.store
        .getState()
        .requestLog.filter(({ status }) => status === 'failed')
        .map(({ type }) => type) ?? [],
  );
}

test('a spline goes through the start of a spline of an earlier sketch, previewed there without a refusal', async ({
  page,
  kernel,
}) => {
  const { start, at } = await sketchAcrossSplineStart(page, appUrl(kernel));
  const toPage = await measureView(page);
  await choose(page, 'tool.spline');
  await clickAt(page, toPage, [at[0] + 20, at[1] + 12]);
  // The pointer comes to rest on the point outside the sketch, moves on it and clicks. The kernel previews the spline
  // that ends there with the reference geometry of that point, which is no target of its own: the pointer stays on
  // the point outside, and the click takes that.
  await clickAt(page, toPage, at, [2, 2]);
  // The spline goes on from there: every preview of it names the point outside again.
  await clickAt(page, toPage, [at[0] - 15, at[1] + 9]);
  await page.keyboard.press('Enter');
  await expect.poll(() => drawnKinds(page)).toEqual(['interpolatingSpline']);
  const { points, entities } = await openSketchView(page);
  const [spline] = entities;
  const through = spline?.geometry.type === 'interpolatingSpline' ? spline.geometry.points : [];
  expect(through).toHaveLength(3);
  // Its middle point is the one the sketch takes from the start of the earlier spline, where that lies.
  const taken = await page.evaluate(() => {
    const sketch = window.purrametric?.store.getState().sketch;
    return {
      sources: sketch?.derivations.flatMap((derivation) => derivation.sources) ?? [],
      points: sketch?.points.filter((point) => point.derivation !== null).map((point) => point.name) ?? [],
      previewed: sketch?.previewed ?? [],
    };
  });
  expect(taken.sources).toEqual([start]);
  expect(taken.points).toEqual([through[1]]);
  expect(taken.previewed).toEqual([]);
  expectAt(points.find(({ name }) => name === through[1])?.position, at);
  expect(await failedRequests(page)).toEqual([]);
  expect((await snapshot(page)).notices).toEqual([]);
});

/**
 * Draws an open spline on Top, leaves the sketch and opens a second sketch on Top, which has the spline as a curve of
 * the model before it; resolves with the name of the spline and the map of the second sketch to the page.
 */
async function sketchOverSpline(
  page: Page,
  url: string,
): Promise<{ readonly spline: number; readonly toPage: ToPage }> {
  await openSketch(page, url);
  const first = await measureView(page);
  await choose(page, 'tool.spline');
  for (const at of [
    [-30, 10],
    [0, 30],
    [25, -5],
  ] as const) {
    // One click after the other, as a hand clicks.
    // oxlint-disable-next-line no-await-in-loop
    await clickAt(page, first, at);
  }
  await page.keyboard.press('Enter');
  await expect.poll(() => drawnKinds(page)).toEqual(['interpolatingSpline']);
  const [spline] = (await openSketchView(page)).entities;
  if (!spline) {
    throw new Error('a spline was drawn');
  }
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  return { spline: spline.name, toPage: await measureView(page) };
}

/**
 * The curve the open sketch has taken of the object `source` outside it, as the sketch shows it: the positions along
 * it in the plane of the sketch.
 */
async function takenCurve(page: Page, source: number): Promise<readonly Position[]> {
  const flat = await page.evaluate((outside) => {
    const sketch = window.purrametric?.store.getState().sketch;
    const derivation = sketch?.derivations.find(({ sources }) => sources.includes(outside))?.name;
    const taken = sketch?.entities.find((entity) => derivation !== undefined && entity.derivation === derivation);
    return [...(taken?.polylines[0] ?? [])];
  }, source);
  const along: Position[] = [];
  for (let i = 0; i + 2 < flat.length; i += 3) {
    along.push([flat[i] ?? 0, flat[i + 1] ?? 0]);
  }
  if (along.length < 2) {
    throw new Error('the sketch shows the curve it took');
  }
  return along;
}

/**
 * Where a position lies along a curve given by positions along it: its distance from the nearest chord, the length of
 * the curve up to its foot there, the whole length, and the direction of that chord.
 */
function alongCurve(
  curve: readonly Position[],
  [x, y]: Position,
): { readonly gap: number; readonly before: number; readonly whole: number; readonly direction: Position } {
  let nearest = { gap: Number.POSITIVE_INFINITY, before: 0, direction: [1, 0] as Position };
  let run = 0;
  for (let i = 0; i + 1 < curve.length; i += 1) {
    const [ax, ay] = curve[i] ?? [0, 0];
    const [bx, by] = curve[i + 1] ?? [0, 0];
    const length = Math.hypot(bx - ax, by - ay);
    if (length > 0) {
      const direction: Position = [(bx - ax) / length, (by - ay) / length];
      const along = Math.min(Math.max((x - ax) * direction[0] + (y - ay) * direction[1], 0), length);
      const gap = Math.hypot(x - ax - direction[0] * along, y - ay - direction[1] * along);
      if (gap < nearest.gap) {
        nearest = { gap, before: run + along, direction };
      }
    }
    run += length;
  }
  return { ...nearest, whole: run };
}

/**
 * The position on the entity `name` of the open sketch at the share `share` of its length, on the polyline the sketch
 * shows of it: where a click meets the curve away from its points.
 */
async function alongShown(page: Page, name: number, share: number): Promise<Position> {
  const flat = await page.evaluate(
    (entity) => [
      ...(window.purrametric?.store.getState().sketch?.entities.find((e) => e.name === entity)?.polylines[0] ?? []),
    ],
    name,
  );
  const shown: Position[] = [];
  for (let i = 0; i + 2 < flat.length; i += 3) {
    shown.push([flat[i] ?? 0, flat[i + 1] ?? 0]);
  }
  const lengths = shown.slice(1).map(([x, y], i) => Math.hypot(x - (shown[i]?.[0] ?? 0), y - (shown[i]?.[1] ?? 0)));
  let left = share * lengths.reduce((sum, length) => sum + length, 0);
  for (const [i, length] of lengths.entries()) {
    const [from, to] = [shown[i], shown[i + 1]];
    if (from && to && left <= length) {
      const t = length > 0 ? left / length : 0;
      return [from[0] + t * (to[0] - from[0]), from[1] + t * (to[1] - from[1])];
    }
    left -= length;
  }
  throw new Error('the sketch shows the entity as a curve');
}

/**
 * How far a point may lie off the curve the sketch shows it on, and how far the two halves of a curve may differ in
 * length as the sketch shows them, in mm: the curve is shown by chords in single precision.
 */
const ON_SHOWN_CURVE = 0.05;

/** How far the directions of two tangent curves may differ as the sketch shows one of them by chords, as a sine. */
const ALONG_SHOWN_CURVE = 0.05;

/** Adds the object named `name` outside the sketch to the selection, by a click where the pointer hovers it. */
async function addObjectToSelection(page: Page, name: number): Promise<void> {
  const at = await pointAtObject(page, name, CURVE_SCAN_STEP);
  await page.keyboard.down('Shift');
  await page.mouse.click(at.x, at.y);
  await page.keyboard.up('Shift');
  expect((await snapshot(page)).selection).toContain(name);
}

test('the end of a line is put in the middle of a spline of an earlier sketch, where it halves its length', async ({
  page,
  kernel,
}) => {
  const { spline, toPage } = await sketchOverSpline(page, appUrl(kernel));
  // Under the arch of the spline, where the view that shows the spline shows the plane.
  await addLine(page, [-15, 8], [5, 12]);
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [5, 12]);
  expect((await snapshot(page)).selection).toHaveLength(1);
  await addObjectToSelection(page, spline);
  await choose(page, 'constraint.midpoint');
  await expect.poll(() => constraintTypes(page)).toEqual(['midpoint']);
  await settled(page);
  expect(await failedRequests(page)).toEqual([]);
  expect((await snapshot(page)).notices).toEqual([]);
  const [line] = await lines(page);
  if (!line) {
    throw new Error('the line stays');
  }
  const { gap, before, whole } = alongCurve(await takenCurve(page, spline), line[1]);
  expect(gap).toBeLessThan(ON_SHOWN_CURVE);
  expect(whole).toBeGreaterThan(60);
  expect(Math.abs(2 * before - whole)).toBeLessThan(ON_SHOWN_CURVE);
});

test('the offset of a spline of an earlier sketch follows it until it is extended, and is a spline then', async ({
  page,
  kernel,
}) => {
  const { spline, toPage } = await sketchOverSpline(page, appUrl(kernel));
  // Below the start of the spline, which comes up from there.
  await addLine(page, [-60, -5], [10, -5]);
  await choose(page, 'tool.select');
  await addObjectToSelection(page, spline);
  await choose(page, 'offsetEntities');
  await enter(page, 'Distance (mm)', 3);
  await page.locator('.pm-ok').click();
  await expect.poll(() => drawnKinds(page)).toEqual(['line', 'fixedCurve']);
  const following = () =>
    page.evaluate(() => window.purrametric?.store.getState().sketch?.derivations.map(({ kind }) => kind.type));
  expect(await following()).toEqual(['offset']);
  const parallel = (await openSketchView(page)).entities.find(({ geometry }) => geometry.type === 'fixedCurve');
  if (!parallel) {
    throw new Error('the offset has a curve');
  }
  await choose(page, 'tool.extend');
  await clickAt(page, toPage, await alongShown(page, parallel.name, 0.2));
  await clickAt(page, toPage, [-15, -5]);
  await expect.poll(following).toEqual([]);
  expect(await failedRequests(page)).toEqual([]);
  expect((await snapshot(page)).notices).toEqual([]);
  // The spline of the user ends on the line, and its shape is theirs to change.
  const { entities, points } = await openSketchView(page);
  const own = entities.find(({ geometry }) => geometry.type === 'controlPointSpline')?.geometry;
  const start = own?.type === 'controlPointSpline' ? own.points[0] : undefined;
  expect(points.find(({ name }) => name === start)?.position[1]).toBeCloseTo(-5, 6);
});

/** How high the curve `name` of the open sketch comes, as it is shown. */
function topOf(page: Page, name: number): Promise<number> {
  return page.evaluate((entity) => {
    const shown = window.purrametric?.store.getState().sketch?.entities.find((e) => e.name === entity)?.polylines[0];
    return Math.max(...[...(shown ?? [])].filter((_, i) => i % 3 === 1));
  }, name);
}

test('a spline of the sketch is offset, the offset follows it, and is a spline of its own once extended', async ({
  page,
  kernel,
}) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [45, -40], [45, 40]);
  await choose(page, 'tool.spline');
  await clickAt(page, toPage, [-30, 0]);
  await clickAt(page, toPage, [0, 20]);
  await clickAt(page, toPage, [30, 0]);
  await page.keyboard.press('Enter');
  await expect.poll(() => drawnKinds(page)).toEqual(['line', 'interpolatingSpline']);
  const named = async (kind: string) => {
    const found = (await openSketchView(page)).entities.find(({ geometry }) => geometry.type === kind);
    if (!found) {
      throw new Error(`the sketch has a curve of the kind ${kind}`);
    }
    return found.name;
  };
  const spline = await named('interpolatingSpline');
  await choose(page, 'tool.select');
  await clickAt(page, toPage, await alongShown(page, spline, 0.3));
  expect((await snapshot(page)).selection).toEqual([spline]);
  await choose(page, 'offsetEntities');
  await enter(page, 'Distance (mm)', 5);
  // The kernel previews it before it is confirmed.
  const previewed = () =>
    page.evaluate(() => {
      const sketch = window.purrametric?.store.getState().sketch;
      const names = new Set(sketch?.previewed);
      return sketch?.entities.filter(({ name }) => names.has(name)).map(({ geometry }) => geometry.type);
    });
  await expect.poll(previewed).toEqual(['fixedCurve']);
  await page.locator('.pm-ok').click();
  const following = () =>
    page.evaluate(() => window.purrametric?.store.getState().sketch?.derivations.map(({ ownSources }) => ownSources));
  await expect.poll(following).toEqual([[spline]]);
  const parallel = await named('fixedCurve');
  // To the left of the spline, whose top is its second point.
  expect(await topOf(page, parallel)).toBeCloseTo(25, 1);
  // The top of the spline is dragged up, and the offset goes along.
  await settled(page);
  const [from, to] = [toPage([0, 20]), toPage([0, 30])];
  await page.mouse.move(from.x, from.y);
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 5 });
  await page.mouse.up();
  await expect.poll(() => topOf(page, spline)).toBeGreaterThan(28);
  await settled(page);
  expect((await topOf(page, parallel)) - (await topOf(page, spline))).toBeCloseTo(5, 1);
  // A double click on the offset changes its distance.
  const on = toPage(await alongShown(page, parallel, 0.3));
  await page.mouse.dblclick(on.x, on.y);
  await enter(page, 'Distance (mm)', 8);
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await topOf(page, parallel)) - (await topOf(page, spline))).toBeCloseTo(8, 1);
  // Extended to the line it is a spline of the user, and the one it was taken from stays.
  const before = await topOf(page, spline);
  await choose(page, 'tool.extend');
  await clickAt(page, toPage, await alongShown(page, parallel, 0.9));
  await clickAt(page, toPage, [45, -20]);
  await expect.poll(following).toEqual([]);
  // Besides the lines, among them the legs of the new spline.
  const curves = (await drawnKinds(page)).filter((kind) => kind !== 'line');
  expect(curves).toEqual(['interpolatingSpline', 'controlPointSpline']);
  expect(await topOf(page, spline)).toBe(before);
  expect(await failedRequests(page)).toEqual([]);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a spline whose end is put on a spline of an earlier sketch is made tangent to it there', async ({
  page,
  kernel,
}) => {
  const { spline: earlier, toPage } = await sketchOverSpline(page, appUrl(kernel));
  await choose(page, 'tool.spline');
  // Under the arch of the earlier spline, where the view that shows it shows the plane.
  for (const at of [
    [-18, 6],
    [-8, 10],
    [6, 14],
  ] as const) {
    // One click after the other, as a hand clicks.
    // oxlint-disable-next-line no-await-in-loop
    await clickAt(page, toPage, at);
  }
  await page.keyboard.press('Enter');
  await expect.poll(() => drawnKinds(page)).toEqual(['interpolatingSpline']);
  const drawn = (await openSketchView(page)).entities[0];
  const through = drawn?.geometry.type === 'interpolatingSpline' ? drawn.geometry.points : [];
  const end = through.at(-1);
  if (!drawn || end === undefined) {
    throw new Error('a spline was drawn');
  }
  // Its end is put on the earlier spline, which the sketch takes as it is.
  await choose(page, 'tool.select');
  await addToSelection(page, toPage, [6, 14]);
  expect((await snapshot(page)).selection).toEqual([end]);
  await addObjectToSelection(page, earlier);
  await choose(page, 'constraint.pointOnCurve');
  await expect.poll(() => constraintTypes(page)).toEqual(['pointOnCurve']);
  await settled(page);
  // The spline and the earlier one, alone: tangent where the one ends on the other.
  await page.evaluate(() => window.purrametric?.actions.select([]));
  await addToSelection(page, toPage, await alongShown(page, drawn.name, 0.25));
  expect((await snapshot(page)).selection).toEqual([drawn.name]);
  await addObjectToSelection(page, earlier);
  await choose(page, 'constraint.tangent');
  await expect.poll(() => constraintTypes(page)).toEqual(['pointOnCurve', 'tangent']);
  await settled(page);
  expect(await failedRequests(page)).toEqual([]);
  expect((await snapshot(page)).notices).toEqual([]);
  // The spline has a handle at that end, and the leg from the end to it runs along the earlier spline there.
  const { points, entities } = await openSketchView(page);
  const now = entities.find(({ name }) => name === drawn.name)?.geometry;
  const handle = now?.type === 'interpolatingSpline' && now.ends.type === 'open' ? now.ends.end : null;
  const at = (name: number | null): Position => {
    const point = points.find((candidate) => candidate.name === name);
    if (!point) {
      throw new Error('a point of the sketch');
    }
    return point.position;
  };
  const [from, to] = [at(end), at(handle)];
  const length = Math.hypot(to[0] - from[0], to[1] - from[1]);
  const { gap, direction } = alongCurve(await takenCurve(page, earlier), from);
  expect(gap).toBeLessThan(ON_SHOWN_CURVE);
  expect(length).toBeGreaterThan(1);
  const sine = Math.abs((to[0] - from[0]) * direction[1] - (to[1] - from[1]) * direction[0]) / length;
  expect(sine).toBeLessThan(ALONG_SHOWN_CURVE);
});

/** The strings and the fonts of the texts of the open sketch. */
async function texts(page: Page): Promise<readonly (readonly [string, string])[]> {
  const { entities } = await openSketchView(page);
  return entities.flatMap(({ geometry }) =>
    geometry.type === 'text' ? [[geometry.text, geometry.font] as const] : [],
  );
}

/**
 * The middle of the left edge of an `I` of Open Sans, a rectangle, seen from the start of a text of the height 10 mm, in
 * mm: 201 and 731 of the 2048 units of its em, which is 10 mm / 0.72.
 */
const EDGE_OF_I: Position = [(201 / 2048) * (10 / 0.72), (731 / 2048) * (10 / 0.72)];

test('a text is placed with one click, typed at once, and changed with a double click', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await choose(page, 'tool.text');
  const field = page.getByRole('textbox', { name: 'Text', exact: true });
  // Before the click the kernel previews the text at the pointer, without any setting.
  const { x, y } = toPage([-20, 10]);
  await page.mouse.move(x, y, { steps: 3 });
  await expect.poll(() => texts(page)).toEqual([['Text', 'OpenSans-Regular.ttf']]);
  await clickAt(page, toPage, [-20, 10]);
  await expect(field).toBeFocused();
  // The string is selected, so typing replaces it; the sketch shows it while it is typed.
  await page.keyboard.type('IL');
  await expect.poll(() => texts(page)).toEqual([['IL', 'OpenSans-Regular.ttf']]);
  // A click elsewhere applies it and places no other text: without the tool, whose preview follows the pointer, it is
  // the only one.
  await clickAt(page, toPage, [30, -20]);
  await choose(page, 'tool.select');
  await expect.poll(() => texts(page)).toEqual([['IL', 'OpenSans-Regular.ttf']]);
  // On the left edge of the I, which Open Sans draws as a rectangle.
  // The origin of the sketch, the start of the text, and the point above it.
  const { points } = await openSketchView(page);
  expect(points).toHaveLength(3);
  const start = points[1]?.position ?? [0, 0];
  const on = toPage([start[0] + EDGE_OF_I[0], start[1] + EDGE_OF_I[1]]);
  await page.mouse.dblclick(on.x, on.y);
  await expect(field).toBeFocused();
  await page.keyboard.type('I');
  await page.keyboard.press('Escape');
  // The kernel has answered the preview of what was typed and its end: the string the page held before is no sign of
  // either.
  await settled(page);
  await expect.poll(() => texts(page)).toEqual([['IL', 'OpenSans-Regular.ttf']]);
  await page.getByRole('combobox', { name: 'Font', exact: true }).selectOption({ label: 'Roboto Slab' });
  await expect.poll(() => texts(page)).toEqual([['IL', 'RobotoSlab-Regular.ttf']]);
  // A text without a string is none.
  await field.fill('');
  await clickAt(page, toPage, [30, -20]);
  await expect.poll(() => texts(page)).toEqual([]);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a font is loaded from a file, stays after a reload, and a broken one is refused', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  await measureView(page);
  await choose(page, 'tool.text');
  const load = async (name: string, buffer: Buffer) => {
    const chooser = page.waitForEvent('filechooser');
    await page.getByRole('button', { name: 'Load font…', exact: true }).click();
    await (await chooser).setFiles({ name, mimeType: 'font/ttf', buffer });
  };
  const font = page.getByRole('combobox', { name: 'Font', exact: true });
  await load('Broken.ttf', Buffer.from('no font'));
  await expect.poll(async () => (await snapshot(page)).notices.length).toBe(1);
  await expect(font).toHaveValue('OpenSans-Regular.ttf');
  await load('Mine.ttf', await readFile('public/fonts/DroidSansMono.ttf'));
  await expect(font).toHaveValue('Mine.ttf');
  await page.reload();
  const loaded = () => page.evaluate(() => window.purrametric?.store.getState().fonts.at(-1)?.name);
  await expect.poll(loaded).toBe('Mine.ttf');
});
