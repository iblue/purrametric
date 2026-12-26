// The conic of the sketcher, as a user meets it: the preview of the kernel from the third click on against what the
// fourth makes, with how full it is on the page, Escape at every stage, clicks faster than the kernel answers, undo and
// redo also in the middle of the tool, its fullness as a dimension that is edited and driven by a variable, each of its
// points dragged, its tangency to the lines it joins, and the solid on it after the part was saved and opened. Checked
// against what the kernel reported (the sketch in the store), never against pixels.
import { readFile } from 'node:fs/promises';
import { setTimeout as delay } from 'node:timers/promises';

import type { Page } from '@playwright/test';

import {
  appUrl,
  choose,
  downloadPart,
  expect,
  fileCommand,
  openFile,
  settled,
  snapshot,
  test,
  viewShown,
} from './fixtures';
import {
  addLine,
  addToSelection,
  clickAt,
  constraintTypes,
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

/** The triangle of most tests: the start, the end and the apex. */
const START: Position = [-60, -30];
const END: Position = [60, -34];
const APEX: Position = [-20, 50];

/** Where the last click sets how full the conic is: beside the way from the middle of the chord to the apex. */
const HALF_WAY: Position = [-16, 12];

/** By how much a slow kernel answers later, in ms: longer than eight clicks one after another take. */
const SLOW_ANSWER = 400;

/** What the corners of a conic of the size of these may move where only its fullness changes, in mm. */
const GIVES_WAY = 0.02;

/** The digits after the point with which the page shows a number. */
const SHOWN_DIGITS = 2;

/** The radius of the round at a corner of a conic, in mm: a tenth of its chord. */
const ROUND = 12;

/** What a round at a corner holds: it touches both curves, the sharp corner stays on both, and it has its radius. */
const ROUNDED = ['tangent', 'tangent', 'pointOnCurve', 'pointOnCurve', 'radius'];

/** The points of a conic where the kernel has them. */
interface Placed {
  readonly start: Position;
  readonly end: Position;
  readonly apex: Position;
  readonly shoulder: Position;
}

/** The conics of the open sketch, in their order. */
async function conics(page: Page): Promise<readonly Placed[]> {
  const { points, entities } = await openSketchView(page);
  const at = (name: number): Position => {
    const point = points.find((candidate) => candidate.name === name);
    if (!point) {
      throw new Error('a conic lies on points of the sketch');
    }
    return point.position;
  };
  return entities.flatMap(({ geometry }) =>
    geometry.type === 'conic'
      ? [{ start: at(geometry.start), end: at(geometry.end), apex: at(geometry.apex), shoulder: at(geometry.shoulder) }]
      : [],
  );
}

/** The only conic of the open sketch. */
async function conic(page: Page): Promise<Placed> {
  const [only, ...others] = await conics(page);
  if (!only || others.length > 0) {
    throw new Error('the sketch has one conic');
  }
  return only;
}

/** The difference of two positions. */
function minus(a: Position, b: Position): Position {
  return [a[0] - b[0], a[1] - b[1]];
}

/** The middle of the chord. */
function middle({ start, end }: Placed): Position {
  return [(start[0] + end[0]) / 2, (start[1] + end[1]) / 2];
}

/** How full a conic is: how far its shoulder lies from the middle of the chord on the way to the apex. */
function fullness(placed: Placed): number {
  return Math.hypot(...minus(placed.shoulder, middle(placed))) / Math.hypot(...minus(placed.apex, middle(placed)));
}

/** Whether two directions are parallel, by the sine of their angle. */
function areParallel(a: Position, b: Position): boolean {
  return Math.abs(a[0] * b[1] - a[1] * b[0]) < SOLVED * Math.hypot(...a) * Math.hypot(...b);
}

/** Moves the pointer to a position of the sketch and waits for the kernel. */
async function pointAt(page: Page, toPage: ToPage, at: Position): Promise<void> {
  const { x, y } = toPage(at);
  await page.mouse.move(x, y, { steps: 4 });
  await settled(page);
}

/** Where the label of the only dimension of the open sketch lies: it goes along with what it measures. */
function labelAt(page: Page): Promise<Position> {
  return page.evaluate(() => {
    const [only] = window.purrametric?.store.getState().sketch?.constraints ?? [];
    if (!only?.dimension?.label) {
      throw new Error('the sketch has a placed dimension');
    }
    const { anchor, label } = only.dimension;
    return [anchor[0] + label[0], anchor[1] + label[1]] as const;
  });
}

/** What the page asks for next, by how it begins; the status line repeats it. */
function hint(page: Page, text: string) {
  return page.locator('.pm-note', { hasText: text });
}

/** The value beside `Rho` on the page, or none while it shows none. */
async function shownRho(page: Page): Promise<number | null> {
  const row = page.locator('.pm-row').filter({ has: page.locator('.pm-label', { hasText: /^Rho$/u }) });
  if ((await row.count()) === 0) {
    return null;
  }
  return Number((await row.locator('.pm-field').textContent())?.replace(',', '.'));
}

/** Draws a conic with its tool, which stays active. */
async function drawConic(page: Page, toPage: ToPage, clicks = [START, END, APEX, HALF_WAY]): Promise<Placed> {
  await choose(page, 'tool.conic');
  for (const at of clicks) {
    // oxlint-disable-next-line no-await-in-loop
    await clickAt(page, toPage, at);
  }
  const drawn = (await conics(page)).at(-1);
  if (!drawn) {
    throw new Error('the conic was drawn');
  }
  return drawn;
}

/** Drags what lies at a position of the sketch to another one with the selection tool. */
async function drag(page: Page, toPage: ToPage, from: Position, to: Position): Promise<void> {
  await pointAt(page, toPage, from);
  await page.mouse.down();
  await pointAt(page, toPage, [(from[0] + to[0]) / 2, (from[1] + to[1]) / 2]);
  await pointAt(page, toPage, to);
  await page.mouse.up();
  await settled(page);
}

test('a conic is drawn as previewed, with how full it is on the page, undone and redone', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await choose(page, 'tool.conic');
  await expect(hint(page, 'Click the start and the end, then the apex')).toBeVisible();
  await clickAt(page, toPage, START);
  await clickAt(page, toPage, END);
  await pointAt(page, toPage, APEX);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('tangents.png') });
  expect(await shownRho(page)).toBeNull();
  await clickAt(page, toPage, APEX);

  // Every place the pointer goes to sets another conic of the same triangle.
  const seen: number[] = [];
  for (const at of [
    [-4, -20],
    [-16, 12],
    [-14, 40],
  ] as const) {
    // oxlint-disable-next-line no-await-in-loop
    await pointAt(page, toPage, at);
    // oxlint-disable-next-line no-await-in-loop
    const previewed = await conic(page);
    // The shoulder is the foot of the pointer on the way to the apex, and the page says how far along it lies.
    const along = minus(previewed.apex, middle(previewed));
    expect(areParallel(minus(previewed.shoulder, middle(previewed)), along)).toBe(true);
    // oxlint-disable-next-line no-await-in-loop
    const shown = await shownRho(page);
    expect(shown).toBeCloseTo(fullness(previewed), SHOWN_DIGITS);
    seen.push(fullness(previewed));
  }
  expect(seen).toEqual(seen.toSorted((a, b) => a - b));

  // Beyond the apex and below the chord there is none, and the page tells why; back between them there is one again.
  for (const nowhere of [
    [-30, 74],
    [10, -60],
  ] as const) {
    // oxlint-disable-next-line no-await-in-loop
    await pointAt(page, toPage, nowhere);
    // oxlint-disable-next-line no-await-in-loop
    await expect.poll(async () => (await conics(page)).length).toBe(0);
    // oxlint-disable-next-line no-await-in-loop
    expect(await shownRho(page)).toBeNull();
  }
  await page.screenshot({ path: testInfo.outputPath('nowhere.png') });
  await pointAt(page, toPage, HALF_WAY);
  const previewed = await conic(page);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('preview.png') });
  await page.mouse.down();
  await page.mouse.up();
  await expect.poll(() => page.evaluate(() => window.purrametric?.store.getState().sketch?.previewed.length)).toBe(0);
  const made = await conic(page);
  for (const point of ['start', 'end', 'apex', 'shoulder'] as const) {
    expectAt(made[point], previewed[point]);
  }
  const { entities } = await openSketchView(page);
  expect(entities.map(({ geometry }) => geometry.type)).toEqual(['conic', 'line', 'line']);
  expect(await constraintTypes(page)).toEqual([]);
  expect(await shownRho(page)).toBeNull();

  await page.keyboard.press('Control+z');
  await expect.poll(async () => (await openSketchView(page)).entities.length).toBe(0);
  await page.keyboard.press('Control+y');
  await expect.poll(async () => (await openSketchView(page)).entities.length).toBe(3);
  await page.keyboard.press('Escape');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('made.png') });
  expect((await snapshot(page)).notices).toEqual([]);
});

test('Escape drops the clicks at every stage and then the tool, and leaves nothing behind', async ({
  page,
  kernel,
}) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  const empty = await openSketchView(page);
  const asked = hint(page, 'Click the start and the end, then the apex');
  for (const count of [0, 1, 2, 3]) {
    // oxlint-disable-next-line no-await-in-loop
    await choose(page, 'tool.conic');
    for (const at of [START, END, APEX].slice(0, count)) {
      // oxlint-disable-next-line no-await-in-loop
      await clickAt(page, toPage, at);
    }
    // oxlint-disable-next-line no-await-in-loop
    await pointAt(page, toPage, HALF_WAY);
    // oxlint-disable-next-line no-await-in-loop
    expect(await conics(page)).toHaveLength(count === 3 ? 1 : 0);
    // oxlint-disable-next-line no-await-in-loop
    await page.keyboard.press('Escape');
    if (count > 0) {
      // oxlint-disable-next-line no-await-in-loop
      await expect(asked).toBeVisible();
      // oxlint-disable-next-line no-await-in-loop
      await page.keyboard.press('Escape');
    }
    // oxlint-disable-next-line no-await-in-loop
    await expect(asked).toBeHidden();
    // oxlint-disable-next-line no-await-in-loop
    await settled(page);
    // oxlint-disable-next-line no-await-in-loop
    expect(await openSketchView(page)).toEqual(empty);
  }
});

test('conics are drawn by clicks faster than the kernel answers, and an undo takes back a click before a conic', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // Every answer of the native kernel takes longer than all the clicks; the kernel in the page is as fast as it is.
  await page.route('**/api/kernel', async (route) => {
    await delay(SLOW_ANSWER);
    await route.continue();
  });
  await choose(page, 'tool.conic');
  const lower: readonly Position[] = [
    [70, -50],
    [-66, -52],
    [10, -84],
    [4, -66],
  ];
  for (const at of [START, END, APEX, HALF_WAY, ...lower]) {
    const { x, y } = toPage(at);
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.move(x, y);
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.down();
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.up();
  }
  await expect.poll(async () => (await conics(page)).length).toBe(2);
  await settled(page);
  const [first, second] = await conics(page);
  expect(first && Math.hypot(...minus(first.apex, APEX))).toBeLessThan(1);
  expect(second && Math.hypot(...minus(second.apex, [10, -84]))).toBeLessThan(1);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('two.png') });

  // An undo in the middle of the tool takes back the last click alone, and the conic goes on from the one before.
  await clickAt(page, toPage, [70, 60]);
  await clickAt(page, toPage, [-20, 90]);
  await page.keyboard.press('Control+z');
  await clickAt(page, toPage, [-66, 72]);
  await clickAt(page, toPage, [10, 94]);
  await clickAt(page, toPage, [4, 76]);
  await expect.poll(async () => (await conics(page)).length).toBe(3);
  const third = (await conics(page))[2];
  expect(third && Math.hypot(...minus(third.start, [70, 60]))).toBeLessThan(1);
  expect(third && Math.hypot(...minus(third.end, [-66, 72]))).toBeLessThan(1);
  // With no click held it takes back the conic.
  await page.keyboard.press('Control+z');
  await expect.poll(async () => (await conics(page)).length).toBe(2);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('its fullness is a dimension that is placed, edited and driven by a variable', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  // The variables are those of the part, which is edited with no sketch open.
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await page.evaluate(() => window.purrametric?.actions.setVariables([{ name: 'full', expression: '0.3' }], []));
  await page.getByRole('treeitem', { name: 'Sketch 1', exact: true }).dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  const toPage = await measureView(page);
  const drawn = await drawConic(page, toPage);
  await choose(page, 'tool.dimension');
  // The conic is picked at its shoulder's height beside it: on the curve, away from its points.
  const onCurve = placeOn(drawn, 0.8);
  await clickAt(page, toPage, onCurve);
  await clickAt(page, toPage, [30, 40]);
  const field = page.getByRole('textbox', { name: 'Rho (0 to 1)', exact: true });
  await expect(field).toBeFocused();
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('placed.png') });
  expect(Number(await field.inputValue())).toBeCloseTo(fullness(drawn), SHOWN_DIGITS);
  await field.fill('1.2');
  await expect(field).toHaveAttribute('aria-invalid', 'true');
  await field.fill('0.75');
  await field.press('Enter');
  await expect.poll(async () => fullness(await conic(page))).toBeCloseTo(0.75, 8);
  const held = await conic(page);
  // Its corners stay where they were drawn, but for about a thousandth of what the shoulder moves.
  for (const corner of ['start', 'end', 'apex'] as const) {
    expect(Math.hypot(...minus(held[corner], drawn[corner]))).toBeLessThan(GIVES_WAY);
  }
  await page.keyboard.press('Escape');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('edited.png') });

  // Double clicked, the label takes an expression, which follows the variable.
  const label = toPage(await labelAt(page));
  await page.mouse.move(label.x, label.y, { steps: 3 });
  await settled(page);
  await page.mouse.dblclick(label.x, label.y);
  await expect(field).toBeFocused();
  await field.fill('full * 2');
  await expect(field).toHaveAttribute('aria-invalid', 'false');
  await field.press('Enter');
  await expect.poll(async () => fullness(await conic(page))).toBeCloseTo(0.6, 8);
  await page.keyboard.press('Escape');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('driven.png') });
  // Opened and left as it is, a value that is shown rounded stays what it is.
  await page.evaluate(async () => {
    const app = window.purrametric;
    const name = app?.store.getState().sketch?.constraints[0]?.name;
    if (app && name !== undefined) {
      await app.actions.editSketch([{ type: 'setValue', constraint: { type: 'name', name }, value: 0.41421 }]);
    }
  });
  const moved = toPage(await labelAt(page));
  await page.mouse.move(moved.x, moved.y, { steps: 3 });
  await settled(page);
  await page.mouse.dblclick(moved.x, moved.y);
  await expect(field).toHaveValue('0.4142');
  await field.press('Enter');
  await expect(field).toHaveCount(0);
  await settled(page);
  expect(fullness(await conic(page))).toBeCloseTo(0.41421, 8);
  // With the conic alone selected, the page lists it as a constraint of the selection.
  await page.keyboard.press('Escape');
  await addToSelection(page, toPage, placeOn(await conic(page), 0.8));
  await expect(page.getByRole('listitem').filter({ hasText: 'Rho' })).toHaveCount(1);
  await page.screenshot({ path: testInfo.outputPath('listed.png') });
  expect((await snapshot(page)).notices).toEqual([]);
});

/** The place at the parameter `t` in [0, 1] of the rational quadratic of the points of a conic. */
function placeOn(placed: Placed, t: number): Position {
  const rho = fullness(placed);
  const [a, b, c] = [(1 - t) * (1 - t), (2 * rho * t * (1 - t)) / (1 - rho), t * t];
  const sum = a + b + c;
  const at = (axis: 0 | 1) => (a * placed.start[axis] + b * placed.apex[axis] + c * placed.end[axis]) / sum;
  return [at(0), at(1)];
}

test('each of its points is dragged: the shoulder makes it fuller, a corner keeps how full it is', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  const drawn = await drawConic(page, toPage);
  await choose(page, 'tool.select');
  await drag(page, toPage, drawn.shoulder, [10, 34]);
  const fuller = await conic(page);
  for (const corner of ['start', 'end', 'apex'] as const) {
    expect(Math.hypot(...minus(fuller[corner], drawn[corner]))).toBeLessThan(GIVES_WAY);
  }
  expect(fullness(fuller)).toBeGreaterThan(fullness(drawn) + 0.1);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('fuller.png') });
  // Past the apex it stays within the triangle.
  await drag(page, toPage, fuller.shoulder, [-34, 80]);
  const fullest = await conic(page);
  expect(fullness(fullest)).toBeGreaterThan(0.95);
  expect(fullness(fullest)).toBeLessThan(1);
  await page.keyboard.press('Control+z');
  await settled(page);
  expect(fullness(await conic(page))).toBeCloseTo(fullness(fuller), 6);

  for (const [corner, to] of [
    ['apex', [34, 62]],
    ['start', [-80, 6]],
    ['end', [74, -56]],
  ] as const) {
    // oxlint-disable-next-line no-await-in-loop
    const before = await conic(page);
    // oxlint-disable-next-line no-await-in-loop
    await drag(page, toPage, before[corner], to);
    // oxlint-disable-next-line no-await-in-loop
    const after = await conic(page);
    expect(Math.hypot(...minus(after[corner], to)), corner).toBeLessThan(1);
    expect(fullness(after), corner).toBeCloseTo(fullness(fuller), 6);
    for (const other of (['start', 'end', 'apex'] as const).filter((each) => each !== corner)) {
      expect(Math.hypot(...minus(after[other], before[other])), other).toBeLessThan(1e-2);
    }
  }
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('dragged.png') });
  expect((await snapshot(page)).notices).toEqual([]);
});

test('drawn between two lines with its apex where they meet it goes on from both, and tangency is a relation', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  const [left, right]: readonly [Position, Position] = [
    [-60, -30],
    [60, -30],
  ];
  await addLine(page, [-90, -60], left);
  await addLine(page, [80, -70], right);
  // The lines go on to (−60, −30) + s (30, 30) and (60, −30) + t (−20, 40), and meet at s = 8/3, t = 2: (20, 50).
  const placed = await drawConic(page, toPage, [left, right, [20, 50], [16, 6]]);
  await page.keyboard.press('Escape');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('between-lines.png') });
  expectAt(placed.start, left);
  expectAt(placed.end, right);
  expectAt(placed.apex, [20, 50]);
  // The apex was placed on both lines as they go on, and stays there: what they say of the line, it says of the conic.
  expect((await constraintTypes(page)).filter((type) => type === 'pointOnCurve')).toHaveLength(2);

  // A conic drawn beside a line becomes tangent to it by the relation of the page.
  await addLine(page, [-90, 60], [-50, 70]);
  const beside = await drawConic(page, toPage, [
    [-50, 70],
    [50, 74],
    [4, 96],
    [2, 86],
  ]);
  await page.keyboard.press('Escape');
  await addToSelection(page, toPage, [-70, 65]);
  await addToSelection(page, toPage, placeOn(beside, 0.7));
  await page.screenshot({ path: testInfo.outputPath('selected.png') });
  await page.locator('.pm-buttons').getByRole('button', { name: 'Tangent', exact: true }).click();
  await expect.poll(() => constraintTypes(page)).toContain('tangent');
  await settled(page);
  const [, tangent] = await conics(page);
  if (!tangent) {
    throw new Error('the second conic is there');
  }
  expect(fullness(tangent)).toBeCloseTo(fullness(beside), 6);
  // The line that ends where the conic begins goes on along its leg.
  const joined = (await lines(page)).find((ends) =>
    ends.some((end) => Math.hypot(...minus(end, tangent.start)) < SOLVED && ends[0] !== tangent.start),
  );
  if (!joined) {
    throw new Error('a line ends where the conic begins');
  }
  expect(areParallel(minus(joined[1], joined[0]), minus(tangent.apex, tangent.start))).toBe(true);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('tangent.png') });
  expect((await snapshot(page)).notices).toEqual([]);
});

test('the solid on a conic and its fullness come back out of a file', async ({ page, kernel }, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  const drawn = await drawConic(page, toPage);
  await choose(page, 'tool.line');
  await clickAt(page, toPage, drawn.start);
  await clickAt(page, toPage, drawn.end);
  await page.keyboard.press('Escape');
  await expect
    .poll(() => page.evaluate(() => window.purrametric?.store.getState().sketch?.regions.length ?? 0))
    .toBe(1);
  await page.evaluate(async () => {
    const app = window.purrametric;
    const sketch = app?.store.getState().sketch;
    const name = sketch?.entities.find(({ geometry }) => geometry.type === 'conic')?.name;
    if (!app || name === undefined) {
      throw new Error('the sketch has a conic');
    }
    await app.actions.editSketch([
      { type: 'addConstraint', constraint: { type: 'rho', conic: { type: 'name', name }, value: 0.65 } },
    ]);
  });
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await page.evaluate(async () => {
    const app = window.purrametric;
    if (!app) {
      throw new Error('the build for the tests exposes the app');
    }
    const regions = app.store.getState().views.Main.sketches.flatMap((sketch) => sketch.regions);
    await app.actions.edit({
      type: 'insert',
      spec: {
        type: 'extrude',
        profile: regions.map(({ name }) => name),
        extent: { type: 'oneSide', end: { type: 'blind', length: 30 } },
        flip: false,
        result: { type: 'solid', operation: { type: 'newBody' } },
        start: { type: 'sketch' },
        draft: null,
        secondDraft: null,
        direction: null,
      },
      expressions: [],
    });
  });
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);
  expect((await snapshot(page)).facesOfBodies).toBe(4);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('solid.png') });

  await fileCommand(page, 'Save');
  await page.getByRole('textbox', { name: 'Name', exact: true }).press('Enter');
  const file = testInfo.outputPath('arch.purr');
  await downloadPart(page, file);
  await openFile(page, { name: 'arch.purr', mimeType: 'application/json', buffer: await readFile(file) });
  await expect.poll(async () => (await snapshot(page)).bodies).toBe(1);
  // The sketch is a row under the feature that took it.
  await page.getByRole('treeitem', { name: 'Extrude 1' }).locator('.tree-toggle').first().click();
  await page.getByRole('treeitem', { name: 'Sketch 1', exact: true }).dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  expect(fullness(await conic(page))).toBeCloseTo(0.65, 8);
  expect(await constraintTypes(page)).toEqual(['rho']);
  expect((await snapshot(page)).notices).toEqual(['stored', 'opened']);
});

test('its corner with a line is rounded as previewed, and goes on from the line in the round', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-90, -60], START);
  const drawn = await drawConic(page, toPage);
  await choose(page, 'tool.fillet');
  await enter(page, 'Radius', ROUND);
  await pointAt(page, toPage, START);
  await expect.poll(() => constraintTypes(page)).toEqual(ROUNDED);
  const previewed = await conic(page);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('preview.png') });
  await clickAt(page, toPage, START);
  const made = await conic(page);
  for (const point of ['start', 'end', 'apex', 'shoulder'] as const) {
    expectAt(made[point], previewed[point]);
  }
  await page.keyboard.press('Escape');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('rounded.png') });
  // What is left is a part of the conic: it ends where it did, and its start lies on the conic that was drawn.
  expectAt(made.end, drawn.end);
  const pieces = 400;
  const places = Array.from({ length: pieces + 1 }, (_, k) => placeOn(drawn, k / pieces));
  const nearest = Math.min(...places.map((place) => Math.hypot(...minus(made.start, place))));
  // Two places next to each other lie closer than half a millimetre.
  expect(nearest).toBeLessThan(0.5);
  expect(Math.hypot(...minus(made.start, drawn.start))).toBeGreaterThan(1);
  const { entities, points } = await openSketchView(page);
  const round = entities.find(({ geometry }) => geometry.type === 'arc');
  if (round?.geometry.type !== 'arc') {
    throw new Error('the corner has a round');
  }
  const { center } = round.geometry;
  const centre = points.find(({ name }) => name === center)?.position;
  if (!centre) {
    throw new Error('the round has a centre');
  }
  // The conic leaves the round along its tangent.
  const [along, out] = [minus(made.apex, made.start), minus(made.start, centre)];
  expect(Math.hypot(...out)).toBeCloseTo(ROUND, 6);
  expect(Math.abs(along[0] * out[0] + along[1] * out[1])).toBeLessThan(SOLVED * Math.hypot(...along) * ROUND);

  await page.keyboard.press('Control+z');
  await expect.poll(() => constraintTypes(page)).toEqual([]);
  expect(await conic(page)).toEqual(drawn);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a tool that does not take a conic says so at the click, and leaves the sketch as it is', async ({
  page,
  kernel,
}, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-90, -60], START);
  const placed = await drawConic(page, toPage, [START, END, APEX, HALF_WAY]);
  await page.keyboard.press('Escape');
  const drawn = await openSketchView(page);
  // The corner with the line for Sketch Chamfer, a place on the conic away from its points and legs, and one in its
  // second half, whose end is extended to the line.
  const clicks: readonly (readonly [tool: string, at: readonly Position[]])[] = [
    ['tool.chamfer', [START]],
    ['tool.insertSplinePoint', [placeOn(placed, 0.25)]],
    ['tool.extend', [placeOn(placed, 0.75), [-75, -45]]],
  ];
  // A message that is told already is not told again, so each is dismissed before the next tool.
  const told = page.getByRole('alert').filter({ hasText: 'Conic 1 of Sketch 1 is of the wrong kind for this.' });
  for (const [tool, at] of clicks) {
    // oxlint-disable-next-line no-await-in-loop
    await choose(page, tool);
    for (const place of at) {
      // oxlint-disable-next-line no-await-in-loop
      await clickAt(page, toPage, place);
    }
    // oxlint-disable-next-line no-await-in-loop
    await expect(told).toBeVisible();
    // oxlint-disable-next-line no-await-in-loop
    await page.screenshot({ path: testInfo.outputPath(`${tool}.png`) });
    // oxlint-disable-next-line no-await-in-loop
    await told.click();
    // oxlint-disable-next-line no-await-in-loop
    await expect(told).toHaveCount(0);
  }
  const after = await openSketchView(page);
  expect(after.entities.map(({ name }) => name)).toEqual(drawn.entities.map(({ name }) => name));
  expect(await conic(page)).toEqual(placed);
});

test('the tool and the dimension speak German', async ({ page, kernel }, testInfo) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await page.getByRole('combobox', { name: 'Language', exact: true }).selectOption('de');
  await choose(page, 'tool.conic');
  await expect(hint(page, 'Anfang und Ende anklicken, dann die Spitze')).toBeVisible();
  for (const at of [START, END, APEX]) {
    // oxlint-disable-next-line no-await-in-loop
    await clickAt(page, toPage, at);
  }
  await pointAt(page, toPage, HALF_WAY);
  expect(await shownRho(page)).toBeCloseTo(fullness(await conic(page)), SHOWN_DIGITS);
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('preview.png') });
  await clickAt(page, toPage, HALF_WAY);
  const drawn = await conic(page);
  await choose(page, 'tool.dimension');
  await clickAt(page, toPage, placeOn(drawn, 0.8));
  await clickAt(page, toPage, [30, 40]);
  const field = page.getByRole('textbox', { name: 'Rho (0 bis 1)', exact: true });
  await expect(field).toBeFocused();
  await field.fill('0,4');
  await page.screenshot({ path: testInfo.outputPath('dimension.png') });
  await field.press('Enter');
  await expect.poll(async () => fullness(await conic(page))).toBeCloseTo(0.4, 8);
  await page.keyboard.press('Escape');
  await viewShown(page);
  await page.screenshot({ path: testInfo.outputPath('made.png') });
});
