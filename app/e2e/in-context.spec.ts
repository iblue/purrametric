// A part edited in the context of its assembly as a user does it, against the real kernel: a sketch on the part takes a
// corner and a circle of another component by clicks, stays where it is when that component moves, follows it on
// request, and keeps what it took once the link is broken. The places are those of the parts' files, moved as the
// components are.
import type { Page } from '@playwright/test';

import { insert, leftColumn, moveAlongX, storePart } from './assembly';
import { appUrl, choose, expect, fileCommand, settled, snapshot, test } from './fixtures';
import { clickWorld, expectAt, openSketchView, type Position, SOLVED, type WorldPoint, worldToPage } from './sketch';

/** The height of the box above its origin, in mm: the plane of the sketch. */
const TOP = 10;

/** The corner of the top of the box nearest to the plate, in mm. */
const BOX_CORNER: Position = [20, 0];

/** The thickness of the plate, whose corner is its origin, in mm. */
const PLATE_TOP = 3;

/** The center of the hole of the plate in the plate, in mm. */
const HOLE: Position = [20, 10];

/** The radius of the hole of the plate, in mm. */
const HOLE_RADIUS = 5;

/** Where the plate stands beside the box along x at first, in mm. */
const ASIDE = 40;

/** How far the plate is moved away while the part is not edited, in mm. */
const AWAY = 12;

/** The ends of the line and the center of the circle of the open sketch, in mm. */
async function taken(
  page: Page,
): Promise<{ readonly line: readonly Position[]; readonly center: Position | undefined }> {
  const { points, entities } = await openSketchView(page);
  const at = (point: number) => points.find(({ name }) => name === point)?.position;
  const line = entities.flatMap(({ geometry }) => (geometry.type === 'line' ? [geometry.start, geometry.end] : []));
  const [center] = entities.flatMap(({ geometry }) => (geometry.type === 'circle' ? [geometry.center] : []));
  return {
    line: line.map(at).filter((position) => position !== undefined),
    center: center === undefined ? undefined : at(center),
  };
}

/** Expects the line from the corner of the box to that of the plate at `x`, and the circle on the hole of the plate. */
async function expectTaken(page: Page, x: number): Promise<void> {
  const { line, center } = await taken(page);
  expectAt(line[0], BOX_CORNER);
  expectAt(line[1], [x, 0]);
  expectAt(center, [x + HOLE[0], HOLE[1]]);
}

/** Edits the box in the context of the assembly. */
async function editBox(page: Page): Promise<void> {
  await page.getByRole('treeitem', { name: 'box<1>' }).click();
  await choose(page, 'editInContext');
  await expect(page.getByText('Editing box<1> in the context of the assembly')).toBeVisible();
}

/** Opens the sketch of the test, whose part is edited in context. */
async function openSketchAgain(page: Page): Promise<void> {
  await page.getByRole('treeitem', { name: 'Sketch 2', exact: true }).dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
}

/** Closes the open sketch with what it holds. */
async function closeSketch(page: Page): Promise<void> {
  await choose(page, 'finishSketch');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

/** Ends the edit in context. */
async function exitPart(page: Page): Promise<void> {
  await page.getByRole('button', { name: 'Exit Part', exact: true }).click();
  await expect(page.getByRole('treeitem', { name: 'plate<1>' })).toBeVisible();
}

/** Opens the page, puts the box and the plate beside it into a new assembly, and edits the box in its context. */
async function editBoxBesidePlate(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await storePart(page, 'extrude/blind/box.part.json', 'box');
  await storePart(page, 'extrude/blind/plate-with-hole.part.json', 'plate');
  page.once('dialog', (question) => void question.accept());
  await fileCommand(page, 'New Assembly');
  await insert(page, 'box');
  await insert(page, 'plate');
  await moveAlongX(page, 'plate<1>', ASIDE);
  await editBox(page);
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
}

test('a sketch of a part edited in context takes a corner and a circle of another component and follows it', async ({
  page,
  kernel,
}) => {
  await editBoxBesidePlate(page, appUrl(kernel));

  // A sketch on the top of the box, whose view shows the plate beside it from above.
  await clickWorld(page, [BOX_CORNER[0] / 2, HOLE[1] / 2, TOP]);
  await choose(page, 'sketch');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await expect.poll(() => page.evaluate(() => window.purrametricViewer?.moving() ?? true)).toBe(false);

  // A line from the corner of the box to that of the plate, and the edge of the hole by Convert Entities.
  await choose(page, 'tool.line');
  await clickWorld(page, [...BOX_CORNER, TOP]);
  await clickWorld(page, [ASIDE, 0, PLATE_TOP]);
  await page.keyboard.press('Escape');
  await page.keyboard.press('Escape');
  await clickWorld(page, [ASIDE + HOLE[0], HOLE[1] + HOLE_RADIUS, PLATE_TOP]);
  await expect(leftColumn(page).getByText('Edge of Extrude 1 of plate<1>')).toBeVisible();
  await choose(page, 'convertEntities');
  await expect(leftColumn(page).getByText('follows plate<1>')).toHaveCount(2);
  await expectTaken(page, ASIDE);
  expect((await snapshot(page)).notices).not.toContain('requestFailed');
  await closeSketch(page);
  await exitPart(page);

  // The plate moves away: the sketch stays, also when it is opened, until the references in context are updated.
  await moveAlongX(page, 'plate<1>', AWAY);
  await editBox(page);
  await openSketchAgain(page);
  await expectTaken(page, ASIDE);
  await closeSketch(page);
  await page.getByRole('button', { name: 'Update In-Context References', exact: true }).click();
  await openSketchAgain(page);
  await expectTaken(page, ASIDE + AWAY);

  // The link of the circle broken: the line alone follows the plate from then on.
  await leftColumn(page)
    .getByRole('button', { name: /^Break the link/ })
    .last()
    .click();
  await expect(leftColumn(page).getByText('follows plate<1>')).toHaveCount(1);
  await closeSketch(page);
  await exitPart(page);
  await moveAlongX(page, 'plate<1>', AWAY);
  await editBox(page);
  await page.getByRole('button', { name: 'Update In-Context References', exact: true }).click();
  await openSketchAgain(page);
  const { line, center } = await taken(page);
  expectAt(line[1], [ASIDE + 2 * AWAY, 0]);
  expectAt(center, [ASIDE + AWAY + HOLE[0], HOLE[1]]);
});

/** The points of the last entity of the kind `type` of the open sketch, a line or an arc, from its start to its end. */
async function endsOfLast(page: Page, type: 'line' | 'arc'): Promise<readonly (WorldPoint | undefined)[]> {
  return page.evaluate((kind) => {
    const sketch = window.purrametric?.store.getState().sketch;
    const last = sketch?.entities.findLast(({ geometry }) => geometry.type === kind)?.geometry;
    if (!sketch || (last?.type !== 'line' && last?.type !== 'arc')) {
      throw new Error('it was drawn');
    }
    return [last.start, last.end].map((name) => sketch.points.find((point) => point.name === name)?.position);
  }, type);
}

/** Expects a point of a 3D sketch at a place, within the accuracy of the solver. */
function expectPlace(actual: WorldPoint | undefined, place: WorldPoint): void {
  for (const [axis, coordinate] of place.entries()) {
    expect(Math.abs((actual?.[axis] ?? Number.NaN) - coordinate)).toBeLessThan(SOLVED);
  }
}

test('a 3D sketch of a part edited in context takes a centre, the middle of an edge and corners of another', async ({
  page,
  kernel,
}) => {
  await editBoxBesidePlate(page, appUrl(kernel));
  await choose(page, 'spatialSketch');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await expect.poll(() => page.evaluate(() => window.purrametricViewer?.moving() ?? true)).toBe(false);

  // Over the plate, which the pointer meets on its way, to the centre of the hole, then to the middle of the edge at
  // its front.
  await choose(page, 'tool.line');
  const front: WorldPoint = [ASIDE + HOLE[0], 0, PLATE_TOP];
  const center: WorldPoint = [ASIDE + HOLE[0], HOLE[1], PLATE_TOP];
  const over = await worldToPage(page, [ASIDE + HOLE[0] / 2, HOLE[1], PLATE_TOP]);
  await page.mouse.move(over.x, over.y, { steps: 3 });
  await settled(page);
  await clickWorld(page, center);
  await clickWorld(page, front);
  await page.keyboard.press('Escape');
  await page.keyboard.press('Escape');
  const line = await endsOfLast(page, 'line');
  expectPlace(line[0], center);
  expectPlace(line[1], front);
  await expect(leftColumn(page).getByText('follows plate<1>')).toHaveCount(2);

  // An arc between two corners of the plate over a free place. The first is an end of the edge the sketch follows
  // already and is shared with it, the second is taken anew.
  const [corner, behind]: readonly [WorldPoint, WorldPoint] = [
    [ASIDE, 0, PLATE_TOP],
    [ASIDE, 2 * HOLE[1], PLATE_TOP],
  ];
  await choose(page, 'tool.threePointArc');
  await clickWorld(page, corner);
  await clickWorld(page, behind);
  await clickWorld(page, [ASIDE - HOLE[1], HOLE[1], PLATE_TOP]);
  const arc = await endsOfLast(page, 'arc');
  expectPlace(arc[0], corner);
  expectPlace(arc[1], behind);
  await expect(leftColumn(page).getByText('follows plate<1>')).toHaveCount(3);
  expect((await snapshot(page)).notices).not.toContain('requestFailed');
});
