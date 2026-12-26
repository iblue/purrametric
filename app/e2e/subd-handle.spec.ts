// Editing a cage directly, as a hand does it, against the real kernel: the box a tool shows is made by the click on it, a
// vertex, an edge and a face are dragged themselves and by the arrows of the handle that stands on them, each drag is one
// step of the history, a number typed after a drag is its exact length, a soft selection follows, and a key shows the
// shape before the last change. Every step is checked against the cage the kernel reported.
import type { Page } from '@playwright/test';

import { appUrl, expect, settled, snapshot, test } from './fixtures';
import {
  BOX_FACES,
  cage,
  type CageState,
  centreOf,
  choose,
  chooseSpace,
  clickAt,
  DRAG_PX,
  dragArrow,
  edgeBetweenPoints,
  faceAtCentre,
  fingerprint,
  movedTo,
  openSubdTab,
  type Point,
  screenOf,
  startNewPart,
  undo,
  vertexAtPoint,
} from './subd';

/** How much an element must have moved at least after a drag of a few dozen pixels, in mm. */
const MOVED_AT_LEAST = 1;

/** How far a coordinate the kernel sends in single precision may lie from the exact one, in mm, at a few dozen mm. */
const CLOSE = 1e-4;

/** The steps of a drag: enough that each is a frame the preview follows. */
const STEPS = 6;

/** The middle of the top of the box, a corner of its top, and the middle of one of the four faces on its top, in mm. */
const TOP: Point = [0, 0, 20];
const CORNER: Point = [10, 10, 20];
const TOP_FACE: Point = [5, 5, 20];

/** Presses at the place of the cage that is seen at `at`, moves the pointer up the screen by `DRAG_PX`, and releases. */
async function dragUp(page: Page, at: Point): Promise<void> {
  const { x, y } = await screenOf(page, at);
  await page.mouse.move(x, y, { steps: 3 });
  await page.mouse.down();
  await page.mouse.move(x, y - DRAG_PX, { steps: STEPS });
  await page.mouse.up();
  await settled(page);
}

/** The way a vertex went that stood at a point. */
function wayOf(before: CageState, after: CageState, from: Point): Point {
  const to = movedTo(before, after, from);
  return [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
}

/** The length of a vector. */
function lengthOf([x, y, z]: Point): number {
  return Math.hypot(x, y, z);
}

test('a cage is edited by dragging what is seen of it: each drag is one step, and a number typed after it is exact', async ({
  page,
  kernel,
}) => {
  // The box as the tool shows it, not applied: a click on a vertex of it makes it, ends the tool and selects the vertex.
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  await choose(page, 'subd.box');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  await expect.poll(async () => (await cage(page)).faces.length).toBe(BOX_FACES);
  await settled(page);
  await clickAt(page, await screenOf(page, TOP));
  const box = await cage(page);
  expect(box.tool).toBeNull();
  expect(box.previewing).toBe(false);
  expect(box.selection).toEqual([vertexAtPoint(box, TOP)]);

  // The vertex dragged itself goes along the normal of the surface, straight up here, without a tool or a button.
  await dragUp(page, TOP);
  let state = await cage(page);
  expect(state.tool).toBeNull();
  expect(state.previewing).toBe(false);
  const [x, y, z] = wayOf(box, state, TOP);
  expect(z).toBeGreaterThan(MOVED_AT_LEAST);
  expect(Math.hypot(x, y)).toBeLessThan(CLOSE);

  // A number typed at once is the length of that drag, in the same step of the history.
  const field = page.getByRole('textbox', { name: 'Moved' });
  await expect(field).toBeVisible();
  await page.keyboard.type('5');
  await expect(field).toBeFocused();
  await page.keyboard.press('Enter');
  await settled(page);
  state = await cage(page);
  expect(lengthOf(wayOf(box, state, TOP))).toBeCloseTo(5, 4);
  await expect(field).not.toBeFocused();

  // While B is held the view shows the shape before that change, and the cage stays what it is.
  const looking = () => page.evaluate(() => window.purrametric?.store.getState().subd?.lookingBack);
  await page.keyboard.down('b');
  expect(await looking()).toBe(true);
  await page.keyboard.up('b');
  expect(await looking()).toBe(false);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
  await expect(field).toHaveCount(0);

  // An edge under an arrow of that handle is selected by a click, then dragged.
  const middle = centreOf([TOP, [10, 0, 20]]);
  await clickAt(page, await screenOf(page, middle));
  expect((await cage(page)).selection).toEqual([edgeBetweenPoints(box, TOP, [10, 0, 20])]);
  await dragUp(page, middle);
  state = await cage(page);
  const edge = [wayOf(box, state, TOP), wayOf(box, state, [10, 0, 20])] as const;
  // Both ends go the same way, along the mean normal.
  expect(lengthOf(edge[0])).toBeGreaterThan(MOVED_AT_LEAST);
  edge[0].forEach((coordinate, i) => expect(coordinate).toBeCloseTo(edge[1][i] ?? NaN, 4));
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));

  // A face that is not selected is dragged at once and becomes the selection, and again where it was grabbed, at the
  // centre of the handle that stands on it now.
  await page.keyboard.press('Escape');
  await dragUp(page, TOP_FACE);
  expect((await cage(page)).selection).toEqual([faceAtCentre(box, TOP_FACE)]);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
  await dragUp(page, TOP_FACE);
  state = await cage(page);
  expect(wayOf(box, state, TOP)[2]).toBeGreaterThan(MOVED_AT_LEAST);
  expect(lengthOf(wayOf(box, state, CORNER))).toBeCloseTo(lengthOf(wayOf(box, state, TOP)), 4);
  await undo(page);

  // The arrow of the handle on it, along an axis of the world.
  await chooseSpace(page, 'World');
  await dragArrow(page, TOP_FACE, 0);
  state = await cage(page);
  const [along, across, up] = wayOf(box, state, CORNER);
  expect(along).toBeGreaterThan(MOVED_AT_LEAST);
  expect(Math.hypot(across, up)).toBeLessThan(CLOSE);
  await undo(page);

  // With a softness of two rings the vertices around the selection follow, less than it.
  await page.getByRole('slider', { name: 'Softness', exact: true }).fill('2');
  await settled(page);
  await page.keyboard.press('Escape');
  await clickAt(page, await screenOf(page, TOP));
  await dragUp(page, TOP);
  state = await cage(page);
  const [own, near] = [lengthOf(wayOf(box, state, TOP)), lengthOf(wayOf(box, state, [10, 0, 20]))];
  expect(near).toBeGreaterThan(CLOSE);
  expect(near).toBeLessThan(own);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
});
