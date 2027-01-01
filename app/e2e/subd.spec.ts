// The SubD mode as a user meets it, against the real kernel: a box created from the tab SubD, a face of it selected and
// dragged up by the manipulator, an edge loop inserted, an edge creased, the cage finished into a solid body, opened
// again by a double-click on its feature, an edit undone, and the cage cancelled. Every step is checked against what the
// kernel reported (the cage and its surface in the store, the part and its views), never against pixels.
import { appUrl, expect, snapshot, test, settled } from './fixtures';
import {
  BOX_FACES,
  cage,
  choose,
  chooseSpace,
  clickAt,
  createBox,
  dragArrow,
  edgeMiddle,
  faceCentre,
  openSubdTab,
  screenOf,
  startNewPart,
  vertexAt,
} from './subd';

/** The half width of the box the tool Box makes, in mm: the vertices of its cage lie at −10, 0 and 10 in x and y. */
const HALF = 10;

/** The height of the box, in mm: the vertices of its cage lie at 0, 10 and 20 in z, the box standing on the plane Top. */
const HEIGHT = 20;

/** How much a face of 10 mm must have moved after a drag of its arrow by a few dozen pixels, at least, in mm. */
const MOVED_AT_LEAST = 1;

/** The bit of the flags of an edge that tells it is a crease (see `edge_flags` of the protocol). */
const CREASE = 1;

test('a SubD box has a face dragged, a loop inserted and an edge creased, is finished, opened again, edited and cancelled', async ({
  page,
  kernel,
}) => {
  await startNewPart(page, appUrl(kernel));
  await createBox(page);
  let state = await cage(page);
  expect([state.vertices.length, state.edges.length, state.faces.length]).toEqual([26, 48, BOX_FACES]);
  expect(state.surface.meshes).toBeGreaterThan(0);
  expect(state.error).toBeNull();
  const surfaceTop = state.surface.top ?? 0;

  // A face on top: its centre is seen, a click selects it, and the manipulator appears at it.
  const top = state.faces.find((face) => {
    const [x, y, z] = faceCentre(state, face);
    return z === HEIGHT && x > 0 && y > 0;
  });
  if (!top) {
    throw new Error('the box has a face on top');
  }
  await clickAt(page, await screenOf(page, faceCentre(state, top)));
  state = await cage(page);
  expect(state.selection).toEqual([{ kind: 'face', number: top.number }]);

  // Dragging the arrow along z of the world moves the face with the cage and the surface, in one step of the history.
  const pivot = faceCentre(state, top);
  await chooseSpace(page, 'World');
  await dragArrow(page, pivot, 2);
  state = await cage(page);
  const moved = top.corners.map((corner) => vertexAt(state, corner)[2]);
  expect(Math.min(...moved)).toBeGreaterThan(HEIGHT + MOVED_AT_LEAST);
  expect(state.canUndo).toBe(true);
  expect(state.previewing).toBe(false);
  expect(state.surface.top ?? 0).toBeGreaterThan(surfaceTop + MOVED_AT_LEAST);

  // A loop across a ring of edges: the edge at the middle of the right side, up and down.
  const before = state;
  const vertical = state.edges.find((edge) => {
    const [a, b] = edge.vertices.map((vertex) => vertexAt(before, vertex));
    return a && b && a[0] === HALF && b[0] === HALF && a[1] === 0 && b[1] === 0 && Math.min(a[2], b[2]) === 0;
  });
  if (!vertical) {
    throw new Error('the box has an edge up the middle of its right side');
  }
  await clickAt(page, await screenOf(page, edgeMiddle(state, vertical)));
  state = await cage(page);
  expect(state.selection).toEqual([{ kind: 'edge', number: vertical.number }]);
  await choose(page, 'subd.insertLoop');
  await expect.poll(async () => (await cage(page)).tool).toBe('insertLoop');
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  await page.getByRole('button', { name: 'Apply', exact: true }).click();
  await settled(page);
  state = await cage(page);
  expect(state.previewing).toBe(false);
  expect(state.faces.length).toBeGreaterThan(BOX_FACES);

  // A crease: an edge along the bottom at the front.
  const bottom = state.edges.find((edge) => {
    const [a, b] = edge.vertices.map((vertex) => vertexAt(state, vertex));
    return a && b && a[1] === -HALF && b[1] === -HALF && a[2] === 0 && b[2] === 0 && a[0] !== b[0];
  });
  if (!bottom) {
    throw new Error('the box has an edge along the bottom at the front');
  }
  await page.keyboard.press('Escape');
  await settled(page);
  await clickAt(page, await screenOf(page, edgeMiddle(state, bottom)));
  await choose(page, 'subd.crease');
  await settled(page);
  state = await cage(page);
  expect(state.edges.find((edge) => edge.number === bottom.number)?.flags).toBeDefined();
  expect((state.edges.find((edge) => edge.number === bottom.number)?.flags ?? 0) & CREASE).toBe(CREASE);

  // Finish: the cage becomes a solid body of the part, shown in the view.
  const faces = state.faces.length;
  await choose(page, 'finishSubd');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  let finished = await snapshot(page);
  expect(finished.features.map((feature) => [feature.type, feature.status])).toEqual([['subd', 'ok']]);
  expect(finished.bodies).toBe(1);
  expect(finished.faces).toBeGreaterThan(0);
  expect(await page.evaluate(() => window.purrametric?.store.getState().views.Main.bodies[0]?.solid)).toBe(true);

  // A double-click on the feature in the tree opens its cage again, as it was finished.
  await page.locator('.tree-row', { hasText: 'SubD' }).first().dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  state = await cage(page);
  expect(state.faces.length).toBe(faces);
  expect(state.canUndo).toBe(false);

  // An edit, undone with the shortcut.
  const face = state.faces[0];
  if (!face) {
    throw new Error('the cage has a face');
  }
  await openSubdTab(page);
  await clickAt(page, await screenOf(page, faceCentre(state, face)));
  await page.keyboard.press('Delete');
  await settled(page);
  expect((await cage(page)).faces.length).toBeLessThan(faces);
  await page.keyboard.press('Control+z');
  await settled(page);
  expect((await cage(page)).faces.length).toBe(faces);

  // Cancel leaves the part as it was.
  await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  finished = await snapshot(page);
  expect(finished.features.map((feature) => feature.type)).toEqual(['subd']);
  expect(finished.bodies).toBe(1);
});

test('a SubD box chosen and finished without applying it is a solid body', async ({ page, kernel }) => {
  // As a user does it: the tool Box shows its preview, and Finish takes what the cage shows.
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  await choose(page, 'subd.box');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  await choose(page, 'finishSubd');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  const finished = await snapshot(page);
  expect(finished.features.map((feature) => [feature.type, feature.status])).toEqual([['subd', 'ok']]);
  expect(finished.bodies).toBe(1);
  expect(await page.evaluate(() => window.purrametric?.store.getState().views.Main.bodies[0]?.solid)).toBe(true);
  // The kernel refused nothing: no notice of a request that failed.
  expect(await page.evaluate(() => window.purrametric?.store.getState().notices.length)).toBe(0);
});
