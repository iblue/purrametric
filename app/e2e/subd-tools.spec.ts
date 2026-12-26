// The tools of the SubD mode that were missing, against the real kernel: a cylinder made from the tab, a sketch arc turned
// about an axis, a boundary chain matched to a sketch line with the deviation shown, a drag in the space Normal, and an
// Alt drag that is one step of the history. Every step is checked against what the kernel reported.
import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test, settled } from './fixtures';
import { addLine, openSketch } from './sketch';
import {
  addArc,
  applyTool,
  BOX_FACES,
  cage,
  choose,
  clickAt,
  createBox,
  deviation,
  chooseSpace,
  dragArrowAlong,
  faceCentre,
  finishSketch,
  openSubdTab,
  pickCurve,
  screenOf,
  sketchCurves,
  startNewPart,
  toolValues,
  vertexAt,
  type CageState,
  type Point,
} from './subd';

/** The height of the cylinder the tool Cylinder makes with its defaults, in mm. */
const CYLINDER_HEIGHT = 20;

/** How far the highest point of the surface of a cylinder may lie from its height, in mm: it is a flat cap. */
const CAP_TOLERANCE = 0.5;

/** How far a matched chain may lie from the line it was matched to, in mm: the chain is fitted to its points. */
const MATCHED = 1e-3;

/** How much a vertex must have moved after a drag of its arrow by a few dozen pixels, at least, in mm. */
const MOVED_AT_LEAST = 1;

/** How far a vertex may lie from where it stood and still be counted as unmoved, in mm. */
const UNMOVED = 1e-6;

/** The radius of the arc that is revolved, in mm. */
const ARC_RADIUS = 10;

/** Chooses an option of a choice of the page of the tool by the text of its label. */
async function chooseOption(page: Page, label: string, option: string): Promise<void> {
  await page.getByLabel(label, { exact: true }).selectOption({ label: option });
  await settled(page);
}

test('a cylinder is made from the tab, with its caps, and finished into a solid body', async ({ page, kernel }) => {
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  await choose(page, 'subd.cylinder');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  await applyTool(page);
  const state = await cage(page);
  expect(state.error).toBeNull();
  // Sixteen faces around and two along make 32; the two caps are discs of quads on top of them.
  expect(state.faces.length).toBeGreaterThan(32);
  expect(state.surface.meshes).toBeGreaterThan(0);
  expect(state.surface.top ?? 0).toBeGreaterThan(CYLINDER_HEIGHT - CAP_TOLERANCE);
  expect(state.surface.top ?? 0).toBeLessThan(CYLINDER_HEIGHT + CAP_TOLERANCE);
  const heights = state.vertices.map((vertex) => vertex.position[2]);
  expect(Math.min(...heights)).toBeCloseTo(0, 9);
  expect(Math.max(...heights)).toBeCloseTo(CYLINDER_HEIGHT, 9);
  await choose(page, 'finishSubd');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const finished = await snapshot(page);
  expect(finished.features.map((feature) => [feature.type, feature.status])).toEqual([['subd', 'ok']]);
  expect(finished.bodies).toBe(1);
  expect(await page.evaluate(() => window.purrametric?.store.getState().views.Main.bodies[0]?.solid)).toBe(true);
});

test('an arc of a sketch is picked in the view and revolved about an axis into a cage', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const half = ARC_RADIUS * Math.SQRT1_2;
  await addArc(page, [0, 0], [ARC_RADIUS, 0], [half, half], [0, ARC_RADIUS]);
  await settled(page);
  await finishSketch(page);
  await openSubdTab(page);
  await choose(page, 'subd.revolve');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  // The curves of the sketch are those of the model before the feature; the field of the tool is active, so the pointer
  // hovers them, and a click picks the arc into it.
  const [arc] = await sketchCurves(page);
  if (arc === undefined) {
    throw new Error('the sketch has an arc');
  }
  await pickCurve(page, arc);
  expect((await toolValues(page))['curves']).toEqual([arc]);
  // The arc starts on the x axis: turned about it, it makes the shell of a hemisphere with a fan at its pole.
  await chooseOption(page, 'Axis', 'X');
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  await applyTool(page);
  const state = await cage(page);
  expect(state.error).toBeNull();
  expect(state.faces.length).toBeGreaterThan(0);
  expect(state.surface.meshes).toBeGreaterThan(0);
  // Every vertex of the cage lies on or around the x axis at the distance of the arc, and not beyond the pole.
  const reach = Math.max(...state.vertices.map((vertex) => Math.hypot(vertex.position[1], vertex.position[2])));
  expect(reach).toBeGreaterThan(ARC_RADIUS * 0.9);
  expect(reach).toBeLessThan(ARC_RADIUS * 1.2);
});

test('a boundary chain is matched to a line of a sketch, and the deviation of the match is shown', async ({
  page,
  kernel,
}) => {
  // The line lies beside the front edge of the plane the tool Plane makes (y = −10), at y = −15.
  const LINE_Y = -15;
  await openSketch(page, appUrl(kernel));
  await addLine(page, [-12, LINE_Y], [12, LINE_Y]);
  await finishSketch(page);
  await openSubdTab(page);
  await choose(page, 'subd.plane');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  await applyTool(page);
  let state = await cage(page);
  // The chain: the three vertices along the front edge, from left to right, selected in that order.
  const chain = [-10, 0, 10].map((x) => {
    const found = state.vertices.find((vertex) => vertex.position[0] === x && vertex.position[1] === -10);
    if (found === undefined) {
      throw new Error(`the plane has a vertex at (${x}, −10)`);
    }
    return found;
  });
  const [first, ...rest] = chain;
  if (first === undefined) {
    throw new Error('the chain has vertices');
  }
  await clickAt(page, await screenOf(page, first.position));
  for (const vertex of rest) {
    // One after the other: the order of the picks is the order of the chain.
    // oxlint-disable-next-line no-await-in-loop
    await clickAt(page, await screenOf(page, vertex.position), 'Control');
  }
  expect((await cage(page)).selection.map((element) => element.number)).toEqual(chain.map((vertex) => vertex.number));
  await choose(page, 'subd.match');
  await expect.poll(async () => (await cage(page)).tool).toBe('match');
  const [line] = await sketchCurves(page);
  if (line === undefined) {
    throw new Error('the sketch has a line');
  }
  await pickCurve(page, line);
  expect((await toolValues(page))['target']).toEqual([line]);
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  // The kernel measured how far the boundary of the surface lies from the line, and the page shows it.
  await expect.poll(() => deviation(page)).not.toBeNull();
  await expect(page.getByText('Largest deviation', { exact: true })).toBeVisible();
  await applyTool(page);
  state = await cage(page);
  expect(state.error).toBeNull();
  for (const vertex of chain) {
    expect(Math.abs(vertexAt(state, vertex.number)[1] - LINE_Y)).toBeLessThan(MATCHED);
  }
  expect(await deviation(page)).toBeLessThan(MATCHED * 100);
});

/** The frame the kernel reports for the selection of the open cage, as the manipulator stands in it. */
function selectionFrame(page: Page) {
  return page.evaluate(async () => {
    const app = window.purrametric;
    const open = app?.store.getState().subd;
    if (!app || !open) {
      throw new Error('a cage is open');
    }
    const frame = await app.actions.subdFrame([...open.selection.values()]);
    if (frame === null) {
      throw new Error('the kernel reports a frame');
    }
    return frame;
  });
}

/** The face of the box above the middle of its top, on the side of positive x and y, and the state it was read from. */
async function topFace(page: Page): Promise<{ state: CageState; face: CageState['faces'][number] }> {
  const state = await cage(page);
  const face = state.faces.find((candidate) => {
    const [x, y, z] = faceCentre(state, candidate);
    return z === 20 && x > 0 && y > 0;
  });
  if (!face) {
    throw new Error('the box has a face on top');
  }
  return { state, face };
}

test('a drag in the space Normal moves every vertex along its own normal, not all of them the same way', async ({
  page,
  kernel,
}) => {
  await startNewPart(page, appUrl(kernel));
  await createBox(page);
  const { state, face } = await topFace(page);
  await clickAt(page, await screenOf(page, faceCentre(state, face)));
  // The handle stands at the face in the space Normal without a tool chosen: in the frame of the selection: the mean normal of the surface at the four corners of the face.
  await expect.poll(async () => (await selectionFrame(page)).z[2]).toBeGreaterThan(0.5);
  const frame = await selectionFrame(page);
  await dragArrowAlong(page, faceCentre(state, face), frame.z);
  const moved = await cage(page);
  expect(moved.previewing).toBe(false);
  const at = (number: number) => vertexAt(moved, number);
  const corners = face.corners.map((corner) => ({ before: vertexAt(state, corner), after: at(corner) }));
  // The vertex in the middle of the box's top has the normal z: it moves straight up.
  const middle = corners.find(({ before }) => before[0] === 0 && before[1] === 0);
  // The corner of the box has a diagonal normal: it moves outwards in x and y as well as up.
  const corner = corners.find(({ before }) => before[0] === 10 && before[1] === 10);
  if (!middle || !corner) {
    throw new Error('the face has its middle and a corner of the box');
  }
  expect(middle.after[2] - middle.before[2]).toBeGreaterThan(MOVED_AT_LEAST);
  expect(Math.abs(middle.after[0] - middle.before[0])).toBeLessThan(UNMOVED);
  expect(Math.abs(middle.after[1] - middle.before[1])).toBeLessThan(UNMOVED);
  expect(corner.after[2] - corner.before[2]).toBeGreaterThan(MOVED_AT_LEAST);
  expect(corner.after[0] - corner.before[0]).toBeGreaterThan(MOVED_AT_LEAST);
  expect(corner.after[1] - corner.before[1]).toBeGreaterThan(MOVED_AT_LEAST);
  // One step of the history: an undo takes it back.
  await page.keyboard.press('Control+z');
  await settled(page);
  const back = await cage(page);
  face.corners.forEach((number) => expect(vertexAt(back, number)).toEqual(vertexAt(state, number)));
});

test('an Alt drag extrudes and moves in one step: one undo takes both back', async ({ page, kernel }) => {
  await startNewPart(page, appUrl(kernel));
  await createBox(page);
  const { state, face } = await topFace(page);
  await clickAt(page, await screenOf(page, faceCentre(state, face)));
  const pivot: Point = faceCentre(state, face);
  await chooseSpace(page, 'World');
  await page.keyboard.down('Alt');
  await dragArrowAlong(page, pivot, [0, 0, 1]);
  await page.keyboard.up('Alt');
  const dragged = await cage(page);
  expect(dragged.previewing).toBe(false);
  // The face was extruded: a wall of four faces joins it to the top it left, and it stands higher by the drag.
  expect(dragged.faces.length).toBe(BOX_FACES + 4);
  // The face keeps its number and has the copies of its corners, which moved; the corners it had stay below it.
  const moved = dragged.faces.find((candidate) => candidate.number === face.number);
  if (!moved) {
    throw new Error('the face is still in the cage');
  }
  expect(Math.min(...moved.corners.map((corner) => vertexAt(dragged, corner)[2]))).toBeGreaterThan(20 + MOVED_AT_LEAST);
  face.corners.forEach((number) => expect(vertexAt(dragged, number)[2]).toBe(20));
  expect(dragged.selection).toEqual([{ kind: 'face', number: face.number }]);
  // The history has the box and the Alt drag: one undo leaves the box as it was, with its face where it stood.
  await page.keyboard.press('Control+z');
  await settled(page);
  const undone = await cage(page);
  expect(undone.faces.length).toBe(BOX_FACES);
  expect(undone.vertices).toHaveLength(state.vertices.length);
  face.corners.forEach((number) => expect(vertexAt(undone, number)).toEqual(vertexAt(state, number)));
  expect(undone.canUndo).toBe(true);
  expect(undone.canRedo).toBe(true);
});
