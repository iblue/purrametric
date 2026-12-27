// Linking a sketch to the model under it as a user meets it: what the pointer finds on a block from every side, and which
// object of the block the sketch then holds. Checked against what the kernel reported: the sources of the derivations of
// the open sketch, looked up in the view of the model before it, and the solved positions.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, choose, expect, settled, snapshot, test } from './fixtures';
import {
  BLOCK,
  clickWorld,
  constraintTypes,
  expectAt,
  openSketchOnBlock,
  openSketchView,
  SOLVED,
  turnView,
} from './sketch';

/** How close a point of a mesh of the view lies to where the block has it, in mm: the rounding of single precision. */
const ON_MESH = 1e-4;

/** The heights above Top of every object of the model the open sketch is linked to, as the view has their points. */
function linkedHeights(page: Page): Promise<readonly number[]> {
  return page.evaluate(() => {
    const state = window.purrametric?.store.getState();
    const sources = state?.sketch?.derivations.flatMap((derivation) => derivation.sources) ?? [];
    return sources.map((source) => {
      for (const mesh of state?.views.Base.faces.values() ?? []) {
        const edge = mesh.edges.find((candidate) => candidate.edge === source);
        const vertex = mesh.vertices.find((candidate) => candidate.vertex === source);
        const index = edge?.indices[0] ?? vertex?.index;
        if (index !== undefined) {
          return mesh.positions[3 * index + 2] ?? Number.NaN;
        }
      }
      return Number.NaN;
    });
  });
}

/** The position of the point placed last. */
async function lastPoint(page: Page): Promise<readonly [number, number]> {
  const position = (await openSketchView(page)).points.at(-1)?.position;
  if (!position) {
    throw new Error('a point was placed');
  }
  return position;
}

test('a sketch on top of a block links to its top, which hides the corners and edges under it', async ({
  page,
  kernel,
}) => {
  const { x, y, height } = BLOCK;
  await openSketchOnBlock(page, appUrl(kernel), height);
  await choose(page, 'tool.point');
  // Beside the outline of the block, where the pointer meets no face: a corner, the middle of an edge, an edge.
  await clickWorld(page, [-x, -y, height], [-2, 3]);
  await clickWorld(page, [0, y, height], [2, -3]);
  await clickWorld(page, [x, 7, height], [3, 0]);
  const heights = await linkedHeights(page);
  expect(heights).toHaveLength(3);
  for (const at of heights) {
    expect(Math.abs(at - height)).toBeLessThan(ON_MESH);
  }
  expect(await constraintTypes(page)).toEqual(['midpoint', 'pointOnCurve']);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a point put on an edge beside the plane of the sketch lies on the image of the place clicked', async ({
  page,
  kernel,
}) => {
  const { x, height } = BLOCK;
  await openSketchOnBlock(page, appUrl(kernel), height + 30);
  await turnView(page, 60, -50);
  await choose(page, 'tool.point');
  await clickWorld(page, [x, 10, height]);
  const placed = await lastPoint(page);
  expect(placed[0]).toBeCloseTo(x, 6);
  // The pointer moves in whole pixels, each a fraction of a millimetre on the edge.
  expect(Math.abs(placed[1] - 10)).toBeLessThan(0.5);
  expect(await constraintTypes(page)).toEqual(['pointOnCurve']);
});

test('nothing links to a body that is hidden', async ({ page, kernel }) => {
  const { x, y, height } = BLOCK;
  await openSketchOnBlock(page, appUrl(kernel), height);
  await page.evaluate(() => {
    const app = window.purrametric;
    app?.actions.setBodiesHidden(
      app.store.getState().views.Base.bodies.map(({ name }) => name),
      true,
    );
  });
  await settled(page);
  await choose(page, 'tool.point');
  await clickWorld(page, [12, y, height], [0, -1]);
  await clickWorld(page, [x, 7, height]);
  await clickWorld(page, [0, y, height], [1, -1]);
  expect(await linkedHeights(page)).toEqual([]);
  expect((await openSketchView(page)).points).toHaveLength(4);
});

/** The lean of the copied circle of `circle-seen-edge-on.part.json` against the z axis, in radians: 4°. */
const LEAN = 0.06981317007977318;

/** The radius of the circle and how far its centre lies beside Front, in mm. */
const RADIUS = 29.210000003127185;
const BESIDE = 1;

/**
 * Where that circle pierces Front, near its top: its centre is seen at (−10, 3), and half the chord Front cuts from it
 * runs along the lean. The top it is seen with lies 0.017 mm farther out, on no point of the circle in Front.
 */
const HALF_CHORD = Math.sqrt(RADIUS ** 2 - BESIDE ** 2);
const PIERCED = [-10 + HALF_CHORD * Math.sin(LEAN), 3 + HALF_CHORD * Math.cos(LEAN)] as const;

/** Opens the part of a circle on Right and its leaning copy beside it, and a sketch on Front, which sees both edge-on. */
async function openSketchBesideCircles(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const part = await readFile(new URL('files/circle-seen-edge-on.part.json', import.meta.url), 'utf8');
  await page.evaluate(async (text) => {
    const actions = window.purrametric?.actions;
    await actions?.openPart(text, 'circles');
    const placement = { type: 'base', plane: 'Front' } as const;
    await actions?.edit({ type: 'insert', spec: { type: 'sketch', placement, flip: false }, expressions: [] });
    await actions?.openSketch(window.purrametric?.store.getState().part?.features.at(-1)?.name ?? 0);
  }, part);
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await expect.poll(() => page.evaluate(() => window.purrametricViewer?.moving() ?? true)).toBe(false);
  await settled(page);
}

test('a line from the top of a circle seen edge-on stands across it', async ({ page, kernel }) => {
  await openSketchBesideCircles(page, appUrl(kernel));
  await choose(page, 'tool.line');
  const [x, y] = PIERCED;
  await clickWorld(page, [x, 0, y], [1, -1]);
  // To the left and slightly up, a few pixels beside the direction across the circle.
  const length = 20;
  await clickWorld(page, [x - length * Math.cos(LEAN), 0, y + length * Math.sin(LEAN)], [0, 3]);
  expect(await constraintTypes(page)).toEqual(['perpendicular']);
  const { points, entities } = await openSketchView(page);
  const at = (name: number) => points.find((point) => point.name === name)?.position ?? [Number.NaN, Number.NaN];
  const drawn = entities.at(-1)?.geometry;
  if (drawn?.type !== 'line') {
    throw new Error('a line was drawn');
  }
  const [start, end] = [at(drawn.start), at(drawn.end)];
  expectAt(start, [x, y]);
  // Across the circle, which leans by `LEAN` from upright: no part along it, and away to the left.
  expect(Math.abs((end[0] - x) * Math.sin(LEAN) + (end[1] - y) * Math.cos(LEAN))).toBeLessThan(SOLVED);
  expect(end[0]).toBeLessThan(x - length / 2);
});
