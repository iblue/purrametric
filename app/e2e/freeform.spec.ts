// Shaping a sheet at its net as a hand does it, against the real kernel: an edge is aligned with the edge of another
// sheet, control points are dragged in the view, every drag is one step to take back while the page is open, all of them
// are one feature, and the shaped face opens that feature again. The two sheets are 160 mm long and stand at a right
// angle, their facing edges 4 mm and 5 mm from the line in which they would meet. And an edge asked for a continuity
// the net cannot have: the page says so and keeps the choice, with which the user goes back.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, choose, expect, settled, snapshot, test, viewShown } from './fixtures';

/** The two sheets. */
const PART = new URL('files/two-sheets-apart.part.json', import.meta.url);

/**
 * A trough of 200 mm whose inner face, of radius 40, is rebuilt with one span and runs into rounds of 1 mm on both
 * sides.
 */
const ROUNDS_PART = new URL('files/trough-with-a-rebuilt-face.part.json', import.meta.url);

/** The middle of the edge that is aligned, and of the edge of the other sheet that it comes to lie on, in mm. */
const OWN_EDGE = [0, -4, 0] as const;
const TARGET_EDGE = [0, 0, 5] as const;

/** How far the middle of an edge may lie from where it is looked for, in mm: less than the edges are apart. */
const FOUND_WITHIN = 1;

/** The control points along each direction of the net the page starts with: a single patch of degree 5. */
const NET_SIDE = 6;

/** A control point no edge holds, by its row and its place in the row. */
const FREE_POINT = 3 * NET_SIDE + 3;

/** How far up the screen a point is dragged, in CSS pixels, and in how many moves. */
const DRAG_PX = 50;
const STEPS = 6;

/** How far a dragged control point has moved at least, in mm. */
const MOVED_AT_LEAST = 1;

/** How far apart two sheets may stand that count as joined here, and two nets that count as the same, in mm. */
const JOINED_WITHIN = 1e-6;

/** What the test reads of the open Freeform page. */
interface Net {
  /** The control points, three coordinates each, in mm. */
  readonly nodes: readonly number[];
  /** Where the free point is seen, in CSS pixels of the page. */
  readonly seen: readonly [number, number];
  /** The number of layers of the feature, of its named moves, and of the steps that can be taken back. */
  readonly layers: number;
  readonly entries: number;
  readonly steps: number;
  /** The gap an aligned edge leaves; none without a target. */
  readonly gap: number | null;
  readonly status: string;
}

/** The net of the open page as the last preview reported it. */
function net(page: Page): Promise<Net> {
  return page.evaluate((point) => {
    const state = window.purrametric?.store.getState();
    if (state?.mode.kind !== 'editFeature' || state.mode.draft.spec.type !== 'freeform') {
      throw new Error('no Freeform is open');
    }
    const { preview, spec } = state.mode.draft;
    const shown = preview.status === 'pending' ? preview.previous : preview;
    const face = shown && 'freeform' in shown ? shown.freeform?.faces[0] : undefined;
    const viewer = window.purrametricViewer;
    const canvas = document.querySelector('section.viewport canvas')?.getBoundingClientRect();
    const at = face?.nodes[point];
    const place = at === undefined ? null : viewer?.project(at);
    if (face === undefined || !place || canvas === undefined) {
      throw new Error('the page shows no net');
    }
    return {
      nodes: face.nodes.flat(),
      seen: [canvas.x + place.x, canvas.y + place.y],
      layers: spec.layers?.length ?? 0,
      entries: spec.edits.length,
      steps: state.draftHistory.past.length,
      gap: face.edges.find((edge) => edge.joint !== null)?.joint?.gap ?? null,
      status: preview.status,
    };
  }, FREE_POINT);
}

/** The edge whose middle lies at a point, and its face. */
async function edgeAt(page: Page, at: readonly [number, number, number]): Promise<{ edge: number; face: number }> {
  const found = await page.evaluate(
    ({ at: [x, y, z], within }) => {
      const faces = [...(window.purrametric?.store.getState().views.Main.faces.values() ?? [])];
      for (const face of faces) {
        for (const { edge, middle } of face.edges) {
          if (Math.hypot(middle[0] - x, middle[1] - y, middle[2] - z) < within) {
            return { edge, face: face.face };
          }
        }
      }
      return null;
    },
    { at, within: FOUND_WITHIN },
  );
  if (found === null) {
    throw new Error(`no edge has its middle at ${at.join(', ')}`);
  }
  return found;
}

/** Drags the free point of the net up the screen. */
async function dragFreePoint(page: Page): Promise<void> {
  const {
    seen: [x, y],
  } = await net(page);
  await page.mouse.move(x, y, { steps: 3 });
  await page.mouse.down();
  await page.mouse.move(x, y - DRAG_PX, { steps: STEPS });
  await page.mouse.up();
  await settled(page);
}

/** How far the free point stands from where it was, in mm. */
function movedBetween(before: Net, after: Net): number {
  const at = (of: Net): readonly number[] => of.nodes.slice(3 * FREE_POINT, 3 * FREE_POINT + 3);
  const [from, to] = [at(before), at(after)];
  return Math.hypot(...to.map((value, axis) => value - (from[axis] ?? 0)));
}

/**
 * The largest difference of a coordinate between two nets, in mm: a layer and the strokes it stands for make the same net
 * up to rounding. Nets of different sizes are infinitely far apart.
 */
function farthestApart(one: Net, other: Net): number {
  return one.nodes.length === other.nodes.length
    ? Math.max(...one.nodes.map((value, at) => Math.abs(value - (other.nodes[at] ?? Number.POSITIVE_INFINITY))))
    : Number.POSITIVE_INFINITY;
}

test('a sheet is aligned with another one and shaped at its net, all in one feature that opens again', async ({
  page,
  kernel,
}) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const content = await readFile(PART, 'utf8');
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'two sheets'), content);
  await expect.poll(async () => (await snapshot(page)).faces).toBe(2);
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await page.getByRole('tab', { name: 'Surfaces', exact: true }).click();

  // Align takes the two picked edges: the first comes to lie on the second.
  const own = await edgeAt(page, OWN_EDGE);
  const target = await edgeAt(page, TARGET_EDGE);
  await page.evaluate((picked) => window.purrametric?.actions.select(picked), [own.edge, target.edge]);
  await choose(page, 'alignSurface');
  await settled(page);
  await viewShown(page);
  const aligned = await net(page);
  expect(aligned.status).toBe('shown');
  expect(aligned.gap).toBeLessThan(JOINED_WITHIN);
  expect([aligned.layers, aligned.entries, aligned.steps]).toEqual([0, 0, 0]);

  // Two drags add up in one layer, and each is a step of its own.
  await dragFreePoint(page);
  const once = await net(page);
  expect(movedBetween(aligned, once)).toBeGreaterThan(MOVED_AT_LEAST);
  expect([once.layers, once.entries, once.steps]).toEqual([1, 0, 1]);
  await dragFreePoint(page);
  const twice = await net(page);
  expect(movedBetween(once, twice)).toBeGreaterThan(MOVED_AT_LEAST);
  expect([twice.layers, twice.entries, twice.steps]).toEqual([1, 0, 2]);
  expect(twice.gap).toBeLessThan(JOINED_WITHIN);
  await page.keyboard.press('Control+z');
  await settled(page);
  expect(farthestApart(once, await net(page))).toBeLessThan(JOINED_WITHIN);
  await page.keyboard.press('Control+y');
  await settled(page);
  expect(farthestApart(twice, await net(page))).toBeLessThan(JOINED_WITHIN);

  // The tree holds one Freeform for all of it.
  await page.getByRole('button', { name: 'OK', exact: true }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const { features } = await snapshot(page);
  expect(features.map(({ type, status }) => [type, status])).toEqual([
    ['sketch', 'ok'],
    ['planarSurface', 'ok'],
    ['sketch', 'ok'],
    ['planarSurface', 'ok'],
    ['freeform', 'ok'],
  ]);

  // The command on the shaped face opens that feature again and adds none.
  await page.evaluate((face) => window.purrametric?.actions.select([face]), own.face);
  await choose(page, 'freeform');
  await settled(page);
  const reopened = await net(page);
  expect([reopened.layers, reopened.entries, reopened.steps]).toEqual([1, 0, 0]);
  expect(movedBetween(twice, reopened)).toBeLessThan(JOINED_WITHIN);
  await dragFreePoint(page);
  await page.getByRole('button', { name: 'OK', exact: true }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  expect((await snapshot(page)).features).toHaveLength(5);

  // The sheets share no edge: the check of the whole part judges their two edges against each other.
  await page.getByRole('tab', { name: 'Evaluate', exact: true }).click();
  await choose(page, 'continuity');
  const joint = page.getByRole('table', { name: 'Edges' }).getByTitle(/^Two open edges of different sheets/);
  await expect(joint).toHaveCount(1);
});

/** What each of some choices is set to. */
const valuesOf = (choices: (HTMLElement | SVGElement)[]): string[] =>
  choices.map((choice) => (choice instanceof HTMLSelectElement ? choice.value : ''));

/** The choices of the continuity of the edges of the open Freeform, in the order of their rows. */
function continuities(page: Page) {
  return page.getByRole('combobox', { name: /^\d+ · / });
}

test('the continuity of an edge can be changed back after the kernel could not build the net with it', async ({
  page,
  kernel,
}) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const content = await readFile(ROUNDS_PART, 'utf8');
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'trough'), content);
  const rebuild = page.getByRole('treeitem', { name: /Freeform 1/ });
  await rebuild.dblclick();
  await settled(page);

  // The two long edges run smoothly into rounds of 1 mm, the short ones are sharp.
  await expect.poll(() => continuities(page).evaluateAll(valuesOf)).toEqual(['G0', 'G1', 'G0', 'G1']);
  const first = await net(page);

  // The arcs at the ends of the edge are kept and bend otherwise than the round: the page says so, and keeps the
  // choice.
  const beside = continuities(page).nth(1);
  await beside.selectOption('G2');
  await settled(page);
  await expect(page.getByText(/^The net of .* cannot have G2 along all of /)).toBeVisible();
  expect(await continuities(page).evaluateAll(valuesOf)).toEqual(['G0', 'G2', 'G0', 'G1']);

  await beside.selectOption('G1');
  await settled(page);
  expect(await continuities(page).evaluateAll(valuesOf)).toEqual(['G0', 'G1', 'G0', 'G1']);
  const again = await net(page);
  expect(again.status).toBe('shown');
  expect(farthestApart(first, again)).toBeLessThan(JOINED_WITHIN);

  // The same with both edges, at which the net would run through the other faces, and with the spans the kernel finds.
  const refused = page.getByText(/^The net of .* cannot have G2 along all of /);
  await beside.selectOption('G2');
  await continuities(page).nth(3).selectOption('G2');
  await settled(page);
  await expect(refused).toBeVisible();
  await page.getByRole('combobox', { name: 'Spans by', exact: true }).selectOption({ label: 'Tolerance' });
  await settled(page);
  await expect(refused).toBeVisible();
  expect(await continuities(page).evaluateAll(valuesOf)).toEqual(['G0', 'G2', 'G0', 'G2']);
  await beside.selectOption('G1');
  await continuities(page).nth(3).selectOption('G1');
  await settled(page);
  await expect(refused).toHaveCount(0);
  expect((await net(page)).status).toBe('shown');
});
