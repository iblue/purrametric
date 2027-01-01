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

/** The row that is scaled and turned: three control points beside each other, by their places in the net. */
const ROW = [FREE_POINT - 1, FREE_POINT, FREE_POINT + 1] as const;

/** The length of an arrow of the handles in CSS pixels, and the places of a scaling box and an arc as shares of it. */
const ARROW_PX = 90;
const BOX_AT = 0.62;
const ARC_AT = 0.82;

/** How far a length the kernel sends may lie from the exact one, in mm. */
const CLOSE = 1e-6;

/** A point or a direction in space, in mm. */
type Triple = readonly [number, number, number];

/** The sum of `a` and `f` times `b`. */
function plus(a: Triple, b: Triple, f = 1): Triple {
  return [a[0] + f * b[0], a[1] + f * b[1], a[2] + f * b[2]];
}

/** The length of a vector. */
function sizeOf(v: Triple): number {
  return Math.hypot(...v);
}

/** The control point `node` of a net. */
function nodeOf(of: Net, node: number): Triple {
  const [x = Number.NaN, y = Number.NaN, z = Number.NaN] = of.nodes.slice(3 * node, 3 * node + 3);
  return [x, y, z];
}

/** The way from the first to the last control point of the row. */
function rowOf(of: Net): Triple {
  return plus(nodeOf(of, ROW[2]), nodeOf(of, ROW[0]), -1);
}

/** Where points are seen, in CSS pixels of the page, each given in lengths of an arrow from `origin`. */
function seenFrom(
  page: Page,
  origin: Triple,
  offsets: readonly Triple[],
): Promise<readonly (readonly [number, number])[]> {
  return page.evaluate(
    ({ from: [x, y, z], ways, arrow }) => {
      const viewer = window.purrametricViewer;
      const canvas = document.querySelector('section.viewport canvas')?.getBoundingClientRect();
      const seen = (at: readonly [number, number, number]) => {
        const place = viewer?.project(at);
        if (!place || canvas === undefined) {
          throw new Error('the view shows no such point');
        }
        return [canvas.x + place.x, canvas.y + place.y] as const;
      };
      // The view is a parallel projection: what the three axes show of the screen's width gives its scale.
      const [left] = seen([x, y, z]);
      const scale = Math.hypot(
        seen([x + 1, y, z])[0] - left,
        seen([x, y + 1, z])[0] - left,
        seen([x, y, z + 1])[0] - left,
      );
      const size = arrow / scale;
      return ways.map(([a, b, c]) => seen([x + a * size, y + b * size, z + c * size]));
    },
    { from: origin, ways: offsets, arrow: ARROW_PX },
  );
}

/** Drags with the pointer from one place of the page to another. */
async function dragBetween(page: Page, from: readonly [number, number], to: readonly [number, number]): Promise<void> {
  await page.mouse.move(from[0], from[1], { steps: 3 });
  await page.mouse.down();
  await page.mouse.move(to[0], to[1], { steps: STEPS });
  await page.mouse.up();
  await settled(page);
}

/** Types a number in place of what the last drag reached, in the field `name`. */
async function typeValue(page: Page, name: string, value: string): Promise<void> {
  await expect(page.getByRole('textbox', { name, exact: true })).toBeVisible();
  await page.keyboard.type(value);
  await page.keyboard.press('Enter');
  await settled(page);
}

test('a row of a net is scaled, flattened and turned by its handles, each a step with an exact value', async ({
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
  const { face } = await edgeAt(page, OWN_EDGE);
  await page.evaluate((picked) => window.purrametric?.actions.select([picked]), face);
  await choose(page, 'freeform');
  await settled(page);
  await viewShown(page);

  // The middle of the row is raised first, so that there is something to flatten.
  const flat = await net(page);
  await dragFreePoint(page);
  const start = await net(page);
  const normal = plus(nodeOf(start, FREE_POINT), nodeOf(flat, FREE_POINT), -1);
  const height = sizeOf(normal);
  expect(height).toBeGreaterThan(MOVED_AT_LEAST);
  const up = plus([0, 0, 0], normal, 1 / height);
  await page.keyboard.press('Escape');

  // The row is picked by its control points, the handles stand at its middle in the axes of the rows.
  await page.getByRole('combobox', { name: 'Axes', exact: true }).selectOption({ label: 'Rows' });
  const places = await page.evaluate(
    (points) => {
      const canvas = document.querySelector('section.viewport canvas')?.getBoundingClientRect();
      return points.map(([x, y, z]) => {
        const at = window.purrametricViewer?.project([x, y, z]);
        return [(canvas?.x ?? 0) + (at?.x ?? 0), (canvas?.y ?? 0) + (at?.y ?? 0)] as const;
      });
    },
    ROW.map((node) => nodeOf(start, node)),
  );
  const [[firstX, firstY] = [0, 0], ...others] = places;
  await page.mouse.click(firstX, firstY);
  await page.keyboard.down('Shift');
  await others.reduce((previous, [x, y]) => previous.then(() => page.mouse.click(x, y)), Promise.resolve());
  await page.keyboard.up('Shift');
  await expect(page.getByText(/^3 control points picked/)).toBeVisible();
  const middle = plus(
    [0, 0, 0],
    ROW.map((node) => nodeOf(start, node)).reduce((sum, at) => plus(sum, at)),
    1 / 3,
  );
  const length = sizeOf(rowOf(start));
  const along = plus([0, 0, 0], rowOf(start), 1 / length);

  // The box on the arrow along the row, halfway to the middle: half as long. The typed factor takes its place.
  const [box = [0, 0], centre = [0, 0]] = await seenFrom(page, middle, [plus([0, 0, 0], along, BOX_AT), [0, 0, 0]]);
  await dragBetween(page, box, [(box[0] + centre[0]) / 2, (box[1] + centre[1]) / 2]);
  const half = await net(page);
  expect(sizeOf(rowOf(half)) / length).toBeCloseTo(0.5, 1);
  expect([half.layers, half.steps]).toEqual([1, 2]);
  await typeValue(page, 'Scaled', '0.75');
  const scaled = await net(page);
  expect(Math.abs(sizeOf(rowOf(scaled)) - 0.75 * length)).toBeLessThan(CLOSE);
  // Only along the row: the raised middle stays as high as it was.
  expect(sizeOf(plus(nodeOf(scaled, FREE_POINT), nodeOf(start, FREE_POINT), -1))).toBeLessThan(CLOSE);
  expect(scaled.steps).toBe(2);
  await page.keyboard.press('Control+z');
  await settled(page);
  expect(farthestApart(start, await net(page))).toBeLessThan(JOINED_WITHIN);

  // The box on the normal past the middle: the row lies in one plane.
  const [top = [0, 0], foot = [0, 0]] = await seenFrom(page, middle, [plus([0, 0, 0], up, BOX_AT), [0, 0, 0]]);
  await dragBetween(page, top, [2 * foot[0] - top[0], 2 * foot[1] - top[1]]);
  const level = await net(page);
  const heights = ROW.map((node) => {
    const way = plus(nodeOf(level, node), middle, -1);
    return Math.abs(way[0] * up[0] + way[1] * up[1] + way[2] * up[2]);
  });
  expect(Math.max(...heights)).toBeLessThan(CLOSE);
  await page.keyboard.press('Control+z');
  await settled(page);

  // The arc about the normal, then exactly 10 degrees: the row turns about its middle and keeps its length.
  const across = plus(nodeOf(start, FREE_POINT + NET_SIDE), nodeOf(start, FREE_POINT - NET_SIDE), -1);
  const beside = plus([0, 0, 0], across, 1 / sizeOf(across));
  const [arc = [0, 0]] = await seenFrom(page, middle, [
    plus(plus([0, 0, 0], along, ARC_AT * Math.SQRT1_2), beside, ARC_AT * Math.SQRT1_2),
  ]);
  await dragBetween(page, arc, [arc[0] + DRAG_PX, arc[1] + DRAG_PX]);
  await typeValue(page, 'Turned', '10');
  const turned = await net(page);
  const [was, is] = [rowOf(start), rowOf(turned)];
  const cosine = (was[0] * is[0] + was[1] * is[1] + was[2] * is[2]) / (length * sizeOf(is));
  expect((Math.acos(cosine) * 180) / Math.PI).toBeCloseTo(10, 4);
  expect(Math.abs(sizeOf(is) - length)).toBeLessThan(CLOSE);
  await page.keyboard.press('Control+z');
  await settled(page);
  expect(farthestApart(start, await net(page))).toBeLessThan(JOINED_WITHIN);
});
