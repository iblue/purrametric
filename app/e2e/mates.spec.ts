// Mates as a user makes them, against the real kernel and the browser's library: a plate with a hole and a pin are
// inserted into a new assembly, the plate fixed, the pin moved aside and the view fitted to both; a concentric mate of
// the pin and the hole, picked on the faces in the view, brings the pin into the hole, a drag in the model slides it
// along the hole, and a coincident mate of its top and the plate's top sets its height. For each pair picked, the page
// offers the kinds the kernel answers the pair supports. The component's marker counts the degrees of freedom it has
// left; the assembly is stored and opened again with its mates and poses.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, choose, expect, openFile, settled, snapshot, test } from './fixtures';
import { screenOf } from './subd';

/** A point of the model, in mm. */
type Point = readonly [number, number, number];

/** The radius of the pin and of the hole, in mm (the parts' own). */
const RADIUS = 5;

/** The axis of the hole in the plate: its centre in the plane z = 0 (the plate lies from z = 0 to its thickness). */
const HOLE: Point = [20, 10, 0];

/** The thickness of the plate, in mm. */
const THICKNESS = 3;

/** Half the length of the pin, which reaches as far below its origin as above it, in mm. */
const HALF_PIN = 5;

/** Where the pin is moved before it is mated, along x, in mm: beside the plate. */
const ASIDE = -30;

/** How far the drag pulls the pin up along its axis, in mm. */
const PULL = 10;

/** How near a picked point lies to the point aimed at, in mm, for the pick to have hit the face aimed at. */
const PICK_REACH = 0.5;

/** How near a solved position lies to the one the mates give, in mm: far above the solver's resolution. */
const SOLVED = 1e-3;

/** The steps of the drag's pointer motion: enough frames for the pin to follow the pointer. */
const DRAG_STEPS = 20;

/** A component as the test reads it from the store. */
interface ComponentRead {
  readonly path: readonly number[];
  readonly origin: Point;
  readonly state: unknown;
}

/** What the test reads of the assembly the store holds: its components and the statuses of its mates. */
interface AssemblyRead {
  readonly components: readonly ComponentRead[];
  readonly placed: readonly ComponentRead[] | null;
  readonly mates: readonly { readonly kind: string; readonly status: string }[];
}

/** The assembly the store holds, none while it holds a part. */
function assemblyOf(page: Page): Promise<AssemblyRead | null> {
  return page.evaluate((): AssemblyRead | null => {
    const assembly = window.purrametric?.store.getState().assembly ?? null;
    const read = (occurrences: NonNullable<typeof assembly>['view']['occurrences']) =>
      occurrences
        .filter((occurrence) => occurrence.path.length === 1)
        .map((occurrence) => ({ path: occurrence.path, origin: occurrence.pose.origin, state: occurrence.state }));
    return assembly === null
      ? null
      : {
          components: read(assembly.view.occurrences),
          placed: assembly.placed === null ? null : read(assembly.placed.occurrences),
          mates: assembly.view.mates.map((made) => ({ kind: made.spec.kind.type, status: made.status })),
        };
  });
}

/** The pin, the second component inserted, as the store holds it, or as a preview or a drag places it. */
async function pin(page: Page, placed = false): Promise<ComponentRead | undefined> {
  const assembly = await assemblyOf(page);
  return (placed ? assembly?.placed : assembly?.components)?.[1];
}

/** Whether `point` lies within `reach` of `expected`. */
function near(point: Point | undefined, expected: Point, reach = SOLVED): boolean {
  return point !== undefined && Math.hypot(...point.map((value, i) => value - (expected[i] ?? 0))) <= reach;
}

/** The direction across z towards the camera: the side of a round face the view sees. */
async function towardCamera(page: Page): Promise<Point> {
  const view = await page.evaluate(() => window.purrametricViewer?.viewDirection() ?? null);
  if (view === null) {
    throw new Error('the live viewport');
  }
  const length = Math.hypot(view[0], view[1]);
  return [-view[0] / length, -view[1] / length, 0];
}

/** `point` moved by `scale` times `direction`. */
function along(point: Point, direction: Point, scale: number): Point {
  return [point[0] + scale * direction[0], point[1] + scale * direction[1], point[2] + scale * direction[2]];
}

/**
 * Where the point `point` of the model is seen, checked to be the point the view picks there: a face of a component
 * at that point, not one in front of it.
 */
async function seenOnComponent(page: Page, point: Point): Promise<{ readonly x: number; readonly y: number }> {
  const at = await screenOf(page, point);
  const hit = await page.evaluate((screen) => {
    const viewer = window.purrametricViewer;
    const overlay = document.querySelector('section.viewport canvas.overlay');
    if (!viewer || !(overlay instanceof HTMLCanvasElement)) {
      throw new Error('the live viewport');
    }
    const bounds = overlay.getBoundingClientRect();
    return viewer.pick({ x: screen.x - bounds.x, y: screen.y - bounds.y });
  }, at);
  expect(hit?.kind).toBe('placement');
  expect(hit !== null && 'point' in hit && near(hit.point, point, PICK_REACH), JSON.stringify({ hit, point })).toBe(
    true,
  );
  return at;
}

/** The left column, where the pages of the feature settings and the trees are. */
function leftColumn(page: Page) {
  return page.locator('aside.left');
}

/** Opens the part file `file` of the kernel's parts as `name` and stores it in the library. */
async function storePart(page: Page, file: string, name: string): Promise<void> {
  const content = await readFile(new URL(`../../kernel/parts/${file}`, import.meta.url));
  await openFile(page, { name: `${name}.purr`, mimeType: 'application/json', buffer: content });
  await page.keyboard.press('Control+S');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name, stored: true });
}

/** Inserts the part `name` of the library at the origin. */
async function insert(page: Page, name: string): Promise<void> {
  await choose(page, 'insertComponent');
  await leftColumn(page).getByRole('option', { name, exact: true }).click();
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

/** A mate as the test makes it on the Mate page. */
interface MateMade {
  /** The kind chosen before the picks, one the pair supports. */
  readonly kind: string;
  /** The points picked in the view. */
  readonly first: Point;
  readonly second: Point;
  /** The labels of the kinds the page offers for the pair, in the page's order. */
  readonly offered: readonly string[];
  /** Where the mate puts the pin's origin. */
  readonly expected: Point;
}

/**
 * Opens the Mate page with the kind of `made`, picks its points in the view, checks that the page offers the kinds the
 * kernel answers for the pair with the kind kept, and adds the mate once the preview shows it.
 */
async function mate(page: Page, made: MateMade): Promise<void> {
  await choose(page, 'mate');
  const kind = leftColumn(page).getByRole('combobox', { name: 'Kind', exact: true });
  await kind.selectOption(made.kind);
  await page.mouse.click(...xy(await seenOnComponent(page, made.first)));
  await page.mouse.click(...xy(await seenOnComponent(page, made.second)));
  await expect.poll(() => kind.locator('option').allTextContents()).toEqual(made.offered);
  await expect(kind).toHaveValue(made.kind);
  // The preview places the pin where the mate puts it, before the mate is added.
  await expect.poll(async () => near((await pin(page, true))?.origin, made.expected)).toBe(true);
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await expect.poll(async () => near((await pin(page))?.origin, made.expected)).toBe(true);
}

/** The coordinates of a screen point, for the mouse. */
function xy(at: { readonly x: number; readonly y: number }): [number, number] {
  return [at.x, at.y];
}

test('a pin is mated into the hole of a plate, dragged along it, and the mates are stored and opened again', async ({
  page,
  kernel,
}) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await storePart(page, 'extrude/blind/plate-with-hole.part.json', 'plate');
  await storePart(page, 'extrude/symmetric/cylinder.part.json', 'pin');

  // A new assembly with the plate fixed and the pin beside it.
  page.once('dialog', (question) => void question.accept());
  await page.getByRole('button', { name: 'New Assembly', exact: true }).click();
  await expect.poll(async () => (await assemblyOf(page))?.components).toEqual([]);
  await insert(page, 'plate');
  await insert(page, 'pin');
  await page.getByRole('treeitem', { name: /plate<1>/ }).click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Fix', exact: true }).click();
  await expect(page.getByRole('treeitem', { name: /plate<1>/ })).toContainText('(f)');
  await page.getByRole('treeitem', { name: /pin<1>/ }).click();
  await choose(page, 'moveComponent');
  await leftColumn(page).getByRole('textbox', { name: 'X', exact: true }).fill(String(ASIDE));
  await leftColumn(page).getByRole('button', { name: 'Move', exact: true }).click();
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await pin(page))?.origin).toEqual([ASIDE, 0, 0]);
  const marker = page.getByRole('treeitem', { name: /pin<1>/ }).locator('.tree-tag');
  await expect(marker).toHaveAttribute('title', 'Under-defined: 6 degrees of freedom are left.');

  // The view fitted to the plate and the pin, as a user zooms in before picking: the wall of the hole, as high as the
  // plate is thick, then spans more on screen than an edge's pick radius on either side of its middle, so a click
  // there picks the wall and not one of its rims.
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();

  // Concentric: the pin's side and the hole's wall, the side the camera sees of each. Two cylinders of one radius
  // have a row for every kind.
  const camera = await towardCamera(page);
  await mate(page, {
    kind: 'concentric',
    first: along([ASIDE, 0, 0], camera, RADIUS),
    second: along([HOLE[0], HOLE[1], THICKNESS / 2], camera, -RADIUS),
    offered: ['Coincident', 'Parallel', 'Perpendicular', 'Tangent', 'Concentric', 'Lock', 'Distance', 'Angle'],
    expected: HOLE,
  });
  await expect(marker).toHaveText('(-)');
  await expect(marker).toHaveAttribute('title', 'Under-defined: 2 degrees of freedom are left.');

  // A drag in the model slides the pin up along the hole, as far as the pointer goes; the release is one step.
  await settled(page);
  const grab = along([HOLE[0], HOLE[1], HALF_PIN - 1], camera, RADIUS);
  const from = await seenOnComponent(page, grab);
  const to = await screenOf(page, [grab[0], grab[1], grab[2] + PULL]);
  await page.mouse.move(...xy(from));
  await page.mouse.down();
  await page.mouse.move(...xy(to), { steps: DRAG_STEPS });
  await page.mouse.up();
  await expect.poll(async () => (await pin(page))?.origin[2] ?? 0).toBeGreaterThan(PULL / 2);
  const dragged = await pin(page);
  expect(near(dragged?.origin, [HOLE[0], HOLE[1], dragged?.origin[2] ?? 0])).toBe(true);

  // Coincident: the pin's top and the plate's top, a point of each the view sees (the plate's between the pin and the
  // camera: the raised pin hides the plate behind it); the pin's top goes flush. Two planes have no centres and do not
  // touch as round faces do: neither concentric nor tangent is offered.
  const top = dragged?.origin[2] ?? 0;
  await mate(page, {
    kind: 'coincident',
    first: along([HOLE[0], HOLE[1], top + HALF_PIN], camera, RADIUS / 2),
    second: along([HOLE[0], HOLE[1], THICKNESS], camera, 2 * RADIUS),
    offered: ['Coincident', 'Parallel', 'Perpendicular', 'Lock', 'Distance', 'Angle'],
    expected: [HOLE[0], HOLE[1], THICKNESS - HALF_PIN],
  });
  await expect(marker).toHaveAttribute('title', 'Under-defined: 1 degree of freedom is left.');
  expect((await assemblyOf(page))?.mates).toEqual([
    { kind: 'concentric', status: 'holds' },
    { kind: 'coincident', status: 'holds' },
  ]);

  // Stored under a name, a new part, and the assembly opened again: the mates hold where they were left.
  await page.keyboard.press('Control+S');
  const name = page.getByRole('textbox', { name: 'Name', exact: true });
  await name.fill('Pinned');
  await name.press('Enter');
  await expect.poll(async () => (await snapshot(page)).document).toEqual({ name: 'Pinned', stored: true });
  page.once('dialog', (question) => void question.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  await expect.poll(() => assemblyOf(page)).toBeNull();
  await page.getByRole('button', { name: 'Open…', exact: true }).click();
  await page.getByRole('dialog').getByText('Pinned', { exact: true }).click();
  await settled(page);
  await expect.poll(async () => (await assemblyOf(page))?.mates.length).toBe(2);
  const reopened = await assemblyOf(page);
  expect(reopened?.mates.map((m) => m.status)).toEqual(['holds', 'holds']);
  expect(near(reopened?.components[1]?.origin, [HOLE[0], HOLE[1], THICKNESS - HALF_PIN])).toBe(true);
  await expect(page.getByRole('treeitem', { name: /pin<1>/ }).locator('.tree-tag')).toHaveAttribute(
    'title',
    'Under-defined: 1 degree of freedom is left.',
  );
});
