// Mates as a user makes them, against the real kernel and the browser's library: a plate with a hole and a pin are
// inserted into a new assembly, the plate fixed, the pin moved aside and the view fitted to both; a concentric mate of
// the pin and the hole, picked on the faces in the view, brings the pin into the hole, a drag in the model slides it
// along the hole, and a coincident mate of its top and the plate's top sets its height. For each pair picked, the page
// offers the kinds the kernel answers the pair supports. The component's marker counts the degrees of freedom it has
// left; the assembly is stored and opened again with its mates and poses. An advanced mate and a mechanical one are
// made where a user meets their roles: the corner of a box, a vertex, goes onto a path of two edges of the plate picked
// one after the other into the one box of the path; and a gear between the rims of two pins on one axis, edges, takes
// the lower pin round by its ratio while the upper one is dragged through more than a turn.
import type { Page } from '@playwright/test';

import { insert, leftColumn, storePart } from './assembly';
import { appUrl, choose, expect, settled, snapshot, test } from './fixtures';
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

/** What a pick is to hit: a face, an edge or a vertex of a component. */
type PickedObject = 'face' | 'edge' | 'vertex';

/**
 * Where the point `point` of the model is seen, checked to be the point the view picks there: the object `object` of a
 * component at that point, not one in front of it or beside it.
 */
async function seenOnComponent(
  page: Page,
  point: Point,
  object: PickedObject = 'face',
): Promise<{ readonly x: number; readonly y: number }> {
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
  expect(hit !== null && hit.kind === 'placement' && hit.object === object, JSON.stringify({ hit, object })).toBe(true);
  expect(hit !== null && 'point' in hit && near(hit.point, point, PICK_REACH), JSON.stringify({ hit, point })).toBe(
    true,
  );
  return at;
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

/** The `index`-th component inserted, as the store holds it. */
async function component(page: Page, index: number): Promise<ComponentRead | undefined> {
  return (await assemblyOf(page))?.components[index];
}

/** The pose of a component: where its definition's origin lies and the directions of its axes. */
interface PoseRead {
  readonly origin: Point;
  readonly x: Point;
  readonly y: Point;
  readonly z: Point;
}

/** The pose of the `index`-th component inserted, as the store holds it. */
async function poseOf(page: Page, index: number): Promise<PoseRead> {
  const pose = await page.evaluate((at) => {
    const occurrences = window.purrametric?.store.getState().assembly?.view.occurrences ?? [];
    return occurrences.filter((occurrence) => occurrence.path.length === 1)[at]?.pose ?? null;
  }, index);
  if (pose === null) {
    throw new Error(`a component ${index}`);
  }
  return pose;
}

/** The point `local` of a definition placed by `pose`, in the model. */
function placedPoint(pose: PoseRead, [a, b, c]: Point): Point {
  const at = (i: 0 | 1 | 2) => pose.origin[i] + a * pose.x[i] + b * pose.y[i] + c * pose.z[i];
  return [at(0), at(1), at(2)];
}

/** The turn of a pose about the model's z axis: the angle of its x axis from the model's, in rad. */
function turnAboutZ(pose: PoseRead): number {
  return Math.atan2(pose.x[1], pose.x[0]);
}

/** `angle` brought into (−π, π]. */
function wrapped(angle: number): number {
  return angle - 2 * Math.PI * Math.round(angle / (2 * Math.PI));
}

/** How far `point` lies from the segment from `p` to `q`. */
function distanceToSegment(point: Point, p: Point, q: Point): number {
  const d = [0, 1, 2].map((i) => (q[i] ?? 0) - (p[i] ?? 0));
  const w = [0, 1, 2].map((i) => (point[i] ?? 0) - (p[i] ?? 0));
  const length2 = d.reduce((sum, v) => sum + v * v, 0);
  const t = Math.min(1, Math.max(0, d.reduce((sum, v, i) => sum + v * (w[i] ?? 0), 0) / length2));
  return Math.hypot(...w.map((v, i) => v - t * (d[i] ?? 0)));
}

/** A mate as the test makes it on the Mate page from its group, its kind and the objects picked for its roles. */
interface MateSet {
  /** The label of the group of the kind. */
  readonly group: 'Standard' | 'Advanced' | 'Mechanical';
  /** The kind, chosen before the picks. */
  readonly kind: string;
  /** The objects picked in the view, in the order of the roles; a role of several pieces takes several in a row. */
  readonly picks: readonly { readonly at: Point; readonly object: PickedObject }[];
  /** Sets the values of the kind on the page before the mate is added. */
  readonly values?: () => Promise<void>;
}

/**
 * Opens the Mate page with the group and the kind of `made`, picks its objects in the view one after another (each
 * fills the active box, after which the first empty box that is required becomes active, else the box stays active),
 * sets its values and adds it.
 */
async function mateSet(page: Page, made: MateSet): Promise<void> {
  await choose(page, 'mate');
  await leftColumn(page).getByRole('combobox', { name: 'Group', exact: true }).selectOption({ label: made.group });
  const kind = leftColumn(page).getByRole('combobox', { name: 'Kind', exact: true });
  await kind.selectOption(made.kind);
  for (const pick of made.picks) {
    // One after the other: each pick fills the box the one before left active.
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.click(...xy(await seenOnComponent(page, pick.at, pick.object)));
  }
  await expect(kind).toHaveValue(made.kind);
  await made.values?.();
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

/** Moves the component of the tree item `item` to `to` with Move Component. */
async function moveTo(page: Page, item: RegExp, to: Point): Promise<void> {
  await page.getByRole('treeitem', { name: item }).click();
  await choose(page, 'moveComponent');
  for (const [axis, value] of [
    ['X', to[0]],
    ['Y', to[1]],
    ['Z', to[2]],
  ] as const) {
    // One after the other: the fields are typed into as a user does, each before the next.
    // oxlint-disable-next-line no-await-in-loop
    await leftColumn(page).getByRole('textbox', { name: axis, exact: true }).fill(String(value));
  }
  await leftColumn(page).getByRole('button', { name: 'Move', exact: true }).click();
  await leftColumn(page).getByRole('button', { name: 'OK', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

/** Opens a new assembly with the parts of the library `parts` inserted at the origin, the first fixed. */
async function assemblyOfParts(page: Page, parts: readonly string[]): Promise<void> {
  page.once('dialog', (question) => void question.accept());
  await page.getByRole('button', { name: 'New Assembly', exact: true }).click();
  await expect.poll(async () => (await assemblyOf(page))?.components).toEqual([]);
  for (const part of parts) {
    // One after the other: each insertion is a page of its own, and the order is the order of the components.
    // oxlint-disable-next-line no-await-in-loop
    await insert(page, part);
  }
  await page.getByRole('treeitem', { name: new RegExp(`${parts[0] ?? ''}<1>`) }).click({ button: 'right' });
  await page.getByRole('menuitem', { name: 'Fix', exact: true }).click();
  await page.evaluate(() => window.purrametricViewer?.showStandardView('isometric'));
}

/** Where the box is moved before its corner is mated onto the plate's path, in mm: behind the plate, as the view looks. */
const BEHIND: Point = [0, 30, 0];

/** The box's top corner nearest the view, in its definition (the box is 20 × 10 × 10 from its origin), in mm. */
const BOX_CORNER: Point = [20, 0, 10];

/** The plate's length along x and its width along y, in mm (the part's own). */
const PLATE: readonly [number, number] = [40, 20];

test('a corner of a box is mated onto a path of two edges of a plate, both picked into the one box of the path', async ({
  page,
  kernel,
}) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await storePart(page, 'extrude/blind/plate-with-hole.part.json', 'plate');
  await storePart(page, 'extrude/blind/box.part.json', 'box');
  await assemblyOfParts(page, ['plate', 'box']);
  await moveTo(page, /box<1>/, BEHIND);
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();

  // The path: the corner of the box, a vertex, then the plate's back and right top edges, picked at their middles one
  // after the other into the box of the path, which stays active after its first piece.
  const back: [Point, Point] = [
    [0, PLATE[1], THICKNESS],
    [PLATE[0], PLATE[1], THICKNESS],
  ];
  const right: [Point, Point] = [
    [PLATE[0], 0, THICKNESS],
    [PLATE[0], PLATE[1], THICKNESS],
  ];
  const middle = ([p, q]: [Point, Point]): Point => [(p[0] + q[0]) / 2, (p[1] + q[1]) / 2, (p[2] + q[2]) / 2];
  await mateSet(page, {
    group: 'Advanced',
    kind: 'path',
    picks: [
      { at: placedPoint(await poseOf(page, 1), BOX_CORNER), object: 'vertex' },
      { at: middle(back), object: 'edge' },
      { at: middle(right), object: 'edge' },
    ],
    values: async () =>
      expect(leftColumn(page).getByRole('listbox', { name: 'Path', exact: true }).getByRole('option')).toHaveCount(2),
  });
  expect((await assemblyOf(page))?.mates).toEqual([{ kind: 'path', status: 'holds' }]);
  // The corner lies on the path, and the box keeps the four degrees of freedom a point on a curve leaves.
  const corner = placedPoint(await poseOf(page, 1), BOX_CORNER);
  expect(Math.min(distanceToSegment(corner, ...back), distanceToSegment(corner, ...right))).toBeLessThan(SOLVED);
  await expect(page.getByRole('treeitem', { name: /box<1>/ }).locator('.tree-tag')).toHaveAttribute(
    'title',
    'Under-defined: 4 degrees of freedom are left.',
  );
});

/** Where the second pin is moved before it is mated, in mm: beside the plate and above the first pin. */
const ABOVE: Point = [ASIDE, 0, 20];

/**
 * The gear's ratio, teeth of the upper pin's wheel over the lower's: the lower pin turns by it times the upper's turn.
 * Not a whole number, so that a turn of the upper pin missed or counted twice shows in the lower pin's pose.
 */
const GEAR_RATIO = 1.5;

/** The radius of the circle the pointer drags a point of the upper pin's top around, in mm: inside its top face. */
const GRAB_RADIUS = 3;

/** How far the drag takes the upper pin round, in turns: more than one. */
const DRAG_TURNS = 1.25;

/**
 * The steps of the pointer around its circle, each a ninth of a right angle: far below the half turn within which a
 * frame tells a turn from its start.
 */
const DRAG_ARC_STEPS = 45;

/** How near the lower pin's turn lies to the ratio of the upper's, in rad: far above the rounding of the solve. */
const COUPLED = 1e-6;

test('a gear between the rims of two pins on one axis takes the lower pin round by its ratio as the upper is dragged through more than a turn', async ({
  page,
  kernel,
}) => {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  await storePart(page, 'extrude/blind/plate-with-hole.part.json', 'plate');
  await storePart(page, 'extrude/symmetric/cylinder.part.json', 'pin');
  await assemblyOfParts(page, ['plate', 'pin', 'pin']);
  await moveTo(page, /pin<1>/, [ASIDE, 0, 0]);
  await moveTo(page, /pin<2>/, ABOVE);
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  const camera = await towardCamera(page);

  // The first pin in the hole, the second on the axis of the first's top rim, an edge, as far above it as it was.
  await mate(page, {
    kind: 'concentric',
    first: along([ASIDE, 0, 0], camera, RADIUS),
    second: along([HOLE[0], HOLE[1], THICKNESS / 2], camera, -RADIUS),
    offered: ['Coincident', 'Parallel', 'Perpendicular', 'Tangent', 'Concentric', 'Lock', 'Distance', 'Angle'],
    expected: HOLE,
  });
  await mateSet(page, {
    group: 'Standard',
    kind: 'concentric',
    picks: [
      { at: along(ABOVE, camera, RADIUS), object: 'face' },
      { at: along([HOLE[0], HOLE[1], HALF_PIN], camera, RADIUS), object: 'edge' },
    ],
  });
  await expect.poll(async () => near((await component(page, 2))?.origin, [HOLE[0], HOLE[1], ABOVE[2]])).toBe(true);

  // The gear between the top rims of the two pins, with its ratio.
  await mateSet(page, {
    group: 'Mechanical',
    kind: 'gear',
    picks: [
      { at: along([HOLE[0], HOLE[1], HALF_PIN], camera, RADIUS), object: 'edge' },
      { at: along([HOLE[0], HOLE[1], ABOVE[2] + HALF_PIN], camera, RADIUS), object: 'edge' },
    ],
    values: async () => {
      const ratio = leftColumn(page).getByRole('textbox', { name: 'Ratio', exact: true });
      await ratio.fill(String(GEAR_RATIO));
      await ratio.press('Enter');
    },
  });
  expect((await assemblyOf(page))?.mates).toEqual([
    { kind: 'concentric', status: 'holds' },
    { kind: 'concentric', status: 'holds' },
    { kind: 'gear', status: 'holds' },
  ]);

  // Seen from the top, a point of the upper pin's top is dragged round its axis through more than a turn.
  await page.evaluate(() => window.purrametricViewer?.showStandardView('top'));
  await page.getByRole('button', { name: 'Zoom to fit', exact: true }).click();
  await settled(page);
  const [lower, upper] = [await poseOf(page, 1), await poseOf(page, 2)];
  const top = ABOVE[2] + HALF_PIN;
  const onCircle = (angle: number): Point => [
    HOLE[0] + GRAB_RADIUS * Math.cos(angle),
    HOLE[1] + GRAB_RADIUS * Math.sin(angle),
    top,
  ];
  await page.mouse.move(...xy(await seenOnComponent(page, onCircle(0))));
  await page.mouse.down();
  const sweep = DRAG_TURNS * 2 * Math.PI;
  for (let step = 1; step <= DRAG_ARC_STEPS; step += 1) {
    // One after the other: the pointer moves round its circle frame by frame.
    // oxlint-disable-next-line no-await-in-loop
    await page.mouse.move(...xy(await screenOf(page, onCircle((sweep * step) / DRAG_ARC_STEPS))));
  }
  await page.mouse.up();
  await settled(page);

  // The upper pin went round with the pointer: its turn is the one of its pose nearest the pointer's sweep. The lower
  // pin turned the other way by the ratio of that, more than a turn and a half.
  const dragged = sweep + wrapped(turnAboutZ(await poseOf(page, 2)) - turnAboutZ(upper) - sweep);
  expect(dragged).toBeGreaterThan(2 * Math.PI);
  const followed = turnAboutZ(await poseOf(page, 1)) - turnAboutZ(lower);
  expect(Math.abs(wrapped(followed + GEAR_RATIO * dragged))).toBeLessThan(COUPLED);
});
