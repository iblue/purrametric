// What the end-to-end tests of the sketcher share: opening a sketch, reading it as the kernel reported it, finding its
// plane on the screen, and drawing in it.
import type { Page } from '@playwright/test';

import { choose, expect, fileCommand, settled, snapshot } from './fixtures';

/** How close solved coordinates are to what the relations demand, in mm: well above the sketch's solver accuracy. */
export const SOLVED = 1e-6;

/**
 * The largest 1 + v · n of the camera's direction v and the sketch's normal n at which the camera looks straight at the
 * sketch: 1 − cos of about 0.00005 rad, far above the rounding of the orientation a camera turns to and far below the
 * deficit of any view the camera starts from.
 */
const LOOKS_STRAIGHT = 1e-9;

/** A position in the plane of the sketch. */
export type Position = readonly [number, number];

/** The screen position of a position in the sketch's plane, in page coordinates. */
export type ToPage = (at: Position) => { readonly x: number; readonly y: number };

/** The centre of the 3D view in page coordinates. */
export async function viewCentre(page: Page): Promise<{ x: number; y: number }> {
  const box = await page.locator('section.viewport canvas').first().boundingBox();
  if (!box) {
    throw new Error('the 3D view has a canvas');
  }
  return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
}

/** Opens the page, starts a new part and a sketch on Top. */
export async function openSketch(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await fileCommand(page, 'New');
  // The kernel answers the new part before the sketch starts: its answer returns the page to the model, which would
  // close a sketch started before it. The empty part the page held before is no sign of that answer.
  await settled(page);
  expect((await snapshot(page)).features).toEqual([]);
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
}

/** What the kernel reports of the open sketch. */
export function openSketchView(page: Page) {
  return page.evaluate(() => {
    const sketch = window.purrametric?.store.getState().sketch;
    if (!sketch) {
      throw new Error('a sketch is open');
    }
    return {
      points: sketch.points.map(({ name, position }) => ({ name, position: [position[0], position[1]] as const })),
      entities: sketch.entities.map(({ name, geometry }) => ({ name, geometry })),
      constraints: sketch.constraints.map(({ constraint }) => constraint),
      origin: sketch.origin,
    };
  });
}

/**
 * The kinds of the entities drawn in the open sketch, without what the kernel previews: until it has answered the click
 * or the key that ends an entity, its preview stands among the entities as if it were drawn.
 */
export async function drawnKinds(page: Page): Promise<readonly string[]> {
  return page.evaluate(() => {
    const sketch = window.purrametric?.store.getState().sketch;
    const previewed = new Set(sketch?.previewed);
    return (sketch?.entities ?? []).filter(({ name }) => !previewed.has(name)).map(({ geometry }) => geometry.type);
  });
}

/** The positions of the ends of every line of the open sketch. */
export async function lines(page: Page): Promise<readonly (readonly [Position, Position])[]> {
  const { points, entities } = await openSketchView(page);
  const at = (name: number): Position => {
    const point = points.find((candidate) => candidate.name === name);
    if (!point) {
      throw new Error('a line lies on points of the sketch');
    }
    return point.position;
  };
  return entities.flatMap(({ geometry }) =>
    geometry.type === 'line' ? [[at(geometry.start), at(geometry.end)] as const] : [],
  );
}

/** Expects a position, as solved. */
export function expectAt(actual: Position | undefined, [x, y]: Position): void {
  if (!actual) {
    throw new Error('a position');
  }
  expect(Math.hypot(actual[0] - x, actual[1] - y)).toBeLessThan(SOLVED);
}

/** Adds what lies at a position of the sketch to the selection. */
export async function addToSelection(page: Page, toPage: ToPage, at: Position): Promise<void> {
  const { x, y } = toPage(at);
  await page.mouse.move(x, y, { steps: 3 });
  await page.keyboard.down('Control');
  await page.mouse.down();
  await page.mouse.up();
  await page.keyboard.up('Control');
}

/** The types of the constraints of the open sketch. */
export async function constraintTypes(page: Page): Promise<readonly string[]> {
  return (await openSketchView(page)).constraints.map((constraint) => constraint.type);
}

/**
 * Measures the view once the camera rests looking straight at the open sketch, as it turns to when a sketch opens:
 * places three points with Ctrl held, where they stay as clicked, reads where the kernel has them and removes them
 * again.
 */
export async function measureView(page: Page): Promise<ToPage> {
  await expect
    .poll(() =>
      page.evaluate((straight) => {
        const viewer = window.purrametricViewer;
        const frame = window.purrametric?.store.getState().sketch?.frame;
        if (!viewer || !frame || viewer.moving()) {
          return false;
        }
        const [x, y, z] = viewer.viewDirection();
        return 1 + x * frame.z[0] + y * frame.z[1] + z * frame.z[2] <= straight;
      }, LOOKS_STRAIGHT),
    )
    .toBe(true);
  const centre = await viewCentre(page);
  await choose(page, 'tool.point');
  await page.keyboard.down('Control');
  const first = { x: 120, y: 90 };
  const second = { x: 220, y: 90 };
  const third = { x: 120, y: 190 };
  const place = async (offset: { readonly x: number; readonly y: number }): Promise<Position> => {
    await page.mouse.move(centre.x + offset.x, centre.y + offset.y);
    await page.mouse.down();
    await page.mouse.up();
    await settled(page);
    const { points } = await openSketchView(page);
    const last = points.at(-1);
    if (!last) {
      throw new Error('the point was placed');
    }
    return last.position;
  };
  const undo = async () => {
    await page.getByRole('button', { name: 'Undo', exact: true }).click();
    await settled(page);
  };
  const a = await place(first);
  const b = await place(second);
  const c = await place(third);
  await page.keyboard.up('Control');
  await undo();
  await undo();
  await undo();
  // The view looks at the plane at any angle: the map from the plane to the page is affine, and three points fix it.
  const [ax, ay] = [b[0] - a[0], b[1] - a[1]];
  const [bx, by] = [c[0] - a[0], c[1] - a[1]];
  const determinant = ax * by - ay * bx;
  return ([x, y]) => {
    const [dx, dy] = [x - a[0], y - a[1]];
    const u = (dx * by - dy * bx) / determinant;
    const v = (ax * dy - ay * dx) / determinant;
    return {
      x: centre.x + first.x + u * (second.x - first.x) + v * (third.x - first.x),
      y: centre.y + first.y + u * (second.y - first.y) + v * (third.y - first.y),
    };
  };
}

/**
 * Clicks at a position of the sketch's plane and waits for the kernel.
 *
 * # Preconditions
 * The position is seen in the view, not under a control over it (the HUD, the corner, a banner): the click is checked
 * to reach the view.
 */
export async function clickAt(page: Page, toPage: ToPage, at: Position, beside: Position = [0, 0]): Promise<void> {
  const { x, y } = toPage(at);
  const target = await page.evaluate(
    (point) => document.elementFromPoint(point.x, point.y)?.matches('section.viewport canvas.overlay') ?? false,
    { x: x + beside[0], y: y + beside[1] },
  );
  expect(target, `the view is under the click at ${JSON.stringify(at)}`).toBe(true);
  await page.mouse.move(x + beside[0], y + beside[1], { steps: 3 });
  await settled(page);
  await page.mouse.move(x + beside[0] + 0.25, y + beside[1]);
  await page.mouse.down();
  await page.mouse.up();
  await settled(page);
}

/** Adds a line between two positions of the sketch as a batch, without any relation. */
export async function addLine(page: Page, start: Position, end: Position): Promise<void> {
  await page.evaluate(
    async ([from, to]) => {
      await window.purrametric?.actions.editSketch([
        { type: 'addPoint', position: [from[0], from[1], 0] },
        { type: 'addPoint', position: [to[0], to[1], 0] },
        {
          type: 'addEntity',
          geometry: {
            type: 'line',
            start: { type: 'created', op: 0, index: 0 },
            end: { type: 'created', op: 1, index: 0 },
          },
          construction: false,
        },
      ]);
    },
    [start, end] as const,
  );
  await settled(page);
}

/** Adds a circle around a position through another, as a batch. */
export async function addCircle(page: Page, center: Position, radius: number): Promise<void> {
  await page.evaluate(
    async ([at, r]) => {
      await window.purrametric?.actions.editSketch([
        { type: 'addPoint', position: [at[0], at[1], 0] },
        {
          type: 'addShape',
          shape: { type: 'circle', center: { type: 'created', op: 0, index: 0 }, on: [at[0] + r, at[1], 0] },
          construction: false,
        },
      ]);
    },
    [center, radius] as const,
  );
  await settled(page);
}

/** Adds an open spline through positions of the sketch as a batch, with natural ends. */
export async function addSpline(page: Page, through: readonly Position[]): Promise<void> {
  await page.evaluate(async (positions) => {
    await window.purrametric?.actions.editSketch([
      ...positions.map(([x, y]) => ({ type: 'addPoint', position: [x, y, 0] }) as const),
      {
        type: 'addEntity',
        geometry: {
          type: 'interpolatingSpline',
          points: positions.map((_, op) => ({ type: 'created', op, index: 0 }) as const),
          ends: { type: 'open', start: null, end: null },
          nodes: null,
        },
        construction: false,
      },
    ]);
  }, through);
  await settled(page);
}

/** The half length, the half width and the height of the block of `openSketchOnBlock`, in mm. */
export const BLOCK = { x: 30, y: 20, height: 20 } as const;

/** The axis (in x and y) and the radius of the round block of `openSketchOnBlock`, in mm; it is as high as `BLOCK`. */
export const ROUND_BLOCK = { center: [10, 0], radius: 20 } as const;

/** A point of the world. */
export type WorldPoint = readonly [number, number, number];

/** The screen position of a point of the world, in page coordinates. */
export async function worldToPage(page: Page, point: WorldPoint): Promise<{ readonly x: number; readonly y: number }> {
  const box = await page.locator('section.viewport canvas').first().boundingBox();
  const at = await page.evaluate((world) => window.purrametricViewer?.project(world) ?? null, point);
  if (!box || !at) {
    throw new Error('the 3D view shows the point');
  }
  return { x: box.x + at.x, y: box.y + at.y };
}

/**
 * Opens the page and starts a new part with a block standing on Top, about the z axis (see `BLOCK`) or a round one (see
 * `ROUND_BLOCK`), and opens a sketch in the plane at the height `at`, parallel to Top, or a 3D sketch `in space`.
 */
export async function openSketchOnBlock(
  page: Page,
  url: string,
  at: number | 'in space',
  shape: 'box' | 'round' = 'box',
): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await fileCommand(page, 'New');
  await settled(page);
  await page.evaluate(
    async ([{ x, y, height }, { center, radius }, distance, round]) => {
      const app = window.purrametric;
      if (!app) {
        throw new Error('the build for the tests exposes the app');
      }
      const { actions, store } = app;
      type Edit = Parameters<typeof actions.edit>[0];
      type Spec = Extract<Edit, { readonly type: 'insert' }>['spec'];
      const insert = async (spec: Spec) => {
        await actions.edit({ type: 'insert', spec, expressions: [] });
        const feature = store.getState().part?.features.at(-1)?.name;
        if (feature === undefined) {
          throw new Error('the feature was inserted');
        }
        return feature;
      };
      const top = { type: 'base', plane: 'Top' } as const;
      const outline = await insert({ type: 'sketch', placement: top, flip: false });
      await actions.openSketch(outline);
      await actions.editSketch([
        { type: 'addPoint', position: round ? [center[0], center[1], 0] : [-x, -y, 0] },
        ...(round ? [] : [{ type: 'addPoint', position: [x, y, 0] } as const]),
        {
          type: 'addShape',
          shape: round
            ? {
                type: 'circle',
                center: { type: 'created', op: 0, index: 0 },
                on: [center[0] + radius, center[1], 0],
              }
            : {
                type: 'rectangle',
                first: { type: 'created', op: 0, index: 0 },
                opposite: { type: 'created', op: 1, index: 0 },
              },
          construction: false,
        },
      ]);
      await actions.finishSketch();
      await insert({
        type: 'extrude',
        profile: store.getState().views.Main.sketches.flatMap(({ regions }) => regions.map(({ name }) => name)),
        extent: { type: 'oneSide', end: { type: 'blind', length: height } },
        flip: false,
        result: { type: 'solid', operation: { type: 'newBody' } },
        start: { type: 'sketch' },
        draft: null,
        secondDraft: null,
        direction: null,
      });
      if (distance === 'in space') {
        await actions.openSketch(await insert({ type: 'spatialSketch' }));
        return;
      }
      await insert({ type: 'plane', definition: { type: 'offset', base: top, distance, reverse: false }, flip: false });
      const reference = store.getState().views.Main.planes.at(-1)?.name;
      if (reference === undefined) {
        throw new Error('the plane was made');
      }
      await actions.openSketch(await insert({ type: 'sketch', placement: { type: 'on', reference }, flip: false }));
    },
    [BLOCK, ROUND_BLOCK, at, shape === 'round'] as const,
  );
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
  await expect.poll(() => page.evaluate(() => window.purrametricViewer?.moving() ?? true)).toBe(false);
  await settled(page);
}

/** Turns the view by a drag of the middle button of `dx` and `dy` pixels, as the user does, and waits until it rests. */
export async function turnView(page: Page, dx: number, dy: number): Promise<void> {
  const { x, y } = await viewCentre(page);
  await page.mouse.move(x, y);
  await page.mouse.down({ button: 'middle' });
  await page.mouse.move(x + dx, y + dy, { steps: 4 });
  await page.mouse.up({ button: 'middle' });
  await settled(page);
}

/** Clicks at a point of the world as the view shows it, with the pointer moved there first, and waits for the kernel. */
export async function clickWorld(page: Page, point: WorldPoint, beside: Position = [0, 0]): Promise<void> {
  const { x, y } = await worldToPage(page, point);
  await page.mouse.move(x + beside[0], y + beside[1], { steps: 3 });
  await settled(page);
  await page.mouse.down();
  await page.mouse.up();
  await settled(page);
}

/** The field `label` of the open page of a tool, of a pattern the one of the second direction if `at` is 1. */
export function field(page: Page, label: string, at = 0) {
  return page.getByRole('textbox', { name: label, exact: true }).nth(at);
}

/** Types a number into a field of the open page of a tool and waits for the preview. */
export async function enter(page: Page, label: string, value: number, at = 0): Promise<void> {
  await field(page, label, at).fill(String(value));
  await settled(page);
}
