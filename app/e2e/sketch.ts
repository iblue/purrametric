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
