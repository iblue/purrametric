// Snapping in the sketcher as a user meets it: the pointer on the screen, the relations in the kernel's sketch and the
// solved geometry that follows from them. Checked against what the kernel reported (the sketch in the store), never
// against pixels. The view's scale and position are measured by placing points freely, as no test may assume a camera.
import type { Page } from '@playwright/test';

import { appUrl, expect, snapshot, test } from './fixtures';

/** How long the page may take to connect to the kernel, in ms: the worker compiles the module first. */
const CONNECT_TIMEOUT = 30_000;

/** How close solved coordinates are to what the relations demand, in mm: well above the sketch's solver accuracy. */
const SOLVED = 1e-6;

/** How long the camera takes to turn to the plane of a sketch that opened, in ms, with room on a loaded machine. */
const CAMERA_SETTLES = 1500;

/**
 * How close a position placed by a snap without a relation lies, in mm: the guide puts it there exactly, and a solve of
 * other relations may move it a little.
 */
const PLACED = 0.5;

/** The spacings the grid can have at the zoom of a new view, in mm. */
const GRID_SPACINGS: readonly number[] = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100];

/** How far a coordinate on the grid may lie off a multiple of the spacing, in spacings: rounding of f32 and f64 only. */
const GRID_ROUNDING = 1e-6;

/** A position in the plane of the sketch. */
type Position = readonly [number, number];

/** The screen position of a position in the sketch's plane, in page coordinates. */
type ToPage = (at: Position) => { readonly x: number; readonly y: number };

/** The centre of the 3D view in page coordinates. */
async function viewCentre(page: Page): Promise<{ x: number; y: number }> {
  const box = await page.locator('section.viewport canvas').first().boundingBox();
  if (!box) {
    throw new Error('the 3D view has a canvas');
  }
  return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
}

/** Opens the page, starts a new part and a sketch on Top. */
async function openSketch(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features).toEqual([]);
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
}

/** Waits until the kernel answered everything and the page has drawn it. */
async function settled(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
  await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))));
}

/** What the kernel reports of the open sketch. */
function openSketchView(page: Page) {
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

/** The types of the constraints of the open sketch. */
async function constraintTypes(page: Page): Promise<readonly string[]> {
  return (await openSketchView(page)).constraints.map((constraint) => constraint.type);
}

/** The ends of the line drawn last. */
async function lastLine(page: Page): Promise<{ readonly start: Position; readonly end: Position }> {
  const { points, entities } = await openSketchView(page);
  const line = entities.findLast(({ geometry }) => geometry.type === 'line');
  if (line?.geometry.type !== 'line') {
    throw new Error('a line was drawn');
  }
  const { start, end } = line.geometry;
  const at = (name: number) => {
    const point = points.find((candidate) => candidate.name === name);
    if (!point) {
      throw new Error('a line lies on points of the sketch');
    }
    return point.position;
  };
  return { start: at(start), end: at(end) };
}

/** How far a position lies off the straight line through the first line of the open sketch, as solved, in mm. */
async function offFirstLine(page: Page, at: Position): Promise<number> {
  const { points, entities } = await openSketchView(page);
  const line = entities.find(({ geometry }) => geometry.type === 'line')?.geometry;
  const start = points.find(({ name }) => line?.type === 'line' && name === line.start)?.position;
  const end = points.find(({ name }) => line?.type === 'line' && name === line.end)?.position;
  if (!start || !end) {
    throw new Error('a line was added');
  }
  const [dx, dy] = [end[0] - start[0], end[1] - start[1]];
  return Math.abs(dx * (at[1] - start[1]) - dy * (at[0] - start[0])) / Math.hypot(dx, dy);
}

/**
 * Measures the view: places three points with Ctrl held, where they stay as clicked, reads where the kernel has them
 * and removes them again.
 */
async function measureView(page: Page): Promise<ToPage> {
  await page.waitForTimeout(CAMERA_SETTLES);
  const centre = await viewCentre(page);
  await page.getByRole('button', { name: 'Point', exact: true }).click();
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

/** Clicks at a position of the sketch's plane and waits for the kernel. */
async function clickAt(page: Page, toPage: ToPage, at: Position, beside: Position = [0, 0]): Promise<void> {
  const { x, y } = toPage(at);
  await page.mouse.move(x + beside[0], y + beside[1], { steps: 3 });
  await settled(page);
  await page.mouse.move(x + beside[0] + 0.25, y + beside[1]);
  await page.mouse.down();
  await page.mouse.up();
  await settled(page);
}

/** Adds a line between two positions of the sketch as a batch, without any relation. */
async function addLine(page: Page, start: Position, end: Position): Promise<void> {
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
async function addCircle(page: Page, center: Position, radius: number): Promise<void> {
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

test('a line ends vertically on a curve it crosses, and is exactly vertical', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // A slanted line for the end to land on; the view is measured, so these lie on the screen.
  await addLine(page, [-40, 10], [40, 30]);
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [5, -20]);
  // The curve at x = 5 lies at y = 21.25; the pointer a little beside the vertical.
  await clickAt(page, toPage, [5, 21.25], [3, 0]);
  const { start, end } = await lastLine(page);
  expect(Math.abs(start[0] - end[0])).toBeLessThan(SOLVED);
  const types = await constraintTypes(page);
  expect(types).toContain('verticalLine');
  expect(types).toContain('pointOnCurve');
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a chain of lines ends where it reaches a curve', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-40, 10], [40, 30]);
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [5, -20]);
  await clickAt(page, toPage, [5, 21.25], [3, 0]);
  const lines = (await openSketchView(page)).entities.length;
  // The next click starts a new line instead of going on from the curve.
  await clickAt(page, toPage, [-30, -30]);
  expect((await openSketchView(page)).entities.length).toBe(lines);
});

test('a line ends on the intersection of two curves, on both of them', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 10], [30, 10]);
  // Its middle lies off the crossing, which would snap to that first.
  await addLine(page, [12, -20], [12, 60]);
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [-20, -25]);
  await clickAt(page, toPage, [12, 10], [2, 2]);
  const { end } = await lastLine(page);
  expect(end[0]).toBeCloseTo(12, 6);
  expect(end[1]).toBeCloseTo(10, 6);
  const types = await constraintTypes(page);
  expect(types.filter((type) => type === 'pointOnCurve')).toHaveLength(2);
});

test('a line ends tangent on a circle', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // From (35, 15) to a circle of radius 15 around (10, 15): the right triangle with sides 15, 20, 25.
  await addCircle(page, [10, 15], 15);
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [35, 15]);
  await clickAt(page, toPage, [19, 27], [1, 1]);
  const { start, end } = await lastLine(page);
  const [cx, cy] = [10, 15];
  const radial = [end[0] - cx, end[1] - cy] as const;
  const along = [end[0] - start[0], end[1] - start[1]] as const;
  expect(Math.abs(radial[0] * along[0] + radial[1] * along[1])).toBeLessThan(SOLVED);
  expect(Math.hypot(radial[0], radial[1])).toBeCloseTo(15, 6);
  expect(await constraintTypes(page)).toContain('tangent');
});

test('a line stands perpendicular on a line at the foot of its start', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, -10], [30, 10]);
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [0, 30]);
  // The foot of (0, 30) on the line through (0, 0) in the direction (3, 1) lies at (9, 3).
  await clickAt(page, toPage, [9, 3], [1, 1]);
  const { start, end } = await lastLine(page);
  const along = [end[0] - start[0], end[1] - start[1]] as const;
  expect(Math.abs(along[0] * 3 + along[1] * 1)).toBeLessThan(SOLVED);
  expect(await constraintTypes(page)).toContain('perpendicular');
});

test('a point lies level with the centre on a quadrant of a circle', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addCircle(page, [10, 15], 15);
  await page.getByRole('button', { name: 'Point', exact: true }).click();
  await clickAt(page, toPage, [25, 15], [1, 1]);
  const { points } = await openSketchView(page);
  const point = points.at(-1)?.position;
  expect(point?.[0]).toBeCloseTo(25, 6);
  expect(point?.[1]).toBeCloseTo(15, 6);
  const types = await constraintTypes(page);
  expect(types).toContain('pointOnCurve');
  expect(types).toContain('horizontalPoints');
});

test('a segment from the end of the previous one runs parallel to a line the chain started from', async ({
  page,
  kernel,
}) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // A chain from a free start; the second segment goes on along the first, which is slanted by 3 to 1.
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [-30, 12]);
  await clickAt(page, toPage, [-6, 20]);
  await clickAt(page, toPage, [6, 24], [1, -3]);
  // The clicks lie on whole pixels, so the first segment is only nearly 3 to 1: the second follows the first as solved.
  const { points, entities } = await openSketchView(page);
  const directions = entities.flatMap(({ geometry }) => {
    const start = points.find(({ name }) => geometry.type === 'line' && name === geometry.start)?.position;
    const end = points.find(({ name }) => geometry.type === 'line' && name === geometry.end)?.position;
    if (!start || !end) {
      return [];
    }
    const length = Math.hypot(end[0] - start[0], end[1] - start[1]);
    return [[(end[0] - start[0]) / length, (end[1] - start[1]) / length] as const];
  });
  const [first, second] = directions;
  expect(first && second && Math.abs(first[0] * second[1] - first[1] * second[0])).toBeLessThan(SOLVED);
  expect(await constraintTypes(page)).toContain('parallel');
});

test('a line clicked on a circle at any place leaves along the tangent, and stays tangent', async ({
  page,
  kernel,
}) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // The point at 3, 4, 5 on a circle of radius 15 around (10, 15): (19, 27).
  await addCircle(page, [10, 15], 15);
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [19, 27]);
  // Along the tangent there, in the direction (4, -3), twenty millimetres on.
  await clickAt(page, toPage, [35, 15], [1, 1]);
  const { start, end } = await lastLine(page);
  // The solve may have moved the free circle a little: its centre as solved.
  const { points, entities } = await openSketchView(page);
  const circle = entities.find(({ geometry }) => geometry.type === 'circle')?.geometry;
  const center = points.find(({ name }) => circle?.type === 'circle' && name === circle.center)?.position;
  if (!center) {
    throw new Error('a circle has a centre');
  }
  const radial = [start[0] - center[0], start[1] - center[1]] as const;
  const along = [end[0] - start[0], end[1] - start[1]] as const;
  expect(Math.abs(radial[0] * along[0] + radial[1] * along[1])).toBeLessThan(SOLVED);
  expect(await constraintTypes(page)).toContain('tangent');
});

test('a point lies on the extension of a line beyond its end', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 12], [0, 22]);
  await page.getByRole('button', { name: 'Point', exact: true }).click();
  await clickAt(page, toPage, [15, 27], [1, -2]);
  const position = (await openSketchView(page)).points.at(-1)?.position;
  if (!position) {
    throw new Error('the point was placed');
  }
  expect(await offFirstLine(page, position)).toBeLessThan(SOLVED);
  expect(await constraintTypes(page)).toContain('pointOnCurve');
});

test('an arc around a centre ends on the extension of a line', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 12], [0, 22]);
  await page.getByRole('button', { name: 'Arc', exact: true }).click();
  await clickAt(page, toPage, [15, 5]);
  await clickAt(page, toPage, [37, 5]);
  // Around the centre to the extension at (15, 27), which lies as far from the centre as the start.
  await page.mouse.move(toPage([30, 20]).x, toPage([30, 20]).y, { steps: 3 });
  await settled(page);
  await page.mouse.move(toPage([15, 27]).x + 1, toPage([15, 27]).y - 2, { steps: 3 });
  await settled(page);
  await page.mouse.down();
  await page.mouse.up();
  await settled(page);
  const { points, entities } = await openSketchView(page);
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  if (arc?.type !== 'arc') {
    throw new Error('an arc was drawn');
  }
  const end = points.find(({ name }) => name === arc.end)?.position;
  if (!end) {
    throw new Error('an arc ends on a point');
  }
  expect(await offFirstLine(page, end)).toBeLessThan(SOLVED);
  expect(await constraintTypes(page)).toContain('pointOnCurve');
  expect((await snapshot(page)).notices).toEqual([]);
});

test('an arc keeps its radius with the pointer on a line far off its circle', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // A line whose extension and body lie well outside the circle of radius 10 around (30, -20).
  await addLine(page, [-30, 40], [10, 40]);
  await page.getByRole('button', { name: 'Arc', exact: true }).click();
  await clickAt(page, toPage, [30, -20]);
  await clickAt(page, toPage, [40, -20]);
  // Around the centre, ending with the pointer on the extension of the line, far outside the circle.
  await page.mouse.move(toPage([40, 0]).x, toPage([40, 0]).y, { steps: 3 });
  await settled(page);
  await clickAt(page, toPage, [32, 40], [1, 1]);
  const { points, entities } = await openSketchView(page);
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  if (arc?.type !== 'arc') {
    throw new Error('an arc was drawn');
  }
  const at = (name: number) => points.find((point) => point.name === name)?.position ?? [NaN, NaN];
  const [center, start, end] = [at(arc.center), at(arc.start), at(arc.end)] as const;
  expect(Math.hypot(start[0] - center[0], start[1] - center[1])).toBeCloseTo(10, 0);
  expect(Math.hypot(end[0] - center[0], end[1] - center[1])).toBeCloseTo(10, 0);
  expect(await constraintTypes(page)).not.toContain('pointOnCurve');
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a 3-point arc ends on the extension of a line', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 12], [0, 22]);
  await page.getByRole('button', { name: '3-point arc', exact: true }).click();
  await clickAt(page, toPage, [40, -20]);
  await clickAt(page, toPage, [15, 27], [1, -2]);
  await clickAt(page, toPage, [38, 18]);
  const { points, entities } = await openSketchView(page);
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  if (arc?.type !== 'arc') {
    throw new Error('an arc was drawn');
  }
  const end = points.find(({ name }) => name === arc.end)?.position;
  if (!end) {
    throw new Error('an arc ends on a point');
  }
  expect(await offFirstLine(page, end)).toBeLessThan(SOLVED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a line from anywhere runs perpendicular to a line it does not start on', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, -10], [30, 10]);
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await clickAt(page, toPage, [-20, -25]);
  // Across the line, in the direction (-1, 3), without resting on the line and far from its foot.
  await clickAt(page, toPage, [-32, 11], [1, 1]);
  expect(await constraintTypes(page)).toContain('perpendicular');
  const { points, entities } = await openSketchView(page);
  const directions = entities.flatMap(({ geometry }) => {
    const start = points.find(({ name }) => geometry.type === 'line' && name === geometry.start)?.position;
    const end = points.find(({ name }) => geometry.type === 'line' && name === geometry.end)?.position;
    return start && end ? [[end[0] - start[0], end[1] - start[1]] as const] : [];
  });
  const [base, across] = directions;
  expect(base && across && Math.abs(base[0] * across[0] + base[1] * across[1])).toBeLessThan(SOLVED);
});

test('the chord of a 3-point arc stands perpendicular on a line', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, -10], [30, 10]);
  await page.getByRole('button', { name: '3-point arc', exact: true }).click();
  await clickAt(page, toPage, [-20, -25]);
  // Across the line, in the direction (-1, 3).
  await clickAt(page, toPage, [-32, 11], [1, 1]);
  await clickAt(page, toPage, [-10, 0]);
  const { points, entities } = await openSketchView(page);
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  if (arc?.type !== 'arc') {
    throw new Error('an arc was drawn');
  }
  const at = (name: number) => points.find((point) => point.name === name)?.position ?? [NaN, NaN];
  const [start, end] = [at(arc.start), at(arc.end)] as const;
  const chord = [end[0] - start[0], end[1] - start[1]] as const;
  expect(Math.abs(chord[0] * 3 + chord[1] * 1) / Math.hypot(3, 1)).toBeLessThan(PLACED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('the chord of a 3-point arc from a point on a circle runs along its tangent there', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // The point at 3, 4, 5 on a circle of radius 15 around (10, 15): (19, 27); the tangent there runs along (4, -3).
  await addCircle(page, [10, 15], 15);
  await page.getByRole('button', { name: '3-point arc', exact: true }).click();
  await clickAt(page, toPage, [19, 27]);
  await clickAt(page, toPage, [35, 15], [1, 1]);
  await clickAt(page, toPage, [32, 28]);
  const { points, entities } = await openSketchView(page);
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  if (arc?.type !== 'arc') {
    throw new Error('an arc was drawn');
  }
  const at = (name: number) => points.find((point) => point.name === name)?.position ?? [NaN, NaN];
  const [start, end] = [at(arc.start), at(arc.end)] as const;
  const chord = [end[0] - start[0], end[1] - start[1]] as const;
  expect(Math.abs(chord[0] * 3 + chord[1] * 4) / 5).toBeLessThan(PLACED);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a tangent arc continues a line from its end, away from it', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 12], [0, 22]);
  await page.getByRole('button', { name: 'Tangent arc', exact: true }).click();
  await clickAt(page, toPage, [0, 22]);
  await clickAt(page, toPage, [20, 45]);
  const { points, entities } = await openSketchView(page);
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  const line = entities.find(({ geometry }) => geometry.type === 'line')?.geometry;
  if (arc?.type !== 'arc' || line?.type !== 'line') {
    throw new Error('an arc and a line');
  }
  expect(arc.start).toBe(line.end);
  const at = (name: number) => points.find((point) => point.name === name)?.position ?? [NaN, NaN];
  const [start, end, center] = [at(line.start), at(line.end), at(arc.center)] as const;
  // The radius at the shared point stands perpendicular on the line.
  const along = [end[0] - start[0], end[1] - start[1]] as const;
  expect(Math.abs(along[0] * (center[0] - end[0]) + along[1] * (center[1] - end[1]))).toBeLessThan(SOLVED);
  expect(await constraintTypes(page)).toContain('tangent');
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a tangent arc leaves a circle at any place along its tangent, and stays on it', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  // The point at 3, 4, 5 on a circle of radius 15 around (10, 15): (19, 27).
  await addCircle(page, [10, 15], 15);
  await page.getByRole('button', { name: 'Tangent arc', exact: true }).click();
  await clickAt(page, toPage, [19, 27]);
  await clickAt(page, toPage, [45, 35]);
  const { points, entities } = await openSketchView(page);
  const arc = entities.find(({ geometry }) => geometry.type === 'arc')?.geometry;
  const circle = entities.find(({ geometry }) => geometry.type === 'circle')?.geometry;
  if (arc?.type !== 'arc' || circle?.type !== 'circle') {
    throw new Error('an arc and a circle');
  }
  const at = (name: number) => points.find((point) => point.name === name)?.position ?? [NaN, NaN];
  const [start, center, centre] = [at(arc.start), at(circle.center), at(arc.center)] as const;
  // The start lies on the circle, and both centres on one line through it.
  expect(Math.hypot(start[0] - center[0], start[1] - center[1])).toBeCloseTo(circle.radius, 6);
  const toCircle = [center[0] - start[0], center[1] - start[1]] as const;
  const toArc = [centre[0] - start[0], centre[1] - start[1]] as const;
  expect(Math.abs(toCircle[0] * toArc[1] - toCircle[1] * toArc[0])).toBeLessThan(SOLVED);
  const types = await constraintTypes(page);
  expect(types).toContain('tangent');
  expect(types).toContain('pointOnCurve');
  expect((await snapshot(page)).notices).toEqual([]);
});

test('a tangent arc starts nothing in the open', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await page.getByRole('button', { name: 'Tangent arc', exact: true }).click();
  await clickAt(page, toPage, [30, 30]);
  await clickAt(page, toPage, [45, 35]);
  expect((await openSketchView(page)).entities).toEqual([]);
});

test('a dragged point joins a point it is let go on, and the history takes it step by step', async ({
  page,
  kernel,
}) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 10], [-10, 10]);
  await addLine(page, [10, 30], [30, 30]);
  const before = (await openSketchView(page)).points.length;
  await page.getByRole('button', { name: 'Select', exact: true }).click();
  const from = toPage([10, 30]);
  const to = toPage([-10, 10]);
  await page.mouse.move(from.x, from.y);
  await settled(page);
  await page.mouse.down();
  await page.mouse.move(from.x + 20, from.y + 20, { steps: 3 });
  await page.mouse.move(to.x + 2, to.y + 2, { steps: 8 });
  await settled(page);
  await page.mouse.up();
  await settled(page);
  const { points, entities } = await openSketchView(page);
  expect(points.length).toBe(before - 1);
  const shared = new Set(
    entities.flatMap(({ geometry }) => (geometry.type === 'line' ? [geometry.start, geometry.end] : [])),
  );
  expect(shared.size).toBe(3);
  expect((await snapshot(page)).notices).toEqual([]);
});

test('Ctrl leaves a line free of every relation', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await addLine(page, [-30, 10], [30, 10]);
  const before = (await constraintTypes(page)).length;
  await page.getByRole('button', { name: 'Line', exact: true }).click();
  await page.keyboard.down('Control');
  await clickAt(page, toPage, [5, -20]);
  await clickAt(page, toPage, [5, 10]);
  await page.keyboard.up('Control');
  expect((await constraintTypes(page)).length).toBe(before);
});

test('the grid pulls a free point onto its lines and makes no relation', async ({ page, kernel }) => {
  await openSketch(page, appUrl(kernel));
  const toPage = await measureView(page);
  await page.getByRole('button', { name: 'Grid', exact: true }).click();
  await page.getByRole('button', { name: 'Point', exact: true }).click();
  await clickAt(page, toPage, [23.3, 17.1]);
  const position = (await openSketchView(page)).points.at(-1)?.position;
  if (!position) {
    throw new Error('the point was placed');
  }
  // Both coordinates are multiples of one spacing of the grid, as a ruler has them, and it moved off the click.
  const onRuler = GRID_SPACINGS.some(
    (spacing) =>
      Math.abs(position[0] / spacing - Math.round(position[0] / spacing)) < GRID_ROUNDING &&
      Math.abs(position[1] / spacing - Math.round(position[1] / spacing)) < GRID_ROUNDING,
  );
  expect(onRuler).toBe(true);
  expect(position[0]).not.toBe(23.3);
  expect(await constraintTypes(page)).toEqual([]);
});
