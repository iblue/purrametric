// The model around a cage that the tools of the SubD mode take geometry from: a part with a box, two lines and a circle,
// built through the UI as a user would and read back from what the kernel reported, and picking its objects in the 3D
// view by a click where they are seen.
import type { Page } from '@playwright/test';

import { expect, snapshot, settled } from './fixtures';
import { addCircle, addLine } from './sketch';
import { clickAt, finishSketch, screenOf, startNewPart, type Point } from './subd';

/** The half width of the box of the model, in mm: it stands on the plane Top with its middle at the origin. */
export const MODEL_BOX_HALF = 10;

/** The height of the box of the model, in mm: the blind length of its extrusion. */
export const MODEL_BOX_HEIGHT = 10;

/** The x of the path line of the model, in mm: away from the box and from the cages the tests make at the origin. */
export const PATH_X = -40;

/** How far the rail line lies from the path line, in mm: the radius of the circle that is carried along the path. */
export const RAIL_OFFSET = 3;

/** The length of the path and rail lines, in mm. */
export const PATH_LENGTH = 30;

/** How far above the lower end of the rail a click picks its mark, in mm: on the line, clear of its end. */
export const MARK_ABOVE_END = 1;

/** The objects of the model that tests pick, by where they lie in the world. */
export interface Model {
  /** The middle of the line the profile is carried along: in the plane Front, straight up from its lower end at `PATH_X`. */
  readonly path: Point;
  /** The middle of the rail line, parallel to the path and `RAIL_OFFSET` from it. */
  readonly rail: Point;
  /** The middle of the circle in the plane Top around the lower end of the path, radius `RAIL_OFFSET`: opposite the rail. */
  readonly circle: Point;
  /** The centre of the top face of the box. */
  readonly topFace: Point;
  /** The middle of the front edge of the top face of the box. */
  readonly topFrontEdge: Point;
}

/** The places of the objects of the model. */
export const MODEL: Model = {
  path: [PATH_X, 0, PATH_LENGTH / 2],
  rail: [PATH_X + RAIL_OFFSET, 0, PATH_LENGTH / 2],
  circle: [PATH_X - RAIL_OFFSET, 0, 0],
  topFace: [0, 0, MODEL_BOX_HEIGHT],
  topFrontEdge: [0, -MODEL_BOX_HALF, MODEL_BOX_HEIGHT],
};

/** Opens a new sketch in the plane Top as the button of the feature bar does, and waits until it is open. */
async function sketchOnTop(page: Page): Promise<void> {
  await page.getByRole('button', { name: 'Sketch', exact: true }).click();
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
}

/** Inserts a sketch in a base plane and opens it. */
async function sketchOn(page: Page, plane: 'Front' | 'Right'): Promise<void> {
  const opened = await page.evaluate(async (basePlane) => {
    const app = window.purrametric;
    if (!app) {
      throw new Error('the build for the tests exposes the app');
    }
    await app.actions.edit({
      type: 'insert',
      spec: { type: 'sketch', placement: { type: 'base', plane: basePlane }, flip: false },
      expressions: [],
    });
    const features = app.store.getState().part?.features ?? [];
    const sketch = features[features.length - 1];
    return sketch === undefined ? false : app.actions.openSketch(sketch.name);
  }, plane);
  expect(opened).toBe(true);
  await expect.poll(async () => (await snapshot(page)).mode).toBe('sketch');
}

/**
 * Builds the model on a new part and turns the view to the isometric one: a rectangle in the plane Top extruded into the box of the model; in the plane Front
 * the path and the rail, two parallel lines; in the plane Top the circle around the foot of the path. Every step is
 * checked against what the kernel reported.
 */
export async function buildModel(page: Page, url: string): Promise<void> {
  await startNewPart(page, url);
  await sketchOnTop(page);
  await page.evaluate(
    async ([low, high]) => {
      await window.purrametric?.actions.editSketch([
        { type: 'addPoint', position: [-low, -low, 0] },
        { type: 'addPoint', position: [high, high, 0] },
        {
          type: 'addShape',
          shape: {
            type: 'rectangle',
            first: { type: 'created', op: 0, index: 0 },
            opposite: { type: 'created', op: 1, index: 0 },
          },
          construction: false,
        },
      ]);
    },
    [MODEL_BOX_HALF, MODEL_BOX_HALF] as const,
  );
  await settled(page);
  await expect.poll(async () => (await snapshot(page)).sketchRegions).toBe(1);
  await page.getByRole('button', { name: 'Exit sketch' }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const { regions } = await snapshot(page);
  await page.evaluate((names) => window.purrametric?.actions.select([...names]), regions);
  await page.getByRole('button', { name: 'Extrude', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).preview).toBe('shown');
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await settled(page);
  const extruded = await snapshot(page);
  expect(extruded.bodies).toBe(1);
  // The blind length a new extrusion starts with is the height of the box.
  expect(extruded.features.at(-1)?.length).toBe(MODEL_BOX_HEIGHT);

  await sketchOn(page, 'Front');
  await addLine(page, [PATH_X, 0], [PATH_X, PATH_LENGTH]);
  await addLine(page, [PATH_X + RAIL_OFFSET, 0], [PATH_X + RAIL_OFFSET, PATH_LENGTH]);
  await finishSketch(page);

  await sketchOnTop(page);
  await addCircle(page, [PATH_X, 0], RAIL_OFFSET);
  await finishSketch(page);
  await settled(page);
  // Seen from above, the rail and the circle cross at one point of the screen: picks need the isometric view, where the
  // objects of the model lie apart.
  await page.evaluate(() => window.purrametricViewer?.showStandardView('isometric'));
}

/**
 * The name of the curve of the sketches of the view behind the open cage whose middle lies at a point.
 *
 * # Preconditions
 * The page runs a build that exposes the app, and a cage is open; one curve has its middle there.
 */
export async function curveAt(page: Page, middle: Point): Promise<number> {
  const found = await page.evaluate((at) => {
    const sketches = window.purrametric?.store.getState().views.Base.sketches ?? [];
    const near = (a: readonly number[] | null): boolean =>
      a !== null && Math.hypot((a[0] ?? 0) - at[0], (a[1] ?? 0) - at[1], (a[2] ?? 0) - at[2]) < 1e-6;
    return sketches.flatMap((sketch) => sketch.curves.filter((curve) => near(curve.middle))).map((c) => c.entity);
  }, middle);
  const [name] = found;
  if (found.length !== 1 || name === undefined) {
    throw new Error(`one curve of the model has its middle at ${middle.join(', ')}`);
  }
  return name;
}

/**
 * The name of the piece of the circle of the model, which a field that takes pieces picks in its place: the lower end of
 * the rail stands on the circle and cuts it there, so that it is one piece from that place around to it.
 *
 * # Preconditions
 * As of `curveAt`.
 */
export async function circlePiece(page: Page): Promise<number> {
  const circle = await curveAt(page, MODEL.circle);
  const pieces = await page.evaluate((entity) => {
    const sketches = window.purrametric?.store.getState().views.Base.sketches ?? [];
    return sketches.flatMap((sketch) => sketch.pieces.filter((piece) => piece.entity === entity)).map((p) => p.name);
  }, circle);
  const [name] = pieces;
  if (pieces.length !== 1 || name === undefined) {
    throw new Error(`the circle of the model is one piece, not ${pieces.length}`);
  }
  return name;
}

/**
 * Picks the object of the view that is seen at a point of the world, by a click there with the field of a tool active.
 *
 * # Preconditions
 * The camera has come to rest and nothing of the model hides the point.
 */
export async function pickAt(page: Page, point: Point): Promise<void> {
  await clickAt(page, await screenOf(page, point));
}
