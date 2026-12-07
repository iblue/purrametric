// What the end-to-end tests of the SubD mode share: reading the open cage as the store holds it, finding where an element
// of it is seen in the page, selecting and dragging in the 3D view as a hand does, and choosing commands.
import type { Page } from '@playwright/test';

import { expect, snapshot } from './fixtures';

/** How long the page may take to connect to the kernel, in ms: the worker compiles the module first. */
export const CONNECT_TIMEOUT = 30_000;

/** A point in world coordinates, in mm. */
export type Point = readonly [number, number, number];

/** A position in the page, in CSS pixels. */
export interface Screen {
  readonly x: number;
  readonly y: number;
}

/** The length of an arrow of the manipulator on the screen, in CSS pixels (`HANDLE_LENGTH_PX` of the UI). */
const ARROW_PX = 90;

/** Where along the arrow a hand grabs it, as a share of its length: on the shaft, clear of the other handles. */
const GRAB_AT = 0.75;

/** How far a drag moves the pointer along an arrow, in CSS pixels. */
export const DRAG_PX = 45;

/** The steps of a drag of the pointer: enough that each step is a frame the preview follows. */
const DRAG_STEPS = 8;

/** What a test reads of the open cage: plain data, so that it crosses from the page to the test. */
export interface CageState {
  readonly vertices: readonly { readonly number: number; readonly position: Point; readonly flags: number }[];
  readonly edges: readonly {
    readonly number: number;
    readonly vertices: readonly [number, number];
    readonly sharpness: number;
    readonly flags: number;
  }[];
  readonly faces: readonly { readonly number: number; readonly corners: readonly number[] }[];
  /** The surface: the faces of its meshes, and the highest z of every point of them. */
  readonly surface: { readonly meshes: number; readonly top: number | null };
  readonly selection: readonly { readonly kind: string; readonly number: number }[];
  readonly canUndo: boolean;
  readonly canRedo: boolean;
  readonly previewing: boolean;
  readonly tool: string | null;
  readonly error: string | null;
}

/**
 * The open cage as the store holds it.
 *
 * # Preconditions
 * The page runs a development build, which exposes the app, and a cage is open.
 */
export function cage(page: Page): Promise<CageState> {
  return page.evaluate((): CageState => {
    const open = window.purrametric?.store.getState().subd;
    if (!open) {
      throw new Error('a cage is open');
    }
    // The vertices of an edge and the corners of a face are keys of the store; their numbers are what a test names.
    const numberOf = (key: number): number => open.held.cage.vertices.get(key)?.number ?? -1;
    const meshes = [...open.held.surface.values()];
    let top: number | null = null;
    for (const mesh of meshes) {
      for (let z = 2; z < mesh.positions.length; z += 3) {
        top = Math.max(top ?? Number.NEGATIVE_INFINITY, mesh.positions[z] ?? Number.NEGATIVE_INFINITY);
      }
    }
    return {
      vertices: [...open.held.cage.vertices.values()].map(({ number, position, flags }) => ({
        number,
        position: [position[0], position[1], position[2]],
        flags,
      })),
      edges: [...open.held.cage.edges.values()].map(({ number, vertices, sharpness, flags }) => ({
        number,
        vertices: [numberOf(vertices[0]), numberOf(vertices[1])],
        sharpness,
        flags,
      })),
      faces: [...open.held.cage.faces.values()].map(({ number, corners }) => ({
        number,
        corners: corners.map(numberOf),
      })),
      surface: { meshes: meshes.length, top },
      selection: [...open.selection.values()].map(({ kind, number }) => ({ kind, number })),
      canUndo: open.canUndo,
      canRedo: open.canRedo,
      previewing: open.previewing,
      tool: open.tool?.id ?? null,
      error: open.error?.code ?? null,
    };
  });
}

/** The position of a vertex of the open cage by its number. */
export function vertexAt(state: CageState, number: number): Point {
  const found = state.vertices.find((vertex) => vertex.number === number);
  if (!found) {
    throw new Error(`the cage has the vertex ${number}`);
  }
  return found.position;
}

/** The mean of some points. */
export function centreOf(points: readonly Point[]): Point {
  const sum = points.reduce<[number, number, number]>(
    (total, point) => [total[0] + point[0], total[1] + point[1], total[2] + point[2]],
    [0, 0, 0],
  );
  return [sum[0] / points.length, sum[1] / points.length, sum[2] / points.length];
}

/** The centre of a face of the open cage. */
export function faceCentre(state: CageState, face: CageState['faces'][number]): Point {
  return centreOf(face.corners.map((corner) => vertexAt(state, corner)));
}

/** The middle of an edge of the open cage. */
export function edgeMiddle(state: CageState, edge: CageState['edges'][number]): Point {
  return centreOf(edge.vertices.map((vertex) => vertexAt(state, vertex)));
}

/** How far a point may move between two looks and still be at rest, in CSS pixels: below what a pointer can aim at. */
const AT_REST_PX = 0.25;

/** How long the camera may take to come to rest after the view was fitted, in ms, with room on a loaded machine. */
const CAMERA_SETTLES = 5000;

/** The time between two looks at where a point is seen, in ms: a few frames. */
const LOOK_EVERY = 100;

/**
 * Where a point of the model is seen in the page once the camera has come to rest (a fit glides the camera, so the
 * point is seen at the same place in two looks a few frames apart).
 *
 * # Preconditions
 * The page runs a development build with a live viewport; the point lies in front of the camera.
 */
export async function screenOf(page: Page, point: Point): Promise<Screen> {
  const looks: Screen[] = [];
  await expect
    .poll(
      async () => {
        looks.push(await seenAt(page, point));
        const [before, now] = looks.slice(-2);
        return before !== undefined && now !== undefined && Math.hypot(now.x - before.x, now.y - before.y) < AT_REST_PX;
      },
      { timeout: CAMERA_SETTLES, intervals: [LOOK_EVERY] },
    )
    .toBe(true);
  const last = looks.at(-1);
  if (last === undefined) {
    throw new Error('the point was looked at');
  }
  return last;
}

/** Where a point of the model is seen in the page now. */
async function seenAt(page: Page, point: Point): Promise<Screen> {
  const found = await page.evaluate((at) => {
    const viewer = window.purrametricViewer;
    const overlay = document.querySelector('section.viewport canvas.overlay');
    if (!viewer || !(overlay instanceof HTMLCanvasElement)) {
      throw new Error('the live viewport');
    }
    const seen = viewer.project([at[0], at[1], at[2]]);
    const bounds = overlay.getBoundingClientRect();
    return seen && { x: bounds.x + seen.x, y: bounds.y + seen.y };
  }, point);
  if (!found) {
    throw new Error('the point is seen in the view');
  }
  return found;
}

/** Waits until the kernel has answered everything sent so far and the page has drawn it. */
export async function settled(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
  await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))));
}

/** Clicks a command of the command toolbar by its id. */
export async function choose(page: Page, command: string): Promise<void> {
  await page.locator(`.cm-btn[data-command="${command}"]`).click();
}

/** Selects the element seen at a point: a click there, after moving there as a hand would. */
export async function clickAt(page: Page, at: Screen, modifier?: 'Control'): Promise<void> {
  await page.mouse.move(at.x, at.y, { steps: 3 });
  if (modifier) {
    await page.keyboard.down(modifier);
  }
  await page.mouse.down();
  await page.mouse.up();
  if (modifier) {
    await page.keyboard.up(modifier);
  }
  await settled(page);
}

/**
 * Drags the arrow of the manipulator along an axis of the world: it grabs the arrow on its shaft, `GRAB_AT` of its length
 * out from the pivot, and moves the pointer `DRAG_PX` pixels further along it, in steps, then releases. The arrow's
 * direction on the screen is that of one millimetre along the axis from the pivot.
 */
export async function dragArrow(page: Page, pivot: Point, axis: 0 | 1 | 2): Promise<void> {
  const origin = await screenOf(page, pivot);
  const tip = await screenOf(page, [
    pivot[0] + (axis === 0 ? 1 : 0),
    pivot[1] + (axis === 1 ? 1 : 0),
    pivot[2] + (axis === 2 ? 1 : 0),
  ]);
  const length = Math.hypot(tip.x - origin.x, tip.y - origin.y);
  const [ux, uy] = [(tip.x - origin.x) / length, (tip.y - origin.y) / length];
  const grab = { x: origin.x + ux * ARROW_PX * GRAB_AT, y: origin.y + uy * ARROW_PX * GRAB_AT };
  await page.mouse.move(grab.x, grab.y, { steps: 3 });
  await page.mouse.down();
  const steps = Array.from({ length: DRAG_STEPS }, (_, i) => (DRAG_PX * (i + 1)) / DRAG_STEPS);
  // Each move is awaited before the next, as a hand moves in order.
  await steps.reduce(
    (previous, along) => previous.then(() => page.mouse.move(grab.x + ux * along, grab.y + uy * along)),
    Promise.resolve(),
  );
  await page.mouse.up();
  await settled(page);
}

/** Opens the page, waits for the kernel and starts a new part. */
export async function startNewPart(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await expect.poll(async () => (await snapshot(page)).connection, { timeout: CONNECT_TIMEOUT }).toBe('ready');
  page.once('dialog', (dialog) => void dialog.accept());
  await page.getByRole('button', { name: 'New', exact: true }).click();
  await expect.poll(async () => (await snapshot(page)).features).toEqual([]);
}

/** Opens the tab SubD. */
export async function openSubdTab(page: Page): Promise<void> {
  await page.getByRole('tab', { name: 'SubD', exact: true }).click();
}

/** Applies the chosen tool, by the button of its page. */
export async function applyTool(page: Page): Promise<void> {
  await page.getByRole('button', { name: 'Apply', exact: true }).click();
  await settled(page);
}

/**
 * Creates a SubD box: the tool Box of the tab, applied with its defaults, which opens the mode on a new feature. The
 * cage is a box of 20 mm with two faces along each axis: 26 vertices, 48 edges, 24 faces.
 */
export async function createBox(page: Page): Promise<void> {
  await openSubdTab(page);
  await choose(page, 'subd.box');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  await applyTool(page);
  await expect.poll(async () => (await cage(page)).faces.length).toBe(BOX_FACES);
}

/** The faces of the box the tool Box makes: six sides of two by two faces. */
export const BOX_FACES = 24;
