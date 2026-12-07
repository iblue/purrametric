// What the end-to-end tests of the SubD mode share: reading the open cage as the store holds it, finding where an element
// of it is seen in the page, selecting and dragging in the 3D view as a hand does, and choosing commands.
import type { Page } from '@playwright/test';

import { CURVE_SCAN_STEP, expect, pointAtObject, snapshot } from './fixtures';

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
  readonly faces: readonly {
    readonly number: number;
    readonly corners: readonly number[];
    /** 0 for a face of the cage itself, else the image of a symmetry it is. */
    readonly image: number;
  }[];
  /** The surface: its meshes, how many points they have together, and the highest z of every point of them. */
  readonly surface: {
    readonly meshes: number;
    readonly points: number;
    readonly top: number | null;
    /**
     * What the points of the meshes add up to, as text: the sum of their coordinates and the sum of the squares of their
     * coordinates. It changes when points of the surface move, also where they move through the origin.
     */
    readonly signature: string;
  };
  readonly selection: readonly { readonly kind: string; readonly number: number }[];
  readonly canUndo: boolean;
  readonly canRedo: boolean;
  readonly previewing: boolean;
  readonly tool: string | null;
  /** The code of why the cage cannot be converted into a surface, or none. */
  readonly error: string | null;
  /** The code of why the last request on the cage failed, or none. */
  readonly refusal: string | null;
  /** The display of the cage and its surface. */
  readonly display: string;
  /** The kinds of elements a click selects. */
  readonly kinds: { readonly vertices: boolean; readonly edges: boolean; readonly faces: boolean };
  /** What the last view counted of the cage (the findings of the page). */
  readonly findings: {
    readonly irregularVertices: number;
    readonly nonQuadFaces: number;
    readonly boundaryLoops: number;
    readonly automaticCorners: number;
    readonly cornerFrames: number;
    readonly refused: boolean;
  };
  /** The matches the feature keeps: the numbers of the vertices of each chain, its continuity and its target. */
  readonly matches: readonly {
    readonly chain: readonly number[];
    readonly continuity: string;
    readonly target: readonly number[];
  }[];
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
    let points = 0;
    let sum = 0;
    let squares = 0;
    for (const mesh of meshes) {
      points += mesh.positions.length / 3;
      for (const coordinate of mesh.positions) {
        sum += coordinate;
        squares += coordinate * coordinate;
      }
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
      faces: [...open.held.cage.faces.values()].map(({ number, corners, image }) => ({
        number,
        corners: corners.map(numberOf),
        image,
      })),
      surface: { meshes: meshes.length, points, top, signature: `${sum} ${squares}` },
      selection: [...open.selection.values()].map(({ kind, number }) => ({ kind, number })),
      canUndo: open.canUndo,
      canRedo: open.canRedo,
      previewing: open.previewing,
      tool: open.tool?.id ?? null,
      error: open.error?.code ?? null,
      refusal: open.refusal?.code ?? null,
      display: open.display,
      kinds: { ...open.kinds },
      findings: {
        irregularVertices: open.findings.irregularVertices,
        nonQuadFaces: open.findings.nonQuadFaces,
        boundaryLoops: open.findings.boundaryLoops,
        automaticCorners: open.findings.automaticCorners,
        cornerFrames: open.findings.cornerFrames,
        refused: open.findings.refused,
      },
      matches: open.matches.map(({ chain, continuity, target }) => ({
        chain: [...chain],
        continuity,
        target: [...target],
      })),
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

/**
 * Where several points of the model are seen in the page, once the camera has come to rest.
 *
 * # Preconditions
 * The page runs a development build with a live viewport; the points lie in front of the camera.
 */
export async function screensOf(page: Page, points: readonly Point[]): Promise<readonly Screen[]> {
  const [first] = points;
  if (first === undefined) {
    return [];
  }
  await screenOf(page, first);
  return Promise.all(points.map((point) => seenAt(page, point)));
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
 * Drags the arrow of the manipulator that points along `direction` (a vector of the world, from the pivot): it grabs the
 * arrow on its shaft, `GRAB_AT` of its length out from the pivot, and moves the pointer `DRAG_PX` pixels further along
 * it, in steps, then releases. The arrow's direction on the screen is that of one millimetre along `direction` from the
 * pivot.
 */
export async function dragArrowAlong(page: Page, pivot: Point, direction: Point): Promise<void> {
  const base = await screenOf(page, pivot);
  const tip = await screenOf(page, [pivot[0] + direction[0], pivot[1] + direction[1], pivot[2] + direction[2]]);
  const length = Math.hypot(tip.x - base.x, tip.y - base.y);
  const [ux, uy] = [(tip.x - base.x) / length, (tip.y - base.y) / length];
  const grab = { x: base.x + ux * ARROW_PX * GRAB_AT, y: base.y + uy * ARROW_PX * GRAB_AT };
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

/** Drags the arrow of the manipulator along an axis of the world (see `dragArrowAlong`). */
export function dragArrow(page: Page, pivot: Point, axis: 0 | 1 | 2): Promise<void> {
  return dragArrowAlong(page, pivot, [axis === 0 ? 1 : 0, axis === 1 ? 1 : 0, axis === 2 ? 1 : 0]);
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

/** Finishes the open sketch by the button of its page and waits until the part is back in the model. */
export async function finishSketch(page: Page): Promise<void> {
  await page.locator('.pm-ok').click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
}

/**
 * Adds an arc to the open sketch as one batch: its centre, its start, a point on it and its end, in the plane of the
 * sketch. The points must lie on one circle round the centre.
 */
export async function addArc(
  page: Page,
  centre: readonly [number, number],
  start: readonly [number, number],
  mid: readonly [number, number],
  end: readonly [number, number],
): Promise<void> {
  await page.evaluate(
    async (points) => {
      await window.purrametric?.actions.editSketch([
        ...points.map(([x, y]) => ({ type: 'addPoint' as const, position: [x, y, 0] as [number, number, number] })),
        {
          type: 'addEntity',
          geometry: {
            type: 'arc',
            center: { type: 'created', op: 0, index: 0 },
            start: { type: 'created', op: 1, index: 0 },
            mid: { type: 'created', op: 2, index: 0 },
            end: { type: 'created', op: 3, index: 0 },
          },
          construction: false,
        },
      ]);
    },
    [centre, start, mid, end] as const,
  );
}

/** The curves of the sketches of the view behind the open cage, by the names of their entities. */
export function sketchCurves(page: Page): Promise<readonly number[]> {
  return page.evaluate(
    () => window.purrametric?.store.getState().views.Base.sketches.flatMap((s) => s.curves.map((c) => c.entity)) ?? [],
  );
}

/**
 * Picks the curve of the model named `name` into the active field of the tool, by a click where the pointer hovers it.
 *
 * # Preconditions
 * The tool has a field that takes curves and it is active, so that the view lets the pointer hover curves.
 */
export async function pickCurve(page: Page, name: number): Promise<void> {
  const at = await pointAtObject(page, name, CURVE_SCAN_STEP);
  await page.mouse.click(at.x, at.y);
  await settled(page);
}

/** The values of the tool of the open cage, as the store holds them. */
export function toolValues(page: Page): Promise<Readonly<Record<string, unknown>>> {
  return page.evaluate(() => ({ ...window.purrametric?.store.getState().subd?.tool?.values }));
}

/** The largest deviation the last edit or preview of the open cage measured, or none. */
export function deviation(page: Page): Promise<number | null> {
  return page.evaluate(() => window.purrametric?.store.getState().subd?.deviation ?? null);
}

/** The kinds of elements of a cage. */
export type ElementKind = 'vertex' | 'edge' | 'face';

/** An element of the open cage, named as the kernel names it (the cage itself, not an image of a symmetry). */
export interface Element {
  readonly kind: ElementKind;
  readonly number: number;
}

/** How far a point may lie from where a vertex stands and still be that vertex, in mm: far below any cage's spacing. */
const SAME_PLACE = 1e-6;

/** The distance between two points. */
export function distance(a: Point, b: Point): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/** The vertex of the cage that stands at a point. */
export function vertexAtPoint(state: CageState, point: Point): Element {
  const found = state.vertices.find((vertex) => distance(vertex.position, point) < SAME_PLACE);
  if (!found) {
    throw new Error(`the cage has a vertex at ${point.join(', ')}`);
  }
  return { kind: 'vertex', number: found.number };
}

/** The edge of the cage between the vertices that stand at two points. */
export function edgeBetweenPoints(state: CageState, a: Point, b: Point): Element {
  const ends = [vertexAtPoint(state, a).number, vertexAtPoint(state, b).number].toSorted((x, y) => x - y);
  const found = state.edges.find((edge) => {
    const [first, second] = edge.vertices.toSorted((x, y) => x - y);
    return first === ends[0] && second === ends[1];
  });
  if (!found) {
    throw new Error(`the cage has an edge from ${a.join(', ')} to ${b.join(', ')}`);
  }
  return { kind: 'edge', number: found.number };
}

/** The face of the cage whose centre lies at a point. */
export function faceAtCentre(state: CageState, centre: Point): Element {
  const found = state.faces.find((face) => distance(faceCentre(state, face), centre) < SAME_PLACE);
  if (!found) {
    throw new Error(`the cage has a face centred at ${centre.join(', ')}`);
  }
  return { kind: 'face', number: found.number };
}

/** Where the vertex of a cage stands. */
export function positionOf(state: CageState, vertex: Element): Point {
  return vertexAt(state, vertex.number);
}

/** Where the vertex that stood at a point of the cage before a step stands in the cage after it. */
export function movedTo(before: CageState, after: CageState, point: Point): Point {
  return positionOf(after, vertexAtPoint(before, point));
}

/** How many vertices, edges and faces the cage has, or how many of each are selected. */
export interface Sizes {
  readonly vertices: number;
  readonly edges: number;
  readonly faces: number;
}

/** The sizes of the cage. */
export function sizes(state: CageState): Sizes {
  return { vertices: state.vertices.length, edges: state.edges.length, faces: state.faces.length };
}

/** What a step changed in the sizes of the cage. */
export function changeOf(before: CageState, after: CageState): Sizes {
  const [then, now] = [sizes(before), sizes(after)];
  return {
    vertices: now.vertices - then.vertices,
    edges: now.edges - then.edges,
    faces: now.faces - then.faces,
  };
}

/**
 * What the cage is, independent of how its elements are numbered and in which order they are held: the sorted places and
 * flags of its vertices, the places of the ends, the sharpness and the flags of its edges, and the places of the corners
 * of its faces. Two cages with the same text are the same shape with the same tags.
 */
export function fingerprint(state: CageState): string {
  const place = (number: number): string => vertexAt(state, number).join(',');
  const vertices = state.vertices.map((vertex) => `${vertex.position.join(',')}:${vertex.flags}`).toSorted();
  const edges = state.edges
    .map((edge) => `${edge.vertices.map(place).toSorted().join('|')}:${edge.sharpness}:${edge.flags}`)
    .toSorted();
  const faces = state.faces.map((face) => `${face.image}:${face.corners.map(place).toSorted().join('|')}`).toSorted();
  return JSON.stringify({ vertices, edges, faces });
}

/** The Euler characteristic of the cage: 2 for each closed component of genus 0, 0 for a torus, 1 for a disc. */
export function euler(state: CageState): number {
  return state.vertices.length - state.edges.length + state.faces.length;
}

/** Selects elements of the open cage as a click does: the store's selection is replaced and the kernel is asked. */
export async function selectElements(page: Page, elements: readonly Element[]): Promise<void> {
  await page.evaluate((picked) => {
    window.purrametric?.actions.setSubdSelection(picked.map(({ kind, number }) => ({ kind, number, image: 0 })));
  }, elements);
  await settled(page);
}

/** The numbers of the selected elements of one kind, in the order they were selected. */
export function selectedOf(state: CageState, kind: ElementKind): readonly number[] {
  return state.selection.filter((element) => element.kind === kind).map((element) => element.number);
}

/** How many elements of each kind are selected. */
export function selectedSizes(state: CageState): Sizes {
  return {
    vertices: selectedOf(state, 'vertex').length,
    edges: selectedOf(state, 'edge').length,
    faces: selectedOf(state, 'face').length,
  };
}

/**
 * Chooses a tool by its command, as a click on its button does, and waits for the kernel.
 *
 * # Preconditions
 * The tool is enabled for what is selected (or the cage is not open yet and the tool creates).
 */
export async function chooseTool(page: Page, id: string): Promise<void> {
  await choose(page, `subd.${id}`);
  await settled(page);
}

/** Types the value of a field of the page of the tool that is a length, an angle, a ratio or a factor. */
export async function typeValue(page: Page, label: string, text: string): Promise<void> {
  const field = page.getByRole('textbox', { name: label, exact: true });
  await field.fill(text);
  await field.blur();
  await settled(page);
}

/** Sets a field of the page of the tool that is a count (a slider). */
export async function setCount(page: Page, label: string, count: number): Promise<void> {
  await page.getByRole('slider', { name: label, exact: true }).fill(String(count));
  await settled(page);
}

/** Chooses an option of a choice of the page of the tool by the text of its label. */
export async function chooseOption(page: Page, label: string, option: string): Promise<void> {
  await page.getByRole('combobox', { name: label, exact: true }).selectOption({ label: option });
  await settled(page);
}

/** Switches a flag of the page of the tool. */
export async function setFlag(page: Page, label: string, on: boolean): Promise<void> {
  await page.getByRole('checkbox', { name: label, exact: true }).setChecked(on);
  await settled(page);
}

/** Presses the shortcut of Undo as a hand does and waits for the kernel. */
export async function undo(page: Page): Promise<void> {
  await page.keyboard.press('Control+z');
  await settled(page);
}

/** Presses the shortcut of Redo as a hand does and waits for the kernel. */
export async function redo(page: Page): Promise<void> {
  await page.keyboard.press('Control+y');
  await settled(page);
}
