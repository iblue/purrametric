// Every command of the tab SubD, driven through the UI against the real kernel, once in each kernel of the projects: the
// tools that make a cage, those that edit its topology and its shape, the tags, the symmetries, the selection, the
// display, Check, the export and import of meshes, the matches the feature keeps, undo and redo, Finish and opening
// again. Every step is checked against what the kernel reported: the counts of the elements the view holds, the
// selection, the findings, the surface, a Body in the tree, the deviation of a match, and the text of a refusal.
//
// A test builds what it needs (a box, a part with sketches and a body) and shares nothing with another. Tools that need
// a selection get it as the store's selection, which is what a click on the element makes (the clicks themselves are
// tested for the kinds of elements in the test of the selection, and for the manipulator in the other SubD specs); tools
// that take objects of the model pick them by a click in the view where they are seen.
//
// The table lists every command of the tab and the test, by the key in brackets at the start of its title, that covers
// it. The unit test `every-tool-table.test.ts` of the UI reads this table and fails when a command of the tab is
// missing from it or names a key no test has.
//
// COVERAGE-TABLE-BEGIN
// | command | test |
// |---|---|
// | subd.box | primitives |
// | subd.plane | primitives |
// | subd.disc | primitives |
// | subd.cylinder | primitives |
// | subd.cone | primitives |
// | subd.sphere | primitives |
// | subd.quadball | primitives |
// | subd.torus | primitives |
// | subd.face | face |
// | subd.importMesh | import-mesh |
// | subd.extrudeCurves | curves |
// | subd.revolve | curves |
// | subd.pipe | curves |
// | subd.loft | curves |
// | subd.fromFaces | curves |
// | subd.sweep | sweep |
// | subd.extrude | edit-topology |
// | subd.inset | edit-topology |
// | subd.insertLoop | edit-topology |
// | subd.offsetEdges | edit-topology |
// | subd.insertPoint | edit-topology |
// | subd.slice | edit-topology |
// | subd.subdivide | edit-topology |
// | subd.bevel | edit-topology |
// | subd.apply | edit-topology |
// | subd.endTool | edit-topology |
// | subd.fillHole | edit-join |
// | subd.weld | edit-join |
// | subd.weldByDistance | edit-join |
// | subd.bridge | edit-join-components |
// | subd.stitch | edit-join-components |
// | subd.unweld | edit-unweld |
// | subd.delete | edit-remove |
// | subd.dissolve | edit-remove |
// | subd.collapse | edit-remove |
// | subd.spinEdge | edit-remove |
// | subd.duplicate | edit-remove |
// | subd.detach | edit-remove |
// | subd.thicken | edit-remove |
// | subd.flip | edit-remove |
// | subd.transform | edit-transform |
// | subd.slide | edit-shape |
// | subd.smooth | edit-shape |
// | subd.flatten | edit-shape |
// | subd.setPosition | edit-shape |
// | subd.mirror | edit-shape |
// | subd.interpolate | edit-shape |
// | subd.straighten | edit-straighten |
// | subd.circularize | edit-loops |
// | subd.pull | pull |
// | subd.match | match |
// | subd.crease | tags |
// | subd.uncrease | tags |
// | subd.sharpness | tags |
// | subd.freeze | tags |
// | subd.unfreeze | tags |
// | subd.mirrorSymmetry | symmetry |
// | subd.radialSymmetry | symmetry |
// | subd.clearSymmetry | symmetry |
// | subd.kindVertices | select-pick |
// | subd.kindEdges | select-pick |
// | subd.kindFaces | select-pick |
// | subd.loop | select-queries |
// | subd.ring | select-queries |
// | subd.faceLoop | select-queries |
// | subd.grow | select-queries |
// | subd.shrink | select-queries |
// | subd.between | select-queries |
// | subd.linked | select-queries |
// | subd.selectAll | select-queries |
// | subd.invert | select-queries |
// | subd.similarCreased | select-similar |
// | subd.similarSemiSharp | select-similar |
// | subd.similarBoundary | select-similar |
// | subd.similarIrregular | select-similar |
// | subd.similarNonQuad | select-similar |
// | subd.displayBox | display-check |
// | subd.displayBoth | display-check |
// | subd.displaySmooth | display-check |
// | subd.check | display-check |
// | subd.exportCage | export-mesh |
// | subd.exportSurface | export-mesh |
// | editSubd | history |
// | finishSubd | history |
// | cancelSubd | history |
// COVERAGE-TABLE-END
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';

import { appUrl, expect, isEnabled, snapshot, test, settled } from './fixtures';
import {
  buildModel,
  curveAt,
  MARK_ABOVE_END,
  MODEL,
  MODEL_BOX_HALF,
  MODEL_BOX_HEIGHT,
  PATH_LENGTH,
  pickAt,
} from './subd-model';
import {
  applyTool,
  BOX_FACES,
  cage,
  changeOf,
  choose,
  chooseOption,
  chooseTool,
  clickAt,
  createBox,
  deviation,
  distance,
  edgeBetweenPoints,
  euler,
  faceAtCentre,
  fingerprint,
  movedTo,
  openSection,
  openSubdTab,
  positionOf,
  redo,
  screenOf,
  screensOf,
  selectedSizes,
  selectElements,
  setCount,
  setFlag,
  sizes,
  startNewPart,
  toolValues,
  typeValue,
  undo,
  vertexAtPoint,
  type CageState,
  type Element,
  type Point,
  type Sizes,
} from './subd';

/** How long a test that applies many tools may take, in ms: each step is a request to the kernel and a redraw. */
const LONG_TEST = 120_000;

/**
 * How far a computed position may lie from the one the rule gives, in mm: the kernel sends coordinates as single
 * precision numbers, whose rounding at the 100 mm of the cages here is below 10⁻⁵.
 */
const CLOSE = 1e-5;

/** The digits after the decimal point that a coordinate sent by the kernel is exact to, for `toBeCloseTo`. */
const DIGITS = 4;

/** The element kinds of a count of elements: none selected. */
const NOTHING: Sizes = { vertices: 0, edges: 0, faces: 0 };

/** Opens a new part with the box of the tool Box as its cage, and reads the cage. */
async function startBox(page: Page, kernel: 'wasm' | 'http'): Promise<CageState> {
  await startNewPart(page, appUrl(kernel));
  await createBox(page);
  return cage(page);
}

/** Ends the chosen tool, if one is chosen, by the button of its page: its preview goes. */
async function endTool(page: Page): Promise<void> {
  if ((await cage(page)).tool !== null) {
    await page.getByRole('button', { name: 'End tool', exact: true }).click();
    await settled(page);
  }
}

/** What using a tool showed: the cage before, with the tool chosen (its preview), and after it was applied. */
interface Used {
  readonly before: CageState;
  readonly chosen: CageState;
  readonly after: CageState;
}

/**
 * Uses a tool as a hand does: selects the elements, chooses the tool by its command, fills its page and applies it. A tool
 * without a page runs when it is chosen.
 */
async function runTool(page: Page, id: string, picked: readonly Element[], fill?: () => Promise<void>): Promise<Used> {
  await endTool(page);
  const before = await cage(page);
  await selectElements(page, picked);
  await chooseTool(page, id);
  await fill?.();
  const chosen = await cage(page);
  if (chosen.tool !== null) {
    await applyTool(page);
  }
  return { before, chosen, after: await cage(page) };
}

/** Ends the tool and takes the last step back with the shortcut: the cage is the shape it was. */
async function expectUndoRestores(page: Page, before: CageState, what: string): Promise<void> {
  await endTool(page);
  await undo(page);
  expect(fingerprint(await cage(page)), `${what} is taken back by one undo`).toBe(fingerprint(before));
}

/** A step of a table of tools applied to one cage, each taken back before the next. */
interface Case {
  readonly tool: string;
  readonly pick: (state: CageState) => readonly Element[];
  readonly fill?: (page: Page) => Promise<void>;
  /** What the tool changes in the counts of the cage. */
  readonly change: Sizes;
  /** What the tool changes in the Euler characteristic of the cage. */
  readonly euler?: number;
  /** What it leaves selected. */
  readonly selects: Sizes;
  /** Whether the page of the tool shows the result before it is applied. */
  readonly previews: boolean;
  /** Whether the surface is the same after it (the tool changes only the orientation or the tags it shows otherwise). */
  readonly keepsSurface?: true;
  /** What else is true of the cage after it, from the cage before. */
  readonly check?: (before: CageState, after: CageState) => void;
}

/**
 * Applies every case to the cage in turn, taking each back by one undo before the next: the tool changes the counts of
 * the cage as the rule says, keeps the cage convertible, leaves the elements it names selected and shows its preview
 * before it is applied.
 */
async function runCases(page: Page, cases: readonly Case[]): Promise<void> {
  for (const step of cases) {
    // One after the other: each step starts from the cage the one before left.
    // oxlint-disable-next-line no-await-in-loop
    const picked = step.pick(await cage(page));
    // oxlint-disable-next-line no-await-in-loop
    const { before, chosen, after } = await runTool(
      page,
      step.tool,
      picked,
      step.fill && (() => step.fill?.(page) ?? Promise.resolve()),
    );
    expect(changeOf(before, after), `${step.tool} changes the counts`).toEqual(step.change);
    expect(euler(after) - euler(before), `${step.tool} changes the Euler characteristic`).toBe(step.euler ?? 0);
    expect(selectedSizes(after), `${step.tool} leaves its elements selected`).toEqual(step.selects);
    expect(after.refusal, `${step.tool} is not refused`).toBeNull();
    expect(after.error, `${step.tool} leaves a cage that converts`).toBeNull();
    expect(after.canUndo).toBe(true);
    if (step.keepsSurface === undefined) {
      expect(after.surface.signature, `${step.tool} changes the surface`).not.toBe(before.surface.signature);
    }
    if (step.previews) {
      expect(chosen.previewing, `${step.tool} previews`).toBe(true);
      expect(sizes(chosen), `${step.tool} previews what it makes`).toEqual(sizes(after));
    }
    step.check?.(before, after);
    // oxlint-disable-next-line no-await-in-loop
    await expectUndoRestores(page, before, step.tool);
  }
}

/** Whether the cage has a vertex at a point. */
function hasVertexAt(state: CageState, point: Point): boolean {
  return state.vertices.some((vertex) => distance(vertex.position, point) < CLOSE);
}

/** The vertices of a cage at a height, in mm. */
function verticesAtHeight(state: CageState, height: number): readonly Point[] {
  return state.vertices
    .filter((vertex) => Math.abs(vertex.position[2] - height) < CLOSE)
    .map((vertex) => vertex.position);
}

/** The primitives that add a component to an open cage, each with what it adds. */
const PRIMITIVES: readonly {
  readonly tool: string;
  /** The number of faces around the axis it is given, or the default of the tool. */
  readonly around?: number;
  /** The number of rings it is given, or the default of the tool. */
  readonly rings?: number;
  readonly adds: Sizes;
  readonly euler: number;
  /** The way the faces it adds face, if they all face one way: no face of the cage may turn over against it. */
  readonly facing?: Point;
}[] = [
  { tool: 'plane', adds: { vertices: 9, edges: 12, faces: 4 }, euler: 1 },
  { tool: 'disc', adds: { vertices: 57, edges: 104, faces: 48 }, euler: 1 },
  { tool: 'cylinder', adds: { vertices: 130, edges: 256, faces: 128 }, euler: 2 },
  { tool: 'cone', adds: { vertices: 74, edges: 152, faces: 80 }, euler: 2 },
  { tool: 'sphere', adds: { vertices: 114, edges: 240, faces: 128 }, euler: 2 },
  { tool: 'quadball', adds: { vertices: 56, edges: 108, faces: 54 }, euler: 2 },
  { tool: 'torus', adds: { vertices: 128, edges: 256, faces: 128 }, euler: 0 },
  // An odd number of faces around: a cylinder of 7 with both ends capped is the tube of 7 × 2 and, at each end, a grid of
  // 1 × 2 faces with two rings of 7 (one triangle among the faces of the first ring).
  { tool: 'cylinder', around: 7, adds: { vertices: 47, edges: 91, faces: 46 }, euler: 2 },
  // A disc of 5 faces around with 2 rings: a grid of 1 × 1 face, one triangle among the faces of the first ring, 14
  // vertices. Its cage once folded over its grid, which the surface did not show: every face of the cage faces along z.
  { tool: 'disc', around: 5, rings: 2, adds: { vertices: 14, edges: 24, faces: 11 }, euler: 1, facing: [0, 0, 1] },
];

/**
 * The faces of `after` that are not faces of `before`, which turn over against a direction: a face whose normal (the
 * area vector of its corners) is not on the side of the direction, or a corner of it that turns the other way than the
 * face. The positions are those the view holds, single precision numbers, so a turn is told from none by the rounding of
 * a coordinate times the lengths of its two sides.
 */
function facesTurnedOver(before: CageState, after: CageState, facing: Point): readonly number[] {
  const known = new Set(before.faces.map((face) => face.number));
  const positions = new Map(after.vertices.map((vertex) => [vertex.number, vertex.position]));
  const at = (number: number): Point => {
    const position = positions.get(number);
    if (position === undefined) {
      throw new Error(`vertex ${number} is in the cage`);
    }
    return position;
  };
  const turned: number[] = [];
  for (const face of after.faces) {
    if (known.has(face.number)) {
      continue;
    }
    const corners = face.corners.map(at);
    // The area vector of the polygon: half the sum of the cross products of consecutive corners.
    let [x, y, z] = [0, 0, 0];
    corners.forEach((corner, k) => {
      const next = corners[(k + 1) % corners.length] ?? corner;
      x += corner[1] * next[2] - corner[2] * next[1];
      y += corner[2] * next[0] - corner[0] * next[2];
      z += corner[0] * next[1] - corner[1] * next[0];
    });
    const along = (x * facing[0] + y * facing[1] + z * facing[2]) / 2;
    let perimeter = 0;
    let straightest = Number.POSITIVE_INFINITY;
    corners.forEach((corner, k) => {
      const [previous, next] = [
        corners[(k + corners.length - 1) % corners.length] ?? corner,
        corners[(k + 1) % corners.length] ?? corner,
      ];
      const [a, b]: [Point, Point] = [
        [corner[0] - previous[0], corner[1] - previous[1], corner[2] - previous[2]],
        [next[0] - corner[0], next[1] - corner[1], next[2] - corner[2]],
      ];
      const turn =
        (a[1] * b[2] - a[2] * b[1]) * facing[0] +
        (a[2] * b[0] - a[0] * b[2]) * facing[1] +
        (a[0] * b[1] - a[1] * b[0]) * facing[2];
      const sides = Math.hypot(...a) + Math.hypot(...b);
      perimeter += Math.hypot(...b);
      straightest = Math.min(straightest, turn / (CLOSE * sides));
    });
    if (along <= CLOSE * perimeter || straightest <= 1) {
      turned.push(face.number);
    }
  }
  return turned;
}

/**
 * The faces of `state` that belong to a round end of a pipe and turn over: the faces whose middle lies beyond one end of
 * the path along z (below `low` or above `high`) and whose normal (the area vector of their corners) is not on the side of
 * the direction from the centre of the ball of the end, `centres[0]` below and `centres[1]` above. The positions are those
 * the view holds, single precision numbers, so a turn is told from none by the rounding of a coordinate times the length
 * of the perimeter.
 */
function endFacesTurnedOver(
  state: CageState,
  low: number,
  high: number,
  centres: readonly [Point, Point],
): readonly number[] {
  const positions = new Map(state.vertices.map((vertex) => [vertex.number, vertex.position]));
  const turned: number[] = [];
  let checked = 0;
  for (const face of state.faces) {
    const corners = face.corners.map((number) => positions.get(number) ?? [0, 0, 0]);
    const middle: Point = [
      corners.reduce((sum, corner) => sum + corner[0], 0) / corners.length,
      corners.reduce((sum, corner) => sum + corner[1], 0) / corners.length,
      corners.reduce((sum, corner) => sum + corner[2], 0) / corners.length,
    ];
    const centre = middle[2] < low ? centres[0] : middle[2] > high ? centres[1] : null;
    if (centre === null) {
      continue;
    }
    checked += 1;
    const away: Point = [middle[0] - centre[0], middle[1] - centre[1], middle[2] - centre[2]];
    let [x, y, z, perimeter] = [0, 0, 0, 0];
    corners.forEach((corner, k) => {
      const next = corners[(k + 1) % corners.length] ?? corner;
      x += corner[1] * next[2] - corner[2] * next[1];
      y += corner[2] * next[0] - corner[0] * next[2];
      z += corner[0] * next[1] - corner[1] * next[0];
      perimeter += Math.hypot(next[0] - corner[0], next[1] - corner[1], next[2] - corner[2]);
    });
    const along = (x * away[0] + y * away[1] + z * away[2]) / (2 * Math.hypot(...away));
    if (along <= CLOSE * perimeter) {
      turned.push(face.number);
    }
  }
  expect(checked, 'the faces of the round ends are checked').toBeGreaterThan(0);
  return turned;
}

test('[primitives] a box made from the tab opens the mode, and each primitive adds its component to the cage', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startNewPart(page, appUrl(kernel));
  await createBox(page);
  const box = await cage(page);
  expect(sizes(box)).toEqual({ vertices: 26, edges: 48, faces: BOX_FACES });
  expect(euler(box)).toBe(2);
  expect((await snapshot(page)).features.map((feature) => feature.type)).toEqual(['subd']);
  for (const primitive of PRIMITIVES) {
    const name = `${primitive.tool}${primitive.around === undefined ? '' : ` with ${primitive.around} faces around`}${
      primitive.rings === undefined ? '' : ` and ${primitive.rings} rings`
    }`;
    const { around, rings } = primitive;
    const fill =
      around === undefined && rings === undefined
        ? undefined
        : async (): Promise<void> => {
            if (around !== undefined) {
              await setCount(page, 'Faces around', around);
            }
            if (rings !== undefined) {
              await setCount(page, 'Rings', rings);
            }
          };
    // One after the other: each is added to the box and taken back before the next.
    // oxlint-disable-next-line no-await-in-loop
    const { before, chosen, after } = await runTool(page, primitive.tool, [], fill);
    expect(chosen.previewing, `${name} previews`).toBe(true);
    expect(changeOf(before, after), `${name} adds its grid`).toEqual(primitive.adds);
    expect(euler(after) - euler(before), `${name} adds a component of its kind`).toBe(primitive.euler);
    expect(after.refusal, `${name} is not refused`).toBeNull();
    expect(after.error).toBeNull();
    expect(after.surface.signature).not.toBe(before.surface.signature);
    if (primitive.facing !== undefined) {
      expect(facesTurnedOver(before, after, primitive.facing), `${name}: the faces of its cage that turn over`).toEqual(
        [],
      );
    }
    // A creating tool is done when it is applied: the next click selects.
    expect(after.tool).toBeNull();
    // oxlint-disable-next-line no-await-in-loop
    await undo(page);
    // oxlint-disable-next-line no-await-in-loop
    expect(fingerprint(await cage(page)), `${name} is taken back by one undo`).toBe(fingerprint(box));
  }
});

/** The vertices with these numbers as elements, in this order. */
function asVertices(numbers: readonly number[]): readonly Element[] {
  return numbers.map((number) => ({ kind: 'vertex', number }));
}

test('[face] a face is deleted and made again through its corners, and refused against the orientation of its neighbours', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  const top = faceAtCentre(box, [5, 5, 20]);
  const corners = box.faces.find((face) => face.number === top.number)?.corners ?? [];
  expect(corners).toHaveLength(4);
  // Delete takes the face out and leaves a hole.
  const deleted = await runTool(page, 'delete', [top]);
  expect(changeOf(deleted.before, deleted.after)).toEqual({ vertices: 0, edges: 0, faces: -1 });
  expect(euler(deleted.after)).toBe(1);
  expect(deleted.after.findings.boundaryLoops).toBe(1);
  // The corners in the opposite order would make the new face run the way its neighbours do: refused, with its text.
  const refused = await runTool(page, 'face', asVertices(corners.toReversed()));
  expect(refused.after.refusal).toBe('Cage.Orientation');
  expect(sizes(refused.after)).toEqual(sizes(deleted.after));
  await expect(page.getByRole('alert')).toContainText('the same direction');
  // In the order of the old face the hole is closed: the cage is the box again.
  const closed = await runTool(page, 'face', asVertices(corners));
  expect(closed.after.refusal).toBeNull();
  expect(sizes(closed.after)).toEqual(sizes(box));
  expect(closed.after.findings.boundaryLoops).toBe(0);
  expect(fingerprint(closed.after)).toBe(fingerprint(box));
  // The new face is selected by the next click like any other; with fewer than three vertices the tool is not enabled.
  await selectElements(page, [vertexAtPoint(closed.after, [0, 0, 0])]);
  await expect.poll(() => isEnabled(page, 'subd.face')).toBe(false);
});

/** A cube of 10 mm as an OBJ file whose faces share no vertex index. */
const CUBE_FILE = new URL('files/cube-unwelded.obj', import.meta.url);

/** Chooses the file the page of Import Mesh reads, as the file dialog of the browser does. */
async function chooseFile(page: Page, name: string, content: Buffer): Promise<void> {
  const chooser = page.waitForEvent('filechooser');
  await page.getByRole('button', { name: 'Choose file…', exact: true }).click();
  await (await chooser).setFiles({ name, mimeType: 'text/plain', buffer: content });
  await expect(page.getByText('File read', { exact: true }).or(page.getByText(name, { exact: true }))).toBeVisible();
}

/** The bit of the flags of an edge that tells it is a crease (see `edge_flags` of the protocol). */
const CREASE = 1;

test('[import-mesh] the faces of an OBJ file become a cage, creased where the file does not weld them, and a bad file is refused', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  const cube = await readFile(CUBE_FILE);
  // As the file has it: six faces of their own, 24 vertices, no crease.
  await chooseTool(page, 'importMesh');
  await chooseFile(page, 'cube.obj', cube);
  await applyTool(page);
  const apart = await cage(page);
  expect(sizes(apart)).toEqual({ vertices: 24, edges: 24, faces: 6 });
  expect(euler(apart)).toBe(6);
  expect(apart.findings.boundaryLoops).toBe(6);
  expect(apart.error).toBeNull();
  expect(apart.surface.points).toBeGreaterThan(0);
  // With the option the vertices at one place are welded and every edge whose faces share no index in the file is a crease:
  // the cube of eight vertices, twelve edges and six faces, all its edges sharp.
  await undo(page);
  expect(sizes(await cage(page))).toEqual(NOTHING);
  await chooseTool(page, 'importMesh');
  await chooseFile(page, 'cube.obj', cube);
  await setFlag(page, 'Unwelded edges become creases', true);
  await applyTool(page);
  const cube8 = await cage(page);
  expect(sizes(cube8)).toEqual({ vertices: 8, edges: 12, faces: 6 });
  expect(euler(cube8)).toBe(2);
  expect(cube8.findings.boundaryLoops).toBe(0);
  expect(cube8.edges.filter((edge) => (edge.flags & CREASE) === CREASE)).toHaveLength(12);
  // A face that names a vertex the file does not have is refused with the line.
  await undo(page);
  await chooseTool(page, 'importMesh');
  await chooseFile(page, 'bad.obj', Buffer.from('v 0 0 0\nv 1 0 0\nv 1 1 0\nf 1 2 9\n'));
  await applyTool(page);
  const refused = await cage(page);
  expect(refused.refusal).toBe('Obj.IndexOutOfRange');
  expect(sizes(refused)).toEqual(NOTHING);
  await expect(page.getByRole('alert')).toContainText('Line 4 names the vertex 9');
});

/** The cases of the tools that add or move elements of a box, from the top face, a vertical edge and a corner edge. */
const EDIT_CASES: readonly Case[] = [
  {
    tool: 'extrude',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: { vertices: 4, edges: 8, faces: 4 },
    selects: { ...NOTHING, faces: 1 },
    previews: true,
    check: (before, after) => expect(after.surface.top ?? 0).toBeGreaterThan((before.surface.top ?? 0) + 1),
  },
  {
    tool: 'inset',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    fill: (page) => typeValue(page, 'Distance', '2'),
    change: { vertices: 4, edges: 8, faces: 4 },
    selects: { ...NOTHING, faces: 1 },
    previews: true,
    check: (_before, after) => {
      // The ring reaches two millimetres into the face: the face that is left stands on the inner square.
      for (const corner of [
        [2, 2, 20],
        [8, 2, 20],
        [8, 8, 20],
        [2, 8, 20],
      ] as const) {
        expect(hasVertexAt(after, corner)).toBe(true);
      }
    },
  },
  {
    tool: 'insertLoop',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    change: { vertices: 8, edges: 16, faces: 8 },
    selects: { ...NOTHING, edges: 8 },
    previews: true,
    // The loop runs round the box half way up its band of side faces.
    check: (_before, after) => expect(verticesAtHeight(after, 5)).toHaveLength(8),
  },
  {
    tool: 'offsetEdges',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    change: { vertices: 4, edges: 6, faces: 2 },
    selects: { ...NOTHING, edges: 2 },
    previews: true,
  },
  {
    tool: 'insertPoint',
    pick: (box) => [vertexAtPoint(box, [0, 0, 20]), vertexAtPoint(box, [10, 10, 20])],
    change: { vertices: 0, edges: 1, faces: 1 },
    selects: { ...NOTHING, edges: 1 },
    previews: true,
    check: (_before, after) => expect(() => edgeBetweenPoints(after, [0, 0, 20], [10, 10, 20])).not.toThrow(),
  },
  {
    tool: 'slice',
    pick: () => [],
    fill: (page) => typeValue(page, 'Offset from the plane', '5'),
    change: { vertices: 8, edges: 16, faces: 8 },
    selects: { vertices: 8, edges: 8, faces: 0 },
    previews: true,
    check: (_before, after) => expect(verticesAtHeight(after, 5)).toHaveLength(8),
  },
  {
    tool: 'subdivide',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: { vertices: 5, edges: 8, faces: 3 },
    selects: { ...NOTHING, faces: 4 },
    previews: true,
    check: (_before, after) => expect(hasVertexAt(after, [5, 5, 20])).toBe(true),
  },
  {
    tool: 'bevel',
    pick: (box) => [edgeBetweenPoints(box, [10, 10, 20], [10, 10, 10])],
    change: { vertices: 3, edges: 5, faces: 2 },
    selects: { ...NOTHING, faces: 2 },
    previews: true,
  },
];

test('[edit-topology] extrude, inset, loops, offsets, points, slices, subdivisions and bevels change the cage as their rules say', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startBox(page, kernel);
  await runCases(page, EDIT_CASES);
});

test('[inset-refused] an inset that reaches the middle of its face is refused with a text that names the face', async ({
  page,
  kernel,
}) => {
  const box = await startBox(page, kernel);
  // The default distance is half of the face's width: the copies of the sides would meet.
  const { after } = await runTool(page, 'inset', [faceAtCentre(box, [5, 5, 20])]);
  expect(after.refusal).toBe('Cage.InsetTooLarge');
  expect(sizes(after)).toEqual(sizes(box));
  await expect(page.getByRole('alert')).toContainText('too large');
  // Smaller, it works, and the text is gone.
  await typeValue(page, 'Distance', '1');
  await applyTool(page);
  const done = await cage(page);
  expect(done.refusal).toBeNull();
  expect(changeOf(box, done)).toEqual({ vertices: 4, edges: 8, faces: 4 });
  await expect(page.getByRole('alert')).toHaveCount(0);
});

/** The corners of a face as places, in the order of its boundary. */
function cornerPlaces(state: CageState, face: Element): readonly string[] {
  const found = state.faces.find((candidate) => candidate.number === face.number);
  return (found?.corners ?? []).map((corner) => positionOf(state, { kind: 'vertex', number: corner }).join(','));
}

/** Whether a list is the other one turned about, starting anywhere: the same cycle in the opposite direction. */
function isReverseCycle(first: readonly string[], second: readonly string[]): boolean {
  const reversed = first.toReversed();
  return (
    first.length === second.length &&
    reversed.some((_, start) => reversed.every((place, i) => place === second[(start + i) % second.length]))
  );
}

/** The cases of the tools that remove, copy or turn what the box has. */
const REMOVE_CASES: readonly Case[] = [
  {
    tool: 'delete',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: { vertices: 0, edges: 0, faces: -1 },
    euler: -1,
    selects: NOTHING,
    previews: false,
  },
  {
    tool: 'dissolve',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    change: { vertices: 0, edges: -1, faces: -1 },
    selects: { ...NOTHING, faces: 1 },
    previews: false,
    // The two faces beside the edge are one face of six corners.
    check: (_before, after) => expect(after.faces.some((face) => face.corners.length === 6)).toBe(true),
  },
  {
    tool: 'collapse',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    change: { vertices: -1, edges: -1, faces: 0 },
    selects: { ...NOTHING, vertices: 1 },
    previews: false,
    // The edge shrank to its middle.
    check: (_before, after) => expect(hasVertexAt(after, [10, 0, 5])).toBe(true),
  },
  {
    tool: 'spinEdge',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    change: NOTHING,
    selects: { ...NOTHING, edges: 1 },
    previews: false,
    // The edge joins the next pair of vertices: the ones it joined are no longer joined.
    check: (_before, after) => expect(() => edgeBetweenPoints(after, [10, 0, 0], [10, 0, 10])).toThrow(),
  },
  {
    tool: 'duplicate',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: { vertices: 4, edges: 4, faces: 1 },
    euler: 1,
    selects: { ...NOTHING, faces: 1 },
    previews: true,
    // The copy stands five millimetres along x from the face.
    check: (_before, after) => {
      expect(hasVertexAt(after, [15, 10, 20])).toBe(true);
      expect(hasVertexAt(after, [5, 0, 20])).toBe(true);
    },
  },
  {
    tool: 'detach',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: { vertices: 4, edges: 4, faces: 0 },
    selects: { ...NOTHING, edges: 4 },
    previews: false,
    // The face and the box it left have a boundary loop each.
    check: (_before, after) => expect(after.findings.boundaryLoops).toBe(2),
  },
  {
    tool: 'thicken',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: { vertices: 26, edges: 48, faces: 24 },
    euler: 2,
    selects: { ...NOTHING, faces: 24 },
    previews: true,
    // The copy stands two millimetres off the box along its normals: the surface has grown.
    check: (before, after) => expect(after.surface.top ?? 0).toBeGreaterThan((before.surface.top ?? 0) + 1),
  },
  {
    tool: 'flip',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: NOTHING,
    selects: { ...NOTHING, faces: 24 },
    previews: false,
    keepsSurface: true,
    check: (before, after) => {
      const top = faceAtCentre(before, [5, 5, 20]);
      expect(isReverseCycle(cornerPlaces(before, top), cornerPlaces(after, top))).toBe(true);
    },
  },
];

test('[edit-remove] delete, dissolve, collapse, spin, duplicate, detach, thicken and flip change the cage as their rules say', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startBox(page, kernel);
  await runCases(page, REMOVE_CASES);
});

/** Two neighbouring vertices of the top of the box. */
function pair(state: CageState): readonly Element[] {
  return [vertexAtPoint(state, [0, 0, 20]), vertexAtPoint(state, [10, 0, 20])];
}

test('[edit-join] weld and weld by distance join vertices, and a hole is filled as a face, a fan or refused as a grid', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  await runCases(page, [
    {
      tool: 'weld',
      pick: pair,
      change: { vertices: -1, edges: -1, faces: 0 },
      selects: { ...NOTHING, vertices: 1 },
      previews: true,
      // At the centre of the two vertices.
      check: (_before, after) => expect(hasVertexAt(after, [5, 0, 20])).toBe(true),
    },
    {
      tool: 'weld',
      pick: pair,
      fill: (p) => chooseOption(p, 'Meet at', 'First vertex'),
      change: { vertices: -1, edges: -1, faces: 0 },
      selects: { ...NOTHING, vertices: 1 },
      previews: true,
      // At the vertex that was selected first.
      check: (_before, after) => {
        expect(hasVertexAt(after, [0, 0, 20])).toBe(true);
        expect(hasVertexAt(after, [10, 0, 20])).toBe(false);
      },
    },
    {
      tool: 'weldByDistance',
      pick: pair,
      fill: (p) => typeValue(p, 'Distance', '12'),
      change: { vertices: -1, edges: -1, faces: 0 },
      selects: { ...NOTHING, vertices: 1 },
      previews: true,
      check: (_before, after) => expect(hasVertexAt(after, [5, 0, 20])).toBe(true),
    },
  ]);
  // Within a tenth of a millimetre, which is where the tool starts, nothing of the box is that close.
  const near = await runTool(page, 'weldByDistance', pair(box));
  expect(changeOf(near.before, near.after)).toEqual(NOTHING);
  await endTool(page);

  // Hole: the top face is deleted, and the loop of the hole is closed by one face, by a fan, or refused for a grid
  // whose sides do not fit the loop.
  const hole = await runTool(page, 'delete', [faceAtCentre(box, [5, 5, 20])]);
  const edge = (): Element => edgeBetweenPoints(hole.after, [0, 0, 20], [10, 0, 20]);
  const faced = await runTool(page, 'fillHole', [edge()]);
  expect(changeOf(hole.after, faced.after)).toEqual({ vertices: 0, edges: 0, faces: 1 });
  expect(faced.after.findings.boundaryLoops).toBe(0);
  await expectUndoRestores(page, hole.after, 'Fill Hole');
  const fanned = await runTool(page, 'fillHole', [edge()], () => chooseOption(page, 'Fill', 'Fan of triangles'));
  expect(changeOf(hole.after, fanned.after)).toEqual({ vertices: 1, edges: 4, faces: 4 });
  expect(hasVertexAt(fanned.after, [5, 5, 20])).toBe(true);
  expect(fanned.after.findings.nonQuadFaces).toBe(4);
  await expectUndoRestores(page, hole.after, 'Fill Hole as a fan');
  const gridded = await runTool(page, 'fillHole', [edge()], async () => {
    await chooseOption(page, 'Fill', 'Grid of quads');
    await setCount(page, 'Faces along the first side', 2);
  });
  expect(gridded.after.refusal).toBe('Cage.GridCount');
  expect(sizes(gridded.after)).toEqual(sizes(hole.after));
  await expect(page.getByRole('alert')).toBeVisible();
});

/** Adds a plane of the tool Plane to the open cage at a height above the plane Top, and applies it. */
async function addPlaneAt(page: Page, height: number): Promise<void> {
  await chooseTool(page, 'plane');
  await typeValue(page, 'Offset from the plane', String(height));
  await applyTool(page);
}

/** Takes the selection into the `index`-th field of the page of the tool that takes elements from it. */
async function takeSelection(page: Page, index: number): Promise<void> {
  await page.getByRole('button', { name: 'Take selection', exact: true }).nth(index).click();
  await settled(page);
}

test('[edit-join-components] a bridge joins faces of two planes, a stitch joins their edges, and unweld opens a loop', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  // Two planes of 20 mm above each other, 10 mm apart: two components of nine vertices each.
  await chooseTool(page, 'plane');
  await applyTool(page);
  await addPlaneAt(page, 10);
  const planes = await cage(page);
  expect(sizes(planes)).toEqual({ vertices: 18, edges: 24, faces: 8 });
  expect(euler(planes)).toBe(2);

  // Bridge: a face of the lower plane and a face of the upper plane, each taken as one side.
  await endTool(page);
  await chooseTool(page, 'bridge');
  await selectElements(page, [faceAtCentre(planes, [5, 5, 0])]);
  await takeSelection(page, 0);
  await selectElements(page, [faceAtCentre(planes, [5, 5, 10])]);
  await takeSelection(page, 1);
  const chosen = await cage(page);
  expect(chosen.previewing).toBe(true);
  await applyTool(page);
  const bridged = await cage(page);
  // The two faces are gone and a wall of four faces joins their four sides each.
  expect(bridged.refusal).toBeNull();
  expect(changeOf(planes, bridged)).toEqual({ vertices: 0, edges: 4, faces: 2 });
  expect(euler(bridged)).toBe(0);
  expect(sizes(chosen)).toEqual(sizes(bridged));
  await expectUndoRestores(page, planes, 'Bridge');

  // Stitch: the front edge of the lower plane and the back edge of the upper plane, each listed along its own boundary,
  // are welded pair by pair at their middles.
  await chooseTool(page, 'stitch');
  const front = [-10, 0, 10].map((x) => vertexAtPoint(planes, [x, -10, 0]));
  const back = [10, 0, -10].map((x) => vertexAtPoint(planes, [x, 10, 10]));
  await selectElements(page, front);
  await takeSelection(page, 0);
  await selectElements(page, back);
  await takeSelection(page, 1);
  await applyTool(page);
  const stitched = await cage(page);
  expect(stitched.refusal).toBeNull();
  expect(changeOf(planes, stitched)).toEqual({ vertices: -3, edges: -2, faces: 0 });
  expect(euler(stitched)).toBe(1);
  for (const x of [-10, 0, 10]) {
    expect(hasVertexAt(stitched, [x, 0, 5]), `a welded vertex at ${x}`).toBe(true);
  }
  await expectUndoRestores(page, planes, 'Stitch');
});

test('[edit-unweld] unweld opens a loop of edges into two boundaries, and refuses one edge that cannot open', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  // One inner edge cannot open: its two lips would join the same two vertices.
  const single = await runTool(page, 'unweld', [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])]);
  expect(single.after.refusal).toBe('Cage.NotSeparated');
  expect(fingerprint(single.after)).toBe(fingerprint(box));
  await expect(page.getByRole('alert')).toBeVisible();
  // The loop round the box at half its height opens into two boundaries: two boxes without a lid and a floor.
  await selectElements(page, [edgeBetweenPoints(box, [10, -10, 10], [10, 0, 10])]);
  await choose(page, 'subd.loop');
  await settled(page);
  expect(selectedSizes(await cage(page))).toEqual({ vertices: 8, edges: 8, faces: 0 });
  await chooseTool(page, 'unweld');
  const opened = await cage(page);
  expect(opened.refusal).toBeNull();
  expect(changeOf(box, opened)).toEqual({ vertices: 8, edges: 8, faces: 0 });
  expect(euler(opened)).toBe(2);
  expect(opened.findings.boundaryLoops).toBe(2);
  expect(opened.error).toBeNull();
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
});

/** The cases of the tools that move vertices of the box, from the vertices of its top. */
const SHAPE_CASES: readonly Case[] = [
  {
    tool: 'transform',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    fill: async (page) => {
      await chooseOption(page, 'Space', 'World');
      await typeValue(page, 'Move Z', '5');
    },
    change: NOTHING,
    selects: { ...NOTHING, faces: 1 },
    previews: true,
    // The face stands five millimetres higher, and the surface follows it.
    check: (before, after) => {
      for (const [x, y] of [
        [0, 0],
        [10, 0],
        [10, 10],
        [0, 10],
      ] as const) {
        expect(movedTo(before, after, [x, y, 20])).toEqual([x, y, 25]);
      }
      expect(after.surface.top ?? 0).toBeGreaterThan((before.surface.top ?? 0) + 1);
    },
  },
  {
    tool: 'slide',
    pick: (box) => [-10, 0, 10].map((x) => vertexAtPoint(box, [x, 0, 20])),
    change: NOTHING,
    selects: { ...NOTHING, vertices: 3 },
    previews: true,
    // A quarter of the way along the edges that cross the chain, which run along y, each to the same side.
    check: (before, after) => {
      const sides = [-10, 0, 10].map((x) => Math.round(movedTo(before, after, [x, 0, 20])[1] * 1000) / 1000);
      expect(sides.every((y) => y === sides[0])).toBe(true);
      expect(Math.abs(sides[0] ?? 0)).toBe(2.5);
    },
  },
  {
    tool: 'smooth',
    pick: (box) => [vertexAtPoint(box, [10, 0, 20])],
    change: NOTHING,
    selects: { ...NOTHING, vertices: 1 },
    previews: true,
    // Half way to the mean of its four neighbours, (7.5, 0, 17.5).
    check: (before, after) => expect(movedTo(before, after, [10, 0, 20])).toEqual([8.75, 0, 18.75]),
  },
  {
    tool: 'flatten',
    pick: (box) => [vertexAtPoint(box, [0, 0, 20]), vertexAtPoint(box, [10, 0, 20]), vertexAtPoint(box, [0, 10, 20])],
    fill: async (page) => {
      await chooseOption(page, 'Plane', 'Top plane');
      await typeValue(page, 'Offset from the plane', '15');
    },
    change: NOTHING,
    selects: { ...NOTHING, vertices: 3 },
    previews: true,
    check: (before, after) => {
      expect(movedTo(before, after, [0, 0, 20])).toEqual([0, 0, 15]);
      expect(movedTo(before, after, [10, 0, 20])).toEqual([10, 0, 15]);
      expect(movedTo(before, after, [0, 10, 20])).toEqual([0, 10, 15]);
    },
  },
  {
    tool: 'setPosition',
    pick: (box) => [vertexAtPoint(box, [0, 0, 20])],
    fill: async (page) => {
      await chooseOption(page, 'Set Z', 'Set to a value');
      await typeValue(page, 'Z value', '30');
    },
    change: NOTHING,
    selects: { ...NOTHING, vertices: 1 },
    previews: true,
    check: (before, after) => expect(movedTo(before, after, [0, 0, 20])).toEqual([0, 0, 30]),
  },
  {
    tool: 'mirror',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    change: NOTHING,
    selects: { ...NOTHING, faces: 24 },
    previews: true,
    // The box stood on the plane Top; its mirror image hangs below it.
    check: (_before, after) => {
      const heights = after.vertices.map((vertex) => vertex.position[2]);
      expect(Math.min(...heights)).toBe(-20);
      expect(Math.max(...heights)).toBe(0);
    },
  },
  {
    tool: 'interpolate',
    pick: (box) => [vertexAtPoint(box, [10, 10, 20])],
    change: NOTHING,
    selects: { ...NOTHING, vertices: 1 },
    previews: false,
    // The corner of the cage lies outside where the surface passes now: the cage is pushed out until the surface reaches it.
    check: (before, after) => {
      const [x, y, z] = movedTo(before, after, [10, 10, 20]);
      expect(Math.min(x - 10, y - 10, z - 20)).toBeGreaterThan(0.1);
    },
  },
];

test('[edit-shape] slide, smooth, flatten, set position, mirror and interpolate move vertices as their rules say', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startBox(page, kernel);
  await runCases(page, SHAPE_CASES);
});

/** The bit of the flags of a vertex that tells it is a corner (see `vertex_flags` of the protocol). */
const CORNER = 1;

/** The bit of the flags of a vertex that tells it is frozen (see `vertex_flags` of the protocol). */
const FROZEN = 2;

/** Rounds a position to a ten thousandth of a millimetre, so that it can be compared with the position a rule gives. */
function rounded(point: Point): Point {
  const unit = 1e4;
  return [Math.round(point[0] * unit) / unit, Math.round(point[1] * unit) / unit, Math.round(point[2] * unit) / unit];
}

/** The cases of Transform typed on the page, from the top face of the box and its corner. */
const TRANSFORM_CASES: readonly Case[] = [
  {
    tool: 'transform',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    fill: async (page) => {
      await chooseOption(page, 'Space', 'World');
      await chooseOption(page, 'Turn about', 'Z axis');
      await typeValue(page, 'Turn', '90');
    },
    change: NOTHING,
    selects: { ...NOTHING, faces: 1 },
    previews: true,
    // A quarter turn about the middle of the face takes each corner to the next one, counter-clockwise.
    check: (before, after) => expect(rounded(movedTo(before, after, [0, 0, 20]))).toEqual([10, 0, 20]),
  },
  {
    tool: 'transform',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    fill: async (page) => {
      await chooseOption(page, 'Space', 'World');
      await typeValue(page, 'Scale X', '2');
    },
    change: NOTHING,
    selects: { ...NOTHING, faces: 1 },
    previews: true,
    // Doubled along x about the middle of the face.
    check: (before, after) => {
      expect(rounded(movedTo(before, after, [0, 0, 20]))).toEqual([-5, 0, 20]);
      expect(rounded(movedTo(before, after, [10, 10, 20]))).toEqual([15, 10, 20]);
    },
  },
  {
    tool: 'transform',
    pick: (box) => [vertexAtPoint(box, [0, 0, 20])],
    fill: async (page) => {
      await chooseOption(page, 'Space', 'World');
      await setFlag(page, 'Soft selection', true);
      await chooseOption(page, 'Reach given as', 'Length');
      await typeValue(page, 'Reach along the cage', '20');
      await typeValue(page, 'Move Z', '4');
    },
    change: NOTHING,
    selects: { ...NOTHING, vertices: 1 },
    previews: true,
    // The vertex moves by the whole 4 mm, its neighbour 10 mm away, half way out of the reach of 20, by the smooth falloff
    // 1 − 3 d² + 2 d³ = ½ of it, and the vertices 20 mm away not at all.
    check: (before, after) => {
      expect(rounded(movedTo(before, after, [0, 0, 20]))).toEqual([0, 0, 24]);
      expect(rounded(movedTo(before, after, [10, 0, 20]))).toEqual([10, 0, 22]);
      expect(rounded(movedTo(before, after, [10, 10, 20]))).toEqual([10, 10, 20]);
    },
  },
  {
    tool: 'transform',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    fill: async (page) => {
      // The tool goes on with the softness of the case before.
      await setFlag(page, 'Soft selection', false);
      await chooseOption(page, 'Space', 'World');
      await setFlag(page, 'Extrude first', true);
      await typeValue(page, 'Move Z', '5');
    },
    // The face is extruded in place, and what the extrusion made is moved: a wall of four faces under it.
    change: { vertices: 4, edges: 8, faces: 4 },
    selects: { ...NOTHING, faces: 1 },
    previews: true,
    check: (_before, after) => expect(hasVertexAt(after, [10, 10, 25])).toBe(true),
  },
];

test('[edit-transform] a transform typed on the page turns, scales, follows a soft selection, and extrudes first', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startBox(page, kernel);
  await runCases(page, TRANSFORM_CASES);
});

/** The eight vertices of the loop round the box at half its height, in the order they lie round it. */
const MIDDLE_LOOP: readonly Point[] = [
  [-10, -10, 10],
  [0, -10, 10],
  [10, -10, 10],
  [10, 0, 10],
  [10, 10, 10],
  [0, 10, 10],
  [-10, 10, 10],
  [-10, 0, 10],
];

/** A full turn, in radians. */
const FULL_TURN = 2 * Math.PI;

/** The angle of a position about the z axis, in radians from 0 to a full turn. */
function turnOf(point: Point): number {
  const turn = Math.atan2(point[1], point[0]);
  return turn < 0 ? turn + FULL_TURN : turn;
}

test('[edit-loops] circularize puts a loop of the box on a circle, at the mean radius and at a radius of its own', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  // The loop round the box at half its height, selected in the order it runs: its eight vertices lie on a square, at its
  // corners and at the middles of its sides.
  await selectElements(
    page,
    MIDDLE_LOOP.map((point) => vertexAtPoint(box, point)),
  );
  await chooseTool(page, 'circularize');
  await applyTool(page);
  const round = await cage(page);
  expect(round.refusal).toBeNull();
  expect(sizes(round)).toEqual(sizes(box));
  const placed = MIDDLE_LOOP.map((point) => movedTo(box, round, point));
  const mean = (4 * 10 * Math.SQRT2 + 4 * 10) / MIDDLE_LOOP.length;
  for (const [x, y, z] of placed) {
    expect(Math.hypot(x, y)).toBeCloseTo(mean, DIGITS);
    expect(z).toBeCloseTo(10, DIGITS);
  }
  // At equal angles: an eighth of a turn between neighbours.
  const turns = placed.map(turnOf).toSorted((a, b) => a - b);
  const gaps = turns.map(
    (turn, i) => (i + 1 === turns.length ? (turns[0] ?? 0) + FULL_TURN : (turns[i + 1] ?? 0)) - turn,
  );
  for (const gap of gaps) {
    expect(gap).toBeCloseTo(FULL_TURN / MIDDLE_LOOP.length, DIGITS);
  }
  // With a radius of its own.
  await expectUndoRestores(page, box, 'Circularize');
  await selectElements(
    page,
    MIDDLE_LOOP.map((point) => vertexAtPoint(box, point)),
  );
  await chooseTool(page, 'circularize');
  await setFlag(page, 'Fixed radius', true);
  await typeValue(page, 'Radius', '12');
  await applyTool(page);
  const fixed = await cage(page);
  for (const point of MIDDLE_LOOP) {
    const [x, y] = movedTo(box, fixed, point);
    expect(Math.hypot(x, y)).toBeCloseTo(12, DIGITS);
  }
});

test('[edit-straighten] straighten puts a chain of a plane on its line of best fit', async ({ page, kernel }) => {
  test.setTimeout(LONG_TEST);
  // The middle of the front edge of a plane is moved off the edge, and the three vertices of the edge are put on the line
  // of best fit, which is parallel to x through the mean of their y.
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  await chooseTool(page, 'plane');
  await applyTool(page);
  const plane = await cage(page);
  const middle = await runTool(page, 'setPosition', [vertexAtPoint(plane, [0, -10, 0])], async () => {
    await chooseOption(page, 'Set Y', 'Set to a value');
    await typeValue(page, 'Y value', '-9');
  });
  expect(movedTo(plane, middle.after, [0, -10, 0])).toEqual([0, -9, 0]);
  const chain = [-10, 0, 10].map((x) => vertexAtPoint(middle.after, [x, x === 0 ? -9 : -10, 0]));
  const straight = await runTool(page, 'straighten', chain);
  expect(straight.after.refusal).toBeNull();
  expect(straight.after.error).toBeNull();
  const line = chain.map((vertex) => positionOf(straight.after, vertex));
  const level = (2 * -10 + -9) / 3;
  for (const [index, x] of [-10, 0, 10].entries()) {
    const [px, py, pz] = line[index] ?? [NaN, NaN, NaN];
    expect([px, pz]).toEqual([x, 0]);
    expect(py).toBeCloseTo(level, DIGITS);
  }
});

/** The edge of a cage the element names. */
function edgeOf(state: CageState, element: Element): CageState['edges'][number] {
  const found = state.edges.find((edge) => edge.number === element.number);
  if (!found) {
    throw new Error(`the cage has the edge ${element.number}`);
  }
  return found;
}

/** The vertex of a cage the element names. */
function vertexOf(state: CageState, element: Element): CageState['vertices'][number] {
  const found = state.vertices.find((vertex) => vertex.number === element.number);
  if (!found) {
    throw new Error(`the cage has the vertex ${element.number}`);
  }
  return found;
}

/** The steps of sharpness a share of the largest sharpness is: the page shows percent, the cage counts steps. */
const SHARPNESS_STEPS = 4;

test('[tags] crease, uncrease, sharpness, freeze and unfreeze tag edges and vertices, and a frozen vertex is kept', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  const side = edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10]);
  const front = edgeBetweenPoints(box, [0, -10, 20], [10, -10, 20]);
  const corner = vertexAtPoint(box, [0, 0, 20]);

  // Crease: both edges are sharp and the vertex is a corner; the surface follows.
  const creased = await runTool(page, 'crease', [side, front, corner]);
  expect(creased.after.refusal).toBeNull();
  expect(sizes(creased.after)).toEqual(sizes(box));
  expect(edgeOf(creased.after, side).flags & CREASE).toBe(CREASE);
  expect(edgeOf(creased.after, front).flags & CREASE).toBe(CREASE);
  expect(vertexOf(creased.after, corner).flags & CORNER).toBe(CORNER);
  expect(creased.after.surface.signature).not.toBe(box.surface.signature);
  expect(selectedSizes(creased.after)).toEqual({ vertices: 1, edges: 2, faces: 0 });

  // Uncrease takes the tag from what is selected only.
  const smoothed = await runTool(page, 'uncrease', [side]);
  expect(edgeOf(smoothed.after, side).flags & CREASE).toBe(0);
  expect(edgeOf(smoothed.after, front).flags & CREASE).toBe(CREASE);
  expect(vertexOf(smoothed.after, corner).flags & CORNER).toBe(CORNER);
  const uncornered = await runTool(page, 'uncrease', [corner]);
  expect(vertexOf(uncornered.after, corner).flags & CORNER).toBe(0);
  expect(edgeOf(uncornered.after, front).flags & CREASE).toBe(CREASE);

  // Sharpness: a share of the largest sharpness, in steps of refinement; half by default.
  await undo(page);
  await undo(page);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
  const half = await runTool(page, 'sharpness', [side]);
  expect(edgeOf(half.after, side).sharpness).toBe(SHARPNESS_STEPS / 2);
  expect(half.chosen.previewing).toBe(true);
  expect(half.after.surface.signature).not.toBe(box.surface.signature);
  await typeValue(page, 'Sharpness', '75');
  await applyTool(page);
  expect(edgeOf(await cage(page), side).sharpness).toBe((SHARPNESS_STEPS * 3) / 4);
  await endTool(page);
  await undo(page);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));

  // Freeze: the vertex is tagged, and no operation removes it; unfrozen it goes with its faces.
  const frozen = await runTool(page, 'freeze', [corner]);
  expect(vertexOf(frozen.after, corner).flags & FROZEN).toBe(FROZEN);
  const refused = await runTool(page, 'delete', [corner]);
  expect(refused.after.refusal).toBe('Cage.Frozen');
  expect(sizes(refused.after)).toEqual(sizes(box));
  await expect(page.getByRole('alert')).toContainText('frozen vertex');
  const thawed = await runTool(page, 'unfreeze', [corner]);
  expect(vertexOf(thawed.after, corner).flags & FROZEN).toBe(0);
  const removed = await runTool(page, 'delete', [corner]);
  expect(removed.after.refusal).toBeNull();
  expect(removed.after.faces.length).toBe(BOX_FACES - 4);
});

/** How many faces of the cage are images of a symmetry. */
function images(state: CageState): number {
  return state.faces.filter((face) => face.image !== 0).length;
}

test('[symmetry] a mirror symmetry and a radial symmetry make images of the kept faces, and clear symmetry makes them cage of their own', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  const top = faceAtCentre(box, [5, 5, 20]);
  expect(images(box)).toBe(0);

  // Without a symmetry there is nothing to clear: refused with a text that names the face.
  const none = await runTool(page, 'clearSymmetry', [top]);
  expect(none.after.refusal).toBe('Cage.NoSymmetry');
  await expect(page.getByRole('alert')).toContainText('has no symmetry');

  // Mirror: the half on the positive side of the Right plane is kept; the other half is its image.
  const mirrored = await runTool(page, 'mirrorSymmetry', [top], () =>
    chooseOption(page, 'Right plane', 'Keep the positive side'),
  );
  expect(mirrored.after.refusal).toBeNull();
  expect(mirrored.chosen.previewing).toBe(true);
  expect(images(mirrored.after)).toBe(BOX_FACES / 2);
  expect(selectedSizes(mirrored.after)).toEqual({ ...NOTHING, faces: BOX_FACES / 2 });
  expect(mirrored.after.error).toBeNull();

  // Clear: the images are cage of their own, and the cage is the box again.
  const cleared = await runTool(page, 'clearSymmetry', [top]);
  expect(cleared.after.refusal).toBeNull();
  expect(images(cleared.after)).toBe(0);
  expect(sizes(cleared.after)).toEqual(sizes(box));
  expect(fingerprint(cleared.after)).toBe(fingerprint(box));
  await endTool(page);
  await undo(page);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));

  // Radial: one sector of four about z is kept, the others are its images.
  const radial = await runTool(page, 'radialSymmetry', [top]);
  expect(radial.after.refusal).toBeNull();
  expect(radial.chosen.previewing).toBe(true);
  expect(images(radial.after)).toBeGreaterThan(0);
  expect(images(radial.after) + selectedSizes(radial.after).faces).toBe(BOX_FACES);
  expect(radial.after.error).toBeNull();
});

/** A query of the selection: what is selected first, the command, and what is selected after it. */
interface Query {
  readonly command: string;
  readonly pick: (box: CageState) => readonly Element[];
  readonly selects: Sizes;
}

/** The selection queries on the box, from the loop round it and the ring across it to the inverse of a selection. */
const QUERIES: readonly Query[] = [
  {
    // The loop through an edge of a side: the edges and the vertices of the square round the box in its plane.
    command: 'loop',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    selects: { vertices: 8, edges: 8, faces: 0 },
  },
  {
    // The ring through it: the vertical edges round the box in the band of that side.
    command: 'ring',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    selects: { ...NOTHING, edges: 8 },
  },
  {
    // The face loop through two neighbouring faces of the top: the faces of the band round the box that holds them.
    command: 'faceLoop',
    pick: (box) => [faceAtCentre(box, [5, 5, 20]), faceAtCentre(box, [-5, 5, 20])],
    selects: { ...NOTHING, faces: 8 },
  },
  {
    // A vertex and its four neighbours.
    command: 'grow',
    pick: (box) => [vertexAtPoint(box, [0, 0, 20])],
    selects: { ...NOTHING, vertices: 5 },
  },
  {
    // A corner face of the top and every face that shares a vertex with it.
    command: 'grow',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    selects: { ...NOTHING, faces: 8 },
  },
  {
    // An edge and every edge that shares a vertex with it: three at each end.
    command: 'grow',
    pick: (box) => [edgeBetweenPoints(box, [10, 0, 0], [10, 0, 10])],
    selects: { ...NOTHING, edges: 7 },
  },
  {
    // The four faces of the top all lie on the boundary of the selection: none stays.
    command: 'shrink',
    pick: (box) => [-5, 5].flatMap((x) => [-5, 5].map((y) => faceAtCentre(box, [x, y, 20]))),
    selects: NOTHING,
  },
  {
    // A vertex and its four neighbours: the vertex stays.
    command: 'shrink',
    pick: (box) =>
      (
        [
          [0, 0],
          [10, 0],
          [-10, 0],
          [0, 10],
          [0, -10],
        ] as const
      ).map(([x, y]) => vertexAtPoint(box, [x, y, 20])),
    selects: { ...NOTHING, vertices: 1 },
  },
  {
    // The shortest chain of the bottom from one corner to the opposite one: four edges through five vertices.
    command: 'between',
    pick: (box) => [vertexAtPoint(box, [-10, -10, 0]), vertexAtPoint(box, [10, 10, 0])],
    selects: { vertices: 5, edges: 4, faces: 0 },
  },
  {
    command: 'between',
    pick: (box) => [faceAtCentre(box, [5, 5, 20]), faceAtCentre(box, [-5, -5, 0])],
    selects: { ...NOTHING, faces: 6 },
  },
  {
    // One face of the component: everything the component holds.
    command: 'linked',
    pick: (box) => [faceAtCentre(box, [5, 5, 20])],
    selects: { vertices: 26, edges: 48, faces: 24 },
  },
  { command: 'selectAll', pick: () => [], selects: { vertices: 26, edges: 48, faces: 24 } },
  { command: 'invert', pick: () => [], selects: { vertices: 26, edges: 48, faces: 24 } },
  {
    command: 'invert',
    pick: (box) => [vertexAtPoint(box, [0, 0, 20])],
    selects: { vertices: 25, edges: 48, faces: 24 },
  },
];

test('[select-queries] loop, ring, face loop, grow, shrink, between, linked, all and invert select what their rules say', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  // The box that was just made has its faces selected; with nothing selected the queries that work on a selection are not
  // enabled.
  await selectElements(page, []);
  for (const command of ['loop', 'ring', 'faceLoop', 'grow', 'shrink', 'between', 'linked']) {
    // oxlint-disable-next-line no-await-in-loop
    await expect
      .poll(() => isEnabled(page, `subd.${command}`), { message: `${command} needs a selection` })
      .toBe(false);
  }
  for (const query of QUERIES) {
    // One after the other: each replaces the selection of the one before.
    // oxlint-disable-next-line no-await-in-loop
    await selectElements(page, query.pick(box));
    // oxlint-disable-next-line no-await-in-loop
    await choose(page, `subd.${query.command}`);
    // oxlint-disable-next-line no-await-in-loop
    await settled(page);
    // oxlint-disable-next-line no-await-in-loop
    expect(selectedSizes(await cage(page)), query.command).toEqual(query.selects);
  }
  // None of them changes the cage.
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
});

test('[select-similar] the creased, semi-sharp and boundary edges, the irregular vertices and the faces that are no quads are found', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  // A plane beside the box has a boundary, a sphere has fans of triangles; two edges of the box are tagged.
  await runTool(page, 'plane', []);
  await runTool(page, 'sphere', []);
  const tagged = await cage(page);
  await runTool(page, 'crease', [edgeBetweenPoints(tagged, [10, 0, 0], [10, 0, 10])]);
  await runTool(page, 'sharpness', [edgeBetweenPoints(tagged, [0, -10, 20], [10, -10, 20])]);
  await endTool(page);
  await selectElements(page, []);
  const state = await cage(page);
  const found: readonly [string, Sizes][] = [
    ['similarCreased', { ...NOTHING, edges: 1 }],
    ['similarSemiSharp', { ...NOTHING, edges: 1 }],
    // The plane of two by two faces has eight boundary edges.
    ['similarBoundary', { ...NOTHING, edges: 8 }],
    // The vertices the kernel counts when it checks: the eight corners of the box and the two poles of the sphere, and the
    // ends of the tagged edges, where the surface is not smooth.
    ['similarIrregular', { ...NOTHING, vertices: state.findings.irregularVertices }],
    // Two fans of sixteen triangles.
    ['similarNonQuad', { ...NOTHING, faces: state.findings.nonQuadFaces }],
  ];
  expect(state.findings.irregularVertices).toBeGreaterThanOrEqual(10);
  expect(state.findings.nonQuadFaces).toBe(32);
  for (const [command, selects] of found) {
    // oxlint-disable-next-line no-await-in-loop
    await choose(page, `subd.${command}`);
    // oxlint-disable-next-line no-await-in-loop
    await settled(page);
    // oxlint-disable-next-line no-await-in-loop
    expect(selectedSizes(await cage(page)), command).toEqual(selects);
  }
  expect(box.findings.irregularVertices).toBe(8);
});

/** The vertices and the edges of the box a tab makes (its faces are `BOX_FACES`). */
const BOX_VERTICES = 26;
const BOX_EDGES = 48;

/** How far from the vertex seen farthest to the right, in pixels, a rectangle starts: clear of the box, on empty space. */
const RECTANGLE_OUTSIDE_PX = 24;

/** How far past that vertex, in pixels, the rectangle ends: past it, short of the next vertices of the box. */
const RECTANGLE_INSIDE_PX = 10;

test('[select-pick] the kinds a click selects switch with their commands, and a rectangle selects what lies in it, hidden or not', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  await selectElements(page, []);
  expect((await cage(page)).kinds).toEqual({ vertices: true, edges: true, faces: true });
  const top = faceAtCentre(box, [5, 5, 20]);
  const corner = vertexAtPoint(box, [0, 0, 20]);
  const middle = edgeBetweenPoints(box, [0, 0, 20], [10, 0, 20]);

  // Faces only: a click on the face selects it, and the same click on the vertex or on the edge selects the face there.
  await choose(page, 'subd.kindVertices');
  await choose(page, 'subd.kindEdges');
  expect((await cage(page)).kinds).toEqual({ vertices: false, edges: false, faces: true });
  await clickAt(page, await screenOf(page, [5, 5, 20]));
  expect((await cage(page)).selection).toEqual([top]);

  // Vertices only: a click on the vertex selects it.
  await choose(page, 'subd.kindFaces');
  await choose(page, 'subd.kindVertices');
  expect((await cage(page)).kinds).toEqual({ vertices: true, edges: false, faces: false });
  // The manipulator of a selection lies over the cage: it is cleared before the next click.
  await selectElements(page, []);
  await clickAt(page, await screenOf(page, [0, 0, 20]));
  expect((await cage(page)).selection).toEqual([corner]);

  // Edges only: a click in the middle of the edge selects it.
  await choose(page, 'subd.kindVertices');
  await choose(page, 'subd.kindEdges');
  expect((await cage(page)).kinds).toEqual({ vertices: false, edges: true, faces: false });
  // The manipulator of a selection lies over the cage: it is cleared before the next click.
  await selectElements(page, []);
  await clickAt(page, await screenOf(page, [5, 0, 20]));
  expect((await cage(page)).selection).toEqual([middle]);

  // All three on: the vertex wins over the edges and the faces that meet at it.
  await choose(page, 'subd.kindVertices');
  await choose(page, 'subd.kindFaces');
  expect((await cage(page)).kinds).toEqual({ vertices: true, edges: true, faces: true });
  // The manipulator of a selection lies over the cage: it is cleared before the next click.
  await selectElements(page, []);
  await clickAt(page, await screenOf(page, [0, 0, 20]));
  expect((await cage(page)).selection).toEqual([corner]);

  // A rectangle dragged from empty space round the vertex that is seen farthest to the right takes that vertex only.
  await choose(page, 'subd.kindEdges');
  await choose(page, 'subd.kindFaces');
  expect((await cage(page)).kinds).toEqual({ vertices: true, edges: false, faces: false });
  const places = box.vertices.map((vertex) => vertex.position);
  const seen = await screensOf(page, places);
  const rightmost = seen.reduce((best, here, i) => (here.x > (seen[best]?.x ?? 0) ? i : best), 0);
  const target = seen[rightmost];
  const vertex = box.vertices[rightmost];
  if (!target || !vertex) {
    throw new Error('the box has a vertex seen farthest to the right');
  }
  const [reach, inside] = [RECTANGLE_OUTSIDE_PX, RECTANGLE_INSIDE_PX];
  await page.mouse.move(target.x + reach, target.y - reach);
  await page.mouse.down();
  await page.mouse.move(target.x, target.y, { steps: 4 });
  await page.mouse.move(target.x - inside, target.y + inside, { steps: 4 });
  await page.mouse.up();
  await settled(page);
  expect((await cage(page)).selection).toEqual([{ kind: 'vertex', number: vertex.number }]);

  // A rectangle round the whole box takes every vertex, the ones the box hides from the view as well as those it shows.
  await selectElements(page, []);
  const dragRectangle = async (): Promise<void> => {
    // Where the vertices are seen now: the camera may have moved since they were last looked at.
    const now = await screensOf(page, places);
    const [left, right] = [Math.min(...now.map((at) => at.x)), Math.max(...now.map((at) => at.x))];
    const [upper, lower] = [Math.min(...now.map((at) => at.y)), Math.max(...now.map((at) => at.y))];
    await page.mouse.move(left - reach, upper - reach);
    await page.mouse.down();
    await page.mouse.move(right + reach, lower + reach, { steps: 8 });
    await page.mouse.up();
    await settled(page);
  };
  await dragRectangle();
  expect(selectedSizes(await cage(page))).toEqual({ ...NOTHING, vertices: BOX_VERTICES });

  // With all three kinds on it takes every edge and face as well: those whose vertices are all inside.
  await choose(page, 'subd.kindEdges');
  await choose(page, 'subd.kindFaces');
  expect((await cage(page)).kinds).toEqual({ vertices: true, edges: true, faces: true });
  await selectElements(page, []);
  await dragRectangle();
  expect(selectedSizes(await cage(page))).toEqual({ vertices: BOX_VERTICES, edges: BOX_EDGES, faces: BOX_FACES });
});

test('[display-check] the display of the cage changes with its commands and keys, and Check lists what the conversion will find', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  await startNewPart(page, appUrl(kernel));
  await openSubdTab(page);
  await chooseTool(page, 'plane');
  await applyTool(page);
  await chooseTool(page, 'sphere');
  await applyTool(page);
  const state = await cage(page);
  expect(state.display).toBe('both');
  // Display: the three commands, and the keys that choose them.
  for (const [command, display] of [
    ['displayBox', 'box'],
    ['displaySmooth', 'smooth'],
    ['displayBoth', 'both'],
  ] as const) {
    // oxlint-disable-next-line no-await-in-loop
    await choose(page, `subd.${command}`);
    // oxlint-disable-next-line no-await-in-loop
    expect((await cage(page)).display, command).toBe(display);
  }
  for (const [key, display] of [
    ['1', 'box'],
    ['3', 'smooth'],
    ['2', 'both'],
  ] as const) {
    // oxlint-disable-next-line no-await-in-loop
    await page.keyboard.press(key);
    // oxlint-disable-next-line no-await-in-loop
    expect((await cage(page)).display, `the key ${key}`).toBe(display);
  }
  // The page offers the same choice as a list, in a section that is folded at first.
  await openSection(page, 'Display');
  await chooseOption(page, 'Display', 'Smooth');
  expect((await cage(page)).display).toBe('smooth');
  await chooseOption(page, 'Display', 'Both');

  // Check: the numbers the last answer holds are on the page, and the elements it names can be selected.
  const { findings } = state;
  expect(findings).toMatchObject({ irregularVertices: 2, nonQuadFaces: 32, boundaryLoops: 1, automaticCorners: 4 });
  await openSection(page, 'Check');
  await expect(page.getByText(`${findings.irregularVertices}, highest valence`, { exact: false })).toBeVisible();
  await choose(page, 'subd.check');
  await settled(page);
  await page.getByRole('button', { name: 'Select irregular vertices', exact: true }).click();
  expect(selectedSizes(await cage(page))).toEqual({ ...NOTHING, vertices: findings.irregularVertices });
  await page.getByRole('button', { name: 'Select faces that are no quads', exact: true }).click();
  expect(selectedSizes(await cage(page))).toEqual({ ...NOTHING, faces: findings.nonQuadFaces });
  await page.getByRole('button', { name: 'Select automatic corners', exact: true }).click();
  expect(selectedSizes(await cage(page))).toEqual({ ...NOTHING, vertices: findings.automaticCorners });
});

/** The text of an OBJ file: how many lines start with a letter. */
function linesStartingWith(text: string, letter: string): number {
  return text.split('\n').filter((line) => line.startsWith(`${letter} `)).length;
}

/** Clicks a command that downloads a file, and reads what it downloaded. */
async function downloaded(page: Page, command: string): Promise<{ readonly name: string; readonly text: string }> {
  const download = page.waitForEvent('download');
  await choose(page, command);
  const done = await download;
  const path = await done.path();
  return { name: done.suggestedFilename(), text: await readFile(path, 'utf8') };
}

test('[export-mesh] the cage and the surface are exported as OBJ files, and the cage read back is the cage', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  const cageFile = await downloaded(page, 'subd.exportCage');
  expect(cageFile.name).toBe('cage.obj');
  expect(linesStartingWith(cageFile.text, 'v')).toBe(box.vertices.length);
  expect(linesStartingWith(cageFile.text, 'f')).toBe(box.faces.length);
  const surfaceFile = await downloaded(page, 'subd.exportSurface');
  expect(surfaceFile.name).toBe('surface.obj');
  // The mesh of the surface has more points and faces than the cage that makes it.
  expect(linesStartingWith(surfaceFile.text, 'v')).toBeGreaterThan(box.vertices.length);
  expect(linesStartingWith(surfaceFile.text, 'f')).toBeGreaterThan(box.faces.length);

  // Read back into a cage of its own: the same counts as the box.
  await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  await openSubdTab(page);
  await chooseTool(page, 'importMesh');
  await chooseFile(page, 'cage.obj', Buffer.from(cageFile.text));
  await applyTool(page);
  const again = await cage(page);
  expect(sizes(again)).toEqual(sizes(box));
  expect(euler(again)).toBe(2);
  expect(again.error).toBeNull();
});

/** How long a test that builds a part with sketches and a body and then uses several tools on it may take, in ms. */
const COMPLEX_TEST = 180_000;

/** Makes the box the active field of the page of the tool by a click on it, as a hand does before it picks into it. */
async function activateField(page: Page, name: string, index = 0): Promise<void> {
  await page.getByRole('listbox', { name, exact: true }).nth(index).click();
}

/** The values of the tool of the open cage that are lists of names of objects of the model. */
async function pickedNames(page: Page, id: string): Promise<readonly number[]> {
  const value = (await toolValues(page))[id];
  return Array.isArray(value) ? value.filter((entry): entry is number => typeof entry === 'number') : [];
}

/** How far the highest point of the surface of a cage that follows the model may lie from the model's, in mm. */
const SURFACE_REACH = 0.5;

/** The radius of a new pipe, in mm. */
const PIPE_RADIUS = 5;

/** Applies the chosen tool and reads the cage it made: a surface that converts, and no refusal. */
async function applied(page: Page, tool: string): Promise<CageState> {
  await applyTool(page);
  const made = await cage(page);
  expect(made.refusal, `${tool} is not refused`).toBeNull();
  expect(made.error, `${tool} makes a cage that converts`).toBeNull();
  expect(made.surface.meshes, `${tool} has a surface`).toBeGreaterThan(0);
  return made;
}

test('[curves] extrude curves, revolve, pipe, loft and from faces make cages that follow the curves and faces of the model', async ({
  page,
  kernel,
}) => {
  test.setTimeout(COMPLEX_TEST);
  await buildModel(page, appUrl(kernel));
  await openSubdTab(page);

  // Extrude curves: the circle round the foot of the path, moved 20 mm along z, in 8 faces round and 4 along: a tube.
  await chooseTool(page, 'extrudeCurves');
  await pickAt(page, MODEL.circle);
  expect(await pickedNames(page, 'curves')).toEqual([await curveAt(page, MODEL.circle)]);
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  const tube = await applied(page, 'extrudeCurves');
  expect(sizes(tube)).toEqual({ vertices: 40, edges: 72, faces: 32 });
  expect(euler(tube)).toBe(0);
  expect(Math.abs((tube.surface.top ?? 0) - 20)).toBeLessThan(SURFACE_REACH);
  await undo(page);
  expect(sizes(await cage(page))).toEqual(NOTHING);

  // Revolve: the rail, 37 mm off the z axis, turned a full turn about it: a tube of 8 faces along and 16 round.
  await chooseTool(page, 'revolve');
  await pickAt(page, MODEL.rail);
  const revolved = await applied(page, 'revolve');
  expect(sizes(revolved)).toEqual({ vertices: 144, edges: 272, faces: 128 });
  expect(euler(revolved)).toBe(0);
  expect(Math.abs((revolved.surface.top ?? 0) - PATH_LENGTH)).toBeLessThan(SURFACE_REACH);
  // The rings lie at the radius that puts the surface through the nominal circle (6 R / (4 + 2 cos(2π / 16))).
  const radius = (-MODEL.rail[0] * 6) / (4 + 2 * Math.cos((2 * Math.PI) / 16));
  for (const vertex of revolved.vertices) {
    expect(Math.hypot(vertex.position[0], vertex.position[1])).toBeCloseTo(radius, 3);
  }
  await undo(page);

  // Pipe: a tube of 5 mm radius along the path, open at both ends, then closed by flat ends.
  await chooseTool(page, 'pipe');
  await pickAt(page, MODEL.path);
  const open = await applied(page, 'pipe');
  expect(sizes(open)).toEqual({ vertices: 72, edges: 136, faces: 64 });
  expect(euler(open)).toBe(0);
  expect(Math.abs((open.surface.top ?? 0) - PATH_LENGTH)).toBeLessThan(SURFACE_REACH);
  await undo(page);
  await chooseTool(page, 'pipe');
  await pickAt(page, MODEL.path);
  await chooseOption(page, 'Start of the path', 'Flat');
  await chooseOption(page, 'End of the path', 'Flat');
  const closed = await applied(page, 'pipe');
  expect(euler(closed)).toBe(2);
  expect(closed.faces.length).toBeGreaterThan(open.faces.length);
  await undo(page);

  // Pipe with round ends, 32 faces around and one band: the band is 30 mm long, the faces around are 1 mm wide and the
  // rings of an end next to the rim about 1.5 mm, a ratio far above 3 + √3, so the cage that puts every limit point on the
  // ball turns the faces of the rings next to the rim over (the surface does not show it); no face of the cage of either
  // end may.
  await chooseTool(page, 'pipe');
  await pickAt(page, MODEL.path);
  await setCount(page, 'Faces around', 32);
  await setCount(page, 'Faces along the curves', 1);
  await chooseOption(page, 'Start of the path', 'Round');
  await chooseOption(page, 'End of the path', 'Round');
  const round = await applied(page, 'pipe');
  expect(euler(round)).toBe(2);
  expect(
    endFacesTurnedOver(round, 0, PATH_LENGTH, [
      [MODEL.path[0], 0, 0],
      [MODEL.path[0], 0, PATH_LENGTH],
    ]),
    'the faces of the round ends whose cage turns over',
  ).toEqual([]);
  expect(Math.abs((round.surface.top ?? 0) - (PATH_LENGTH + PIPE_RADIUS))).toBeLessThan(SURFACE_REACH);
  await undo(page);

  // Loft: the path and the rail are two sections; a strip of 8 faces along and 4 between them.
  await chooseTool(page, 'loft');
  await pickAt(page, MODEL.path);
  await activateField(page, 'Section', 1);
  await pickAt(page, MODEL.rail);
  expect(await toolValues(page)).toMatchObject({
    sections: [[await curveAt(page, MODEL.path)], [await curveAt(page, MODEL.rail)]],
  });
  const lofted = await applied(page, 'loft');
  expect(sizes(lofted)).toEqual({ vertices: 45, edges: 76, faces: 32 });
  expect(euler(lofted)).toBe(1);
  expect(Math.abs((lofted.surface.top ?? 0) - PATH_LENGTH)).toBeLessThan(SURFACE_REACH);
  await undo(page);

  // From faces: the top face of the box of the model, sampled by 4 by 4 faces; the surface stays on its plane.
  await chooseTool(page, 'fromFaces');
  await pickAt(page, MODEL.topFace);
  expect(await pickedNames(page, 'faces')).toHaveLength(1);
  const sampled = await applied(page, 'fromFaces');
  expect(sizes(sampled)).toEqual({ vertices: 25, edges: 40, faces: 16 });
  expect(euler(sampled)).toBe(1);
  expect(Math.abs((sampled.surface.top ?? 0) - MODEL_BOX_HEIGHT)).toBeLessThan(SURFACE_REACH);
});

test('[sweep] a circle is carried along a path, with and without a second rail', async ({ page, kernel }) => {
  test.setTimeout(COMPLEX_TEST);
  await buildModel(page, appUrl(kernel));
  await openSubdTab(page);
  await chooseTool(page, 'sweep');
  await pickAt(page, MODEL.circle);
  await activateField(page, 'Path');
  await pickAt(page, MODEL.path);
  expect(await pickedNames(page, 'profiles')).toEqual([await curveAt(page, MODEL.circle)]);
  expect(await pickedNames(page, 'path')).toEqual([await curveAt(page, MODEL.path)]);
  // 8 faces round the circle and 8 along the path: an open tube as high as the path.
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  const plain = await applied(page, 'sweep');
  expect(sizes(plain)).toEqual({ vertices: 72, edges: 136, faces: 64 });
  expect(euler(plain)).toBe(0);
  expect(Math.abs((plain.surface.top ?? 0) - PATH_LENGTH)).toBeLessThan(SURFACE_REACH);
  await undo(page);

  // With the rail: the mark is a point picked on the rail where the circle lies at the start of the path; until it is
  // picked, the page builds nothing.
  await chooseTool(page, 'sweep');
  await pickAt(page, MODEL.circle);
  await activateField(page, 'Path');
  await pickAt(page, MODEL.path);
  await activateField(page, 'Second rail');
  await pickAt(page, MODEL.rail);
  expect(await pickedNames(page, 'rail')).toEqual([await curveAt(page, MODEL.rail)]);
  await expect(page.getByRole('button', { name: 'Apply', exact: true })).toBeDisabled();
  await activateField(page, 'Point on the rail');
  await pickAt(page, [MODEL.rail[0], 0, MARK_ABOVE_END]);
  await expect(page.getByRole('button', { name: 'Apply', exact: true })).toBeEnabled();
  const railed = await applied(page, 'sweep');
  expect(sizes(railed)).toEqual(sizes(plain));
  // The profile lies where the mark is on the rail, which is a millimetre from its foot: the tube is as much short of the
  // path's end, and as far again as the rule lets it be off.
  expect(Math.abs((railed.surface.top ?? 0) - PATH_LENGTH)).toBeLessThan(MARK_ABOVE_END + SURFACE_REACH);
});

/** The cage the tests of Pull and Match start from: a plane of 20 mm by 20 mm, at a height above the plane Top. */
async function planeAbove(page: Page, height: number): Promise<CageState> {
  await openSubdTab(page);
  await chooseTool(page, 'plane');
  await typeValue(page, 'Offset from the plane', String(height));
  await applyTool(page);
  return cage(page);
}

test('[pull] the vertices of a plane are pulled onto a face and onto a body of the model', async ({ page, kernel }) => {
  test.setTimeout(COMPLEX_TEST);
  await buildModel(page, appUrl(kernel));
  // The plane lies 20 mm above the plane Top, 10 mm over the top of the box of the model, which is as wide as the plane.
  const plane = await planeAbove(page, 20);
  expect(plane.vertices.every((vertex) => vertex.position[2] === 20)).toBe(true);
  await selectElements(
    page,
    plane.vertices.map((vertex) => ({ kind: 'vertex', number: vertex.number })),
  );
  const onTop = (state: CageState, height: number): void => {
    for (const vertex of plane.vertices) {
      const [x, y, z] = positionOf(state, { kind: 'vertex', number: vertex.number });
      expect([x, y]).toEqual([vertex.position[0], vertex.position[1]]);
      expect(z).toBeCloseTo(height, DIGITS);
    }
  };

  // Onto the picked face: the cage points move down to it.
  await chooseTool(page, 'pull');
  await pickAt(page, MODEL.topFace);
  expect(await pickedNames(page, 'faces')).toHaveLength(1);
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  const onFace = await applied(page, 'pull');
  onTop(onFace, MODEL_BOX_HEIGHT);
  expect(onFace.surface.signature).not.toBe(plane.surface.signature);
  expect(Math.abs((onFace.surface.top ?? 0) - MODEL_BOX_HEIGHT)).toBeLessThan(SURFACE_REACH);

  // With an offset along the normal of the face, 2 mm off it.
  await endTool(page);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(plane));
  await selectElements(
    page,
    plane.vertices.map((vertex) => ({ kind: 'vertex', number: vertex.number })),
  );
  await chooseTool(page, 'pull');
  await pickAt(page, MODEL.topFace);
  await typeValue(page, 'Offset from the target', '2');
  onTop(await applied(page, 'pull'), MODEL_BOX_HEIGHT + 2);

  // Onto the body of a picked face, so that their surface points lie on it: the same plane, here.
  await endTool(page);
  await undo(page);
  await selectElements(
    page,
    plane.vertices.map((vertex) => ({ kind: 'vertex', number: vertex.number })),
  );
  await chooseTool(page, 'pull');
  await activateField(page, 'Bodies');
  await pickAt(page, MODEL.topFace);
  expect(await pickedNames(page, 'bodies')).toHaveLength(1);
  await chooseOption(page, 'Put on the target', 'The surface point of the vertex');
  const onBody = await applied(page, 'pull');
  for (const vertex of plane.vertices) {
    expect(positionOf(onBody, { kind: 'vertex', number: vertex.number })[2]).toBeCloseTo(MODEL_BOX_HEIGHT, DIGITS);
  }
});

test('[match] a chain of a plane is matched to an edge of the model, kept with the feature, listed, removed and kept through Finish', async ({
  page,
  kernel,
}) => {
  test.setTimeout(COMPLEX_TEST);
  await buildModel(page, appUrl(kernel));
  const plane = await planeAbove(page, 0);
  // The chain along the front edge of the plane, from left to right.
  const chain = [-10, 0, 10].map((x) => vertexAtPoint(plane, [x, -MODEL_BOX_HALF, 0]));
  await selectElements(page, chain);
  await chooseTool(page, 'match');
  // The target is the front edge of the top of the box of the model, 10 mm above the chain.
  await pickAt(page, MODEL.topFrontEdge);
  expect(await pickedNames(page, 'target')).toHaveLength(1);
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  // The kernel measured how far the boundary of the surface lies from the target, and the page shows it.
  await expect.poll(() => deviation(page)).not.toBeNull();
  await expect(page.getByText('Largest deviation', { exact: true })).toBeVisible();
  const g0 = await applied(page, 'match');
  for (const vertex of chain) {
    const [, y, z] = positionOf(g0, vertex);
    expect([y, z].map((value) => Math.round(value * 1e3) / 1e3)).toEqual([-MODEL_BOX_HALF, MODEL_BOX_HEIGHT]);
  }
  expect(await deviation(page)).toBeLessThan(MATCHED);
  // Not kept with the feature: no entry in the list.
  expect(g0.matches).toEqual([]);
  await expect(page.getByText('Matches', { exact: true })).toHaveCount(0);

  // G1 asks for the face beside the target, and an edge of a box has two: refused with a text, and no preview of the
  // values before stays shown beside it.
  await endTool(page);
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(plane));
  await selectElements(page, chain);
  await chooseTool(page, 'match');
  await pickAt(page, MODEL.topFrontEdge);
  await expect.poll(async () => (await cage(page)).previewing).toBe(true);
  await chooseOption(page, 'Continuity', 'G1, tangent');
  await expect(page.getByRole('alert')).toContainText('The surface beside');
  await expect.poll(async () => (await cage(page)).previewing).toBe(false);
  expect(fingerprint(await cage(page))).toBe(fingerprint(plane));

  // Kept: one entry with the chain, G0 and the target, which can be removed as one step of the history.
  await chooseOption(page, 'Continuity', 'G0, position');
  await setFlag(page, 'Keep with the feature', true);
  const kept = await applied(page, 'match');
  expect(kept.matches).toHaveLength(1);
  expect(kept.matches[0]).toMatchObject({ chain: chain.map((vertex) => vertex.number), continuity: 'g0' });
  expect(kept.matches[0]?.target).toHaveLength(1);
  const entry = page.locator('[data-match="0"]');
  await openSection(page, 'Matches');
  await expect(entry).toContainText('G0');
  await endTool(page);
  await entry.getByRole('button', { name: 'Remove the match', exact: true }).click();
  await settled(page);
  const removed = await cage(page);
  expect(removed.matches).toEqual([]);
  expect(fingerprint(removed)).toBe(fingerprint(kept));
  await undo(page);
  expect((await cage(page)).matches).toHaveLength(1);

  // The match stays with the feature: Finish writes it, and the cage opened again has it.
  await choose(page, 'finishSubd');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const finished = await snapshot(page);
  expect(finished.features.at(-1)).toMatchObject({ type: 'subd', status: 'ok' });
  await page.locator('.tree-row', { hasText: 'SubD' }).first().dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  expect((await cage(page)).matches).toHaveLength(1);
});

/** How far a matched chain may lie from the line it was matched to, and the deviation measured, in mm. */
const MATCHED = 1e-3;

test('[history] undo and redo go back and forth, Finish makes the body, Edit SubD opens it again, and Cancel drops the edits', async ({
  page,
  kernel,
}) => {
  test.setTimeout(LONG_TEST);
  const box = await startBox(page, kernel);
  const top = faceAtCentre(box, [5, 5, 20]);

  // Undo and redo, by the buttons of the toolbar and by the shortcuts.
  const extruded = await runTool(page, 'extrude', [top]);
  await endTool(page);
  expect(extruded.after).toMatchObject({ canUndo: true, canRedo: false });
  await page.getByRole('button', { name: 'Undo', exact: true }).click();
  await settled(page);
  const undone = await cage(page);
  expect(fingerprint(undone)).toBe(fingerprint(box));
  expect(undone.canRedo).toBe(true);
  await page.getByRole('button', { name: 'Redo', exact: true }).click();
  await settled(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(extruded.after));
  await undo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
  await redo(page);
  expect(fingerprint(await cage(page))).toBe(fingerprint(extruded.after));
  // A new edit after an undo ends the line of what can be redone.
  await undo(page);
  expect((await cage(page)).canRedo).toBe(true);
  await runTool(page, 'flip', [top]);
  expect((await cage(page)).canRedo).toBe(false);
  await endTool(page);
  await undo(page);

  // Finish: the cage is a solid body of the part, and the feature is in the tree.
  await selectElements(page, []);
  await choose(page, 'finishSubd');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  const finished = await snapshot(page);
  expect(finished.features.map((feature) => [feature.type, feature.status])).toEqual([['subd', 'ok']]);
  expect(finished.bodies).toBe(1);
  expect(await page.evaluate(() => window.purrametric?.store.getState().views.Main.bodies[0]?.solid)).toBe(true);

  // Edit SubD: with the feature selected in the tree the command opens its cage, as it was finished, without a history.
  await page.locator('.tree-row', { hasText: 'SubD' }).first().click();
  await openSubdTab(page);
  await choose(page, 'editSubd');
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  const reopened = await cage(page);
  expect(fingerprint(reopened)).toBe(fingerprint(box));
  expect(reopened.canUndo).toBe(false);

  // Cancel: what was edited is dropped, and the part is as it was.
  await runTool(page, 'extrude', [faceAtCentre(reopened, [5, 5, 20])]);
  expect(sizes(await cage(page))).not.toEqual(sizes(box));
  await endTool(page);
  await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('model');
  expect((await snapshot(page)).features.map((feature) => feature.type)).toEqual(['subd']);
  await page.locator('.tree-row', { hasText: 'SubD' }).first().dblclick();
  await expect.poll(async () => (await snapshot(page)).mode).toBe('subd');
  expect(fingerprint(await cage(page))).toBe(fingerprint(box));
});
