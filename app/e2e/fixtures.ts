// The fixtures of the end-to-end tests: which kernel the page talks to and how it renders, reading what the store holds
// (the part as the kernel reported it, the main view's bodies and faces, the part as a document) through the app the
// build for the tests exposes, and opening and downloading part files as a user does.
import { expect as baseExpect, type FileChooser, type Locator, type Page, test as base } from '@playwright/test';

import type { AppHandle } from '../apps/web/src/debug-handle';
import { EVALUATE_SETTINGS_KEY } from '../packages/ui/src/evaluate/settings';

/**
 * The options of a test: which kernel its project uses (the WebAssembly module in a worker, or the native kernel over
 * HTTP), and how the page renders the faces. A page renders them basic, as a user on a software GPU would set it, unless
 * the test checks their shading and asks for `full`.
 */
export interface TestOptions {
  readonly kernel: 'wasm' | 'http';
  readonly rendering: 'full' | 'basic';
}

/** The tests, with the kernel of their project, on pages that start with the rendering of the test. */
export const test = base.extend<TestOptions>({
  kernel: ['wasm', { option: true }],
  rendering: ['basic', { option: true }],
  page: async ({ page, rendering }, provide) => {
    // Kept as the user's setting before the page first loads; a page that loads again keeps what it stored itself.
    await page.addInitScript(
      ({ key, chosen }) => {
        if (window.localStorage.getItem(key) === null) {
          window.localStorage.setItem(key, JSON.stringify({ display: { rendering: chosen } }));
        }
      },
      { key: EVALUATE_SETTINGS_KEY, chosen: rendering },
    );
    await provide(page);
  },
});

/**
 * How long a poll waits before it looks again, in ms: one frame of a 60 Hz display. The page changes what a test waits
 * for at most once per animation frame, so a test goes on within a frame of the event; Playwright's own intervals grow
 * from 100 ms to a second, which a test waits for at every poll that does not hold at once.
 */
const POLL_INTERVAL = 16;

/** Playwright's assertions, with polls that look again every `POLL_INTERVAL` ms unless a poll names its own intervals. */
export const expect = baseExpect.configure({});
const poll = expect.poll.bind(expect);
expect.poll = (generator, messageOrOptions) =>
  poll(
    generator,
    typeof messageOrOptions === 'string'
      ? { message: messageOrOptions, intervals: [POLL_INTERVAL] }
      : { intervals: [POLL_INTERVAL], ...messageOrOptions },
  );

/**
 * Waits until the kernel has answered everything sent so far and the page shows it: the page has passed two animation
 * frames, in the first of which the app hands the answers to the viewer, and in the second the viewer paints what the
 * UI hits (the model's draw may still wait for a slow GPU).
 */
export async function settled(page: Page): Promise<void> {
  await expect.poll(async () => (await snapshot(page)).busy).toBe(false);
  await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))));
}

/**
 * Waits until the view shows what the page was told: the kernel answered (see `settled`), and the viewer drew it with
 * every program it needs compiled and no draw held back (see `Viewer.drawn`). A picture of the view that a test
 * compares is taken after it.
 */
export async function viewShown(page: Page): Promise<void> {
  await settled(page);
  await expect.poll(() => page.evaluate(() => window.purrametricViewer?.drawn() ?? false)).toBe(true);
}

/**
 * What `read` finds, once it finds something. For what a page holds only while the answer to its preview is there: the
 * page may ask for a preview it shows once more in finer meshes, at any time after the part opened, and holds none of
 * the answer until the next one comes. So a test takes the value from the read that found it and does not read again.
 */
export async function awaited<T>(read: () => Promise<T | null>): Promise<T> {
  const values: T[] = [];
  await expect
    .poll(async () => {
      const value = await read();
      if (value !== null) values.push(value);
      return values.length;
    })
    .toBeGreaterThan(0);
  const [value] = values;
  if (value === undefined) throw new Error('the poll ends with a value');
  return value;
}

/** The address of the app for a kernel. */
export function appUrl(kernel: TestOptions['kernel']): string {
  return kernel === 'http' ? '/?kernel=http' : '/?kernel=worker';
}

/** Chooses a preview mode on the open page of a feature, by the label the list shows in English. */
export async function choosePreviewMode(page: Page, label: 'None' | 'Ghost' | 'Full'): Promise<void> {
  await page.getByRole('combobox', { name: 'Preview', exact: true }).click();
  await page.getByRole('option', { name: label, exact: true }).click();
}

/** The command toolbar's bar. */
const BAR = '.cmdmgr';

/** The button of a command on the bar, which only exists while the panel of the command promotes it. */
function promotedButton(page: Page, command: string): Locator {
  return page.locator(`${BAR} [data-command="${command}"]`);
}

/**
 * Opens the menu of the panel that holds a command, and resolves with the command's item in it. The menu is opened by
 * Enter on the focused name of the panel, which waits for no frame of the page: a click first waits until the button
 * has stood still for two frames, and a page that draws on the processor (SwiftShader) can take seconds for one frame
 * while it draws a new kind of content for the first time, longer than a poll that opens the menu again and again waits.
 *
 * # Preconditions
 * The command is on the open tab; no menu is open.
 */
async function openMenuOf(page: Page, command: string): Promise<Locator> {
  await page.locator(`${BAR} .cm-panel-label[data-commands~="${command}"]`).press('Enter');
  return page.locator(`${BAR} .ctx-menu [data-command="${command}"]`);
}

/**
 * Clicks a command of the command toolbar by its id: its button if its panel promotes it, else its item in the panel's
 * menu, which this opens.
 *
 * # Preconditions
 * The command is on the open tab.
 */
export async function choose(page: Page, command: string): Promise<void> {
  const button = promotedButton(page, command);
  if ((await button.count()) > 0) {
    await button.click();
  } else {
    await (await openMenuOf(page, command)).click();
  }
}

/**
 * Runs a command of the menu File of the title bar by its label, as a user does: opens the menu, waits until the item
 * of the command is enabled and clicks it. The menu is opened by Enter on its focused name, for the reason `openMenuOf`
 * gives.
 *
 * # Preconditions
 * No menu is open.
 */
export async function fileCommand(page: Page, label: string): Promise<void> {
  await page.getByRole('button', { name: 'File', exact: true }).press('Enter');
  const item = page
    .getByRole('menu', { name: 'File', exact: true })
    .getByRole('menuitem', { name: label, exact: true });
  await expect(item).not.toHaveAttribute('aria-disabled', 'true');
  await item.click();
}

/**
 * Whether a command of the command toolbar is enabled now: that of its button or of its item in the menu of its panel,
 * which is opened for the look and closed again.
 *
 * # Preconditions
 * The command is on the open tab; no menu is open.
 */
export async function isEnabled(page: Page, command: string): Promise<boolean> {
  const button = promotedButton(page, command);
  if ((await button.count()) > 0) {
    return button.isEnabled();
  }
  const item = await openMenuOf(page, command);
  const disabled = await item.getAttribute('aria-disabled');
  await page.keyboard.press('Escape');
  await expect(page.locator(`${BAR} .ctx-menu`)).toHaveCount(0);
  return disabled !== 'true';
}

/**
 * Chooses a file in the library's dialog as a user does, through its "Open file…", without waiting for what the page
 * does with it: a file the page does not send to the kernel (one the kernel of the earlier application does not take)
 * is chosen so.
 *
 * # Preconditions
 * No menu is open.
 */
export async function chooseFile(page: Page, files: Parameters<FileChooser['setFiles']>[0]): Promise<void> {
  const chooser = page.waitForEvent('filechooser');
  await fileCommand(page, 'Open…');
  await page.getByRole('button', { name: 'Open file…', exact: true }).click();
  await (await chooser).setFiles(files);
}

/**
 * Opens a part or assembly through the library's file chooser. After the kernel accepts the file the store
 * installs a new document object, even when reopening the same file with the same name.
 *
 * # Preconditions
 * The page exposes the app and the file opens successfully. For a rejected file use `chooseFile`.
 */
export async function openFile(page: Page, files: Parameters<FileChooser['setFiles']>[0]): Promise<void> {
  const before = await page.evaluateHandle(() => window.purrametric?.store.getState().document);
  try {
    await chooseFile(page, files);
    await expect
      .poll(() => before.evaluate((previous) => window.purrametric?.store.getState().document !== previous))
      .toBe(true);
  } finally {
    await before.dispose();
  }
}

/**
 * Downloads the part, which has a name, into `file`, and resolves with the name the browser was offered for it.
 *
 * # Preconditions
 * The part has a name; an unnamed one is named first in a dialog.
 */
export async function downloadPart(page: Page, file: string): Promise<string> {
  const download = page.waitForEvent('download');
  await fileCommand(page, 'Download');
  const done = await download;
  await done.saveAs(file);
  return done.suggestedFilename();
}

/** How far either side of the middle of the view a scan for an object probes, in pixels. */
const SCAN_REACH = 320;

/** The distance between two probes of a scan for an area, a region or a face, in pixels. */
export const AREA_SCAN_STEP = 6;

/**
 * The distance between two probes of a scan for a curve, in pixels: a curve is hovered only within a few pixels of
 * it, so the probes lie closer than those for an area.
 */
export const CURVE_SCAN_STEP = 2;

/**
 * Moves the pointer over the view, probe by probe every `step` pixels, until it hovers the object named `name`;
 * resolves with where.
 *
 * # Preconditions
 * The page runs a build that exposes the app, with a live viewport; the object can be hovered now (a page that takes picks
 * hovers only what its active field takes).
 */
export async function pointAtObject(
  page: Page,
  name: number,
  step = AREA_SCAN_STEP,
): Promise<{ readonly x: number; readonly y: number }> {
  const found = await page.evaluate(
    ({ reach, pace, target }) => {
      const app = window.purrametric;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const bounds = overlay.getBoundingClientRect();
      for (let dy = -reach; dy <= reach; dy += pace) {
        for (let dx = -reach; dx <= reach; dx += pace) {
          const at = { x: bounds.x + bounds.width / 2 + dx, y: bounds.y + bounds.height / 2 + dy };
          overlay.dispatchEvent(
            new PointerEvent('pointermove', { bubbles: true, pointerId: 1, clientX: at.x, clientY: at.y }),
          );
          if (app.store.getState().hover === target) return at;
        }
      }
      return null;
    },
    { reach: SCAN_REACH, pace: step, target: name },
  );
  if (found === null) throw new Error(`the object ${name} in the view`);
  return found;
}

/**
 * How far beside a probe a scan for a marker probes again, in pixels: farther than an edge or a curve is hovered (5 and
 * 6 pixels), within the reach of a tag (17 pixels), so that only the area of a marker, not the line of its object,
 * hovers its object at all four probes beside.
 */
const MARKER_PROBE_PX = 10;

/**
 * Moves the pointer over the view, probe by probe every `step` pixels, until it lies on the marker of a page that
 * stands for the object named `name` (e.g. the tag of a piece of a boundary at its middle): where the object is
 * hovered also `MARKER_PROBE_PX` to the left, the right, above and below; resolves with where.
 *
 * # Preconditions
 * The page runs a build that exposes the app, with a live viewport; the open page shows a marker for the object, whose area
 * reaches `MARKER_PROBE_PX` beyond its point (a tag, not a knob).
 */
export async function pointAtMarker(
  page: Page,
  name: number,
  step = CURVE_SCAN_STEP,
): Promise<{ readonly x: number; readonly y: number }> {
  const found = await page.evaluate(
    ({ reach, pace, beside, target }) => {
      const app = window.purrametric;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const bounds = overlay.getBoundingClientRect();
      const hovers = (x: number, y: number) => {
        overlay.dispatchEvent(new PointerEvent('pointermove', { bubbles: true, pointerId: 1, clientX: x, clientY: y }));
        return app.store.getState().hover === target;
      };
      for (let dy = -reach; dy <= reach; dy += pace) {
        for (let dx = -reach; dx <= reach; dx += pace) {
          const at = { x: bounds.x + bounds.width / 2 + dx, y: bounds.y + bounds.height / 2 + dy };
          const around = [
            [beside, 0],
            [-beside, 0],
            [0, beside],
            [0, -beside],
          ] as const;
          if (hovers(at.x, at.y) && around.every(([x, y]) => hovers(at.x + x, at.y + y))) return at;
        }
      }
      return null;
    },
    { reach: SCAN_REACH, pace: step, beside: MARKER_PROBE_PX, target: name },
  );
  if (found === null) throw new Error(`the marker of the object ${name} in the view`);
  return found;
}

/** Picks the object named `name` in the view by clicking where the pointer hovers it (see `pointAtObject`). */
export async function clickObject(page: Page, name: number, step = AREA_SCAN_STEP): Promise<void> {
  const at = await pointAtObject(page, name, step);
  await page.mouse.click(at.x, at.y);
}

/**
 * Picks the first of the objects named `names` that the view shows, by clicking where the pointer hovers it: e.g. a
 * face of a body whose other faces lie behind it.
 */
export async function clickFirstShown(page: Page, names: readonly number[]): Promise<void> {
  for (const name of names) {
    // One after the other: the first object the pointer can hover is taken, and the others are not tried.
    // oxlint-disable-next-line no-await-in-loop
    const at = await pointAtObject(page, name).catch(() => null);
    if (at !== null) {
      // oxlint-disable-next-line no-await-in-loop
      await page.mouse.click(at.x, at.y);
      return;
    }
  }
  throw new Error('one of the objects in the view');
}

/**
 * The bodies of the main view in its order, each with whether it is a solid and with its faces.
 *
 * # Preconditions
 * The page runs a build that exposes the app (a development build, or the one for the tests).
 */
export function bodies(page: Page): Promise<readonly { readonly solid: boolean; readonly faces: readonly number[] }[]> {
  return page.evaluate(() =>
    (window.purrametric?.store.getState().views.Main.bodies ?? []).map((body) => ({
      solid: body.solid,
      faces: [...body.faces],
    })),
  );
}

/** Moves the captured pointer to the upper or lower quarter of a feature row. */
export async function moveToFeature(page: Page, index: number, after = false): Promise<void> {
  const bounds = await page.locator(`[data-feature-index="${index}"] .tree-row`).boundingBox();
  if (!bounds) {
    throw new Error('the feature row is visible');
  }
  await page.mouse.move(bounds.x + bounds.width / 2, bounds.y + bounds.height * (after ? 0.75 : 0.25));
}

/** Starts a drag on the rollback bar as a user would, retaining the button until the caller releases it. */
export async function startDrag(page: Page, bar: Locator): Promise<void> {
  const bounds = await bar.boundingBox();
  if (!bounds) {
    throw new Error('the rollback bar is visible');
  }
  await page.mouse.move(bounds.x + bounds.width / 2, bounds.y + bounds.height / 2);
  await page.mouse.down();
}

/** What a test reads of the store: plain data, so that it crosses from the page to the test. */
export interface Snapshot {
  readonly connection: string;
  readonly mode: string;
  readonly busy: boolean;
  readonly features: readonly {
    readonly type: string;
    readonly status: string;
    /** The base plane of a sketch feature. */
    readonly plane: string | null;
    /** The blind length of a one-sided extrusion. */
    readonly length: number | null;
    /** Whether the feature's sketch is hidden. */
    readonly hidden: boolean;
  }[];
  readonly bodies: number;
  readonly faces: number;
  readonly facesOfBodies: number;
  readonly regions: readonly number[];
  readonly selection: readonly number[];
  /** The largest z of every point of the main view's meshes. */
  readonly top: number | null;
  /** The status of the preview of the page that is open. */
  readonly preview: string | null;
  readonly previewFaces: number;
  readonly sketchRegions: number;
  readonly notices: readonly string[];
  /** The name of the part, and whether the browser's library holds it under that name. */
  readonly document: { readonly name: string | null; readonly stored: boolean };
}

/**
 * The store's state as a snapshot.
 *
 * # Preconditions
 * The page runs a build that exposes the app (a development build, or the one for the tests).
 */
export function snapshot(page: Page): Promise<Snapshot> {
  return page.evaluate((): Snapshot => {
    const app: AppHandle | undefined = window.purrametric;
    if (!app) {
      throw new Error('the build for the tests exposes the app');
    }
    const state = app.store.getState();
    const main = state.views.Main;
    return {
      connection: state.connection.status,
      mode: state.mode.kind,
      busy: state.busy !== null,
      features: (state.part?.features ?? []).map((feature) => ({
        type: feature.spec.type,
        status: feature.status.type,
        plane:
          feature.spec.type === 'sketch' && feature.spec.placement.type === 'base'
            ? feature.spec.placement.plane
            : null,
        length:
          feature.spec.type === 'extrude' &&
          feature.spec.extent.type === 'oneSide' &&
          feature.spec.extent.end.type === 'blind'
            ? feature.spec.extent.end.length
            : null,
        hidden: feature.hidden,
      })),
      bodies: main.bodies.length,
      faces: main.faces.size,
      facesOfBodies: main.bodies.reduce((sum, body) => sum + body.faces.length, 0),
      regions: main.sketches.flatMap((sketch) => sketch.regions.map((region) => region.name)),
      selection: [...state.selection],
      top: [...main.faces.values()].reduce<number | null>((top, mesh) => {
        // Positions are `x, y, z` per point: z is the third of every three numbers.
        const coordinates = 3;
        const z0 = 2;
        let highest = top;
        for (let z = z0; z < mesh.positions.length; z += coordinates) {
          const value = mesh.positions[z] ?? Number.NEGATIVE_INFINITY;
          highest = highest === null ? value : Math.max(highest, value);
        }
        return highest;
      }, null),
      preview: state.mode.kind === 'editFeature' ? state.mode.draft.preview.status : null,
      previewFaces: state.views.Preview.faces.size,
      sketchRegions: state.sketch?.regions.length ?? 0,
      notices: state.notices.map((notice) => notice.message.kind),
      document: { name: state.document.name, stored: state.document.stored },
    };
  });
}
