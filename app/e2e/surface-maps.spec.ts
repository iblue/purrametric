// What the curvature map and the zebra stripes show at a pixel is the surface there, not the triangles it is drawn with:
// the colours of the page against the curvatures and the normals the kernel computes at the points under the pixels, on
// a surface whose curvature runs up and down within a triangle of the display mesh. A zoom brings finer meshes; the
// faces keep their colours until those of the finer meshes are there.
import { readFile } from 'node:fs/promises';

import type { Page } from '@playwright/test';
import type { CameraState, Vec3 } from '@purrametric/viewer/api';

import { DEFAULT_EVALUATE_SETTINGS } from '../packages/ui/src/evaluate/settings';
import { cameraBasis } from '../packages/viewer/src/camera/camera';
import { curvaturePosition } from '../packages/viewer/src/render/curvature';
import { stripeAxis } from '../packages/viewer/src/render/face-analysis';
import { CURVATURE_RAMP, ZEBRA_DARK, ZEBRA_LIGHT } from '../packages/viewer/src/render/palette';

import { appUrl, awaited, choose, expect, snapshot, test, viewShown } from './fixtures';

/** One sheet, a surface that fills the bend of a groove: a net of 31 by 24 control points. */
const PART = new URL('files/fill-in-the-bend-of-a-groove.part.json', import.meta.url);

/** Looks at the sheet, which takes most of the view. */
const CAMERA: CameraState = { orientation: [0.4596, 0.1825, 0.3208, 0.8078], target: [12.3, -46.7, 37], height: 36 };

/** The factor of the zoom, over several steps of the quality of the meshes. */
const ZOOM = 8;

/** The distance between two pixels compared, in pixels. */
const PIXEL_STEP = 36;

/** How far around a pixel, in pixels, only the face may be: its edges are drawn over it, some pixels wide. */
const CLEAR_PX = 5;

/** The least number of pixels compared, so that a view beside the sheet does not pass. */
const LEAST_PIXELS = 150;

/** How far a colour may lie from the curvature of the surface at its pixel, as a share of the range of the colours. */
const CURVATURE_LIMIT = 0.01;

/** The most stripes the page takes, over which an error of the normals shows most. */
const STRIPES = 64;

/** How far a stripe may lie from where the normals of the surface put it, as a share of a stripe. */
const STRIPE_LIMIT = 0.01;

/** A pixel of the view on the sheet: its colour, and the surface under it as the kernel knows it. */
interface Sample {
  readonly color: Vec3;
  readonly mean: number;
  /** The normal of the surface in the axes of the view (right, up, towards the viewer), on the side that is seen. */
  readonly normal: Vec3;
}

declare global {
  interface Window {
    /** Called after every callback of an animation frame. */
    afterFrame?: (() => void) | undefined;
    /** The answer with the map and the meshes a picture is taken of (see `mapOfMeshes`). */
    pictured?: object | undefined;
  }
}

function dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** Opens the sheet with the Evaluate tab chosen and looks at it. */
async function openSheet(page: Page, kernel: 'wasm' | 'http'): Promise<void> {
  await page.goto(appUrl(kernel));
  await expect.poll(async () => (await snapshot(page)).connection).toBe('ready');
  const content = await readFile(PART);
  await page.getByRole('tab', { name: 'Evaluate', exact: true }).click();
  await page.evaluate((text) => window.purrametric?.actions.openPart(text, 'sheet'), content.toString());
  await expect.poll(async () => (await snapshot(page)).faces).toBe(1);
  await page.evaluate((camera) => window.purrametricViewer?.setCamera(camera), CAMERA);
}

/** Remembers the map the view shows as the one pictured, once it is the map of the meshes the store holds. */
async function mapOfMeshes(page: Page): Promise<void> {
  await expect
    .poll(() =>
      page.evaluate(() => {
        const { evaluations, views } = window.purrametric?.store.getState() ?? {};
        const shown = (evaluations?.curvatureMap ?? evaluations?.normalMap)?.shown;
        window.pictured = shown?.views.Main === views?.Main ? (shown ?? undefined) : undefined;
        return window.pictured !== undefined;
      }),
    )
    .toBe(true);
}

/**
 * Pixels all over the sheet, away from its edges and from what lies over the view. The colours are those of a picture,
 * the points under them are asked of the view after it: where the meshes changed in between, both are taken again.
 */
async function samples(page: Page): Promise<Sample[]> {
  await expect.poll(() => page.evaluate(() => window.purrametricViewer?.moving())).toBe(false);
  return awaited(() => samplesOfPicture(page));
}

/** The `samples` of one picture; none if the meshes of the view changed since. */
async function samplesOfPicture(page: Page): Promise<Sample[] | null> {
  await mapOfMeshes(page);
  await viewShown(page);
  const image = (await page.screenshot()).toString('base64');
  const found = await page.evaluate(
    async ({ png, step, clear }) => {
      const app = window.purrametric;
      const viewer = window.purrametricViewer;
      const overlay = document.querySelector('section.viewport canvas.overlay');
      if (!app || !viewer || !(overlay instanceof HTMLCanvasElement)) throw new Error('the live viewport');
      const response = await fetch(`data:image/png;base64,${png}`);
      const bitmap = await createImageBitmap(await response.blob());
      const context = new OffscreenCanvas(bitmap.width, bitmap.height).getContext('2d');
      if (!context) throw new Error('a canvas for the picture');
      context.drawImage(bitmap, 0, 0);
      const bounds = overlay.getBoundingClientRect();
      // The browser puts the canvas on whole pixels of the screen, its own pixels one to one.
      const [left, top] = [Math.round(bounds.left), Math.round(bounds.top)];
      const pixels = [];
      for (let y = clear; y < overlay.height - clear; y += step) {
        for (let x = clear; x < overlay.width - clear; x += step) {
          const around = [
            [0, 0],
            [clear, 0],
            [-clear, 0],
            [0, clear],
            [0, -clear],
          ].map(([dx = 0, dy = 0]) =>
            document.elementFromPoint(left + x + dx, top + y + dy) === overlay
              ? viewer.faceAt({ x: x + dx + 0.5, y: y + dy + 0.5 })
              : null,
          );
          const [hit] = around;
          if (!hit || around.includes(null)) continue;
          const [r = 0, g = 0, b = 0] = context.getImageData(left + x, top + y, 1, 1).data;
          pixels.push({ hit, color: [r, g, b] });
        }
      }
      const { evaluations, views } = app.store.getState();
      const shown = (evaluations.curvatureMap ?? evaluations.normalMap)?.shown;
      if (!shown || shown !== window.pictured || shown.views.Main !== views.Main) return null;
      const known = [];
      for (const { hit, color } of pixels) {
        const point: [number, number, number] = [hit.point[0], hit.point[1], hit.point[2]];
        // One after the other: the app keeps the answer to the last question of a kind.
        // oxlint-disable-next-line no-await-in-loop
        await app.actions.evaluate('curvatureAt', { type: 'curvatureAt', view: 'Main', face: hit.name, point });
        const answer = app.store.getState().evaluations.curvatureAt?.value?.curvature;
        if (!answer) throw new Error('the curvature under a pixel');
        known.push({ color, mean: answer.mean, d1: answer.d1, d2: answer.d2 });
      }
      return known;
    },
    { png: image, step: PIXEL_STEP, clear: CLEAR_PX },
  );
  if (found === null) return null;
  const { right, up, back } = cameraBasis(CAMERA);
  const white = 255;
  return found.map(({ color: [r = 0, g = 0, b = 0], mean, d1, d2 }) => {
    const n = cross(d1, d2);
    const side = dot(n, back) < 0 ? -1 : 1;
    return {
      color: [r / white, g / white, b / white],
      mean,
      normal: [side * dot(n, right), side * dot(n, up), side * dot(n, back)],
    };
  });
}

/** The ramp of the curvature map in steps of a two-thousandth, each a colour of length 1. */
const RAMP: readonly Vec3[] = Array.from({ length: 2001 }, (_, k) => {
  const s = (k / 2000) * (CURVATURE_RAMP.length - 1);
  const i = Math.min(Math.floor(s), CURVATURE_RAMP.length - 2);
  const [from, to] = [CURVATURE_RAMP[i], CURVATURE_RAMP[i + 1]];
  if (from === undefined || to === undefined) throw new Error('the stops of the ramp');
  const mix = (c: 0 | 1 | 2) => from[c] + (to[c] - from[c]) * (s - i);
  const length = Math.hypot(mix(0), mix(1), mix(2));
  return [mix(0) / length, mix(1) / length, mix(2) / length];
});

/** Where a colour lies on the ramp, in [0, 1]; the shading of the map scales a colour and keeps its place. */
function placeOnRamp(color: Vec3): number {
  let [best, place] = [Number.NEGATIVE_INFINITY, 0];
  for (const [k, step] of RAMP.entries()) {
    const likeness = dot(color, step);
    if (likeness > best) {
      [best, place] = [likeness, k / (RAMP.length - 1)];
    }
  }
  return place;
}

/** The light of the view, towards which the zebra shader leaves a colour as it is, in the axes of the view. */
const VIEW_LIGHT: Vec3 = [-0.35, 0.55, 0.75];

/** The share of its colour that the zebra shader leaves a face turned away from that light. */
const LEAST_SHADE = 0.78;

/** How far a tone may lie from that of a stripe and be the stripe's: the rounding of a byte and of the normal. */
const TONE_LIMIT = 0.02;

/** The factor on the colour of a stripe where the surface has the normal `n` in the axes of the view. */
function shade(n: Vec3): number {
  const towards = dot(n, VIEW_LIGHT) / Math.hypot(...VIEW_LIGHT);
  return LEAST_SHADE + (1 - LEAST_SHADE) * (0.5 + 0.5 * towards);
}

/**
 * How far `place`, counted in stripes, lies from the light half around every whole number, or from the dark half between
 * them; 0 within it.
 */
function shiftInto(tone: 'light' | 'dark', place: number): number {
  const fromLight = Math.abs(place - Math.round(place));
  const edge = (1 - DEFAULT_EVALUATE_SETTINGS.zebra.width) / 2;
  return Math.max(0, tone === 'light' ? fromLight - edge : edge - fromLight);
}

test('a curvature map shows the curvature of the surface at every pixel', async ({ page, kernel }) => {
  await openSheet(page, kernel);
  await choose(page, 'curvature');
  await page.getByLabel('Quantity', { exact: true }).selectOption({ label: 'Mean' });
  const pixels = await samples(page);
  expect(pixels.length).toBeGreaterThan(LEAST_PIXELS);
  const ranges = await page.evaluate(() => window.purrametric?.store.getState().evaluations.curvatureMap?.value?.map);
  if (!ranges) throw new Error('the map');
  const [min, max] = ranges.ranges.mean;
  const misses = pixels.map(({ color, mean }) =>
    Math.abs(placeOnRamp(color) - (curvaturePosition(mean, 'mean', { min, max }) ?? 0)),
  );
  expect(Math.max(...misses)).toBeLessThan(CURVATURE_LIMIT);
});

test('zebra stripes lie where the normals of the surface put them', async ({ page, kernel }) => {
  await openSheet(page, kernel);
  await choose(page, 'zebra');
  await page.getByLabel('Number of stripes', { exact: true }).fill(String(STRIPES));
  const pixels = await samples(page);
  expect(pixels.length).toBeGreaterThan(LEAST_PIXELS);
  // The room the sheet mirrors stands in the world; the light of the view shades its stripes.
  const { right, up, back } = cameraBasis(CAMERA);
  const axis = stripeAxis(
    { ...DEFAULT_EVALUATE_SETTINGS.zebra, kind: 'zebra', normals: new Map() },
    { right, up, back },
  );
  const misses = pixels.flatMap(({ color, normal }) => {
    const shown = (color[1] / shade(normal) - ZEBRA_DARK[1]) / (ZEBRA_LIGHT[1] - ZEBRA_DARK[1]);
    // An edge of a stripe runs through the pixel: how far it lies from the middle is not in the colour alone.
    if (shown > TONE_LIMIT && shown < 1 - TONE_LIMIT) return [];
    // The view direction mirrored at the surface, 2 (n · z) n − z, in the axes of the view.
    const [x, y, z] = normal;
    const mirrored: Vec3 = [2 * z * x, 2 * z * y, 2 * z * z - 1];
    const along = dot(mirrored, [dot(axis, right), dot(axis, up), dot(axis, back)]);
    const place = (Math.asin(Math.min(1, Math.max(-1, along))) * STRIPES) / Math.PI;
    return [shiftInto(shown < TONE_LIMIT ? 'dark' : 'light', place)];
  });
  // Of the pixels some lie on an edge, most in one stripe.
  expect(misses.length).toBeGreaterThan(pixels.length / 2);
  expect(Math.max(...misses)).toBeLessThan(STRIPE_LIMIT);
});

test('a zoom leaves no frame without the colours of the map', async ({ page, kernel }) => {
  await page.addInitScript(() => {
    const request = window.requestAnimationFrame.bind(window);
    window.requestAnimationFrame = (callback) =>
      request((time) => {
        callback(time);
        window.afterFrame?.();
      });
  });
  await openSheet(page, kernel);
  await choose(page, 'curvature');
  await expect
    .poll(() => page.evaluate(() => window.purrametric?.store.getState().evaluations.curvatureMap?.value))
    .toBeTruthy();
  await viewShown(page);
  const frames = await page.evaluateHandle(() => {
    const canvas = document.querySelector('section.viewport canvas:not(.overlay)');
    const context = new OffscreenCanvas(9, 9).getContext('2d', { willReadFrequently: true });
    if (!(canvas instanceof HTMLCanvasElement) || !context) throw new Error('the canvas of the model');
    const colors: number[][] = [];
    window.afterFrame = () => {
      context.drawImage(canvas, 0, 0, 9, 9);
      // The middle of the view; black where the model was not drawn in this frame, as the browser clears its canvas.
      const color = [...context.getImageData(4, 4, 1, 1).data].slice(0, 3);
      if (color.some((channel) => channel !== 0)) colors.push(color);
    };
    return colors;
  });
  const triangles = () =>
    page.evaluate(() => {
      const [face] = window.purrametric?.store.getState().views.Main.faces.values() ?? [];
      return face?.triangles.length ?? 0;
    });
  const coarse = await triangles();
  await page.evaluate((camera) => window.purrametricViewer?.setCamera(camera), {
    ...CAMERA,
    height: CAMERA.height / ZOOM,
  });
  await expect.poll(triangles).toBeGreaterThan(coarse);
  await viewShown(page);
  const colors = await frames.jsonValue();
  expect(colors.length).toBeGreaterThan(1);
  // Grey is the colour of a face without values, the only one of the map with channels alike.
  expect(colors.filter(([r = 0, g = 0, b = 0]) => Math.max(r, g, b) - Math.min(r, g, b) < 40)).toEqual([]);
});
