// @vitest-environment jsdom
// An open Surface Sketch in the shell: it opens wrapped on its Faces, Unwrap lays them into the flat and Wrap puts them
// back, and wrapped the pointer is found on the Faces, on the turn it went to.
import { cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import {
  renderShell,
  SURFACE_AROUND,
  SURFACE_HEIGHT,
  surfaceSketchAnswer,
  ViewerDouble,
} from '../../components/shell.fixture';
import { type MessageKey, translate } from '../../i18n/i18n';

afterEach(cleanup);

function t(key: MessageKey): string {
  return translate('en', key);
}

/** The curved face of the test part, on which the Surface Sketch lies. */
const CURVED = 15;

/** The planar face of the test part, beside it. */
const PLANAR = 13;

/** Where the camera looked from before Unwrap: not where the viewer double starts. */
const LOOKED_FROM = { orientation: [0, 0.6, 0, 0.8], target: [1, 2, 3], height: 40 } as const;

/** Opens the sketch of the test part as a Surface Sketch on the curved face, with a viewer double. */
async function openSurfaceSketch() {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], viewer, answer: surfaceSketchAnswer });
  fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
  await waitFor(() => expect(rendered.app.store.getState().flat).not.toBeNull());
  const overlay = rendered.container.querySelector('canvas.overlay');
  if (!(overlay instanceof HTMLElement)) {
    throw new Error('the viewport has an overlay canvas');
  }
  return { ...rendered, viewer, overlay };
}

/** The view of the model before the sketch as the viewer double was given it last. */
function shownBase(viewer: ViewerDouble) {
  const base = viewer.views.at(-1)?.Base;
  if (!base) {
    throw new Error('the viewer was given views');
  }
  return base;
}

/** The button of a command in the command toolbar. */
function commandButton(label: MessageKey): HTMLElement {
  const [button] = screen.getAllByRole('button', { name: t(label) });
  if (button === undefined) {
    throw new Error(`no button ${label}`);
  }
  return button;
}

/** The coordinates the status line shows for the pointer, as it shows them for the position `(x, y)`. */
function coordinates(x: number, y: number): string {
  return translate('en', 'status.coordinates', { x, y });
}

/** The coordinates the status line shows now. */
function shownCoordinates(container: HTMLElement): string | null | undefined {
  return container.querySelector('.st-coords')?.textContent;
}

/** Moves the pointer over the view, where the viewer double finds the curved face at `point`, in its triangle 0. */
function moveOver(viewer: ViewerDouble, overlay: HTMLElement, point: readonly [number, number, number]): void {
  viewer.face = { name: CURVED, point: [...point], triangle: 0 };
  fireEvent.pointerMove(overlay, { clientX: 300, clientY: 300 });
}

/**
 * Lets the camera turn the Faces under the resting pointer, a frame for each of `frames`: in each the viewer double finds
 * the curved face at the point of the main turn at `x` along it, in its triangle 0, and the pointer is then expected on
 * the turn given. One frame after the other, since each pointer is found from where the one before left it.
 */
async function turnUnder(
  viewer: ViewerDouble,
  container: HTMLElement,
  frames: readonly (readonly [number, number])[],
): Promise<void> {
  const [frame, ...rest] = frames;
  if (frame === undefined) {
    return;
  }
  const [x, turn] = frame;
  viewer.face = { name: CURVED, point: [x, 0, 0.1], triangle: 0 };
  viewer.requestRender();
  await waitFor(() => expect(shownCoordinates(container)).toBe(coordinates(x + turn * SURFACE_AROUND, 0.1)));
  await turnUnder(viewer, container, rest);
}

describe('a Surface Sketch wrapped', () => {
  it('opens on its Faces as their laid meshes have them, with the rest of the model faded', async () => {
    const { viewer } = await openSurfaceSketch();
    const base = shownBase(viewer);
    const face = base.faces.get(CURVED);
    // The two triangles of the laid mesh, at its four corners; the planar face as it is.
    expect(face?.triangles).toEqual(new Uint32Array([0, 1, 2, 0, 2, 3]));
    expect(face?.positions).toEqual(new Float32Array([0, 0, 0, 4, 0, 0, 4, 0, 2, 0, 0, 2]));
    expect(face?.sideNormals).toHaveLength(18);
    expect(base.faces.get(PLANAR)?.triangles).toHaveLength(0);
    const faded = viewer.emphasis.find((set) => set.emphasis === 'faded')?.names;
    expect(faded).toContain(PLANAR);
    expect(faded).not.toContain(CURVED);
    expect(commandButton('command.unwrap').hasAttribute('disabled')).toBe(false);
    expect(commandButton('command.wrap').hasAttribute('disabled')).toBe(true);
  });

  it('finds the pointer at the place in the flat of the point of the Faces under it, and nothing off them', async () => {
    const { viewer, overlay, container } = await openSurfaceSketch();
    // The triangle 0 runs from (0, 0) over (4, 0) to (4, 2), in space as in the flat with z for y.
    moveOver(viewer, overlay, [1.5, 0, 0.25]);
    expect(shownCoordinates(container)).toBe(coordinates(1.5, 0.25));
    viewer.face = null;
    fireEvent.pointerMove(overlay, { clientX: 310, clientY: 300 });
    expect(shownCoordinates(container)).toBe('');
  });

  it('keeps the pointer on the turn it went to, also while the camera moves under it', async () => {
    const { viewer, overlay, container } = await openSurfaceSketch();
    moveOver(viewer, overlay, [1.5, 0, 0.25]);
    moveOver(viewer, overlay, [3, 0, 0.25]);
    expect(shownCoordinates(container)).toBe(coordinates(3, 0.25));
    // On across the cut at 4: the point at 0.5 of the main turn lies nearest as its copy one turn on.
    moveOver(viewer, overlay, [0.5, 0, 0.1]);
    expect(shownCoordinates(container)).toBe(coordinates(0.5 + SURFACE_AROUND, 0.1));
    // The camera turns the Faces under the resting pointer back, frame by frame a quarter turn, from the turn 1 once
    // around to the turn −1. A step further back would reach the turn −2, which the sketch does not list (nothing
    // drawn reaches it): the pointer stays on the turn −1, and from there goes on again.
    const frames: readonly (readonly [number, number])[] = [
      [3.5, 0],
      [2.5, 0],
      [1.5, 0],
      [0.5, 0],
      [3.5, -1],
      [2.5, -1],
      [1.5, -1],
      [0.5, -1],
      [3.5, -1],
      [0.5, 0],
    ];
    await turnUnder(viewer, container, frames);
  });

  it('starts from the origin: a point first found takes the turn nearest it, the shorter way', async () => {
    const { viewer, overlay, container } = await openSurfaceSketch();
    // 3.5 lies 0.5 from the origin as its copy a turn back.
    moveOver(viewer, overlay, [3.5, 0, 0.25]);
    expect(shownCoordinates(container)).toBe(coordinates(3.5 - SURFACE_AROUND, 0.25));
  });
});

describe('Unwrap and Wrap', () => {
  it('lay the Faces into the plane of the sketch and look at them, and turn back to where the camera was', async () => {
    const { viewer } = await openSurfaceSketch();
    viewer.cameraState = LOOKED_FROM;
    const looks = viewer.calls.filter((call) => call === 'lookAt').length;
    fireEvent.click(commandButton('command.unwrap'));
    await waitFor(() => expect(shownBase(viewer).faces.size).toBe(1));
    // In the flat, which lies in the plane z = 0 of the sketch, the rest of the model hidden.
    expect(shownBase(viewer).faces.get(CURVED)?.positions).toEqual(
      new Float32Array([0, 0, 0, SURFACE_AROUND, 0, 0, SURFACE_AROUND, SURFACE_HEIGHT, 0, 0, SURFACE_HEIGHT, 0]),
    );
    expect(viewer.calls.filter((call) => call === 'lookAt')).toHaveLength(looks + 1);
    expect(commandButton('command.unwrap').hasAttribute('disabled')).toBe(true);
    // The camera looked at the flat meanwhile.
    viewer.cameraState = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 10 };
    fireEvent.click(commandButton('command.wrap'));
    await waitFor(() => expect(shownBase(viewer).faces.get(PLANAR)).toBeDefined());
    expect(viewer.calls).toContain('turnTo');
    expect(viewer.cameraState).toEqual(LOOKED_FROM);
    expect(shownBase(viewer).faces.get(CURVED)?.positions).toEqual(
      new Float32Array([0, 0, 0, 4, 0, 0, 4, 0, 2, 0, 0, 2]),
    );
    expect(commandButton('command.wrap').hasAttribute('disabled')).toBe(true);
  });

  it('do not take the pointer on the Faces unwrapped: it lies in the plane of the sketch', async () => {
    const { viewer, overlay, container } = await openSurfaceSketch();
    fireEvent.click(commandButton('command.unwrap'));
    await waitFor(() => expect(shownBase(viewer).faces.size).toBe(1));
    // The viewer double finds the plane of the sketch at the screen position itself, whatever face it hits.
    viewer.face = { name: CURVED, point: [1.5, 0, 0.25], triangle: 0 };
    fireEvent.pointerMove(overlay, { clientX: 2, clientY: 1 });
    expect(shownCoordinates(container)).not.toBe(coordinates(1.5, 0.25));
  });

  it('end with the sketch: it closes wrapped, the camera back where it was, and opens wrapped again', async () => {
    const { viewer, app } = await openSurfaceSketch();
    viewer.cameraState = LOOKED_FROM;
    fireEvent.click(commandButton('command.unwrap'));
    await waitFor(() => expect(shownBase(viewer).faces.size).toBe(1));
    viewer.cameraState = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 10 };
    fireEvent.click(commandButton('command.finishSketch'));
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('model'));
    expect(viewer.cameraState).toEqual(LOOKED_FROM);
    fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('sketch'));
    await waitFor(() => expect(shownBase(viewer).faces.get(PLANAR)).toBeDefined());
    expect(commandButton('command.unwrap').hasAttribute('disabled')).toBe(false);
  });
});
