// @vitest-environment jsdom
// An open Surface Sketch in the shell: it opens wrapped on its Faces, Unwrap moves them into the flat and Wrap moves them
// back, frame by frame, and wrapped the pointer is found on the Faces, on the turn it went to.
import { cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { Request } from '@purrametric/protocol';

import {
  barCommand,
  commandEnabled,
  type EnvironmentDouble,
  renderShell,
  SURFACE_AROUND,
  SURFACE_HEIGHT,
  STRAINED_ANGLES,
  STRAINED_CHANGES,
  STRAINED_LENGTHS,
  strainedSurfaceSketchAnswer,
  surfaceSketchAnswer,
  ViewerDouble,
} from '../../components/shell.fixture';
import { type MessageKey, translate } from '../../i18n/i18n';
import { SHADOW_FADE_MS, UNWRAP_MOVE_MS } from './unwrap-motion';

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
async function openSurfaceSketch(answer: (request: Request) => ScriptedAnswer = surfaceSketchAnswer) {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ languages: ['en'], viewer, answer });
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

/** The button of a command anywhere in the shell, else its item in the menu of its panel in the command toolbar. */
function commandButton(label: MessageKey): HTMLElement {
  const [button] = screen.queryAllByRole('button', { name: t(label) });
  return button ?? barCommand(t(label));
}

/** Whether the command of the button `label` is disabled now; a menu that is opened for the look is closed again. */
function disabledCommand(label: MessageKey): boolean {
  const [button] = screen.queryAllByRole('button', { name: t(label) });
  return button ? button.hasAttribute('disabled') : !commandEnabled(t(label));
}

/** Whether the command of the button `label` has a button anywhere in the shell. */
function offered(label: MessageKey): boolean {
  return screen.queryAllByRole('button', { name: t(label) }).length > 0;
}

/** The commands of the buttons in the corner of the 3D view, from the top. */
function inCorner(container: HTMLElement): readonly (string | null)[] {
  return [...container.querySelectorAll('.corner button')].map((button) => button.getAttribute('data-command'));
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
    expect(disabledCommand('command.unwrap')).toBe(false);
    expect(offered('command.wrap')).toBe(false);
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

/** The points of the curved face the view shows, `x, y, z` per corner. */
function curvedPositions(viewer: ViewerDouble): readonly number[] {
  return Array.from(shownBase(viewer).faces.get(CURVED)?.positions ?? []);
}

/**
 * Where the kernel of the test puts the corners of the curved face at the stage `stage`, as the view gets them: from
 * the face, in the plane y = 0, straight into the plane z = 0 of the sketch.
 */
function atStage(stage: number): readonly number[] {
  const [w, h] = [SURFACE_AROUND, SURFACE_HEIGHT];
  const corners = [
    [0, 0],
    [w, 0],
    [w, h],
    [0, h],
  ] as const;
  return Array.from(new Float32Array(corners.flatMap(([x, y]) => [x, stage * y, (1 - stage) * y])));
}

/** Draws the next frame `elapsed` milliseconds after the one before, and waits until the view shows `expected`. */
async function frameShowing(environment: EnvironmentDouble, elapsed: number, expected: () => void): Promise<void> {
  environment.frame(elapsed);
  await waitFor(expected);
}

/**
 * Unwraps the open sketch frame by frame: the Faces leave the model at the stage 0 (the rest of it hidden), are
 * halfway at half the time, arrive in the flat, and then the shadows fade in, after which Wrap can start.
 */
async function unwrap(viewer: ViewerDouble, environment: EnvironmentDouble): Promise<void> {
  fireEvent.click(commandButton('command.unwrap'));
  expect(offered('command.unwrap')).toBe(false);
  expect(disabledCommand('command.wrap')).toBe(true);
  await frameShowing(environment, 0, () => {
    expect(shownBase(viewer).faces.size).toBe(1);
    expect(curvedPositions(viewer)).toEqual(atStage(0));
  });
  // Eased: halfway in time is halfway along.
  await frameShowing(environment, UNWRAP_MOVE_MS / 2, () => expect(curvedPositions(viewer)).toEqual(atStage(0.5)));
  const looks = viewer.calls.filter((call) => call === 'lookAt').length;
  await frameShowing(environment, UNWRAP_MOVE_MS / 2, () =>
    expect(curvedPositions(viewer)).toEqual([
      0,
      0,
      0,
      SURFACE_AROUND,
      0,
      0,
      SURFACE_AROUND,
      SURFACE_HEIGHT,
      0,
      0,
      SURFACE_HEIGHT,
      0,
    ]),
  );
  // Arrived, the camera turns to look at the flat; from the next frame on the shadows fade in, and only then can Wrap
  // start.
  expect(viewer.calls.filter((call) => call === 'lookAt')).toHaveLength(looks + 1);
  environment.frame(0);
  environment.frame(SHADOW_FADE_MS / 2);
  expect(disabledCommand('command.wrap')).toBe(true);
  await frameShowing(environment, SHADOW_FADE_MS / 2, () => expect(disabledCommand('command.wrap')).toBe(false));
}

/** The kernel of the test, but refusing every stage, as for Faces it cannot bend. */
function refusingStages(request: Request): ScriptedAnswer {
  return request.body.type === 'unwrapStage'
    ? { kind: 'failed', error: { type: 'wrongState', code: 'SurfaceSketchOpen' } }
    : surfaceSketchAnswer(request);
}

describe('Unwrap and Wrap', () => {
  it('move the Faces into the plane of the sketch and look at them, and back to where the camera was', async () => {
    const { viewer, environment, transport } = await openSurfaceSketch();
    viewer.cameraState = LOOKED_FROM;
    await unwrap(viewer, environment);
    expect(transport.requestsOf('unwrapStage').map((request) => request.stage)).toEqual([0, 0.5, 1]);
    // The camera looked at the flat meanwhile. Wrap fades the shadows out first, then turns the camera back as the
    // Faces set out from the flat.
    viewer.cameraState = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 10 };
    fireEvent.click(commandButton('command.wrap'));
    expect(disabledCommand('command.wrap')).toBe(true);
    environment.frame(0);
    expect(viewer.calls).not.toContain('turnTo');
    await frameShowing(environment, SHADOW_FADE_MS, () => expect(viewer.calls).toContain('turnTo'));
    expect(viewer.cameraState).toEqual(LOOKED_FROM);
    await frameShowing(environment, 0, () => expect(curvedPositions(viewer)).toEqual(atStage(1)));
    await frameShowing(environment, UNWRAP_MOVE_MS / 2, () => expect(curvedPositions(viewer)).toEqual(atStage(0.5)));
    // Back on the model: the laid mesh among the other faces, faded, and Unwrap can start again.
    await frameShowing(environment, UNWRAP_MOVE_MS / 2, () =>
      expect(shownBase(viewer).faces.get(PLANAR)).toBeDefined(),
    );
    expect(curvedPositions(viewer)).toEqual([0, 0, 0, 4, 0, 0, 4, 0, 2, 0, 0, 2]);
    expect(transport.requestsOf('unwrapStage').map((request) => request.stage)).toEqual([0, 0.5, 1, 1, 0.5, 0]);
    expect(disabledCommand('command.unwrap')).toBe(false);
    expect(offered('command.wrap')).toBe(false);
  });

  it('share one place in the corner of the view, below the commands that end the sketch', async () => {
    const { container, viewer, environment } = await openSurfaceSketch();
    expect(inCorner(container)).toEqual(['finishSketch', 'cancelSketch', 'unwrap']);
    await unwrap(viewer, environment);
    expect(inCorner(container)).toEqual(['finishSketch', 'cancelSketch', 'wrap']);
  });

  it('find no pointer while the Faces move, and in the flat the pointer lies in the plane of the sketch', async () => {
    const { viewer, overlay, container, environment } = await openSurfaceSketch();
    fireEvent.click(commandButton('command.unwrap'));
    await frameShowing(environment, 0, () => expect(shownBase(viewer).faces.size).toBe(1));
    moveOver(viewer, overlay, [1.5, 0, 0.25]);
    expect(shownCoordinates(container)).toBe('');
    await frameShowing(environment, UNWRAP_MOVE_MS, () => expect(disabledCommand('command.wrap')).toBe(true));
    environment.frame(0);
    await frameShowing(environment, SHADOW_FADE_MS, () => expect(disabledCommand('command.wrap')).toBe(false));
    // The viewer double finds the plane of the sketch at the screen position itself, whatever face it hits.
    viewer.face = { name: CURVED, point: [1.5, 0, 0.25], triangle: 0 };
    fireEvent.pointerMove(overlay, { clientX: 2, clientY: 1 });
    expect(shownCoordinates(container)).not.toBe(coordinates(1.5, 0.25));
    expect(shownCoordinates(container)).not.toBe('');
  });

  it('move straight to the end where the kernel gives no stage', async () => {
    const viewer = new ViewerDouble();
    const { environment, app } = renderShell({ languages: ['en'], viewer, answer: refusingStages });
    fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
    await waitFor(() => expect(app.store.getState().flat).not.toBeNull());
    fireEvent.click(commandButton('command.unwrap'));
    await frameShowing(environment, 0, () => expect(shownBase(viewer).faces.get(PLANAR)).toBeUndefined());
    expect(curvedPositions(viewer)).toEqual([
      0,
      0,
      0,
      SURFACE_AROUND,
      0,
      0,
      SURFACE_AROUND,
      SURFACE_HEIGHT,
      0,
      0,
      SURFACE_HEIGHT,
      0,
    ]);
  });

  it('end with the sketch: it closes wrapped, the camera back where it was, and opens wrapped again', async () => {
    const { viewer, app, environment } = await openSurfaceSketch();
    viewer.cameraState = LOOKED_FROM;
    await unwrap(viewer, environment);
    viewer.cameraState = { orientation: [0, 0, 0, 1], target: [0, 0, 0], height: 10 };
    fireEvent.click(commandButton('command.finishSketch'));
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('model'));
    expect(viewer.cameraState).toEqual(LOOKED_FROM);
    fireEvent.doubleClick(await screen.findByText(`${t('token.Sketch')} 1`));
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('sketch'));
    await waitFor(() => expect(shownBase(viewer).faces.get(PLANAR)).toBeDefined());
    expect(disabledCommand('command.unwrap')).toBe(false);
  });

  it('end with the sketch while the Faces move: no stage is asked for after it closed', async () => {
    const { viewer, app, environment, transport } = await openSurfaceSketch();
    viewer.cameraState = LOOKED_FROM;
    fireEvent.click(commandButton('command.unwrap'));
    await frameShowing(environment, 0, () => expect(curvedPositions(viewer)).toEqual(atStage(0)));
    fireEvent.click(commandButton('command.cancelSketch'));
    await waitFor(() => expect(app.store.getState().mode.kind).toBe('model'));
    const asked = transport.requestsOf('unwrapStage').length;
    environment.frame(UNWRAP_MOVE_MS);
    environment.frame(UNWRAP_MOVE_MS);
    expect(transport.requestsOf('unwrapStage')).toHaveLength(asked);
    expect(viewer.cameraState).toEqual(LOOKED_FROM);
  });
});

describe('the derivations of a Surface Sketch', () => {
  it('convert and offset what is selected of the model, and need no plane; Pierce and Silhouette are not offered', async () => {
    const { app, viewer, overlay, transport } = await openSurfaceSketch();
    // A Face of the sketch, picked where it is seen on the Faces: away from the origin of the sketch.
    viewer.hit = { kind: 'face', name: CURVED, point: [3, 0, 1.5] };
    viewer.face = { name: CURVED, point: [3, 0, 1.5], triangle: 0 };
    fireEvent.pointerDown(overlay, { button: 0, clientX: 300, clientY: 300 });
    expect(app.store.getState().selection).toEqual([CURVED]);
    const convert = commandButton('command.convertEntities');
    await waitFor(() => expect(convert.hasAttribute('disabled')).toBe(false));
    expect(disabledCommand('command.offsetEntities')).toBe(false);
    expect(disabledCommand('command.intersectionPoints')).toBe(true);
    expect(disabledCommand('command.silhouetteEntities')).toBe(true);
    fireEvent.click(convert);
    await waitFor(() => expect(transport.requestsOf('editSketch')).toHaveLength(1));
    expect(transport.requestsOf('editSketch')[0]?.ops).toEqual([
      { type: 'derive', kind: { type: 'convert' }, sources: [CURVED], construction: false },
    ]);
  });
});

/** Opens the strained sketch and unwraps it, so that its Faces rest in the flat. */
async function unwrapped() {
  const opened = await openSurfaceSketch(strainedSurfaceSketchAnswer);
  await unwrap(opened.viewer, opened.environment);
  return opened;
}

/** Whether the command of the button `label` is disabled. */
function off(label: MessageKey): boolean {
  return disabledCommand(label);
}

describe('the strain tint of a Surface Sketch', () => {
  it('is offered only in the flat of a strained sketch, and off until chosen', async () => {
    const { viewer, environment } = await openSurfaceSketch(strainedSurfaceSketchAnswer);
    // Wrapped, there is no flat to tint.
    expect(off('command.strainTint')).toBe(true);
    await unwrap(viewer, environment);
    expect(off('command.strainTint')).toBe(false);
    expect(off('command.strainTintAngles')).toBe(true);
    expect(viewer.analysis).toBeNull();
    expect(screen.queryByRole('figure', { name: t('strain.legend') })).toBeNull();
  });

  it('is not offered where the flat changes no length', async () => {
    const { viewer, environment } = await openSurfaceSketch();
    await unwrap(viewer, environment);
    expect(off('command.strainTint')).toBe(true);
  });

  it('tints the Faces by the changes of lengths, scaled to the largest, with a legend that names it', async () => {
    const { viewer } = await unwrapped();
    fireEvent.click(commandButton('command.strainTint'));
    await waitFor(() => expect(viewer.analysis?.kind).toBe('strain'));
    expect(viewer.analysis).toEqual({
      kind: 'strain',
      quantity: 'length',
      largest: STRAINED_LENGTHS,
      values: new Map([[CURVED, new Float32Array(STRAINED_CHANGES)]]),
    });
    const legend = screen.getByRole('figure', { name: t('strain.legend') });
    expect(legend.textContent).toContain(t('strain.legend.length'));
    expect(legend.textContent).toContain('2.4 %');
    expect(off('command.strainTintAngles')).toBe(false);
  });

  it('switches between lengths and angles, each scaled to its own largest change', async () => {
    const { viewer } = await unwrapped();
    fireEvent.click(commandButton('command.strainTint'));
    fireEvent.click(commandButton('command.strainTintAngles'));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ kind: 'strain', quantity: 'angle' }));
    expect(viewer.analysis).toMatchObject({ largest: STRAINED_ANGLES });
    expect(screen.getByRole('figure', { name: t('strain.legend') }).textContent).toContain('1.3°');
    fireEvent.click(commandButton('command.strainTintAngles'));
    await waitFor(() => expect(viewer.analysis).toMatchObject({ quantity: 'length', largest: STRAINED_LENGTHS }));
  });

  it('is removed by turning it off', async () => {
    const { viewer } = await unwrapped();
    fireEvent.click(commandButton('command.strainTint'));
    await waitFor(() => expect(viewer.analysis).not.toBeNull());
    fireEvent.click(commandButton('command.strainTint'));
    await waitFor(() => expect(viewer.analysis).toBeNull());
    expect(screen.queryByRole('figure', { name: t('strain.legend') })).toBeNull();
    expect(off('command.strainTintAngles')).toBe(true);
  });

  it('is off again after Wrap and Unwrap', async () => {
    const { viewer, environment } = await unwrapped();
    fireEvent.click(commandButton('command.strainTint'));
    await waitFor(() => expect(viewer.analysis).not.toBeNull());
    fireEvent.click(commandButton('command.wrap'));
    environment.frame(0);
    await frameShowing(environment, SHADOW_FADE_MS, () => expect(viewer.calls).toContain('turnTo'));
    // Wrap moves the Faces back, and the tint with the flat is gone.
    await frameShowing(environment, 0, () => expect(viewer.analysis).toBeNull());
    await frameShowing(environment, UNWRAP_MOVE_MS / 2, () => expect(curvedPositions(viewer)).toEqual(atStage(0.5)));
    await frameShowing(environment, UNWRAP_MOVE_MS / 2, () =>
      expect(shownBase(viewer).faces.get(PLANAR)).toBeDefined(),
    );
    await unwrap(viewer, environment);
    expect(viewer.analysis).toBeNull();
  });
});
