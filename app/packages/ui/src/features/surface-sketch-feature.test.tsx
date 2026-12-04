// @vitest-environment jsdom
// The Surface Sketch in the UI: where its command starts it and where its origin lies, the field of its Faces with the
// Face of the origin that stays, the Faces it offers and adds along smooth Edges, the rest of the model faded, and the
// Faces the kernel refuses, which the page does not take.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { Request } from '@purrametric/protocol';
import { cleanup, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, renderShell, SMOOTH_FACES, ViewerDouble } from '../components/shell.fixture';
import { type MessageKey, translate } from '../i18n/i18n';
import type { SpecOf } from './feature-module';
import { FEATURES } from './registry';
import { surfaceSketchOn } from './surface-sketch-feature';

afterEach(cleanup);

/** A text in the language these tests render in. */
function t(key: MessageKey): string {
  return translate('en', key);
}

/** The curved face and the planar face of the test part, which join along a smooth edge (see `SMOOTH_FACES`). */
const CURVED = 15;
const PLANAR = 13;

/** The module of the Surface Sketch. */
const MODULE = FEATURES.surfaceSketch;

/** The field of its Faces. */
const [FACES_FIELD] = MODULE.fields({
  type: 'surfaceSketch',
  faces: [],
  origin: { type: 'near', face: 0, point: [0, 0, 0] },
});

/** A Surface Sketch on `faces` with its origin near (1, 2, 3) on the Face at `origin` among them. */
function onFaces(faces: readonly number[], origin = 0): SpecOf<'surfaceSketch'> {
  return { type: 'surfaceSketch', faces, origin: { type: 'near', face: origin, point: [1, 2, 3] } };
}

/** The overlay canvas of the shell, which takes the pointer of the 3D view. */
function overlayOf(container: HTMLElement): HTMLElement {
  const overlay = container.querySelector('canvas.overlay');
  if (!(overlay instanceof HTMLElement)) {
    throw new Error('the viewport has an overlay canvas');
  }
  return overlay;
}

/** A right click that does not move, which opens the context menu of the 3D view. */
function rightClick(overlay: HTMLElement): void {
  fireEvent.pointerDown(overlay, { button: 2, clientX: 10, clientY: 10 });
  fireEvent.pointerUp(overlay, { button: 2, clientX: 10, clientY: 10 });
}

/** A click of the 3D view on what the viewer double hits. */
function click(overlay: HTMLElement): void {
  fireEvent.pointerDown(overlay, { button: 0, clientX: 300, clientY: 300 });
}

/** The parameters of the open page. */
function draftSpec(app: ReturnType<typeof renderShell>['app']) {
  const { mode } = app.store.getState();
  if (mode.kind !== 'editFeature') {
    throw new Error('a page is open');
  }
  return mode.draft.spec;
}

/** The names of an emphasis the viewer double was given last. */
function emphasized(viewer: ViewerDouble, emphasis: string): readonly number[] | undefined {
  return viewer.emphasis.find((set) => set.emphasis === emphasis)?.names;
}

/** Opens the page of a new Surface Sketch on the curved face from the context menu of the 3D view. */
async function openedOnCurved(answering: (request: Request) => ScriptedAnswer = answer) {
  const viewer = new ViewerDouble();
  const rendered = renderShell({ viewer, languages: ['en'], answer: answering });
  await screen.findByText(`${t('token.Sketch')} 1`);
  const overlay = overlayOf(rendered.container);
  viewer.hit = { kind: 'face', name: CURVED, point: [1, 2, 3] };
  rightClick(overlay);
  fireEvent.click(screen.getByRole('menuitem', { name: t('token.SurfaceSketch') }));
  await screen.findByRole('listbox', { name: t('surfaceSketch.faces') });
  return { ...rendered, viewer, overlay };
}

describe('surfaceSketchOn', () => {
  it('starts on a face that is not planar, at the point where it was hit', () => {
    const { app } = renderShell();
    return waitFor(() => {
      const state = app.store.getState();
      expect(state.views.Main.faces.size).toBe(2);
      expect(surfaceSketchOn(state, { kind: 'face', name: CURVED, point: [1, 2, 3] })).toEqual(onFaces([CURVED]));
      // A planar face takes a sketch in its plane; a face without the point, another object or nothing takes none.
      expect(surfaceSketchOn(state, { kind: 'face', name: PLANAR, point: [1, 2, 3] })).toBeNull();
      expect(surfaceSketchOn(state, { kind: 'face', name: CURVED })).toBeNull();
      expect(surfaceSketchOn(state, { kind: 'edge', name: 16, point: [1, 2, 3] })).toBeNull();
      expect(surfaceSketchOn(state, { kind: 'face', name: 99, point: [1, 2, 3] })).toBeNull();
      expect(surfaceSketchOn(state, null)).toBeNull();
    });
  });
});

/** A click of the field of the Faces on the face `name`, hit at `point` if given, as the state of the shell has it. */
function pick(spec: SpecOf<'surfaceSketch'>, name: number, point?: readonly [number, number, number]) {
  const state = renderShell().app.store.getState();
  return FACES_FIELD?.pick(spec, point === undefined ? { kind: 'face', name } : { kind: 'face', name, point }, state);
}

describe('the field of the Faces', () => {
  it('places the origin where the first face was hit, and adds the faces after it', () => {
    const empty: SpecOf<'surfaceSketch'> = { ...onFaces([]), origin: { type: 'near', face: 0, point: [0, 0, 0] } };
    expect(pick(empty, CURVED, [4, 5, 6])).toEqual({
      ...empty,
      faces: [CURVED],
      origin: { type: 'near', face: 0, point: [4, 5, 6] },
    });
    // Without the point there is no origin: the first face does not fit.
    expect(pick(empty, CURVED)).toBeNull();
    expect(pick(onFaces([CURVED]), PLANAR)).toEqual(onFaces([CURVED, PLANAR]));
    expect(
      FACES_FIELD?.pick(onFaces([CURVED]), { kind: 'edge', name: 16 }, renderShell().app.store.getState()),
    ).toBeNull();
  });

  it('removes a face, counting the face of the origin among those that remain, but keeps the face of the origin', () => {
    // The origin on the second of three faces: removing the first moves it to the first place.
    expect(pick(onFaces([PLANAR, CURVED, 7], 1), PLANAR)).toEqual(onFaces([CURVED, 7], 0));
    expect(pick(onFaces([PLANAR, CURVED, 7], 1), 7)).toEqual(onFaces([PLANAR, CURVED], 1));
    // The face of the origin stays: a click on it does not fit, and removing it leaves the parameters as they are.
    const held = onFaces([PLANAR, CURVED], 1);
    expect(pick(held, CURVED)).toBeNull();
    expect(FACES_FIELD?.remove(held, { kind: 'name', name: CURVED })).toBe(held);
    expect(FACES_FIELD?.remove(held, { kind: 'name', name: PLANAR })).toEqual(onFaces([CURVED], 0));
    expect(FACES_FIELD?.renamed(held, (name) => name + 100)).toEqual(onFaces([PLANAR + 100, CURVED + 100], 1));
  });

  it('is neither previewed nor complete without faces, and the kernel decides the rest', () => {
    expect(MODULE.previewable(onFaces([]))).toBe(false);
    expect(MODULE.complete(onFaces([]))).toBe(false);
    expect(MODULE.previewable(onFaces([CURVED]))).toBe(true);
    expect(MODULE.complete(onFaces([CURVED]))).toBe(true);
    expect(MODULE.kernelDecides).toBe(true);
    expect(MODULE.focus?.(onFaces([CURVED, PLANAR]))).toEqual([CURVED, PLANAR]);
  });
});

describe('the page of a Surface Sketch', () => {
  it('starts from the context menu of a curved face, with the origin where the menu was opened', async () => {
    const { app, transport } = await openedOnCurved();
    expect(draftSpec(app)).toEqual(onFaces([CURVED]));
    await waitFor(() =>
      expect(transport.requestsOf('preview').at(-1)?.edit).toMatchObject({ spec: onFaces([CURVED]) }),
    );
    // A planar face offers a sketch in its plane, not on the face.
    await app.actions.cancelFeature();
    const viewer = new ViewerDouble();
    cleanup();
    const again = renderShell({ viewer, languages: ['en'] });
    await screen.findByText(`${t('token.Sketch')} 1`);
    viewer.hit = { kind: 'face', name: PLANAR, point: [0, 0, 0] };
    rightClick(overlayOf(again.container));
    expect(screen.getByRole('menuitem', { name: t('token.Sketch') })).toBeDefined();
    expect(screen.queryByRole('menuitem', { name: t('token.SurfaceSketch') })).toBeNull();
  });

  it('asks for a face from the Sketch tab, and the first face clicked places the origin', async () => {
    const viewer = new ViewerDouble();
    const { app, container } = renderShell({ viewer, languages: ['en'] });
    await screen.findByText(`${t('token.Sketch')} 1`);
    fireEvent.click(screen.getByRole('tab', { name: t('tab.sketch') }));
    fireEvent.click(screen.getByRole('button', { name: t('token.SurfaceSketch') }));
    expect(await screen.findByText(t('surfaceSketch.facesHint'))).toBeDefined();
    expect(draftSpec(app)).toMatchObject({ type: 'surfaceSketch', faces: [] });
    // Without faces the page cannot be confirmed.
    for (const ok of screen.getAllByRole('button', { name: t('common.ok') })) {
      expect(ok.hasAttribute('disabled')).toBe(true);
    }
    viewer.hit = { kind: 'face', name: CURVED, point: [4, 5, 6] };
    click(overlayOf(container));
    expect(draftSpec(app)).toEqual({ ...onFaces([CURVED]), origin: { type: 'near', face: 0, point: [4, 5, 6] } });
  });

  it('outlines the faces it can take next while its field is active, and fades the rest of the model', async () => {
    expect(SMOOTH_FACES).toEqual([CURVED, PLANAR]);
    const { viewer } = await openedOnCurved();
    await waitFor(() => expect(emphasized(viewer, 'offered')).toEqual([PLANAR]));
    expect(emphasized(viewer, 'faded')).toEqual([PLANAR]);
    expect(emphasized(viewer, 'selected')).toEqual([CURVED]);
  });

  it('adds the faces joined along smooth edges, and keeps the face of the origin', async () => {
    const { app, transport } = await openedOnCurved();
    fireEvent.click(screen.getByRole('button', { name: t('surfaceSketch.addTangentFaces') }));
    await waitFor(() => expect(draftSpec(app)).toEqual(onFaces([CURVED, PLANAR])));
    expect(transport.requestsOf('smoothNeighbours')).toContainEqual({
      type: 'smoothNeighbours',
      feature: null,
      faces: [CURVED],
    });
    // The face of the origin has no button that removes it; the face added has one.
    const items = within(screen.getByRole('listbox', { name: t('surfaceSketch.faces') })).getAllByRole('option');
    expect(items.map((item) => within(item).queryByRole('button', { name: t('pm.removeItem') }) !== null)).toEqual([
      false,
      true,
    ]);
  });

  it('keeps its faces when the kernel refuses them, says why and marks the face it names', async () => {
    const refusal = { code: 'Parameter.NotTangent', objects: [PLANAR], numbers: [], position: null };
    const refusing = (request: Request): ScriptedAnswer =>
      request.body.type === 'preview' &&
      request.body.edit.type === 'insert' &&
      request.body.edit.spec.type === 'surfaceSketch' &&
      request.body.edit.spec.faces.includes(PLANAR)
        ? { kind: 'failed', error: { type: 'refused', error: refusal } }
        : answer(request);
    const { app, viewer, overlay, container } = await openedOnCurved(refusing);
    await waitFor(() => {
      const { mode } = app.store.getState();
      expect(mode.kind === 'editFeature' && mode.draft.preview.status).toBe('shown');
    });
    viewer.hit = { kind: 'face', name: PLANAR, point: [7, 8, 9] };
    click(overlay);
    await waitFor(() => expect(emphasized(viewer, 'error')).toEqual([PLANAR]));
    expect(draftSpec(app)).toEqual(onFaces([CURVED]));
    // The error of the page, not a toast of the test part.
    expect(container.querySelector('.pm-error')?.textContent).toBe(
      'End face of Extrude 1 is not joined to the other faces tangentially. Choose faces that are.',
    );
  });
});
