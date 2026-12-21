// @vitest-environment jsdom
// Transform Sketch in the UI: the sketches the commands of a sketch act on, the clipboard and where Paste places a copy,
// the fields, numbers and handles of the page, the Result with the sentence of each choice, the confirmation of what a
// copy does not take over, and a Transform Sketch in the tree.
import type { ScriptedAnswer } from '@purrametric/kernel-client/testing';
import type { CopyLossView, FeatureSpec, Request } from '@purrametric/protocol';
import type { App, AppState } from '@purrametric/store';
import { act, cleanup, fireEvent, screen, waitFor } from '@testing-library/react';
import { afterEach, describe, expect, it } from 'vitest';

import { answer, renderShell } from '../components/shell.fixture';
import { type MessageKey, type MessageParams, translate } from '../i18n/i18n';
import type { SpecOf } from './feature-module';
import { editsSketch, showsSketch } from './hiding';
import { FEATURES } from './registry';
import { featureRow, PLANAR_CURVE, PLANAR_REGION, PLANAR_SKETCH, stateWithSketches, SURFACE_SKETCH } from './testing';
import {
  clipboardSketch,
  NEUTRAL_SKETCH_MOTION,
  newTransformSketch,
  pastedCopy,
  treeNote,
} from './transform-sketch-feature';

afterEach(cleanup);

/** A text in the language these tests render in. */
function t(key: MessageKey, params?: MessageParams): string {
  return translate('en', key, params);
}

/** The module of Transform Sketch. */
const MODULE = FEATURES.transformSketch;

/** The sketch of the test part of the shell, Sketch 1. */
const SKETCH = 10;

type TransformSketchSpec = SpecOf<'transformSketch'>;

/** A Transform Sketch of `source` making `result` where it lies, moving nothing. */
function atSource(source: number, result: TransformSketchSpec['result']): TransformSketchSpec {
  return {
    type: 'transformSketch',
    source,
    result,
    placement: { type: 'source' },
    origin: null,
    axes: 'sketch',
    motion: NEUTRAL_SKETCH_MOTION,
  };
}

/** On Top, not flipped, where the sketch in a plane of the test states lies. */
const TOP = { type: 'plane', placement: { type: 'base', plane: 'Top' }, flip: false } as const;

/** A part of `features` and nothing else, as the state of an app has it. */
function withFeatures(features: ReturnType<typeof featureRow>[]): Pick<AppState, 'part'> {
  return {
    part: {
      features,
      rollback: features.length,
      canUndo: false,
      canRedo: false,
      variables: [],
      appearance: { part: null, features: [], faces: [] },
    },
  };
}

describe('the sketches the commands of a sketch act on', () => {
  it('shows a sketch of its own for a sketch feature, a copy and a linked copy, and edits that of a copy', () => {
    const sketch: FeatureSpec = { type: 'spatialSketch' };
    expect([sketch, atSource(1, 'copy'), atSource(1, 'link')].map(showsSketch)).toEqual([true, true, true]);
    expect(showsSketch(atSource(1, 'move'))).toBe(false);
    expect([sketch, atSource(1, 'copy')].map(editsSketch)).toEqual([true, true]);
    expect([atSource(1, 'link'), atSource(1, 'move')].map(editsSketch)).toEqual([false, false]);
    const plane: FeatureSpec = {
      type: 'plane',
      definition: { type: 'offset', base: { type: 'base', plane: 'Top' }, distance: 5, reverse: false },
      flip: false,
    };
    expect(showsSketch(plane)).toBe(false);
  });
});

/** The choice of the plane or the Face named `reference`. */
function on(reference: number) {
  return { type: 'on', reference } as const;
}

/** Where Paste places a copy of `source` in a part of `features` without a plane pointed at. */
function placed(features: ReturnType<typeof featureRow>[], source: number): TransformSketchSpec['placement'] {
  return pastedCopy({ ...stateWithSketches([]), ...withFeatures(features) }, source, null).placement;
}

describe('a new Transform Sketch, the clipboard and where Paste places a copy', () => {
  it('moves its sketch, and copies a sketch on Faces, which is not moved', () => {
    const state = stateWithSketches([]);
    expect(newTransformSketch(state, PLANAR_SKETCH)).toEqual(atSource(PLANAR_SKETCH, 'move'));
    expect(newTransformSketch(state, SURFACE_SKETCH)).toEqual(atSource(SURFACE_SKETCH, 'copy'));
  });

  it('holds a sketch of the part while the part is the one it was copied in and still has it', () => {
    const state = stateWithSketches([]);
    const clipboard = { sketch: PLANAR_SKETCH, part: state.partNumber };
    expect(clipboardSketch(state, { clipboard })).toBe(PLANAR_SKETCH);
    expect(clipboardSketch(state, { clipboard: null })).toBeNull();
    expect(clipboardSketch({ ...state, partNumber: state.partNumber + 1 }, { clipboard })).toBeNull();
    expect(clipboardSketch(state, { clipboard: { ...clipboard, sketch: 99 } })).toBeNull();
  });

  it('places a copy on the plane the user points at, and else on that of its source', () => {
    const state = stateWithSketches([]);
    expect(pastedCopy(state, PLANAR_SKETCH, null)).toEqual({ ...atSource(PLANAR_SKETCH, 'copy'), placement: TOP });
    expect(pastedCopy(state, PLANAR_SKETCH, { kind: 'basePlane', plane: 'Front' })).toEqual({
      ...atSource(PLANAR_SKETCH, 'copy'),
      placement: { type: 'plane', placement: { type: 'base', plane: 'Front' }, flip: false },
    });
    expect(pastedCopy(state, SURFACE_SKETCH, null)).toEqual(atSource(SURFACE_SKETCH, 'copy'));
  });

  it('places a copy of a sketch in space in space, whatever plane the user points at', () => {
    const state: AppState = { ...stateWithSketches([]), ...withFeatures([featureRow(1, { type: 'spatialSketch' })]) };
    const inSpace = { ...atSource(1, 'copy'), placement: { type: 'space' } };
    expect(pastedCopy(state, 1, { kind: 'basePlane', plane: 'Front' })).toEqual(inSpace);
  });

  it('places a copy where its source lies if that lies on a Face or was moved, and else needs nothing of it', () => {
    const plane = featureRow(1, {
      type: 'plane',
      definition: { type: 'offset', base: { type: 'base', plane: 'Top' }, distance: 5, reverse: false },
      flip: false,
    });
    const onPlane = featureRow(2, { type: 'sketch', placement: on(1), flip: true });
    const onFace = featureRow(3, { type: 'sketch', placement: on(90), flip: false });
    const move = featureRow(4, atSource(2, 'move'));
    expect(placed([plane, onPlane, onFace], 2)).toEqual({ type: 'plane', placement: on(1), flip: true });
    expect(placed([plane, onPlane, onFace], 3)).toEqual({ type: 'source' });
    expect(placed([plane, onPlane, onFace, move], 2)).toEqual({ type: 'source' });
    expect(placed([plane, onPlane, onFace, { ...move, suppressed: true }], 2)).toEqual({
      type: 'plane',
      placement: on(1),
      flip: true,
    });
  });
});

describe('the fields, numbers and handles of a Transform Sketch', () => {
  const state = stateWithSketches([]);
  const spec = atSource(SURFACE_SKETCH, 'copy');
  const [source] = MODULE.fields(spec);

  it('takes the sketch from the tree or one of its curves or regions', () => {
    // A copy that lies where it started starts anew where the other sketch lies.
    const planar = { ...atSource(PLANAR_SKETCH, 'copy'), placement: TOP };
    expect(source?.pick(spec, { kind: 'feature', name: PLANAR_SKETCH }, state)).toEqual(planar);
    expect(source?.pick(spec, { kind: 'sketchCurve', name: PLANAR_CURVE }, state)).toEqual(planar);
    expect(source?.pick(spec, { kind: 'region', name: PLANAR_REGION }, state)).toEqual(planar);
    expect(source?.pick(spec, { kind: 'face', name: 1 }, state)).toBeNull();
    // A placement the user chose stays.
    const chosen = { ...spec, placement: { ...TOP, flip: true } };
    expect(source?.pick(chosen, { kind: 'feature', name: PLANAR_SKETCH }, state)).toEqual({
      ...chosen,
      source: PLANAR_SKETCH,
    });
    // A Transform Sketch always has a sketch.
    expect(source?.remove(spec, { kind: 'name', name: SURFACE_SKETCH })).toBe(spec);
  });

  it('has the fields of where it lies and the numbers of its motion', () => {
    expect(MODULE.fields(spec).map((field) => field.id)).toEqual(['source', 'origin']);
    const onPlane: TransformSketchSpec = {
      ...spec,
      placement: { type: 'plane', placement: { type: 'base', plane: 'Top' }, flip: false },
    };
    expect(MODULE.fields(onPlane).map((field) => field.id)).toEqual(['source', 'plane', 'origin']);
    const onFaces: TransformSketchSpec = {
      ...spec,
      placement: { type: 'faces', faces: [], origin: { type: 'near', face: 0, point: [0, 0, 0] } },
    };
    expect(MODULE.fields(onFaces).map((field) => field.id)).toEqual(['source', 'faces']);
    expect(MODULE.numbers(spec)).toEqual([
      { type: 'vector', axis: 'x' },
      { type: 'vector', axis: 'y' },
      { type: 'vector', axis: 'z' },
      { type: 'angle' },
    ]);
    // On Faces it waits for the first.
    expect([MODULE.complete(onFaces), MODULE.previewable(onFaces)]).toEqual([false, false]);
    expect([MODULE.complete(spec), MODULE.previewable(spec)]).toEqual([true, true]);
  });

  it('turns about a point or the origin of the sketch, which a second pick of the point clears', () => {
    const origin = MODULE.fields(spec)[1];
    const about = origin?.pick(spec, { kind: 'point', name: 40 }, state);
    expect(about).toEqual({ ...spec, origin: { type: 'on', reference: 40 } });
    expect(about && origin?.pick(about, { kind: 'point', name: 40 }, state)).toEqual(spec);
  });

  it('drags the shift along the arrows and squares, turns about one axis at a time and scales nothing', () => {
    const manipulator = MODULE.manipulator;
    if (manipulator === null) {
      throw new Error('a Transform Sketch has handles');
    }
    expect(manipulator.numbers(spec, { kind: 'move', axis: 2 })).toEqual([{ type: 'vector', axis: 'z' }]);
    expect(manipulator.numbers(spec, { kind: 'scaleAll' })).toBeNull();
    // A quarter turn lies on a step of the angle.
    const turned = manipulator.turned(spec, 1, Math.PI / 2);
    expect(turned.motion.axis).toBe('y');
    expect(turned.motion.angle).toBeCloseTo(Math.PI / 2, 12);
    expect(manipulator.numbers(turned, { kind: 'turn', axis: 0 })).toBeNull();
    expect(manipulator.numbers(turned, { kind: 'turn', axis: 1 })).toEqual([{ type: 'angle' }]);
    expect(manipulator.shifted(spec, [0, 0, 2]).motion.shift).toEqual([0, 0, 2]);
    expect(manipulator.scaled(spec, 2)).toBe(spec);
  });

  it('says in the tree what it does to which sketch, with the sentence of its result', () => {
    expect(treeNote(atSource(1, 'move'))).toEqual({
      text: 'transformSketch.note.move',
      tip: 'transformSketch.result.moveNote',
    });
    expect(treeNote(atSource(1, 'link')).text).toBe('transformSketch.note.link');
  });
});

/** The parameters and the feature of the open page. */
function draft(app: App) {
  const { mode } = app.store.getState();
  if (mode.kind !== 'editFeature') {
    throw new Error('a page is open');
  }
  return { spec: mode.draft.spec, target: mode.draft.target };
}

/** Whether the OK buttons of the open page are enabled. */
function okEnabled(): boolean[] {
  return screen.getAllByRole('button', { name: t('common.ok') }).map((button) => !button.hasAttribute('disabled'));
}

/** Selects Sketch 1 of the test part by its row in the tree. */
async function selectSketch(app: App): Promise<void> {
  fireEvent.click(await screen.findByText(`${t('token.Sketch')} 1`));
  await waitFor(() => expect(app.store.getState().selection).toEqual([SKETCH]));
}

describe('the page of a Transform Sketch', () => {
  it('opens on a sketch from its menu, moving it, and its Result says what each choice makes', async () => {
    const { app } = renderShell({ languages: ['en'] });
    await selectSketch(app);
    fireEvent.contextMenu(await screen.findByText(`${t('token.Sketch')} 1`));
    fireEvent.click(screen.getByRole('menuitem', { name: t('token.TransformSketch') }));
    await waitFor(() => expect(draft(app)).toEqual({ spec: atSource(SKETCH, 'move'), target: null }));
    const source = `${t('token.Sketch')} 1`;
    expect(screen.getByText(t('transformSketch.result.moveNote', { source }))).toBeDefined();
    // A move asks nothing: it takes nothing over.
    expect(okEnabled()).toEqual([true, true]);
    fireEvent.click(screen.getByRole('radio', { name: t('transformSketch.result.link') }));
    await waitFor(() => expect(draft(app).spec).toEqual(atSource(SKETCH, 'link')));
    expect(screen.getByText(t('transformSketch.result.linkNote', { source }))).toBeDefined();
    // A shift typed into the page goes into the motion.
    fireEvent.change(screen.getByLabelText(t('motion.dz')), { target: { value: '4' } });
    fireEvent.blur(screen.getByLabelText(t('motion.dz')));
    await waitFor(() => expect(draft(app).spec).toMatchObject({ motion: { shift: [0, 0, 4] } }));
  });

  it('copies the selected sketch and pastes a copy of it on its plane', async () => {
    const { app } = renderShell({ languages: ['en'] });
    await selectSketch(app);
    fireEvent.keyDown(window, { key: 'c', ctrlKey: true });
    fireEvent.keyDown(window, { key: 'v', ctrlKey: true });
    await waitFor(() =>
      expect(draft(app)).toEqual({ spec: { ...atSource(SKETCH, 'copy'), placement: TOP }, target: null }),
    );
    const source = `${t('token.Sketch')} 1`;
    expect(screen.getByText(t('transformSketch.result.copyNote', { source }))).toBeDefined();
  });

  it('cannot be applied before what the copy does not take over is listed and confirmed', async () => {
    const held: CopyLossView = { type: 'held', derivation: 10, kind: { type: 'convert' }, sources: [13] };
    const boundary: CopyLossView = { type: 'boundary', derivation: 11, constraints: [60] };
    const turns: CopyLossView = { type: 'turns', points: [61, 62], entities: [], constraints: [63, 64] };
    const losing = (request: Request): ScriptedAnswer =>
      request.body.type === 'sketchCopyLosses'
        ? { kind: 'ok', body: { type: 'sketchCopyLosses', losses: [held, boundary, turns] } }
        : answer(request);
    const { app } = renderShell({ languages: ['en'], answer: losing });
    await selectSketch(app);
    fireEvent.keyDown(window, { key: 'c', ctrlKey: true });
    fireEvent.keyDown(window, { key: 'v', ctrlKey: true });
    const confirm = await screen.findByLabelText(t('transformSketch.confirm'));
    // One sentence per fact, each in the form of its count; a count of none says nothing.
    const facts = screen.getAllByRole('listitem').map((item) => item.textContent);
    expect(facts.slice(1)).toEqual([
      t('transformSketch.loss.boundary', { derivation: `${t('token.Extrude')} 1` }),
      t('transformSketch.loss.boundaryConstraints.one', { count: 1 }),
      t('transformSketch.loss.turnPoints.other', { count: 2 }),
      t('transformSketch.loss.turnConstraints.other', { count: 2 }),
    ]);
    expect(okEnabled()).toEqual([false, false]);
    fireEvent.click(confirm);
    await waitFor(() => expect(okEnabled()).toEqual([true, true]));
    // A move takes nothing over and asks nothing.
    fireEvent.click(screen.getByRole('radio', { name: t('transformSketch.result.move') }));
    await waitFor(() => expect(screen.queryByLabelText(t('transformSketch.confirm'))).toBeNull());
    expect(draft(app).spec).toEqual(atSource(SKETCH, 'move'));
  });
});

/** The feature that `withTransformSketch` makes a copy of Sketch 1. */
const COPY = 17;

/**
 * Answers as for the test part, with its Plane 1 (17) a copy of Sketch 1 where it lies instead, in every reply that
 * carries the part: its features are all the tree and the page need of it.
 */
function withTransformSketch(request: Request): ScriptedAnswer {
  const answered = answer(request);
  if (answered.kind !== 'ok' || (answered.body.type !== 'part' && answered.body.type !== 'previewed')) {
    return answered;
  }
  const { part } = answered.body;
  const copy: FeatureSpec = {
    type: 'transformSketch',
    source: SKETCH,
    result: 'copy',
    placement: { type: 'source' },
    origin: null,
    axes: 'sketch',
    motion: { shift: [0, 0, 0], axis: 'z', angle: 0 },
  };
  const features = part.features.map((feature) => (feature.name === COPY ? { ...feature, spec: copy } : feature));
  return { ...answered, body: { ...answered.body, part: { ...part, features } } };
}

describe('a Transform Sketch in the tree', () => {
  it('says what it does to which sketch, opens its page on a double click and its copy in the sketcher', async () => {
    const { app } = renderShell({ languages: ['en'], answer: withTransformSketch });
    const source = `${t('token.Sketch')} 1`;
    /** The row of the copy in the tree, with its note. */
    const copyRow = async (): Promise<HTMLElement> => {
      const note = await screen.findByText(t('transformSketch.note.copy', { source }));
      expect(note.getAttribute('title')).toBe(t('transformSketch.result.copyNote', { source }));
      const row = note.closest('.tree-row');
      if (!(row instanceof HTMLElement)) {
        throw new Error('the note stands in a row');
      }
      return row;
    };
    fireEvent.doubleClick(await copyRow());
    await waitFor(() => expect(draft(app)).toEqual({ spec: atSource(SKETCH, 'copy'), target: COPY }));
    // Its copy keeps its sketch while the page keeps the sketch and the result: nothing to confirm.
    expect(screen.queryByLabelText(t('transformSketch.confirm'))).toBeNull();
    expect(okEnabled()).toEqual([true, true]);
    await act(() => app.actions.cancelFeature());
    fireEvent.click(await copyRow());
    fireEvent.contextMenu(await copyRow());
    fireEvent.click(screen.getByRole('menuitem', { name: t('command.editSketch') }));
    await waitFor(() => expect(app.store.getState().mode).toEqual({ kind: 'sketch', feature: COPY }));
  });
});
