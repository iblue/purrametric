// Tests of the list of objects picked in any order: what a pick adds or takes out, what of the selection it starts with,
// and that the page of a plane follows the kernel's answers to it.
import { composeView, EMPTY_VIEW, type PlaneDefinition, type Revived } from '@purrametric/protocol';
import { change } from '@purrametric/protocol/testing';
import { type App, createApp, type DraftPick, memoryFonts, memoryLibrary } from '@purrametric/store';
import { type ScriptedAnswer, ScriptedTransport, settle } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';
import type { StoreApi } from 'zustand/vanilla';

import { createUiStore, type UiState } from '../ui-store';
import { fieldAfterPick, openPage, type PickedObject } from './feature-module';
import { answerPicks, draftComplete, fitsActiveField, pickableIn, pickIntoDraft } from './pages';
import { draftPicks, eachOnce, pickedObject, picksField, selectedPicks } from './picks';
import { DEFAULT_PLANE_DISTANCE, newPlane, PLANE_FEATURE } from './plane-feature';
import { draftBasePlanes, draftNames, SPEC_NAMES, SPEC_NUMBERS } from './registry';

type Definition = Revived<PlaneDefinition>;

const FACE = 1;
const ROUND = 2;
const PLANE = 30;
const POINT = 40;
const UNKNOWN = 99;

const TOP: DraftPick = { type: 'base', plane: 'Top' };
const ORIGIN: DraftPick = { type: 'origin' };
const on = (reference: number): DraftPick => ({ type: 'on', reference });

const FRAME = { origin: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] } as const;

const OFFSET_FROM_FACE = {
  type: 'offset',
  base: { type: 'on', reference: FACE },
  distance: DEFAULT_PLANE_DISTANCE,
  reverse: false,
} as const;
const BETWEEN = {
  type: 'middle',
  of: {
    type: 'planes',
    first: { type: 'on', reference: FACE },
    second: { type: 'base', plane: 'Top' },
    otherBisector: false,
  },
} as const;

/** An app whose view shows a construction plane and a construction point, with a kernel that answers as `answer`. */
function appWith(answer: (picks: readonly DraftPick[]) => readonly PlaneDefinition[]): {
  readonly app: App;
  readonly ui: StoreApi<UiState>;
  readonly transport: ScriptedTransport;
} {
  const transport = new ScriptedTransport(({ body }): ScriptedAnswer => {
    if (body.type === 'planeWays') {
      return { kind: 'ok', body: { type: 'planeWays', ways: [...answer(body.picks)] } };
    }
    return { kind: 'failed', error: { type: 'badRequest', detail: body.type } };
  });
  const app = createApp({
    transport,
    storage: null,
    library: memoryLibrary(() => 0),
    fonts: memoryFonts(),
    now: () => 0,
    specNames: SPEC_NAMES,
    specNumbers: SPEC_NUMBERS,
    earlier: null,
  });
  const view = composeView(
    EMPTY_VIEW,
    change({ planes: [{ name: PLANE, frame: FRAME }], points: [{ name: POINT, position: [1, 2, 3] }] }),
  );
  const { views } = app.store.getState();
  app.store.setState({ views: { ...views, Main: view } });
  return { app, ui: createUiStore('en'), transport };
}

/** The draft of the open page. */
function draftOf(app: App) {
  const { mode } = app.store.getState();
  if (mode.kind !== 'editFeature') {
    throw new Error('a page is open');
  }
  return mode.draft;
}

/** Lets the kernel answer the picks of the open page, as the frame does whenever they change. */
const answered = (app: App) => answerPicks(app, draftPicks(app.store.getState()));

/** Picks `hit` into the open page and lets the kernel answer. */
async function pick(app: App, ui: StoreApi<UiState>, hit: PickedObject): Promise<void> {
  expect(pickIntoDraft(app, ui, hit)).toBe(true);
  await answered(app);
  await settle();
}

const kernel = (picks: readonly DraftPick[]): readonly PlaneDefinition[] =>
  picks.length === 1 && picks[0]?.type === 'on' ? [OFFSET_FROM_FACE] : picks.length === 2 ? [BETWEEN] : [];
const open = (app: App, ui: StoreApi<UiState>, picks: readonly DraftPick[]) =>
  openPage(app, ui, PLANE_FEATURE, newPlane(app.store.getState()), null, picks);

const base = { type: 'base', plane: 'Top' } as const;
const origin = { type: 'origin' } as const;
const vertex = { type: 'on', reference: ROUND } as const;
const after = (definition: Definition, active: string) => {
  const spec = { type: 'plane', definition, flip: false } as const;
  return fieldAfterPick(PLANE_FEATURE.fields(spec), spec, active, PLANE_FEATURE.complete(spec));
};

describe('the list of picked objects', () => {
  const field = picksField({ label: 'plane.picks', hint: 'plane.picksHint', kinds: ['face', 'basePlane', 'origin'] });
  const { app } = appWith(() => []);
  const state = app.store.getState();

  it('adds an object of its kinds and takes it out when it is picked again', () => {
    const one = field.pick([], { kind: 'face', name: FACE }, state) ?? [];
    expect(one).toEqual([on(FACE)]);
    const three = field.pick(
      field.pick(one, { kind: 'basePlane', plane: 'Top' }, state) ?? [],
      { kind: 'origin' },
      state,
    );
    expect(three).toEqual([on(FACE), TOP, ORIGIN]);
    expect(field.pick(three ?? [], { kind: 'basePlane', plane: 'Top' }, state)).toEqual([on(FACE), ORIGIN]);
    expect(field.pick(three ?? [], { kind: 'basePlane', plane: 'Front' }, state)).toHaveLength(4);
    expect(field.pick([], { kind: 'edge', name: 5 }, state)).toBeNull();
    expect(field.pick([], { kind: 'feature', name: 5 }, state)).toBeNull();
  });

  it('shows, removes and renames its objects', () => {
    const objects = [on(FACE), TOP, ORIGIN];
    const items = field.items(objects);
    expect(items).toEqual([{ kind: 'name', name: FACE }, { kind: 'basePlane', plane: 'Top' }, { kind: 'origin' }]);
    expect(items.map((item) => field.remove(objects, item).length)).toEqual([2, 2, 2]);
    expect(field.renamed(objects, (name) => name + 100)).toEqual([on(FACE + 100), TOP, ORIGIN]);
    expect(eachOnce([TOP, on(FACE), TOP, on(FACE), ORIGIN, ORIGIN])).toEqual([TOP, on(FACE), ORIGIN]);
  });

  it('starts with the selected objects of its kinds, in their order', () => {
    const selected = { ...state, selection: [POINT, UNKNOWN, PLANE] };
    expect(selectedPicks(selected, ['plane', 'point'])).toEqual([on(POINT), on(PLANE)]);
    expect(selectedPicks(selected, ['plane'])).toEqual([on(PLANE)]);
    expect(pickedObject(state, on(PLANE))).toEqual({ kind: 'plane', name: PLANE });
    expect(pickedObject(state, on(POINT))).toEqual({ kind: 'point', name: POINT });
    expect(pickedObject(state, on(UNKNOWN))).toBeNull();
    expect(pickedObject(state, TOP)).toEqual({ kind: 'basePlane', plane: 'Top' });
  });
});

describe('the page of a new plane', () => {
  it('can be confirmed without a pick, and asks the kernel nothing then', async () => {
    const { app, ui, transport } = appWith(kernel);
    open(app, ui, []);
    await answered(app);
    expect(draftComplete(draftOf(app))).toBe(true);
    expect(transport.requestsOf('planeWays')).toEqual([]);
    expect(pickableIn(app.store.getState().mode, ui.getState().activeField)).toContain('vertex');
  });

  it('takes what the kernel makes of the picks, keeps what was typed, and waits where it makes nothing', async () => {
    const { app, ui } = appWith(kernel);
    open(app, ui, []);
    const typed = { ...newPlane(app.store.getState()), flip: true };
    app.actions.updateDraft({ ...typed, definition: { ...typed.definition, distance: 25 } } as typeof typed, true);
    await pick(app, ui, { kind: 'face', name: FACE });
    expect(draftOf(app).spec).toEqual({
      type: 'plane',
      definition: { ...OFFSET_FROM_FACE, distance: 25 },
      flip: true,
    });
    expect(draftComplete(draftOf(app))).toBe(true);
    await pick(app, ui, { kind: 'basePlane', plane: 'Top' });
    expect(draftOf(app).spec).toMatchObject({ definition: BETWEEN });
    // The page shows the picks, not the parameters of picks before.
    await pick(app, ui, { kind: 'origin' });
    expect(draftOf(app).picks?.offered).toEqual([]);
    expect(draftComplete(draftOf(app))).toBe(false);
    expect(draftNames(draftOf(app))).toEqual([FACE]);
    expect(draftBasePlanes(draftOf(app))).toEqual(['Top']);
    // Taking the last pick out leaves the plane without any, at the distance of the new way.
    await pick(app, ui, { kind: 'origin' });
    await pick(app, ui, { kind: 'basePlane', plane: 'Top' });
    await pick(app, ui, { kind: 'face', name: FACE });
    expect(draftOf(app).picks?.objects).toEqual([]);
    expect(draftOf(app).spec).toMatchObject({ definition: { type: 'offset', base: { type: 'base', plane: 'Top' } } });
    expect(draftComplete(draftOf(app))).toBe(true);
  });

  it('starts with the objects given and drops an answer the user has picked past', async () => {
    const { app, ui } = appWith(kernel);
    open(app, ui, [on(FACE)]);
    expect(draftComplete(draftOf(app))).toBe(false);
    const late = answered(app);
    expect(pickIntoDraft(app, ui, { kind: 'basePlane', plane: 'Top' })).toBe(true);
    await late;
    expect(draftOf(app).picks?.offered).toBeNull();
    await answered(app);
    expect(draftOf(app).spec).toMatchObject({ definition: BETWEEN });
  });

  it('takes no object of another kind', () => {
    const { app, ui } = appWith(kernel);
    open(app, ui, []);
    expect(pickIntoDraft(app, ui, { kind: 'region', name: 5 })).toBe(false);
    expect(pickIntoDraft(app, ui, { kind: 'feature', name: 5 })).toBe(false);
    expect(draftOf(app).picks?.objects).toEqual([]);
    expect(fitsActiveField(app, ui, { kind: 'region', name: 5 })).toBe(false);
    expect(fitsActiveField(app, ui, { kind: 'basePlane', plane: 'Top' })).toBe(true);
  });
});

describe('fieldAfterPick', () => {
  it('moves to the next field that holds nothing the user picked', () => {
    expect(after({ type: 'normalToLine', line: 7, point: origin }, 'normalLine')).toBe('normalLinePoint');
    expect(after({ type: 'throughPoint', base, point: origin }, 'throughBase')).toBe('throughPoint');
    expect(after({ type: 'threePoints', points: [vertex, origin, origin] }, 'point0')).toBe('point1');
  });

  it('stays where all are filled, and on a field the pick emptied', () => {
    expect(after({ type: 'normalToLine', line: 7, point: vertex }, 'normalLinePoint')).toBe('normalLinePoint');
    expect(after({ type: 'normalToLine', line: null, point: origin }, 'normalLine')).toBe('normalLine');
    expect(after({ type: 'offset', base, distance: 1, reverse: false }, 'base')).toBe('base');
  });

  it('goes back to a field that was passed over only while the parameters are incomplete', () => {
    const points = (a: typeof vertex | typeof origin, b: typeof vertex | typeof origin): Definition => ({
      type: 'threePoints',
      points: [a, b, { type: 'on', reference: 9 }],
    });
    expect(after(points(origin, origin), 'point2')).toBe('point0');
    expect(after(points(origin, vertex), 'point2')).toBe('point2');
  });
});
