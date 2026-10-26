import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { FaceMesh, Revived } from '@purrametric/protocol';
import { type AppState, composeView, createApp, EMPTY_VIEW, named } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { matches, shortcutText } from '../commands/command';
import { COMMAND_TABS, COMMANDS, commandById, SEPARATOR } from '../commands/registry';
import { dimensionBatch } from '../components/DimensionEditor';
import type { DimensionDraft } from '../modes/sketch/dimensions';
import { translate } from '../i18n/i18n';

import { extentKind, withExtentKind } from './extrude-feature';
import { FEATURES } from './registry';
import { canSketchOn, DEFAULT_SKETCH_PLANE, newSketch } from './sketch-feature';

describe('withExtentKind', () => {
  const blind = { type: 'oneSide' as const, end: { type: 'blind' as const, length: 7 } };

  it('keeps the length when switching to mid plane or two directions', () => {
    expect(withExtentKind(blind, 'symmetric')).toEqual({ type: 'symmetric', length: 7 });
    expect(withExtentKind(blind, 'twoSides')).toEqual({
      type: 'twoSides',
      first: { type: 'blind', length: 7 },
      second: { type: 'blind', length: 7 },
    });
    expect(withExtentKind({ type: 'symmetric', length: 4 }, 'blind')).toEqual({
      type: 'oneSide',
      end: { type: 'blind', length: 4 },
    });
  });

  it('keeps the extent until a vertex is picked', () => {
    expect(withExtentKind(blind, 'upToVertex')).toBe(blind);
    expect(extentKind({ type: 'oneSide', end: { type: 'upToVertex', vertex: 3 } })).toBe('upToVertex');
  });
});

describe('the feature modules', () => {
  const extrusion = {
    type: 'extrude' as const,
    regions: [] as number[],
    extent: { type: 'oneSide' as const, end: { type: 'blind' as const, length: 10 } },
    flip: false,
    operation: { type: 'newBody' as const },
  };

  it('preview an extrusion only with regions and a scope where one is needed', () => {
    expect(FEATURES.extrude.previewable(extrusion)).toBe(false);
    expect(FEATURES.extrude.previewable({ ...extrusion, regions: [1] })).toBe(true);
    expect(FEATURES.extrude.complete({ ...extrusion, regions: [1], operation: { type: 'remove', scope: [] } })).toBe(
      false,
    );
  });

  it('toggle a picked region in the regions field', () => {
    const [regions] = FEATURES.extrude.fields(extrusion);
    const hit = { kind: 'region' as const, name: 5, point: [0, 0, 0] as const };
    const state = createApp({
      transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
      storage: null,
      now: () => 0,
    }).store.getState();
    const once = regions?.pick(extrusion, hit, state);
    expect(once?.regions).toEqual([5]);
    expect(once && regions?.pick(once, hit, state)?.regions).toEqual([]);
    expect(regions?.pick(extrusion, { kind: 'edge', name: 6, point: [0, 0, 0] }, state)).toBeNull();
  });

  it('give a fillet one selection field per set', () => {
    const fillet = {
      type: 'fillet' as const,
      sets: [
        { targets: [], radius: 1 },
        { targets: [2], radius: 2 },
      ],
      propagate: true,
    };
    expect(FEATURES.fillet.fields(fillet).map((field) => field.id)).toEqual(['set:0', 'set:1']);
    expect(FEATURES.fillet.complete(fillet)).toBe(false);
  });
});

describe('the commands', () => {
  it('list only commands of the registry in the tabs', () => {
    for (const ids of Object.values(COMMAND_TABS)) {
      for (const id of ids.filter((entry) => entry !== SEPARATOR)) {
        expect(commandById(id).id).toBe(id);
      }
    }
  });

  it('have unique ids', () => {
    expect(new Set(COMMANDS.map((command) => command.id)).size).toBe(COMMANDS.length);
  });

  it('match shortcuts with their modifiers', () => {
    const undo = commandById('undo').shortcut;
    const press = { key: 'Z', ctrlKey: true, metaKey: false, shiftKey: false, altKey: false };
    expect(undo && matches(undo, press)).toBe(true);
    expect(undo && matches(undo, { ...press, ctrlKey: false })).toBe(false);
    expect(undo && shortcutText(undo, (key) => translate('de', key))).toBe(`${translate('de', 'key.ctrl')}+Z`);
  });
});

describe('dimensionBatch', () => {
  const angle = { type: 'angle' as const, lineA: named(1), lineB: named(2), value: 0, supplementary: false };
  const draft: DimensionDraft = { target: { kind: 'new', constraint: angle }, unit: 'angle', value: 0 };

  it('adds a dimension with the entered value in radians', () => {
    const [op] = dimensionBatch(draft, '90') ?? [];
    expect(op?.type === 'addConstraint' && op.constraint.type === 'angle' && op.constraint.value).toBeCloseTo(
      Math.PI / 2,
    );
  });

  it('sets the value of an existing dimension, which keeps its name', () => {
    const existing: DimensionDraft = { target: { kind: 'existing', constraint: 7 }, unit: 'length', value: 3 };
    expect(dimensionBatch(existing, '4,5')).toEqual([{ type: 'setValue', constraint: named(7), value: 4.5 }]);
  });

  it('refuses what is no positive number', () => {
    expect(dimensionBatch(draft, 'abc')).toBeNull();
    expect(dimensionBatch(draft, '-1')).toBeNull();
  });
});

/** A face of the main view, without points. */
function face(name: number, planar: boolean): Revived<FaceMesh> {
  const empty = new Float32Array(0);
  const triangles = new Uint32Array(0);
  return {
    face: name,
    body: 9,
    planar,
    positions: empty,
    normals: empty,
    sideNormals: empty,
    triangles,
    edges: [],
    vertices: [],
  };
}

/** The state of an app whose main view has a planar face 1 and a curved face 2, with a selection. */
function stateWithFaces(selection: readonly number[]): AppState {
  const initial = createApp({
    transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
    storage: null,
    now: () => 0,
  }).store.getState();
  const main = composeView(EMPTY_VIEW, {
    kind: 'Main',
    reset: true,
    bodies: [{ name: 9, solid: true, faces: [1, 2] }],
    faces: [face(1, true), face(2, false)],
    removedFaces: [],
    sketches: [],
  });
  return { ...initial, selection, views: { ...initial.views, Main: main } };
}

describe('newSketch', () => {
  const point = [0, 0, 0] as const;

  it('places the sketch on the plane or face it is opened on, before the selection', () => {
    expect(newSketch(stateWithFaces([1]), { kind: 'basePlane', plane: 'Front', point }).placement).toEqual({
      type: 'base',
      plane: 'Front',
    });
    expect(newSketch(stateWithFaces([]), { kind: 'face', name: 2, point }).placement).toEqual({
      type: 'onFace',
      face: 2,
    });
  });

  it('places the sketch on the one selected face, else on the default plane', () => {
    expect(newSketch(stateWithFaces([1])).placement).toEqual({ type: 'onFace', face: 1 });
    expect(newSketch(stateWithFaces([1, 2])).placement).toEqual({ type: 'base', plane: DEFAULT_SKETCH_PLANE });
    expect(newSketch(stateWithFaces([]), { kind: 'edge', name: 7, point }).placement).toEqual({
      type: 'base',
      plane: DEFAULT_SKETCH_PLANE,
    });
  });

  it('can be placed on base planes and the faces the kernel reports as planar', () => {
    const s = stateWithFaces([]);
    expect(canSketchOn(s, { kind: 'basePlane', plane: 'Right', point })).toBe(true);
    expect(canSketchOn(s, { kind: 'face', name: 1, point })).toBe(true);
    expect(canSketchOn(s, { kind: 'face', name: 2, point })).toBe(false);
    expect(canSketchOn(s, { kind: 'face', name: 3, point })).toBe(false);
    expect(canSketchOn(s, { kind: 'edge', name: 7, point })).toBe(false);
  });
});
