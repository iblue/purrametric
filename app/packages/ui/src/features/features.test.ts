import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { createApp } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { matches, shortcutText } from '../commands/command';
import { COMMAND_TABS, COMMANDS, commandById, SEPARATOR } from '../commands/registry';
import { dimensionActions } from '../components/DimensionEditor';
import { translate } from '../i18n/i18n';

import { extentKind, withExtentKind } from './extrude-feature';
import { FEATURES } from './registry';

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
    expect(undo && shortcutText(undo, (key) => translate('de', key))).toBe('Strg+Z');
  });
});

describe('dimensionActions', () => {
  const draft = { constraint: { type: 'angle' as const, lineA: 1, lineB: 2, value: 0 }, unit: 'angle' as const };

  it('adds a dimension with the entered value in radians', () => {
    const actions = dimensionActions({ draft, at: { x: 0, y: 0 }, replaces: null }, '90');
    const constraint = actions?.[0]?.type === 'addConstraint' ? actions[0].constraint : null;
    expect(
      constraint?.type === 'spec' && constraint.constraint.type === 'angle' && constraint.constraint.value,
    ).toBeCloseTo(Math.PI / 2);
  });

  it('replaces a changed dimension and refuses what is no positive number', () => {
    expect(dimensionActions({ draft, at: { x: 0, y: 0 }, replaces: 7 }, '45')?.[0]).toEqual({
      type: 'operation',
      op: { type: 'removeConstraint', constraint: 7 },
    });
    expect(dimensionActions({ draft, at: { x: 0, y: 0 }, replaces: null }, 'abc')).toBeNull();
    expect(dimensionActions({ draft, at: { x: 0, y: 0 }, replaces: null }, '-1')).toBeNull();
  });
});
