import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { complete, newBoolean, operationOf } from './boolean-feature';
import { FEATURES, SPEC_NAMES, SPEC_NUMBERS } from './registry';

/** A renaming that moves every name by 100. */
function plus(name: number): number {
  return name + 100;
}

describe('the boolean feature', () => {
  const unite = { type: 'boolean' as const, operation: { type: 'unite' as const, bodies: [1, 2, 3] } };
  const subtract = {
    type: 'boolean' as const,
    operation: { type: 'subtract' as const, targets: [1], tools: [2, 3], keepTools: false },
  };

  it('keeps the bodies when the operation changes', () => {
    expect(operationOf('subtract', { first: [1, 2, 3], tools: [] }, true)).toEqual({
      type: 'subtract',
      targets: [1],
      tools: [2, 3],
      keepTools: true,
    });
    expect(operationOf('intersect', { first: [1], tools: [2, 3] }, false)).toEqual({
      type: 'intersect',
      bodies: [1, 2, 3],
    });
    expect(operationOf('subtract', { first: [4], tools: [5] }, false)).toEqual({
      type: 'subtract',
      targets: [4],
      tools: [5],
      keepTools: false,
    });
  });

  it('is complete with two bodies, or a target and another tool', () => {
    expect(complete(unite)).toBe(true);
    expect(complete({ ...unite, operation: { type: 'unite', bodies: [1] } })).toBe(false);
    expect(complete(subtract)).toBe(true);
    expect(complete({ ...subtract, operation: { ...subtract.operation, tools: [] } })).toBe(false);
    expect(complete({ ...subtract, operation: { ...subtract.operation, tools: [1] } })).toBe(false);
  });

  it('shows the bodies, or the targets and the tools', () => {
    expect(FEATURES.boolean.fields(unite).map((field) => field.id)).toEqual(['boolean.bodies']);
    expect(FEATURES.boolean.fields(subtract).map((field) => field.id)).toEqual(['boolean.targets', 'boolean.tools']);
  });

  it('reads and replaces the names of its bodies', () => {
    expect(SPEC_NAMES.names(subtract)).toEqual([1, 2, 3]);
    expect(SPEC_NAMES.renamed(subtract, plus)).toEqual({
      ...subtract,
      operation: { ...subtract.operation, targets: [101], tools: [102, 103] },
    });
    expect(SPEC_NAMES.renamed(unite, plus)).toEqual({
      ...unite,
      operation: { type: 'unite', bodies: [101, 102, 103] },
    });
  });

  it('starts as a union of no body without a selection', () => {
    const state = createApp({
      transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
      storage: null,
      library: memoryLibrary(() => 0),
      fonts: memoryFonts(),
      now: () => 0,
      specNames: SPEC_NAMES,
      specNumbers: SPEC_NUMBERS,
      earlier: null,
    }).store.getState();
    expect(newBoolean(state, 'solid')).toEqual({ type: 'boolean', operation: { type: 'unite', bodies: [] } });
  });

  it('starts as a subtraction where new features build sheets, which no union takes', () => {
    const state = createApp({
      transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
      storage: null,
      library: memoryLibrary(() => 0),
      fonts: memoryFonts(),
      now: () => 0,
      specNames: SPEC_NAMES,
      specNumbers: SPEC_NUMBERS,
      earlier: null,
    }).store.getState();
    expect(newBoolean(state, 'surface')).toEqual({
      type: 'boolean',
      operation: { type: 'subtract', targets: [], tools: [], keepTools: false },
    });
  });
});
