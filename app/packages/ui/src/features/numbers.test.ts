// Tests of the numbers the parameters of a feature have, as the store keeps the expressions of a draft only for them:
// per kind of feature those of its fields, by the kernel's names, and none for what the parameters leave out.
import { describe, expect, it } from 'vitest';

import { newExtrude } from './extrude-feature';
import { newFillet } from './fillet-feature';
import { newLinearPattern } from './linear-pattern-feature';
import { SPEC_NUMBERS } from './registry';
import { newRevolve } from './revolve-feature';
import { newSweep } from './sweep-feature';
import { stateWithSketches } from './testing';

describe('the numbers of the parameters of a feature', () => {
  const state = stateWithSketches([]);

  it('are of an extrusion the length of each blind end and the offset of an end up to something', () => {
    const blind = newExtrude(state, 'solid');
    expect(SPEC_NUMBERS(blind)).toEqual([{ type: 'extent' }]);
    expect(
      SPEC_NUMBERS({
        ...blind,
        extent: { type: 'twoSides', first: { type: 'upToNext', offset: 0 }, second: { type: 'blind', length: 2 } },
      }),
    ).toEqual([{ type: 'endOffset', side: 'first' }, { type: 'second' }]);
    expect(SPEC_NUMBERS({ ...blind, extent: { type: 'symmetric', length: 4 } })).toEqual([{ type: 'extent' }]);
  });

  it('are none of an end through all, and of an extrusion besides its ends the start offset and the drafts', () => {
    const through = {
      ...newExtrude(state, 'solid'),
      extent: { type: 'oneSide', end: { type: 'throughAll' } },
    } as const;
    expect(SPEC_NUMBERS(through)).toEqual([]);
    expect(
      SPEC_NUMBERS({
        ...through,
        start: { type: 'offset', distance: 1 },
        draft: { angle: 0.1, outward: false },
        secondDraft: { angle: 0.2, outward: true },
      }),
    ).toEqual([{ type: 'startOffset' }, { type: 'draft' }, { type: 'secondDraft' }]);
  });

  it('are of an extrusion, a revolution and a sweep of a wall besides their own its thicknesses', () => {
    const twoSides = { type: 'twoSides', front: 1, back: 2 } as const;
    const extrusion = newExtrude(state, 'thin');
    expect(SPEC_NUMBERS(extrusion)).toEqual([{ type: 'extent' }, { type: 'thickness' }]);
    const revolution = newRevolve(state, 'thin');
    expect(SPEC_NUMBERS(revolution)).toEqual([{ type: 'extent' }, { type: 'thickness' }]);
    if (revolution.result.type !== 'thin') {
      throw new Error('a new revolution of a wall builds one');
    }
    expect(SPEC_NUMBERS({ ...revolution, result: { ...revolution.result, wall: twoSides } })).toEqual([
      { type: 'extent' },
      { type: 'thickness' },
      { type: 'secondThickness' },
    ]);
    expect(SPEC_NUMBERS(newSweep(state, 'thin'))).toEqual([{ type: 'twist' }, { type: 'thickness' }]);
  });

  it('are of a fillet the radius of every set, and the shape of a conic cross section', () => {
    const fillet = newFillet(state);
    const [set] = fillet.sets;
    if (set === undefined) {
      throw new Error('a new fillet has a set');
    }
    const twoSets = { ...fillet, sets: [set, set] };
    expect(SPEC_NUMBERS(twoSets)).toEqual([
      { type: 'size', set: 0 },
      { type: 'size', set: 1 },
    ]);
    expect(SPEC_NUMBERS({ ...twoSets, crossSection: { type: 'conic', rho: 0.5 } })).toContainEqual({
      type: 'conicShape',
    });
  });

  it('are of a linear pattern per direction its spacing, count and increment', () => {
    const pattern = newLinearPattern(state);
    expect(SPEC_NUMBERS(pattern)).toEqual([
      { type: 'spacing', direction: 'first' },
      { type: 'count', direction: 'first' },
      { type: 'increment', direction: 'first' },
    ]);
  });

  it('are none of a feature without a number, such as a sketch', () => {
    expect(SPEC_NUMBERS({ type: 'sketch', placement: { type: 'base', plane: 'Top' }, flip: false })).toEqual([]);
  });
});
