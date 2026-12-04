import { describe, expect, it } from 'vitest';

import { named, turned } from './sketch-batch';

describe('turned', () => {
  it('refers to the copy of an object on another turn', () => {
    expect(turned(7, 1)).toEqual({ type: 'onTurn', name: 7, turn: 1 });
    expect(turned(7, -2)).toEqual({ type: 'onTurn', name: 7, turn: -2 });
  });

  it('refers to the object itself on the main turn, as in a sketch in a plane', () => {
    expect(turned(7, 0)).toEqual(named(7));
  });
});
