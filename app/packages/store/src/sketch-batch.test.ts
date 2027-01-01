import { describe, expect, it } from 'vitest';

import { named, resolveRef, turned } from './sketch-batch';

describe('turned', () => {
  it('refers to the copy of an object on another turn', () => {
    expect(turned(named(7), 1)).toEqual({ type: 'onTurn', of: { type: 'name', name: 7 }, turn: 1 });
    expect(turned(named(7), -2)).toEqual({ type: 'onTurn', of: { type: 'name', name: 7 }, turn: -2 });
  });

  it('refers to the copy of an object the batch creates', () => {
    expect(turned({ type: 'created', op: 2, index: 1 }, 1)).toEqual({
      type: 'onTurn',
      of: { type: 'created', op: 2, index: 1 },
      turn: 1,
    });
  });

  it('adds the turns of a copy of a copy, and comes back to the object itself', () => {
    const copy = turned(named(7), 1);
    expect(turned(copy, 2)).toEqual({ type: 'onTurn', of: { type: 'name', name: 7 }, turn: 3 });
    expect(turned(copy, -1)).toEqual(named(7));
  });

  it('refers to the copy of a point a curve is built on, and back to the point', () => {
    const center = { type: 'pointOf', curve: 4, role: 'center' } as const;
    const copy = turned(center, 1);
    expect(copy).toEqual({ type: 'onTurn', of: center, turn: 1 });
    expect(turned(copy, -1)).toEqual(center);
  });

  it('refers to the object itself on the main turn, as in a sketch in a plane', () => {
    expect(turned(named(7), 0)).toEqual(named(7));
    const pierce = { type: 'pierce', curve: 4, near: { type: 'point', name: 5 } } as const;
    expect(turned(pierce, 0)).toBe(pierce);
  });

  it('refuses the point where a curve pierces the plane of a sketch in space on another turn', () => {
    expect(() => turned({ type: 'pierce', curve: 4, near: { type: 'point', name: 5 } }, 1)).toThrow('lies on no turn');
  });
});

describe('resolveRef', () => {
  const created = [[], [70, 71]];

  it('names a created object after its batch, and leaves a name as it is', () => {
    expect(resolveRef({ type: 'created', op: 1, index: 1 }, created)).toEqual(named(71));
    expect(resolveRef(named(5), created)).toEqual(named(5));
  });

  it('names the original of a copy of a created object on its turn', () => {
    const copy = turned({ type: 'created', op: 1, index: 0 }, -1);
    expect(resolveRef(copy, created)).toEqual(turned(named(70), -1));
    const center = turned({ type: 'pointOf', curve: 4, role: 'center' }, 2);
    expect(resolveRef(center, created)).toEqual(center);
  });

  it('gives none for an object the reply does not list, on any turn', () => {
    expect(resolveRef({ type: 'created', op: 0, index: 0 }, created)).toBeNull();
    expect(resolveRef(turned({ type: 'created', op: 2, index: 0 }, 1), created)).toBeNull();
  });
});
