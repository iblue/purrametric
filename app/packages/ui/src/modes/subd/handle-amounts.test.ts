// The amounts of a drag of the handle as numbers: what each stands for in the values of the tool Transform, and that
// another number is the same drag of another size.
import { describe, expect, it } from 'vitest';

import { WORLD_FRAME_AXES } from '../manipulator';
import { movedBy, movedTo, NEUTRAL_AMOUNT, scaledBy, turnedBy } from './handle-amounts';

describe('the amount of a drag', () => {
  it('of an arrow is the length along it, of either sign', () => {
    const amount = movedBy([0, 0.6, 0.8], 5, true);
    expect(amount).toMatchObject({ unit: 'length', range: 'any', value: 5 });
    expect(amount.valuesFor(5)).toMatchObject({ moveX: 0, moveY: 3, moveZ: 4, turn: 0, scaleX: 1 });
    expect(amount.valuesFor(-10)).toMatchObject({ moveY: -6, moveZ: -8 });
  });

  it('of a square is the size of the way, in the direction it went', () => {
    const amount = movedTo([3, 4, 0]);
    expect(amount).toMatchObject({ unit: 'length', range: 'nonNegative', value: 5 });
    expect(amount.valuesFor(10)).toMatchObject({ moveX: 6, moveY: 8, moveZ: 0 });
    // A drag back to where it began has no direction and moves nothing, whatever is typed.
    expect(movedTo([0, 0, 0]).valuesFor(10)).toMatchObject({ moveX: 0, moveY: 0, moveZ: 0 });
  });

  it('of an arc is the angle about its axis', () => {
    const amount = turnedBy([0, 1, 0], 0.5);
    expect(amount).toMatchObject({ unit: 'angle', range: 'any', value: 0.5 });
    expect(amount.valuesFor(1)).toMatchObject({ about: 'drag', turn: 1, axisX: 0, axisY: 1, axisZ: 0, moveX: 0 });
  });

  it('of a box is the factor along its axis, or along all of them, in the frame', () => {
    const [x, y, z] = WORLD_FRAME_AXES;
    const amount = scaledBy([y, z, x], 1, 2);
    expect(amount).toMatchObject({ unit: 'factor', range: 'positive', value: 2 });
    expect(amount.valuesFor(3)).toMatchObject({ scaleX: 1, scaleY: 3, scaleZ: 1, frameXY: 1, frameYZ: 1, frameZX: 1 });
    expect(scaledBy(WORLD_FRAME_AXES, null, 2).valuesFor(2)).toMatchObject({ scaleX: 2, scaleY: 2, scaleZ: 2 });
  });

  it('of nothing is the neutral one', () => {
    expect(movedBy([1, 0, 0], 0, true).valuesFor(0)).toEqual(NEUTRAL_AMOUNT);
  });
});
