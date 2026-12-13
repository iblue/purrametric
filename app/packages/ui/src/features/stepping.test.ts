import { describe, expect, it } from 'vitest';

import { RADIANS_PER_DEGREE } from './expression';
import { FULL_TURN } from './expression';
import { bounded, snapped, stepped, WHEEL_STEP_PIXELS, WheelSteps } from './stepping';

/** `WheelEvent.deltaMode` of deltas in pixels and in lines. */
const PIXELS = 0;
const LINES = 1;

describe('stepped', () => {
  it('steps densities by a tenth of g/cm³ while keeping wire values in g/mm³', () => {
    expect(stepped('density', 0.00785, 1, 'positive')).toBeCloseTo(0.0079);
    expect(stepped('density', 0.00785, -1, 'positive')).toBeCloseTo(0.0078);
    expect(stepped('density', 0.0001, -1, 'positive')).toBeCloseTo(0.0001);
  });
  it('steps a length on the grid by whole millimetres either way', () => {
    expect(stepped('length', 10, 1, 'positive')).toBe(11);
    expect(stepped('length', 10, -1, 'positive')).toBe(9);
    expect(stepped('length', 10, 3, 'positive')).toBe(13);
  });

  it('takes a value between two steps to the next one in the direction of the steps', () => {
    expect(stepped('length', 10.3, 1, 'positive')).toBe(11);
    expect(stepped('length', 10.3, -1, 'positive')).toBe(10);
    expect(stepped('length', 10.3, -2, 'positive')).toBe(9);
  });

  it('steps an angle by whole degrees on the wire, a value off the grid by rounding alone counting as on it', () => {
    expect(stepped('angle', 90 * RADIANS_PER_DEGREE, 1, 'positive')).toBeCloseTo(91 * RADIANS_PER_DEGREE);
    const rounded = 30 * RADIANS_PER_DEGREE * (1 + 1e-15);
    expect(stepped('angle', rounded, -1, 'positive') / RADIANS_PER_DEGREE).toBeCloseTo(29);
  });

  it('stays at one step at the bottom and at a full turn at the top', () => {
    expect(stepped('length', 1, -1, 'positive')).toBe(1);
    expect(stepped('length', 0.5, -1, 'positive')).toBe(1);
    expect(stepped('angle', FULL_TURN, 1, 'positive')).toBe(FULL_TURN);
  });

  it('is the general case of a step by one, applied in turn', () => {
    expect(stepped('length', 10.3, 2, 'positive')).toBe(
      stepped('length', stepped('length', 10.3, 1, 'positive'), 1, 'positive'),
    );
    expect(stepped('length', 10.3, -2, 'positive')).toBe(
      stepped('length', stepped('length', 10.3, -1, 'positive'), -1, 'positive'),
    );
  });
});

describe('snapped and bounded', () => {
  it('keep an acute angle a step from both ends', () => {
    expect(bounded('angle', 0, 'acute')).toBe(RADIANS_PER_DEGREE);
    expect(bounded('angle', Math.PI, 'acute')).toBeCloseTo(Math.PI / 2 - RADIANS_PER_DEGREE);
    expect(bounded('angle', 0.5, 'acute')).toBe(0.5);
  });

  it('keep an angle below a half turn a step from both ends', () => {
    expect(bounded('angle', 0, 'belowHalfTurn')).toBe(RADIANS_PER_DEGREE);
    expect(bounded('angle', 2 * Math.PI, 'belowHalfTurn')).toBeCloseTo(Math.PI - RADIANS_PER_DEGREE);
    expect(bounded('angle', 2, 'belowHalfTurn')).toBe(2);
    expect(bounded('angle', 2 * Math.PI, 'upToHalfTurn')).toBe(Math.PI);
    expect(bounded('angle', 0, 'upToHalfTurn')).toBe(RADIANS_PER_DEGREE);
  });

  it('keep an angle below a full turn a step from both ends', () => {
    expect(bounded('angle', 0, 'belowFullTurn')).toBe(RADIANS_PER_DEGREE);
    expect(bounded('angle', 10, 'belowFullTurn')).toBeCloseTo(FULL_TURN - RADIANS_PER_DEGREE);
    expect(bounded('angle', 4, 'belowFullTurn')).toBe(4);
  });

  it('step a number of revolutions by a quarter turn, above 0', () => {
    expect(stepped('revolutions', 3, 1, 'positive')).toBe(3.25);
    expect(stepped('revolutions', 3.1, -1, 'positive')).toBe(3);
    expect(stepped('revolutions', 0.25, -1, 'positive')).toBe(0.25);
  });

  it('step a factor by a tenth, above 0', () => {
    expect(stepped('factor', 2, 1, 'positive')).toBeCloseTo(2.1);
    expect(stepped('factor', 0.1, -1, 'positive')).toBeCloseTo(0.1);
  });

  it('keep a share between nothing and the whole', () => {
    expect(bounded('percent', -0.2, 'share')).toBe(0);
    expect(bounded('percent', 1.3, 'share')).toBe(1);
    expect(bounded('percent', 0.4, 'share')).toBe(0.4);
    expect(stepped('percent', 0.995, 1, 'share')).toBe(1);
  });

  it('keep a share below the whole from nothing to a step below the whole, as a fraction inside it', () => {
    expect(bounded('percent', -0.2, 'shareBelowWhole')).toBe(0);
    expect(stepped('percent', 0.01, -1, 'shareBelowWhole')).toBe(0);
    expect(bounded('percent', 1.3, 'shareBelowWhole')).toBe(bounded('percent', 1.3, 'fraction'));
    expect(bounded('percent', 0.4, 'shareBelowWhole')).toBe(0.4);
  });

  it('snap a dragged value to the nearest step within the bounds', () => {
    expect(snapped('length', 12.4, 'positive')).toBe(12);
    expect(snapped('length', 12.6, 'positive')).toBe(13);
    expect(snapped('length', -3, 'positive')).toBe(1);
    expect(snapped('angle', 45.4 * RADIANS_PER_DEGREE, 'positive') / RADIANS_PER_DEGREE).toBeCloseTo(45);
    expect(snapped('angle', 7, 'positive')).toBe(FULL_TURN);
  });

  it('bound a length below only, an angle at a full turn too', () => {
    expect(bounded('length', 1e6, 'positive')).toBe(1e6);
    expect(bounded('length', 0, 'positive')).toBe(1);
    expect(bounded('angle', 0, 'positive')).toBe(RADIANS_PER_DEGREE);
    expect(bounded('angle', 10, 'positive')).toBe(FULL_TURN);
  });

  it('leave a value of any sign as it is, beyond a full turn and through 0', () => {
    expect(bounded('angle', -10, 'any')).toBe(-10);
    expect(bounded('length', 0, 'any')).toBe(0);
    expect(snapped('angle', 7, 'any') / RADIANS_PER_DEGREE).toBeCloseTo(401);
    expect(snapped('angle', -45.4 * RADIANS_PER_DEGREE, 'any') / RADIANS_PER_DEGREE).toBeCloseTo(-45);
  });
});

describe('the range that is not negative', () => {
  it('bounds a value at 0 below and an angle at a full turn above', () => {
    expect(bounded('length', -3, 'nonNegative')).toBe(0);
    expect(bounded('length', 0, 'nonNegative')).toBe(0);
    expect(bounded('length', 1e6, 'nonNegative')).toBe(1e6);
    expect(bounded('angle', -0.5, 'nonNegative')).toBe(0);
    expect(bounded('angle', 10, 'nonNegative')).toBe(FULL_TURN);
  });

  it('steps down to 0 and stays there, and snaps a drag to 0 as to any step', () => {
    expect(stepped('length', 1, -1, 'nonNegative')).toBe(0);
    expect(stepped('length', 0, -1, 'nonNegative')).toBe(0);
    expect(stepped('length', 0.4, -1, 'nonNegative')).toBe(0);
    expect(stepped('angle', 0, 1, 'nonNegative') / RADIANS_PER_DEGREE).toBeCloseTo(1);
    expect(snapped('length', 0.4, 'nonNegative')).toBe(0);
    expect(snapped('length', -2, 'nonNegative')).toBe(0);
  });

  it('steps above 0 as the positive range does', () => {
    expect(stepped('length', 10.3, -2, 'nonNegative')).toBe(stepped('length', 10.3, -2, 'positive'));
    expect(snapped('angle', 45.4 * RADIANS_PER_DEGREE, 'nonNegative')).toBe(
      snapped('angle', 45.4 * RADIANS_PER_DEGREE, 'positive'),
    );
  });
});

describe('stepped in the range of any sign', () => {
  it('steps through 0 and past a full turn as within the positive range', () => {
    expect(stepped('angle', 0, -1, 'any') / RADIANS_PER_DEGREE).toBeCloseTo(-1);
    expect(stepped('angle', FULL_TURN, 1, 'any') / RADIANS_PER_DEGREE).toBeCloseTo(361);
    expect(stepped('length', 10.3, -2, 'any')).toBe(stepped('length', 10.3, -2, 'positive'));
  });
});

describe('WheelSteps', () => {
  it('makes a step up per notch turned away from the user, and down towards', () => {
    const wheel = new WheelSteps();
    expect(wheel.steps({ deltaY: -100, deltaMode: PIXELS })).toBe(1);
    expect(wheel.steps({ deltaY: 100, deltaMode: PIXELS })).toBe(-1);
    expect(wheel.steps({ deltaY: 3, deltaMode: LINES })).toBe(-1);
  });

  it('makes at most one step per event', () => {
    expect(new WheelSteps().steps({ deltaY: -10 * WHEEL_STEP_PIXELS, deltaMode: PIXELS })).toBe(1);
  });

  it('sums the small deltas of a touchpad, and starts again when turned the other way', () => {
    const wheel = new WheelSteps();
    const small = WHEEL_STEP_PIXELS / 4;
    const steps = [1, 2, 3, 4].map(() => wheel.steps({ deltaY: -small, deltaMode: PIXELS }));
    expect(steps).toEqual([0, 0, 0, 1]);
    expect(wheel.steps({ deltaY: -3 * small, deltaMode: PIXELS })).toBe(0);
    expect(wheel.steps({ deltaY: small, deltaMode: PIXELS })).toBe(0);
    expect(wheel.steps({ deltaY: 3 * small, deltaMode: PIXELS })).toBe(-1);
  });
});
