import { describe, expect, it } from 'vitest';

import { RADIANS_PER_DEGREE } from './expression';
import { bounded, FULL_TURN, snapped, stepped, WHEEL_STEP_PIXELS, WheelSteps } from './stepping';

/** `WheelEvent.deltaMode` of deltas in pixels and in lines. */
const PIXELS = 0;
const LINES = 1;

describe('stepped', () => {
  it('steps a length on the grid by whole millimetres either way', () => {
    expect(stepped('length', 10, 1)).toBe(11);
    expect(stepped('length', 10, -1)).toBe(9);
    expect(stepped('length', 10, 3)).toBe(13);
  });

  it('takes a value between two steps to the next one in the direction of the steps', () => {
    expect(stepped('length', 10.3, 1)).toBe(11);
    expect(stepped('length', 10.3, -1)).toBe(10);
    expect(stepped('length', 10.3, -2)).toBe(9);
  });

  it('steps an angle by whole degrees on the wire, a value off the grid by rounding alone counting as on it', () => {
    expect(stepped('angle', 90 * RADIANS_PER_DEGREE, 1)).toBeCloseTo(91 * RADIANS_PER_DEGREE);
    const rounded = 30 * RADIANS_PER_DEGREE * (1 + 1e-15);
    expect(stepped('angle', rounded, -1) / RADIANS_PER_DEGREE).toBeCloseTo(29);
  });

  it('stays at one step at the bottom and at a full turn at the top', () => {
    expect(stepped('length', 1, -1)).toBe(1);
    expect(stepped('length', 0.5, -1)).toBe(1);
    expect(stepped('angle', FULL_TURN, 1)).toBe(FULL_TURN);
  });

  it('is the general case of a step by one, applied in turn', () => {
    expect(stepped('length', 10.3, 2)).toBe(stepped('length', stepped('length', 10.3, 1), 1));
    expect(stepped('length', 10.3, -2)).toBe(stepped('length', stepped('length', 10.3, -1), -1));
  });
});

describe('snapped and bounded', () => {
  it('snap a dragged value to the nearest step within the bounds', () => {
    expect(snapped('length', 12.4)).toBe(12);
    expect(snapped('length', 12.6)).toBe(13);
    expect(snapped('length', -3)).toBe(1);
    expect(snapped('angle', 45.4 * RADIANS_PER_DEGREE) / RADIANS_PER_DEGREE).toBeCloseTo(45);
    expect(snapped('angle', 7)).toBe(FULL_TURN);
  });

  it('bound a length below only, an angle at a full turn too', () => {
    expect(bounded('length', 1e6)).toBe(1e6);
    expect(bounded('length', 0)).toBe(1);
    expect(bounded('angle', 0)).toBe(RADIANS_PER_DEGREE);
    expect(bounded('angle', 10)).toBe(FULL_TURN);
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
