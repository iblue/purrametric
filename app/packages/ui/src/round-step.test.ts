import { describe, expect, it } from 'vitest';

import { roundStep } from './round-step';

describe('roundStep', () => {
  it('takes the smallest of 1, 2 and 5 times a power of ten that is not below the least', () => {
    expect(roundStep(1)).toBe(1);
    expect(roundStep(1.5)).toBe(2);
    expect(roundStep(3)).toBe(5);
    expect(roundStep(7)).toBe(10);
    expect(roundStep(0.03)).toBeCloseTo(0.05);
    expect(roundStep(1200)).toBe(2000);
  });
});
