// Live optimization measurements use the actual equilibria and the latest estimate.
import type { OptimizationProgress } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { translate } from '../../i18n/i18n';
import { complianceChange, massShare, remainingTime } from './results';

const sample: OptimizationProgress = {
  iteration: 2,
  total: 6,
  rounds: 30,
  cells: 500,
  splits: 0,
  merges: 0,
  compliance: 40,
  mass: 2,
  originalMass: 5,
  stress: 1,
  displacement: 0.1,
  done: false,
};

describe('equilibrium measurements', () => {
  it('uses the preceding step as the reference for signed compliance changes', () => {
    const first = { ...sample, iteration: 1, compliance: 50 };
    const next = { ...sample, iteration: 3, total: 12, compliance: 45 };
    expect(complianceChange([first, sample])).toBeCloseTo(-0.2);
    expect(complianceChange([first, sample, next])).toBeCloseTo(0.125);
    expect(complianceChange([first, sample, { ...next, compliance: sample.compliance }])).toBe(0);
  });

  it('omits the change when a relative value is undefined', () => {
    expect(complianceChange([])).toBeNull();
    expect(complianceChange([sample])).toBeNull();
    expect(complianceChange([{ ...sample, iteration: 1, compliance: 0 }, sample])).toBeNull();
  });

  it('updates the ETA when the solver extends the run and omits it once finished', () => {
    expect(remainingTime(4000, sample)).toBe(8000);
    expect(remainingTime(6000, { ...sample, iteration: 3, total: 12 })).toBe(18000);
    expect(remainingTime(24000, { ...sample, iteration: 12, total: 12, done: true })).toBeNull();
  });

  it('labels the current step without a fixed total and localizes the mass scale', () => {
    expect(translate('en', 'opt.iteration', { current: sample.iteration })).toBe('Iteration 2');
    expect(translate('de', 'opt.iteration', { current: sample.iteration })).toBe('Iteration 2');
    expect(massShare('en', 0.125, 1)).toBe('12.5%');
    expect(massShare('de', 0.125, 1)).toMatch(/^12,5\s%$/);
  });
});
