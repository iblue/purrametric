import { describe, expect, it } from 'vitest';

import { GRID_MIN_PX, gridLines, gridStep, MAX_GRID_LINES, nearestOnGrid } from './grid';

describe('gridStep', () => {
  it('takes the smallest multiple that keeps the lines apart', () => {
    expect(gridStep(1 / GRID_MIN_PX)).toBeCloseTo(1);
    expect(gridStep(1.5 / GRID_MIN_PX)).toBeCloseTo(2);
    expect(gridStep(3 / GRID_MIN_PX)).toBeCloseTo(5);
    expect(gridStep(7 / GRID_MIN_PX)).toBeCloseTo(10);
    expect(gridStep(0.03 / GRID_MIN_PX)).toBeCloseTo(0.05);
  });

  it('keeps the lines at least the least distance apart at every zoom', () => {
    for (const pixel of [1e-4, 0.0123, 0.5, 1, 7.7, 1234]) {
      expect(gridStep(pixel) / pixel).toBeGreaterThanOrEqual(GRID_MIN_PX * (1 - 1e-9));
    }
  });
});

describe('nearestOnGrid', () => {
  it('rounds both coordinates', () => {
    expect(nearestOnGrid([12, -7.4, 0], 5)).toEqual([10, -5, 0]);
  });
});

describe('gridLines', () => {
  it('lists the lines in a range, its ends included', () => {
    expect(gridLines(-5, 10, 5)).toEqual([-5, 0, 5, 10]);
  });

  it('has none in a range between two lines', () => {
    expect(gridLines(1, 2, 5)).toEqual([]);
  });

  it('gives up on more lines than make sense', () => {
    expect(gridLines(0, MAX_GRID_LINES, 1)).toBeNull();
    expect(gridLines(0, MAX_GRID_LINES - 1, 1)).toHaveLength(MAX_GRID_LINES);
  });
});
