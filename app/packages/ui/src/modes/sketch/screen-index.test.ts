import { describe, expect, it } from 'vitest';

import { nearest, nearestCurve, type ScreenIndex } from './screen-index';

const NO_CURVES: ScreenIndex = { points: [], curves: [], midpoints: [], snapPoints: [], labels: [], origin: null };

const lineAt = (name: number, y: number) => ({
  name,
  screen: [
    { x: 0, y },
    { x: 10, y },
  ],
});

describe('nearest', () => {
  it('takes the nearest within the distance, the first at equal distance', () => {
    const items = [
      { name: 1, screen: { x: 4, y: 0 } },
      { name: 2, screen: { x: 0, y: 2 } },
      { name: 3, screen: { x: 0, y: 2 } },
    ];
    expect(nearest(items, { x: 0, y: 0 }, 5)?.name).toBe(2);
    expect(nearest(items, { x: 0, y: 0 }, 1)).toBeNull();
  });
});

describe('nearestCurve', () => {
  it('takes the nearest curve with its nearest point', () => {
    const index = { ...NO_CURVES, curves: [lineAt(1, 5), lineAt(2, 2)] };
    expect(nearestCurve(index, { x: 4, y: 0 }, 6)).toEqual({ name: 2, point: { x: 4, y: 2 } });
    expect(nearestCurve(index, { x: 4, y: 0 }, 1)).toBeNull();
  });

  it('takes the first curve at equal distance', () => {
    const index = { ...NO_CURVES, curves: [lineAt(1, 2), lineAt(2, 2)] };
    expect(nearestCurve(index, { x: 4, y: 0 }, 6)?.name).toBe(1);
  });
});
