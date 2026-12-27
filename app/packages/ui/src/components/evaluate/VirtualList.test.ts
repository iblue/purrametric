import { describe, expect, it } from 'vitest';

import { rowsInSight } from './VirtualList';

describe('rowsInSight', () => {
  it('holds the rows in sight and a few around them, within the list', () => {
    const [first, end] = rowsInSight(1000, 200, 20, 5000);
    expect(first).toBeLessThan(50);
    expect(end).toBeGreaterThan(60);
    expect(end - first).toBeLessThan(40);
    expect(rowsInSight(0, 200, 20, 5)).toEqual([0, 5]);
    expect(rowsInSight(0, 0, 20, 0)).toEqual([0, 0]);
  });

  it('is empty rather than reversed for a list that shrank above where it is scrolled to', () => {
    const [first, end] = rowsInSight(10_000, 200, 20, 10);
    expect(end).toBe(10);
    expect(first).toBeLessThanOrEqual(end);
  });
});
