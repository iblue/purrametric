import { describe, expect, it } from 'vitest';

import {
  nearestOnScreen,
  nearestOnSegment,
  screenDelta,
  screenDistance,
  screenLength,
  segmentParameter,
} from './screen';

const PRECISION = 9;

describe('screen arithmetic', () => {
  it('subtracts positions and measures the difference', () => {
    expect(screenDelta({ x: 5, y: 7 }, { x: 2, y: 3 })).toEqual({ x: 3, y: 4 });
    expect(screenLength({ x: 3, y: 4 })).toBe(5);
    expect(screenDistance({ x: 1, y: 1 }, { x: 4, y: 5 })).toBe(5);
  });

  it('finds the nearest point of a screen segment', () => {
    expect(segmentParameter(5, 3, 0, 0, 10, 0)).toBeCloseTo(0.5, PRECISION);
    expect(segmentParameter(-5, 3, 0, 0, 10, 0)).toBe(0);
    expect(segmentParameter(15, 3, 0, 0, 10, 0)).toBe(1);
    expect(segmentParameter(1, 1, 2, 2, 2, 2)).toBe(0);
  });

  it('gives the distance from a segment and its nearest point', () => {
    const a = { x: 0, y: 0 };
    const b = { x: 10, y: 0 };
    expect(nearestOnSegment({ x: 4, y: 3 }, a, b)).toEqual({ distance: 3, point: { x: 4, y: 0 } });
    expect(nearestOnSegment({ x: 13, y: 4 }, a, b)).toEqual({ distance: 5, point: b });
    expect(nearestOnSegment({ x: 3, y: 4 }, a, a)).toEqual({ distance: 5, point: a });
  });
});

const screenOf = (item: { screen: { x: number; y: number } }) => item.screen;

describe('nearestOnScreen', () => {
  const at = { x: 0, y: 0 };
  const items = [
    { name: 'far', screen: { x: 6, y: 0 } },
    { name: 'near', screen: { x: 0, y: 3 } },
    { name: 'twin', screen: { x: 0, y: -3 } },
  ];

  it('takes the nearest within the radius, with its distance', () => {
    expect(nearestOnScreen(items, at, 10, screenOf)).toEqual({ item: items[1], distance: 3 });
    expect(nearestOnScreen(items.slice(0, 1), at, 6, screenOf)?.item).toBe(items[0]);
  });

  it('takes none beyond the radius', () => {
    expect(nearestOnScreen(items, at, 2, screenOf)).toBeNull();
    expect(nearestOnScreen([], at, 10, screenOf)).toBeNull();
  });

  it('takes the first of several at equal distance', () => {
    expect(nearestOnScreen(items, at, 10, screenOf)?.item.name).toBe('near');
    expect(nearestOnScreen(items.toReversed(), at, 10, screenOf)?.item.name).toBe('twin');
  });

  it('skips items without a position on the screen', () => {
    const hit = nearestOnScreen(items, at, 10, (item) => (item.name === 'near' ? null : item.screen));
    expect(hit?.item.name).toBe('twin');
  });

  it('asks accept only for items within the radius and takes the nearest it accepts', () => {
    const asked: string[] = [];
    const hit = nearestOnScreen(items, at, 4, screenOf, (item) => {
      asked.push(item.name);
      return item.name !== 'near';
    });
    expect(hit?.item.name).toBe('twin');
    expect(asked).toEqual(['near', 'twin']);
  });

  it('takes the one in front of those at the same place, half a pixel apart at most, that it accepts', () => {
    const stack = [
      { name: 'behind', screen: { x: 3, y: 0 }, depth: 9 },
      { name: 'front', screen: { x: 3.4, y: 0 }, depth: 1 },
      { name: 'middle', screen: { x: 3.1, y: 0 }, depth: 5 },
      { name: 'beside', screen: { x: 4, y: 0 }, depth: 0 },
    ];
    type Item = (typeof stack)[number];
    const covers = (a: Item, b: Item) => a.depth < b.depth;
    const origin = { x: 0, y: 0 };
    const found = (accept: (item: Item) => boolean) =>
      nearestOnScreen(stack, origin, 10, (item) => item.screen, accept, covers)?.item.name;
    expect(found(() => true)).toBe('front');
    expect(found(({ name }) => name !== 'front')).toBe('middle');
    expect(found(({ name }) => name === 'beside')).toBe('beside');
    expect(found(() => false)).toBeUndefined();
  });
});
