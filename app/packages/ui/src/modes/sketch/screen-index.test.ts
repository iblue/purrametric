import { describe, expect, it } from 'vitest';

import { boxesOverlap, freeBox, middleOfPath, nearest, nearestCurve, type ScreenIndex } from './screen-index';

const NO_CURVES: ScreenIndex = { points: [], curves: [], midpoints: [], snapPoints: [], labels: [], origin: null };

const lineAt = (name: number, y: number) => ({
  name,
  turn: 0,
  screen: [
    { x: 0, y },
    { x: 10, y },
  ],
});

describe('nearest', () => {
  it('takes the nearest within the distance, the first at equal distance', () => {
    const items = [
      { name: 1, turn: 0, screen: { x: 4, y: 0 } },
      { name: 2, turn: 0, screen: { x: 0, y: 2 } },
      { name: 3, turn: 0, screen: { x: 0, y: 2 } },
    ];
    expect(nearest(items, { x: 0, y: 0 }, 5)?.name).toBe(2);
    expect(nearest(items, { x: 0, y: 0 }, 1)).toBeNull();
  });
});

describe('nearestCurve', () => {
  it('takes the nearest curve with its nearest point', () => {
    const index = { ...NO_CURVES, curves: [lineAt(1, 5), lineAt(2, 2)] };
    expect(nearestCurve(index, { x: 4, y: 0 }, 6)).toEqual({
      curve: lineAt(2, 2),
      point: { x: 4, y: 2 },
      position: null,
    });
    expect(nearestCurve(index, { x: 4, y: 0 }, 1)).toBeNull();
  });

  it('takes the first curve at equal distance', () => {
    const index = { ...NO_CURVES, curves: [lineAt(1, 2), lineAt(2, 2)] };
    expect(nearestCurve(index, { x: 4, y: 0 }, 6)?.curve.name).toBe(1);
  });

  it('finds a curve on the turn it is drawn nearest on, and as itself where its copy lies on it', () => {
    const copy = { ...lineAt(1, 2), turn: 1 };
    expect(nearestCurve({ ...NO_CURVES, curves: [lineAt(1, 5), copy] }, { x: 4, y: 0 }, 6)?.curve.turn).toBe(1);
    expect(nearestCurve({ ...NO_CURVES, curves: [lineAt(1, 2), copy] }, { x: 4, y: 0 }, 6)?.curve.turn).toBe(0);
  });
});

describe('boxesOverlap', () => {
  const box = { left: 0, top: 0, right: 10, bottom: 10 };

  it('tells overlapping boxes from boxes that only touch or lie apart', () => {
    expect(boxesOverlap(box, { left: 5, top: 5, right: 15, bottom: 15 })).toBe(true);
    expect(boxesOverlap(box, { left: 10, top: 0, right: 20, bottom: 10 })).toBe(false);
    expect(boxesOverlap(box, { left: 0, top: 20, right: 10, bottom: 30 })).toBe(false);
  });
});

describe('freeBox', () => {
  it('centres the box on the point where it is free', () => {
    expect(freeBox({ x: 5, y: 5 }, 10, 4, 2, [{ left: 20, top: 0, right: 30, bottom: 10 }])).toEqual({
      left: 0,
      top: 3,
      right: 10,
      bottom: 7,
    });
  });

  it('lines up boxes that want the same spot side by side, none covering another', () => {
    const placed: { left: number; top: number; right: number; bottom: number }[] = [];
    for (let i = 0; i < 3; i++) {
      placed.push(freeBox({ x: 5, y: 5 }, 10, 4, 2, placed));
    }
    expect(placed.map((box) => box.left)).toEqual([0, 12, 24]);
    for (const [i, a] of placed.entries()) {
      for (const b of placed.slice(i + 1)) {
        expect(boxesOverlap(a, b)).toBe(false);
      }
    }
  });

  it('moves past a box it meets after moving past another', () => {
    const placed = [
      { left: 0, top: 0, right: 10, bottom: 10 },
      { left: 11, top: 0, right: 20, bottom: 10 },
    ];
    expect(freeBox({ x: 5, y: 5 }, 6, 4, 1, placed).left).toBe(21);
  });
});

describe('middleOfPath', () => {
  it('lies halfway along the path as drawn, not at its middle point', () => {
    const [start, near, corner, end] = [
      { x: 0, y: 0 },
      { x: 1, y: 0 },
      { x: 2, y: 0 },
      { x: 2, y: 10 },
    ] as const;
    expect(middleOfPath([start, corner])).toEqual(near);
    expect(middleOfPath([start, near, corner, end])).toEqual({ x: 2, y: 4 });
  });

  it('leaves out what lies behind the camera, and is none without a segment', () => {
    const [a, b, c, d] = [0, 4, 100, 104].map((x) => ({ x, y: 0 }));
    expect(middleOfPath([a ?? null, b ?? null, null, c ?? null, d ?? null])).toEqual({ x: 4, y: 0 });
    expect(middleOfPath([])).toBeNull();
    expect(middleOfPath([{ x: 1, y: 1 }])).toBeNull();
    expect(
      middleOfPath([
        { x: 1, y: 1 },
        { x: 1, y: 1 },
      ]),
    ).toEqual({ x: 1, y: 1 });
  });
});
