import type { ScreenPoint } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { CONSTRAINT_KINDS, constraintsFor } from './constraints';
import { dimensionFor } from './dimensions';
import { EMPTY_INDEX, type ScreenIndex } from './screen-index';
import { LINE_1, TEST_LOOKUP } from './sketch.fixture';
import { CURVE_SNAP_PX, hitTest, INFERENCE_PX, snap, SNAP_PX, type ToSketch } from './snap';

/** A view looking straight at the sketch with one pixel per millimetre, y up. */
const toSketch: ToSketch = (at: ScreenPoint) => [at.x, -at.y, 0];

/** The test sketch's first line and its points as drawn by that view. */
const INDEX: ScreenIndex = {
  points: [
    { name: 1, screen: { x: 0, y: 0 }, position: [0, 0, 0] },
    { name: 2, screen: { x: 100, y: 0 }, position: [100, 0, 0] },
  ],
  curves: [
    {
      name: LINE_1,
      screen: [
        { x: 0, y: 0 },
        { x: 100, y: 0 },
      ],
    },
  ],
  midpoints: [{ line: LINE_1, screen: { x: 50, y: 0 }, position: [50, 0, 0] }],
  labels: [{ constraint: 13, box: { left: 60, top: -30, right: 80, bottom: -20 } }],
};

describe('snap', () => {
  it('snaps to a point within the pixel distance', () => {
    expect(snap({ x: 100 - SNAP_PX + 1, y: 2 }, INDEX, toSketch, null)).toEqual({
      position: [100, 0, 0],
      target: { kind: 'point', point: 2 },
      inference: null,
    });
  });

  it('snaps to the middle of a line', () => {
    expect(snap({ x: 52, y: 3 }, INDEX, toSketch, null)?.target).toEqual({ kind: 'midpoint', line: LINE_1 });
  });

  it('snaps onto a curve at the nearest point of it', () => {
    expect(snap({ x: 30, y: CURVE_SNAP_PX - 1 }, INDEX, toSketch, null)).toEqual({
      position: [30, -0, 0],
      target: { kind: 'curve', curve: LINE_1 },
      inference: null,
    });
  });

  it('aligns a free position with the horizontal of the anchor', () => {
    const snapped = snap({ x: 200, y: -(40 + INFERENCE_PX - 1) }, INDEX, toSketch, [0, 40, 0]);
    expect(snapped).toEqual({ position: [200, 40, 0], target: { kind: 'free' }, inference: 'horizontal' });
  });

  it('aligns a free position with the vertical of the anchor', () => {
    expect(snap({ x: 3, y: -200 }, EMPTY_INDEX, toSketch, [0, 0, 0])?.inference).toBe('vertical');
  });

  it('leaves a position far from both axes free', () => {
    expect(snap({ x: 150, y: -150 }, INDEX, toSketch, [0, 0, 0])?.inference).toBeNull();
  });

  it('has no position where the view looks along the plane', () => {
    expect(snap({ x: 300, y: 300 }, INDEX, () => null, null)).toBeNull();
  });
});

describe('hitTest', () => {
  it('finds labels before points and points before curves', () => {
    expect(hitTest({ x: 70, y: -25 }, INDEX, toSketch)).toEqual({ kind: 'label', constraint: 13 });
    expect(hitTest({ x: 1, y: 1 }, INDEX, toSketch)).toEqual({ kind: 'point', name: 1 });
    expect(hitTest({ x: 30, y: 1 }, INDEX, toSketch)).toEqual({ kind: 'curve', name: LINE_1, position: [30, -0, 0] });
    expect(hitTest({ x: 30, y: 60 }, INDEX, toSketch)).toBeNull();
  });
});

describe('constraintsFor', () => {
  it('offers horizontal on lines and on two points', () => {
    expect(constraintsFor('horizontal', [LINE_1, 4], TEST_LOOKUP)).toEqual([
      { type: 'horizontalLine', line: { type: 'name', name: LINE_1 } },
      { type: 'horizontalLine', line: { type: 'name', name: 4 } },
    ]);
    expect(constraintsFor('vertical', [1, 3], TEST_LOOKUP)).toEqual([
      { type: 'verticalPoints', a: { type: 'name', name: 1 }, b: { type: 'name', name: 3 } },
    ]);
    expect(constraintsFor('horizontal', [1, LINE_1], TEST_LOOKUP)).toEqual([]);
  });

  it('offers relations of two lines only for two lines', () => {
    expect(constraintsFor('parallel', [LINE_1, 4], TEST_LOOKUP)).toEqual([
      { type: 'parallel', lineA: { type: 'name', name: LINE_1 }, lineB: { type: 'name', name: 4 } },
    ]);
    expect(constraintsFor('perpendicular', [LINE_1], TEST_LOOKUP)).toEqual([]);
  });

  it('offers tangent for a line and a circle, equal radius for two round curves', () => {
    expect(constraintsFor('tangent', [LINE_1, 6], TEST_LOOKUP)).toEqual([
      { type: 'tangent', curveA: { type: 'name', name: LINE_1 }, curveB: { type: 'name', name: 6 } },
    ]);
    expect(constraintsFor('tangent', [LINE_1, 4], TEST_LOOKUP)).toEqual([]);
    expect(constraintsFor('equalRadius', [6, 8], TEST_LOOKUP)).toEqual([
      { type: 'equalRadius', a: { type: 'name', name: 6 }, b: { type: 'name', name: 8 } },
    ]);
  });

  it('offers a point on a curve and fixing points', () => {
    expect(constraintsFor('pointOnCurve', [3, 6], TEST_LOOKUP)).toEqual([
      { type: 'pointOnCurve', point: { type: 'name', name: 3 }, curve: { type: 'name', name: 6 } },
    ]);
    expect(constraintsFor('fix', [1, 2], TEST_LOOKUP)).toEqual([
      { type: 'fix', point: { type: 'name', name: 1 } },
      { type: 'fix', point: { type: 'name', name: 2 } },
    ]);
  });

  it('offers nothing on an empty selection or a constraint', () => {
    for (const kind of CONSTRAINT_KINDS) {
      expect(constraintsFor(kind, [], TEST_LOOKUP)).toEqual([]);
      expect(constraintsFor(kind, [13], TEST_LOOKUP)).toEqual([]);
    }
  });
});

describe('dimensionFor', () => {
  it('measures the angle of two lines that are not parallel', () => {
    const lookup = {
      ...TEST_LOOKUP,
      entity: (name: number) =>
        name === 4
          ? {
              name: 4,
              geometry: { type: 'line' as const, start: 1, end: 3 },
              construction: false,
              defined: false,
              polyline: new Float32Array(0),
            }
          : TEST_LOOKUP.entity(name),
    };
    const draft = dimensionFor(
      [
        { kind: 'entity', name: LINE_1 },
        { kind: 'entity', name: 4 },
      ],
      lookup,
      false,
    );
    expect(draft?.unit).toBe('angle');
    expect(draft?.target).toMatchObject({
      kind: 'new',
      constraint: { type: 'angle', lineA: { type: 'name', name: LINE_1 }, lineB: { type: 'name', name: 4 } },
    });
    expect(draft?.value).toBeCloseTo(Math.PI / 2);
  });

  it('asks for more than a single line until the pick is complete', () => {
    expect(dimensionFor([{ kind: 'entity', name: LINE_1 }], TEST_LOOKUP, false)).toBeNull();
  });
});
