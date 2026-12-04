import { describe, expect, it } from 'vitest';

import {
  directionsAt,
  directionsOf,
  directionsOn,
  leavingCurves,
  leavingPoint,
  NEAREST_LINES,
  nearestLines,
  NO_OUTSIDE_CURVES,
  pathsOf,
} from './guides';
import { lookupSketch } from './sketch-model';
import { LINE_1, MODEL, MODEL_LOOKUP, TEST_LOOKUP, TEST_SKETCH } from './sketch.fixture';

describe('directionsAt', () => {
  it('offers along and across a line at the point', () => {
    expect(directionsAt(1, TEST_LOOKUP)).toEqual([
      { inference: { kind: 'parallel', curve: LINE_1 }, direction: [1, 0] },
      { inference: { kind: 'perpendicular', curve: LINE_1 }, direction: [-0, 1] },
    ]);
  });

  it('offers the tangent of an arc that ends at the point, and nothing at its middle', () => {
    const sketch = {
      ...TEST_SKETCH,
      points: [
        { name: 20, position: [0, 0, 0] as const, defined: false, derivation: null, copy: null },
        { name: 21, position: [5, 0, 0] as const, defined: false, derivation: null, copy: null },
        { name: 22, position: [0, 5, 0] as const, defined: false, derivation: null, copy: null },
        { name: 23, position: [-5, 0, 0] as const, defined: false, derivation: null, copy: null },
      ],
      entities: [
        {
          name: 30,
          geometry: { type: 'arc', center: 20, start: 21, mid: 22, end: 23 } as const,
          construction: false,
          defined: false,
          polylines: [new Float32Array()],
          derivation: null,
          copy: null,
        },
      ],
    };
    const lookup = lookupSketch(sketch);
    const [tangent] = directionsAt(21, lookup);
    expect(tangent?.inference).toEqual({ kind: 'tangent', curve: 30 });
    expect(tangent?.direction[0]).toBeCloseTo(0);
    expect(tangent?.direction[1]).toBeCloseTo(1);
    expect(directionsAt(22, lookup)).toEqual([]);
  });

  it('offers nothing at a point no curve ends at', () => {
    expect(directionsAt(9999, TEST_LOOKUP)).toEqual([]);
  });
});

/** A half circle of radius 5 around the origin from (5, 0) over (0, 5) to (-5, 0), and a line from (10, 10) to (20, 10). */
const ARC_AND_LINE = lookupSketch({
  ...TEST_SKETCH,
  points: [
    { name: 20, position: [0, 0, 0], defined: false, derivation: null, copy: null },
    { name: 21, position: [5, 0, 0], defined: false, derivation: null, copy: null },
    { name: 22, position: [0, 5, 0], defined: false, derivation: null, copy: null },
    { name: 23, position: [-5, 0, 0], defined: false, derivation: null, copy: null },
    { name: 24, position: [10, 10, 0], defined: false, derivation: null, copy: null },
    { name: 25, position: [20, 10, 0], defined: false, derivation: null, copy: null },
  ],
  entities: [
    {
      name: 30,
      geometry: { type: 'arc', center: 20, start: 21, mid: 22, end: 23 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
    },
    {
      name: 31,
      geometry: { type: 'line', start: 24, end: 25 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
    },
    {
      name: 32,
      geometry: { type: 'circle', center: 20, radius: 5 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
    },
  ],
  constraints: [{ name: 40, constraint: { type: 'pointOnCurve', point: 25, curve: 32 }, dimension: null }],
});

describe('directionsOn', () => {
  it('offers the tangent at any place of a circle or an arc', () => {
    for (const curve of [30, 32]) {
      const [tangent, ...others] = directionsOn(curve, [3, 4, 0], ARC_AND_LINE);
      expect(others).toEqual([]);
      expect(tangent?.inference).toEqual({ kind: 'tangent', curve });
      expect(tangent?.direction[0]).toBeCloseTo(-0.8);
      expect(tangent?.direction[1]).toBeCloseTo(0.6);
    }
  });

  it('offers along and across on a line', () => {
    expect(directionsOn(31, [15, 10, 0], ARC_AND_LINE).map((d) => d.inference.kind)).toEqual([
      'parallel',
      'perpendicular',
    ]);
  });

  it('asks about a curve outside the sketch, and offers nothing it does not know', () => {
    const centre = { center: () => [0, 0, 0] as const, direction: () => null };
    expect(directionsOn(MODEL.circle, [5, 0, 0], MODEL_LOOKUP, centre)[0]?.inference.kind).toBe('tangent');
    const line = { center: () => null, direction: () => [0, 1] as const };
    expect(directionsOn(MODEL.line, [5, 0, 0], MODEL_LOOKUP, line).map((d) => d.direction)).toEqual([
      [0, 1],
      [-1, 0],
    ]);
    expect(directionsOn(MODEL.ellipse, [5, 0, 0], MODEL_LOOKUP)).toEqual([]);
  });
});

describe('directionsAt on a point kept on a curve', () => {
  it('offers the directions of the curve the point is kept on', () => {
    const kinds = directionsAt(25, ARC_AND_LINE).map((d) => d.inference);
    expect(kinds).toContainEqual({ kind: 'tangent', curve: 32 });
    expect(kinds).toContainEqual({ kind: 'parallel', curve: 31 });
  });
});

/** A row of the screen as a curve. */
const row = (name: number, y: number) => ({
  name,
  turn: 0,
  screen: [
    { x: 0, y },
    { x: 100, y },
  ],
});

describe('leavingPoint', () => {
  it('runs on from the end of a line or an arc, away from it', () => {
    expect(leavingPoint(24, ARC_AND_LINE, NO_OUTSIDE_CURVES)).toEqual({ curve: 31, direction: [-1, -0], fixed: true });
    const atArc = leavingPoint(21, ARC_AND_LINE, NO_OUTSIDE_CURVES);
    expect(atArc?.curve).toBe(30);
    expect(atArc?.fixed).toBe(true);
    expect(atArc?.direction[1]).toBeCloseTo(-1);
  });

  it('offers nothing for a point on no curve', () => {
    expect(leavingPoint(20, ARC_AND_LINE, NO_OUTSIDE_CURVES)).toBeNull();
    expect(leavingPoint(9999, ARC_AND_LINE, NO_OUTSIDE_CURVES)).toBeNull();
  });
});

describe('leavingCurves', () => {
  it('runs along the curve either way', () => {
    const leaving = leavingCurves([32], [3, 4, 0], ARC_AND_LINE, NO_OUTSIDE_CURVES);
    expect(leaving?.curve).toBe(32);
    expect(leaving?.fixed).toBe(false);
    expect(leaving?.direction[0]).toBeCloseTo(-0.8);
  });

  it('takes the first curve that has a tangent, and none without', () => {
    expect(leavingCurves([9999, 31], [15, 10, 0], ARC_AND_LINE, NO_OUTSIDE_CURVES)?.curve).toBe(31);
    expect(leavingCurves([9999], [15, 10, 0], ARC_AND_LINE, NO_OUTSIDE_CURVES)).toBeNull();
  });
});

describe('nearestLines', () => {
  const lines = lookupSketch({
    ...TEST_SKETCH,
    entities: [1, 2, 3, 4].map((name) => ({
      name,
      geometry: { type: 'line' as const, start: 1, end: 2 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
    })),
  });

  it('takes the lines nearest to the pointer, nearest first, at most so many', () => {
    const curves = [row(1, 400), row(2, 10), row(3, 30), row(4, 20)];
    const near = nearestLines(curves, { x: 50, y: 0 }, lines).map(({ name }) => name);
    expect(near).toHaveLength(NEAREST_LINES);
    expect(near).toEqual([2, 4, 3]);
  });

  it('passes over a curve that is no line, and one not on the screen', () => {
    const curves = [row(9999, 5), { name: 1, turn: 0, screen: [null, null] }];
    expect(nearestLines(curves, { x: 50, y: 0 }, lines)).toEqual([]);
  });
});

describe('pathsOf', () => {
  it('goes on from both ends of a line, away from it', () => {
    const paths = pathsOf(ARC_AND_LINE).filter(({ curve }) => curve === 31);
    expect(paths).toEqual([
      { curve: 31, straight: true, origin: [20, 10, 0], direction: [1, 0] },
      { curve: 31, straight: true, origin: [10, 10, 0], direction: [-1, -0] },
    ]);
  });

  it('goes on from both ends of an arc along its tangent, away from it', () => {
    const paths = pathsOf(ARC_AND_LINE).filter(({ curve }) => curve === 30);
    expect(paths).toHaveLength(2);
    // At (5, 0) the arc leaves upwards, towards its middle: the path goes down. At (-5, 0) as well.
    for (const { direction, straight } of paths) {
      expect(straight).toBe(false);
      expect(direction[0]).toBeCloseTo(0);
      expect(direction[1]).toBeCloseTo(-1);
    }
  });

  it('offers none of a circle, and none of what a preview shows', () => {
    expect(pathsOf(ARC_AND_LINE).some(({ curve }) => curve === 32)).toBe(false);
    const previewed = lookupSketch({ ...ARC_AND_LINE.sketch, previewed: true, created: [[31]] });
    expect(pathsOf(previewed).some(({ curve }) => curve === 31)).toBe(false);
  });
});

describe('directionsOf', () => {
  it('reads the direction of a line of the sketch as it lies now', () => {
    const directions = directionsOf([{ name: LINE_1, direction: [0, 1] }], TEST_LOOKUP);
    expect(directions[0]).toEqual({ inference: { kind: 'parallel', curve: LINE_1 }, direction: [1, 0] });
  });

  it('keeps the remembered direction of a line outside the sketch', () => {
    const directions = directionsOf([{ name: MODEL.line, direction: [0, 1] }], MODEL_LOOKUP);
    expect(directions[0]).toEqual({ inference: { kind: 'parallel', curve: MODEL.line }, direction: [0, 1] });
    expect(directions[1]?.inference).toEqual({ kind: 'perpendicular', curve: MODEL.line });
  });

  it('offers nothing for a line that is gone', () => {
    expect(directionsOf([{ name: 9999, direction: [1, 0] }], TEST_LOOKUP)).toEqual([]);
  });
});
