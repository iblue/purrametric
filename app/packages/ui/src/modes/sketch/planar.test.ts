import { describe, expect, it } from 'vitest';

import {
  add,
  ARC_STEPS_PER_TURN,
  cross,
  dot,
  inSector,
  inSketch,
  norm,
  onPlane,
  rotate,
  sampleArc,
  scale,
  signedAngle,
  sub,
  unit,
  X_DIRECTION,
} from './planar';

describe('planar vectors', () => {
  it('add, subtract, scale and multiply', () => {
    expect(add([1, 2], [3, 4])).toEqual([4, 6]);
    expect(sub([1, 2], [3, 4])).toEqual([-2, -2]);
    expect(scale([1, -2], 3)).toEqual([3, -6]);
    expect(dot([1, 2], [3, 4])).toBe(11);
    expect(cross(X_DIRECTION, [0, 1])).toBe(1);
    expect(norm([3, 4])).toBe(5);
    expect(inSketch([1, 2])).toEqual([1, 2, 0]);
  });

  it('scale to unit length, and fall back for the zero vector', () => {
    expect(unit([0, 2], X_DIRECTION)).toEqual([0, 1]);
    expect(unit([0, 0], X_DIRECTION)).toBe(X_DIRECTION);
  });

  it('turn counterclockwise by a positive angle', () => {
    const [x, y] = rotate(X_DIRECTION, Math.PI / 2);
    expect(x).toBeCloseTo(0);
    expect(y).toBeCloseTo(1);
  });
});

describe('signedAngle', () => {
  it('is positive counterclockwise, negative clockwise, and independent of the lengths', () => {
    expect(signedAngle(X_DIRECTION, [0, 2])).toBeCloseTo(Math.PI / 2);
    expect(signedAngle([3, 0], [0, -1])).toBeCloseTo(-Math.PI / 2);
    expect(signedAngle(X_DIRECTION, [-1, 0])).toBeCloseTo(Math.PI);
  });
});

describe('inSector', () => {
  it('takes directions within the sweep, its bounds included, in the sweep’s sense', () => {
    const quarter = Math.PI / 2;
    expect(inSector([1, 1], X_DIRECTION, quarter)).toBe(true);
    expect(inSector([0, 1], X_DIRECTION, quarter)).toBe(true);
    expect(inSector([1, -1], X_DIRECTION, quarter)).toBe(false);
    expect(inSector([1, -1], X_DIRECTION, -quarter)).toBe(true);
    expect(inSector([1, 1], X_DIRECTION, -quarter)).toBe(false);
  });
});

describe('onPlane', () => {
  it('drops z and undoes inSketch', () => {
    expect(onPlane([3, 4, 0])).toEqual([3, 4]);
    expect(inSketch(onPlane([3, 4, 0]))).toEqual([3, 4, 0]);
  });
});

describe('sampleArc', () => {
  it('gives the values at the angles from 0 to the sweep in equal steps', () => {
    const angles = sampleArc(Math.PI, (angle) => angle);
    expect(angles).toHaveLength(ARC_STEPS_PER_TURN / 2 + 1);
    expect(angles[0]).toBe(0);
    expect(angles.at(-1)).toBe(Math.PI);
    expect(angles[1]).toBeCloseTo(Math.PI / (ARC_STEPS_PER_TURN / 2));
  });

  it('runs backwards for a negative sweep', () => {
    const angles = sampleArc(-Math.PI / 2, (angle) => angle);
    expect(angles[0]).toBeCloseTo(0);
    expect(angles.at(-1)).toBe(-Math.PI / 2);
    expect(angles).toHaveLength(ARC_STEPS_PER_TURN / 4 + 1);
  });

  it('takes at least two segments, also for a tiny or empty arc', () => {
    expect(sampleArc(1e-6, (angle) => angle)).toHaveLength(3);
    expect(sampleArc(0, (angle) => angle)).toEqual([0, 0, 0]);
  });
});
