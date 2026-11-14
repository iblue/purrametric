import { describe, expect, it } from 'vitest';

import { ViewerBug } from '../bug';
import { near } from '../testing/matchers';
import { depthReach, INITIAL_POSE, viewProjectionMatrix } from '../camera/camera';
import { fromColumns, transformPoint } from '../math/mat4';
import { add, cross, scale, X_AXIS, Y_AXIS, Z_AXIS } from '../math/vec3';
import { keeps, NO_SECTION, normalizedSection, sectionDevicePlane, sectionPlane } from './section';

describe('normalizedSection', () => {
  it('gives the normal unit length and scales the offset with it, cutting the same half space', () => {
    const section = normalizedSection({ normal: [0, 0, 2], offset: 6 });
    expect(section.normal).toEqual(near([0, 0, 1]));
    expect(section.offset).toBeCloseTo(3);
  });

  it('rejects a section without a normal or with a value that is not finite', () => {
    expect(() => normalizedSection({ normal: [0, 0, 0], offset: 1 })).toThrow(ViewerBug);
    expect(() => normalizedSection({ normal: [Number.NaN, 0, 1], offset: 1 })).toThrow(ViewerBug);
    expect(() => normalizedSection({ normal: [0, 0, 1], offset: Number.POSITIVE_INFINITY })).toThrow(ViewerBug);
  });
});

describe('sectionPlane', () => {
  it('gives the plane of no section for none, whose zero normal keeps every point', () => {
    expect(sectionPlane(null)).toBe(NO_SECTION);
    expect(NO_SECTION.slice(0, 3)).toEqual([0, 0, 0]);
    expect(NO_SECTION[3]).toBeGreaterThan(0);
  });

  it('moves the plane by the slack towards the removed side', () => {
    expect(sectionPlane({ normal: [1, 0, 0], offset: 2 })).toEqual([1, 0, 0, 2]);
    expect(sectionPlane({ normal: [1, 0, 0], offset: 2 }, 0.5)).toEqual([1, 0, 0, 2.5]);
  });
});

describe('keeps', () => {
  it('keeps the points on the kept side and on the plane within the tolerance', () => {
    const section = { normal: [0, 1, 0] as const, offset: 1 };
    expect(keeps(section, [0, 0.5, 0], 0)).toBe(true);
    expect(keeps(section, [0, 1.05, 0], 0.1)).toBe(true);
    expect(keeps(section, [0, 1.2, 0], 0.1)).toBe(false);
    expect(keeps(null, [0, 1e9, 0], 0)).toBe(true);
  });
});

/** The depth a plane in device coordinates gives at the place of a projected point, less the point's depth. */
function depthOff(plane: readonly [number, number, number, number], p: readonly [number, number, number]): number {
  return -(plane[0] * p[0] + plane[1] * p[1] + plane[3]) / plane[2] - p[2];
}

describe('sectionDevicePlane', () => {
  const viewProjection = viewProjectionMatrix(
    INITIAL_POSE,
    { width: 200, height: 100 },
    depthReach(INITIAL_POSE, { min: [0, 0, 0], max: [10, 10, 10] }),
  );

  it('holds the projections of the points of the plane and of no other point', () => {
    const section = normalizedSection({ normal: [1, 2, -0.5], offset: 3 });
    const plane = sectionDevicePlane(sectionPlane(section), viewProjection);
    expect(plane).not.toBeNull();
    if (plane === null) {
      return;
    }
    const n = section.normal;
    const base = scale(n, section.offset);
    const along = add(base, scale(cross(n, Z_AXIS), 3));
    for (const p of [base, along]) {
      expect(depthOff(plane, transformPoint(viewProjection, p))).toBeCloseTo(0, 6);
    }
    const off = add(base, n);
    expect(Math.abs(depthOff(plane, transformPoint(viewProjection, off)))).toBeGreaterThan(1e-4);
  });

  it('gives none for no section, and for a plane seen edge on', () => {
    expect(sectionDevicePlane(NO_SECTION, viewProjection)).toBeNull();
    const identity = fromColumns(X_AXIS, Y_AXIS, Z_AXIS, [0, 0, 0]);
    expect(sectionDevicePlane([1, 0, 0, 2], identity)).toBeNull();
    expect(sectionDevicePlane([0, 0, 1, 2], identity)).toEqual(near([0, 0, 1, -2], 6));
  });
});
