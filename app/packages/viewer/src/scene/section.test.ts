import { describe, expect, it } from 'vitest';

import { ViewerBug } from '../bug';
import { near } from '../testing/matchers';
import { keeps, NO_SECTION, normalizedSection, sectionPlane } from './section';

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
