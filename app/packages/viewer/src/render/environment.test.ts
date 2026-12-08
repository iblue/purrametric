import { describe, expect, it } from 'vitest';

import { ViewerBug } from '../bug';
import { LOBE_TEXELS, lobeSize } from './environment';

/** The texels a lobe of the half-energy angle `angle` spans at the centre of a face of `size` texels. */
function spanned(angle: number, size: number): number {
  return (angle * size) / 2;
}

describe('lobeSize', () => {
  it('is the smallest power of two at which the lobe spans the texels it needs', () => {
    for (const angle of [0.03, 0.0555, 0.221, 0.49, Math.PI / 4, 1.2, Math.PI / 2]) {
      const size = lobeSize(angle, 256);
      expect(Number.isInteger(Math.log2(size))).toBe(true);
      expect(spanned(angle, size)).toBeGreaterThanOrEqual(LOBE_TEXELS);
      expect(spanned(angle, size / 2)).toBeLessThan(LOBE_TEXELS);
    }
  });

  it('gives the cosine lobe of the irradiance eight texels a face', () => {
    expect(lobeSize(Math.PI / 4, 256)).toBe(8);
  });

  it('is the given size for a lobe too sharp to be resolved by it, the general rule capped', () => {
    expect(lobeSize(0.001, 256)).toBe(256);
    expect(lobeSize(0.0555, 128)).toBe(128);
    expect(lobeSize(0.0555, 256)).toBe(128);
  });

  it('shrinks as the lobe widens', () => {
    let previous = Number.POSITIVE_INFINITY;
    for (const angle of [0.01, 0.05, 0.2, 0.8, 1.6]) {
      const size = lobeSize(angle, 512);
      expect(size).toBeLessThanOrEqual(previous);
      previous = size;
    }
  });

  it('refuses a lobe without width', () => {
    expect(() => lobeSize(0, 256)).toThrow(ViewerBug);
  });
});
