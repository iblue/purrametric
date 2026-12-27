import { describe, expect, it } from 'vitest';

import type { Vec3 } from '../api';
import { contrast, luminance } from './contrast';

const BLACK: Vec3 = [0, 0, 0];
const WHITE: Vec3 = [1, 1, 1];

describe('the contrast of colours', () => {
  it('has luminances from black to white, green the brightest channel', () => {
    expect(luminance(BLACK)).toBe(0);
    expect(luminance(WHITE)).toBeCloseTo(1);
    expect(luminance([0, 1, 0])).toBeGreaterThan(luminance([1, 0, 0]));
    expect(luminance([1, 0, 0])).toBeGreaterThan(luminance([0, 0, 1]));
  });

  it('goes from none to that of black on white, whichever colour comes first', () => {
    expect(contrast(WHITE, WHITE)).toBe(1);
    expect(contrast(BLACK, WHITE)).toBeCloseTo(21);
    expect(contrast(WHITE, BLACK)).toBe(contrast(BLACK, WHITE));
  });
});
