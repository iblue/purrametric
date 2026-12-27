// The contrast of colours, for the tests of the colours of the themes, of this package and of the packages above it.
// Only test files import this module (the lint rules forbid it elsewhere).
import type { Vec3 } from '../api';
import { linearColor } from '../render/materials';

/** The least contrast at which a thin line is found on its background: that asked for of graphics and large text. */
export const LINE_CONTRAST = 3;

/** The least contrast of what must read clearly: that asked for of text. */
export const CLEAR_CONTRAST = 4.5;

/**
 * The relative luminance of an sRGB colour, from 0 (black) to 1 (white).
 *
 * # Preconditions
 * None.
 */
export function luminance(color: Vec3): number {
  const [r, g, b] = linearColor(color);
  return 0.2126 * r + 0.7152 * g + 0.0722 * b;
}

/**
 * The contrast ratio of two sRGB colours, from 1 (none) to 21 (black on white).
 *
 * # Preconditions
 * None.
 */
export function contrast(a: Vec3, b: Vec3): number {
  const [low, high] = [luminance(a), luminance(b)].toSorted((x, y) => x - y);
  return ((high ?? 0) + 0.05) / ((low ?? 0) + 0.05);
}
