import { describe, expect, it } from 'vitest';

import type { Theme, Vec3 } from '../api';
import { linearColor } from './materials';
import { cssColor, originCssColor, regionFillCssColor, VIEW_COLORS } from './palette';

const THEMES: readonly Theme[] = ['light', 'dark'];

/** The least contrast at which a thin line is found on its background: that asked for of graphics and large text. */
const LINE_CONTRAST = 3;

/** The least contrast of what must read clearly: that asked for of text. */
const CLEAR_CONTRAST = 4.5;

/** The relative luminance of an sRGB colour. */
function luminance(color: Vec3): number {
  const [r, g, b] = linearColor(color);
  return 0.2126 * r + 0.7152 * g + 0.0722 * b;
}

/** The contrast ratio of two colours, from 1 (none) to 21 (black on white). */
function contrast(a: Vec3, b: Vec3): number {
  const [low, high] = [luminance(a), luminance(b)].toSorted((x, y) => x - y);
  return ((high ?? 0) + 0.05) / ((low ?? 0) + 0.05);
}

/** A colour without its opacity. */
const opaquePart = ([r, g, b]: readonly [number, number, number, number]): Vec3 => [r, g, b];

describe.each(THEMES)('the colours of the view in the theme %s', (theme) => {
  const colors = VIEW_COLORS[theme];
  /** The least contrast of a colour over the whole gradient, which is the one at an end of it. */
  const onBackground = (color: Vec3) =>
    Math.min(contrast(color, colors.backgroundTop), contrast(color, colors.backgroundBottom));

  it('shows what lies on the background clearly: edges without faces and the vertices of a cage', () => {
    for (const color of [opaquePart(colors.bareEdges[0]), colors.cageDot]) {
      expect(onBackground(color)).toBeGreaterThanOrEqual(CLEAR_CONTRAST);
    }
  });

  it('lets the cage recede and still be found, and sketch curves, the origin, the ghost and the context too', () => {
    for (const color of [
      colors.sketchStroke[0],
      colors.cageSmooth,
      colors.origin,
      opaquePart(colors.ghostEdge),
      opaquePart(colors.contextEdge),
    ]) {
      expect(onBackground(color)).toBeGreaterThanOrEqual(LINE_CONTRAST);
    }
    expect(onBackground(colors.cageSmooth)).toBeLessThan(onBackground(colors.cageDot));
  });

  it('draws what is faded nearer to the background than what is plain', () => {
    const [plain, faded] = colors.sketchStroke;
    expect(onBackground(faded)).toBeLessThan(onBackground(plain));
    expect(colors.faceTint[1]).toBe(colors.backgroundTop);
  });

  it('clears to a colour between the ends of its gradient', () => {
    colors.backgroundPlain.forEach((channel, i) => {
      const ends = [colors.backgroundTop[i] ?? Number.NaN, colors.backgroundBottom[i] ?? Number.NaN];
      expect(channel).toBeGreaterThan(Math.min(...ends));
      expect(channel).toBeLessThan(Math.max(...ends));
    });
  });

  it('gives the UI the colours of the origin and of a plain region for the overlay', () => {
    const [r, g, b, opacity] = colors.regionFill[0];
    expect(regionFillCssColor(theme)).toBe(cssColor([r, g, b], opacity));
    expect(originCssColor(theme)).toBe(cssColor(colors.origin));
  });
});

describe('the themes', () => {
  it('share the colours of emphasis, and the edges on the faces of the model', () => {
    const { light, dark } = VIEW_COLORS;
    expect(dark.sketchStroke.slice(2)).toEqual(light.sketchStroke.slice(2));
    expect(dark.edges.slice(2)).toEqual(light.edges.slice(2));
    expect(dark.edges[0]).toEqual(light.edges[0]);
  });

  it('have backgrounds of opposite brightness', () => {
    expect(luminance(VIEW_COLORS.dark.backgroundBottom)).toBeLessThan(luminance(VIEW_COLORS.light.backgroundTop));
  });
});
