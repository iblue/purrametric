import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { CASING_COLORS, CASING_RIM, paintCasing } from './casing';

/** The width of the lines of the tests, in CSS pixels. */
const WIDTH = 2;

describe('paintCasing', () => {
  it('draws the lines once in the colour of the casing, a rim wider on each side, in the dark theme', () => {
    const context = silentContext({ strokeStyle: '', fillStyle: '', lineWidth: 1 });
    const styles: unknown[] = [];
    paintCasing({ context, theme: 'dark' }, WIDTH, () =>
      styles.push([context.strokeStyle, context.fillStyle, context.lineWidth]),
    );
    expect(styles).toEqual([[CASING_COLORS.dark, CASING_COLORS.dark, WIDTH + 2 * CASING_RIM]]);
  });

  it('draws nothing in the light theme, whose lines have no casing', () => {
    let drawn = 0;
    paintCasing({ context: silentContext({}), theme: 'light' }, WIDTH, () => (drawn += 1));
    expect(CASING_COLORS.light).toBeNull();
    expect(drawn).toBe(0);
  });
});
