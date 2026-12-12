// Tests of where a menu stands in the window.
import { describe, expect, it } from 'vitest';

import { MENU_MARGIN, placedWithin } from './menu-place';

describe('placedWithin', () => {
  it('keeps a menu where it opens while it fits', () => {
    expect(placedWithin(100, 200, 800)).toBe(100);
    // It may end right at the margin.
    expect(placedWithin(800 - 200 - MENU_MARGIN, 200, 800)).toBe(800 - 200 - MENU_MARGIN);
  });

  it('moves a menu back that would pass the far edge, so that it ends at the margin', () => {
    expect(placedWithin(700, 200, 800)).toBe(800 - 200 - MENU_MARGIN);
  });

  it('never moves a menu past the near margin, also one larger than the window', () => {
    expect(placedWithin(2, 200, 800)).toBe(MENU_MARGIN);
    expect(placedWithin(500, 900, 800)).toBe(MENU_MARGIN);
  });
});
