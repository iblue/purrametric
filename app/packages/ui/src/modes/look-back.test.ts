// Test of the key that shows the shape before: held with Shift, as for a fine drag, it is the same key.
import { describe, expect, it } from 'vitest';

import { LOOK_BACK_KEY, looksBack } from './look-back';

describe('the key that looks back', () => {
  it('is the same with and without Shift, and no other', () => {
    expect([LOOK_BACK_KEY, LOOK_BACK_KEY.toUpperCase(), 'v', 'Escape'].map(looksBack)).toEqual([
      true,
      true,
      false,
      false,
    ]);
  });
});
