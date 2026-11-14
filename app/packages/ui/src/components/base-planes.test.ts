import { describe, expect, it } from 'vitest';

import { type BasePlaneVisibility, shownBasePlanes } from './base-planes';

const PLANES = [{ plane: 'Front' as const }, { plane: 'Top' as const }, { plane: 'Right' as const }];

/** A part with a body, nothing asked for, hovered or held: no plane is shown. */
const HIDDEN: BasePlaneVisibility = { always: false, hasBody: true, pickable: false, hovered: null, held: [] };

describe('shownBasePlanes', () => {
  it('shows every plane while the part has no body, where a field takes one, or when asked to always', () => {
    expect(shownBasePlanes(PLANES, { ...HIDDEN, hasBody: false })).toEqual(PLANES);
    expect(shownBasePlanes(PLANES, { ...HIDDEN, pickable: true })).toEqual(PLANES);
    expect(shownBasePlanes(PLANES, { ...HIDDEN, always: true })).toEqual(PLANES);
  });

  it('shows no plane beside a body otherwise', () => {
    expect(shownBasePlanes(PLANES, HIDDEN)).toEqual([]);
  });

  it('shows the hovered plane and those the fields hold, in the order of the planes', () => {
    expect(shownBasePlanes(PLANES, { ...HIDDEN, hovered: 'Right', held: ['Front'] })).toEqual([
      { plane: 'Front' },
      { plane: 'Right' },
    ]);
  });
});
