import type { Revived, TrimPieceView } from '@purrametric/protocol';
import { MODEL_MODE } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { ENCLOSE_FEATURE } from './enclose-feature';
import type { SpecOf } from './feature-module';
import { pickedPieces, pieceTags, withMeaning, withPieceToggled } from './piece-picks';
import { SPEC_NAMES, SPEC_NUMBERS } from './registry';

/** The surface bodies 1 and 2 with the solid 9, and no region picked. */
const ENCLOSE: SpecOf<'enclose'> = { type: 'enclose', sheets: [1, 2], solids: [9], picks: [], meaning: 'drop' };

/** The regions 11 and 12, which are pieces of no surface body. */
const REGIONS: readonly Revived<TrimPieceView>[] = [11, 12].map((piece) => ({
  piece,
  sheet: null,
  position: [piece, 0, 0] as const,
  picked: false,
}));

describe('the enclose in the registry', () => {
  it('is complete with a surface body, whether or not solids take part', () => {
    expect(ENCLOSE_FEATURE.complete(ENCLOSE)).toBe(true);
    expect(ENCLOSE_FEATURE.complete({ ...ENCLOSE, sheets: [1], solids: [] })).toBe(true);
    expect(ENCLOSE_FEATURE.complete({ ...ENCLOSE, sheets: [] })).toBe(false);
  });

  it('holds its bodies and its picks in its fields', () => {
    const spec = { ...ENCLOSE, picks: [12] };
    expect(SPEC_NAMES.names(spec)).toEqual([1, 2, 9, 12]);
    expect(SPEC_NAMES.renamed(spec, (name) => name + 100)).toEqual({
      ...spec,
      sheets: [101, 102],
      solids: [109],
      picks: [112],
    });
    expect(SPEC_NUMBERS(spec)).toEqual([]);
  });

  it('picks its regions as a mutual trim picks its pieces', () => {
    const one = withPieceToggled(ENCLOSE, REGIONS, 12);
    expect(pickedPieces(one, REGIONS)).toEqual([12]);
    expect(withMeaning(one, REGIONS, 'keep')).toEqual({ ...ENCLOSE, meaning: 'keep', picks: [11] });
    expect(pieceTags({ mode: MODEL_MODE }, one)).toEqual([]);
  });
});
