import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import type { Revived, TrimPieceView } from '@purrametric/protocol';
import { createApp, memoryFonts, memoryLibrary, type Mode, MODEL_MODE } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import type { SpecOf } from './feature-module';
import { MUTUAL_TRIM_FEATURE, newMutualTrim } from './mutual-trim-feature';
import {
  DEFAULT_MEANING,
  earlierPicks,
  lostPicks,
  pickedPieces,
  pieceTags,
  withMeaning,
  withPieceToggled,
} from './piece-picks';
import { SPEC_NAMES, SPEC_NUMBERS } from './registry';

type MutualTrimSpec = SpecOf<'mutualTrim'>;

/** Two surface bodies, 1 and 2, with nothing picked. */
const TRIM: MutualTrimSpec = {
  type: 'mutualTrim',
  sheets: [1, 2],
  solid: null,
  picks: [],
  meaning: 'drop',
  join: true,
};

/** The pieces 11 and 12 of the surface body 1 and 21 and 22 of 2, those of `picked` reported as picked. */
function pieces(picked: readonly number[] = []): readonly Revived<TrimPieceView>[] {
  return [11, 12, 21, 22].map((piece) => ({
    piece,
    sheet: Math.trunc(piece / 10),
    position: [piece, 0, 0] as const,
    picked: picked.includes(piece),
  }));
}

/** The page of `spec` whose preview reports `reported`. */
function previewing(spec: MutualTrimSpec, reported: readonly Revived<TrimPieceView>[]): { readonly mode: Mode } {
  return {
    mode: {
      kind: 'editFeature',
      draft: {
        target: null,
        spec,
        expressions: [],
        awaiting: [],
        previewable: true,
        accepted: null,
        previewMode: 'ghost',
        reference: 'Main',
        preview: {
          status: 'shown',
          feature: null,
          parameters: [],
          connectors: null,
          instances: [],
          pieces: reported,
          seedParameters: [],
          fillet: null,
          curve: null,
          freeform: null,
          manipulator: null,
          changedObjects: [],
        },
      },
    },
  };
}

describe('the picks of a mutual trim', () => {
  it('toggle a piece by its name', () => {
    const one = withPieceToggled(TRIM, pieces(), 12);
    expect(one.picks).toEqual([12]);
    expect(withPieceToggled(one, pieces([12]), 12).picks).toEqual([]);
  });

  it('hold while the preview is older than the parameters', () => {
    // The preview still reports no pick after the first click, and then a pick that is taken back already.
    const one = withPieceToggled(TRIM, pieces(), 12);
    expect(withPieceToggled(one, pieces(), 21).picks).toEqual([12, 21]);
    expect(pickedPieces(TRIM, pieces([12]))).toEqual([]);
  });

  it('give way to the pieces they were cut into', () => {
    // 7 is a piece of before, cut into 11 and 12 since.
    const earlier = { ...TRIM, picks: [7, 22] };
    const reported = pieces([11, 12, 22]);
    expect(earlierPicks(earlier, reported)).toEqual([7]);
    expect(lostPicks(earlier, reported)).toEqual([]);
    expect(pickedPieces(earlier, reported)).toEqual([11, 12, 22]);
    expect(withPieceToggled(earlier, reported, 12).picks).toEqual([11, 22]);
    expect(withPieceToggled(earlier, reported, 21).picks).toEqual([11, 12, 22, 21]);
  });

  it('are lost where no piece was cut from them, and go with the next pick', () => {
    const lost = { ...TRIM, picks: [7, 22] };
    expect(lostPicks(lost, pieces([22]))).toEqual([7]);
    expect(withPieceToggled(lost, pieces([22]), 11).picks).toEqual([22, 11]);
    expect(lostPicks(lost, [])).toEqual([]);
  });

  it('are turned over with their meaning, so that the same pieces stay', () => {
    const drop = { ...TRIM, picks: [12, 22] };
    const keep = withMeaning(drop, pieces([12, 22]), 'keep');
    expect([keep.meaning, keep.picks]).toEqual(['keep', [11, 21]]);
    expect(withMeaning(keep, pieces([11, 21]), 'drop')).toEqual(drop);
    expect(withMeaning(drop, pieces(), 'drop')).toBe(drop);
  });
});

describe('the tags of the pieces', () => {
  it('stand in the pieces, say whether they stay, and turn that over with a click', () => {
    const spec = { ...TRIM, picks: [12] };
    const tags = pieceTags(previewing(spec, pieces([12])), spec);
    expect(tags.map(({ position, object }) => [position[0], object])).toEqual([
      [11, 11],
      [12, 12],
      [21, 21],
      [22, 22],
    ]);
    expect(tags.map(({ look }) => (look.kind === 'tag' ? look.text : null))).toEqual([
      'pieces.stays',
      'pieces.goes',
      'pieces.stays',
      'pieces.stays',
    ]);
    expect(tags.map(({ clicked }) => clicked.picks)).toEqual([[12, 11], [], [12, 21], [12, 22]]);
    const keep = { ...spec, meaning: 'keep' as const };
    const looks = pieceTags(previewing(keep, pieces([12])), keep).map(({ look }) => look);
    expect(looks[0]).toEqual({ kind: 'tag', text: 'pieces.goes' });
    expect(looks[1]).toEqual({ kind: 'tag', text: 'pieces.stays' });
  });

  it('are none without a page', () => {
    expect(pieceTags({ mode: MODEL_MODE }, TRIM)).toEqual([]);
  });
});

describe('the mutual trim in the registry', () => {
  it('starts empty without a selection, dropping what is picked and joining the rest', () => {
    const state = createApp({
      transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
      storage: null,
      library: memoryLibrary(() => 0),
      fonts: memoryFonts(),
      now: () => 0,
      specNames: SPEC_NAMES,
      specNumbers: SPEC_NUMBERS,
      earlier: null,
    }).store.getState();
    expect(newMutualTrim(state)).toEqual({ ...TRIM, sheets: [], meaning: DEFAULT_MEANING });
  });

  it('is complete with two surface bodies, or with one and a solid', () => {
    expect(MUTUAL_TRIM_FEATURE.complete(TRIM)).toBe(true);
    expect(MUTUAL_TRIM_FEATURE.complete({ ...TRIM, sheets: [1] })).toBe(false);
    expect(MUTUAL_TRIM_FEATURE.complete({ ...TRIM, sheets: [1], solid: 9 })).toBe(true);
    expect(MUTUAL_TRIM_FEATURE.complete({ ...TRIM, sheets: [], solid: 9 })).toBe(false);
  });

  it('holds its bodies and its picks in its fields', () => {
    const spec = { ...TRIM, solid: 9, picks: [12] };
    expect(SPEC_NAMES.names(spec)).toEqual([1, 2, 9, 12]);
    expect(SPEC_NAMES.renamed(spec, (name) => name + 100)).toEqual({
      ...spec,
      sheets: [101, 102],
      solid: 109,
      picks: [112],
    });
    expect(SPEC_NUMBERS(spec)).toEqual([]);
  });
});
