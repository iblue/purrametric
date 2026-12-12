// Tests of the import page: its parameters, when it is complete, and how it shows.
import { describe, expect, it } from 'vitest';

import { complete, importOf } from './import-feature';
import { FEATURES, SPEC_NAMES } from './registry';

describe('the import feature', () => {
  it('holds the name and the text of the file chosen', () => {
    expect(importOf('bracket.step', 'ISO-10303-21;')).toEqual({
      type: 'import',
      file: 'bracket.step',
      text: 'ISO-10303-21;',
    });
  });

  it('is complete with its file, also when an existing one keeps its text, and shows its bodies in full', () => {
    const chosen = importOf('bracket.step', 'ISO-10303-21;');
    expect(complete(chosen)).toBe(true);
    // An existing import as the kernel shows it: the name of its file, without the text it keeps.
    expect(complete({ ...chosen, text: null })).toBe(true);
    expect(complete({ type: 'import', file: '', text: null })).toBe(false);
    expect(FEATURES.import.previewable({ type: 'import', file: '', text: null })).toBe(false);
    expect(FEATURES.import.defaultPreview(chosen)).toBe('full');
  });

  it('refers to no object of the model', () => {
    expect(FEATURES.import.fields(importOf('a.step', ''))).toEqual([]);
    expect(SPEC_NAMES.names(importOf('a.step', ''))).toEqual([]);
  });
});
