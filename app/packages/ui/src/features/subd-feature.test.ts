// Tests of the Subd feature in the registry: it needs nothing picked, shows its bodies in full, has one command that
// opens its cage, and every text of its page and every error of its conversion has a translation.
import { describe, expect, it } from 'vitest';

import { errorMessage } from '../i18n/errors';
import { DICTIONARIES, isMessageKey, messageText } from '../i18n/i18n';
import { FEATURES, SPEC_NAMES } from './registry';

const MERGED = { type: 'subd' as const, faces: 'merged' as const };

describe('the Subd feature', () => {
  it('is complete and previewable without a pick, and shows its bodies in full', () => {
    expect(FEATURES.subd.complete(MERGED)).toBe(true);
    expect(FEATURES.subd.previewable(MERGED)).toBe(true);
    expect(FEATURES.subd.defaultPreview(MERGED)).toBe('full');
  });

  it('has no selection field and so no name in its parameters', () => {
    expect(FEATURES.subd.fields(MERGED)).toEqual([]);
    expect(SPEC_NAMES.names(MERGED)).toEqual([]);
  });

  it('has one command, which opens its cage, and none on the tabs of features: its tools are on the SubD tab', () => {
    expect(FEATURES.subd.commands.map((command) => command.id)).toEqual(['editSubd']);
    expect(FEATURES.subd.treeMenu).toEqual(['editSubd']);
    expect(FEATURES.subd.toolbar).toEqual([]);
    expect(FEATURES.subd.tabs).toEqual([]);
  });

  it('has a text, in both languages, for its name, its option and each error of the conversion', () => {
    const keys = [
      'token.Subd',
      'subd.section',
      'subd.faces',
      'subd.faces.merged',
      'subd.faces.perCageFace',
      'error.Subd.Fold',
      'error.Subd.Degenerate',
      'error.Subd.ZeroVolume',
      'error.Subd.FanUnsupported',
    ];
    const known = keys.filter(isMessageKey);
    expect(known).toEqual(keys);
    for (const key of known) {
      for (const locale of ['en', 'de'] as const) {
        expect(DICTIONARIES[locale][key], `${locale} ${key}`).not.toBe('');
      }
    }
  });

  it('words a refused cage with the faces it names', () => {
    const error = { code: 'Subd.Degenerate', objects: [1, 2], numbers: [], position: null };
    const text = messageText(errorMessage('en', error, (name) => `Face ${name}`));
    expect(text).toContain('Face 1');
    expect(text).toContain('Face 2');
    expect(text).toContain('coincide');
  });
});
