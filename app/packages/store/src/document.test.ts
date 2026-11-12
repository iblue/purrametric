import { describe, expect, it } from 'vitest';

import { documentLabel, labelledDocument, partName, UNNAMED } from './document';

describe('partName', () => {
  it('takes the text without the white space around it', () => {
    expect(partName('  Bracket 2\t')).toBe('Bracket 2');
    expect(partName('Bracket')).toBe('Bracket');
  });

  it('gives none for a text of white space only', () => {
    expect(partName('')).toBeNull();
    expect(partName(' \n ')).toBeNull();
  });
});

describe('documentLabel and labelledDocument', () => {
  it('give back the document a label was written for', () => {
    for (const document of [UNNAMED, { name: 'Bracket', stored: false }, { name: 'Bracket "2"', stored: true }]) {
      expect(labelledDocument(documentLabel(document))).toEqual(document);
    }
  });

  it('tell an unnamed part for no label and for a label that is no document', () => {
    for (const label of [
      null,
      'not json',
      '"Bracket"',
      '{"name":"Bracket"}',
      '{"name":3,"stored":false}',
      '{"name":"Bracket","stored":"yes"}',
      '{"name":" Bracket","stored":false}',
      '{"name":"","stored":false}',
      '{"name":null,"stored":true}',
    ]) {
      expect(labelledDocument(label)).toEqual(UNNAMED);
    }
  });
});
