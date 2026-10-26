import type { NameNode } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { addNames, EMPTY_NAMES, NAME_TEXT_DEPTH, nameText, type NameVocabulary } from './names';

/** Words in brackets, so that the test sees which come from the vocabulary. */
const WORDS: NameVocabulary = {
  token: (token) => `<${token}>`,
  linkKind: (kind) => `[${kind}]`,
  evidence: (kind) => `{${kind}}`,
  edge: 'E',
  vertex: 'V',
  merged: 'M',
  ellipsis: '…',
  ambiguous: 'A',
  unknown: (id) => `?${id}`,
  number: (value) => String(value),
};

const NODES: NameNode[] = [
  { id: 1, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } },
  { id: 2, body: { type: 'numbered', owner: 1, kind: 'Line', number: 4 } },
  { id: 3, body: { type: 'numbered', owner: null, kind: 'Extrude', number: 1 } },
  { id: 4, body: { type: 'created', creator: 3, role: 'Side', sources: [2] } },
  { id: 5, body: { type: 'created', creator: 3, role: 'End', sources: [] } },
  { id: 6, body: { type: 'edge', faces: [4, 5] } },
  { id: 7, body: { type: 'vertex', around: [4, 5] } },
  { id: 8, body: { type: 'merged', parts: [4, 5] } },
  {
    id: 9,
    body: {
      type: 'linked',
      base: 5,
      link: {
        kind: 'Piece',
        feature: 3,
        evidence: { kind: 'Stored', names: [], numbers: [2] },
        rank: null,
        ambiguous: false,
      },
    },
  },
];

const TABLE = addNames(EMPTY_NAMES, NODES);

describe('nameText', () => {
  it('writes a feature as kind and number', () => {
    expect(nameText(TABLE, 3, WORDS)).toBe('<Extrude> 1');
  });

  it('writes an entity of a sketch after its sketch', () => {
    expect(nameText(TABLE, 2, WORDS)).toBe('<Sketch> 1 / <Line> 4');
  });

  it('writes a created object with its creator, role and sources', () => {
    expect(nameText(TABLE, 4, WORDS)).toBe('<Extrude> 1 · <Side>(<Sketch> 1 / <Line> 4)');
    expect(nameText(TABLE, 5, WORDS)).toBe('<Extrude> 1 · <End>()');
  });

  it('writes edges, vertices and merged objects by their parts', () => {
    const parts = '<Extrude> 1 · <Side>(<Sketch> 1 / <Line> 4), <Extrude> 1 · <End>()';
    expect(nameText(TABLE, 6, WORDS)).toBe(`E(${parts})`);
    expect(nameText(TABLE, 7, WORDS)).toBe(`V(${parts})`);
    expect(nameText(TABLE, 8, WORDS)).toBe(`M(${parts})`);
  });

  it('writes a link after its base', () => {
    expect(nameText(TABLE, 9, WORDS)).toBe('<Extrude> 1 · <End>() ‹<Extrude> 1: [Piece], {Stored}(2)›');
  });

  it('marks an ambiguous link', () => {
    const table = addNames(TABLE, [
      {
        id: 20,
        body: {
          type: 'linked',
          base: 5,
          link: {
            kind: 'Twin',
            feature: 3,
            evidence: { kind: 'Around', names: [4], numbers: [] },
            rank: 2,
            ambiguous: true,
          },
        },
      },
    ]);
    expect(nameText(table, 20, WORDS)).toBe(
      '<Extrude> 1 · <End>() ‹<Extrude> 1: [Twin], {Around}(<Extrude> 1 · <Side>(<Sketch> 1 / <Line> 4), 2), A›',
    );
  });

  it('shows a name missing from the table', () => {
    expect(nameText(TABLE, 42, WORDS)).toBe('?42');
  });

  it('shortens names nested deeper than the limit', () => {
    const chain: NameNode[] = [{ id: 1000, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } }];
    for (let depth = 1; depth <= NAME_TEXT_DEPTH + 1; depth++) {
      chain.push({ id: 1000 + depth, body: { type: 'merged', parts: [1000 + depth - 1] } });
    }
    const text = nameText(addNames(EMPTY_NAMES, chain), 1000 + NAME_TEXT_DEPTH + 1, WORDS);
    expect(text).toBe(`${'M('.repeat(NAME_TEXT_DEPTH + 1)}…${')'.repeat(NAME_TEXT_DEPTH + 1)}`);
  });
});
