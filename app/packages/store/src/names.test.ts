import type { LinkView, NameNode } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import {
  addNames,
  EMPTY_NAMES,
  NAME_TEXT_DEPTH,
  nameLabel,
  nameText,
  type NameVocabulary,
  ownNameLabel,
  toggled,
} from './names';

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
  role: (role) => `«${role}»`,
  owned: (part, whole) => `${part} of ${whole}`,
  list: (items) => items.join(' & '),
};

/** A link that tells a piece apart by a stored number. */
const LINK: LinkView = {
  kind: 'Piece',
  feature: 3,
  evidence: { kind: 'Stored', names: [], numbers: [2] },
  rank: null,
  ambiguous: false,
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

describe('nameLabel', () => {
  /** Faces of a second feature, an edge and a vertex between the features, and a linked edge. */
  const table = addNames(TABLE, [
    { id: 30, body: { type: 'numbered', owner: null, kind: 'Cut', number: 2 } },
    { id: 31, body: { type: 'created', creator: 30, role: 'Side', sources: [2] } },
    { id: 32, body: { type: 'edge', faces: [4, 31] } },
    { id: 33, body: { type: 'vertex', around: [4, 5, 31] } },
    { id: 34, body: { type: 'created', creator: 3, role: 'Body', sources: [] } },
    { id: 35, body: { type: 'merged', parts: [4, 31] } },
  ]);

  it('writes a feature as its full text does', () => {
    expect(nameLabel(table, 3, WORDS)).toBe(nameText(table, 3, WORDS));
  });

  it('writes an entity of a sketch as part of its sketch', () => {
    expect(nameLabel(table, 2, WORDS)).toBe('<Line> 4 of <Sketch> 1');
  });

  it('writes a created object by the noun of its role and its feature, without its sources', () => {
    expect(nameLabel(table, 4, WORDS)).toBe('«Side» of <Extrude> 1');
    expect(nameLabel(table, 34, WORDS)).toBe('«Body» of <Extrude> 1');
  });

  it('writes an edge or a vertex by the features of the faces around it, each once', () => {
    expect(nameLabel(table, 6, WORDS)).toBe('E of <Extrude> 1');
    expect(nameLabel(table, 32, WORDS)).toBe('E of <Extrude> 1 & <Cut> 2');
    expect(nameLabel(table, 33, WORDS)).toBe('V of <Extrude> 1 & <Cut> 2');
  });

  it('writes a merged object by the distinct labels of its parts', () => {
    expect(nameLabel(table, 8, WORDS)).toBe('«Side» of <Extrude> 1 & «End» of <Extrude> 1');
    expect(nameLabel(table, 35, WORDS)).toBe('«Side» of <Extrude> 1 & «Side» of <Cut> 2');
    const twice = addNames(table, [{ id: 36, body: { type: 'merged', parts: [5, 9] } }]);
    expect(nameLabel(twice, 36, WORDS)).toBe('«End» of <Extrude> 1');
  });

  it('writes a linked object as its base', () => {
    expect(nameLabel(table, 9, WORDS)).toBe(nameLabel(table, 5, WORDS));
  });

  it('shows a name missing from the table', () => {
    expect(nameLabel(table, 42, WORDS)).toBe('?42');
  });

  it('shortens names nested deeper than the limit', () => {
    const chain: NameNode[] = [{ id: 1000, body: { type: 'numbered', owner: null, kind: 'Sketch', number: 1 } }];
    for (let depth = 1; depth <= NAME_TEXT_DEPTH + 1; depth++) {
      chain.push({ id: 1000 + depth, body: { type: 'linked', base: 1000 + depth - 1, link: LINK } });
    }
    expect(nameLabel(addNames(EMPTY_NAMES, chain), 1000 + NAME_TEXT_DEPTH + 1, WORDS)).toBe('…');
  });
});

describe('ownNameLabel', () => {
  it('writes a numbered name without its owner', () => {
    expect(ownNameLabel(TABLE, 2, WORDS)).toBe('<Line> 4');
  });

  it('writes any other name as its label', () => {
    for (const id of [3, 4, 6, 8, 42]) {
      expect(ownNameLabel(TABLE, id, WORDS)).toBe(nameLabel(TABLE, id, WORDS));
    }
  });
});

describe('toggled', () => {
  it('appends a name that is not in the list', () => {
    expect(toggled([1, 2], 3)).toEqual([1, 2, 3]);
  });

  it('removes a name that is in the list and keeps the order of the rest', () => {
    expect(toggled([1, 2, 3], 2)).toEqual([1, 3]);
  });
});
