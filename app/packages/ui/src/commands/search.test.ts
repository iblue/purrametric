// The search of commands: which commands match, and in which order.
import { describe, expect, it } from 'vitest';

import { foundAs, type SearchEntry, searchCommands } from './search';

/** A command as the search sees it; enabled unless it says it is not. */
function entry(id: string, name: string, tip = '', enabled = true, alsoCalled = ''): SearchEntry {
  return { id, name, alsoCalled, tip, enabled };
}

/** The ids of the matches of a query among entries. */
function found(query: string, entries: readonly SearchEntry[]): readonly string[] {
  return searchCommands(query, entries).map((match) => match.id);
}

const ENTRIES = [
  entry('fillet', 'Fillet', 'Round the edges of a body.'),
  entry('fillHole', 'Fill hole', 'Close an open boundary of the cage by a face.'),
  entry('hole', 'Hole', 'Cut a hole into a body, e.g. for a screw.'),
  entry('extrude', 'Extrude', 'Build a body from a profile; the profile may fill a hole.'),
  entry('chamfer', 'Chamfer', 'Cut the edges of a body at an angle.'),
];

describe('searchCommands', () => {
  it('finds nothing for a query without words', () => {
    expect(found('', ENTRIES)).toEqual([]);
    expect(found('   ', ENTRIES)).toEqual([]);
    expect(found('-', ENTRIES)).toEqual([]);
  });

  it('matches the start of a name before the start of a word of it, and that before the middle of a name', () => {
    const entries = [entry('middle', 'Overfill'), entry('word', 'Hole fill'), entry('start', 'Fill hole')];
    expect(found('fill', entries)).toEqual(['start', 'word', 'middle']);
  });

  it('matches a name before a tooltip, the start of a word of a tooltip before its middle', () => {
    const entries = [
      entry('inside', 'Alpha', 'Makes the prefill of a body.'),
      entry('tipWord', 'Beta', 'Fills a gap.'),
      entry('named', 'Gamma fill'),
    ];
    expect(found('fill', entries)).toEqual(['named', 'tipWord', 'inside']);
  });

  it('ignores case', () => {
    expect(found('FILL', ENTRIES)).toEqual(found('fill', ENTRIES));
    expect(found('fill', ENTRIES)[0]).toBe('fillet');
  });

  it('requires every word of the query, in any order, and adds how well each matches', () => {
    // The name that holds both words beats the tooltip that does.
    expect(found('hole fill', ENTRIES)).toEqual(['fillHole', 'extrude']);
    expect(found('fill hole', ENTRIES)).toEqual(['fillHole', 'extrude']);
    expect(found('fill zebra', ENTRIES)).toEqual([]);
  });

  it('lists equal matches in the order of the entries, the enabled ones first', () => {
    const entries = [entry('a', 'Fillet', '', false), entry('b', 'Fill hole'), entry('c', 'Fill')];
    expect(found('fill', entries)).toEqual(['b', 'c', 'a']);
    expect(found('fill', [entry('x', 'Fill'), entry('y', 'Fill')])).toEqual(['x', 'y']);
  });

  it('keeps a disabled command that matches better ahead of an enabled one that matches worse', () => {
    const entries = [entry('worse', 'Overfill'), entry('better', 'Fill', '', false)];
    expect(found('fill', entries)).toEqual(['better', 'worse']);
  });

  it('finds a command by the words of its tooltip', () => {
    expect(found('screw', ENTRIES)).toEqual(['hole']);
  });

  it('returns the entries themselves, with what they carry beyond the search', () => {
    const tagged = { ...entry('a', 'Fill'), tab: 'subd' };
    expect(searchCommands('fi', [tagged])[0]?.tab).toBe('subd');
  });

  it('finds words of a language with letters beyond ASCII', () => {
    const entries = [entry('measure', 'Prüfen', 'Maße ermitteln.')];
    expect(found('prü', entries)).toEqual(['measure']);
    expect(found('MASSE', entries)).toEqual([]);
    expect(found('maße', entries)).toEqual(['measure']);
  });

  it('finds a command by the start of a word of a further name: after its own name, before a tooltip', () => {
    const entries = [
      entry('tip', 'Alpha', 'Explode a body.'),
      entry('further', 'Unknit', '', true, 'Unstitch, Explode, Extract face'),
      entry('named', 'Explode view'),
    ];
    expect(found('explode', entries)).toEqual(['named', 'further', 'tip']);
    expect(found('extract face', entries)).toEqual(['further']);
    // The middle of a word of a further name is no match, and neither is the comma between two names.
    expect(found('stitch', entries)).toEqual([]);
    expect(found(',', entries)).toEqual([]);
  });
});

describe('foundAs', () => {
  const unknit = entry('unknit', 'Unknit', 'Take faces off.', true, 'Unstitch, Extract surface, Extract face');

  it('is the further name that holds most of the words the own name does not', () => {
    expect(foundAs('unst', unknit)).toBe('Unstitch');
    expect(foundAs('extract', unknit)).toBe('Extract surface');
    expect(foundAs('EXTRACT face', unknit)).toBe('Extract face');
    expect(foundAs('unknit face', unknit)).toBe('Extract face');
  });

  it('is none where the own name holds every word, only the tooltip does, or there is no further name', () => {
    expect(foundAs('unknit', unknit)).toBeNull();
    expect(foundAs('take', unknit)).toBeNull();
    expect(foundAs('explode', entry('a', 'Alpha'))).toBeNull();
    expect(foundAs('', unknit)).toBeNull();
  });
});
