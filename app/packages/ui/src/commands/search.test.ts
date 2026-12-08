// The search of commands: which commands match, and in which order.
import { describe, expect, it } from 'vitest';

import { type SearchEntry, searchCommands } from './search';

/** A command as the search sees it; enabled unless it says it is not. */
function entry(id: string, name: string, tip = '', enabled = true): SearchEntry {
  return { id, name, tip, enabled };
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
});
