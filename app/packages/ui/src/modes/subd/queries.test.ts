// The selection queries of the SubD mode: when each can be asked.
import { ALL_KINDS } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { canAsk, QUERY_COMMANDS, type QueryCommand, type QueryInput } from './queries';
import { edge, face, vertex } from './subd.fixture';

/** The command of a query by its id. */
function queryById(id: string): QueryCommand {
  const found = QUERY_COMMANDS.find((query) => query.id === id);
  if (found === undefined) {
    throw new Error(`no query ${id}`);
  }
  return found;
}

/** What a query is asked about: the selection, with every kind on. */
const input = (...selection: QueryInput['selection']): QueryInput => ({ selection, kinds: ALL_KINDS });

describe('when a query can be asked', () => {
  it('needs elements to work on for Grow, Shrink and Linked, which would ask about nothing', () => {
    for (const id of ['grow', 'shrink', 'linked']) {
      const asked = [input(), input(vertex(1)), input(edge(1)), input(face(1))].map((what) =>
        canAsk(queryById(id), what),
      );
      expect([id, asked]).toEqual([id, [false, true, true, true]]);
    }
  });

  it('needs an edge for Loop and Ring, and two faces for Face loop', () => {
    expect(canAsk(queryById('loop'), input(vertex(1)))).toBe(false);
    expect(canAsk(queryById('loop'), input(edge(1)))).toBe(true);
    expect(canAsk(queryById('ring'), input(face(1)))).toBe(false);
    expect(canAsk(queryById('ring'), input(edge(1)))).toBe(true);
    expect(canAsk(queryById('faceLoop'), input(face(1)))).toBe(false);
    expect(canAsk(queryById('faceLoop'), input(face(1), face(2)))).toBe(true);
  });

  it('needs two elements of one kind for Select between: a vertex and an edge are no pair', () => {
    expect(canAsk(queryById('between'), input(vertex(1)))).toBe(false);
    expect(canAsk(queryById('between'), input(vertex(1), edge(1)))).toBe(false);
    expect(canAsk(queryById('between'), input(vertex(1), vertex(2)))).toBe(true);
    expect(canAsk(queryById('between'), input(face(1), face(2)))).toBe(true);
  });

  it('needs nothing for Select all and Invert', () => {
    expect(canAsk(queryById('selectAll'), input())).toBe(true);
    expect(canAsk(queryById('invert'), input())).toBe(true);
  });
});
