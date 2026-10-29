import type { PartTestResult } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { byDirectory, splitName } from './PartTestsPanel';

/** A result of a test that passed unchanged. */
function result(test: string): PartTestResult {
  return {
    test,
    description: '',
    verdict: 'unchanged',
    failures: [],
    changes: [],
    times: [],
    counterBudgets: [],
    snapshot: null,
  };
}

describe('splitName', () => {
  it('splits a test into its directory and its leaf at the last slash', () => {
    expect(splitName('extrude/blind/box')).toEqual({ directory: 'extrude/blind', leaf: 'box' });
    expect(splitName('box')).toEqual({ directory: '', leaf: 'box' });
  });
});

describe('byDirectory', () => {
  it('groups the tests by directory in the order of the report', () => {
    const groups = byDirectory([result('a/x'), result('b/y'), result('a/z'), result('top')]);
    expect(groups.map(([directory, tests]) => [directory, tests.map((t) => t.test)])).toEqual([
      ['a', ['a/x', 'a/z']],
      ['b', ['b/y']],
      ['', ['top']],
    ]);
  });
});
