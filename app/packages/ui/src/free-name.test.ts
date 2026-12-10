import { describe, expect, it } from 'vitest';

import { firstFreeName } from './free-name';

/** The names of the series the tests search: D1, D2, … */
function nameOf(number: number): string {
  return `D${number}`;
}

describe('firstFreeName', () => {
  it('is the first of the series when none is taken', () => {
    expect(firstFreeName(new Set(), nameOf)).toBe('D1');
    expect(firstFreeName(new Set(['x', 'D2']), nameOf)).toBe('D1');
  });

  it('is the first gap of the series, or past its end when it has none', () => {
    expect(firstFreeName(new Set(['D1', 'D3', 'D2']), nameOf)).toBe('D4');
    expect(firstFreeName(new Set(['D1', 'D3']), nameOf)).toBe('D2');
  });
});
