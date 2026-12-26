// Tests of the net a page chooses: a change of the degree or the spans along one direction leaves the other alone, and
// a degree with a single span takes the spans with it.
import { describe, expect, it } from 'vitest';

import { DEFAULT_NET_SIZE, withDegree, withSpans } from './net-space';

describe('the size of a net', () => {
  it('starts as a single quintic patch', () => {
    expect(DEFAULT_NET_SIZE).toEqual({ degree: [5, 5], spans: [1, 1] });
  });

  it('changes along one direction', () => {
    expect(withDegree(DEFAULT_NET_SIZE, 1, 3)).toEqual({ degree: [5, 3], spans: [1, 1] });
    expect(withSpans(DEFAULT_NET_SIZE, 0, 4)).toEqual({ degree: [5, 5], spans: [4, 1] });
  });

  it('has a single span along a direction whose degree allows no more', () => {
    const finer = withSpans(withSpans(DEFAULT_NET_SIZE, 0, 4), 1, 3);
    expect(withDegree(finer, 0, 2)).toEqual({ degree: [2, 5], spans: [1, 3] });
    expect(withDegree(finer, 1, 3)).toEqual({ degree: [5, 3], spans: [4, 3] });
  });
});
