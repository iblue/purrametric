// Tests of the lines of a net: which nodes they join, in open, periodic and single directions, and how they are stroked.
import type { ScreenPoint } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { linesOf, strokeNetLines } from './net-lines';

/** The position on the screen at `x` on one line. */
function at(x: number): ScreenPoint {
  return { x, y: 0 };
}

describe('linesOf', () => {
  it('joins the nodes of every row along V and of every column along U', () => {
    expect(linesOf([2, 3])).toEqual([
      { axis: 'v', nodes: [0, 1, 2] },
      { axis: 'v', nodes: [3, 4, 5] },
      { axis: 'u', nodes: [0, 3] },
      { axis: 'u', nodes: [1, 4] },
      { axis: 'u', nodes: [2, 5] },
    ]);
  });

  it('returns to the first node in a periodic direction only', () => {
    const lines = linesOf([3, 2], [true, false]);
    expect(lines.filter((line) => line.axis === 'u').map((line) => line.nodes)).toEqual([
      [0, 2, 4, 0],
      [1, 3, 5, 1],
    ]);
    expect(lines.filter((line) => line.axis === 'v').map((line) => line.nodes)).toEqual([
      [0, 1],
      [2, 3],
      [4, 5],
    ]);
  });

  it('is one line for the polygon of a curve', () => {
    expect(linesOf([4, 1])).toEqual([{ axis: 'u', nodes: [0, 1, 2, 3] }]);
  });
});

describe('strokeNetLines', () => {
  it('strokes every line once and breaks it at a node behind the camera', () => {
    const drawn: string[] = [];
    const context = silentContext({
      moveTo: (x: number) => drawn.push(`move ${String(x)}`),
      lineTo: (x: number) => drawn.push(`line ${String(x)}`),
      stroke: () => drawn.push('stroke'),
    });
    strokeNetLines(context, linesOf([4, 1]), [at(0), at(1), null, at(3)]);
    expect(drawn).toEqual(['move 0', 'line 1', 'move 3', 'stroke']);
  });
});
