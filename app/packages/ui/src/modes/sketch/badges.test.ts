import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { BADGE_SIZE, type BadgeSymbol, constraintSymbol, drawBadge, inferenceSymbol } from './badges';

/** Every symbol a badge can show. */
const SYMBOLS: readonly BadgeSymbol[] = [
  'horizontal',
  'vertical',
  'parallel',
  'perpendicular',
  'collinear',
  'tangent',
  'concentric',
  'equal',
  'midpoint',
  'symmetric',
  'pointOnCurve',
  'fix',
  'angle',
];

/** Points sampled along an arc or circle: fine enough that the extent of a symbol's curves is within a hair. */
const ARC_SAMPLES = 64;

/** The extremes of what a badge draws: the points of its lines and points along its circles and arcs. */
function drawnExtent(symbol: BadgeSymbol, box: { left: number; top: number; right: number; bottom: number }) {
  const xs: number[] = [];
  const ys: number[] = [];
  const point = (x: number, y: number) => {
    xs.push(x);
    ys.push(y);
  };
  const context = silentContext({
    moveTo: point,
    lineTo: point,
    arc: (x: number, y: number, radius: number, from: number, to: number) => {
      for (let step = 0; step <= ARC_SAMPLES; step++) {
        const angle = from + ((to - from) * step) / ARC_SAMPLES;
        point(x + radius * Math.cos(angle), y + radius * Math.sin(angle));
      }
    },
  });
  drawBadge(context, symbol, box, { ink: 'black', paper: 'white' });
  return { left: Math.min(...xs), top: Math.min(...ys), right: Math.max(...xs), bottom: Math.max(...ys) };
}

describe('drawBadge', () => {
  it('keeps every symbol inside its badge', () => {
    const box = { left: 100, top: 50, right: 100 + BADGE_SIZE, bottom: 50 + BADGE_SIZE };
    const outside = SYMBOLS.filter((symbol) => {
      const drawn = drawnExtent(symbol, box);
      return drawn.left < box.left || drawn.top < box.top || drawn.right > box.right || drawn.bottom > box.bottom;
    });
    expect(outside).toEqual([]);
  });
});

describe('constraintSymbol', () => {
  it('shows a relation by its kind, both alignments and both equalities alike', () => {
    expect(constraintSymbol({ type: 'tangent', curveA: 1, curveB: 2 })).toBe('tangent');
    expect(constraintSymbol({ type: 'horizontalPoints', a: 1, b: 2 })).toBe('horizontal');
    expect(constraintSymbol({ type: 'verticalLine', line: 1 })).toBe('vertical');
    expect(constraintSymbol({ type: 'equalRadius', a: 1, b: 2 })).toBe('equal');
    expect(constraintSymbol({ type: 'equalLength', lineA: 1, lineB: 2 })).toBe('equal');
  });

  it('shows no symbol for a dimension, which shows its value', () => {
    expect(constraintSymbol({ type: 'radius', circle: 1, value: 2 })).toBeNull();
  });
});

describe('inferenceSymbol', () => {
  it('shows a relation a snap implies with the symbol of the constraint it makes', () => {
    expect(inferenceSymbol('tangent')).toBe(constraintSymbol({ type: 'tangent', curveA: 1, curveB: 2 }));
    expect(inferenceSymbol('horizontal')).toBe(constraintSymbol({ type: 'horizontalLine', line: 1 }));
  });
});
