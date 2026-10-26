import { describe, expect, it } from 'vitest';

import type { ScreenPoint } from './api';
import { fillArrowHead, originAxisEnd, type PathContext } from './marks';
import { ARROW_HEAD_HALF_WIDTH, ARROW_HEAD_LENGTH } from './render/palette';

/** A context that records the corners of the paths it fills. */
function recorder(): { context: PathContext; fills: ScreenPoint[][] } {
  const fills: ScreenPoint[][] = [];
  let path: ScreenPoint[] = [];
  const context: PathContext = {
    beginPath: () => {
      path = [];
    },
    moveTo: (x: number, y: number) => path.push({ x, y }),
    lineTo: (x: number, y: number) => path.push({ x, y }),
    closePath: () => undefined,
    fill: () => fills.push(path),
  };
  return { context, fills };
}

describe('fillArrowHead', () => {
  it('fills a triangle with its tip at the end, its base the head length back, as wide as the head', () => {
    const { context, fills } = recorder();
    fillArrowHead(context, { x: 0, y: 0 }, { x: 30, y: 0 });
    expect(fills).toEqual([
      [
        { x: 30, y: 0 },
        { x: 30 - ARROW_HEAD_LENGTH, y: ARROW_HEAD_HALF_WIDTH },
        { x: 30 - ARROW_HEAD_LENGTH, y: -ARROW_HEAD_HALF_WIDTH },
      ],
    ]);
  });

  it('fills nothing without a direction', () => {
    const { context, fills } = recorder();
    fillArrowHead(context, { x: 5, y: 5 }, { x: 5, y: 5 });
    expect(fills).toEqual([]);
  });
});

describe('originAxisEnd', () => {
  it('ends an axis where it is seen, and drops one seen end-on, shorter than its arrowhead', () => {
    const origin = { x: 100, y: 100 };
    expect(originAxisEnd(origin, { x: 126, y: 100 })).toEqual({ x: 126, y: 100 });
    expect(originAxisEnd(origin, { x: 100, y: 100 + ARROW_HEAD_LENGTH / 2 })).toBeNull();
  });
});
