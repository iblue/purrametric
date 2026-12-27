import { describe, expect, it } from 'vitest';

import type { ScreenPoint, Vec3 } from './api';
import {
  arrowHeadBase,
  fillArrowHead,
  originAxisEnd,
  paintErrorMarker,
  paintOriginAxes,
  type PathContext,
  strokeScreenPath,
  type StrokeContext,
} from './marks';
import {
  ARROW_HEAD_HALF_WIDTH,
  ARROW_HEAD_LENGTH,
  emphasisCssColor,
  ERROR_MARKER_ARM,
  ERROR_MARKER_RADIUS,
  FILLED_ARROW_HEAD,
  ORIGIN_AXIS_PIXELS,
} from './render/palette';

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

describe('arrowHeadBase', () => {
  it('puts the base the head length back from the tip, half the width to each side, the left corner first', () => {
    const head = { length: 4, halfWidth: 1 };
    expect(arrowHeadBase({ x: 0, y: 0 }, { x: 0, y: 10 }, head)).toEqual([
      { x: -1, y: 6 },
      { x: 1, y: 6 },
    ]);
  });

  it('has no base without a direction', () => {
    expect(arrowHeadBase({ x: 5, y: 5 }, { x: 5, y: 5 }, FILLED_ARROW_HEAD)).toBeNull();
  });
});

describe('fillArrowHead', () => {
  it('fills a triangle with its tip at the end, its base the head length back, as wide as the head', () => {
    const { context, fills } = recorder();
    expect(fillArrowHead(context, { x: 0, y: 0 }, { x: 30, y: 0 })).toBe(true);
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
    expect(fillArrowHead(context, { x: 5, y: 5 }, { x: 5, y: 5 })).toBe(false);
    expect(fills).toEqual([]);
  });
});

/** A context that records, for every stroke, the pieces of the path as lists of points. */
function strokes(points: readonly (ScreenPoint | null)[]): ScreenPoint[][][] {
  const strokesDrawn: ScreenPoint[][][] = [];
  let pieces: ScreenPoint[][] = [];
  const context: StrokeContext = {
    beginPath: () => {
      pieces = [];
    },
    moveTo: (x: number, y: number) => pieces.push([{ x, y }]),
    lineTo: (x: number, y: number) => pieces.at(-1)?.push({ x, y }),
    stroke: () => strokesDrawn.push(pieces),
  };
  strokeScreenPath(context, points);
  return strokesDrawn;
}

describe('strokeScreenPath', () => {
  const a = { x: 0, y: 0 };
  const b = { x: 1, y: 0 };
  const c = { x: 2, y: 0 };
  const d = { x: 3, y: 0 };

  it('strokes the points as one line', () => {
    expect(strokes([a, b, c])).toEqual([[[a, b, c]]]);
  });

  it('breaks the line at a point that is none, whether it lies at the start, in the middle or at the end', () => {
    expect(strokes([null, a, b])).toEqual([[[a, b]]]);
    expect(strokes([a, b, null, c, d])).toEqual([
      [
        [a, b],
        [c, d],
      ],
    ]);
    expect(strokes([a, b, null])).toEqual([[[a, b]]]);
  });

  it('strokes an empty path without a piece', () => {
    expect(strokes([])).toEqual([[]]);
    expect(strokes([null, null])).toEqual([[]]);
  });
});

describe('originAxisEnd', () => {
  it('ends an axis where it is seen, and drops one seen end-on, shorter than its arrowhead', () => {
    const origin = { x: 100, y: 100 };
    expect(originAxisEnd(origin, { x: 126, y: 100 })).toEqual({ x: 126, y: 100 });
    expect(originAxisEnd(origin, { x: 100, y: 100 + ARROW_HEAD_LENGTH / 2 })).toBeNull();
  });
});

/** A 2D context that records the starts of the lines it strokes; every other method does nothing. */
function lineStarts(): { readonly context: CanvasRenderingContext2D; readonly lines: ScreenPoint[][] } {
  const lines: ScreenPoint[][] = [];
  const target = {
    moveTo: (x: number, y: number) => lines.push([{ x, y }]),
    lineTo: (x: number, y: number) => lines.at(-1)?.push({ x, y }),
  };
  const context = new Proxy(target, {
    get: (object, key) => (key in object ? Reflect.get(object, key) : () => undefined),
    set: () => true,
  });
  // The proxy answers every other method of the interface with a function that does nothing.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  return { context: context as unknown as CanvasRenderingContext2D, lines };
}

/** A view looking along z with the origin at (100, 100) on the screen, one unit per pixel, y up. */
const topView = (point: Vec3): ScreenPoint | null => ({ x: 100 + point[0], y: 100 - point[1] });

describe('paintOriginAxes', () => {
  const axes: readonly Vec3[] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];

  it('draws a line from the origin to the end of every axis seen, and returns them with the origin', () => {
    const { context, lines } = lineStarts();
    const mark = paintOriginAxes(context, 1, topView, axes.slice(0, 2), '#000');
    const origin = { x: 100, y: 100 };
    const ends = [
      { x: 100 + ORIGIN_AXIS_PIXELS, y: 100 },
      { x: 100, y: 100 - ORIGIN_AXIS_PIXELS },
    ];
    expect(mark).toEqual({ origin, ends });
    expect(lines.filter((line) => line.length === 2)).toEqual(ends.map((end) => [origin, end]));
  });

  it('scales the axes with the size of a pixel', () => {
    const { context } = lineStarts();
    expect(paintOriginAxes(context, 2, topView, [[1, 0, 0]], '#000')?.ends).toEqual([
      { x: 100 + 2 * ORIGIN_AXIS_PIXELS, y: 100 },
    ]);
  });

  it('leaves out an axis seen end-on and one behind the camera', () => {
    const { context } = lineStarts();
    const behind = (point: Vec3) => (point[1] === 0 ? topView(point) : null);
    expect(paintOriginAxes(context, 1, topView, axes, '#000')?.ends).toHaveLength(2);
    expect(paintOriginAxes(context, 1, behind, axes, '#000')?.ends).toHaveLength(1);
  });

  it('draws nothing where the origin is behind the camera', () => {
    const { context, lines } = lineStarts();
    expect(paintOriginAxes(context, 1, () => null, axes, '#000')).toBeNull();
    expect(lines).toEqual([]);
  });
});

describe('paintErrorMarker', () => {
  it('draws a cross through the place whose arms reach beyond the ring about it', () => {
    const { context, lines } = lineStarts();
    paintErrorMarker(context, { x: 50, y: 40 });
    const reach = ERROR_MARKER_RADIUS + ERROR_MARKER_ARM;
    expect(lines).toEqual([
      [
        { x: 50 - reach, y: 40 },
        { x: 50 + reach, y: 40 },
      ],
      [
        { x: 50, y: 40 - reach },
        { x: 50, y: 40 + reach },
      ],
    ]);
  });
});

describe('emphasisCssColor', () => {
  it('gives each emphasis its own colour', () => {
    const colors = (['hover', 'selected', 'error'] as const).map(emphasisCssColor);
    expect(new Set(colors).size).toBe(3);
    expect(colors[0]).toMatch(/^rgb\(/);
  });
});
