import type { OverlayContext } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { hoveredNames, paintSketch, type SketchLabels } from './painter';
import { boxesOverlap } from './screen-index';
import { translate } from '../../i18n/i18n';
import { sketchLabels } from './labels';
import { RATIO, RATIO_SKETCH, TEST_SKETCH } from './sketch.fixture';
import type { Snap, SnapTarget } from './snap';
import { NO_PREVIEW } from './tools';

/** The context of the tests: every method does nothing, and a text has no width. */
const SILENT_CONTEXT = silentContext({ measureText: () => ({ width: 0 }) });

const OVERLAY: OverlayContext = {
  context: SILENT_CONTEXT,
  project: (point) => ({ x: point[0], y: point[1] }),
  pixel: 1,
};

const LABELS: SketchLabels = { dimension: () => 'D', workPlane: (plane) => plane };

/** The screen index of the test sketch with these flags of the view. */
function indexOf(previewed: boolean) {
  const sketch = { ...TEST_SKETCH, previewed, created: [[3, 5], [4], [13]] };
  return paintSketch(OVERLAY, {
    sketch,
    frame: sketch.frame,
    selection: new Set(),
    hover: null,
    preview: NO_PREVIEW,
    labels: LABELS,
    originShown: true,
    snapPoints: [],
    snap: null,
    grid: null,
    workPlane: null,
    facing: [0, 0, 1],
  });
}

describe('paintSketch', () => {
  it('indexes the points the kernel offers where they lie on the screen', () => {
    const offered = { type: 'tangent', curve: 1000 } as const;
    const index = paintSketch(OVERLAY, {
      sketch: TEST_SKETCH,
      frame: TEST_SKETCH.frame,
      selection: new Set(),
      hover: null,
      preview: NO_PREVIEW,
      labels: LABELS,
      originShown: true,
      snapPoints: [{ position: [3, 4, 0], seen: [3, 4, 0], kind: offered }],
      snap: null,
      grid: null,
      workPlane: null,
      facing: [0, 0, 1],
    });
    expect(index.snapPoints).toEqual([{ offered, screen: { x: 3, y: 4 }, position: [3, 4, 0] }]);
  });

  it('indexes the middle of a curve off the plane where the curve has it, snapping to its image', () => {
    const offered = { type: 'midpoint', curve: 1000 } as const;
    // A view at an angle to the plane: the height above it shifts a point to the right.
    const tilted: OverlayContext = { ...OVERLAY, project: (point) => ({ x: point[0] + point[2], y: point[1] }) };
    const index = paintSketch(tilted, {
      sketch: TEST_SKETCH,
      frame: TEST_SKETCH.frame,
      selection: new Set(),
      hover: null,
      preview: NO_PREVIEW,
      labels: LABELS,
      originShown: true,
      snapPoints: [{ position: [3, 4, 0], seen: [3, 4, 7], kind: offered }],
      snap: null,
      grid: null,
      workPlane: null,
      facing: [0, 0, 1],
    });
    expect(index.snapPoints).toEqual([{ offered, screen: { x: 10, y: 4 }, position: [3, 4, 0] }]);
  });

  it('draws every mark of a snap, and a grid, without failing', () => {
    const targets: readonly SnapTarget[] = [
      { kind: 'point', point: 1 },
      { kind: 'midpoint', line: 1000 },
      { kind: 'curve', curve: 1000 },
      { kind: 'free' },
      { kind: 'offered', offered: { type: 'intersection', curveA: 1, curveB: 2 } },
      { kind: 'offered', offered: { type: 'quadrant', curve: 1, axis: 'vertical' } },
      { kind: 'offered', offered: { type: 'tangent', curve: 1 } },
      { kind: 'offered', offered: { type: 'foot', curve: 1, round: false } },
      { kind: 'offered', offered: { type: 'midpoint', curve: 1 } },
      { kind: 'offered', offered: { type: 'arcMiddle', curve: 1 } },
      { kind: 'offered', offered: { type: 'center', curve: 1 } },
    ];
    for (const target of targets) {
      const snap: Snap = {
        position: [1, 1, 0],
        target,
        inference: { kind: 'horizontal' },
        alignments: [{ axis: 'vertical', point: 1 }],
        paths: [{ curve: 1000, straight: false }],
        guideOrigins: [[1, 5, 0]],
      };
      expect(() =>
        paintSketch(OVERLAY, {
          sketch: TEST_SKETCH,
          frame: TEST_SKETCH.frame,
          selection: new Set(),
          hover: null,
          preview: NO_PREVIEW,
          labels: LABELS,
          originShown: true,
          snapPoints: [],
          snap,
          grid: { minX: -10, maxX: 10, minY: -10, maxY: 10 },
          workPlane: { plane: 'yz', at: [1, 5, 0] },
          facing: [0, 0, 1],
        }),
      ).not.toThrow();
    }
  });

  it('keeps what a preview creates out of the screen index', () => {
    const index = indexOf(true);
    expect(index.points.map((point) => point.name)).not.toContain(3);
    expect(index.curves.map((curve) => curve.name)).not.toContain(4);
    expect(index.midpoints.map((middle) => middle.line)).toEqual([1000]);
    expect(index.labels.map((label) => label.constraint)).toEqual([14]);
  });

  it('indexes what an edit created like everything else', () => {
    const index = indexOf(false);
    expect(index.points.map((point) => point.name)).toContain(3);
    expect(index.curves.map((curve) => curve.name)).toContain(4);
    expect(index.labels.map((label) => label.constraint)).toEqual([13, 14]);
  });
});

describe('the labels of constraints', () => {
  it('line up side by side where they would cover each other', () => {
    const sketch = {
      ...TEST_SKETCH,
      constraints: [
        ...TEST_SKETCH.constraints,
        { name: 15, constraint: { type: 'verticalLine', line: 1000 }, dimension: null },
        { name: 16, constraint: { type: 'fix', point: 1 }, dimension: null },
      ] as const,
    };
    const { labels } = paintSketch(OVERLAY, {
      sketch,
      frame: sketch.frame,
      selection: new Set(),
      hover: null,
      preview: NO_PREVIEW,
      labels: LABELS,
      originShown: true,
      snapPoints: [],
      snap: null,
      grid: null,
      workPlane: null,
      facing: [0, 0, 1],
    });
    expect(labels.map((label) => label.constraint)).toEqual([13, 14, 15, 16]);
    for (const [i, a] of labels.entries()) {
      for (const b of labels.slice(i + 1)) {
        expect(boxesOverlap(a.box, b.box)).toBe(false);
      }
    }
  });
});

describe('a distance ratio', () => {
  it('is drawn as a dimension along its measured distance, with its factor in the label at its place', () => {
    const texts: string[] = [];
    const lines: { x: number; y: number }[][] = [];
    let path: { x: number; y: number }[] = [];
    const context = silentContext({
      measureText: () => ({ width: 0 }),
      fillText: (text: string) => texts.push(text),
      beginPath: () => {
        path = [];
      },
      moveTo: (x: number, y: number) => path.push({ x, y }),
      lineTo: (x: number, y: number) => path.push({ x, y }),
      stroke: () => lines.push(path),
    });
    const { labels } = paintSketch(
      { ...OVERLAY, context },
      {
        sketch: RATIO_SKETCH,
        frame: RATIO_SKETCH.frame,
        selection: new Set(),
        hover: null,
        preview: NO_PREVIEW,
        labels: sketchLabels('en'),
        originShown: false,
        snapPoints: [],
        snap: null,
        grid: null,
        workPlane: null,
        facing: [0, 0, 1],
      },
    );
    expect(texts).toContain(translate('en', 'dimension.ratio', { value: 0.5 }));
    // The label lies at its anchor and offset, (5, -3), and the dimension line runs along y = -3 from x = 0 to 10.
    const box = labels.find((label) => label.constraint === RATIO)?.box;
    expect(box && box.left <= 5 && 5 <= box.right && box.top <= -3 && -3 <= box.bottom).toBe(true);
    expect(lines.some((line) => line.some(({ x, y }) => x === 0 && y === -3) && line.some(({ x }) => x === 10))).toBe(
      true,
    );
  });
});

describe('hoveredNames', () => {
  it('emphasizes a hovered constraint with the objects it constrains', () => {
    expect(hoveredNames(TEST_SKETCH, 13)).toEqual(new Set([13, 1000]));
    expect(hoveredNames(TEST_SKETCH, 14)).toEqual(new Set([14, 1, 2]));
  });

  it('emphasizes any other hovered object alone, and nothing without a hover', () => {
    expect(hoveredNames(TEST_SKETCH, 1000)).toEqual(new Set([1000]));
    expect(hoveredNames(TEST_SKETCH, null)).toEqual(new Set());
  });
});
