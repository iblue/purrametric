import type { OverlayContext } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { paintSketch, type SketchLabels } from './painter';
import { TEST_SKETCH } from './sketch.fixture';
import { NO_PREVIEW } from './tools';

/** The context of the tests: every method does nothing, and a text has no width. */
const SILENT_CONTEXT = new Proxy(
  { measureText: () => ({ width: 0 }) },
  {
    get: (object, key) => (key in object ? Reflect.get(object, key) : () => undefined),
    set: () => true,
  },
);

const OVERLAY: OverlayContext = {
  // The proxy answers every method of the interface with a function that does nothing.
  // oxlint-disable-next-line typescript/no-unsafe-type-assertion
  context: SILENT_CONTEXT as unknown as CanvasRenderingContext2D,
  project: (point) => ({ x: point[0], y: point[1] }),
  pixel: 1,
};

const LABELS: SketchLabels = { glyph: () => 'G', dimension: () => 'D', inference: () => 'I' };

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
  });
}

describe('paintSketch', () => {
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
