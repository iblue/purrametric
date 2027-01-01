import type { Revived, SketchView } from '@purrametric/protocol';
import { type OverlayContext, regionFillCssColor } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import { CASING_COLORS, CASING_RIM } from './casing';
import { DIMENSION_COLORS } from './dimension-painter';
import {
  EMPHASIS_WIDTH,
  hoveredNames,
  type InstanceMark,
  LABEL_OFFSET,
  paintSketch,
  POINT_SIZE,
  SKETCH_COLORS,
  type SketchLabels,
} from './painter';
import { insidePolygon } from './projection';
import { boxesOverlap } from './screen-index';
import { translate } from '../../i18n/i18n';
import { sketchLabels } from './labels';
import type { ViewConstraint } from './sketch-model';
import { LAID_SQUARE, LINE_1, RATIO, RATIO_SKETCH, SURFACE_SKETCH, TEST_SKETCH } from './sketch.fixture';
import type { Snap, SnapTarget } from './snap';
import { NO_PREVIEW } from './tools';
import { Wrapping } from './wrap';

/** The context of the tests: every method does nothing, and a text has no width. */
const SILENT_CONTEXT = silentContext({ measureText: () => ({ width: 0 }) });

const OVERLAY: OverlayContext = {
  context: SILENT_CONTEXT,
  project: (point) => ({ x: point[0], y: point[1] }),
  pixel: 1,
  occluded: () => false,
  theme: 'light',
};

const LABELS: SketchLabels = { dimension: () => 'D', workPlane: (plane) => plane, turn: (turn) => String(turn) };

/**
 * The screen index of the test sketch whose last request created the points 3 and 5, the line 4 and the constraint 13,
 * with these objects as what a preview adds.
 */
function indexOf(previewed: readonly number[]) {
  return painted({ ...TEST_SKETCH, previewed, created: [[3, 5], [4], [13]] });
}

/** The screen index of a sketch drawn alone, with its origin and no preview. */
function painted(sketch: Revived<SketchView>) {
  return paintSketch(OVERLAY, {
    sketch,
    frame: sketch.frame,
    selection: new Set(),
    hover: null,
    preview: NO_PREVIEW,
    markers: [],
    labels: LABELS,
    originShown: true,
    snapPoints: [],
    snap: null,
    grid: null,
    workPlane: null,
    facing: [0, 0, 1],
    laid: null,
    wrapped: null,
    shadows: 1,
  });
}

describe('paintSketch', () => {
  it('draws the marker of an instance as a knob, a ring where it is skipped, and lists where it finds them', () => {
    const drawn: string[] = [];
    const context = silentContext({
      measureText: () => ({ width: 0 }),
      fill: () => drawn.push('fill'),
      stroke: () => drawn.push('stroke'),
    });
    const markers = [
      { index: { first: 2, second: 1 }, position: [35, 1, 0], skipped: false, pointed: false },
      { index: { first: 3, second: 1 }, position: [50, 1, 0], skipped: true, pointed: true },
    ] as const;
    const paint = (shown: readonly InstanceMark[]) => {
      drawn.length = 0;
      const index = paintSketch(
        { ...OVERLAY, context },
        {
          sketch: { ...TEST_SKETCH, points: [], entities: [], constraints: [] },
          frame: TEST_SKETCH.frame,
          selection: new Set(),
          hover: null,
          preview: NO_PREVIEW,
          markers: shown,
          labels: LABELS,
          originShown: false,
          snapPoints: [],
          snap: null,
          grid: null,
          workPlane: null,
          facing: [0, 0, 1],
          laid: null,
          wrapped: null,
          shadows: 1,
        },
      );
      return { index: index.markers, drawn: [...drawn] };
    };
    expect(paint([])).toEqual({ index: [], drawn: [] });
    const { index, drawn: calls } = paint(markers);
    expect(index).toEqual([
      { index: { first: 2, second: 1 }, screen: { x: 35, y: 1 } },
      { index: { first: 3, second: 1 }, screen: { x: 50, y: 1 } },
    ]);
    // A knob is a disc with its rim, a ring a circle on its wider rim.
    expect(calls).toEqual(['fill', 'stroke', 'stroke', 'stroke']);
  });

  it.each(['light', 'dark'] as const)('draws the curves over all of their casings in the %s theme', (theme) => {
    const strokes: { readonly color: unknown; readonly width: number }[] = [];
    const context = silentContext({
      strokeStyle: '',
      lineWidth: 1,
      measureText: () => ({ width: 0 }),
      stroke: () => strokes.push({ color: context.strokeStyle, width: context.lineWidth }),
    });
    paintSketch(
      { ...OVERLAY, context, theme },
      {
        sketch: { ...TEST_SKETCH, constraints: [] },
        frame: TEST_SKETCH.frame,
        selection: new Set([LINE_1]),
        hover: null,
        preview: NO_PREVIEW,
        markers: [],
        labels: LABELS,
        originShown: false,
        snapPoints: [],
        snap: null,
        grid: null,
        workPlane: null,
        facing: [0, 0, 1],
        laid: null,
        wrapped: null,
        shadows: 1,
      },
    );
    const casing = CASING_COLORS[theme];
    const casings = strokes.filter(({ color }) => color === casing);
    const curves = strokes.filter(({ color }) => color !== casing);
    expect(curves.length).toBeGreaterThan(1);
    expect(curves).toContainEqual({ color: SKETCH_COLORS[theme].selected, width: EMPHASIS_WIDTH });
    // Each casing is as wide as its curve and a rim on both sides, and none lies over a curve.
    expect(casings.map(({ width }) => width)).toEqual(
      casing === null ? [] : curves.map(({ width }) => width + 2 * CASING_RIM),
    );
    expect(strokes).toEqual([...casings, ...curves]);
  });

  it('indexes a leg as one, so that the pointer finds its curve before it', () => {
    const [line] = TEST_SKETCH.entities;
    if (line?.geometry.type !== 'line') {
      throw new Error('the test sketch begins with a line');
    }
    const { start, end } = line.geometry;
    const conic = { ...line, name: 600, geometry: { type: 'conic', start, end: 5, apex: end, shoulder: 3 } } as const;
    const legsIn = (construction: boolean) => {
      const entities = [{ ...line, construction }, ...TEST_SKETCH.entities.slice(1), conic];
      const { curves } = painted({ ...TEST_SKETCH, entities });
      return curves.filter(({ leg }) => leg).map(({ name }) => name);
    };
    expect(legsIn(true)).toEqual([line.name]);
    // A line of the profile between the same points is a curve of its own.
    expect(legsIn(false)).toEqual([]);
  });

  it('indexes the points the kernel offers where they lie on the screen', () => {
    const offered = { type: 'tangent', curve: 1000 } as const;
    const index = paintSketch(OVERLAY, {
      sketch: TEST_SKETCH,
      frame: TEST_SKETCH.frame,
      selection: new Set(),
      hover: null,
      preview: NO_PREVIEW,
      markers: [],
      labels: LABELS,
      originShown: true,
      snapPoints: [{ position: [3, 4, 0], seen: [3, 4, 0], kind: offered, turn: 0 }],
      snap: null,
      grid: null,
      workPlane: null,
      facing: [0, 0, 1],
      laid: null,
      wrapped: null,
      shadows: 1,
    });
    expect(index.snapPoints).toEqual([
      { offered, turn: 0, screen: { x: 3, y: 4 }, seen: [3, 4, 0], position: [3, 4, 0] },
    ]);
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
      markers: [],
      labels: LABELS,
      originShown: true,
      snapPoints: [{ position: [3, 4, 0], seen: [3, 4, 7], kind: offered, turn: 0 }],
      snap: null,
      grid: null,
      workPlane: null,
      facing: [0, 0, 1],
      laid: null,
      wrapped: null,
      shadows: 1,
    });
    expect(index.snapPoints).toEqual([
      { offered, turn: 0, screen: { x: 10, y: 4 }, seen: [3, 4, 7], position: [3, 4, 0] },
    ]);
  });

  it('draws every mark of a snap, and a grid, without failing', () => {
    const targets: readonly SnapTarget[] = [
      { kind: 'point', point: 1, turn: 0 },
      { kind: 'midpoint', line: 1000, turn: 0 },
      { kind: 'curve', curve: 1000, turn: 0 },
      { kind: 'free' },
      { kind: 'offered', offered: { type: 'intersection', curveA: 1, curveB: 2, turn: 0 }, turn: 0 },
      { kind: 'offered', offered: { type: 'quadrant', curve: 1, axis: 'vertical' }, turn: 0 },
      { kind: 'offered', offered: { type: 'tangent', curve: 1 }, turn: 0 },
      { kind: 'offered', offered: { type: 'foot', curve: 1, round: false }, turn: 0 },
      { kind: 'offered', offered: { type: 'midpoint', curve: 1 }, turn: 0 },
      { kind: 'offered', offered: { type: 'arcMiddle', curve: 1 }, turn: 0 },
      { kind: 'offered', offered: { type: 'center', curve: 1 }, turn: 0 },
    ];
    for (const target of targets) {
      const snap: Snap = {
        position: [1, 1, 0],
        target,
        inference: { kind: 'horizontal' },
        alignments: [{ axis: 'vertical', point: 1, turn: 0 }],
        paths: [{ curve: 1000, turn: 0, straight: false }],
        guideOrigins: [[1, 5, 0]],
      };
      expect(() =>
        paintSketch(OVERLAY, {
          sketch: TEST_SKETCH,
          frame: TEST_SKETCH.frame,
          selection: new Set(),
          hover: null,
          preview: NO_PREVIEW,
          markers: [],
          labels: LABELS,
          originShown: true,
          snapPoints: [],
          snap,
          grid: { minX: -10, maxX: 10, minY: -10, maxY: 10 },
          workPlane: { plane: 'yz', at: [1, 5, 0] },
          facing: [0, 0, 1],
          laid: null,
          wrapped: null,
          shadows: 1,
        }),
      ).not.toThrow();
    }
  });

  it('keeps what a preview adds out of the screen index', () => {
    const index = indexOf([3, 5, 4, 13]);
    expect(index.points.map((point) => point.name)).not.toContain(3);
    expect(index.curves.map((curve) => curve.name)).not.toContain(4);
    expect(index.midpoints.map((middle) => middle.line)).toEqual([1000]);
    expect(index.labels.map((label) => label.constraint)).toEqual([14]);
  });

  it('keeps out what a preview adds without an operation creating it, as the point of a vertex it starts on', () => {
    // The points 9 to 12 and the arc 8 on them stand for reference geometry the kernel took for the preview: no
    // operation of the request created them.
    const index = indexOf([3, 5, 4, 13, 8, 9, 10, 11, 12]);
    const points = index.points.map((point) => point.name);
    for (const taken of [9, 10, 11, 12]) {
      expect(points).not.toContain(taken);
    }
    expect(index.curves.map((curve) => curve.name)).not.toContain(8);
    // What the sketch held before stays a target.
    expect(points).toEqual(expect.arrayContaining([1, 2, 7]));
    expect(index.curves.map((curve) => curve.name)).toEqual(expect.arrayContaining([1000, 6]));
  });

  it('indexes what an edit created like everything else', () => {
    const index = indexOf([]);
    expect(index.points.map((point) => point.name)).toContain(3);
    expect(index.curves.map((curve) => curve.name)).toContain(4);
    expect(index.labels.map((label) => label.constraint)).toEqual([14, 13]);
  });
});

/** The boxes of the labels of a sketch, in a view with `scale` pixels per millimetre. */
function labelsOf(sketch: Revived<SketchView>, scale = 1) {
  const overlay: OverlayContext = { ...OVERLAY, project: ([x, y]) => ({ x: x * scale, y: y * scale }) };
  return paintSketch(overlay, {
    sketch,
    frame: sketch.frame,
    selection: new Set(),
    hover: null,
    preview: NO_PREVIEW,
    markers: [],
    labels: LABELS,
    originShown: true,
    snapPoints: [],
    snap: null,
    grid: null,
    workPlane: null,
    facing: [0, 0, 1],
    laid: null,
    wrapped: null,
    shadows: 1,
  }).labels;
}

/** The places the badges of a constraint of the test sketch, changed by `change`, stand beside, in millimetres. */
function placesOf(constraint: ViewConstraint, change: (sketch: Revived<SketchView>) => Revived<SketchView> = (s) => s) {
  // Far enough apart that no badge makes way for another.
  const scale = 100;
  const constraints = [{ name: 80, constraint, dimension: null }];
  return labelsOf({ ...change(TEST_SKETCH), constraints }, scale).map(({ box }) => [
    ((box.left + box.right) / 2 - LABEL_OFFSET) / scale,
    ((box.top + box.bottom) / 2 + LABEL_OFFSET) / scale,
  ]);
}

/** Has the line 4 of the test sketch run from the end of the line 1000. */
function joined(sketch: Revived<SketchView>): Revived<SketchView> {
  return {
    ...sketch,
    entities: sketch.entities.map((entity) =>
      entity.name === 4 ? { ...entity, geometry: { type: 'line', start: 2, end: 5 } } : entity,
    ),
  };
}

/** Has the test sketch take its point 3 and its line 4 from the model. */
function fromModel(sketch: Revived<SketchView>): Revived<SketchView> {
  return {
    ...sketch,
    points: sketch.points.map((point) => (point.name === 3 ? { ...point, derivation: 90 } : point)),
    entities: sketch.entities.map((entity) => (entity.name === 4 ? { ...entity, derivation: 90 } : entity)),
  };
}

describe('the labels of constraints', () => {
  it('stand at the points a relation names, not between them and the curve', () => {
    expect(placesOf({ type: 'pointOnCurve', point: 7, curve: 4 })).toEqual([[20, 0]]);
    expect(placesOf({ type: 'midpoint', point: 7, curve: 4 })).toEqual([[20, 0]]);
    expect(placesOf({ type: 'horizontalPoints', a: 2, b: 5 })).toEqual([
      [10, 0],
      [10, 5],
    ]);
  });

  it('make way for a point, which the pointer could not take hold of under them', () => {
    // At this scale the badge beside the middle of the line 4 would stand on the point 2.
    const scale = LABEL_OFFSET / 5;
    const constraints = [{ name: 80, constraint: { type: 'horizontalLine', line: 4 } as const, dimension: null }];
    const [label] = labelsOf({ ...TEST_SKETCH, constraints }, scale);
    expect(label?.box.top).toBeLessThan(0);
    expect(label?.box.bottom).toBeGreaterThan(0);
    expect(label?.box.left).toBeGreaterThan(10 * scale + POINT_SIZE / 2);
  });

  it('stand in the middle of the curves a relation names, or at the end they share where they meet there', () => {
    expect(placesOf({ type: 'horizontalLine', line: 4 })).toEqual([[5, 5]]);
    expect(placesOf({ type: 'parallel', lineA: LINE_1, lineB: 4 })).toEqual([
      [5, 0],
      [5, 5],
    ]);
    expect(placesOf({ type: 'perpendicular', curveA: LINE_1, curveB: 4 }, joined)).toEqual([[10, 0]]);
    // A line and a circle share no end; the circle of the test sketch is not drawn and has no middle.
    expect(placesOf({ type: 'perpendicular', curveA: LINE_1, curveB: 6 })).toEqual([[5, 0]]);
    expect(placesOf({ type: 'equalLength', lineA: LINE_1, lineB: 4 }, joined)).toHaveLength(2);
  });

  it('stand in the middle of each of two equal distances, not at the point they share', () => {
    expect(placesOf({ type: 'equalDistance', a: 1, b: 2, c: 1, d: 3 })).toEqual([
      [5, 0],
      [0, 2.5],
    ]);
  });

  it('stand at what can move beside the origin and what was taken from the model', () => {
    expect(placesOf({ type: 'verticalPoints', a: 7, b: TEST_SKETCH.origin })).toEqual([[20, 0]]);
    expect(placesOf({ type: 'verticalPoints', a: 3, b: 5 }, fromModel)).toEqual([[10, 5]]);
    expect(placesOf({ type: 'parallel', lineA: LINE_1, lineB: 4 }, fromModel)).toEqual([[5, 0]]);
    // A relation of nothing that can move still shows.
    expect(placesOf({ type: 'fix', point: 3 }, fromModel)).toEqual([[0, 5]]);
  });

  it.each(['light', 'dark'] as const)(
    '%s: are drawn for a dimension a preview adds, in its colour, but are nothing to click on',
    (theme) => {
      const texts: { readonly text: string; readonly color: string }[] = [];
      const context = silentContext({
        measureText: () => ({ width: 0 }),
        fillStyle: '',
        fillText(this: { readonly fillStyle: string }, text: string) {
          texts.push({ text, color: this.fillStyle });
        },
      });
      const { labels } = paintSketch(
        { ...OVERLAY, context, theme },
        {
          // The horizontal constraint 13 and the distance 14 are those of the preview.
          sketch: { ...TEST_SKETCH, previewed: [13, 14] },
          frame: TEST_SKETCH.frame,
          selection: new Set(),
          hover: null,
          preview: NO_PREVIEW,
          markers: [],
          labels: LABELS,
          originShown: false,
          snapPoints: [],
          snap: null,
          grid: null,
          workPlane: null,
          facing: [0, 0, 1],
          laid: null,
          wrapped: null,
          shadows: 1,
        },
      );
      expect(texts).toEqual([{ text: 'D', color: DIMENSION_COLORS[theme].preview }]);
      expect(labels).toEqual([]);
    },
  );

  it('line up side by side where they would cover each other, and make way for a dimension', () => {
    const labels = labelsOf({
      ...TEST_SKETCH,
      constraints: [
        ...TEST_SKETCH.constraints,
        { name: 15, constraint: { type: 'verticalLine', line: 1000 }, dimension: null },
        { name: 16, constraint: { type: 'fix', point: 1 }, dimension: null },
      ],
    });
    expect(labels.map((label) => label.constraint)).toEqual([14, 13, 15, 16]);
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
        markers: [],
        labels: sketchLabels('en'),
        originShown: false,
        snapPoints: [],
        snap: null,
        grid: null,
        workPlane: null,
        facing: [0, 0, 1],
        laid: null,
        wrapped: null,
        shadows: 1,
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

/**
 * The Faces of the Surface Sketch of the tests laid as `LAID_SQUARE` is, lying 100 above the plane z = 0 under their
 * places in the flat, so that the view, which looks down z, shows a point on them where the flat has it.
 */
const SQUARE_ABOVE = Wrapping.of({
  ...LAID_SQUARE,
  faces: LAID_SQUARE.faces.map((face) => ({
    ...face,
    positions: new Float32Array([-5, -5, 100, 15, -5, 100, 15, 5, 100, -5, 5, 100]),
  })),
});

/** The screen index of the Surface Sketch of the tests drawn wrapped with the pointer at `place`, and the texts. */
function wrappedIndex(place: readonly [number, number, number], occluded: OverlayContext['occluded'] = () => false) {
  const texts: string[] = [];
  const context = silentContext({ measureText: () => ({ width: 0 }), fillText: (text: string) => texts.push(text) });
  const index = paintSketch(
    { ...OVERLAY, context, occluded, theme: 'light' },
    {
      sketch: SURFACE_SKETCH,
      frame: SURFACE_SKETCH.frame,
      selection: new Set(),
      hover: null,
      preview: NO_PREVIEW,
      markers: [],
      labels: sketchLabels('en'),
      originShown: true,
      snapPoints: [],
      snap: null,
      grid: null,
      workPlane: null,
      facing: [0, 0, 1],
      laid: LAID_SQUARE,
      wrapped: { wrapping: SQUARE_ABOVE, place },
      shadows: 1,
    },
  );
  return { index, texts };
}

/**
 * The screen index of the Surface Sketch of the tests with the shadows shown by `shadows`, the texts written and the
 * opacity each was written and each square of a point drawn at, by the transparency the painter sets and restores.
 */
function surfaceIndex(shadows = 1) {
  const texts: string[] = [];
  const written: { readonly text: string; readonly alpha: number }[] = [];
  const squares: { readonly x: number; readonly y: number; readonly alpha: number }[] = [];
  const saved: number[] = [];
  const recorder = {
    globalAlpha: 1,
    measureText: () => ({ width: 0 }),
    fillText(text: string) {
      texts.push(text);
      written.push({ text, alpha: recorder.globalAlpha });
    },
    fillRect(x: number, y: number) {
      squares.push({ x, y, alpha: recorder.globalAlpha });
    },
    save: () => saved.push(recorder.globalAlpha),
    restore() {
      recorder.globalAlpha = saved.pop() ?? 1;
    },
  };
  const context = silentContext(recorder);
  const index = paintSketch(
    { ...OVERLAY, context },
    {
      sketch: SURFACE_SKETCH,
      frame: SURFACE_SKETCH.frame,
      selection: new Set(),
      hover: null,
      preview: NO_PREVIEW,
      markers: [],
      labels: sketchLabels('en'),
      originShown: true,
      snapPoints: [],
      snap: null,
      grid: null,
      workPlane: null,
      facing: [0, 0, 1],
      laid: LAID_SQUARE,
      wrapped: null,
      shadows,
    },
  );
  return { index, texts, written, squares };
}

describe('a Surface Sketch', () => {
  it('draws the turns beside the main one and what lies on them by the share the shadows are shown', () => {
    const { index, written, squares } = surfaceIndex(0.25);
    const label = sketchLabels('en').turn(1);
    expect(written.find(({ text }) => text === label)?.alpha).toBe(0.25);
    // The point 2 at x = 10 on the main turn is drawn whole, its copy at x = 50 on the turn +1 faded.
    const drawn = (turn: number) => {
      const at = index.points.find((point) => point.name === 2 && point.turn === turn)?.screen;
      const corner = at && { x: at.x - POINT_SIZE / 2, y: at.y - POINT_SIZE / 2 };
      return squares.filter(({ x, y }) => x === corner?.x && y === corner.y).map(({ alpha }) => alpha);
    };
    expect(drawn(0)).toEqual([1]);
    expect(drawn(1)).toEqual([0.25]);
    // Found all the same: the shadows only fade.
    expect(index.points.filter(({ turn }) => turn === 1)).toEqual(
      surfaceIndex().index.points.filter(({ turn }) => turn === 1),
    );
  });

  it('draws every point on every turn shown, moved there, but none beyond the clip of its turn', () => {
    const { points } = surfaceIndex().index;
    const names = TEST_SKETCH.points.map(({ name }) => name);
    expect(points.filter(({ turn }) => turn === 0).map(({ name }) => name)).toEqual(names);
    expect(points.filter(({ turn }) => turn === -1).map(({ name }) => name)).toEqual(names);
    expect(points.filter(({ turn }) => turn === 1).map(({ name }) => name)).toEqual([50, 1, 2, 3, 5]);
    expect(points.find(({ name, turn }) => name === 2 && turn === 1)?.position).toEqual([50, 0, 0]);
    expect(points.find(({ name, turn }) => name === 2 && turn === -1)?.screen).toEqual({ x: -30, y: 0 });
  });

  it('draws wrapped each object once on the Faces, found as its copy nearest the pointer, and nothing beyond them', () => {
    const { index, texts } = wrappedIndex([0, 0, 0]);
    // The points from x = −5 to 15 lie on the Faces; those from x = 20 on lie beyond them on every turn shown.
    expect(index.points.map(({ name, turn }) => [name, turn])).toEqual([
      [50, 0],
      [1, 0],
      [2, 0],
      [3, 0],
      [5, 0],
    ]);
    expect(index.points.find(({ name }) => name === 2)?.screen).toEqual({ x: 10, y: 0 });
    expect(index.curves.filter(({ name }) => name === 1000).map(({ turn }) => turn)).toEqual([0]);
    // The turns of the flat are not drawn: their labels are not written.
    expect(texts).not.toContain(sketchLabels('en').turn(1));
    expect(surfaceIndex().texts).toContain(sketchLabels('en').turn(1));
  });

  it('leaves out wrapped what the overlay says the faces hide, asked of the points on the Faces', () => {
    const seen = wrappedIndex([0, 0, 0]).index;
    expect(seen.points.length).toBeGreaterThan(0);
    expect(seen.curves.length).toBeGreaterThan(0);
    const asked: (readonly number[])[] = [];
    const hidden = wrappedIndex([0, 0, 0], (point) => {
      asked.push(point);
      return true;
    }).index;
    expect(hidden.points).toEqual([]);
    expect(hidden.curves).toEqual([]);
    expect(hidden.origin).toBeNull();
    // The Faces lie 100 above their flat; the overlay of the tests shows a point of the world at its x and y.
    expect(asked.length).toBeGreaterThan(0);
    for (const [, , z] of asked) {
      expect(z).toBeCloseTo(100, 9);
    }
    for (const { screen } of seen.points) {
      expect(asked.some(([x, y]) => x === screen.x && y === screen.y)).toBe(true);
    }
    // One point hidden takes away that point alone.
    const [first] = seen.points;
    const others = wrappedIndex([0, 0, 0], ([x, y]) => x === first?.screen.x && y === first.screen.y).index;
    expect(others.points).toEqual(
      seen.points.filter(({ screen }) => screen.x !== first?.screen.x || screen.y !== first.screen.y),
    );
  });

  it('finds wrapped what lies on the Faces as its copy on the turn the pointer went to', () => {
    const { index } = wrappedIndex([42, 0, 0]);
    const point = index.points.find(({ name }) => name === 2);
    expect(point?.turn).toBe(1);
    expect(point?.position).toEqual([50, 0, 0]);
    expect(point?.screen).toEqual({ x: 10, y: 0 });
    const line = index.curves.find(({ name }) => name === 1000);
    expect(line?.turn).toBe(1);
    expect(line?.positions?.[0]).toEqual([40, 0, 0]);
  });

  it('indexes the main turn first, so that an object is found as itself where a copy lies on it', () => {
    const { points, curves } = surfaceIndex().index;
    expect(points.slice(0, TEST_SKETCH.points.length).every(({ turn }) => turn === 0)).toBe(true);
    expect(curves[0]?.turn).toBe(0);
  });

  it('draws the curves on every turn, broken where they leave the clip, and the middles of lines', () => {
    const { curves, midpoints } = surfaceIndex().index;
    const line = curves.find(({ name, turn }) => name === 1000 && turn === 1);
    expect(line?.screen).toEqual([
      { x: 40, y: 0 },
      { x: 50, y: 0 },
    ]);
    expect(line?.positions).toEqual([
      [40, 0, 0],
      [50, 0, 0],
    ]);
    // The circle about (20, 0) lies from x = 57 to 63 on the turn +1, beyond its clip.
    const circle = curves.find(({ name, turn }) => name === 6 && turn === 1);
    expect(circle?.screen.every((at) => at === null)).toBe(true);
    expect(midpoints.find(({ line: name, turn }) => name === 1000 && turn === 1)?.position).toEqual([45, 0, 0]);
    expect(midpoints.find(({ line: name, turn }) => name === 1000 && turn === -1)?.position).toEqual([-35, 0, 0]);
  });

  it('leaves the copies the kernel made to the objects they copy, drawn there', () => {
    const { points, curves } = surfaceIndex().index;
    expect(points.some(({ name }) => name === 60)).toBe(false);
    expect(curves.some(({ name }) => name === 61)).toBe(false);
  });

  it('strokes the Edges between its Faces and the cut solid and the ends of the main turn dashed', () => {
    const strokes: { readonly points: readonly (readonly [number, number])[]; readonly dashed: boolean }[] = [];
    let path: [number, number][] = [];
    let dash: readonly number[] = [];
    const recorder = {
      measureText: () => ({ width: 0 }),
      setLineDash(segments: readonly number[]) {
        dash = segments;
      },
      beginPath() {
        path = [];
      },
      moveTo(x: number, y: number) {
        path.push([x, y]);
      },
      lineTo(x: number, y: number) {
        path.push([x, y]);
      },
      stroke() {
        strokes.push({ points: path, dashed: dash.length > 0 });
      },
    };
    const surface = SURFACE_SKETCH.surface;
    if (!surface) {
      throw new Error('the sketch of the tests lies on Faces');
    }
    const sketch = {
      ...SURFACE_SKETCH,
      surface: {
        ...surface,
        cut: [
          [0, -20],
          [0, -60],
        ] as const,
      },
    };
    paintSketch(
      { ...OVERLAY, context: silentContext(recorder) },
      {
        sketch,
        frame: sketch.frame,
        selection: new Set(),
        hover: null,
        preview: NO_PREVIEW,
        markers: [],
        labels: sketchLabels('en'),
        originShown: true,
        snapPoints: [],
        snap: null,
        grid: null,
        workPlane: null,
        facing: [0, 0, 1],
        laid: LAID_SQUARE,
        wrapped: null,
        shadows: 1,
      },
    );
    const stroked = (points: readonly (readonly [number, number])[]) =>
      strokes.filter((s) => JSON.stringify(s.points) === JSON.stringify(points)).map((s) => s.dashed);
    expect(
      stroked([
        [5, -5],
        [5, 5],
      ]),
    ).toEqual([false]);
    expect(
      stroked([
        [15, -5],
        [15, 5],
      ]),
    ).toEqual([true]);
    expect(
      stroked([
        [0, -20],
        [0, -60],
      ]),
    ).toEqual([false]);
  });

  it('labels every turn beside the main one with its sign', () => {
    const { texts } = surfaceIndex();
    expect(texts).toContain('+1');
    expect(texts).toContain('-1');
    expect(texts).not.toContain('0');
  });

  it('fills its regions on every turn shown in the flat, beside the main one faded, and none wrapped', () => {
    // A region of the flat from (0, 0) to (10, 0) and (0, 10), laid on the Faces (see `withRegions`).
    const sketch = {
      ...SURFACE_SKETCH,
      regions: [
        {
          name: 70,
          positions: new Float32Array([0, 0, 0, 10, 0, 0, 0, 10, 0]),
          triangles: new Uint32Array([0, 1, 2]),
          inSketchProfile: false,
          startsReversed: false,
          laid: { triangles: new Uint32Array(6), weights: new Float32Array([1, 0, 0, 0, 1, 0, 0, 0, 1]) },
        },
      ],
    };
    const fills = (wrapped: boolean) => {
      const filled: { readonly x: number; readonly alpha: number }[] = [];
      const saved: number[] = [];
      let first: number | null = null;
      const recorder = {
        globalAlpha: 1,
        fillStyle: '' as unknown,
        measureText: () => ({ width: 0 }),
        moveTo(x: number) {
          first ??= x;
        },
        beginPath() {
          first = null;
        },
        fill() {
          if (recorder.fillStyle === regionFillCssColor('light') && first !== null) {
            filled.push({ x: first, alpha: recorder.globalAlpha });
          }
        },
        save: () => saved.push(recorder.globalAlpha),
        restore() {
          recorder.globalAlpha = saved.pop() ?? 1;
        },
      };
      paintSketch(
        { ...OVERLAY, context: silentContext(recorder) },
        {
          sketch,
          frame: sketch.frame,
          selection: new Set(),
          hover: null,
          preview: NO_PREVIEW,
          markers: [],
          labels: sketchLabels('en'),
          originShown: true,
          snapPoints: [],
          snap: null,
          grid: null,
          workPlane: null,
          facing: [0, 0, 1],
          laid: LAID_SQUARE,
          wrapped: wrapped ? { wrapping: SQUARE_ABOVE, place: [0, 0, 0] } : null,
          shadows: 0.25,
        },
      );
      return filled;
    };
    // The main turn first, then the turns −1 and +1, 40 apart along x.
    const flat = fills(false);
    expect(flat.map(({ alpha }) => alpha)).toEqual([1, 0.25, 0.25]);
    expect(flat.map(({ x }) => x)).toEqual([0, -40, 40]);
    expect(fills(true)).toEqual([]);
  });

  it('fills a region as one path of its triangles, which the fill closes, leaving out one off the screen', () => {
    // Two triangles of a square and one beyond it, whose corner the projection does not place.
    const sketch = {
      ...TEST_SKETCH,
      regions: [
        {
          name: 70,
          positions: new Float32Array([0, 0, 0, 10, 0, 0, 10, 10, 0, 0, 10, 0, 99, 99, 0]),
          triangles: new Uint32Array([0, 1, 2, 0, 2, 3, 2, 4, 3]),
          inSketchProfile: false,
          startsReversed: false,
          laid: null,
        },
      ],
    };
    const paths: string[][] = [];
    let path: string[] = [];
    const recorder = {
      fillStyle: '' as unknown,
      measureText: () => ({ width: 0 }),
      beginPath() {
        path = [];
      },
      moveTo: (x: number, y: number) => path.push(`M ${x} ${y}`),
      lineTo: (x: number, y: number) => path.push(`L ${x} ${y}`),
      closePath: () => path.push('Z'),
      fill() {
        if (recorder.fillStyle === regionFillCssColor('light')) {
          paths.push(path);
        }
      },
    };
    paintSketch(
      {
        ...OVERLAY,
        context: silentContext(recorder),
        project: (point) => (point[0] > 50 ? null : { x: point[0], y: point[1] }),
      },
      {
        sketch,
        frame: sketch.frame,
        selection: new Set(),
        hover: null,
        preview: NO_PREVIEW,
        markers: [],
        labels: sketchLabels('en'),
        originShown: false,
        snapPoints: [],
        snap: null,
        grid: null,
        workPlane: null,
        facing: [0, 0, 1],
        laid: null,
        wrapped: null,
        shadows: 1,
      },
    );
    expect(paths).toEqual([['M 0 0', 'L 10 0', 'L 10 10', 'M 0 0', 'L 10 10', 'L 0 10']]);
  });

  it('draws a sketch in a plane on its main turn alone', () => {
    const points = indexOf([]).points;
    expect(points.every(({ turn }) => turn === 0)).toBe(true);
    expect(points.map(({ name }) => name)).toEqual(TEST_SKETCH.points.map(({ name }) => name));
  });
});

describe('insidePolygon', () => {
  const square = [
    { x: 0, y: 0 },
    { x: 10, y: 0 },
    { x: 10, y: 10 },
    { x: 0, y: 10 },
  ];

  it('holds a point inside and not one outside', () => {
    expect(insidePolygon(square, { x: 5, y: 5 })).toBe(true);
    expect(insidePolygon(square, { x: 15, y: 5 })).toBe(false);
    expect(insidePolygon(square, { x: 5, y: -1 })).toBe(false);
  });

  it('tells inside from outside in a polygon that is not convex', () => {
    // An L: the square without its upper right quarter.
    const ell = [
      { x: 0, y: 0 },
      { x: 10, y: 0 },
      { x: 10, y: 5 },
      { x: 5, y: 5 },
      { x: 5, y: 10 },
      { x: 0, y: 10 },
    ];
    expect(insidePolygon(ell, { x: 2, y: 8 })).toBe(true);
    expect(insidePolygon(ell, { x: 8, y: 8 })).toBe(false);
  });

  it('holds nothing in an empty polygon', () => {
    expect(insidePolygon([], { x: 0, y: 0 })).toBe(false);
  });
});
