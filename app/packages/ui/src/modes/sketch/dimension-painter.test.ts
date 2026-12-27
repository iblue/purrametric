import type { DimensionView, Revived } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import type { ScreenPoint, Theme } from '@purrametric/viewer/api';
import { silentContext } from '@purrametric/viewer/testing';
import { describe, expect, it } from 'vitest';

import {
  DIMENSION_BOX_HEIGHT,
  DIMENSION_BOX_PADDING,
  DIMENSION_COLORS,
  type DimensionPaint,
  EXTENSION_OVERSHOOT_PX,
  paintDimension,
} from './dimension-painter';

/** The lines a context strokes, the triangles it fills and the texts it writes, recorded. */
interface Recording {
  readonly lines: ScreenPoint[][];
  /** The number of pieces (starts of a line) of every stroked path. */
  readonly pieces: number[];
  readonly fills: ScreenPoint[][];
  readonly texts: [string, ScreenPoint][];
}

/** A 2D context that records its paths and measures a text by its length. */
function recorder(): { readonly context: CanvasRenderingContext2D; readonly recording: Recording } {
  const recording: Recording = { lines: [], pieces: [], fills: [], texts: [] };
  let path: ScreenPoint[] = [];
  let pieces = 0;
  const target = {
    beginPath: () => {
      path = [];
      pieces = 0;
    },
    moveTo: (x: number, y: number) => {
      pieces++;
      path.push({ x, y });
    },
    lineTo: (x: number, y: number) => path.push({ x, y }),
    stroke: () => {
      recording.lines.push(path);
      recording.pieces.push(pieces);
    },
    fill: () => recording.fills.push(path),
    fillText: (text: string, x: number, y: number) => recording.texts.push([text, { x, y }]),
    measureText: (text: string) => ({ width: text.length }),
  };
  return { context: silentContext(target), recording };
}

/** The normal of a planar sketch, which also faces the viewer. */
const Z = [0, 0, 1] as const;

/** The view of the tests: the sketch's coordinates on the screen as they are, y down. */
const project = (p: SketchPosition): ScreenPoint => ({ x: p[0], y: p[1] });

function paint(
  dimension: Revived<DimensionView>,
  label: SketchPosition | null,
  opposite = false,
  projection: (p: SketchPosition) => ScreenPoint | null = project,
  theme: Theme = 'light',
): Recording {
  const { context, recording } = recorder();
  const style: DimensionPaint = {
    dimension,
    text: 'abc',
    label,
    color: DIMENSION_COLORS[theme].normal,
    selected: false,
    outlined: false,
    opposite,
    facing: Z,
  };
  const box = paintDimension(
    { context, pixel: 1, theme },
    { point: projection, path: (positions) => positions.map(projection) },
    style,
  );
  expect(box && box.right - box.left).toBe(3 + 2 * DIMENSION_BOX_PADDING);
  expect(box && box.bottom - box.top).toBe(DIMENSION_BOX_HEIGHT);
  return recording;
}

/** Where the first line drawn starts: the start of an angle's arc. */
function start(recording: Recording): ScreenPoint | undefined {
  return recording.lines[0]?.[0];
}

/** A view along y: x right and z down on the screen. */
const side = (p: SketchPosition): ScreenPoint => ({ x: p[0], y: p[2] });

/** The view of the tests where the points with y between 10 and 15 lie behind the camera. */
const behindCamera = (p: SketchPosition): ScreenPoint | null => (p[1] > 10 && p[1] < 15 ? null : project(p));

describe('paintDimension', () => {
  it('draws a distance: extension lines past the dimension line, arrows at its ends, the text at the label', () => {
    const dimension = {
      value: 10,
      geometry: { type: 'linear' as const, a: [0, 0, 0] as const, b: [10, 0, 0] as const, axis: null },
      anchor: [5, 0, 0] as const,
      label: [0, 20, 0] as const,
      expression: null,
    };
    const { lines, fills, texts } = paint(dimension, [5, 20, 0]);
    expect(lines).toEqual([
      [
        { x: 0, y: 0 },
        { x: 0, y: 20 + EXTENSION_OVERSHOOT_PX },
      ],
      [
        { x: 10, y: 0 },
        { x: 10, y: 20 + EXTENSION_OVERSHOOT_PX },
      ],
      [
        { x: 0, y: 20 },
        { x: 10, y: 20 },
      ],
    ]);
    // An arrow at each end of the dimension line, its tip on the end.
    expect(fills.map((f) => f[0])).toEqual([
      { x: 0, y: 20 },
      { x: 10, y: 20 },
    ]);
    expect(texts.map(([text, at]) => [text, at.x])).toEqual([['abc', 5]]);
  });

  it('draws the lines and the arrows in the dark theme on their casing, which outlines the arrows', () => {
    const dimension = {
      value: 10,
      geometry: { type: 'linear' as const, a: [0, 0, 0] as const, b: [10, 0, 0] as const, axis: null },
      anchor: [5, 0, 0] as const,
      label: [0, 20, 0] as const,
      expression: null,
    };
    const light = paint(dimension, [5, 20, 0]);
    const dark = paint(dimension, [5, 20, 0], false, project, 'dark');
    expect(dark.lines).toEqual([...light.lines, ...light.fills, ...light.lines]);
    expect(dark.fills).toEqual([...light.fills, ...light.fills]);
  });

  it('reaches the dimension line to a label beyond its end', () => {
    const dimension = {
      value: 10,
      geometry: { type: 'linear' as const, a: [0, 0, 0] as const, b: [10, 0, 0] as const, axis: [1, 0, 0] as const },
      anchor: [5, 0, 0] as const,
      label: null,
      expression: null,
    };
    const { lines } = paint(dimension, [25, -8, 0]);
    expect(lines[2]).toEqual([
      { x: 0, y: -8 },
      { x: 25, y: -8 },
    ]);
  });

  it('draws a distance in space with its dimension line through the label and the extension lines to it', () => {
    // Along z from (0, 0, 0) to (0, 0, 10), its label off it along x, seen along y.
    const dimension = {
      value: 10,
      geometry: { type: 'linear' as const, a: [0, 0, 0] as const, b: [0, 0, 10] as const, axis: [0, 0, 1] as const },
      anchor: [0, 0, 5] as const,
      label: null,
      expression: null,
    };
    const { lines } = paint(dimension, [20, 0, 5], false, side);
    expect(lines).toEqual([
      [
        { x: 0, y: 0 },
        { x: 20 + EXTENSION_OVERSHOOT_PX, y: 0 },
      ],
      [
        { x: 0, y: 10 },
        { x: 20 + EXTENSION_OVERSHOOT_PX, y: 10 },
      ],
      [
        { x: 20, y: 0 },
        { x: 20, y: 10 },
      ],
    ]);
  });

  it('draws a diameter through the centre to a label outside, with an arrow on both rim points', () => {
    const dimension = {
      value: 8,
      geometry: { type: 'radial' as const, center: [0, 0, 0] as const, radius: 4, diameter: true, normal: Z },
      anchor: [0, 0, 0] as const,
      label: null,
      expression: null,
    };
    const { lines, fills } = paint(dimension, [10, 0, 0]);
    expect(lines).toEqual([
      [
        { x: -4, y: 0 },
        { x: 10, y: 0 },
      ],
    ]);
    expect(fills.map((f) => f[0])).toEqual([
      { x: 4, y: 0 },
      { x: -4, y: 0 },
    ]);
  });

  it('draws an angle in the sector of its label, the opposite one where allowed', () => {
    const dimension = {
      value: Math.PI / 2,
      geometry: {
        type: 'angular' as const,
        vertex: [0, 0, 0] as const,
        from: [1, 0, 0] as const,
        sweep: Math.PI / 2,
        normal: Z,
      },
      anchor: [0, 0, 0] as const,
      label: null,
      expression: null,
    };
    // The arc runs through the label, from the ray the sector starts at.
    expect(start(paint(dimension, [30, 30, 0]))?.x).toBeCloseTo(Math.hypot(30, 30));
    expect(start(paint(dimension, [-30, -30, 0], true))?.x).toBeCloseTo(-Math.hypot(30, 30));
    // An arc's opening has no opposite sector.
    expect(start(paint(dimension, [-30, -30, 0], false))?.x).toBeCloseTo(Math.hypot(30, 30));
  });

  it('breaks the arc of an angle where it passes points the view cannot show, instead of bridging them', () => {
    const dimension = {
      value: Math.PI / 2,
      geometry: {
        type: 'angular' as const,
        vertex: [0, 0, 0] as const,
        from: [1, 0, 0] as const,
        sweep: Math.PI / 2,
        normal: Z,
      },
      anchor: [0, 0, 0] as const,
      label: null,
      expression: null,
    };
    expect(paint(dimension, [30, 30, 0]).pieces[0]).toBe(1);
    const broken = paint(dimension, [30, 30, 0], false, behindCamera);
    expect(broken.pieces[0]).toBe(2);
    expect(broken.lines[0]?.every((at) => at.y <= 10 || at.y >= 15)).toBe(true);
  });
});
