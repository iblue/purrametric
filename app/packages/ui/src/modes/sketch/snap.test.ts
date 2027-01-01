import type { NameId } from '@purrametric/protocol';
import { named, type SketchPosition } from '@purrametric/store';
import { CURVE_PICK_RADIUS, POINT_PICK_RADIUS, type ScreenPoint } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { CONSTRAINT_KINDS, type ConstraintKind, constraintOps } from './constraints';
import { type Candidate, chooseCandidate, placementOps } from './dimensions';
import { MAIN_TURN } from './flat';
import { gridStep } from './grid';
import { EMPTY_INDEX, type ScreenCurve, type ScreenIndex, type ScreenSnapPoint } from './screen-index';
import { lookupSketch } from './sketch-model';
import {
  FRAME_PLANES,
  LINE_1,
  MODEL,
  MODEL_LOOKUP,
  SPATIAL_LOOKUP,
  TEST_LOOKUP,
  TEST_OUTSIDE,
  TEST_SKETCH,
} from './sketch.fixture';
import {
  heldBy,
  hitTest,
  INFERENCE_PX,
  type ModelPick,
  type ModelTarget,
  NO_MODEL,
  NO_OPTIONS,
  objectOf,
  PATH_REACH_PX,
  relativeTo,
  SAME_AIM_PX,
  type Snap,
  snap,
  type ToSketch,
} from './snap';

/** A view looking straight at the sketch with one pixel per millimetre, y up. */
const toSketch: ToSketch = (at: ScreenPoint) => [at.x, -at.y, 0];

/** The test sketch's first line and its points as drawn by that view. */
const INDEX: ScreenIndex = {
  points: [
    { name: 1, turn: 0, screen: { x: 0, y: 0 }, position: [0, 0, 0] },
    { name: 2, turn: 0, screen: { x: 100, y: 0 }, position: [100, 0, 0] },
  ],
  curves: [
    {
      name: LINE_1,
      turn: 0,
      screen: [
        { x: 0, y: 0 },
        { x: 100, y: 0 },
      ],
    },
  ],
  midpoints: [{ line: LINE_1, turn: 0, screen: { x: 50, y: 0 }, position: [50, 0, 0] }],
  snapPoints: [],
  labels: [{ constraint: 13, box: { left: 60, top: -30, right: 80, bottom: -20 } }],
  markers: [],
  // The origin 50 under point 1, its y axis up the screen.
  origin: { name: 50, screen: { x: 0, y: 0 }, ends: [{ x: 0, y: -26 }] },
};

describe('snap', () => {
  it('snaps to a point within the pixel distance', () => {
    expect(snap({ x: 100 - POINT_PICK_RADIUS + 1, y: 2 }, INDEX, toSketch, null)).toEqual({
      position: [100, 0, 0],
      target: { kind: 'point', point: 2, turn: 0 },
      inference: null,
      alignments: [],
      paths: [],
      guideOrigins: [],
    });
  });

  it('snaps to the first of two points at the same place', () => {
    const twins: ScreenIndex = {
      ...INDEX,
      points: [
        { name: 7, turn: 0, screen: { x: 30, y: 30 }, position: [30, -30, 0] },
        { name: 8, turn: 0, screen: { x: 30, y: 30 }, position: [30, -30, 0] },
      ],
    };
    expect(snap({ x: 31, y: 30 }, twins, toSketch, null)?.target).toEqual({ kind: 'point', point: 7, turn: 0 });
  });

  it('snaps to the middle of a line', () => {
    expect(snap({ x: 52, y: 3 }, INDEX, toSketch, null)?.target).toEqual({ kind: 'midpoint', line: LINE_1, turn: 0 });
  });

  it('snaps onto a curve at the nearest point of it', () => {
    expect(snap({ x: 30, y: CURVE_PICK_RADIUS - 1 }, INDEX, toSketch, null)).toEqual({
      position: [30, -0, 0],
      target: { kind: 'curve', curve: LINE_1, turn: 0 },
      inference: null,
      alignments: [],
      paths: [],
      guideOrigins: [],
    });
  });

  it('aligns a free position with the horizontal of the anchor', () => {
    const snapped = snap({ x: 200, y: -(40 + INFERENCE_PX - 1) }, INDEX, toSketch, [0, 40, 0]);
    expect(snapped).toEqual({
      position: [200, 40, 0],
      target: { kind: 'free' },
      inference: { kind: 'horizontal' },
      alignments: [],
      paths: [],
      guideOrigins: [[0, 40, 0]],
    });
  });

  it('aligns a free position with the vertical of the anchor', () => {
    expect(snap({ x: 3, y: -200 }, EMPTY_INDEX, toSketch, [0, 0, 0])?.inference).toEqual({ kind: 'vertical' });
  });

  it('leaves a position far from both axes free', () => {
    expect(snap({ x: 150, y: -150 }, INDEX, toSketch, [0, 0, 0])?.inference).toBeNull();
  });

  it('has no position where the view looks along the plane', () => {
    expect(snap({ x: 300, y: 300 }, INDEX, () => null, null)).toBeNull();
  });
});

/** An object of the model in the plane of the sketch, picked at the position (x, y) of it. */
function inPlane(kind: ModelTarget['kind'], name: NameId, [x, y]: readonly [number, number]): ModelTarget {
  return { kind, name, seen: { x, y: -y }, source: [x, y, 0], position: [x, y, 0] };
}

/** A model with the vertex 200 at the screen point (100, 2) and the edge 201 along the screen row y = 40. */
const model: ModelPick = (at) =>
  Math.hypot(at.x - 100, at.y - 2) <= POINT_PICK_RADIUS
    ? inPlane('point', MODEL.vertex, [100, -2])
    : Math.abs(at.y - 40) <= CURVE_PICK_RADIUS
      ? inPlane('curve', MODEL.line, [at.x, -40])
      : inPlane('face', MODEL.face, [at.x, -at.y]);

/** A model with nothing but the construction plane 208 under every screen point. */
const planeModel: ModelPick = (at) => inPlane('plane', MODEL.plane, [at.x, -at.y]);

/** A model with nothing but a line under every screen point, at the place (0, 20) of the sketch. */
const UPRIGHT_EDGE: ModelPick = () => inPlane('curve', MODEL.line, [0, 20]);

/** What a click means that means only the object `name`. */
function only(name: NameId): (object: NameId) => boolean {
  return (object) => object === name;
}

/** A horizontal curve 200 at the screen row y = 40 from x = -100 to 300, with the sketch's coordinates of that view. */
const ROW: ScreenCurve = {
  name: 200,
  turn: 0,
  screen: [
    { x: -100, y: 40 },
    { x: 300, y: 40 },
  ],
};

/** An edge of the model along the same row, wherever the pointer is. */
const edge: ModelPick = (at) => ({ ...inPlane('curve', MODEL.line, [at.x, -40]), screen: ROW.screen });

describe('snap with guides', () => {
  it('ends a line from an anchor vertically on a curve, where the vertical crosses the curve', () => {
    const index = { ...EMPTY_INDEX, curves: [ROW] };
    // The anchor at x = 50; the pointer on the curve, a little beside the vertical.
    const snapped = snap({ x: 53, y: 41 }, index, toSketch, [50, 0, 0]);
    expect(snapped?.target).toEqual({ kind: 'curve', curve: 200, turn: 0 });
    expect(snapped?.inference).toEqual({ kind: 'vertical' });
    expect(snapped?.position[0]).toBeCloseTo(50);
    expect(snapped?.position[1]).toBeCloseTo(-40);
  });

  it('ends a line on a curve at the nearest point where no guide is in reach', () => {
    const index = { ...EMPTY_INDEX, curves: [ROW] };
    const snapped = snap({ x: 90, y: 41 }, index, toSketch, [50, 0, 0]);
    expect(snapped?.inference).toBeNull();
    expect(snapped?.position[0]).toBeCloseTo(90);
  });

  it('keeps a guide off a curve that runs along it', () => {
    const index = { ...EMPTY_INDEX, curves: [ROW] };
    // The horizontal through the anchor runs along the curve: no place to cross it.
    const snapped = snap({ x: 200, y: 41 }, index, toSketch, [0, -40, 0]);
    expect(snapped?.inference).toBeNull();
    expect(snapped?.target).toEqual({ kind: 'curve', curve: 200, turn: 0 });
  });

  it('ends a line on an edge of the model where the guide crosses its polyline', () => {
    const snapped = snap({ x: 53, y: 41 }, EMPTY_INDEX, toSketch, [50, 0, 0], edge);
    expect(snapped?.target).toEqual({ kind: 'curve', curve: MODEL.line, turn: 0 });
    expect(snapped?.inference).toEqual({ kind: 'vertical' });
    expect(snapped?.position[0]).toBeCloseTo(50);
  });

  it('aligns with a point along its horizontal and vertical', () => {
    const options = { ...NO_OPTIONS, alignWith: [{ name: 9, turn: 0, position: [100, 0, 0] as const }] };
    const horizontal = snap({ x: 300, y: 3 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(horizontal?.position).toEqual([300, 0, 0]);
    expect(horizontal?.alignments).toEqual([{ axis: 'horizontal', point: 9, turn: 0 }]);
    const vertical = snap({ x: 103, y: -300 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(vertical?.position).toEqual([100, 300, 0]);
    expect(vertical?.alignments).toEqual([{ axis: 'vertical', point: 9, turn: 0 }]);
  });

  it('leaves an alignment out that what is dragged keeps anyway, and offers the other axis', () => {
    const options = {
      ...NO_OPTIONS,
      alignWith: [{ name: 9, turn: 0, position: [100, 0, 0] as const }],
      keepsLevel: (axis: 'horizontal' | 'vertical', point: number) => axis === 'horizontal' && point === 9,
    };
    const level = snap({ x: 300, y: 3 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(level?.position).toEqual([300, -3, 0]);
    expect(level?.alignments).toEqual([]);
    const above = snap({ x: 103, y: -300 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(above?.alignments).toEqual([{ axis: 'vertical', point: 9, turn: 0 }]);
  });

  it('puts a position where a guide of the anchor meets a guide of a point', () => {
    const options = { ...NO_OPTIONS, alignWith: [{ name: 9, turn: 0, position: [100, 0, 0] as const }] };
    // Horizontal from the anchor at y = 50, vertical from the point at x = 100.
    const snapped = snap({ x: 102, y: -52 }, EMPTY_INDEX, toSketch, [0, 50, 0], NO_MODEL, options);
    expect(snapped?.position).toEqual([100, 50, 0]);
    expect(snapped?.inference).toEqual({ kind: 'horizontal' });
    expect(snapped?.alignments).toEqual([{ axis: 'vertical', point: 9, turn: 0 }]);
  });

  it('does not align with a point near the point itself', () => {
    const options = { ...NO_OPTIONS, alignWith: [{ name: 9, turn: 0, position: [100, 0, 0] as const }] };
    expect(snap({ x: 102, y: 2 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options)?.alignments).toEqual([]);
  });

  it('does not align with the anchor twice', () => {
    const options = { ...NO_OPTIONS, alignWith: [{ name: 9, turn: 0, position: [0, 0, 0] as const }] };
    const snapped = snap({ x: 200, y: 3 }, EMPTY_INDEX, toSketch, [0, 0, 0], NO_MODEL, options);
    expect(snapped?.inference).toEqual({ kind: 'horizontal' });
    expect(snapped?.alignments).toEqual([]);
  });

  it('follows a direction the tool gives', () => {
    const direction = [Math.SQRT1_2, Math.SQRT1_2] as const;
    const inference = { kind: 'parallel', curve: 7, turn: 0 } as const;
    const options = { ...NO_OPTIONS, directions: [{ inference, direction }] };
    const snapped = snap({ x: 102, y: -98 }, EMPTY_INDEX, toSketch, [0, 0, 0], NO_MODEL, options);
    expect(snapped?.inference).toEqual(inference);
    expect(snapped?.position[0]).toBeCloseTo(100);
    expect(snapped?.position[1]).toBeCloseTo(100);
  });

  it('prefers an axis to a direction along it', () => {
    const inference = { kind: 'parallel', curve: 7, turn: 0 } as const;
    const options = { ...NO_OPTIONS, directions: [{ inference, direction: [1, 0] as const }] };
    const snapped = snap({ x: 200, y: 3 }, EMPTY_INDEX, toSketch, [0, 0, 0], NO_MODEL, options);
    expect(snapped?.inference).toEqual({ kind: 'horizontal' });
  });
});

describe('snap to a path from the end of a curve', () => {
  const ray = { curve: 7, turn: 0, straight: true, origin: [100, 0, 0], direction: [1, 0] } as const;
  const options = { ...NO_OPTIONS, paths: [ray] };

  it('follows the path beyond the end, with where it starts', () => {
    const snapped = snap({ x: 200, y: 3 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(snapped?.position).toEqual([200, 0, 0]);
    expect(snapped?.paths).toEqual([{ curve: 7, turn: 0, straight: true }]);
    expect(snapped?.guideOrigins).toEqual([[100, 0, 0]]);
  });

  it('does not reach backwards over the curve', () => {
    expect(snap({ x: 50, y: 3 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options)?.paths).toEqual([]);
  });

  it('does not reach farther than a part of the view', () => {
    const far = { x: 100 + PATH_REACH_PX + 1, y: 3 };
    expect(snap(far, EMPTY_INDEX, toSketch, null, NO_MODEL, options)?.paths).toEqual([]);
    const near = { x: 100 + PATH_REACH_PX, y: 3 };
    expect(snap(near, EMPTY_INDEX, toSketch, null, NO_MODEL, options)?.paths).toHaveLength(1);
  });

  it('works without an anchor and meets a guide of the anchor', () => {
    const snapped = snap({ x: 203, y: 2 }, EMPTY_INDEX, toSketch, [200, 80, 0], NO_MODEL, options);
    expect(snapped?.position).toEqual([200, 0, 0]);
    expect(snapped?.inference).toEqual({ kind: 'vertical' });
    expect(snapped?.paths).toHaveLength(1);
  });

  it('leaves out the path of an excluded curve and one that starts at the anchor', () => {
    const excluded = { ...options, excluded: (name: NameId) => name === 7 };
    expect(snap({ x: 200, y: 3 }, EMPTY_INDEX, toSketch, null, NO_MODEL, excluded)?.paths).toEqual([]);
    expect(snap({ x: 200, y: 3 }, EMPTY_INDEX, toSketch, [100, 0, 0], NO_MODEL, options)?.paths).toEqual([]);
  });
});

describe('snap with only points as targets', () => {
  const options = {
    ...NO_OPTIONS,
    scope: { kind: 'points' },
    grid: true,
    alignWith: [{ name: 9, turn: 0, position: [100, 0, 0] as const }],
  } as const;

  it('takes a point and a vertex of the model', () => {
    expect(snap({ x: 100, y: 1 }, INDEX, toSketch, null, model, options)?.target).toEqual({
      kind: 'point',
      point: 2,
      turn: 0,
    });
    expect(snap({ x: 100, y: 2 }, { ...INDEX, points: [] }, toSketch, null, model, options)?.target).toEqual({
      kind: 'point',
      point: MODEL.vertex,
      turn: 0,
    });
  });

  it('passes over a middle, a curve, a guide and the grid', () => {
    for (const at of [
      { x: 50, y: 1 },
      { x: 30, y: 1 },
      { x: 300, y: 3 },
    ]) {
      expect(snap(at, INDEX, toSketch, [0, 0, 0], NO_MODEL, options)).toEqual({
        position: [at.x, -at.y, 0],
        target: { kind: 'free' },
        inference: null,
        alignments: [],
        paths: [],
        guideOrigins: [],
      });
    }
  });
});

/** The inverse of `toSketch`. */
const toScreen = ([x, y]: SketchPosition): ScreenPoint => ({ x, y: -y });

describe('snap on the circle of an arc', () => {
  /** A circle of radius 100 around the origin. */
  const options = { ...NO_OPTIONS, toScreen, scope: { kind: 'circle', center: [0, 0, 0], radius: 100 } } as const;

  it('stands for the image of the pointer on the circle, wherever the pointer is', () => {
    const snapped = snap({ x: 300, y: 0 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(snapped?.position[0]).toBeCloseTo(100);
    expect(snapped?.position[1]).toBeCloseTo(0);
    expect(snapped?.target).toEqual({ kind: 'free' });
    const inside = snap({ x: 0, y: -10 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(inside?.position[1]).toBeCloseTo(100);
  });

  it('takes a point on the circle near the image, and passes over one off the circle', () => {
    const on = { name: 7, turn: 0, screen: { x: 100, y: 0 }, position: [100, 0, 0] as const };
    const onCircle = { ...EMPTY_INDEX, points: [on] };
    expect(snap({ x: 300, y: 2 }, onCircle, toSketch, null, NO_MODEL, options)?.target).toEqual({
      kind: 'point',
      point: 7,
      turn: 0,
    });
    const off = { name: 8, turn: 0, screen: { x: 104, y: 0 }, position: [104, 0, 0] as const };
    const offCircle = { ...EMPTY_INDEX, points: [off] };
    expect(snap({ x: 300, y: 2 }, offCircle, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
  });

  it('takes where a curve meets the circle, with the position on both', () => {
    const across: ScreenCurve = {
      name: 200,
      turn: 0,
      screen: [
        { x: 60, y: -300 },
        { x: 60, y: 300 },
      ],
    };
    // The vertical at x = 60 meets the circle at y = ±80.
    const snapped = snap({ x: 120, y: -160 }, { ...EMPTY_INDEX, curves: [across] }, toSketch, null, NO_MODEL, options);
    expect(snapped?.target).toEqual({ kind: 'curve', curve: 200, turn: 0 });
    expect(snapped?.position[0]).toBeCloseTo(60);
    expect(snapped?.position[1]).toBeCloseTo(80);
  });

  it('passes over a curve the circle does not meet near the image', () => {
    const away: ScreenCurve = {
      name: 200,
      turn: 0,
      screen: [
        { x: 150, y: -300 },
        { x: 150, y: 300 },
      ],
    };
    const snapped = snap({ x: 150, y: 0 }, { ...EMPTY_INDEX, curves: [away] }, toSketch, null, NO_MODEL, options);
    expect(snapped?.target).toEqual({ kind: 'free' });
    expect(snapped?.position[0]).toBeCloseTo(100);
  });

  it('takes where the extension of a line meets the circle, and no extension that misses it', () => {
    const ray = { curve: 7, turn: 0, straight: true, origin: [-200, 60, 0], direction: [1, 0] } as const;
    const onPath = { ...options, paths: [ray] };
    // The extension at y = 60 meets the circle at x = ±80.
    const snapped = snap({ x: 160, y: -120 }, EMPTY_INDEX, toSketch, null, NO_MODEL, onPath);
    expect(snapped?.paths).toEqual([{ curve: 7, turn: 0, straight: true }]);
    expect(snapped?.position[0]).toBeCloseTo(80);
    expect(snapped?.position[1]).toBeCloseTo(60);
    const missing = { ...options, paths: [{ ...ray, origin: [-200, 150, 0] as const }] };
    expect(snap({ x: 160, y: -120 }, EMPTY_INDEX, toSketch, null, NO_MODEL, missing)?.paths).toEqual([]);
  });

  it('keeps the radius of every snap on the circle', () => {
    const snapped = snap({ x: 170, y: -90 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(Math.hypot(snapped?.position[0] ?? 0, snapped?.position[1] ?? 0)).toBeCloseTo(100);
  });
});

/** The middle of an edge as the kernel offers it. */
function middleOf(curve: NameId) {
  return { type: 'midpoint', curve } as const;
}

/** A point the kernel offers in the plane, at the position (x, 0). */
function offeredAt(offered: ScreenSnapPoint['offered'], x: number): ScreenSnapPoint {
  return { offered, turn: 0, screen: { x, y: 0 }, seen: [x, 0, 0], position: [x, 0, 0] };
}

describe('snap to what the kernel offers', () => {
  const offered = { type: 'intersection', curveA: LINE_1, curveB: 2, turn: 0 } as const;
  const index: ScreenIndex = {
    ...INDEX,
    snapPoints: [offeredAt(offered, 30)],
  };

  it('takes an offered point before a curve', () => {
    expect(snap({ x: 32, y: 1 }, index, toSketch, null)).toEqual({
      position: [30, 0, 0],
      target: { kind: 'offered', offered, turn: 0 },
      inference: null,
      alignments: [],
      paths: [],
      guideOrigins: [],
    });
  });

  it('takes a point of the sketch before an offered point', () => {
    const atPoint = {
      ...index,
      snapPoints: [offeredAt(offered, 100)],
    };
    expect(snap({ x: 100, y: 1 }, atPoint, toSketch, null)?.target).toEqual({ kind: 'point', point: 2, turn: 0 });
  });

  it('takes the place where a circle pierces the plane before the top it is seen with, where the hand cannot aim apart', () => {
    const pierce = { type: 'pierce', curve: 21 } as const;
    const top = { type: 'outermost', curve: 21, end: 'end' } as const;
    const target = (apart: number, x: number) =>
      snap(
        { x, y: 1 },
        { ...EMPTY_INDEX, snapPoints: [offeredAt(top, 30), offeredAt(pierce, 30 - apart)] },
        toSketch,
        null,
      )?.target;
    // The pointer is on the top, and the piercing within what counts as one aim; farther apart each is taken at its place.
    expect(target(SAME_AIM_PX / 2, 30)).toEqual({ kind: 'offered', offered: pierce, turn: 0 });
    expect(target(3 * SAME_AIM_PX, 30)).toEqual({ kind: 'offered', offered: top, turn: 0 });
    expect(target(3 * SAME_AIM_PX, 30 - 3 * SAME_AIM_PX)).toEqual({ kind: 'offered', offered: pierce, turn: 0 });
  });

  it('takes of the points at one place that in front, and none whose curve the view does not show there', () => {
    // The middles of three edges one behind the other, listed from the back, and one a hidden body has beside them.
    const depths = new Map([
      [21, 40],
      [22, 20],
      [23, 30],
      [24, null],
    ]);
    const stack = { ...EMPTY_INDEX, snapPoints: [21, 22, 23].map((curve) => offeredAt(middleOf(curve), 30)) };
    const options = {
      ...NO_OPTIONS,
      depthOf: ({ offered: { type, ...of } }: ScreenSnapPoint) =>
        type === 'midpoint' && 'curve' in of ? (depths.get(of.curve) ?? null) : null,
    };
    const taken = (drawn: ScreenIndex) => snap({ x: 31, y: 1 }, drawn, toSketch, null, NO_MODEL, options)?.target;
    expect(taken(stack)).toEqual({ kind: 'offered', offered: middleOf(22), turn: 0 });
    expect(taken({ ...EMPTY_INDEX, snapPoints: [offeredAt(middleOf(24), 30)] })).toEqual({ kind: 'free' });
    const nearer = [offeredAt(middleOf(24), 31), ...stack.snapPoints];
    expect(taken({ ...EMPTY_INDEX, snapPoints: nearer })).toEqual({ kind: 'offered', offered: middleOf(22), turn: 0 });
  });
});

/** A model with the vertex 200 at the position (x, 0), picked wherever the pointer is. */
function vertexAt(x: number): ModelPick {
  return () => inPlane('point', MODEL.vertex, [x, 0]);
}

/** A model whose edge 201 runs under the pointer, wherever it is. */
const edgeUnder: ModelPick = (at) => inPlane('curve', MODEL.line, [at.x, -at.y]);

describe('snap to one of several objects near the pointer', () => {
  it('takes the nearest point whatever its kind, and of those it cannot aim apart one of the sketch', () => {
    const at = { x: 100 - SAME_AIM_PX - 1, y: 0 };
    expect(snap(at, INDEX, toSketch, null, vertexAt(at.x))?.target).toEqual({
      kind: 'point',
      point: MODEL.vertex,
      turn: 0,
    });
    expect(hitTest(at, INDEX, toSketch, vertexAt(at.x))).toEqual({ kind: 'point', name: MODEL.vertex, turn: 0 });
    expect(snap({ x: 100 - SAME_AIM_PX, y: 0 }, INDEX, toSketch, null, vertexAt(98))?.target).toEqual({
      kind: 'point',
      point: 2,
      turn: 0,
    });
  });

  it('takes the middle of a line drawn so short that its ends are within reach as well', () => {
    const short: ScreenIndex = {
      ...EMPTY_INDEX,
      points: [
        { name: 1, turn: 0, screen: { x: 0, y: 0 }, position: [0, 0, 0] },
        { name: 2, turn: 0, screen: { x: 12, y: 0 }, position: [12, 0, 0] },
      ],
      midpoints: [{ line: LINE_1, turn: 0, screen: { x: 6, y: 0 }, position: [6, 0, 0] }],
    };
    expect(snap({ x: 6, y: 1 }, short, toSketch, null)?.target.kind).toBe('midpoint');
    expect(snap({ x: 1, y: 1 }, short, toSketch, null)?.target).toEqual({ kind: 'point', point: 1, turn: 0 });
  });

  it('takes an edge of the model under the pointer before a curve of the sketch beside it', () => {
    const beside = { ...INDEX, points: [], midpoints: [] };
    const at = { x: 30, y: CURVE_PICK_RADIUS };
    expect(snap(at, beside, toSketch, null, edgeUnder)?.target).toEqual({ kind: 'curve', curve: MODEL.line, turn: 0 });
    expect(hitTest(at, beside, toSketch, edgeUnder)).toMatchObject({ kind: 'curve', name: MODEL.line });
    expect(hitTest({ x: 30, y: 1 }, beside, toSketch, edgeUnder)).toMatchObject({ kind: 'curve', name: LINE_1 });
  });
});

/** A view from the side, which shows a place at the height z above the plane 2z pixels right of its image in the plane. */
function seenAside([x, y, z]: SketchPosition): ScreenPoint {
  return { x: x + 2 * z, y: -y };
}

/** An object of the model picked at a place in space, in the view from the side. */
function pickedAside(kind: ModelTarget['kind'], name: NameId, source: SketchPosition): ModelTarget {
  return { kind, name, seen: seenAside(source), source, position: [source[0], source[1], 0] };
}

/** The edge 201 along y = −40 at the height 20, picked at x in the view from the side; its image runs along `ROW`. */
function raisedEdge(x: number): ModelTarget {
  return { ...pickedAside('curve', MODEL.line, [x, -40, 20]), screen: ROW.screen };
}

describe('snap to an object of the model beside the plane, in a view that looks at it from the side', () => {
  const options = { ...NO_OPTIONS, toScreen: seenAside };

  it('finds a vertex where it is seen, and puts the position on its image with the line from there', () => {
    const vertex = pickedAside('point', MODEL.vertex, [30, -10, 20]);
    expect(snap({ x: 71, y: 10 }, EMPTY_INDEX, toSketch, null, () => vertex, options)).toEqual({
      position: [30, -10, 0],
      target: { kind: 'point', point: MODEL.vertex, turn: 0 },
      inference: null,
      alignments: [],
      paths: [],
      guideOrigins: [[30, -10, 20]],
    });
  });

  it('puts a position on the image of an edge at the place picked, and where a guide crosses the image', () => {
    // The anchor's vertical at x = 50 crosses the image of the edge there, and the edge as seen elsewhere.
    const beside = snap({ x: 130, y: 40 }, EMPTY_INDEX, toSketch, [50, 0, 0], () => raisedEdge(90), options);
    expect(beside).toMatchObject({ position: [90, -40, 0], inference: null, guideOrigins: [[90, -40, 20]] });
    const crossing = snap({ x: 93, y: 40 }, EMPTY_INDEX, toSketch, [50, 0, 0], () => raisedEdge(53), options);
    expect(crossing).toMatchObject({ target: { curve: MODEL.line }, inference: { kind: 'vertical' } });
    expect(crossing?.position[0]).toBeCloseTo(50);
  });

  it('finds the centre the kernel offers of a circle beside the plane where the circle has it', () => {
    const offered = { type: 'center', curve: MODEL.circle } as const;
    const seen: SketchPosition = [30, -10, 20];
    const centre: ScreenSnapPoint = { offered, turn: 0, screen: seenAside(seen), seen, position: [30, -10, 0] };
    const index = { ...EMPTY_INDEX, snapPoints: [centre] };
    expect(snap({ x: 70, y: 10 }, index, toSketch, null, NO_MODEL, options)).toMatchObject({
      position: [30, -10, 0],
      target: { kind: 'offered', offered },
      guideOrigins: [seen],
    });
    expect(snap({ x: 30, y: 10 }, index, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
  });
});

describe('heldBy', () => {
  const snapped: Snap = {
    position: [1, 2, 0],
    target: { kind: 'point', point: 2, turn: 0 },
    inference: { kind: 'parallel', curve: LINE_1, turn: 0 },
    alignments: [{ axis: 'horizontal', point: 3, turn: 0 }],
    paths: [{ curve: 4, turn: 0, straight: true }],
    guideOrigins: [],
  };

  it('leaves a snap as it is where the sketch and the model hold everything it names', () => {
    expect(heldBy(TEST_LOOKUP, snapped)).toEqual(snapped);
    const onVertex: Snap = { ...snapped, target: { kind: 'point', point: MODEL.vertex, turn: 0 } };
    expect(heldBy(MODEL_LOOKUP, onVertex)).toEqual(onVertex);
  });

  it('drops what is gone and keeps the position', () => {
    const gone: Snap = {
      ...snapped,
      target: { kind: 'offered', offered: { type: 'intersection', curveA: LINE_1, curveB: 99, turn: 0 }, turn: 0 },
      inference: { kind: 'tangent', curve: 99, turn: 0 },
      alignments: [...snapped.alignments, { axis: 'vertical', point: 99, turn: 0 }],
      paths: [{ curve: 99, turn: 0, straight: true }],
    };
    expect(heldBy(TEST_LOOKUP, gone)).toEqual({
      ...snapped,
      target: { kind: 'free' },
      inference: null,
      paths: [],
    });
    expect(heldBy(TEST_LOOKUP, { ...gone, inference: { kind: 'vertical' } }).inference).toEqual({ kind: 'vertical' });
  });
});

describe('snap to what the tool placed already', () => {
  it('takes the position itself, before a point of the sketch at the same place', () => {
    const options = {
      ...NO_OPTIONS,
      placed: [[99, 1, 0]] as const,
      toScreen: ([x, y]: SketchPosition): ScreenPoint => ({ x, y: -y }),
    };
    expect(snap({ x: 94, y: 2 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options)).toMatchObject({
      position: [99, 1, 0],
      target: { kind: 'placed' },
    });
    expect(snap({ x: 100, y: 0 }, INDEX, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'placed' });
    expect(snap({ x: 80, y: 30 }, INDEX, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
  });
});

describe('objectOf', () => {
  const free: Snap = {
    position: [0, 0, 0],
    target: { kind: 'free' },
    inference: null,
    alignments: [],
    paths: [],
    guideOrigins: [],
  };

  it('is what a snap takes, and on a free position the curve it runs along or whose path it follows', () => {
    const crossing = { type: 'intersection', curveA: 5, curveB: 6, turn: 0 } as const;
    expect(objectOf({ ...free, target: { kind: 'point', point: 2, turn: 0 } })).toBe(2);
    expect(objectOf({ ...free, target: { kind: 'midpoint', line: 3, turn: 0 } })).toBe(3);
    expect(objectOf({ ...free, target: { kind: 'curve', curve: 4, turn: 1 } })).toBe(4);
    expect(objectOf({ ...free, target: { kind: 'offered', offered: crossing, turn: 0 } })).toBe(5);
    expect(objectOf({ ...free, inference: { kind: 'parallel', curve: 7, turn: 0 } })).toBe(7);
    expect(objectOf({ ...free, paths: [{ curve: 8, turn: 0, straight: true }] })).toBe(8);
    expect(objectOf({ ...free, inference: { kind: 'horizontal' } })).toBeNull();
    expect(objectOf(free)).toBeNull();
  });
});

describe('snap over a text', () => {
  it('passes over its strokes, which are no curve, and takes a curve beside them; a click finds the text', () => {
    const text: ScreenIndex = { ...EMPTY_INDEX, curves: [{ ...ROW, name: 70, stroke: true }] };
    expect(snap({ x: 30, y: 41 }, text, toSketch, null)?.target).toEqual({ kind: 'free' });
    const line = { ...ROW, screen: ROW.screen.map((at) => at && { x: at.x, y: at.y + 4 }) };
    expect(snap({ x: 30, y: 41 }, { ...text, curves: [...text.curves, line] }, toSketch, null)?.target).toEqual({
      kind: 'curve',
      curve: ROW.name,
      turn: 0,
    });
    expect(hitTest({ x: 30, y: 41 }, text, toSketch)).toMatchObject({ kind: 'curve', name: 70 });
  });
});

describe('snap with what it must not snap to', () => {
  // The point 2 and the line 1000 on the main turn: their copies on other turns lie elsewhere.
  const options = {
    ...NO_OPTIONS,
    excluded: (name: NameId, turn: number) => turn === 0 && (name === 2 || name === LINE_1),
  };

  it('passes over an excluded point, curve and middle', () => {
    expect(snap({ x: 100, y: 1 }, INDEX, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
    expect(snap({ x: 50, y: 1 }, INDEX, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
  });

  it('snaps to an excluded object on another turn, where it is its copy', () => {
    const copies: ScreenIndex = {
      ...INDEX,
      points: [...INDEX.points, { name: 2, turn: 1, screen: { x: 100, y: 40 }, position: [100, -40, 0] }],
      midpoints: [...INDEX.midpoints, { line: LINE_1, turn: 1, screen: { x: 50, y: 40 }, position: [50, -40, 0] }],
    };
    expect(snap({ x: 100, y: 1 }, copies, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
    expect(snap({ x: 100, y: 41 }, copies, toSketch, null, NO_MODEL, options)?.target).toEqual({
      kind: 'point',
      point: 2,
      turn: 1,
    });
    expect(snap({ x: 50, y: 41 }, copies, toSketch, null, NO_MODEL, options)?.target).toEqual({
      kind: 'midpoint',
      line: LINE_1,
      turn: 1,
    });
  });

  it('passes over an offered point on an excluded curve', () => {
    const offered = { type: 'tangent', curve: LINE_1 } as const;
    const index = {
      ...EMPTY_INDEX,
      snapPoints: [offeredAt(offered, 30)],
    };
    expect(snap({ x: 30, y: 0 }, index, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
  });

  it('passes over a crossing offered on another turn whose second curve is excluded where it runs', () => {
    // Offered on turn 1, with the line 1000 one turn back from the curve 5: on the main turn, where it is excluded.
    const crossing = { type: 'intersection', curveA: 5, curveB: LINE_1, turn: -1 } as const;
    const point = offeredAt(crossing, 30);
    const excludedThere = { ...EMPTY_INDEX, snapPoints: [{ ...point, turn: 1 }] };
    expect(snap({ x: 30, y: 0 }, excludedThere, toSketch, null, NO_MODEL, options)?.target).toEqual({ kind: 'free' });
    // Offered on turn 2, the line runs on turn 1, where it is a target.
    const targetThere = { ...EMPTY_INDEX, snapPoints: [{ ...point, turn: 2 }] };
    expect(snap({ x: 30, y: 0 }, targetThere, toSketch, null, NO_MODEL, options)?.target).toEqual({
      kind: 'offered',
      offered: crossing,
      turn: 2,
    });
  });

  it('does not align with an excluded point', () => {
    const aligning = { ...options, alignWith: [{ name: 2, turn: 0, position: [100, 0, 0] as const }] };
    expect(snap({ x: 300, y: 3 }, EMPTY_INDEX, toSketch, null, NO_MODEL, aligning)?.alignments).toEqual([]);
  });
});

describe('snap suppressed', () => {
  const options = { ...NO_OPTIONS, suppressed: true, grid: true, angleRaster: true };

  it('gives the free position over a point, a curve and an axis', () => {
    for (const at of [
      { x: 100, y: 1 },
      { x: 30, y: 1 },
      { x: 200, y: 3 },
    ]) {
      expect(snap(at, INDEX, toSketch, [0, 0, 0], model, options)).toEqual({
        position: [at.x, -at.y, 0],
        target: { kind: 'free' },
        inference: null,
        alignments: [],
        paths: [],
        guideOrigins: [],
      });
    }
  });

  it('has no position where the view looks along the plane', () => {
    expect(snap({ x: 1, y: 1 }, INDEX, () => null, null, NO_MODEL, options)).toBeNull();
  });
});

describe('snap to the rasters', () => {
  it('pulls a line from the anchor onto the angle raster, without a relation', () => {
    const options = { ...NO_OPTIONS, angleRaster: true };
    // Near 45°, far from both axes.
    const snapped = snap({ x: 102, y: -98 }, EMPTY_INDEX, toSketch, [0, 0, 0], NO_MODEL, options);
    expect(snapped?.inference).toEqual({ kind: 'angle' });
    expect(snapped?.position[0]).toBeCloseTo(100);
    expect(snapped?.position[1]).toBeCloseTo(100);
  });

  it('leaves a line between two steps of the raster free', () => {
    const options = { ...NO_OPTIONS, angleRaster: true };
    // At 37.5° at a distance where half a step is far more than the reach.
    const angle = (37.5 * Math.PI) / 180;
    const at = { x: 1000 * Math.cos(angle), y: -1000 * Math.sin(angle) };
    expect(snap(at, EMPTY_INDEX, toSketch, [0, 0, 0], NO_MODEL, options)?.inference).toBeNull();
  });

  it('has no angle raster without an anchor', () => {
    const options = { ...NO_OPTIONS, angleRaster: true };
    expect(snap({ x: 102, y: -98 }, EMPTY_INDEX, toSketch, null, NO_MODEL, options)?.inference).toBeNull();
  });

  it('pulls a free position onto the grid at the spacing of the zoom', () => {
    const options = { ...NO_OPTIONS, grid: true };
    const step = gridStep(1);
    const snapped = snap({ x: step + 2, y: -(2 * step + 3) }, EMPTY_INDEX, toSketch, null, NO_MODEL, options);
    expect(snapped?.position).toEqual([step, 2 * step, 0]);
    expect(snapped?.target).toEqual({ kind: 'free' });
  });

  it('prefers a guide to the grid', () => {
    const options = { ...NO_OPTIONS, grid: true };
    const snapped = snap({ x: 203, y: 3 }, EMPTY_INDEX, toSketch, [0, 0, 0], NO_MODEL, options);
    expect(snapped?.position).toEqual([203, 0, 0]);
    expect(snapped?.inference).toEqual({ kind: 'horizontal' });
  });
});

describe('snap with the model before the sketch', () => {
  it('takes a point of the sketch before a vertex of the model', () => {
    expect(snap({ x: 100, y: 1 }, INDEX, toSketch, null, model)?.target).toEqual({ kind: 'point', point: 2, turn: 0 });
  });

  it('takes a vertex of the model before a curve of the sketch, at its position in the plane', () => {
    const index = { ...INDEX, points: [] };
    expect(snap({ x: 100, y: 2 }, index, toSketch, null, model)).toEqual({
      position: [100, -2, 0],
      target: { kind: 'point', point: MODEL.vertex, turn: 0 },
      inference: null,
      alignments: [],
      paths: [],
      guideOrigins: [],
    });
  });

  it('takes a curve of the sketch before an edge of the model, and an edge before the free position', () => {
    expect(snap({ x: 30, y: 1 }, INDEX, toSketch, null, model)?.target).toEqual({
      kind: 'curve',
      curve: LINE_1,
      turn: 0,
    });
    expect(snap({ x: 30, y: 41 }, INDEX, toSketch, null, model)?.target).toEqual({
      kind: 'curve',
      curve: MODEL.line,
      turn: 0,
    });
    expect(snap({ x: 30, y: 80 }, INDEX, toSketch, null, model)?.target).toEqual({ kind: 'free' });
  });
});

/** A drawn point of the sketch on the x axis. */
function pointAt(name: number, x: number): ScreenIndex['points'][number] {
  return { name, turn: 0, position: [x, 0, 0], screen: { x, y: 0 } };
}

describe('hitTest', () => {
  it('finds vertices, edges and faces of the model after the sketch', () => {
    expect(hitTest({ x: 1, y: 1 }, INDEX, toSketch, model)).toEqual({ kind: 'point', name: 1, turn: 0 });
    expect(hitTest({ x: 30, y: 41 }, INDEX, toSketch, model)).toEqual({
      kind: 'curve',
      name: MODEL.line,
      turn: 0,
      position: [30, -40, 0],
    });
    expect(hitTest({ x: 30, y: 80 }, INDEX, toSketch, model)).toEqual({ kind: 'face', name: MODEL.face });
  });

  it('finds a plane of the model where nothing of the sketch lies, as a face', () => {
    expect(hitTest({ x: 30, y: 80 }, INDEX, toSketch, planeModel)).toEqual({ kind: 'plane', name: MODEL.plane });
    expect(hitTest({ x: 1, y: 1 }, INDEX, toSketch, planeModel)).toEqual({ kind: 'point', name: 1, turn: 0 });
  });

  it('takes a curve the click prefers before a nearer one, and the nearest where none of those is in reach', () => {
    const [own, taken] = [
      { ...ROW, name: 71 },
      { ...ROW, name: 70, screen: ROW.screen.map((p) => p && { x: p.x, y: p.y + 2 }) },
    ];
    const both: ScreenIndex = { ...EMPTY_INDEX, curves: [own, taken] };
    const at = { x: 30, y: 42 };
    const hitOf = (index: ScreenIndex) => hitTest(at, index, toSketch, undefined, (name) => name === 71);
    expect(hitTest(at, both, toSketch)).toMatchObject({ kind: 'curve', name: 70 });
    expect(hitOf(both)).toMatchObject({ kind: 'curve', name: 71 });
    expect(hitOf({ ...both, curves: [taken] })).toMatchObject({ kind: 'curve', name: 70 });
  });

  it('takes a point the click prefers of those at one place, but not before one that is aimed at', () => {
    const hitOf = (index: ScreenIndex) => hitTest({ x: 0, y: 0 }, index, toSketch, undefined, (name) => name === 81);
    const together: ScreenIndex = { ...EMPTY_INDEX, points: [pointAt(80, 0), pointAt(81, 0)] };
    expect(hitTest({ x: 0, y: 0 }, together, toSketch)).toMatchObject({ kind: 'point', name: 80 });
    expect(hitOf(together)).toMatchObject({ kind: 'point', name: 81 });
    expect(hitOf({ ...EMPTY_INDEX, points: [pointAt(80, 0), pointAt(81, 5)] })).toMatchObject({
      kind: 'point',
      name: 80,
    });
  });

  it('takes a curve the click prefers before a point it has no use for, and a point it prefers before that', () => {
    // The end of a line of the sketch and one of the model in reach of both.
    const line = { name: 71, turn: 0, screen: [0, 60].map((x) => ({ x, y: 0 })) };
    const index: ScreenIndex = { ...EMPTY_INDEX, curves: [line], points: [pointAt(80, 0)] };
    const at = { x: 3, y: 1 };
    const end = { kind: 'point', name: 80, turn: 0 };
    expect(hitTest(at, index, toSketch)).toEqual(end);
    expect(hitTest(at, index, toSketch, undefined, only(71))).toMatchObject({ kind: 'curve', name: 71 });
    expect(hitTest(at, index, toSketch, undefined, only(80))).toEqual(end);
    // The point again where the click can use nothing that is there.
    expect(hitTest(at, index, toSketch, undefined, only(72))).toEqual(end);
    // Of points at one place the nearest it prefers.
    const both = { ...index, points: [pointAt(82, 0), pointAt(80, 1), pointAt(81, 2)] };
    const several = hitTest(at, both, toSketch, undefined, (name) => name > 80);
    expect(several).toEqual({ kind: 'point', name: 81, turn: 0 });
  });

  it("takes a curve the click prefers where the origin's axis is drawn on it", () => {
    // The axis of the origin goes up from (0, 0) to (0, -26), and a line of the sketch and one of the model along it.
    const line = { name: 71, turn: 0, screen: [-60, 60].map((y) => ({ x: 0, y })) };
    const drawn: ScreenIndex = { ...EMPTY_INDEX, origin: INDEX.origin, curves: [line] };
    const at = { x: 0, y: -20 };
    const origin = { kind: 'point', name: 50, turn: 0 };
    expect(hitTest(at, drawn, toSketch)).toEqual(origin);
    expect(hitTest(at, drawn, toSketch, undefined, only(71))).toMatchObject({ kind: 'curve', name: 71 });
    expect(hitTest(at, drawn, toSketch, undefined, only(72))).toEqual(origin);
    const bare = { ...drawn, curves: [] };
    expect(hitTest(at, bare, toSketch, UPRIGHT_EDGE)).toEqual(origin);
    expect(hitTest(at, bare, toSketch, UPRIGHT_EDGE, only(MODEL.line))).toMatchObject({
      kind: 'curve',
      name: MODEL.line,
    });
    const point = { ...drawn, points: [pointAt(50, 0)] };
    expect(hitTest({ x: 1, y: -1 }, point, toSketch)).toEqual(origin);
    expect(hitTest({ x: 1, y: -1 }, point, toSketch, undefined, only(71))).toMatchObject({ kind: 'curve', name: 71 });
  });

  it('finds labels before points and points before curves', () => {
    expect(hitTest({ x: 70, y: -25 }, INDEX, toSketch)).toEqual({ kind: 'label', constraint: 13 });
    expect(hitTest({ x: 1, y: 1 }, INDEX, toSketch)).toEqual({ kind: 'point', name: 1, turn: 0 });
    expect(hitTest({ x: 30, y: 1 }, INDEX, toSketch)).toEqual({
      kind: 'curve',
      name: LINE_1,
      turn: 0,
      position: [30, -0, 0],
    });
    expect(hitTest({ x: 30, y: 60 }, INDEX, toSketch)).toBeNull();
  });

  it('puts a curve hit on the point of the curve under the pointer where the drawn curve has its positions', () => {
    // A line of a 3D sketch at the height 5 above the plane the pointer meets, seen from above.
    const raised: ScreenIndex = {
      ...INDEX,
      curves: [
        {
          name: LINE_1,
          turn: 0,
          screen: [
            { x: 0, y: 0 },
            { x: 100, y: 0 },
          ],
          positions: [
            [0, 0, 5],
            [100, 0, 5],
          ],
        },
      ],
    };
    expect(hitTest({ x: 30, y: 1 }, raised, toSketch)).toEqual({
      kind: 'curve',
      name: LINE_1,
      turn: 0,
      position: [30, 0, 5],
    });
  });

  it('finds the origin by its axes, also where a point lies on it', () => {
    expect(hitTest({ x: 1, y: -15 }, INDEX, toSketch)).toEqual({ kind: 'point', name: 50, turn: 0 });
    expect(hitTest({ x: 0, y: 0 }, INDEX, toSketch)).toEqual({ kind: 'point', name: 1, turn: 0 });
  });
});

/** The constraints of the operations of a kind, other operations as they are. */
function constraints(kind: ConstraintKind, selection: readonly number[]) {
  return constraintOps(kind, selection, TEST_LOOKUP).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
}

describe('constraintOps', () => {
  it('makes two points one, the origin staying, or a point the centre of a circle', () => {
    expect(constraints('coincident', [3, 5])).toEqual([
      { type: 'mergePoints', keep: { type: 'name', name: 3 }, remove: { type: 'name', name: 5 } },
    ]);
    expect(constraints('coincident', [7, 50])).toEqual([
      { type: 'mergePoints', keep: { type: 'name', name: 50 }, remove: { type: 'name', name: 7 } },
    ]);
    // The circle 6 around point 7 onto the origin: its centre becomes the origin.
    expect(constraints('coincident', [50, 6])).toEqual([
      { type: 'mergePoints', keep: { type: 'name', name: 50 }, remove: { type: 'name', name: 7 } },
    ]);
    expect(constraints('coincident', [7, 6])).toEqual([]);
    expect(constraints('coincident', [3])).toEqual([]);
  });

  it("puts a point on the origin's axis by horizontal or vertical with the origin", () => {
    expect(constraints('horizontal', [50, 3])).toEqual([
      { type: 'horizontalPoints', a: { type: 'name', name: 50 }, b: { type: 'name', name: 3 } },
    ]);
  });

  it('offers a midpoint for a point and a line, concentric for two round curves', () => {
    expect(constraints('midpoint', [3, LINE_1])).toEqual([
      { type: 'midpoint', point: { type: 'name', name: 3 }, curve: { type: 'name', name: LINE_1 } },
    ]);
    expect(constraints('concentric', [6, 8])).toEqual([
      { type: 'concentric', a: { type: 'name', name: 6 }, b: { type: 'name', name: 8 } },
    ]);
    expect(constraints('concentric', [6, LINE_1])).toEqual([]);
  });

  it('puts lines on one straight line, each with the first', () => {
    expect(constraints('collinear', [LINE_1, 4])).toEqual([{ type: 'collinear', lineA: ref(LINE_1), lineB: ref(4) }]);
    expect(constraints('collinear', [LINE_1])).toEqual([]);
    expect(constraints('collinear', [LINE_1, 6])).toEqual([]);
    expect(constraints('collinear', [LINE_1, 4, 3])).toEqual([]);
  });

  it('mirrors two points at a line, whatever the order they are chosen in', () => {
    const symmetric = [{ type: 'symmetric', a: ref(3), b: ref(7), line: ref(LINE_1) }];
    expect(constraints('symmetric', [3, 7, LINE_1])).toEqual(symmetric);
    expect(constraints('symmetric', [LINE_1, 3, 7])).toEqual(symmetric);
    expect(constraints('symmetric', [3, 7])).toEqual([]);
    expect(constraints('symmetric', [3, LINE_1])).toEqual([]);
    expect(constraints('symmetric', [3, 5, 7, LINE_1])).toEqual([]);
    expect(constraints('symmetric', [3, 7, LINE_1, 4])).toEqual([]);
    expect(constraints('symmetric', [3, 7, 6])).toEqual([]);
  });

  it('does not fix the origin, which is fixed', () => {
    expect(constraints('fix', [50, 2])).toEqual([]);
  });

  it('offers horizontal and vertical on lines and on two points', () => {
    expect(constraints('vertical', [LINE_1, 4])).toEqual([
      { type: 'verticalLine', line: { type: 'name', name: LINE_1 } },
      { type: 'verticalLine', line: { type: 'name', name: 4 } },
    ]);
    expect(constraints('vertical', [1, 3])).toEqual([
      { type: 'verticalPoints', a: { type: 'name', name: 1 }, b: { type: 'name', name: 3 } },
    ]);
    expect(constraints('horizontal', [1, LINE_1])).toEqual([]);
  });

  it('leaves out what the sketch has already, and offers nothing where it has everything', () => {
    // The line 1000 is horizontal in the test sketch.
    expect(constraints('horizontal', [LINE_1])).toEqual([]);
    expect(constraints('horizontal', [LINE_1, 4])).toEqual([{ type: 'horizontalLine', line: ref(4) }]);
  });

  it('aligns only lines and points, and passes over nothing it was given', () => {
    expect(constraints('vertical', [LINE_1, 6])).toEqual([]);
    expect(constraints('vertical', [1, 3, 6])).toEqual([]);
  });

  it('offers relations of two lines only for two lines', () => {
    expect(constraints('parallel', [LINE_1, 4])).toEqual([
      { type: 'parallel', lineA: { type: 'name', name: LINE_1 }, lineB: { type: 'name', name: 4 } },
    ]);
    expect(constraints('perpendicular', [LINE_1])).toEqual([]);
  });

  it('offers tangent for a line and a circle, equal radius for two round curves', () => {
    expect(constraints('tangent', [LINE_1, 6])).toEqual([
      { type: 'tangent', curveA: { type: 'name', name: LINE_1 }, curveB: { type: 'name', name: 6 } },
    ]);
    expect(constraints('tangent', [LINE_1, 4])).toEqual([]);
    expect(constraints('equalRadius', [6, 8])).toEqual([
      { type: 'equalRadius', a: { type: 'name', name: 6 }, b: { type: 'name', name: 8 } },
    ]);
  });

  it('offers a point on a curve and fixing points', () => {
    expect(constraints('pointOnCurve', [3, 6])).toEqual([
      { type: 'pointOnCurve', point: { type: 'name', name: 3 }, curve: { type: 'name', name: 6 } },
    ]);
    expect(constraints('fix', [1, 2])).toEqual([
      { type: 'fix', point: { type: 'name', name: 1 } },
      { type: 'fix', point: { type: 'name', name: 2 } },
    ]);
  });

  it('offers nothing on an empty selection or a constraint', () => {
    for (const kind of CONSTRAINT_KINDS) {
      expect(constraints(kind, [])).toEqual([]);
      expect(constraints(kind, [13])).toEqual([]);
    }
  });
});

/** The reference to a name in an operation. */
function ref(name: number) {
  return { type: 'name', name } as const;
}

describe('constraintOps on more than two objects', () => {
  it('relates every line to the first, which makes them all alike', () => {
    expect(withModel('equalLength', [4, LINE_1, MODEL.line])).toEqual([
      { type: 'equalLength', lineA: ref(4), lineB: ref(MODEL.line) },
      { type: 'equalLength', lineA: ref(LINE_1), lineB: ref(MODEL.line) },
    ]);
    expect(constraints('parallel', [4, LINE_1])).toEqual([{ type: 'parallel', lineA: ref(4), lineB: ref(LINE_1) }]);
  });

  it('relates every object to the one that cannot move, in the order of the selection', () => {
    expect(withModel('equalRadius', [6, MODEL.circle, 8])).toEqual([
      { type: 'equalRadius', a: ref(6), b: ref(MODEL.circle) },
      { type: 'equalRadius', a: ref(MODEL.circle), b: ref(8) },
    ]);
    expect(withModel('concentric', [6, 8, MODEL.circle])).toEqual([
      { type: 'concentric', a: ref(6), b: ref(MODEL.circle) },
      { type: 'concentric', a: ref(8), b: ref(MODEL.circle) },
    ]);
    expect(constraints('vertical', [3, 50, 7])).toEqual([
      { type: 'verticalPoints', a: ref(3), b: ref(50) },
      { type: 'verticalPoints', a: ref(50), b: ref(7) },
    ]);
  });

  it('makes all points one, the point that cannot move staying', () => {
    expect(constraints('coincident', [3, 5, 7])).toEqual([
      { type: 'mergePoints', keep: ref(3), remove: ref(5) },
      { type: 'mergePoints', keep: ref(3), remove: ref(7) },
    ]);
    expect(withModel('coincident', [3, MODEL.vertex, 5])).toEqual([
      { type: 'mergePoints', keep: ref(MODEL.vertex), remove: ref(3) },
      { type: 'mergePoints', keep: ref(MODEL.vertex), remove: ref(5) },
    ]);
  });

  it('relates nothing where two objects cannot move, since neither would meet the other', () => {
    expect(withModel('coincident', [50, 3, MODEL.vertex])).toEqual([]);
    expect(withModel('horizontal', [50, MODEL.vertex, 3])).toEqual([]);
  });

  it('puts every point on the one curve, unless a point and the curve both lie outside', () => {
    expect(withModel('pointOnCurve', [3, 5, MODEL.line])).toEqual([
      { type: 'pointOnCurve', point: ref(3), curve: ref(MODEL.line) },
      { type: 'pointOnCurve', point: ref(5), curve: ref(MODEL.line) },
    ]);
    expect(withModel('pointOnCurve', [3, MODEL.vertex, MODEL.line])).toEqual([]);
    expect(withModel('pointOnCurve', [3, MODEL.vertex, 6])).toEqual([
      { type: 'pointOnCurve', point: ref(3), curve: ref(6) },
      { type: 'pointOnCurve', point: ref(MODEL.vertex), curve: ref(6) },
    ]);
  });

  it('relates only pairs by perpendicular, tangent and midpoint, and nothing on a mixed selection', () => {
    expect(withModel('perpendicular', [LINE_1, 4, MODEL.line])).toEqual([]);
    expect(withModel('tangent', [LINE_1, 6, 8])).toEqual([]);
    expect(constraints('equalLength', [LINE_1, 4, 6])).toEqual([]);
    expect(constraints('coincident', [3, 5, LINE_1])).toEqual([]);
    expect(constraints('equalRadius', [6, 8, 3])).toEqual([]);
  });
});

/** The operations of a kind on a selection that may hold objects of the model, constraints as constraints. */
function withModel(kind: ConstraintKind, selection: readonly number[]) {
  return constraintOps(kind, selection, MODEL_LOOKUP).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
}

/** The derivation of an object of the test sketch whose point 3 and line 1000 were taken from the model. */
function derived({ name }: { readonly name: NameId }) {
  return name === 3 || name === LINE_1 ? { derivation: 90 } : {};
}

describe('constraintOps with the model before the sketch', () => {
  it('relates the sketch to vertices and edges by what they become in it', () => {
    expect(withModel('tangent', [LINE_1, MODEL.circle])).toEqual([
      { type: 'tangent', curveA: { type: 'name', name: LINE_1 }, curveB: { type: 'name', name: MODEL.circle } },
    ]);
    expect(withModel('parallel', [LINE_1, MODEL.line])).toEqual([
      { type: 'parallel', lineA: { type: 'name', name: LINE_1 }, lineB: { type: 'name', name: MODEL.line } },
    ]);
    expect(withModel('pointOnCurve', [3, MODEL.line])).toEqual([
      { type: 'pointOnCurve', point: { type: 'name', name: 3 }, curve: { type: 'name', name: MODEL.line } },
    ]);
  });

  it('puts a line on the straight line of an edge, and mirrors points at one', () => {
    expect(withModel('collinear', [LINE_1, MODEL.line])).toEqual([
      { type: 'collinear', lineA: ref(LINE_1), lineB: ref(MODEL.line) },
    ]);
    expect(withModel('symmetric', [3, MODEL.vertex, MODEL.line])).toEqual([
      { type: 'symmetric', a: ref(3), b: ref(MODEL.vertex), line: ref(MODEL.line) },
    ]);
  });

  it('makes a point coincident with a vertex or a point of an earlier sketch, which stays', () => {
    for (const outside of [MODEL.vertex, MODEL.splineEnd]) {
      for (const selection of [
        [3, outside],
        [outside, 3],
      ]) {
        expect(withModel('coincident', selection)).toEqual([
          { type: 'mergePoints', keep: { type: 'name', name: outside }, remove: { type: 'name', name: 3 } },
        ]);
      }
    }
  });

  it('puts the end of a spline of an earlier sketch on a line, and a point on the spline itself or in its middle', () => {
    expect(withModel('pointOnCurve', [MODEL.splineEnd, LINE_1])).toEqual([
      { type: 'pointOnCurve', point: ref(MODEL.splineEnd), curve: ref(LINE_1) },
    ]);
    expect(withModel('horizontal', [3, MODEL.splineEnd])).toEqual([
      { type: 'horizontalPoints', a: ref(3), b: ref(MODEL.splineEnd) },
    ]);
    // The sketch takes the spline as it is, a fixed curve: a point lies on it, in its middle, or where it pierces the
    // plane, and nothing else relates to it.
    for (const curve of [MODEL.spline, MODEL.helix]) {
      expect(withModel('pointOnCurve', [3, curve])).toEqual([
        { type: 'pointOnCurve', point: ref(3), curve: ref(curve) },
      ]);
      expect(withModel('midpoint', [curve, 3])).toEqual([{ type: 'midpoint', point: ref(3), curve: ref(curve) }]);
      const taken = new Set<ConstraintKind>(['pierce', 'pointOnCurve', 'midpoint']);
      for (const kind of CONSTRAINT_KINDS) {
        expect([kind, withModel(kind, [3, curve]).length]).toEqual([kind, taken.has(kind) ? 1 : 0]);
      }
    }
    // Both points outside the sketch: nothing of the sketch would be related.
    expect(withModel('pointOnCurve', [MODEL.splineEnd, MODEL.spline])).toEqual([]);
  });

  it('puts a point of the sketch where a curve outside it of any kind pierces its plane', () => {
    for (const curve of [MODEL.line, MODEL.circle, MODEL.ellipse, MODEL.spline, MODEL.helix]) {
      for (const selection of [
        [3, curve],
        [curve, 3],
      ]) {
        expect(withModel('pierce', selection)).toEqual([
          { type: 'mergePoints', keep: { type: 'pierce', curve, near: { type: 'point', name: 3 } }, remove: ref(3) },
        ]);
      }
    }
  });

  it('pierces at one point of the sketch, not the origin, with one curve outside it', () => {
    for (const selection of [
      [MODEL.vertex, MODEL.spline],
      [MODEL.splineEnd, MODEL.spline],
      [TEST_LOOKUP.origin, MODEL.spline],
      [3, 5, MODEL.spline],
      [3, MODEL.spline, MODEL.line],
      [3, MODEL.face],
      [3, MODEL.vertex],
      [3, LINE_1],
      [MODEL.spline],
    ]) {
      expect(withModel('pierce', selection)).toEqual([]);
    }
  });

  it('makes a point coincident with the centre of a circular edge, which stays, whatever is chosen first', () => {
    const joined = [
      { type: 'mergePoints', keep: { type: 'pointOf', curve: MODEL.circle, role: 'center' }, remove: ref(3) },
    ];
    expect(withModel('coincident', [3, MODEL.circle])).toEqual(joined);
    expect(withModel('coincident', [MODEL.circle, 3])).toEqual(joined);
    expect(withModel('coincident', [3, 5, MODEL.circle])).toEqual([]);
    expect(withModel('coincident', [MODEL.vertex, MODEL.circle])).toEqual([]);
    expect(withModel('coincident', [3, MODEL.line])).toEqual([]);
  });

  it('constrains nothing that cannot move alone: the model, what the sketch took from it and the origin', () => {
    const taken = lookupSketch(
      {
        ...TEST_SKETCH,
        points: TEST_SKETCH.points.map((held) => ({ ...held, ...derived(held) })),
        entities: TEST_SKETCH.entities.map((held) => ({ ...held, ...derived(held) })),
      },
      TEST_OUTSIDE,
    );
    const [origin, point, line] = [TEST_SKETCH.origin, 3, LINE_1];
    for (const selection of [
      [origin, MODEL.line],
      [origin, MODEL.circle],
      [origin, MODEL.spline],
      [origin, point],
      [point, line],
      [point, MODEL.line],
      [line],
      [point],
    ]) {
      expect(CONSTRAINT_KINDS.filter((kind) => constraintOps(kind, selection, taken).length > 0)).toEqual([]);
    }
    // A point that can move takes them all as fixed.
    expect(constraintOps('pointOnCurve', [5, line], taken)).toHaveLength(1);
    expect(constraintOps('coincident', [5, point], taken)).toEqual([
      { type: 'mergePoints', keep: ref(point), remove: ref(5) },
    ]);
  });

  it('constrains nothing outside the sketch alone, which is fixed', () => {
    expect(withModel('parallel', [MODEL.line, MODEL.line])).toEqual([]);
    expect(withModel('horizontal', [MODEL.line])).toEqual([]);
    expect(withModel('horizontal', [LINE_1, MODEL.line])).toEqual([]);
    expect(withModel('fix', [3, MODEL.vertex])).toEqual([]);
  });

  it('puts a point on an ellipse, which takes no other constraint, and takes faces as nothing', () => {
    expect(withModel('pointOnCurve', [3, MODEL.ellipse])).toEqual([
      { type: 'pointOnCurve', point: { type: 'name', name: 3 }, curve: { type: 'name', name: MODEL.ellipse } },
    ]);
    expect(withModel('tangent', [LINE_1, MODEL.ellipse])).toEqual([]);
    expect(withModel('pointOnCurve', [3, MODEL.face])).toEqual([]);
  });
});

/** The operations of a kind on a selection of the 3D test sketch and the model, constraints as constraints. */
function inSpace(kind: ConstraintKind, selection: readonly number[]) {
  return constraintOps(kind, selection, SPATIAL_LOOKUP).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
}

describe('constraintOps with a circle of the model in space, which a 3D sketch takes as it is', () => {
  it('puts a point on it, and offers neither its centre nor a relation of a round curve', () => {
    expect(CONSTRAINT_KINDS.filter((kind) => inSpace(kind, [3, MODEL.circle]).length > 0)).toEqual([
      'pointOnCurve',
      'pierce',
    ]);
    expect(CONSTRAINT_KINDS.filter((kind) => inSpace(kind, [LINE_1, MODEL.circle]).length > 0)).toEqual([]);
    expect(CONSTRAINT_KINDS.filter((kind) => inSpace(kind, [LINE_1, MODEL.arc]).length > 0)).toEqual([
      'perpendicular',
      'tangent',
    ]);
  });
});

describe('constraintOps on a plane', () => {
  it('puts points and lines on a plane of the frame, a construction plane or a planar face', () => {
    for (const plane of [FRAME_PLANES.Top, MODEL.plane, MODEL.face]) {
      for (const selection of [
        [3, LINE_1, plane],
        [plane, 3, LINE_1],
      ]) {
        expect(inSpace('onPlane', selection)).toEqual([
          { type: 'pointOnPlane', point: ref(3), plane: ref(plane) },
          { type: 'lineOnPlane', line: ref(LINE_1), plane: ref(plane) },
        ]);
      }
    }
  });

  it('puts nothing on a curved face, on two planes, or what is fixed or no point or line', () => {
    for (const selection of [
      [3, MODEL.curvedFace],
      [3, FRAME_PLANES.Top, MODEL.plane],
      [TEST_LOOKUP.origin, FRAME_PLANES.Top],
      [MODEL.vertex, FRAME_PLANES.Top],
      [MODEL.line, MODEL.plane],
      [8, FRAME_PLANES.Top],
      [6, FRAME_PLANES.Top],
      [13, FRAME_PLANES.Top],
      [FRAME_PLANES.Top],
      [3],
    ]) {
      expect(inSpace('onPlane', selection)).toEqual([]);
    }
  });

  it('relates a plane by nothing else', () => {
    for (const kind of CONSTRAINT_KINDS.filter((other) => other !== 'onPlane')) {
      expect([kind, inSpace(kind, [3, FRAME_PLANES.Top])]).toEqual([kind, []]);
      expect([kind, inSpace(kind, [LINE_1, MODEL.plane])]).toEqual([kind, []]);
    }
  });
});

/** The candidates of a line from (0, 0) to (4, 3): aligned, horizontal and vertical, as the kernel offers them. */
const LINE_CANDIDATES: readonly Candidate[] = (
  ['pointPointDistance', 'horizontalDistance', 'verticalDistance'] as const
).map((type, i) => ({
  constraint: { type, a: named(1), b: named(2), value: [5, 4, 3][i] ?? 0 },
  dimension: {
    value: [5, 4, 3][i] ?? 0,
    geometry: {
      type: 'linear',
      a: [0, 0, 0],
      b: [4, 3, 0],
      axis: [null, [1, 0, 0] as const, [0, 1, 0] as const][i] ?? null,
    },
    anchor: [2, 1.5, 0],
    label: null,
    expression: null,
  },
}));

/** The angle of 90° at (0, 0) from the x axis counterclockwise, and its supplement, of lines 1000 and 4. */
const ANGLE_CANDIDATES: readonly Candidate[] = [false, true].map((supplementary) => ({
  constraint: { type: 'angle', lineA: named(LINE_1), lineB: named(4), value: Math.PI / 2, supplementary },
  dimension: {
    value: Math.PI / 2,
    geometry: {
      type: 'angular',
      vertex: [0, 0, 0],
      from: [1, 0, 0],
      sweep: supplementary ? -Math.PI / 2 : Math.PI / 2,
      normal: [0, 0, 1],
    },
    anchor: [0, 0, 0],
    label: null,
    expression: null,
  },
}));

/** The kind of a candidate. */
function kindOf(c: Candidate | null) {
  return c?.constraint.type;
}

/** Whether the candidate chosen at a cursor is the supplement of the angle. */
function chosenSupplement(cursor: readonly [number, number]): boolean {
  const c = chooseCandidate(ANGLE_CANDIDATES, [cursor[0], cursor[1], 0])?.constraint;
  return c?.type === 'angle' && c.supplementary;
}

describe('chooseCandidate', () => {
  it('chooses horizontal above or below the points, vertical beside them, aligned elsewhere', () => {
    expect(kindOf(chooseCandidate(LINE_CANDIDATES, [2, 10, 0]))).toBe('horizontalDistance');
    expect(kindOf(chooseCandidate(LINE_CANDIDATES, [10, 1, 0]))).toBe('verticalDistance');
    expect(kindOf(chooseCandidate(LINE_CANDIDATES, [10, 10, 0]))).toBe('pointPointDistance');
    expect(kindOf(chooseCandidate(LINE_CANDIDATES, [2, 1, 0]))).toBe('pointPointDistance');
    // Without a vertical distance (the points level), beside them it is aligned.
    expect(kindOf(chooseCandidate(LINE_CANDIDATES.slice(0, 2), [10, 1, 0]))).toBe('pointPointDistance');
    expect(kindOf(chooseCandidate(LINE_CANDIDATES, null))).toBe('pointPointDistance');
  });

  it('chooses the angle in its sector and the opposite one, the supplement in the other two', () => {
    expect([chosenSupplement([1, 1]), chosenSupplement([-1, -1])]).toEqual([false, false]);
    expect([chosenSupplement([1, -1]), chosenSupplement([-1, 1])]).toEqual([true, true]);
  });

  it('chooses in space the distance along the one axis the pointer lies between the points in, else aligned', () => {
    const spatial: readonly Candidate[] = (
      ['pointPointDistance', 'horizontalDistance', 'verticalDistance', 'depthDistance'] as const
    ).map((type, i) => ({
      constraint: { type, a: named(1), b: named(2), value: 1 },
      dimension: {
        value: 1,
        geometry: {
          type: 'linear',
          a: [0, 0, 0],
          b: [4, 3, 6],
          axis: [null, [1, 0, 0] as const, [0, 1, 0] as const, [0, 0, 1] as const][i] ?? null,
        },
        anchor: [2, 1.5, 3],
        label: null,
        expression: null,
      },
    }));
    expect(kindOf(chooseCandidate(spatial, [9, 9, 2]))).toBe('depthDistance');
    expect(kindOf(chooseCandidate(spatial, [2, 9, 9]))).toBe('horizontalDistance');
    expect(kindOf(chooseCandidate(spatial, [2, 1, 9]))).toBe('pointPointDistance');
  });

  it('has none without candidates', () => {
    expect(chooseCandidate([], [0, 0, 0])).toBeNull();
  });
});

describe('placementOps', () => {
  it('adds the dimension with its measured value and its label as the offset from its anchor', () => {
    const [candidate] = LINE_CANDIDATES;
    expect(candidate && placementOps(candidate, [2, 6, 0])).toEqual([
      {
        type: 'addConstraint',
        constraint: {
          type: 'pointPointDistance',
          a: { type: 'name', name: 1 },
          b: { type: 'name', name: 2 },
          value: 5,
        },
      },
      { type: 'setLabel', constraint: { type: 'created', op: 0, index: 0 }, label: [0, 4.5, 0] },
    ]);
  });
});

describe('snap and hit on the turns of a Surface Sketch', () => {
  // The first line of the test sketch once more one turn on, 40 below on the screen.
  const turned: ScreenIndex = {
    ...INDEX,
    curves: [
      ...INDEX.curves,
      {
        name: LINE_1,
        turn: 1,
        screen: [
          { x: 0, y: 40 },
          { x: 100, y: 40 },
        ],
      },
    ],
  };

  it('snaps to a curve and hits it on the turn it is found on, where it is seen there', () => {
    expect(snap({ x: 30, y: 41 }, turned, toSketch, null)?.target).toEqual({ kind: 'curve', curve: LINE_1, turn: 1 });
    expect(hitTest({ x: 30, y: 41 }, turned, toSketch)).toEqual({
      kind: 'curve',
      name: LINE_1,
      turn: 1,
      position: [30, -40, 0],
    });
  });

  it('finds a curve as itself where it is as near on the main turn as on another', () => {
    expect(snap({ x: 30, y: 20 }, turned, toSketch, null)?.target).toEqual({ kind: 'free' });
    const touching: ScreenIndex = {
      ...turned,
      curves: [...INDEX.curves, { name: LINE_1, turn: 1, screen: INDEX.curves[0]?.screen ?? [] }],
    };
    expect(snap({ x: 30, y: 1 }, touching, toSketch, null)?.target).toEqual({ kind: 'curve', curve: LINE_1, turn: 0 });
  });
});

describe('relativeTo', () => {
  /** A quarter turn counterclockwise about the origin. */
  const quarter = { turn: 1, motion: [0, 1, 0, 0] as [number, number, number, number], label: null, clip: null };
  const seen: Snap = {
    position: [0, 10, 0],
    target: { kind: 'offered', offered: { type: 'intersection', curveA: 7, curveB: 8, turn: -1 }, turn: 2 },
    inference: { kind: 'parallel', curve: 4, turn: 1 },
    alignments: [{ axis: 'vertical', point: 3, turn: 0 }],
    paths: [{ curve: 6, turn: 3, straight: true }],
    guideOrigins: [[-5, 0, 0]],
  };

  it('moves the positions back by the motion of the turn and counts every object from the turn', () => {
    const relative = relativeTo(seen, quarter);
    expect(relative.position.map((v) => Math.round(v) + 0)).toEqual([10, 0, 0]);
    expect(relative.guideOrigins.map((origin) => origin.map((v) => Math.round(v) + 0))).toEqual([[0, 5, 0]]);
    // The turn between the two curves of a crossing is counted from the first already, and stays.
    expect(relative.target).toEqual({
      kind: 'offered',
      offered: { type: 'intersection', curveA: 7, curveB: 8, turn: -1 },
      turn: 1,
    });
    expect(relative.inference).toEqual({ kind: 'parallel', curve: 4, turn: 0 });
    expect(relative.alignments).toEqual([{ axis: 'vertical', point: 3, turn: -1 }]);
    expect(relative.paths).toEqual([{ curve: 6, turn: 2, straight: true }]);
  });

  it('leaves a free snap and an axis free, and the main turn as it is', () => {
    const free: Snap = { ...seen, target: { kind: 'free' }, inference: { kind: 'horizontal' } };
    const relative = relativeTo(free, quarter);
    expect([relative.target, relative.inference]).toEqual([{ kind: 'free' }, { kind: 'horizontal' }]);
    expect(relativeTo(seen, MAIN_TURN)).toEqual(seen);
  });
});
