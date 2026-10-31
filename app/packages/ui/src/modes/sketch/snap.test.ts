import { CURVE_PICK_RADIUS, POINT_PICK_RADIUS, type ScreenPoint } from '@purrametric/viewer/api';
import { describe, expect, it } from 'vitest';

import { CONSTRAINT_KINDS, type ConstraintKind, constraintOps } from './constraints';
import { type Candidate, chooseCandidate, placementOps } from './dimensions';
import { EMPTY_INDEX, type ScreenIndex } from './screen-index';
import { LINE_1, MODEL, MODEL_LOOKUP, TEST_LOOKUP } from './sketch.fixture';
import { hitTest, INFERENCE_PX, type ModelPick, snap, type ToSketch } from './snap';

/** A view looking straight at the sketch with one pixel per millimetre, y up. */
const toSketch: ToSketch = (at: ScreenPoint) => [at.x, -at.y, 0];

/** The test sketch's first line and its points as drawn by that view. */
const INDEX: ScreenIndex = {
  points: [
    { name: 1, screen: { x: 0, y: 0 }, position: [0, 0, 0] },
    { name: 2, screen: { x: 100, y: 0 }, position: [100, 0, 0] },
  ],
  curves: [
    {
      name: LINE_1,
      screen: [
        { x: 0, y: 0 },
        { x: 100, y: 0 },
      ],
    },
  ],
  midpoints: [{ line: LINE_1, screen: { x: 50, y: 0 }, position: [50, 0, 0] }],
  labels: [{ constraint: 13, box: { left: 60, top: -30, right: 80, bottom: -20 } }],
  // The origin 50 under point 1, its y axis up the screen.
  origin: { name: 50, screen: { x: 0, y: 0 }, ends: [{ x: 0, y: -26 }] },
};

describe('snap', () => {
  it('snaps to a point within the pixel distance', () => {
    expect(snap({ x: 100 - POINT_PICK_RADIUS + 1, y: 2 }, INDEX, toSketch, null)).toEqual({
      position: [100, 0, 0],
      target: { kind: 'point', point: 2 },
      inference: null,
    });
  });

  it('snaps to the first of two points at the same place', () => {
    const twins: ScreenIndex = {
      ...INDEX,
      points: [
        { name: 7, screen: { x: 30, y: 30 }, position: [30, -30, 0] },
        { name: 8, screen: { x: 30, y: 30 }, position: [30, -30, 0] },
      ],
    };
    expect(snap({ x: 31, y: 30 }, twins, toSketch, null)?.target).toEqual({ kind: 'point', point: 7 });
  });

  it('snaps to the middle of a line', () => {
    expect(snap({ x: 52, y: 3 }, INDEX, toSketch, null)?.target).toEqual({ kind: 'midpoint', line: LINE_1 });
  });

  it('snaps onto a curve at the nearest point of it', () => {
    expect(snap({ x: 30, y: CURVE_PICK_RADIUS - 1 }, INDEX, toSketch, null)).toEqual({
      position: [30, -0, 0],
      target: { kind: 'curve', curve: LINE_1 },
      inference: null,
    });
  });

  it('aligns a free position with the horizontal of the anchor', () => {
    const snapped = snap({ x: 200, y: -(40 + INFERENCE_PX - 1) }, INDEX, toSketch, [0, 40, 0]);
    expect(snapped).toEqual({ position: [200, 40, 0], target: { kind: 'free' }, inference: 'horizontal' });
  });

  it('aligns a free position with the vertical of the anchor', () => {
    expect(snap({ x: 3, y: -200 }, EMPTY_INDEX, toSketch, [0, 0, 0])?.inference).toBe('vertical');
  });

  it('leaves a position far from both axes free', () => {
    expect(snap({ x: 150, y: -150 }, INDEX, toSketch, [0, 0, 0])?.inference).toBeNull();
  });

  it('has no position where the view looks along the plane', () => {
    expect(snap({ x: 300, y: 300 }, INDEX, () => null, null)).toBeNull();
  });
});

/** A model with the vertex 200 at the screen point (100, 2) and the edge 201 along the screen row y = 40. */
const model: ModelPick = (at) =>
  Math.hypot(at.x - 100, at.y - 2) <= POINT_PICK_RADIUS
    ? { kind: 'point', name: MODEL.vertex, position: [100, -2, 0] }
    : Math.abs(at.y - 40) <= CURVE_PICK_RADIUS
      ? { kind: 'curve', name: MODEL.line, position: [at.x, -40, 0] }
      : { kind: 'face', name: MODEL.face, position: [at.x, -at.y, 0] };

describe('snap with the model before the sketch', () => {
  it('takes a point of the sketch before a vertex of the model', () => {
    expect(snap({ x: 100, y: 1 }, INDEX, toSketch, null, model)?.target).toEqual({ kind: 'point', point: 2 });
  });

  it('takes a vertex of the model before a curve of the sketch, at its position in the plane', () => {
    const index = { ...INDEX, points: [] };
    expect(snap({ x: 100, y: 2 }, index, toSketch, null, model)).toEqual({
      position: [100, -2, 0],
      target: { kind: 'point', point: MODEL.vertex },
      inference: null,
    });
  });

  it('takes a curve of the sketch before an edge of the model, and an edge before the free position', () => {
    expect(snap({ x: 30, y: 1 }, INDEX, toSketch, null, model)?.target).toEqual({ kind: 'curve', curve: LINE_1 });
    expect(snap({ x: 30, y: 41 }, INDEX, toSketch, null, model)?.target).toEqual({
      kind: 'curve',
      curve: MODEL.line,
    });
    expect(snap({ x: 30, y: 80 }, INDEX, toSketch, null, model)?.target).toEqual({ kind: 'free' });
  });
});

describe('hitTest', () => {
  it('finds vertices, edges and faces of the model after the sketch', () => {
    expect(hitTest({ x: 1, y: 1 }, INDEX, toSketch, model)).toEqual({ kind: 'point', name: 1 });
    expect(hitTest({ x: 30, y: 41 }, INDEX, toSketch, model)).toEqual({
      kind: 'curve',
      name: MODEL.line,
      position: [30, -40, 0],
    });
    expect(hitTest({ x: 30, y: 80 }, INDEX, toSketch, model)).toEqual({ kind: 'face', name: MODEL.face });
  });

  it('finds labels before points and points before curves', () => {
    expect(hitTest({ x: 70, y: -25 }, INDEX, toSketch)).toEqual({ kind: 'label', constraint: 13 });
    expect(hitTest({ x: 1, y: 1 }, INDEX, toSketch)).toEqual({ kind: 'point', name: 1 });
    expect(hitTest({ x: 30, y: 1 }, INDEX, toSketch)).toEqual({ kind: 'curve', name: LINE_1, position: [30, -0, 0] });
    expect(hitTest({ x: 30, y: 60 }, INDEX, toSketch)).toBeNull();
  });

  it('finds the origin by its axes, also where a point lies on it', () => {
    expect(hitTest({ x: 1, y: -15 }, INDEX, toSketch)).toEqual({ kind: 'point', name: 50 });
    expect(hitTest({ x: 0, y: 0 }, INDEX, toSketch)).toEqual({ kind: 'point', name: 1 });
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
      { type: 'midpoint', point: { type: 'name', name: 3 }, line: { type: 'name', name: LINE_1 } },
    ]);
    expect(constraints('concentric', [6, 8])).toEqual([
      { type: 'concentric', a: { type: 'name', name: 6 }, b: { type: 'name', name: 8 } },
    ]);
    expect(constraints('concentric', [6, LINE_1])).toEqual([]);
  });

  it('does not fix the origin, which is fixed', () => {
    expect(constraints('fix', [50, 2])).toEqual([]);
  });

  it('offers horizontal on lines and on two points', () => {
    expect(constraints('horizontal', [LINE_1, 4])).toEqual([
      { type: 'horizontalLine', line: { type: 'name', name: LINE_1 } },
      { type: 'horizontalLine', line: { type: 'name', name: 4 } },
    ]);
    expect(constraints('vertical', [1, 3])).toEqual([
      { type: 'verticalPoints', a: { type: 'name', name: 1 }, b: { type: 'name', name: 3 } },
    ]);
    expect(constraints('horizontal', [1, LINE_1])).toEqual([]);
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

/** The operations of a kind on a selection that may hold objects of the model, constraints as constraints. */
function withModel(kind: ConstraintKind, selection: readonly number[]) {
  return constraintOps(kind, selection, MODEL_LOOKUP).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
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

  it('makes a point coincident with a vertex, which stays', () => {
    for (const selection of [
      [3, MODEL.vertex],
      [MODEL.vertex, 3],
    ]) {
      expect(withModel('coincident', selection)).toEqual([
        { type: 'mergePoints', keep: { type: 'name', name: MODEL.vertex }, remove: { type: 'name', name: 3 } },
      ]);
    }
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

/** The candidates of a line from (0, 0) to (4, 3): aligned, horizontal and vertical, as the kernel offers them. */
const LINE_CANDIDATES: readonly Candidate[] = (
  ['pointPointDistance', 'horizontalDistance', 'verticalDistance'] as const
).map((type, i) => ({
  constraint: { type, a: 1, b: 2, value: [5, 4, 3][i] ?? 0 },
  dimension: {
    value: [5, 4, 3][i] ?? 0,
    geometry: {
      type: 'linear',
      a: [0, 0],
      b: [4, 3],
      axis: [null, [1, 0] as [number, number], [0, 1] as [number, number]][i] ?? null,
    },
    anchor: [2, 1.5],
    label: null,
  },
}));

/** The angle of 90° at (0, 0) from the x axis counterclockwise, and its supplement, of lines 1000 and 4. */
const ANGLE_CANDIDATES: readonly Candidate[] = [false, true].map((supplementary) => ({
  constraint: { type: 'angle', lineA: LINE_1, lineB: 4, value: Math.PI / 2, supplementary },
  dimension: {
    value: Math.PI / 2,
    geometry: { type: 'angular', vertex: [0, 0], from: [1, 0], sweep: supplementary ? -Math.PI / 2 : Math.PI / 2 },
    anchor: [0, 0],
    label: null,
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
      { type: 'setLabel', constraint: { type: 'created', op: 0, index: 0 }, label: [0, 4.5] },
    ]);
  });
});
