import type { CurveImageKind } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import {
  directionsAt,
  directionsOf,
  directionsOn,
  leavingCurves,
  leavingInSpace,
  leavingPoint,
  NEAREST_LINES,
  nearestLines,
  pathsOf,
} from './guides';
import { lookupSketch } from './sketch-model';
import {
  LINE_1,
  MODEL,
  MODEL_LOOKUP,
  ROUND_LOOKUP,
  SURFACE_LOOKUP,
  TEST_LOOKUP,
  TEST_OUTSIDE,
  TEST_SKETCH,
} from './sketch.fixture';

/** An object of the sketch on the main turn. */
const main = (name: number) => ({ name, turn: 0 });

describe('directionsAt', () => {
  it('offers along and across a line at the point', () => {
    expect(directionsAt(main(1), TEST_LOOKUP)).toEqual([
      { inference: { kind: 'parallel', curve: LINE_1, turn: 0 }, direction: [1, 0] },
      { inference: { kind: 'perpendicular', curve: LINE_1, turn: 0 }, direction: [-0, 1] },
    ]);
  });

  it('offers nothing of a line or of a point on a curve that a preview adds', () => {
    // The line 1000 at point 1 as what a preview adds: a relation to it would name what the sketch does not hold.
    expect(directionsAt(main(1), lookupSketch({ ...TEST_SKETCH, previewed: [LINE_1] }))).toEqual([]);
    // Point 3 held on the circle 6 by a constraint 15: its tangent and its radius there, unless the preview adds the
    // constraint. The line 4, which ends at the point, offers its own directions either way.
    const held = {
      ...TEST_SKETCH,
      constraints: [
        ...TEST_SKETCH.constraints,
        { name: 15, constraint: { type: 'pointOnCurve', point: 3, curve: 6 } as const, dimension: null },
      ],
    };
    const kinds = (previewed: readonly number[]) =>
      directionsAt(main(3), lookupSketch({ ...held, previewed })).map(({ inference }) => inference.kind);
    expect(kinds([])).toEqual(['parallel', 'perpendicular', 'tangent', 'perpendicular']);
    expect(kinds([15])).toEqual(['parallel', 'perpendicular']);
  });

  it('offers the tangent and the radius of an arc that ends at the point, and nothing at its middle', () => {
    const sketch = {
      ...TEST_SKETCH,
      points: [
        { name: 20, position: [0, 0, 0] as const, defined: false, derivation: null, copy: null, instance: null },
        { name: 21, position: [5, 0, 0] as const, defined: false, derivation: null, copy: null, instance: null },
        { name: 22, position: [0, 5, 0] as const, defined: false, derivation: null, copy: null, instance: null },
        { name: 23, position: [-5, 0, 0] as const, defined: false, derivation: null, copy: null, instance: null },
      ],
      entities: [
        {
          name: 30,
          geometry: { type: 'arc', center: 20, start: 21, mid: 22, end: 23 } as const,
          construction: false,
          defined: false,
          polylines: [new Float32Array()],
          derivation: null,
          copy: null,
          instance: null,
        },
      ],
    };
    const lookup = lookupSketch(sketch);
    const [tangent, radius] = directionsAt(main(21), lookup);
    expect(tangent?.inference).toEqual({ kind: 'tangent', curve: 30, turn: 0 });
    expect(tangent?.direction[0]).toBeCloseTo(0);
    expect(tangent?.direction[1]).toBeCloseTo(1);
    expect(radius?.inference).toEqual({ kind: 'perpendicular', curve: 30, turn: 0 });
    expect(radius?.direction[0]).toBeCloseTo(1);
    expect(radius?.direction[1]).toBeCloseTo(0);
    expect(directionsAt(main(22), lookup)).toEqual([]);
  });

  it('offers nothing at a point no curve ends at', () => {
    expect(directionsAt(main(9999), TEST_LOOKUP)).toEqual([]);
  });
});

/** A half circle of radius 5 around the origin from (5, 0) over (0, 5) to (-5, 0), and a line from (10, 10) to (20, 10). */
const ARC_AND_LINE = lookupSketch({
  ...TEST_SKETCH,
  points: [
    { name: 20, position: [0, 0, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 21, position: [5, 0, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 22, position: [0, 5, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 23, position: [-5, 0, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 24, position: [10, 10, 0], defined: false, derivation: null, copy: null, instance: null },
    { name: 25, position: [20, 10, 0], defined: false, derivation: null, copy: null, instance: null },
  ],
  entities: [
    {
      name: 30,
      geometry: { type: 'arc', center: 20, start: 21, mid: 22, end: 23 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
      instance: null,
    },
    {
      name: 31,
      geometry: { type: 'line', start: 24, end: 25 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
      instance: null,
    },
    {
      name: 32,
      geometry: { type: 'circle', center: 20, radius: 5 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
      instance: null,
    },
  ],
  constraints: [{ name: 40, constraint: { type: 'pointOnCurve', point: 25, curve: 32 }, dimension: null }],
});

describe('directionsOn', () => {
  it('offers the tangent and the radius at any place of a circle or an arc', () => {
    for (const curve of [30, 32]) {
      const [tangent, radius, ...others] = directionsOn(main(curve), [3, 4, 0], ARC_AND_LINE);
      expect(others).toEqual([]);
      expect(tangent?.inference).toEqual({ kind: 'tangent', curve, turn: 0 });
      expect(tangent?.direction[0]).toBeCloseTo(-0.8);
      expect(tangent?.direction[1]).toBeCloseTo(0.6);
      expect(radius?.inference).toEqual({ kind: 'perpendicular', curve, turn: 0 });
      expect(radius?.direction[0]).toBeCloseTo(0.6);
      expect(radius?.direction[1]).toBeCloseTo(0.8);
    }
  });

  it('offers along and across on a line', () => {
    expect(directionsOn(main(31), [15, 10, 0], ARC_AND_LINE).map((d) => d.inference.kind)).toEqual([
      'parallel',
      'perpendicular',
    ]);
  });

  it('follows what a curve outside the sketch becomes in it, and offers nothing it does not know', () => {
    const seen = (curve: number, image: CurveImageKind) =>
      directionsOn(main(curve), [5, 0, 0], lookupSketch(TEST_SKETCH, TEST_OUTSIDE, new Map([[curve, image]])));
    expect(seen(MODEL.circle, { type: 'round', center: [0, 0, 0] })).toEqual([
      { inference: { kind: 'tangent', curve: MODEL.circle, turn: 0 }, direction: [-0, 1] },
      { inference: { kind: 'perpendicular', curve: MODEL.circle, turn: 0 }, direction: [1, 0] },
    ]);
    // A line, and a circle seen edge-on, which is one: along it and across it, and no tangent.
    for (const curve of [MODEL.line, MODEL.circle]) {
      expect(seen(curve, { type: 'line', direction: [0, 1, 0] })).toEqual([
        { inference: { kind: 'parallel', curve, turn: 0 }, direction: [0, 1] },
        { inference: { kind: 'perpendicular', curve, turn: 0 }, direction: [-1, 0] },
      ]);
    }
    // A circle in a tilted plane is an ellipse, whose tangent is not across its radius and which takes no such relation.
    expect(seen(MODEL.circle, { type: 'ellipse' })).toEqual([]);
    expect(directionsOn(main(MODEL.ellipse), [5, 0, 0], MODEL_LOOKUP)).toEqual([]);
    expect(directionsOn(main(MODEL.circle), [5, 0, 0], MODEL_LOOKUP)).toEqual([]);
  });
});

describe('directionsAt on a point kept on a curve', () => {
  it('offers the directions of the curve the point is kept on', () => {
    const kinds = directionsAt(main(25), ARC_AND_LINE).map((d) => d.inference);
    expect(kinds).toContainEqual({ kind: 'tangent', curve: 32, turn: 0 });
    expect(kinds).toContainEqual({ kind: 'perpendicular', curve: 32, turn: 0 });
    expect(kinds).toContainEqual({ kind: 'parallel', curve: 31, turn: 0 });
  });
});

/** A row of the screen as a curve. */
const row = (name: number, y: number) => ({
  name,
  turn: 0,
  screen: [
    { x: 0, y },
    { x: 100, y },
  ],
});

describe('leavingPoint', () => {
  it('runs on from the end of a line or an arc, away from it', () => {
    expect(leavingPoint(main(24), ARC_AND_LINE)).toEqual({
      curve: 31,
      turn: 0,
      direction: [-1, -0],
      fixed: true,
    });
    const atArc = leavingPoint(main(21), ARC_AND_LINE);
    expect(atArc?.curve).toBe(30);
    expect(atArc?.fixed).toBe(true);
    expect(atArc?.direction[1]).toBeCloseTo(-1);
  });

  it('offers nothing for a point on no curve', () => {
    expect(leavingPoint(main(20), ARC_AND_LINE)).toBeNull();
    expect(leavingPoint(main(9999), ARC_AND_LINE)).toBeNull();
  });
});

describe('leavingInSpace', () => {
  // The quarter from (5, 0, 1) over its middle to (0, 0, 6) about (0, 0, 1), across the y axis, and a line up from its
  // end.
  const at = {
    40: [0, 0, 1],
    41: [5, 0, 1],
    42: [Math.sqrt(12.5), 0, 1 + Math.sqrt(12.5)],
    43: [0, 0, 6],
    44: [3, 4, 6],
  };
  const [bare] = ARC_AND_LINE.sketch.entities;
  if (!bare) {
    throw new Error('the sketch has an arc');
  }
  const lookup = lookupSketch({
    ...ARC_AND_LINE.sketch,
    points: Object.entries(at).map(([name, [x = 0, y = 0, z = 0]]) => ({
      name: Number(name),
      position: [x, y, z],
      defined: false,
      derivation: null,
      copy: null,
      instance: null,
    })),
    entities: [
      { ...bare, name: 50, geometry: { type: 'arc', center: 40, start: 41, mid: 42, end: 43 } },
      { ...bare, name: 51, geometry: { type: 'line', start: 44, end: 40 } },
    ],
  });

  it('runs on from either end of an arc or a line, away from it', () => {
    const cases = [
      { point: 41, curve: 50, direction: [0, 0, -1] },
      { point: 43, curve: 50, direction: [-1, 0, 0] },
      { point: 40, curve: 51, direction: [-3 / Math.sqrt(50), -4 / Math.sqrt(50), -5 / Math.sqrt(50)] },
    ];
    for (const { point, curve, direction } of cases) {
      const leaving = leavingInSpace(point, lookup);
      expect(leaving?.curve).toBe(curve);
      direction.forEach((component, axis) => {
        expect(leaving?.direction[axis]).toBeCloseTo(component);
      });
    }
  });

  it('starts nowhere but at an end', () => {
    expect(leavingInSpace(42, lookup)).toBeNull();
    expect(leavingInSpace(9999, lookup)).toBeNull();
  });
});

describe('leavingCurves', () => {
  it('runs along the curve either way', () => {
    const leaving = leavingCurves([main(32)], [3, 4, 0], ARC_AND_LINE);
    expect(leaving?.curve).toBe(32);
    expect(leaving?.fixed).toBe(false);
    expect(leaving?.direction[0]).toBeCloseTo(-0.8);
  });

  it('takes the first curve that has a tangent, and none without', () => {
    expect(leavingCurves([main(9999), main(31)], [15, 10, 0], ARC_AND_LINE)?.curve).toBe(31);
    expect(leavingCurves([main(9999)], [15, 10, 0], ARC_AND_LINE)).toBeNull();
  });
});

describe('nearestLines', () => {
  const lines = lookupSketch({
    ...TEST_SKETCH,
    entities: [1, 2, 3, 4].map((name) => ({
      name,
      geometry: { type: 'line' as const, start: 1, end: 2 },
      construction: false,
      defined: false,
      polylines: [new Float32Array()],
      derivation: null,
      copy: null,
      instance: null,
    })),
  });

  it('takes the lines nearest to the pointer, nearest first, at most so many', () => {
    const curves = [row(1, 400), row(2, 10), row(3, 30), row(4, 20)];
    const near = nearestLines(curves, { x: 50, y: 0 }, lines).map(({ name }) => name);
    expect(near).toHaveLength(NEAREST_LINES);
    expect(near).toEqual([2, 4, 3]);
  });

  it('passes over a curve that is no line, and one not on the screen', () => {
    const curves = [row(9999, 5), { name: 1, turn: 0, screen: [null, null] }];
    expect(nearestLines(curves, { x: 50, y: 0 }, lines)).toEqual([]);
  });
});

describe('pathsOf', () => {
  it('goes on from both ends of a line, away from it', () => {
    const paths = pathsOf(ARC_AND_LINE).filter(({ curve }) => curve === 31);
    expect(paths).toEqual([
      { curve: 31, turn: 0, straight: true, origin: [20, 10, 0], direction: [1, 0] },
      { curve: 31, turn: 0, straight: true, origin: [10, 10, 0], direction: [-1, -0] },
    ]);
  });

  it('goes on from both ends of an arc along its tangent, away from it', () => {
    const paths = pathsOf(ARC_AND_LINE).filter(({ curve }) => curve === 30);
    expect(paths).toHaveLength(2);
    // At (5, 0) the arc leaves upwards, towards its middle: the path goes down. At (-5, 0) as well.
    for (const { direction, straight } of paths) {
      expect(straight).toBe(false);
      expect(direction[0]).toBeCloseTo(0);
      expect(direction[1]).toBeCloseTo(-1);
    }
  });

  it('offers none of a circle, and none of what a preview shows', () => {
    expect(pathsOf(ARC_AND_LINE).some(({ curve }) => curve === 32)).toBe(false);
    const previewed = lookupSketch({ ...ARC_AND_LINE.sketch, previewed: [31] });
    expect(pathsOf(previewed).some(({ curve }) => curve === 31)).toBe(false);
  });
});

describe('directionsOf', () => {
  it('reads the direction of a line of the sketch as it lies now', () => {
    const directions = directionsOf([{ name: LINE_1, turn: 0, direction: [0, 1] }], TEST_LOOKUP);
    expect(directions[0]).toEqual({ inference: { kind: 'parallel', curve: LINE_1, turn: 0 }, direction: [1, 0] });
  });

  it('keeps the remembered direction of a line outside the sketch', () => {
    const directions = directionsOf([{ name: MODEL.line, turn: 0, direction: [0, 1] }], MODEL_LOOKUP);
    expect(directions[0]).toEqual({ inference: { kind: 'parallel', curve: MODEL.line, turn: 0 }, direction: [0, 1] });
    expect(directions[1]?.inference).toEqual({ kind: 'perpendicular', curve: MODEL.line, turn: 0 });
  });

  it('offers nothing for a line that is gone', () => {
    expect(directionsOf([{ name: 9999, turn: 0, direction: [1, 0] }], TEST_LOOKUP)).toEqual([]);
  });
});

/** A direction with each part rounded to a whole number, and no negative zero, for comparing turned directions. */
const whole = ([x, y]: readonly [number, number]) => [Math.round(x) + 0, Math.round(y) + 0];

describe('the guides on the turns of a Surface Sketch', () => {
  it('turns the directions at a point found on another turn, and relates them to the copies there', () => {
    const along = directionsAt({ name: 1, turn: 1 }, ROUND_LOOKUP);
    expect(along.map(({ inference }) => inference)).toEqual([
      { kind: 'parallel', curve: LINE_1, turn: 1 },
      { kind: 'perpendicular', curve: LINE_1, turn: 1 },
    ]);
    // A quarter turn on: along +x becomes along +y, across it along -x.
    expect(along.map(({ direction }) => whole(direction))).toEqual([
      [0, 1],
      [-1, 0],
    ]);
    expect(directionsAt({ name: 1, turn: -1 }, ROUND_LOOKUP).map(({ direction }) => whole(direction))).toEqual([
      [0, -1],
      [1, 0],
    ]);
  });

  it('offers no direction on a turn that is not shown', () => {
    expect(directionsAt({ name: 1, turn: 2 }, ROUND_LOOKUP)).toEqual([]);
    expect(directionsOn({ name: LINE_1, turn: 2 }, [0, 0, 0], ROUND_LOOKUP)).toEqual([]);
    expect(directionsAt({ name: 1, turn: 1 }, TEST_LOOKUP)).toEqual([]);
  });

  it('reads the tangent of a circle where the position on its turn lies on the circle itself', () => {
    // The circle 6 around (20, 0) with radius 3 lies around (0, 20) one turn on; (23, 0) on it is seen at (0, 23).
    const [tangent] = directionsOn({ name: 6, turn: 1 }, [0, 23, 0], ROUND_LOOKUP);
    expect(tangent?.inference).toEqual({ kind: 'tangent', curve: 6, turn: 1 });
    expect(whole(tangent?.direction ?? [0, 0])).toEqual([-1, 0]);
  });

  it('turns a remembered line with the turn it was touched on, and drops it once that turn is not shown', () => {
    const [along] = directionsOf([{ name: LINE_1, turn: -1, direction: [1, 0] }], ROUND_LOOKUP);
    expect(along?.inference).toEqual({ kind: 'parallel', curve: LINE_1, turn: -1 });
    expect(whole(along?.direction ?? [0, 0])).toEqual([0, -1]);
    expect(directionsOf([{ name: LINE_1, turn: 3, direction: [1, 0] }], ROUND_LOOKUP)).toEqual([]);
  });

  it('offers the paths on every turn shown, moved with the turn, and none of the copies the kernel made', () => {
    const paths = pathsOf(SURFACE_LOOKUP);
    // Two lines and an arc, two ends each, on three turns.
    expect(paths).toHaveLength(18);
    expect(paths.some(({ curve }) => curve === 61)).toBe(false);
    expect(paths.filter(({ curve }) => curve === LINE_1)).toEqual(
      [0, -1, 1].flatMap((turn) => [
        { curve: LINE_1, turn, straight: true, origin: [10 + 40 * turn, 0, 0], direction: [1, 0] },
        { curve: LINE_1, turn, straight: true, origin: [40 * turn, 0, 0], direction: [-1, -0] },
      ]),
    );
    const onRound = pathsOf(ROUND_LOOKUP).find(({ curve, turn }) => curve === LINE_1 && turn === 1);
    expect(onRound?.origin).toEqual([0, 10, 0]);
    expect(whole(onRound?.direction ?? [0, 0])).toEqual([0, 1]);
  });

  it('leaves the end of a line on its turn along the turned path, and a circle on its turn along its tangent', () => {
    const fromEnd = leavingPoint({ name: 2, turn: 1 }, ROUND_LOOKUP);
    expect([fromEnd?.curve, fromEnd?.turn, fromEnd?.fixed]).toEqual([LINE_1, 1, true]);
    expect(whole(fromEnd?.direction ?? [0, 0])).toEqual([0, 1]);
    const onCircle = leavingCurves([{ name: 6, turn: 1 }], [0, 23, 0], ROUND_LOOKUP);
    expect([onCircle?.curve, onCircle?.turn, onCircle?.fixed]).toEqual([6, 1, false]);
    expect(whole(onCircle?.direction ?? [0, 0])).toEqual([-1, 0]);
    expect(leavingPoint({ name: 2, turn: 4 }, ROUND_LOOKUP)).toBeNull();
  });

  it('takes the nearest lines with the turns they are drawn on', () => {
    const curves = [
      { ...row(LINE_1, 30), turn: 1 },
      { ...row(LINE_1, 10), turn: -1 },
      { ...row(4, 20), turn: 0 },
    ];
    expect(nearestLines(curves, { x: 50, y: 0 }, TEST_LOOKUP).map(({ name, turn }) => [name, turn])).toEqual([
      [LINE_1, -1],
      [4, 0],
      [LINE_1, 1],
    ]);
  });
});
