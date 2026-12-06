import type { NameId, Revived, SketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type ConstraintKind, constraintOps } from './constraints';
import { lookupSketch, type ViewGeometry } from './sketch-model';
import { LINE_1, MODEL, TEST_OUTSIDE, TEST_SKETCH } from './sketch.fixture';

/** The curves of the sketch of the tests of smoothness, which meet at their ends as named. */
const SMOOTH = {
  /** A line from the end of `LINE_1` (point 2) to the start of the arc 8 (point 10). */
  line: 401,
  /** An arc from the end of the arc 8 (point 12) to the end of `splineB` (point 310). */
  arc: 402,
  /** A spline by control points from the end of `LINE_1` (point 2) to point 305. */
  splineA: 403,
  /** A spline by control points from point 305, where `splineA` ends, to point 310. */
  splineB: 404,
  /** A spline through points from point 305, where `splineA` ends. */
  through: 405,
  /** A fixed curve from point 305, where `splineA` ends, to the start of the arc 8 (point 10). */
  fixedA: 406,
  /** A fixed curve from the start of the arc 8 (point 10), where `fixedA` ends. */
  fixedB: 407,
  /** A closed spline by control points through the end of `LINE_1` (point 2), which has no ends. */
  loop: 408,
  /** A spline through points from point 309, where `through` ends. */
  throughB: 409,
  /** A closed spline through points through point 305, which has no ends. */
  ring: 410,
} as const;

/** The points the curves of `SMOOTH` add to the test sketch. */
const SMOOTH_POINTS: readonly NameId[] = [
  301, 302, 303, 304, 305, 306, 307, 308, 309, 310, 311, 312, 313, 314, 315, 316, 317,
];

/** A spline by control points of degree 3. */
function polygon(points: readonly NameId[], closed: boolean): ViewGeometry {
  return { type: 'controlPointSpline', points: [...points], degree: 3, closed, knots: null };
}

/** The geometry of each curve of `SMOOTH`. */
const SMOOTH_GEOMETRY: readonly (readonly [NameId, ViewGeometry])[] = [
  [SMOOTH.line, { type: 'line', start: 2, end: 10 }],
  [SMOOTH.arc, { type: 'arc', center: 301, start: 12, mid: 302, end: 310 }],
  [SMOOTH.splineA, polygon([2, 303, 304, 305], false)],
  [SMOOTH.splineB, polygon([305, 306, 307, 310], false)],
  [
    SMOOTH.through,
    {
      type: 'interpolatingSpline',
      points: [305, 308, 309],
      ends: { type: 'open', start: null, end: null },
      nodes: null,
    },
  ],
  [SMOOTH.fixedA, { type: 'fixedCurve', ends: [305, 10] }],
  [SMOOTH.fixedB, { type: 'fixedCurve', ends: [10, 311] }],
  [SMOOTH.loop, polygon([2, 312, 313, 311], true)],
  [
    SMOOTH.throughB,
    {
      type: 'interpolatingSpline',
      points: [309, 314, 315],
      ends: { type: 'open', start: null, end: null },
      nodes: null,
    },
  ],
  [SMOOTH.ring, { type: 'interpolatingSpline', points: [305, 316, 317], ends: { type: 'closed' }, nodes: null }],
];

/** The test sketch with the curves of `SMOOTH`. */
const SMOOTH_SKETCH: Revived<SketchView> = {
  ...TEST_SKETCH,
  points: [
    ...TEST_SKETCH.points,
    ...SMOOTH_POINTS.map((name) => ({
      name,
      position: [name, 0, 0] as const,
      defined: false,
      derivation: null,
      copy: null,
    })),
  ],
  entities: [
    ...TEST_SKETCH.entities,
    ...SMOOTH_GEOMETRY.map(([name, geometry]) => ({
      name,
      geometry,
      construction: false,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
    })),
  ],
};

/** The lookup of the sketch of the tests of smoothness, with the model before it. */
const SMOOTH_LOOKUP = lookupSketch(SMOOTH_SKETCH, TEST_OUTSIDE);

/** The operations of a kind on a selection of the sketch of the tests of smoothness, constraints as constraints. */
function smooth(kind: ConstraintKind, selection: readonly NameId[]) {
  return constraintOps(kind, selection, SMOOTH_LOOKUP).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
}

/** The reference to a name in an operation. */
function ref(name: NameId) {
  return { type: 'name', name } as const;
}

/** The levels of smoothness beyond tangency. */
const CONTINUITY = ['curvatureContinuous', 'g3'] as const;

/** Pairs of curves of the sketch that meet at an end and take G2 and G3. */
const CONTINUING_PAIRS: readonly (readonly [NameId, NameId])[] = [
  [LINE_1, SMOOTH.line],
  [8, SMOOTH.arc],
  [SMOOTH.splineA, LINE_1],
  [SMOOTH.arc, SMOOTH.splineB],
  [SMOOTH.splineA, SMOOTH.fixedA],
  [SMOOTH.splineA, SMOOTH.splineB],
];

describe('constraintOps of G2 and G3', () => {
  it('relates two lines, two arcs, or a spline by control points with a curve that continues it, as selected', () => {
    for (const kind of CONTINUITY) {
      for (const [a, b] of CONTINUING_PAIRS) {
        expect(smooth(kind, [a, b])).toEqual([{ type: kind, curveA: ref(a), curveB: ref(b) }]);
        expect(smooth(kind, [b, a])).toEqual([{ type: kind, curveA: ref(b), curveB: ref(a) }]);
      }
    }
  });

  it('relates no other pair', () => {
    for (const kind of CONTINUITY) {
      for (const selection of [
        // A line and an arc are never curvature continuous; a fixed curve takes it only from a spline.
        [SMOOTH.line, 8],
        [SMOOTH.line, SMOOTH.fixedA],
        [SMOOTH.fixedA, SMOOTH.fixedB],
        // A spline through points has its second and third derivatives at an end from all its points.
        [SMOOTH.splineA, SMOOTH.through],
        [SMOOTH.through, SMOOTH.throughB],
        // No common end: apart, a circle, a closed spline, a curve outside the sketch.
        [LINE_1, 4],
        [SMOOTH.splineA, 4],
        [SMOOTH.splineA, 6],
        [SMOOTH.splineA, SMOOTH.loop],
        [LINE_1, MODEL.line],
        // Not two curves.
        [LINE_1],
        [LINE_1, SMOOTH.line, SMOOTH.splineA],
        [2, SMOOTH.splineA],
      ]) {
        expect([kind, selection, smooth(kind, selection)]).toEqual([kind, selection, []]);
      }
    }
  });
});

describe('constraintOps of tangency at a common end', () => {
  it('relates a spline by control points or a fixed curve to a curve that continues it, as selected', () => {
    for (const [a, b] of [
      [SMOOTH.splineA, LINE_1],
      [SMOOTH.arc, SMOOTH.splineB],
      [SMOOTH.splineA, SMOOTH.fixedA],
      [SMOOTH.splineA, SMOOTH.splineB],
      [SMOOTH.fixedA, SMOOTH.line],
      [8, SMOOTH.fixedA],
    ] as const) {
      expect(smooth('tangent', [a, b])).toEqual([{ type: 'tangent', curveA: ref(a), curveB: ref(b) }]);
      expect(smooth('tangent', [b, a])).toEqual([{ type: 'tangent', curveA: ref(b), curveB: ref(a) }]);
    }
  });

  it('relates no two fixed curves, and no spline at no common end', () => {
    for (const selection of [
      [SMOOTH.fixedA, SMOOTH.fixedB],
      [SMOOTH.splineA, 4],
      [SMOOTH.splineA, 6],
      [SMOOTH.splineA, SMOOTH.loop],
      [SMOOTH.fixedB, LINE_1],
      // Two lines at a common end: neither has its tangent only at its ends, and neither is round.
      [LINE_1, SMOOTH.line],
    ]) {
      expect([selection, smooth('tangent', selection)]).toEqual([selection, []]);
    }
  });

  it('keeps the tangency of round curves anywhere, at a common end or not', () => {
    expect(smooth('tangent', [LINE_1, 6])).toEqual([{ type: 'tangent', curveA: ref(LINE_1), curveB: ref(6) }]);
    expect(smooth('tangent', [SMOOTH.arc, 8])).toEqual([{ type: 'tangent', curveA: ref(SMOOTH.arc), curveB: ref(8) }]);
  });
});

describe('constraintOps at an end of a spline through points', () => {
  it('makes it tangent to the curve it ends on, a line, a round curve or a spline, as selected', () => {
    for (const [a, b] of [
      // A line and round curves, wherever they lie: the kernel finds the end that lies on them.
      [SMOOTH.through, LINE_1],
      [SMOOTH.through, 6],
      [SMOOTH.through, 8],
      // Another spline through points.
      [SMOOTH.through, SMOOTH.throughB],
      // A spline by control points and a fixed curve at an end they share with it (point 305).
      [SMOOTH.through, SMOOTH.splineA],
      [SMOOTH.through, SMOOTH.fixedA],
      // A straight and a circular edge of the model.
      [SMOOTH.through, MODEL.line],
      [SMOOTH.through, MODEL.circle],
    ] as const) {
      expect(smooth('tangent', [a, b])).toEqual([{ type: 'tangent', curveA: ref(a), curveB: ref(b) }]);
      expect(smooth('tangent', [b, a])).toEqual([{ type: 'tangent', curveA: ref(b), curveB: ref(a) }]);
    }
  });

  it('makes it perpendicular to a line or a spline through points alone, as selected', () => {
    for (const [a, b] of [
      [SMOOTH.through, LINE_1],
      [SMOOTH.through, SMOOTH.throughB],
      [SMOOTH.through, MODEL.line],
    ] as const) {
      expect(smooth('perpendicular', [a, b])).toEqual([{ type: 'perpendicular', lineA: ref(a), lineB: ref(b) }]);
      expect(smooth('perpendicular', [b, a])).toEqual([{ type: 'perpendicular', lineA: ref(b), lineB: ref(a) }]);
    }
    for (const selection of [
      // Perpendicular relates straight directions.
      [SMOOTH.through, 6],
      [SMOOTH.through, 8],
      [SMOOTH.through, SMOOTH.splineA],
      [SMOOTH.through, SMOOTH.fixedA],
      [SMOOTH.through, MODEL.circle],
    ]) {
      expect([selection, smooth('perpendicular', selection)]).toEqual([selection, []]);
    }
  });

  it('relates it to no curve that has no direction for it, and nothing but a pair', () => {
    for (const kind of ['tangent', 'perpendicular'] as const) {
      for (const selection of [
        // A closed spline has no ends, as the spline or as the curve it would end on.
        [SMOOTH.ring, LINE_1],
        [SMOOTH.through, SMOOTH.ring],
        // A spline by control points and a fixed curve have their tangent only at their ends, which these do not share
        // with it.
        [SMOOTH.throughB, SMOOTH.splineA],
        [SMOOTH.through, SMOOTH.fixedB],
        [SMOOTH.through, SMOOTH.loop],
        // No ellipse, no curve of the model the sketch has no line or circle for, no face, no point.
        [SMOOTH.through, MODEL.ellipse],
        [SMOOTH.through, MODEL.spline],
        [SMOOTH.through, MODEL.helix],
        [SMOOTH.through, MODEL.face],
        [SMOOTH.through, MODEL.vertex],
        [SMOOTH.through, 305],
        // Not a pair.
        [SMOOTH.through],
        [SMOOTH.through, LINE_1, 4],
      ]) {
        expect([kind, selection, smooth(kind, selection)]).toEqual([kind, selection, []]);
      }
    }
  });
});
