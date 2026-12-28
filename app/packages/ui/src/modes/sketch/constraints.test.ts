import type { CurveImageKind, NameId, Revived, SketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { type ConstraintKind, constraintOps } from './constraints';
import { curveEnds, lookupSketch, type ViewGeometry } from './sketch-model';
import { LINE_1, MODEL, PARALLEL, TEST_OUTSIDE, TEST_SKETCH, withOwnOffset } from './sketch.fixture';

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
      instance: null,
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
      instance: null,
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
  [8, SMOOTH.fixedA],
];

describe('constraintOps of G2 and G3', () => {
  it('relates two curves of which one can be bent as the other is at the end they share, as selected', () => {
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
        // An arc is never straight as a line is, and a fixed curve can be bent no more than a line.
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

  it('relates a fixed curve to a line or an arc with a point held on it, and not to one that only passes it', () => {
    // The end of `LINE_1` (point 2) held on the fixed curve `fixedB`, which it shares no end with; the middle of the
    // arc `arc` (point 302) at a fraction of it.
    const held = lookupSketch(
      {
        ...SMOOTH_SKETCH,
        constraints: [
          ...SMOOTH_SKETCH.constraints,
          { name: 501, constraint: { type: 'pointOnCurve', point: 2, curve: SMOOTH.fixedB }, dimension: null },
          {
            name: 502,
            constraint: { type: 'curveFraction', point: 302, curve: SMOOTH.fixedB, value: 0.5 },
            dimension: null,
          },
        ],
      },
      TEST_OUTSIDE,
    );
    const tangent = (selection: readonly NameId[]) =>
      constraintOps('tangent', selection, held).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
    for (const [a, b] of [
      [LINE_1, SMOOTH.fixedB],
      [SMOOTH.arc, SMOOTH.fixedB],
    ] as const) {
      expect(tangent([a, b])).toEqual([{ type: 'tangent', curveA: ref(a), curveB: ref(b) }]);
      expect(tangent([b, a])).toEqual([{ type: 'tangent', curveA: ref(b), curveB: ref(a) }]);
      // Without the constraints the sketch puts no point on both.
      expect(smooth('tangent', [a, b])).toEqual([]);
    }
    // The line 4 has no point on the fixed curve; a point on it is no level of curvature.
    expect(tangent([4, SMOOTH.fixedB])).toEqual([]);
    for (const kind of CONTINUITY) {
      expect(constraintOps(kind, [LINE_1, SMOOTH.fixedB], held)).toEqual([]);
    }
  });

  it('keeps the tangency of round curves anywhere, at a common end or not', () => {
    expect(smooth('tangent', [LINE_1, 6])).toEqual([{ type: 'tangent', curveA: ref(LINE_1), curveB: ref(6) }]);
    expect(smooth('tangent', [SMOOTH.arc, 8])).toEqual([{ type: 'tangent', curveA: ref(SMOOTH.arc), curveB: ref(8) }]);
  });
});

/** The constraint that holds two curves at a right angle. */
const across = (a: NameId, b: NameId) => ({ type: 'perpendicular', curveA: ref(a), curveB: ref(b) });

/** The constraint that holds a point on a curve. */
const on = (point: NameId, curve: NameId) => ({ type: 'pointOnCurve', point: ref(point), curve: ref(curve) });

describe('constraintOps of a point on a spline', () => {
  const SPLINES = [SMOOTH.splineA, SMOOTH.through, SMOOTH.loop, SMOOTH.ring];

  it('holds points on a spline of either kind, open or closed, as selected', () => {
    for (const spline of SPLINES) {
      expect(smooth('pointOnCurve', [1, spline])).toEqual([on(1, spline)]);
      expect(smooth('pointOnCurve', [spline, 1, 3])).toEqual([on(1, spline), on(3, spline)]);
    }
  });

  it('takes one curve, and no other relation of a point', () => {
    for (const spline of SPLINES) {
      expect(smooth('pointOnCurve', [1, spline, LINE_1])).toEqual([]);
      expect(smooth('pointOnCurve', [spline])).toEqual([]);
      expect(smooth('midpoint', [1, spline])).toEqual([]);
      expect(smooth('coincident', [1, spline])).toEqual([]);
    }
  });
});

describe('constraintOps of a line across a curve', () => {
  it('relates a line to a circle or an arc, of the sketch or outside it, wherever it lies', () => {
    for (const round of [6, 8, SMOOTH.arc, MODEL.circle]) {
      expect(smooth('perpendicular', [LINE_1, round])).toEqual([across(LINE_1, round)]);
      expect(smooth('perpendicular', [round, LINE_1])).toEqual([across(LINE_1, round)]);
    }
    // An edge that cannot move, and a circle of the sketch that can.
    expect(smooth('perpendicular', [MODEL.line, 6])).toEqual([across(MODEL.line, 6)]);
  });

  it('relates a line to each of several round curves, and to those alone', () => {
    expect(smooth('perpendicular', [6, LINE_1, MODEL.circle])).toEqual([
      across(LINE_1, 6),
      across(LINE_1, MODEL.circle),
    ]);
    // Of an edge and a circle of the model neither gives way.
    expect(smooth('perpendicular', [MODEL.line, MODEL.circle, 6])).toEqual([across(MODEL.line, 6)]);
    for (const selection of [
      [6, 8],
      [LINE_1, 4, 6],
      [LINE_1, 6, 3],
      [LINE_1, 6, SMOOTH.splineA],
      [LINE_1, MODEL.ellipse],
    ]) {
      expect([selection, smooth('perpendicular', selection)]).toEqual([selection, []]);
    }
  });

  it('is offered once', () => {
    const constraint = { type: 'perpendicular', curveA: 6, curveB: LINE_1 } as const;
    const constraints = [...SMOOTH_SKETCH.constraints, { name: 501, constraint, dimension: null }];
    const related = lookupSketch({ ...SMOOTH_SKETCH, constraints }, TEST_OUTSIDE);
    expect(constraintOps('perpendicular', [LINE_1, 6], related)).toEqual([]);
    expect(constraintOps('perpendicular', [LINE_1, 6, 8], related)).toHaveLength(1);
  });

  it('relates a line to a curve that has a direction only where the two meet', () => {
    const { constraints } = SMOOTH_SKETCH;
    const constraint = { type: 'pointOnCurve', point: 2, curve: SMOOTH.fixedB } as const;
    const held = lookupSketch(
      { ...SMOOTH_SKETCH, constraints: [...constraints, { name: 501, constraint, dimension: null }] },
      TEST_OUTSIDE,
    );
    for (const [line, curve] of [
      [LINE_1, SMOOTH.splineA],
      [SMOOTH.line, SMOOTH.fixedA],
      [LINE_1, SMOOTH.fixedB],
    ] as const) {
      const made = [{ type: 'addConstraint', constraint: across(line, curve) }];
      expect(constraintOps('perpendicular', [line, curve], held)).toEqual(made);
      expect(constraintOps('perpendicular', [curve, line], held)).toEqual(made);
    }
    // At no common point there is no direction to stand across.
    for (const selection of [
      [4, SMOOTH.splineA],
      [LINE_1, SMOOTH.loop],
      [LINE_1, SMOOTH.fixedB],
    ]) {
      expect([selection, smooth('perpendicular', selection)]).toEqual([selection, []]);
    }
  });
});

describe('constraintOps at an end of a spline through points', () => {
  it('does not offer the same direction twice through the handle leg of a spline', () => {
    const leg = 501;
    const point = 318;
    const entities: Revived<SketchView>['entities'] = SMOOTH_SKETCH.entities.map((entity) =>
      entity.name === SMOOTH.through && entity.geometry.type === 'interpolatingSpline'
        ? { ...entity, geometry: { ...entity.geometry, ends: { type: 'open', start: point, end: null } } }
        : entity.name === SMOOTH.line
          ? { ...entity, geometry: { type: 'line', start: 2, end: 305 } }
          : entity,
    );
    const lookup = lookupSketch(
      {
        ...SMOOTH_SKETCH,
        points: [
          ...SMOOTH_SKETCH.points,
          { name: point, position: [307, 0, 0], defined: false, derivation: null, copy: null, instance: null },
        ],
        entities: [
          ...entities,
          {
            name: leg,
            geometry: { type: 'line', start: point, end: 305 },
            construction: true,
            defined: false,
            polylines: [],
            derivation: null,
            copy: null,
            instance: null,
          },
        ],
        constraints: [
          ...SMOOTH_SKETCH.constraints,
          { name: 502, constraint: { type: 'tangent', curveA: leg, curveB: SMOOTH.line }, dimension: null },
        ],
      },
      TEST_OUTSIDE,
    );
    for (const names of [
      [SMOOTH.through, SMOOTH.line],
      [SMOOTH.line, SMOOTH.through],
    ]) {
      expect(constraintOps('tangent', names, lookup)).toEqual([]);
      expect(constraintOps('perpendicular', names, lookup)).toHaveLength(1);
    }
    expect(constraintOps('tangent', [SMOOTH.through, LINE_1], lookup)).toHaveLength(1);
  });

  it('makes it tangent or perpendicular to the curve it ends on, a line, a round curve or a spline, as selected', () => {
    for (const [a, b] of [
      // A line and round curves, wherever they lie: the kernel finds the end that lies on them.
      [SMOOTH.through, LINE_1],
      [SMOOTH.through, 6],
      [SMOOTH.through, 8],
      // Another spline through points.
      [SMOOTH.through, SMOOTH.throughB],
      // A spline by control points at an end they share (point 305).
      [SMOOTH.through, SMOOTH.splineA],
      // A fixed curve, at an end they share or wherever else the spline ends on it.
      [SMOOTH.through, SMOOTH.fixedA],
      [SMOOTH.through, SMOOTH.fixedB],
      // A straight and a circular edge of the model, and the curves of the model the sketch takes as they are: a
      // spline of an earlier sketch and a construction curve.
      [SMOOTH.through, MODEL.line],
      [SMOOTH.through, MODEL.circle],
      [SMOOTH.through, MODEL.spline],
      [SMOOTH.through, MODEL.helix],
    ] as const) {
      for (const type of ['tangent', 'perpendicular'] as const) {
        expect(smooth(type, [a, b])).toEqual([{ type, curveA: ref(a), curveB: ref(b) }]);
        expect(smooth(type, [b, a])).toEqual([{ type, curveA: ref(b), curveB: ref(a) }]);
      }
    }
  });

  it('relates an arc of a 3D sketch to a curve that shares an end with it alone', () => {
    const spatial = lookupSketch({ ...SMOOTH_SKETCH, space: 'spatial' }, TEST_OUTSIDE);
    const ends = (name: NameId): readonly NameId[] => {
      const geometry = spatial.entity(name)?.geometry;
      return geometry === undefined ? [] : (curveEnds(geometry) ?? []);
    };
    const others = [LINE_1, SMOOTH.line, 8, SMOOTH.through, SMOOTH.throughB].filter((name) => name !== SMOOTH.arc);
    const meeting = others.filter((name) => ends(name).some((end) => ends(SMOOTH.arc).includes(end)));
    // Both kinds of pair are among them.
    expect(meeting.length).toBeGreaterThan(0);
    expect(meeting.length).toBeLessThan(others.length);
    for (const other of others) {
      const selection = [SMOOTH.arc, other];
      expect([other, smooth('tangent', selection).length]).toEqual([other, 1]);
      expect([other, constraintOps('tangent', selection, spatial).length]).toEqual([
        other,
        meeting.includes(other) ? 1 : 0,
      ]);
      const rightAngles = constraintOps('perpendicular', selection, spatial).length;
      // Two arcs are no line and a curve.
      const hasLine = spatial.entity(other)?.geometry.type !== 'arc';
      expect([other, rightAngles]).toEqual([other, meeting.includes(other) && hasLine ? 1 : 0]);
    }
  });

  it('makes it tangent to an elliptical edge of the model in a 3D sketch alone, which takes the edge as it is', () => {
    const selection = [SMOOTH.through, MODEL.ellipse];
    expect(smooth('tangent', selection)).toEqual([]);
    const spatial = lookupSketch({ ...SMOOTH_SKETCH, space: 'spatial' }, TEST_OUTSIDE);
    expect(constraintOps('tangent', selection, spatial)).toEqual([
      {
        type: 'addConstraint',
        constraint: { type: 'tangent', curveA: ref(SMOOTH.through), curveB: ref(MODEL.ellipse) },
      },
    ]);
  });

  it('relates it to no curve that has no direction for it, and nothing but a pair', () => {
    for (const kind of ['tangent', 'perpendicular'] as const) {
      for (const selection of [
        // A closed spline has no ends, as the spline or as the curve it would end on.
        [SMOOTH.ring, LINE_1],
        [SMOOTH.through, SMOOTH.ring],
        // A spline by control points has its tangent only at its ends, which these do not share with it.
        [SMOOTH.throughB, SMOOTH.splineA],
        [SMOOTH.through, SMOOTH.loop],
        // No face, no point.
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

/** The constraints that put a point in the middle of a curve for a selection, in the sketch of the tests of smoothness. */
function middle(selection: readonly NameId[], lookup = SMOOTH_LOOKUP) {
  return constraintOps('midpoint', selection, lookup).map((op) => (op.type === 'addConstraint' ? op.constraint : op));
}

describe('constraintOps of a point in the middle of a curve', () => {
  it('takes a line, an arc or a fixed curve with two ends, of the sketch or outside it', () => {
    for (const curve of [
      LINE_1,
      SMOOTH.arc,
      SMOOTH.fixedA,
      // Outside the sketch: what it takes as a line, an arc or a fixed curve.
      MODEL.line,
      MODEL.arc,
      MODEL.spline,
      MODEL.helix,
    ]) {
      const expected = [{ type: 'midpoint', point: ref(305), curve: ref(curve) }];
      expect([curve, middle([305, curve])]).toEqual([curve, expected]);
      expect([curve, middle([curve, 305])]).toEqual([curve, expected]);
    }
  });

  it('takes an elliptical edge of the model in a 3D sketch alone, which has it as it is', () => {
    expect(middle([305, MODEL.ellipse])).toEqual([]);
    const spatial = lookupSketch({ ...SMOOTH_SKETCH, space: 'spatial' }, TEST_OUTSIDE);
    expect(middle([305, MODEL.ellipse], spatial)).toEqual([
      { type: 'midpoint', point: ref(305), curve: ref(MODEL.ellipse) },
    ]);
  });

  it('takes no full circle of the model, which has no ends', () => {
    expect(middle([305, MODEL.circle])).toEqual([]);
  });

  it('takes no curve without ends, no spline, and nothing but one point and one curve', () => {
    const withoutEnds: Revived<SketchView>['entities'][number] = {
      name: SMOOTH.fixedB,
      geometry: { type: 'fixedCurve', ends: null },
      construction: false,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    };
    const closed = lookupSketch(
      {
        ...SMOOTH_SKETCH,
        entities: [...SMOOTH_SKETCH.entities.filter((entity) => entity.name !== SMOOTH.fixedB), withoutEnds],
      },
      TEST_OUTSIDE,
    );
    expect(middle([305, SMOOTH.fixedB], closed)).toEqual([]);
    for (const selection of [
      // A circle of the sketch (6) and closed splines have no ends; the length of a spline is no closed function of
      // its points.
      [305, 6],
      [305, SMOOTH.loop],
      [305, SMOOTH.ring],
      [305, SMOOTH.through],
      [305, SMOOTH.splineA],
      // No face, no second point, no second curve, no point at all.
      [305, MODEL.face],
      [305, 306],
      [305, LINE_1, SMOOTH.arc],
      [305, 306, LINE_1],
      [LINE_1, SMOOTH.arc],
      [LINE_1],
    ]) {
      expect([selection, middle(selection)]).toEqual([selection, []]);
    }
  });

  it('puts points on a fixed curve, of the sketch or outside it, and relates it in no other way', () => {
    for (const curve of [SMOOTH.fixedA, MODEL.spline, MODEL.helix]) {
      expect(smooth('pointOnCurve', [305, 306, curve])).toEqual([
        { type: 'pointOnCurve', point: ref(305), curve: ref(curve) },
        { type: 'pointOnCurve', point: ref(306), curve: ref(curve) },
      ]);
      for (const kind of ['horizontal', 'parallel', 'equalLength', 'concentric', 'symmetric', 'fix'] as const) {
        expect([kind, curve, smooth(kind, [305, curve])]).toEqual([kind, curve, []]);
      }
    }
  });
});

/** The kinds offered on the first line of the sketch and a circle of the model that becomes `image` in the sketch. */
const offeredOnCircle = (image: CurveImageKind) => {
  const lookup = lookupSketch(TEST_SKETCH, TEST_OUTSIDE, new Map([[MODEL.circle, image]]));
  const kinds = ['parallel', 'perpendicular', 'collinear', 'tangent', 'pointOnCurve', 'midpoint'] as const;
  return kinds.filter(
    (kind) =>
      constraintOps(kind, [kind === 'pointOnCurve' || kind === 'midpoint' ? 1 : LINE_1, MODEL.circle], lookup).length >
      0,
  );
};

describe('constraintOps with a curve outside the sketch', () => {
  it('offers what the image takes: of a circle seen edge-on the relations of a line, and no tangency', () => {
    expect(offeredOnCircle({ type: 'round', center: [0, 0, 0] })).toEqual(['perpendicular', 'tangent', 'pointOnCurve']);
    expect(offeredOnCircle({ type: 'line', direction: [0, 1, 0] })).toEqual([
      'parallel',
      'perpendicular',
      'collinear',
      'pointOnCurve',
      'midpoint',
    ]);
    expect(offeredOnCircle({ type: 'ellipse' })).toEqual(['pointOnCurve']);
  });

  it('joins a point with the centre of a circle however the sketch sees it', () => {
    const images = [
      { type: 'round', center: [0, 0, 0] },
      { type: 'line', direction: [0, 1, 0] },
      { type: 'ellipse' },
    ] as const;
    for (const image of images) {
      const lookup = lookupSketch(TEST_SKETCH, TEST_OUTSIDE, new Map([[MODEL.circle, image]]));
      const center = { type: 'pointOf', curve: MODEL.circle, role: 'center' };
      expect(constraintOps('coincident', [1, MODEL.circle], lookup)).toEqual([
        { type: 'mergePoints', keep: center, remove: ref(1) },
      ]);
    }
  });
});

describe('the relations of an offset of curves of the sketch', () => {
  const lookup = lookupSketch(withOwnOffset(), TEST_OUTSIDE);
  const types = (kind: ConstraintKind, selection: readonly NameId[]) =>
    constraintOps(kind, selection, lookup).map((op) => op.type === 'addConstraint' && op.constraint.type);

  it('are those of the kind of each of its curves, as they move', () => {
    expect(types('horizontal', [4])).toEqual(['horizontalLine']);
    expect(types('parallel', [4, LINE_1])).toEqual(['parallel']);
  });

  it('are points on its freeform curve and nothing else', () => {
    expect(types('pointOnCurve', [1, PARALLEL])).toEqual(['pointOnCurve']);
    expect(types('midpoint', [1, PARALLEL])).toEqual([]);
    expect(types('tangent', [PARALLEL, 4])).toEqual([]);
    expect(types('curvatureContinuous', [PARALLEL, 4])).toEqual([]);
  });
});
