import type { CurveImageKind, NameId, SketchView, SplineEndsSpec } from '@purrametric/protocol';
import { named, turned, type ViewObject } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import {
  CLOSED_CONTROL_POINTS,
  constrainedNames,
  controlPointDegree,
  curveEnds,
  drawnPoints,
  endsWithoutHandle,
  entityPoints,
  framePlaneOf,
  framePlanesAsBase,
  hasRelation,
  hasTwoEnds,
  isCurveEntity,
  isEditable,
  isFixed,
  isLinkedParallel,
  isPlane,
  isSpline,
  legPairs,
  letsGoOf,
  lookupSketch,
  mostControlPoints,
  outsideKind,
  piecesThrough,
  sharedEnd,
  splineHandles,
  type ViewConstraint,
  type ViewGeometry,
  seenOf,
} from './sketch-model';
import {
  FRAME_PLANES,
  LINE_1,
  MODEL,
  PARALLEL,
  ROUND_LOOKUP,
  SPATIAL_LOOKUP,
  SPATIAL_SKETCH,
  SURFACE_LOOKUP,
  TEST_LOOKUP,
  TEST_OUTSIDE,
  TEST_SKETCH,
  withFreeformOf,
  withOwnOffset,
} from './sketch.fixture';

describe('constrainedNames', () => {
  it('lists the objects of a relation in the order of its fields', () => {
    expect(constrainedNames({ type: 'horizontalLine', line: 3 })).toEqual([3]);
    expect(constrainedNames({ type: 'symmetric', a: 1, b: 2, line: 3 })).toEqual([1, 2, 3]);
    expect(constrainedNames({ type: 'tangent', curveA: 4, curveB: 5 })).toEqual([4, 5]);
    expect(constrainedNames({ type: 'pointOnCurve', point: 6, curve: 7 })).toEqual([6, 7]);
  });

  it('never takes the value of a dimension for a name', () => {
    expect(constrainedNames({ type: 'pointPointDistance', a: 1, b: 2, value: 10 })).toEqual([1, 2]);
    expect(constrainedNames({ type: 'radius', circle: 6, value: 3 })).toEqual([6]);
    expect(constrainedNames({ type: 'angle', lineA: 1, lineB: 2, value: 1, supplementary: false })).toEqual([1, 2]);
  });

  it('lists every numeric field of a relation, which carries no value (the general case)', () => {
    const relations: ViewConstraint[] = [
      { type: 'verticalPoints', a: 1, b: 2 },
      { type: 'parallel', lineA: 1, lineB: 2 },
      { type: 'collinear', lineA: 1, lineB: 2 },
      { type: 'midpoint', point: 1, curve: 2 },
      { type: 'concentric', a: 1, b: 2 },
      { type: 'fix', point: 1 },
    ];
    for (const relation of relations) {
      const numeric = Object.values(relation).filter((value) => typeof value === 'number');
      expect(constrainedNames(relation)).toEqual(numeric);
    }
  });
});

describe('drawnPoints', () => {
  it('lists the points and the curves of the sketch in world coordinates, without its origin', () => {
    const frame = { origin: [100, 0, 0], x: [0, 1, 0], y: [0, 0, 1], z: [1, 0, 0] } as const;
    const line = TEST_SKETCH.entities.find((entity) => entity.name === LINE_1);
    if (line === undefined) {
      throw new Error('the test sketch has its first line');
    }
    const origin = TEST_SKETCH.points.filter((point) => point.name === TEST_SKETCH.origin);
    const far = { ...line, polylines: [new Float32Array([7, 8, 0, 9, 10, 0])] };
    expect(drawnPoints({ ...TEST_SKETCH, frame, points: origin, entities: [far] })).toEqual([
      [100, 7, 8],
      [100, 9, 10],
    ]);
    expect(drawnPoints({ ...TEST_SKETCH, frame, points: origin, entities: [] })).toEqual([]);
    expect(drawnPoints(TEST_SKETCH).length).toBeGreaterThanOrEqual(TEST_SKETCH.points.length - 1);
  });
});

describe('entityPoints', () => {
  it('lists the points of an entity in the order of its geometry', () => {
    expect(entityPoints({ type: 'point', point: 1 })).toEqual([1]);
    expect(entityPoints({ type: 'line', start: 1, end: 2 })).toEqual([1, 2]);
    expect(entityPoints({ type: 'circle', center: 1, radius: 3 })).toEqual([1]);
    expect(entityPoints({ type: 'arc', center: 1, start: 2, mid: 3, end: 4 })).toEqual([1, 2, 3, 4]);
    expect(entityPoints({ type: 'ellipse', center: 1, major: 2, minor: 3 })).toEqual([1, 2, 3]);
    expect(entityPoints({ type: 'ellipticalArc', center: 1, major: 2, minor: 3, start: 4, mid: 5, end: 6 })).toEqual([
      1, 2, 3, 4, 5, 6,
    ]);
  });
});

/** The pieces through point 60, which lies on line 1000 twice over and on the circle 6. */
const through = (derivation: number | null) =>
  piecesThrough(
    60,
    lookupSketch({
      ...TEST_SKETCH,
      entities: TEST_SKETCH.entities.map((entity) => (entity.name === LINE_1 ? { ...entity, derivation } : entity)),
      constraints: [
        { name: 61, constraint: { type: 'pointOnCurve', point: 60, curve: LINE_1 }, dimension: null },
        { name: 62, constraint: { type: 'midpoint', point: 60, curve: LINE_1 }, dimension: null },
        { name: 63, constraint: { type: 'pointOnCurve', point: 60, curve: 6 }, dimension: null },
        { name: 64, constraint: { type: 'pointOnCurve', point: 3, curve: 4 }, dimension: null },
      ],
    }),
  );

const OPEN: SplineEndsSpec<NameId> = { type: 'open', start: null, end: null };

/** A spline through the points 1, 2 and 3. */
const spline = (ends: SplineEndsSpec<NameId>) =>
  ({ type: 'interpolatingSpline', points: [1, 2, 3], ends, nodes: null }) as const;

/** A sketch of such a spline alone. */
const withSpline = (ends: SplineEndsSpec<NameId>) =>
  lookupSketch({
    ...TEST_SKETCH,
    entities: [
      {
        name: 80,
        geometry: spline(ends),
        construction: false,
        derivation: null,
        copy: null,
        instance: null,
        defined: false,
        polylines: [],
      },
    ],
    constraints: [],
  });

describe('piecesThrough', () => {
  it('lists the lines and arcs the relations of a point keep it on, each once', () => {
    expect(through(null)).toEqual([LINE_1]);
  });

  it('lists the arc a point is the middle of, not those it ends', () => {
    const lookup = lookupSketch(TEST_SKETCH);
    expect(piecesThrough(11, lookup)).toEqual([8]);
    expect(piecesThrough(10, lookup)).toEqual([]);
  });

  it('lists the spline a point is a fit point of between its ends', () => {
    expect([1, 2, 3].map((point) => piecesThrough(point, withSpline(OPEN)))).toEqual([[], [80], []]);
    expect(piecesThrough(2, withSpline({ type: 'closed' }))).toEqual([]);
  });

  it('lists nothing of a derivation', () => {
    expect(through(70)).toEqual([]);
  });
});

/** An open spline through 1, 2 and 3 with a handle 8 at its start and 9 at its end. */
const HANDLED: SplineEndsSpec<NameId> = { type: 'open', start: 8, end: 9 };

describe('splineHandles', () => {
  it('lists the handles of an open spline, that of the start first', () => {
    expect(splineHandles(spline(HANDLED))).toEqual([8, 9]);
    expect(splineHandles(spline({ type: 'open', start: null, end: 9 }))).toEqual([9]);
  });

  it('lists none of a spline with natural ends or a closed one', () => {
    expect(splineHandles(spline(OPEN))).toEqual([]);
    expect(splineHandles(spline({ type: 'closed' }))).toEqual([]);
  });
});

describe('endsWithoutHandle', () => {
  it('lists the fit points at the ends of an open spline that have no handle, the first first', () => {
    expect(endsWithoutHandle(spline(OPEN))).toEqual([1, 3]);
    expect(endsWithoutHandle(spline({ type: 'open', start: 8, end: null }))).toEqual([3]);
    expect(endsWithoutHandle(spline({ type: 'open', start: null, end: 9 }))).toEqual([1]);
  });

  it('lists none where both ends have handles, and none of a closed spline, which has no ends', () => {
    expect(endsWithoutHandle(spline(HANDLED))).toEqual([]);
    expect(endsWithoutHandle(spline({ type: 'closed' }))).toEqual([]);
  });
});

describe('entityPoints of a spline', () => {
  it('lists the fit points, then the handles, as the kernel counts the points of a spline', () => {
    expect(entityPoints(spline(OPEN))).toEqual([1, 2, 3]);
    expect(entityPoints(spline(HANDLED))).toEqual([1, 2, 3, 8, 9]);
    expect(entityPoints(spline({ type: 'closed' }))).toEqual([1, 2, 3]);
  });
});

describe('letsGoOf', () => {
  it('lets a spline go of its handles, whose ends become natural', () => {
    expect(letsGoOf(new Set([8, 9]), spline(HANDLED))).toBe(true);
  });

  it('counts the fit points left of a spline, not its handles', () => {
    expect(letsGoOf(new Set([2]), spline(HANDLED))).toBe(true);
    // One fit point left: the handles do not make up for the missing ones.
    expect(letsGoOf(new Set([1, 2]), spline(HANDLED))).toBe(false);
  });

  it('keeps every point of a line, and none of a point entity', () => {
    expect(letsGoOf(new Set([2]), { type: 'line', start: 1, end: 2 })).toBe(false);
    expect(letsGoOf(new Set([1]), { type: 'point', point: 1 })).toBe(true);
  });
});

/** A spline by the control points `points`, cubic. */
function polygon(points: readonly NameId[], closed: boolean): ViewGeometry {
  return { type: 'controlPointSpline', points: [...points], degree: 3, closed, knots: null };
}

describe('legPairs', () => {
  it('joins each end of a spline through points with its handle, the start first', () => {
    expect(legPairs(spline(HANDLED))).toEqual([
      [1, 8],
      [3, 9],
    ]);
    expect(legPairs(spline(OPEN))).toEqual([]);
    expect(legPairs(spline({ type: 'closed' }))).toEqual([]);
  });

  it('joins the neighbouring control points of a spline by them, of a closed one around', () => {
    expect(legPairs(polygon([1, 2, 3, 4], false))).toEqual([
      [1, 2],
      [2, 3],
      [3, 4],
    ]);
    expect(legPairs(polygon([1, 2, 3, 4], true))).toEqual([
      [1, 2],
      [2, 3],
      [3, 4],
      [4, 1],
    ]);
  });

  it('joins nothing of any other kind', () => {
    expect(legPairs({ type: 'line', start: 1, end: 2 })).toEqual([]);
  });
});

describe('letsGoOf a spline by control points', () => {
  it('lets go while two control points are left of an open one and four of a closed one', () => {
    expect(letsGoOf(new Set([1, 2]), polygon([1, 2, 3, 4], false))).toBe(true);
    expect(letsGoOf(new Set([1, 2, 3]), polygon([1, 2, 3, 4], false))).toBe(false);
    expect(letsGoOf(new Set([1]), polygon([1, 2, 3, 4, 5], true))).toBe(true);
    expect(letsGoOf(new Set([1]), polygon([1, 2, 3, 4], true))).toBe(false);
  });
});

describe('mostControlPoints', () => {
  it('gives a spline of degree 1 or 2 one span of degree + 1 points, and one of a higher degree any number', () => {
    expect(mostControlPoints(1)).toBe(2);
    expect(mostControlPoints(2)).toBe(3);
    expect(mostControlPoints(3)).toBe(Infinity);
    expect(mostControlPoints(11)).toBe(Infinity);
  });

  it('lets a closed spline have the points it needs exactly from the degree on that may close', () => {
    expect(mostControlPoints(CLOSED_CONTROL_POINTS - 1)).toBeGreaterThanOrEqual(CLOSED_CONTROL_POINTS);
    expect(mostControlPoints(CLOSED_CONTROL_POINTS - 2)).toBeLessThan(CLOSED_CONTROL_POINTS);
  });
});

describe('controlPointDegree', () => {
  it('takes the chosen degree where the points allow it', () => {
    expect(controlPointDegree(3, 4)).toBe(3);
    expect(controlPointDegree(3, 9)).toBe(3);
    expect(controlPointDegree(1, 2)).toBe(1);
  });

  it('gives few points their number less one: a line of two, a parabola of three', () => {
    expect(controlPointDegree(3, 2)).toBe(1);
    expect(controlPointDegree(3, 3)).toBe(2);
    expect(controlPointDegree(11, 5)).toBe(4);
  });

  it('gives the points the tool takes a degree they are enough for and not too many for', () => {
    const drawn = [1, 2, 3, 7].flatMap((chosen) =>
      Array.from({ length: 11 }, (_, i) => ({ chosen, points: i + 2 })).filter(
        ({ points }) => points <= mostControlPoints(chosen),
      ),
    );
    for (const { chosen, points } of drawn) {
      const degree = controlPointDegree(chosen, points);
      expect(points).toBeGreaterThanOrEqual(degree + 1);
      expect(points).toBeLessThanOrEqual(mostControlPoints(degree));
    }
  });
});

describe('isSpline', () => {
  it('holds for splines of both kinds, not for other curves', () => {
    expect(isSpline(spline(OPEN))).toBe(true);
    expect(isSpline(spline({ type: 'closed' }))).toBe(true);
    expect(isSpline(polygon([1, 2, 3, 4], true))).toBe(true);
    expect(isSpline({ type: 'line', start: 1, end: 2 })).toBe(false);
    expect(isSpline({ type: 'circle', center: 1, radius: 3 })).toBe(false);
  });
});

describe('hasTwoEnds', () => {
  it('holds for lines, arcs and open splines, not for closed curves, points and texts', () => {
    expect(hasTwoEnds({ type: 'line', start: 1, end: 2 })).toBe(true);
    expect(hasTwoEnds({ type: 'arc', center: 1, start: 2, mid: 3, end: 4 })).toBe(true);
    expect(hasTwoEnds({ type: 'ellipticalArc', center: 1, major: 2, minor: 3, start: 4, mid: 5, end: 6 })).toBe(true);
    expect(hasTwoEnds(spline(OPEN))).toBe(true);
    expect(hasTwoEnds(spline({ type: 'closed' }))).toBe(false);
    expect(hasTwoEnds(polygon([1, 2, 3, 4], false))).toBe(true);
    expect(hasTwoEnds(polygon([1, 2, 3, 4], true))).toBe(false);
    expect(hasTwoEnds({ type: 'point', point: 1 })).toBe(false);
    expect(hasTwoEnds({ type: 'circle', center: 1, radius: 3 })).toBe(false);
    expect(hasTwoEnds({ type: 'ellipse', center: 1, major: 2, minor: 3 })).toBe(false);
    expect(hasTwoEnds({ type: 'text', origin: 1, top: 2, text: 'a', font: 'f' })).toBe(false);
  });
});

describe('curveEnds', () => {
  it('gives the start and the end of a curve with two ends, of a spline its first and its last point', () => {
    expect(curveEnds({ type: 'line', start: 1, end: 2 })).toEqual([1, 2]);
    expect(curveEnds({ type: 'arc', center: 1, start: 2, mid: 3, end: 4 })).toEqual([2, 4]);
    expect(curveEnds(spline(OPEN))).toEqual([1, 3]);
    expect(curveEnds(polygon([1, 2, 3, 4], false))).toEqual([1, 4]);
    expect(curveEnds({ type: 'fixedCurve', ends: [5, 6] })).toEqual([5, 6]);
  });

  it('gives none for a closed curve, a point or a text', () => {
    expect(curveEnds(spline({ type: 'closed' }))).toBeNull();
    expect(curveEnds(polygon([1, 2, 3, 4], true))).toBeNull();
    expect(curveEnds({ type: 'fixedCurve', ends: null })).toBeNull();
    expect(curveEnds({ type: 'circle', center: 1, radius: 3 })).toBeNull();
    expect(curveEnds({ type: 'point', point: 1 })).toBeNull();
    expect(curveEnds({ type: 'text', origin: 1, top: 2, text: 'a', font: 'f' })).toBeNull();
  });
});

describe('sharedEnd', () => {
  it('gives the end two curves share, the start of the first before its end', () => {
    expect(sharedEnd({ type: 'line', start: 1, end: 2 }, polygon([2, 5, 6, 7], false))).toBe(2);
    expect(sharedEnd({ type: 'line', start: 1, end: 2 }, { type: 'line', start: 2, end: 1 })).toBe(1);
  });

  it('gives none for curves apart, or where one has no ends, even through a point they share', () => {
    expect(sharedEnd({ type: 'line', start: 1, end: 2 }, { type: 'line', start: 3, end: 4 })).toBeNull();
    expect(sharedEnd({ type: 'line', start: 1, end: 2 }, polygon([2, 5, 6, 7], true))).toBeNull();
    expect(sharedEnd({ type: 'line', start: 1, end: 2 }, polygon([5, 2, 6, 7], false))).toBeNull();
  });
});

/** What an object outside a sketch that spans `space` becomes in it, of which the kernel said `image`, or nothing. */
const kindOf = (object: ViewObject, space: SketchView['space'], image?: CurveImageKind) => {
  const name = MODEL.line;
  const images = new Map(image && [[name, image]]);
  return outsideKind(name, lookupSketch({ ...TEST_SKETCH, space }, new Map([[name, object]]), images));
};

describe('outsideKind', () => {
  const BODIES = new Set([1]);
  it('takes vertices and points of earlier sketches and of construction curves as points', () => {
    expect(kindOf({ kind: 'vertex', bodies: BODIES }, 'planar')).toBe('point');
    expect(kindOf({ kind: 'sketchPoint' }, 'planar')).toBe('point');
    expect(kindOf({ kind: 'curvePoint', curve: 1 }, 'spatial')).toBe('point');
  });

  it('takes a face, a construction plane, the pieces of curves and edges and an unknown name as nothing', () => {
    expect(kindOf({ kind: 'face', planar: true, bodies: BODIES }, 'planar')).toBeNull();
    expect(kindOf({ kind: 'plane' }, 'spatial')).toBeNull();
    expect(kindOf({ kind: 'sketchPiece', entity: 1 }, 'planar')).toBeNull();
    expect(kindOf({ kind: 'edgePiece', edge: 1 }, 'planar')).toBeNull();
    expect(outsideKind(9999, TEST_LOOKUP)).toBeNull();
  });

  it('takes an edge or a curve of an earlier sketch as what the kernel says it becomes', () => {
    const circle = { kind: 'edge', curve: 'circle', closed: true, bodies: BODIES } as const;
    expect(kindOf(circle, 'planar', { type: 'round', center: [0, 0, 0] })).toBe('round');
    expect(kindOf(circle, 'planar', { type: 'line', direction: [0, 1, 0] })).toBe('line');
    expect(kindOf(circle, 'planar', { type: 'ellipse' })).toBe('ellipse');
    expect(kindOf(circle, 'spatial', { type: 'fixedCurve' })).toBe('fixedCurve');
  });

  it('takes a curve the kernel said nothing about as its own curve, one without an entity of its own as it is', () => {
    const edge = { kind: 'edge', closed: false, bodies: BODIES } as const;
    expect(kindOf({ ...edge, curve: 'line' }, 'planar')).toBe('line');
    expect(kindOf({ ...edge, curve: 'circle' }, 'planar')).toBe('round');
    expect(kindOf({ kind: 'sketchCurve', curve: 'ellipse', closed: true }, 'planar')).toBe('ellipse');
    expect(kindOf({ ...edge, curve: 'nurbs' }, 'planar')).toBe('fixedCurve');
    expect(kindOf({ ...edge, curve: 'onSurface' }, 'planar')).toBe('fixedCurve');
    expect(kindOf({ kind: 'curve', closed: false }, 'planar')).toBe('fixedCurve');
    expect(kindOf({ kind: 'sketchCurve', curve: null, closed: false }, 'planar')).toBeNull();
  });

  it('takes a closed circle and an ellipse as they are into a 3D sketch, an arc as an arc', () => {
    const edge = { kind: 'edge', bodies: BODIES } as const;
    expect(kindOf({ ...edge, curve: 'circle', closed: true }, 'planar')).toBe('round');
    expect(kindOf({ ...edge, curve: 'circle', closed: true }, 'spatial')).toBe('fixedCurve');
    expect(kindOf({ ...edge, curve: 'circle', closed: false }, 'spatial')).toBe('round');
    expect(kindOf({ ...edge, curve: 'ellipse', closed: true }, 'spatial')).toBe('fixedCurve');
  });
});

describe('isFixed', () => {
  it('holds for the origin, the model before the sketch and what the sketch took from it', () => {
    const derived = lookupSketch(
      {
        ...TEST_SKETCH,
        points: TEST_SKETCH.points.map((point) => (point.name === 3 ? { ...point, derivation: 90 } : point)),
        entities: TEST_SKETCH.entities.map((entity) => (entity.name === 4 ? { ...entity, derivation: 90 } : entity)),
      },
      TEST_OUTSIDE,
    );
    const names = [TEST_SKETCH.origin, MODEL.vertex, MODEL.line, 3, 4];
    expect(names.map((name) => isFixed(name, derived))).toEqual(names.map(() => true));
    expect([5, LINE_1].map((name) => isFixed(name, derived))).toEqual([false, false]);
  });
});

describe('an offset of curves of the sketch', () => {
  it('moves with them, and its freeform curve is a parallel linked to its source', () => {
    const [own, taken] = [withOwnOffset(), withFreeformOf('offset')].map((sketch) =>
      lookupSketch(sketch, TEST_OUTSIDE),
    );
    const told = (lookup: typeof own) =>
      [PARALLEL, 4].map((name) => lookup && [isFixed(name, lookup), isLinkedParallel(name, lookup)]);
    expect(told(own)).toEqual([
      [false, true],
      [false, false],
    ]);
    expect(told(taken)).toEqual([
      [true, false],
      [true, false],
    ]);
  });
});

describe('isEditable', () => {
  it('holds for what the user drew and for what an offset made, and for no image of the model', () => {
    const names = [LINE_1, 4, PARALLEL, 3, MODEL.line];
    const [offset, converted] = (['offset', 'convert'] as const).map((type) => {
      const lookup = lookupSketch(withFreeformOf(type), TEST_OUTSIDE);
      return names.map((name) => isEditable(name, lookup));
    });
    expect(offset).toEqual([true, true, true, false, false]);
    expect(converted).toEqual([true, false, false, false, false]);
  });
});

describe('isPlane', () => {
  it('takes the planes of the frame, construction planes and planar faces as planes', () => {
    for (const plane of [FRAME_PLANES.Top, FRAME_PLANES.Front, MODEL.plane, MODEL.face]) {
      expect([plane, isPlane(plane, SPATIAL_LOOKUP)]).toEqual([plane, true]);
    }
  });

  it('takes a curved face, a curve and a point as none', () => {
    for (const other of [MODEL.curvedFace, MODEL.line, MODEL.vertex, LINE_1, 3]) {
      expect([other, isPlane(other, SPATIAL_LOOKUP)]).toEqual([other, false]);
    }
  });
});

describe('framePlaneOf', () => {
  it('finds the plane of the frame of a 3D sketch that a base plane is', () => {
    expect(framePlaneOf(SPATIAL_SKETCH, 'Top')).toBe(FRAME_PLANES.Top);
    expect(framePlaneOf(SPATIAL_SKETCH, 'Right')).toBe(FRAME_PLANES.Right);
    expect(framePlaneOf(SPATIAL_SKETCH, 'Front')).toBe(FRAME_PLANES.Front);
  });

  it('finds none in a planar sketch', () => {
    expect(framePlaneOf(TEST_SKETCH, 'Top')).toBeNull();
  });
});

describe('framePlanesAsBase', () => {
  it('names the base planes the planes of the frame among the names are', () => {
    expect(framePlanesAsBase(SPATIAL_SKETCH, [3, FRAME_PLANES.Front, MODEL.plane, FRAME_PLANES.Top])).toEqual([
      'Top',
      'Front',
    ]);
  });

  it('names none without a sketch, in a planar sketch, or without a plane of the frame', () => {
    expect(framePlanesAsBase(null, [FRAME_PLANES.Top])).toEqual([]);
    expect(framePlanesAsBase(TEST_SKETCH, [FRAME_PLANES.Top])).toEqual([]);
    expect(framePlanesAsBase(SPATIAL_SKETCH, [3, LINE_1])).toEqual([]);
  });
});

describe('a curve entity', () => {
  it('is a line or an arc of the sketch, not a fixed plane or a point', () => {
    const lookup = lookupSketch(TEST_SKETCH);
    expect(isCurveEntity(lookup, LINE_1)).toBe(true);
    expect(isCurveEntity(lookup, 8)).toBe(true);
    expect(isCurveEntity(lookup, 11)).toBe(false);
    expect(isCurveEntity(SPATIAL_LOOKUP, FRAME_PLANES.Top)).toBe(false);
  });
});

describe('seenOf', () => {
  it('names an object of the sketch on its turn by its name, its copy by the name of its original', () => {
    expect(seenOf(named(7))).toEqual({ name: 7, turn: 0 });
    expect(seenOf(turned(named(7), -2))).toEqual({ name: 7, turn: -2 });
  });

  it('names nothing a batch creates or a point of a curve, whose name is not known by itself', () => {
    expect(seenOf({ type: 'created', op: 0, index: 1 })).toBeNull();
    expect(seenOf(turned({ type: 'created', op: 0, index: 1 }, 1))).toBeNull();
    expect(seenOf({ type: 'pointOf', curve: 6, role: 'center' })).toBeNull();
    expect(seenOf({ type: 'pierce', curve: 6, near: { type: 'point', name: 7 } })).toBeNull();
  });
});

/** The derivation `name` that takes the object `source` of the model into the sketch. */
function taking(name: NameId, source: NameId) {
  return { name, kind: { type: 'convert' }, sources: [source], construction: true, held: false, link: null } as const;
}

describe('hasRelation', () => {
  // The test sketch with an edge, a circular edge and a vertex of the model taken in, and a copy one turn on.
  const [point] = TEST_SKETCH.points;
  const [line] = TEST_SKETCH.entities;
  if (!point || !line) {
    throw new Error('the test sketch has a point and a line');
  }
  const lookup = lookupSketch(
    {
      ...TEST_SKETCH,
      points: [
        ...TEST_SKETCH.points,
        { ...point, name: 300, derivation: 90 },
        { ...point, name: 303, copy: { of: 7, turn: 1 }, instance: null },
      ],
      entities: [
        ...TEST_SKETCH.entities,
        { ...line, name: 301, derivation: 91 },
        { ...line, name: 302, geometry: { type: 'circle', center: 7, radius: 3 }, derivation: 92 },
      ],
      derivations: [taking(90, MODEL.vertex), taking(91, MODEL.line), taking(92, MODEL.circle)],
      constraints: [
        ...TEST_SKETCH.constraints,
        { name: 80, constraint: { type: 'pointOnCurve', point: 3, curve: 301 }, dimension: null },
        { name: 81, constraint: { type: 'horizontalPoints', a: 5, b: 300 }, dimension: null },
        { name: 82, constraint: { type: 'horizontalPoints', a: 5, b: 7 }, dimension: null },
        { name: 83, constraint: { type: 'horizontalPoints', a: 5, b: 303 }, dimension: null },
      ],
    },
    TEST_OUTSIDE,
  );

  it('finds a relation of the same kind on the same objects, whichever is named first', () => {
    expect(hasRelation({ type: 'horizontalLine', line: named(LINE_1) }, lookup)).toBe(true);
    expect(hasRelation({ type: 'verticalLine', line: named(LINE_1) }, lookup)).toBe(false);
    expect(hasRelation({ type: 'horizontalPoints', a: named(5), b: named(7) }, lookup)).toBe(true);
    expect(hasRelation({ type: 'horizontalPoints', a: named(7), b: named(5) }, lookup)).toBe(true);
    expect(hasRelation({ type: 'horizontalPoints', a: named(3), b: named(5) }, lookup)).toBe(false);
  });

  it('finds one with an object of the model by what the sketch took from it, and one with a copy on its turn', () => {
    expect(hasRelation({ type: 'pointOnCurve', point: named(3), curve: named(MODEL.line) }, lookup)).toBe(true);
    expect(hasRelation({ type: 'pointOnCurve', point: named(5), curve: named(MODEL.line) }, lookup)).toBe(false);
    expect(hasRelation({ type: 'horizontalPoints', a: named(5), b: named(MODEL.vertex) }, lookup)).toBe(true);
    const center = { type: 'pointOf', curve: MODEL.circle, role: 'center' } as const;
    expect(hasRelation({ type: 'horizontalPoints', a: named(5), b: center }, lookup)).toBe(true);
    expect(hasRelation({ type: 'horizontalPoints', a: named(5), b: turned(named(7), 1) }, lookup)).toBe(true);
    expect(hasRelation({ type: 'horizontalPoints', a: named(3), b: turned(named(7), 1) }, lookup)).toBe(false);
  });

  it('finds none with what a batch creates, with what the sketch did not take, and no dimension', () => {
    const created = { type: 'created', op: 0, index: 0 } as const;
    expect(hasRelation({ type: 'horizontalLine', line: created }, lookup)).toBe(false);
    expect(hasRelation({ type: 'pointOnCurve', point: named(3), curve: named(MODEL.ellipse) }, lookup)).toBe(false);
    expect(hasRelation({ type: 'pointPointDistance', a: named(1), b: named(2), value: 10 }, lookup)).toBe(false);
  });
});

describe('the lookup on the turns of a Surface Sketch', () => {
  it('places a point where it is seen on a turn, and moves a position seen there back to the main turn', () => {
    // A quarter turn counterclockwise about the origin one turn on: (10, 0) is seen at (0, 10).
    const seen = ROUND_LOOKUP.seenPosition({ name: 2, turn: 1 });
    expect(seen?.map((v) => Math.round(v) + 0)).toEqual([0, 10, 0]);
    expect(ROUND_LOOKUP.fromTurn(1, [0, 10, 0])?.map((v) => Math.round(v) + 0)).toEqual([10, 0, 0]);
    expect(SURFACE_LOOKUP.seenPosition({ name: 2, turn: -1 })).toEqual([-30, 0, 0]);
    expect(SURFACE_LOOKUP.fromTurn(-1, [-30, 0, 0])).toEqual([10, 0, 0]);
  });

  it('places nothing on a turn that is not shown, nor a point the sketch does not have', () => {
    expect(ROUND_LOOKUP.seenPosition({ name: 2, turn: 2 })).toBeNull();
    expect(ROUND_LOOKUP.fromTurn(2, [0, 10, 0])).toBeNull();
    expect(ROUND_LOOKUP.seenPosition({ name: 9999, turn: 0 })).toBeNull();
  });

  it('is the identity on the main turn of every sketch', () => {
    expect(TEST_LOOKUP.seenPosition({ name: 2, turn: 0 })).toEqual(TEST_LOOKUP.position(2));
    expect(TEST_LOOKUP.fromTurn(0, [3, 4, 5])).toEqual([3, 4, 5]);
    expect(TEST_LOOKUP.seenPosition({ name: 2, turn: 1 })).toBeNull();
  });
});
