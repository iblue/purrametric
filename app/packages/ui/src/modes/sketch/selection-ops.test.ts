import type { NameId, Revived, SketchView, SplineEndsSpec } from '@purrametric/protocol';
import { named, type Op } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { convertSplineOps, derivationOps, deletionOps, handleOps, offsetCurves, raiseDegreeOps } from './selection-ops';
import { lookupSketch, type SketchLookup } from './sketch-model';
import {
  LINE_1,
  MODEL,
  MODEL_LOOKUP,
  PARALLEL,
  TEST_LOOKUP,
  TEST_OUTSIDE,
  TEST_SKETCH,
  withFreeformOf,
  withOwnOffset,
} from './sketch.fixture';

/** The test sketch with lines 1000 and 4 taken from the model by derivation 300. */
const DERIVED: Revived<SketchView> = {
  ...TEST_SKETCH,
  entities: TEST_SKETCH.entities.map((entity) =>
    Object.assign({}, entity, { derivation: entity.name === LINE_1 || entity.name === 4 ? 300 : null }),
  ),
};

/** A point of the user of the test sketch. */
function pointAt(name: NameId, x: number): Revived<SketchView>['points'][number] {
  return { name, position: [x, 8, 0], defined: false, derivation: null, copy: null, instance: null };
}

/** The test sketch with a spline 510 through points 500, 501, 502 and the end 5 of line 4. */
function withSpline(ends: SplineEndsSpec<NameId>): SketchLookup {
  const sketch: Revived<SketchView> = {
    ...TEST_SKETCH,
    points: [...TEST_SKETCH.points, pointAt(500, 0), pointAt(501, 3), pointAt(502, 6)],
    entities: [
      ...TEST_SKETCH.entities,
      {
        name: 510,
        geometry: { type: 'interpolatingSpline', points: [500, 501, 502, 5], ends, nodes: null },
        construction: false,
        defined: false,
        polylines: [],
        derivation: null,
        copy: null,
        instance: null,
      },
    ],
  };
  return lookupSketch(sketch, TEST_OUTSIDE);
}

/** A point entity on a point of the test sketch, as the point tool draws one. */
function pointEntity(name: NameId, point: NameId): Revived<SketchView>['entities'][number] {
  return {
    name,
    geometry: { type: 'point', point },
    construction: false,
    defined: false,
    polylines: [],
    derivation: null,
    copy: null,
    instance: null,
  };
}

/** The operation that deletes a point. */
function removed(name: NameId): Op {
  return { type: 'removePoint', point: { type: 'name', name } };
}

describe('deletionOps', () => {
  it('deletes entities and constraints, and neither points nor objects of the model', () => {
    expect(deletionOps([6, 13, 1, MODEL.line], TEST_LOOKUP)).toEqual([
      { type: 'removeConstraint', constraint: { type: 'name', name: 13 } },
      { type: 'removeEntity', entity: { type: 'name', name: 6 } },
    ]);
  });

  it('deletes the fit points of a spline that goes on without them, after what depends on them', () => {
    const lookup = withSpline({ type: 'open', start: null, end: null });
    expect(deletionOps([502], lookup)).toEqual([removed(502)]);
    expect(deletionOps([502, 500], lookup)).toEqual([removed(502), removed(500)]);
    // Too few would be left: each of them is needed, as both ends of a line are.
    expect(deletionOps([500, 501, 502], lookup)).toEqual([]);
    // The end of line 4 stays as long as the line does, and goes from the spline alone once the line goes.
    expect(deletionOps([5], lookup)).toEqual([]);
    expect(deletionOps([5, 4], lookup)).toEqual([
      { type: 'removeEntity', entity: { type: 'name', name: 4 } },
      removed(5),
    ]);
    // With the spline itself its points go along.
    expect(deletionOps([500, 501, 510], lookup)).toEqual([
      { type: 'removeEntity', entity: { type: 'name', name: 510 } },
    ]);
  });

  it('deletes the point of a point entity, which goes with it, unless another entity needs the point', () => {
    // The point itself is what the user can pick.
    const lookup = lookupSketch(
      {
        ...TEST_SKETCH,
        points: [...TEST_SKETCH.points, pointAt(500, 3)],
        entities: [...TEST_SKETCH.entities, pointEntity(520, 500), pointEntity(521, 5)],
      },
      TEST_OUTSIDE,
    );
    expect(deletionOps([500], lookup)).toEqual([removed(500)]);
    expect(deletionOps([5], lookup)).toEqual([]);
    expect(deletionOps([500, 520], lookup)).toEqual([{ type: 'removeEntity', entity: { type: 'name', name: 520 } }]);
    // Line 4 goes, so nothing but the point entity is left on its end.
    expect(deletionOps([4, 5], lookup)).toEqual([
      { type: 'removeEntity', entity: { type: 'name', name: 4 } },
      removed(5),
    ]);
  });

  it('keeps three fit points of a closed spline', () => {
    const lookup = withSpline({ type: 'closed' });
    expect(deletionOps([500], lookup)).toHaveLength(1);
    expect(deletionOps([500, 501], lookup)).toEqual([]);
  });

  it('deletes a point of the user that no entity uses, not the origin', () => {
    // As "Point 6 of Sketch 5" of the bug report 2026-11-18-182331, which Del did not delete.
    const alone: Revived<SketchView> = {
      ...TEST_SKETCH,
      points: [
        ...TEST_SKETCH.points,
        { name: 401, position: [5, 5, 0], defined: false, derivation: null, copy: null, instance: null },
      ],
    };
    const lookup = lookupSketch(alone, TEST_OUTSIDE);
    expect(deletionOps([401, 1, lookup.origin], lookup)).toEqual([
      { type: 'removePoint', point: { type: 'name', name: 401 } },
    ]);
  });

  it('deletes an entity taken from the model with its derivation, once', () => {
    expect(deletionOps([LINE_1, 4, 6], lookupSketch(DERIVED, TEST_OUTSIDE))).toEqual([
      { type: 'removeEntity', entity: { type: 'name', name: 6 } },
      { type: 'removeDerivation', derivation: { type: 'name', name: 300 } },
    ]);
  });

  it('deletes the offsets of curves of the sketch before these, the last one made first', () => {
    const sketch = withOwnOffset();
    const [first] = sketch.derivations;
    const [line] = sketch.entities;
    if (!first || !line) {
      throw new Error('the sketch has an offset and an entity');
    }
    const twice: Revived<SketchView> = {
      ...sketch,
      entities: [...sketch.entities, { ...line, name: 910, derivation: 91 }],
      derivations: [first, { ...first, name: 91, ownSources: [PARALLEL] }],
    };
    expect(deletionOps([PARALLEL, 910, 6], lookupSketch(twice, TEST_OUTSIDE))).toEqual([
      { type: 'removeDerivation', derivation: named(91) },
      { type: 'removeDerivation', derivation: named(90) },
      { type: 'removeEntity', entity: named(6) },
    ]);
  });

  it('deletes a projected vertex, a point without an entity, with its derivation', () => {
    const projected: Revived<SketchView> = {
      ...TEST_SKETCH,
      points: [
        ...TEST_SKETCH.points,
        { name: 400, position: [5, 5, 0], defined: true, derivation: 301, copy: null, instance: null },
      ],
    };
    expect(deletionOps([400, 1], lookupSketch(projected, TEST_OUTSIDE))).toEqual([
      { type: 'removeDerivation', derivation: { type: 'name', name: 301 } },
    ]);
  });

  it('deletes the derivation of a point of an entity taken from the model once with the entity', () => {
    const points = TEST_SKETCH.points.map((point) =>
      Object.assign({}, point, { derivation: point.name === 1 || point.name === 2 ? 300 : null }),
    );
    expect(deletionOps([1, LINE_1, 2], lookupSketch({ ...DERIVED, points }, TEST_OUTSIDE))).toEqual([
      { type: 'removeDerivation', derivation: { type: 'name', name: 300 } },
    ]);
  });
});

describe('offsetCurves', () => {
  it('takes the curves of the sketch, and no point, no constraint and no object of the model', () => {
    expect(offsetCurves([4, 6, 1, 13, MODEL.line, MODEL.face], TEST_LOOKUP)).toEqual([4, 6]);
    expect(offsetCurves([PARALLEL], lookupSketch(withOwnOffset()))).toEqual([PARALLEL]);
  });

  it('leaves the legs of a spline out that is offset itself, not one that is selected alone', () => {
    expect(offsetCurves([510, 511], withHandle())).toEqual([510]);
    expect(offsetCurves([511], withHandle())).toEqual([511]);
  });
});

describe('derivationOps', () => {
  it('takes the objects of the model among the selection, as construction geometry if asked', () => {
    expect(derivationOps([MODEL.face, LINE_1, MODEL.vertex], MODEL_LOOKUP, { type: 'convert' }, true)).toEqual([
      { type: 'derive', kind: { type: 'convert' }, sources: [MODEL.face, MODEL.vertex], construction: true },
    ]);
  });

  it('takes the objects of each component around by an operation of their own, those of the model by one', () => {
    const component = new Map<number, string>([
      [MODEL.vertex, '12'],
      [MODEL.line, '14,15'],
    ]);
    const componentOf = (name: number) => component.get(name) ?? '';
    const objects = [MODEL.face, MODEL.vertex, MODEL.line, MODEL.splineEnd];
    expect(derivationOps(objects, MODEL_LOOKUP, { type: 'convert' }, false, componentOf)).toEqual(
      [[MODEL.face, MODEL.splineEnd], [MODEL.vertex], [MODEL.line]].map((sources) => ({
        type: 'derive',
        kind: { type: 'convert' },
        sources,
        construction: false,
      })),
    );
  });

  it('takes curves and points of earlier sketches, a curve the sketch has no entity for among them', () => {
    expect(derivationOps([MODEL.splineEnd], MODEL_LOOKUP, { type: 'convert' }, true)).toEqual([
      { type: 'derive', kind: { type: 'convert' }, sources: [MODEL.splineEnd], construction: true },
    ]);
    expect(
      derivationOps([MODEL.spline, MODEL.splineEnd], MODEL_LOOKUP, { type: 'intersection' }, true),
      'the points where the curve pierces the plane; a point pierces nothing',
    ).toEqual([{ type: 'derive', kind: { type: 'intersection' }, sources: [MODEL.spline], construction: true }]);
  });

  it('offsets and intersects faces and curves, not vertices', () => {
    const offset = { type: 'offset', distance: 2 } as const;
    expect(derivationOps([MODEL.vertex, MODEL.line], MODEL_LOOKUP, offset, false)).toEqual([
      { type: 'derive', kind: offset, sources: [MODEL.line], construction: false },
    ]);
    expect(derivationOps([MODEL.vertex], MODEL_LOOKUP, { type: 'intersection' }, true)).toEqual([]);
  });

  it('projects, offsets and intersects no construction plane, which has no curve', () => {
    for (const kind of [{ type: 'convert' }, { type: 'offset', distance: 2 }, { type: 'intersection' }] as const) {
      expect(derivationOps([MODEL.plane], MODEL_LOOKUP, kind, true)).toEqual([]);
    }
  });

  it('projects and intersects a construction curve, and takes it by no other derivation', () => {
    for (const kind of [{ type: 'convert' }, { type: 'intersection' }] as const) {
      expect(derivationOps([MODEL.helix], MODEL_LOOKUP, kind, true)).toEqual([
        { type: 'derive', kind, sources: [MODEL.helix], construction: true },
      ]);
    }
    const kinds = [{ type: 'offset', distance: 2 }, { type: 'silhouette' }, { type: 'plane' }] as const;
    for (const kind of kinds) {
      expect(derivationOps([MODEL.helix], MODEL_LOOKUP, kind, true)).toEqual([]);
    }
  });

  it('takes the planes of construction planes and planar faces, not of curved faces or curves', () => {
    expect(
      derivationOps([MODEL.plane, MODEL.face, MODEL.curvedFace, MODEL.line], MODEL_LOOKUP, { type: 'plane' }, true),
    ).toEqual([{ type: 'derive', kind: { type: 'plane' }, sources: [MODEL.plane, MODEL.face], construction: true }]);
  });

  it('outlines faces only', () => {
    expect(derivationOps([MODEL.face, MODEL.line], MODEL_LOOKUP, { type: 'silhouette' }, true)).toEqual([
      { type: 'derive', kind: { type: 'silhouette' }, sources: [MODEL.face], construction: true },
    ]);
  });

  it('takes nothing from a selection of the sketch alone', () => {
    expect(derivationOps([LINE_1, 13], MODEL_LOOKUP, { type: 'convert' }, false)).toEqual([]);
  });
});

/** The operation that shows the handle of spline 510 at its end point `end`. */
function shown(end: NameId): Op {
  return { type: 'showHandle', entity: { type: 'name', name: 510 }, end: { type: 'name', name: end } };
}

/**
 * The test sketch with spline 510 with a handle 503 at its start 500, held by the leg 511 from 500 to 503, as the kernel
 * shows a handle.
 */
function withHandle(): SketchLookup {
  const lookup = withSpline({ type: 'open', start: 503, end: null });
  return lookupSketch(
    {
      ...lookup.sketch,
      points: [...lookup.sketch.points, pointAt(503, -1)],
      entities: [
        ...lookup.sketch.entities,
        {
          name: 511,
          geometry: { type: 'line', start: 500, end: 503 },
          construction: true,
          defined: false,
          polylines: [],
          derivation: null,
          copy: null,
          instance: null,
        },
      ],
    },
    TEST_OUTSIDE,
  );
}

describe('handleOps', () => {
  it('shows a handle at each end of a selected open spline, the start first', () => {
    expect(handleOps([510], withSpline({ type: 'open', start: null, end: null }))).toEqual([shown(500), shown(5)]);
  });

  it('shows only the handles that are missing', () => {
    expect(handleOps([510], withHandle())).toEqual([shown(5)]);
    expect(handleOps([510], withSpline({ type: 'open', start: 503, end: 504 }))).toEqual([]);
  });

  it('shows none of a closed spline, which has no ends', () => {
    expect(handleOps([510], withSpline({ type: 'closed' }))).toEqual([]);
  });

  it('takes splines only: no other entity, no point, no object of the model', () => {
    const lookup = withSpline({ type: 'open', start: null, end: null });
    expect(handleOps([LINE_1, 500, 13, MODEL.line], lookup)).toEqual([]);
    expect(handleOps([LINE_1, 510], lookup)).toEqual([shown(500), shown(5)]);
  });
});

/** The spline 510 through points with a spline 512 by the control points 500, 501, 502 and 5 beside it. */
function withBothSplines(): SketchLookup {
  const lookup = withSpline({ type: 'open', start: null, end: null });
  return lookupSketch(
    {
      ...lookup.sketch,
      entities: [
        ...lookup.sketch.entities,
        {
          name: 512,
          geometry: { type: 'controlPointSpline', points: [500, 501, 502, 5], degree: 3, closed: false, knots: null },
          construction: false,
          defined: false,
          polylines: [],
          derivation: null,
          copy: null,
          instance: null,
        },
      ],
    },
    TEST_OUTSIDE,
  );
}

describe('raiseDegreeOps', () => {
  it('raises each selected spline by control points, in the order of the selection', () => {
    expect(raiseDegreeOps([512], withBothSplines())).toEqual([{ type: 'raiseSplineDegree', entity: named(512) }]);
  });

  it('takes splines by control points only: no spline through points, no other entity, no point, no object of the model', () => {
    expect(raiseDegreeOps([510, LINE_1, 500, 13, MODEL.line], withBothSplines())).toEqual([]);
    expect(raiseDegreeOps([510, 512, LINE_1], withBothSplines())).toEqual([
      { type: 'raiseSplineDegree', entity: named(512) },
    ]);
  });
});

describe('convertSplineOps', () => {
  it('converts each selected spline of either kind, in the order of the selection', () => {
    expect(convertSplineOps([512, 510], withBothSplines())).toEqual([
      { type: 'convertSpline', entity: named(512) },
      { type: 'convertSpline', entity: named(510) },
    ]);
  });

  it('converts and raises a freeform curve of an offset, and none that is the image of an edge', () => {
    const [offset, converted] = [lookupSketch(withFreeformOf('offset')), lookupSketch(withFreeformOf('convert'))];
    expect(convertSplineOps([PARALLEL, 4], offset)).toEqual([{ type: 'convertSpline', entity: named(PARALLEL) }]);
    expect(raiseDegreeOps([PARALLEL, 4], offset)).toEqual([{ type: 'raiseSplineDegree', entity: named(PARALLEL) }]);
    expect([convertSplineOps([PARALLEL], converted), raiseDegreeOps([PARALLEL], converted)]).toEqual([[], []]);
  });

  it('takes splines only: no other entity, no point, no object of the model', () => {
    expect(convertSplineOps([LINE_1, 500, 13, MODEL.line], withBothSplines())).toEqual([]);
  });
});

describe('deletionOps of a handle', () => {
  it('deletes a handle with its leg, after which the spline lets go of it', () => {
    expect(deletionOps([503, 511], withHandle())).toEqual([
      { type: 'removeEntity', entity: { type: 'name', name: 511 } },
      removed(503),
    ]);
  });

  it('keeps a handle that a line of the user needs: only a construction line on the pair is a leg', () => {
    const lookup = withHandle();
    const line = lookup.entity(511);
    if (line === null) {
      throw new Error('the test sketch has the leg 511');
    }
    const drawn = lookupSketch(
      {
        ...lookup.sketch,
        entities: [...lookup.sketch.entities.filter((e) => e.name !== 511), { ...line, construction: false }],
      },
      TEST_OUTSIDE,
    );
    expect(deletionOps([503], drawn)).toEqual([]);
  });

  it('deletes a handle or the end it is on alone: the leg goes with either of them', () => {
    expect(deletionOps([503], withHandle())).toEqual([removed(503)]);
    expect(deletionOps([500], withHandle())).toEqual([removed(500)]);
    expect(deletionOps([500, 511], withHandle())).toEqual([
      { type: 'removeEntity', entity: { type: 'name', name: 511 } },
      removed(500),
    ]);
  });
});
