import type { Revived, SketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { derivationOps, deletionOps } from './selection-ops';
import { lookupSketch } from './sketch-model';
import { LINE_1, MODEL, MODEL_LOOKUP, TEST_LOOKUP, TEST_OUTSIDE, TEST_SKETCH } from './sketch.fixture';

/** The test sketch with lines 1000 and 4 taken from the model by derivation 300. */
const DERIVED: Revived<SketchView> = {
  ...TEST_SKETCH,
  entities: TEST_SKETCH.entities.map((entity) =>
    Object.assign({}, entity, { derivation: entity.name === LINE_1 || entity.name === 4 ? 300 : null }),
  ),
};

describe('deletionOps', () => {
  it('deletes entities and constraints, and neither points nor objects of the model', () => {
    expect(deletionOps([6, 13, 1, MODEL.line], TEST_LOOKUP)).toEqual([
      { type: 'removeEntity', entity: { type: 'name', name: 6 } },
      { type: 'removeConstraint', constraint: { type: 'name', name: 13 } },
    ]);
  });

  it('deletes a point of the user that no entity uses, not the origin', () => {
    // As "Point 6 of Sketch 5" of the bug report 2026-11-18-182331, which Del did not delete.
    const alone: Revived<SketchView> = {
      ...TEST_SKETCH,
      points: [...TEST_SKETCH.points, { name: 401, position: [5, 5, 0], defined: false, derivation: null }],
    };
    const lookup = lookupSketch(alone, TEST_OUTSIDE);
    expect(deletionOps([401, 1, lookup.origin], lookup)).toEqual([
      { type: 'removePoint', point: { type: 'name', name: 401 } },
    ]);
  });

  it('deletes an entity taken from the model with its derivation, once', () => {
    expect(deletionOps([LINE_1, 4, 6], lookupSketch(DERIVED, TEST_OUTSIDE))).toEqual([
      { type: 'removeDerivation', derivation: { type: 'name', name: 300 } },
      { type: 'removeEntity', entity: { type: 'name', name: 6 } },
    ]);
  });

  it('deletes a projected vertex, a point without an entity, with its derivation', () => {
    const projected: Revived<SketchView> = {
      ...TEST_SKETCH,
      points: [...TEST_SKETCH.points, { name: 400, position: [5, 5, 0], defined: true, derivation: 301 }],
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

describe('derivationOps', () => {
  it('takes the objects of the model among the selection, as construction geometry if asked', () => {
    expect(derivationOps([MODEL.face, LINE_1, MODEL.vertex], MODEL_LOOKUP, { type: 'convert' }, true)).toEqual([
      { type: 'derive', kind: { type: 'convert' }, sources: [MODEL.face, MODEL.vertex], construction: true },
    ]);
  });

  it('offsets and intersects faces and curves, not vertices', () => {
    const offset = { type: 'offset', distance: 2 } as const;
    expect(derivationOps([MODEL.vertex, MODEL.line], MODEL_LOOKUP, offset, false)).toEqual([
      { type: 'derive', kind: offset, sources: [MODEL.line], construction: false },
    ]);
    expect(derivationOps([MODEL.vertex], MODEL_LOOKUP, { type: 'intersection' }, true)).toEqual([]);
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
