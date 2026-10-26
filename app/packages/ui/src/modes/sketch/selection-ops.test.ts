import type { Revived, SketchView } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { convertOps, deletionOps } from './selection-ops';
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

  it('deletes an entity taken from the model with its derivation, once', () => {
    expect(deletionOps([LINE_1, 4, 6], lookupSketch(DERIVED, TEST_OUTSIDE))).toEqual([
      { type: 'removeDerivation', derivation: { type: 'name', name: 300 } },
      { type: 'removeEntity', entity: { type: 'name', name: 6 } },
    ]);
  });
});

describe('convertOps', () => {
  it('takes the objects of the model among the selection, as construction geometry if asked', () => {
    expect(convertOps([MODEL.face, LINE_1, MODEL.vertex], MODEL_LOOKUP, true)).toEqual([
      { type: 'derive', kind: 'convert', sources: [MODEL.face, MODEL.vertex], construction: true },
    ]);
  });

  it('takes nothing from a selection of the sketch alone', () => {
    expect(convertOps([LINE_1, 13], MODEL_LOOKUP, false)).toEqual([]);
  });
});
