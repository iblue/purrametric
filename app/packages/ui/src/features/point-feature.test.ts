// Tests of the point page: what its field takes, when a point is complete, how a new one starts and where it is placed.
import { createApp, memoryFonts, memoryLibrary } from '@purrametric/store';
import { ScriptedTransport } from '@purrametric/kernel-client/testing';
import { describe, expect, it } from 'vitest';

import { DEFAULT_POINT_CHOICE, pickedPoint } from './plane-choice';
import { DEFAULT_POINT_SHARE, newPoint, POINT_FEATURE, pointComplete } from './point-feature';
import { SPEC_NAMES, SPEC_NUMBERS } from './registry';

const EDGE = 4;
const CURVE = 7;
const FACE = 9;
const POINT = 12;

/** The state a field's pick takes; the point field decides by the kind of the hit alone. */
const STATE = createApp({
  transport: new ScriptedTransport(() => ({ kind: 'transport', failure: 'unreachable' })),
  storage: null,
  library: memoryLibrary(() => 0),
  fonts: memoryFonts(),
  now: () => 0,
  specNames: SPEC_NAMES,
  specNumbers: SPEC_NUMBERS,
  earlier: null,
}).store.getState();

/** The one field of a point's page. */
function curveField() {
  const [field] = POINT_FEATURE.fields(newPoint());
  if (field === undefined) {
    throw new Error('a point has the field of its curve');
  }
  return field;
}

describe('newPoint', () => {
  it('starts in the middle of the curve it is placed on, or awaits its curve', () => {
    expect(newPoint({ kind: 'edge', name: EDGE })).toEqual({
      type: 'point',
      definition: { type: 'onCurve', curve: EDGE, share: DEFAULT_POINT_SHARE },
    });
    expect(newPoint({ kind: 'face', name: FACE }).definition.curve).toBeNull();
    expect(newPoint().definition.curve).toBeNull();
  });
});

describe('pointComplete', () => {
  it('is complete once its curve is picked', () => {
    expect(pointComplete(newPoint())).toBe(false);
    expect(pointComplete(newPoint({ kind: 'sketchCurve', name: CURVE }))).toBe(true);
  });
});

describe('the field of the curve', () => {
  it('takes an edge or a curve of a sketch, replaces it with the next and refuses anything else', () => {
    const field = curveField();
    const picked = field.pick(newPoint(), { kind: 'edge', name: EDGE }, STATE);
    expect(picked?.definition.curve).toBe(EDGE);
    expect(
      picked === null ? null : field.pick(picked, { kind: 'sketchCurve', name: CURVE }, STATE)?.definition.curve,
    ).toBe(CURVE);
    expect(field.pick(newPoint(), { kind: 'face', name: FACE }, STATE)).toBeNull();
    expect(picked === null ? [] : field.items(picked)).toEqual([{ kind: 'name', name: EDGE }]);
    expect(picked === null ? null : field.remove(picked, { kind: 'name', name: EDGE }).definition.curve).toBeNull();
    expect(picked === null ? null : field.renamed(picked, (name) => name + 100).definition.curve).toBe(EDGE + 100);
  });
});

describe('placement', () => {
  it('places a point on a curve the context menu was opened on, not on a face', () => {
    expect(POINT_FEATURE.placement?.spec(STATE, { kind: 'edge', name: EDGE })?.definition.curve).toBe(EDGE);
    expect(POINT_FEATURE.placement?.spec(STATE, { kind: 'face', name: FACE })).toBeNull();
  });
});

describe('pickedPoint', () => {
  it('takes a construction point as a point, as a vertex', () => {
    expect(pickedPoint({ kind: 'point', name: POINT })).toEqual({ type: 'on', reference: POINT });
    expect(pickedPoint({ kind: 'origin' })).toEqual(DEFAULT_POINT_CHOICE);
  });
});
