import type { CurveImageKind } from '@purrametric/protocol';
import { named } from '@purrametric/store';
import { describe, expect, it } from 'vitest';

import { centerUnder, imageSources, lineUnder, pathUnder } from './picks';
import { lookupSketch } from './sketch-model';
import { LINE_1, MODEL, MODEL_LOOKUP, SPATIAL_SKETCH, TEST_LOOKUP, TEST_OUTSIDE, TEST_SKETCH } from './sketch.fixture';
import type { SketchHit } from './snap';
import type { ToolInput } from './tools';

/** The second line, the circle and the arc of the test sketch. */
const LINE_2 = 4;
const CIRCLE = 6;
const ARC = 8;

/** A hit on a curve. */
function curve(name: number, turn = 0): SketchHit {
  return { kind: 'curve', name, turn, position: [1, 2, 0] };
}

/** The centre a pointer on a hit picks, snapped to nothing. */
function centerAt(hit: SketchHit | null, lookup = MODEL_LOOKUP) {
  const input: ToolInput = { snap: null, position: [1, 2, 0], hit, screen: { x: 0, y: 0 }, toggle: false };
  return centerUnder(input, lookup);
}

describe('imageSources', () => {
  it('takes entities once each and leaves out bare points, constraints and unknown names', () => {
    expect(imageSources([CIRCLE, 1, LINE_2, 13, CIRCLE, 9999], TEST_LOOKUP)).toEqual([CIRCLE, LINE_2]);
  });

  it('takes the point entity on a selected point', () => {
    const entity = {
      name: 70,
      geometry: { type: 'point', point: 7 } as const,
      construction: false,
      defined: false,
      polylines: [],
      derivation: null,
      copy: null,
      instance: null,
    };
    const lookup = lookupSketch({ ...TEST_SKETCH, entities: [...TEST_SKETCH.entities, entity] });
    expect(imageSources([7], lookup)).toEqual([70]);
  });

  it('takes curves outside the sketch, which the kernel refuses with what to do, and no other object there', () => {
    const outside = [MODEL.line, MODEL.vertex, MODEL.face, MODEL.plane, MODEL.spline];
    expect(imageSources(outside, MODEL_LOOKUP)).toEqual([MODEL.line, MODEL.spline]);
  });
});

describe('lineUnder', () => {
  it('finds a circle of the model seen edge-on, which is a line in the sketch', () => {
    const images = new Map([[MODEL.circle, { type: 'line', direction: [0, 1, 0] } as const]]);
    const lookup = lookupSketch(TEST_SKETCH, TEST_OUTSIDE, images);
    expect(lineUnder(curve(MODEL.circle), lookup)).toEqual({ name: MODEL.circle, turn: 0 });
  });

  it('finds a line of the sketch and of the model, as found on its turn, and nothing else', () => {
    expect(lineUnder(curve(LINE_1, 2), TEST_LOOKUP)).toEqual({ name: LINE_1, turn: 2 });
    expect(lineUnder(curve(MODEL.line), MODEL_LOOKUP)).toEqual({ name: MODEL.line, turn: 0 });
    for (const hit of [curve(CIRCLE), curve(MODEL.circle), { kind: 'point', name: 1, turn: 0 } as const, null]) {
      expect(lineUnder(hit, MODEL_LOOKUP)).toBeNull();
    }
  });
});

/** The centre picked on the circle of the model where a sketch has `image` of it. */
function centerOfCircle(sketch: typeof TEST_SKETCH, image: CurveImageKind) {
  return centerAt(curve(MODEL.circle), lookupSketch(sketch, TEST_OUTSIDE, new Map([[MODEL.circle, image]])));
}

describe('centerUnder', () => {
  it('takes the centre of a circle of the model seen edge-on, but not of one a 3D sketch takes as it is', () => {
    expect(centerOfCircle(TEST_SKETCH, { type: 'line', direction: [0, 1, 0] })?.shown).toBe(MODEL.circle);
    expect(centerOfCircle(SPATIAL_SKETCH, { type: 'fixedCurve' })).toBeNull();
  });

  it('takes a point, of the sketch or of the model, and the centre of a circle or an arc', () => {
    expect(centerAt({ kind: 'point', name: 3, turn: 0 })).toEqual({ ref: named(3), shown: 3 });
    expect(centerAt({ kind: 'point', name: MODEL.vertex, turn: 0 })).toEqual({
      ref: named(MODEL.vertex),
      shown: MODEL.vertex,
    });
    expect(centerAt(curve(CIRCLE))).toEqual({ ref: named(7), shown: 7 });
    expect(centerAt(curve(ARC))).toEqual({ ref: named(9), shown: 9 });
    expect(centerAt(curve(MODEL.circle))).toEqual({
      ref: { type: 'pointOf', curve: MODEL.circle, role: 'center' },
      shown: MODEL.circle,
    });
  });

  it('takes no line, no face and nothing beside everything', () => {
    for (const hit of [curve(LINE_2), curve(MODEL.line), { kind: 'face', name: MODEL.face } as const, null]) {
      expect(centerAt(hit)).toBeNull();
    }
  });
});

describe('pathUnder', () => {
  it('is a curve with a start and an end, or a fixed one, of the sketch or of the model', () => {
    for (const name of [LINE_1, ARC, MODEL.line, MODEL.arc, MODEL.spline, MODEL.helix]) {
      expect(pathUnder(curve(name, 1), MODEL_LOOKUP)).toEqual({ name, turn: 1 });
    }
    for (const name of [CIRCLE, MODEL.circle, MODEL.ellipse, MODEL.face, MODEL.plane]) {
      expect(pathUnder(curve(name), MODEL_LOOKUP)).toBeNull();
    }
    expect(pathUnder(null, MODEL_LOOKUP)).toBeNull();
    // A 3D sketch takes a closed circle of the model as a fixed curve, around which a pattern goes.
    const inSpace = lookupSketch(SPATIAL_SKETCH, TEST_OUTSIDE);
    expect(pathUnder(curve(MODEL.circle), inSpace)).toEqual({ name: MODEL.circle, turn: 0 });
  });
});
