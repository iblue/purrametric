import { describe, expect, it } from 'vitest';

import { directionsAt, directionsOf } from './guides';
import { lookupSketch } from './sketch-model';
import { LINE_1, MODEL, MODEL_LOOKUP, TEST_LOOKUP, TEST_SKETCH } from './sketch.fixture';

describe('directionsAt', () => {
  it('offers along and across a line at the point', () => {
    expect(directionsAt(1, TEST_LOOKUP)).toEqual([
      { inference: { kind: 'parallel', curve: LINE_1 }, direction: [1, 0] },
      { inference: { kind: 'perpendicular', curve: LINE_1 }, direction: [-0, 1] },
    ]);
  });

  it('offers the tangent of an arc that ends at the point, and nothing at its middle', () => {
    const sketch = {
      ...TEST_SKETCH,
      points: [
        { name: 20, position: [0, 0, 0] as const, defined: false, derivation: null },
        { name: 21, position: [5, 0, 0] as const, defined: false, derivation: null },
        { name: 22, position: [0, 5, 0] as const, defined: false, derivation: null },
        { name: 23, position: [-5, 0, 0] as const, defined: false, derivation: null },
      ],
      entities: [
        {
          name: 30,
          geometry: { type: 'arc', center: 20, start: 21, mid: 22, end: 23 } as const,
          construction: false,
          defined: false,
          polyline: new Float32Array(),
          derivation: null,
        },
      ],
    };
    const lookup = lookupSketch(sketch);
    const [tangent] = directionsAt(21, lookup);
    expect(tangent?.inference).toEqual({ kind: 'tangent', curve: 30 });
    expect(tangent?.direction[0]).toBeCloseTo(0);
    expect(tangent?.direction[1]).toBeCloseTo(1);
    expect(directionsAt(22, lookup)).toEqual([]);
  });

  it('offers nothing at a point no curve ends at', () => {
    expect(directionsAt(9999, TEST_LOOKUP)).toEqual([]);
  });
});

describe('directionsOf', () => {
  it('reads the direction of a line of the sketch as it lies now', () => {
    const directions = directionsOf([{ name: LINE_1, direction: [0, 1] }], TEST_LOOKUP);
    expect(directions[0]).toEqual({ inference: { kind: 'parallel', curve: LINE_1 }, direction: [1, 0] });
  });

  it('keeps the remembered direction of a line outside the sketch', () => {
    const directions = directionsOf([{ name: MODEL.line, direction: [0, 1] }], MODEL_LOOKUP);
    expect(directions[0]).toEqual({ inference: { kind: 'parallel', curve: MODEL.line }, direction: [0, 1] });
    expect(directions[1]?.inference).toEqual({ kind: 'perpendicular', curve: MODEL.line });
  });

  it('offers nothing for a line that is gone', () => {
    expect(directionsOf([{ name: 9999, direction: [1, 0] }], TEST_LOOKUP)).toEqual([]);
  });
});
