import { describe, expect, it } from 'vitest';

import { translate } from '../../i18n/i18n';
import { constraintKindKey, sketchLabels } from './labels';

describe('sketchLabels', () => {
  const labels = sketchLabels('en');

  it('writes a dimension with its kind, a length in millimetres and an angle in degrees', () => {
    expect(labels.dimension({ type: 'pointPointDistance', a: 1, b: 2, value: 12.5 })).toBe(
      translate('en', 'dimension.length', { value: 12.5 }),
    );
    expect(labels.dimension({ type: 'diameter', circle: 1, value: 6 })).toBe(
      translate('en', 'dimension.diameter', { value: 6 }),
    );
    expect(labels.dimension({ type: 'arcAngle', arc: 1, value: Math.PI / 2 })).toBe(
      translate('en', 'dimension.angle', { value: 90 }),
    );
  });

  it('writes a distance ratio as a factor, without a unit of length', () => {
    const text = labels.dimension({ type: 'distanceRatio', a: 1, b: 2, c: 3, d: 4, parts: 3, value: 0.25 });
    expect(text).toBe(translate('en', 'dimension.ratio', { value: 0.25 }));
    expect(text).toBe('×0.25');
  });
});

describe('constraintKindKey', () => {
  it('names a constraint by the command that adds it, both alignments of a kind alike', () => {
    expect(constraintKindKey({ type: 'tangent', curveA: 1, curveB: 2 })).toBe('constraint.tangent');
    expect(constraintKindKey({ type: 'horizontalLine', line: 1 })).toBe('constraint.horizontal');
    expect(constraintKindKey({ type: 'verticalPoints', a: 1, b: 2 })).toBe('constraint.vertical');
  });

  it('names a dimension by its kind of value, every distance between objects alike', () => {
    expect(constraintKindKey({ type: 'radius', circle: 1, value: 2 })).toBe('constraint.radius');
    expect(constraintKindKey({ type: 'pointLineDistance', point: 1, line: 2, value: 3 })).toBe('constraint.distance');
    expect(constraintKindKey({ type: 'horizontalDistance', a: 1, b: 2, value: 3 })).toBe(
      'constraint.horizontalDistance',
    );
  });
});
