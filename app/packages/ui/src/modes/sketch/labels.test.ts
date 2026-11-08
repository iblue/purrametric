import { describe, expect, it } from 'vitest';

import { translate } from '../../i18n/i18n';
import { constraintKindKey, sketchLabels } from './labels';

describe('sketchLabels', () => {
  const labels = sketchLabels('en');

  it('writes the symbol of a relation, and none for a dimension', () => {
    expect(labels.glyph({ type: 'horizontalLine', line: 1 })).toBe(translate('en', 'glyph.horizontal'));
    expect(labels.glyph({ type: 'equalRadius', a: 1, b: 2 })).toBe(translate('en', 'glyph.equal'));
    expect(labels.glyph({ type: 'radius', circle: 1, value: 2 })).toBeNull();
  });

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

  it('writes an inference as the symbol of its alignment', () => {
    expect(labels.inference('vertical')).toBe(translate('en', 'glyph.vertical'));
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
