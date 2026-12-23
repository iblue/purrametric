import { describe, expect, it } from 'vitest';

import { translate } from '../../i18n/i18n';
import { RADIANS_PER_DEGREE } from '../../features/expression';
import { constraintKindKey, constraintLabel, flatStatus, sketchLabels, strainLegendMark } from './labels';

describe('sketchLabels', () => {
  const labels = sketchLabels('en');

  it('writes a dimension with its kind, a length in millimetres and an angle in degrees', () => {
    expect(labels.dimension({ type: 'pointPointDistance', value: 12.5 }, false)).toBe(
      translate('en', 'dimension.length', { value: 12.5 }),
    );
    expect(labels.dimension({ type: 'diameter', value: 6 }, false)).toBe(
      translate('en', 'dimension.diameter', { value: 6 }),
    );
    expect(labels.dimension({ type: 'arcAngle', value: Math.PI / 2 }, false)).toBe(
      translate('en', 'dimension.angle', { value: 90 }),
    );
  });

  it('writes a distance ratio as a factor, without a unit of length', () => {
    const text = labels.dimension({ type: 'distanceRatio', value: 0.25 }, false);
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

describe('flatStatus', () => {
  const flat = {
    laid: null,
    turns: [],
    cut: null,
    faceCount: 3,
    largestStrain: null,
    largestAngleChange: null,
    goesAround: false,
  };

  it('counts the Faces and says that every length is true where they unroll', () => {
    expect(flatStatus('en', flat)).toBe('3 faces · lengths true');
    expect(flatStatus('de', flat)).toBe('3 Flächen · Längen wahr');
  });

  it('writes one Face in the form for one', () => {
    expect(flatStatus('en', { ...flat, faceCount: 1 })).toBe('1 face · lengths true');
    expect(flatStatus('de', { ...flat, faceCount: 1 })).toBe('1 Fläche · Längen wahr');
  });

  it('says by how much the lengths change at most, as a percentage in the numbers of the language', () => {
    expect(flatStatus('en', { ...flat, largestStrain: 0.024, largestAngleChange: 0 })).toBe(
      '3 faces · lengths change by up to 2.4 % in the flat',
    );
    expect(flatStatus('de', { ...flat, largestStrain: 0.024, largestAngleChange: 0 })).toBe(
      '3 Flächen · Längen ändern sich in der Abwicklung um bis zu 2,4 %',
    );
  });

  it('adds by how much the angles change at most, in degrees, where the flat changes them', () => {
    const strained = { ...flat, largestStrain: 0.024, largestAngleChange: 1.3 * RADIANS_PER_DEGREE };
    expect(flatStatus('en', strained)).toBe(
      '3 faces · lengths change by up to 2.4 %, angles by up to 1.3° in the flat',
    );
    expect(flatStatus('de', strained)).toBe(
      '3 Flächen · Längen ändern sich in der Abwicklung um bis zu 2,4 %, Winkel um bis zu 1,3°',
    );
  });

  it('adds that the flat goes around where the Faces form a band', () => {
    expect(flatStatus('en', { ...flat, goesAround: true })).toBe('3 faces · lengths true · goes around');
    expect(flatStatus('de', { ...flat, faceCount: 1, goesAround: true })).toBe(
      '1 Fläche · Längen wahr · läuft ringsum',
    );
  });
});

describe('strainLegendMark', () => {
  it('writes the largest change of lengths as a percentage and of angles in degrees, in the numbers of the language', () => {
    expect(strainLegendMark('en', 'length', 0.024)).toBe('2.4 %');
    expect(strainLegendMark('de', 'length', 0.024)).toBe('2,4 %');
    expect(strainLegendMark('en', 'angle', 1.3 * RADIANS_PER_DEGREE)).toBe('1.3°');
    expect(strainLegendMark('de', 'angle', 1.3 * RADIANS_PER_DEGREE)).toBe('1,3°');
  });
});

describe('constraintLabel', () => {
  it('names a constraint by its kind and its own name', () => {
    const tangent = { type: 'tangent', curveA: 1, curveB: 2 } as const;
    expect(constraintLabel('en', tangent, 'Constraint 2')).toBe('Tangent Constraint 2');
    expect(constraintLabel('de', tangent, 'Constraint 2')).toBe('Constraint 2 (Tangential)');
  });
});
