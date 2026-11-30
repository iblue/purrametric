import { describe, expect, it } from 'vitest';

import {
  displayValue,
  enteredWireValue,
  evaluateExpression,
  positiveWireValue,
  RADIANS_PER_DEGREE,
  wireValue,
} from './expression';

describe('evaluateExpression', () => {
  it('reads numbers with a decimal comma or point, and the operations in their order', () => {
    expect(evaluateExpression('25,4', 'length')).toBe(25.4);
    expect(evaluateExpression(' 2*(10+5) - 4/2 ', 'length')).toBe(28);
    expect(evaluateExpression('2^3^2', 'length')).toBe(512);
    expect(evaluateExpression('-3+10', 'length')).toBe(7);
  });

  it('converts lengths to millimetres and knows pi, sqrt and the trigonometry of degrees', () => {
    expect(evaluateExpression('1in', 'length')).toBeCloseTo(25.4);
    expect(evaluateExpression('2cm + 5mm', 'length')).toBeCloseTo(25);
    expect(evaluateExpression('0.1 m', 'length')).toBeCloseTo(100);
    expect(evaluateExpression('sqrt(2)*sqrt(2)', 'length')).toBeCloseTo(2);
    expect(evaluateExpression('2*pi', 'length')).toBeCloseTo(2 * Math.PI);
    expect(evaluateExpression('100*sin(30)', 'length')).toBeCloseTo(50);
  });

  it('takes angles in degrees and refuses the units of the other kind', () => {
    expect(evaluateExpression('90-30deg', 'angle')).toBe(60);
    expect(evaluateExpression('45°', 'angle')).toBe(45);
    expect(evaluateExpression('45°', 'length')).toBeNull();
    expect(evaluateExpression('3mm', 'angle')).toBeNull();
  });

  it('has no value for what is no expression', () => {
    const texts = ['', '2+', '(3', 'foo(2)', '3 4', '1/0', 'abc', '2 $'];
    expect(texts.map((text) => evaluateExpression(text, 'length'))).toEqual(texts.map(() => null));
  });
});

describe('the value on the wire', () => {
  it('sends a percentage as a share and curvatures as they are, without units', () => {
    expect(wireValue('percent', 5)).toBeCloseTo(0.05);
    expect(displayValue('percent', 0.05)).toBeCloseTo(5);
    expect(wireValue('curvature', 0.2)).toBe(0.2);
    expect(displayValue('gaussianCurvature', 0.04)).toBe(0.04);
    expect(positiveWireValue('10', 'percent')).toBeCloseTo(0.1);
    for (const unit of ['percent', 'curvature', 'gaussianCurvature'] as const) {
      expect(positiveWireValue('2mm', unit)).toBeNull();
    }
  });

  it('converts density from g/cm³ to g/mm³ once and accepts only positive unitless expressions', () => {
    expect(wireValue('density', 7.85)).toBeCloseTo(0.00785);
    expect(displayValue('density', 0.00785)).toBeCloseTo(7.85);
    expect(positiveWireValue('2*3,925', 'density')).toBeCloseTo(0.00785);
    for (const text of ['0', '-1', '2mm', '3deg', '1/0']) {
      expect(positiveWireValue(text, 'density')).toBeNull();
    }
  });
  it('is an angle in radians, entered and shown in degrees', () => {
    expect(wireValue('angle', 180)).toBeCloseTo(Math.PI);
    expect(displayValue('angle', Math.PI / 2)).toBeCloseTo(90);
    expect(wireValue('angle', 30)).toBe(30 * RADIANS_PER_DEGREE);
  });

  it('is a length in millimetres as entered', () => {
    expect(wireValue('length', 12.5)).toBe(12.5);
    expect(displayValue('length', 12.5)).toBe(12.5);
  });
});

describe('positiveWireValue', () => {
  it('is the value on the wire of a positive expression', () => {
    expect(positiveWireValue('2cm + 5mm', 'length')).toBeCloseTo(25);
    expect(positiveWireValue('90', 'angle')).toBeCloseTo(Math.PI / 2);
  });

  it('is none for zero, a negative value and what is no expression of the unit', () => {
    expect(positiveWireValue('0', 'length')).toBeNull();
    expect(positiveWireValue('-5', 'length')).toBeNull();
    expect(positiveWireValue('abc', 'length')).toBeNull();
    expect(positiveWireValue('3mm', 'angle')).toBeNull();
  });
});

describe('enteredWireValue', () => {
  it('takes an acute angle only strictly between its ends', () => {
    expect(enteredWireValue('45', 'angle', 'acute')).toBeCloseTo(Math.PI / 4);
    expect(enteredWireValue('0', 'angle', 'acute')).toBeNull();
    expect(enteredWireValue('90', 'angle', 'acute')).toBeNull();
    expect(enteredWireValue('-1', 'angle', 'acute')).toBeNull();
  });

  it('takes an angle below a half turn only strictly between 0 and 180°', () => {
    expect(enteredWireValue('118', 'angle', 'belowHalfTurn')).toBeCloseTo((118 * Math.PI) / 180);
    expect(enteredWireValue('90', 'angle', 'belowHalfTurn')).toBeCloseTo(Math.PI / 2);
    expect(enteredWireValue('0', 'angle', 'belowHalfTurn')).toBeNull();
    expect(enteredWireValue('180', 'angle', 'belowHalfTurn')).toBeNull();
    expect(enteredWireValue('-1', 'angle', 'belowHalfTurn')).toBeNull();
  });

  it('takes an angle below a full turn only strictly between 0 and 360°', () => {
    expect(enteredWireValue('270', 'angle', 'belowFullTurn')).toBeCloseTo((3 * Math.PI) / 2);
    expect(enteredWireValue('0', 'angle', 'belowFullTurn')).toBeNull();
    expect(enteredWireValue('360', 'angle', 'belowFullTurn')).toBeNull();
    expect(enteredWireValue('1200', 'angle', 'belowFullTurn')).toBeNull();
  });

  it('takes a number of revolutions as it is, without a unit, not necessarily whole', () => {
    expect(enteredWireValue('2.5', 'revolutions', 'positive')).toBe(2.5);
    expect(enteredWireValue('10 / 4', 'revolutions', 'positive')).toBe(2.5);
    expect(enteredWireValue('0', 'revolutions', 'positive')).toBeNull();
  });

  it('takes a factor as it is, without a unit', () => {
    expect(enteredWireValue('1.5', 'factor', 'positive')).toBe(1.5);
    expect(enteredWireValue('2 / 4', 'factor', 'positive')).toBe(0.5);
    expect(enteredWireValue('0', 'factor', 'positive')).toBeNull();
  });

  it('takes a share from 0 % to 100 % of the whole and nothing beyond', () => {
    expect(enteredWireValue('50', 'percent', 'share')).toBe(0.5);
    expect(enteredWireValue('0', 'percent', 'share')).toBe(0);
    expect(enteredWireValue('100', 'percent', 'share')).toBe(1);
    expect(enteredWireValue('101', 'percent', 'share')).toBeNull();
    expect(enteredWireValue('-1', 'percent', 'share')).toBeNull();
  });

  it('takes zero but no negative value in the range that is not negative', () => {
    expect(enteredWireValue('0', 'length', 'nonNegative')).toBe(0);
    expect(enteredWireValue('0', 'angle', 'nonNegative')).toBe(0);
    expect(enteredWireValue('12.5', 'length', 'nonNegative')).toBe(12.5);
    expect(enteredWireValue('30', 'angle', 'nonNegative')).toBeCloseTo(Math.PI / 6);
    expect(enteredWireValue('-0.1', 'length', 'nonNegative')).toBeNull();
    expect(enteredWireValue('-1', 'angle', 'nonNegative')).toBeNull();
  });

  it('takes zero and negative values in the range of any sign, not in the positive one', () => {
    expect(enteredWireValue('-90', 'angle', 'any')).toBeCloseTo(-Math.PI / 2);
    expect(enteredWireValue('0', 'angle', 'any')).toBe(0);
    expect(enteredWireValue('720', 'angle', 'any')).toBeCloseTo(4 * Math.PI);
    expect(enteredWireValue('-90', 'angle', 'positive')).toBeNull();
  });

  it('is none for what is no expression of the unit in either range', () => {
    expect(enteredWireValue('abc', 'angle', 'any')).toBeNull();
    expect(enteredWireValue('3mm', 'angle', 'any')).toBeNull();
  });

  it('is in the positive range what positiveWireValue is', () => {
    expect(enteredWireValue('2cm + 5mm', 'length', 'positive')).toBe(positiveWireValue('2cm + 5mm', 'length'));
  });
});
