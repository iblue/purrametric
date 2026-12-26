import { describe, expect, it } from 'vitest';

import {
  displayValue,
  drivenText,
  errorPlace,
  evaluatedWireValue,
  FULL_TURN,
  HALF_TURN,
  numberKind,
  plainNumber,
  plainWireValue,
  rangeRefusal,
  type ValueRange,
  RADIANS_PER_DEGREE,
  RIGHT_ANGLE,
  unitOfKind,
  wireValue,
  withinRange,
} from './expression';

describe('the value on the wire', () => {
  it('sends a percentage as a share and curvatures as they are, without units', () => {
    expect(wireValue('percent', 5)).toBeCloseTo(0.05);
    expect(displayValue('percent', 0.05)).toBeCloseTo(5);
    expect(wireValue('curvature', 0.2)).toBe(0.2);
    expect(displayValue('gaussianCurvature', 0.04)).toBe(0.04);
  });

  it('converts density from g/cm³ to g/mm³ once', () => {
    expect(wireValue('density', 7.85)).toBeCloseTo(0.00785);
    expect(displayValue('density', 0.00785)).toBeCloseTo(7.85);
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

describe('the kind of number the kernel evaluates an entry as', () => {
  it('is a length, an angle or a percentage for those units, and plain for every other one', () => {
    expect(numberKind('length')).toBe('length');
    expect(numberKind('angle')).toBe('angle');
    expect(numberKind('percent')).toBe('percent');
    for (const unit of ['density', 'curvature', 'gaussianCurvature', 'factor', 'revolutions'] as const) {
      expect(numberKind(unit)).toBe('plain');
    }
  });

  it('gives back the unit of a kind, a count shown as a plain factor', () => {
    for (const unit of ['length', 'angle', 'percent'] as const) {
      expect(unitOfKind(numberKind(unit))).toBe(unit);
    }
    expect(unitOfKind('plain')).toBe('factor');
    expect(unitOfKind('count')).toBe('factor');
  });

  it('takes the kernel value of a length, an angle and a percentage as it is, and converts a plain one', () => {
    expect(evaluatedWireValue('angle', Math.PI)).toBe(Math.PI);
    expect(evaluatedWireValue('percent', 0.25)).toBe(0.25);
    // A plain number evaluated for a density is in the unit of the field, as a plain number typed is.
    expect(evaluatedWireValue('density', 7.85)).toBe(wireValue('density', 7.85));
    expect(evaluatedWireValue('factor', 2)).toBe(2);
  });
});

describe('plainNumber', () => {
  it('reads digits with a decimal point or comma and a leading minus', () => {
    expect(plainNumber('12')).toBe(12);
    expect(plainNumber(' 4,5 ')).toBe(4.5);
    expect(plainNumber('-0.25')).toBe(-0.25);
    expect(plainNumber('.5')).toBe(0.5);
  });

  it('is none for an expression, a unit or nothing, which the kernel evaluates or nobody takes', () => {
    for (const text of ['', '1+2', '2 mm', '=w', 'w', '1e3', '--1', '1,2,3']) {
      expect(plainNumber(text)).toBeNull();
    }
  });
});

describe('withinRange', () => {
  const RANGES: readonly ValueRange[] = [
    'positive',
    'nonNegative',
    'any',
    'acute',
    'belowHalfTurn',
    'upToHalfTurn',
    'belowFullTurn',
    'share',
    'fraction',
    'shareBelowWhole',
  ];

  it('takes no infinite value and none that is no number, in any range', () => {
    for (const range of RANGES) {
      for (const value of [Infinity, -Infinity, NaN]) {
        expect(withinRange(range, value)).toBe(false);
      }
    }
    expect(plainWireValue('9'.repeat(400), 'density', 'positive')).toBeNull();
  });

  it('is said with the ends of the range that are finite', () => {
    expect(rangeRefusal('any').key).toBe('entry.number');
    expect(rangeRefusal('positive')).toMatchObject({ key: 'entry.above', low: 0 });
    expect(rangeRefusal('nonNegative')).toMatchObject({ key: 'entry.from', low: 0 });
    expect(rangeRefusal('acute')).toEqual({ key: 'entry.aboveBelow', low: 0, high: RIGHT_ANGLE });
    expect(rangeRefusal('upToHalfTurn')).toEqual({ key: 'entry.aboveTo', low: 0, high: HALF_TURN });
    expect(rangeRefusal('share')).toEqual({ key: 'entry.fromTo', low: 0, high: 1 });
    expect(rangeRefusal('shareBelowWhole')).toEqual({ key: 'entry.fromBelow', low: 0, high: 1 });
  });

  it('takes an acute angle and angles below a half or a full turn only strictly between their ends', () => {
    expect(withinRange('acute', RIGHT_ANGLE / 2)).toBe(true);
    expect(withinRange('acute', RIGHT_ANGLE)).toBe(false);
    expect(withinRange('belowHalfTurn', HALF_TURN)).toBe(false);
    expect(withinRange('upToHalfTurn', HALF_TURN)).toBe(true);
    expect(withinRange('upToHalfTurn', 0)).toBe(false);
    expect(withinRange('upToHalfTurn', 1.5 * HALF_TURN)).toBe(false);
    expect(withinRange('belowFullTurn', HALF_TURN)).toBe(true);
    expect(withinRange('belowFullTurn', FULL_TURN)).toBe(false);
    expect(withinRange('belowFullTurn', 0)).toBe(false);
  });

  it('takes a share from 0 to the whole and a fraction strictly between them', () => {
    expect(withinRange('share', 0)).toBe(true);
    expect(withinRange('share', 1)).toBe(true);
    expect(withinRange('share', 1.01)).toBe(false);
    expect(withinRange('fraction', 0)).toBe(false);
    expect(withinRange('fraction', 0.5)).toBe(true);
  });

  it('takes a share below the whole from 0 on, as a fraction takes it inside the whole', () => {
    expect(withinRange('shareBelowWhole', 0)).toBe(true);
    expect(withinRange('shareBelowWhole', 1)).toBe(false);
    expect(withinRange('shareBelowWhole', -0.01)).toBe(false);
    for (const value of [0.01, 0.5, 0.99]) {
      expect(withinRange('shareBelowWhole', value)).toBe(withinRange('fraction', value));
    }
  });

  it('takes zero but no negative value when not negative, and any finite value of any sign', () => {
    expect(withinRange('nonNegative', 0)).toBe(true);
    expect(withinRange('nonNegative', -1)).toBe(false);
    expect(withinRange('positive', 0)).toBe(false);
    expect(withinRange('any', -3)).toBe(true);
    expect(withinRange('any', Number.POSITIVE_INFINITY)).toBe(false);
  });
});

describe('plainWireValue', () => {
  it('is the value on the wire of a plain number in the range', () => {
    expect(plainWireValue('90', 'angle', 'belowHalfTurn')).toBeCloseTo(Math.PI / 2);
    expect(plainWireValue('10', 'percent', 'share')).toBeCloseTo(0.1);
    expect(plainWireValue('7,85', 'density', 'positive')).toBeCloseTo(0.00785);
  });

  it('is none outside the range and for an expression, which the field leaves to the kernel', () => {
    expect(plainWireValue('180', 'angle', 'belowHalfTurn')).toBeNull();
    expect(plainWireValue('-1', 'length', 'positive')).toBeNull();
    expect(plainWireValue('2*3', 'length', 'positive')).toBeNull();
  });
});

/** An error of the kernel with the code `code` and the numbers `numbers`, as an evaluation answers it. */
function error(code: string, numbers: number[]) {
  return { code, objects: [], numbers, position: null };
}

describe('errorPlace', () => {
  it('marks a name that is no variable over its length, and an error of an operation at its character', () => {
    expect(errorPlace(error('Expression.UnknownName', [1, 3]), '=abc+1')).toEqual([1, 4]);
    expect(errorPlace(error('Expression.Syntax', [3]), '1+*2')).toEqual([3, 4]);
    expect(errorPlace(error('Expression.NoValue.Divide', [1]), '1/0')).toEqual([1, 2]);
  });

  it('counts the characters as typed, not the units of the string', () => {
    // 𝑥 is one character and two units of a JavaScript string.
    expect(errorPlace(error('Expression.UnknownName', [2, 1]), '𝑥+y')).toEqual([3, 4]);
  });

  it('is none for an error of the whole expression', () => {
    expect(errorPlace(error('Expression.WrongQuantity.Length', []), '10 mm')).toBeNull();
    expect(errorPlace(error('Expression.NotACount', [2.5]), '2.5')).toBeNull();
  });
});

describe('drivenText', () => {
  it('is the expression with a leading = for editing, once', () => {
    expect(drivenText('w/2')).toBe('=w/2');
    expect(drivenText('=w/2')).toBe('=w/2');
  });
});
