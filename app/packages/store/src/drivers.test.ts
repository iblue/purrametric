import type { DriverView, FeatureParameter, Revived } from '@purrametric/protocol';
import { describe, expect, it } from 'vitest';

import { expressionOf, sameParameter, withExpression, withNumbers, withoutIndex } from './drivers';

/** The radius of the set `set` of a fillet. */
function radius(set: number): Revived<FeatureParameter> {
  return { type: 'radius', set };
}

/** The place of the entry `entry` of Instances to Vary along `direction`. */
function place(entry: number, direction: 'first' | 'second'): Revived<FeatureParameter> {
  return { type: 'modifiedPlace', entry, direction };
}

/** The radius at the control `control` of the set `set` of a fillet. */
function controlSize(set: number, control: number): Revived<FeatureParameter> {
  return { type: 'controlSize', set, control };
}

/** The expression `expression` of the number `number`. */
function driver(number: Revived<FeatureParameter>, expression: string): Revived<DriverView> {
  return { number, expression };
}

describe('sameParameter', () => {
  it('is the same variant with the same fields, in any order of writing', () => {
    expect(sameParameter({ type: 'extent' }, { type: 'extent' })).toBe(true);
    expect(sameParameter(place(1, 'first'), { direction: 'first', entry: 1, type: 'modifiedPlace' })).toBe(true);
  });

  it('tells apart numbers of one variant by their index or side, and variants with the same fields', () => {
    expect(sameParameter(radius(0), radius(1))).toBe(false);
    expect(sameParameter(place(0, 'first'), place(0, 'second'))).toBe(false);
    expect(sameParameter({ type: 'count', direction: 'first' }, { type: 'spacing', direction: 'first' })).toBe(false);
    expect(sameParameter({ type: 'extent' }, radius(0))).toBe(false);
  });
});

describe('the expressions of a draft', () => {
  const expressions = [driver({ type: 'extent' }, 'w'), driver(radius(0), 'r/2')];

  it('give the text of a number, none for a number without one', () => {
    expect(expressionOf(expressions, radius(0))).toBe('r/2');
    expect(expressionOf(expressions, radius(1))).toBeNull();
  });

  it('take a new text of a number in place of its old one, and lose it for none', () => {
    expect(withExpression(expressions, radius(0), 'r')).toEqual([
      driver({ type: 'extent' }, 'w'),
      driver(radius(0), 'r'),
    ]);
    expect(withExpression(expressions, radius(1), '2')).toEqual([...expressions, driver(radius(1), '2')]);
    expect(withExpression(expressions, { type: 'extent' }, null)).toEqual([driver(radius(0), 'r/2')]);
    expect(withExpression([], radius(1), null)).toEqual([]);
  });

  it('keep only those of the numbers the parameters have, the same list when all stay', () => {
    expect(withNumbers(expressions, [radius(0)])).toEqual([driver(radius(0), 'r/2')]);
    expect(withNumbers(expressions, [])).toEqual([]);
    expect(withNumbers(expressions, [radius(0), { type: 'extent' }])).toBe(expressions);
  });
});

describe('withoutIndex', () => {
  it('drops the expressions of the set removed and moves those of the later sets down by one', () => {
    const expressions = [driver(radius(0), 'a'), driver(radius(1), 'b'), driver(radius(2), 'c')];
    expect(withoutIndex(expressions, 'set', 1)).toEqual([driver(radius(0), 'a'), driver(radius(1), 'c')]);
    expect(withoutIndex(expressions, 'set', 2)).toEqual([driver(radius(0), 'a'), driver(radius(1), 'b')]);
  });

  it('renumbers only the numbers addressed by the field, and keeps every other one', () => {
    const expressions = [
      driver(place(0, 'first'), 'a'),
      driver(place(1, 'second'), 'b'),
      driver(radius(1), 'c'),
      driver({ type: 'count', direction: 'first' }, 'n'),
    ];
    expect(withoutIndex(expressions, 'entry', 0)).toEqual([
      driver(place(0, 'second'), 'b'),
      driver(radius(1), 'c'),
      driver({ type: 'count', direction: 'first' }, 'n'),
    ]);
  });

  it('renumbers the controls of the set of its scope only, and a removed set takes its controls along', () => {
    const expressions = [
      driver(controlSize(0, 1), 'a'),
      driver(controlSize(1, 0), 'b'),
      driver(controlSize(1, 1), 'c'),
      driver(controlSize(1, 2), 'd'),
      driver(radius(1), 'r'),
    ];
    expect(withoutIndex(expressions, 'control', 1, { set: 1 })).toEqual([
      driver(controlSize(0, 1), 'a'),
      driver(controlSize(1, 0), 'b'),
      driver(controlSize(1, 1), 'd'),
      driver(radius(1), 'r'),
    ]);
    expect(withoutIndex(expressions, 'set', 0)).toEqual([
      driver(controlSize(0, 0), 'b'),
      driver(controlSize(0, 1), 'c'),
      driver(controlSize(0, 2), 'd'),
      driver(radius(0), 'r'),
    ]);
  });

  it('without a scope removes the index from every set, as a field no other field holds does', () => {
    const expressions = [
      driver(controlSize(0, 0), 'a'),
      driver(controlSize(1, 0), 'b'),
      driver(controlSize(1, 1), 'c'),
    ];
    expect(withoutIndex(expressions, 'control', 0)).toEqual([driver(controlSize(1, 0), 'c')]);
  });
});
