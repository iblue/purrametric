// The expressions of the numbers of a feature being edited: per number of the feature the text the user typed for it,
// or the expression of variables the edited feature already follows there. The kernel evaluates them with the edit
// and keeps those that name a variable as the drivers of the feature. A draft has expressions only for numbers its
// parameters have: a number that goes (e.g. the length of an end that now runs through all) takes its expression
// along, and the removal of a set or an entry renumbers the expressions of the later ones as it renumbers them.
import type { DriverView, FeatureParameter, Revived } from '@purrametric/protocol';

import type { Spec } from './mode';

/**
 * The numbers the parameters `spec` of a feature have, each one a field of its page; the UI's modules of the kinds of
 * features know them.
 */
export type SpecNumbers = (spec: Spec) => readonly Revived<FeatureParameter>[];

/** What addresses a number by an index: the set of a fillet or a chamfer, or the entry of Instances to Vary. */
export type IndexField = 'set' | 'entry';

/**
 * Whether two names of the kernel stand for the same number of a feature: the same variant with the same indices,
 * sides, directions and axes.
 *
 * # Preconditions
 * None.
 */
export function sameParameter(a: Revived<FeatureParameter>, b: Revived<FeatureParameter>): boolean {
  const fields: Readonly<Record<string, unknown>> = b;
  return (
    Object.keys(a).length === Object.keys(b).length && Object.entries(a).every(([key, value]) => fields[key] === value)
  );
}

/**
 * The text of the number `number` in `expressions`, none if it has none.
 *
 * # Preconditions
 * None.
 */
export function expressionOf(
  expressions: readonly Revived<DriverView>[],
  number: Revived<FeatureParameter>,
): string | null {
  return expressions.find((driver) => sameParameter(driver.number, number))?.expression ?? null;
}

/**
 * `expressions` with the text of the number `number` set to `text`, or without one for none; the others keep their
 * order.
 *
 * # Preconditions
 * None.
 */
export function withExpression(
  expressions: readonly Revived<DriverView>[],
  number: Revived<FeatureParameter>,
  text: string | null,
): readonly Revived<DriverView>[] {
  const others = expressions.filter((driver) => !sameParameter(driver.number, number));
  return text === null ? others : [...others, { number, expression: text }];
}

/**
 * `expressions` restricted to the numbers of `numbers`, in their order in `expressions`: those of numbers the
 * parameters no longer have go. The same list if every one stays, so that an unchanged draft keeps its object.
 *
 * # Preconditions
 * None.
 */
export function withNumbers(
  expressions: readonly Revived<DriverView>[],
  numbers: readonly Revived<FeatureParameter>[],
): readonly Revived<DriverView>[] {
  const kept = expressions.filter((driver) => numbers.some((number) => sameParameter(number, driver.number)));
  return kept.length === expressions.length ? expressions : kept;
}

/** The number `number` after the removal of the set or the entry `index` (see `withoutIndex`), none if it went. */
function renumbered(
  number: Revived<FeatureParameter>,
  field: IndexField,
  index: number,
): Revived<FeatureParameter> | null {
  if (field === 'set' && 'set' in number) {
    if (number.set === index) {
      return null;
    }
    return number.set > index ? { ...number, set: number.set - 1 } : number;
  }
  if (field === 'entry' && 'entry' in number) {
    if (number.entry === index) {
      return null;
    }
    return number.entry > index ? { ...number, entry: number.entry - 1 } : number;
  }
  return number;
}

/**
 * `expressions` after the removal of the set or the entry `index` of the numbers addressed by `field`: the expressions
 * of its numbers go, and those of the later sets or entries move down by one, as their numbers do; every other number
 * keeps its expression.
 *
 * # Preconditions
 * None.
 */
export function withoutIndex(
  expressions: readonly Revived<DriverView>[],
  field: IndexField,
  index: number,
): readonly Revived<DriverView>[] {
  return expressions.flatMap((driver) => {
    const number = renumbered(driver.number, field, index);
    return number === null ? [] : [{ ...driver, number }];
  });
}
