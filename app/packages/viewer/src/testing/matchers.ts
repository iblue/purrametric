// Matchers for the tests: vectors and number lists compared component by component within a precision.
import { expect } from 'vitest';

/** The default number of decimal digits that must agree. */
const DEFAULT_DIGITS = 6;

/** A matcher for a list of numbers, each within `digits` decimal digits of `values`. */
export function near(values: readonly number[], digits: number = DEFAULT_DIGITS): unknown[] {
  return values.map((v) => expect.closeTo(v, digits));
}
