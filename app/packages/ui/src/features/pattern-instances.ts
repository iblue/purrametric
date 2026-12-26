// What every pattern has in common, of bodies and features, of components and of a sketch: its instances by their
// index, which of them it skips, and the numbers a new one starts with.
import type { InstanceIndex, Revived } from '@purrametric/protocol';

/** The least number of instances along a direction or about an axis: what is repeated itself, no copy. */
export const MIN_INSTANCES = 1;

/** The code of the error of a pattern with more instances than the kernel makes. */
export const TOO_MANY_INSTANCES = 'Parameter.TooManyInstances';

/** The codes of the errors of a count: too few instances and too many. */
export const COUNT_FAILURES: ReadonlySet<string> = new Set(['Parameter.InstanceCountZero', TOO_MANY_INSTANCES]);

/** The spacing of a new pattern in millimetres: a step that shows on a part of usual size. */
export const DEFAULT_LINEAR_SPACING = 10;

/** The number of instances of a new direction, what is repeated included: one copy. */
export const DEFAULT_LINEAR_COUNT = 2;

/**
 * The number of instances of a new circular pattern, what is repeated included: a quarter turn apart; of one along a
 * curve as many over its length.
 */
export const DEFAULT_CIRCULAR_COUNT = 4;

/** The index of an instance of a pattern. */
type Index = Revived<InstanceIndex>;

/** Whether two indices name the same instance. */
export function sameInstance(a: Index, b: Index): boolean {
  return a.first === b.first && a.second === b.second;
}

/** The instances to skip without `index`, which is brought back. */
export function withoutSkip(skip: readonly Index[], index: Index): readonly Index[] {
  return skip.filter((s) => !sameInstance(s, index));
}

/**
 * The instances to skip with `index` skipped, if it was not, or brought back, if it was; the others stay in their
 * order, a new one comes last.
 *
 * # Preconditions
 * None.
 */
export function toggledSkip(skip: readonly Index[], index: Index): readonly Index[] {
  return skip.some((s) => sameInstance(s, index))
    ? withoutSkip(skip, index)
    : [...skip, { first: index.first, second: index.second }];
}
