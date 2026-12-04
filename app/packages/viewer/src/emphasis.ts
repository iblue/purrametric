// Which objects are emphasized and how: the sets the UI gives, resolved per name, and the codes the shaders read.
import type { BasePlane, NameId } from '@purrametric/protocol';

import type { Emphasis, EmphasisSet } from './api';
import { check } from './bug';

/**
 * The code of an object without emphasis. The codes index the colour tables of the palette, and their order is the
 * order of the layers of lines drawn over everything: a faded line lies lowest, an error on top.
 */
export const EMPHASIS_NONE = 0;
export const EMPHASIS_FADED = 1;
export const EMPHASIS_OFFERED = 2;
export const EMPHASIS_HOVER = 3;
export const EMPHASIS_SELECTED = 4;
export const EMPHASIS_ERROR = 5;

/** The number of emphasis codes, the length of every colour table indexed by them. */
export const EMPHASIS_LEVELS = 6;

/** A table with one entry per emphasis code. */
export type EmphasisTable<T> = readonly [none: T, faded: T, offered: T, hover: T, selected: T, error: T];

/**
 * The entry of a table for an emphasis code.
 *
 * # Preconditions
 * `code` is one of the emphasis codes.
 *
 * # Errors
 * Throws `ViewerBug` for another number.
 */
export function entryFor<T>(table: EmphasisTable<T>, code: number): T {
  const entry = table[code];
  check(entry !== undefined, `no emphasis code ${code}`);
  return entry;
}

/** The codes of the emphases. */
const CODES: Readonly<Record<Emphasis, number>> = {
  faded: EMPHASIS_FADED,
  offered: EMPHASIS_OFFERED,
  hover: EMPHASIS_HOVER,
  selected: EMPHASIS_SELECTED,
  error: EMPHASIS_ERROR,
};

/** The code of an emphasis. */
export function emphasisCode(emphasis: Emphasis): number {
  return CODES[emphasis];
}

/**
 * Which emphasis wins when an object is in several sets: the hover shows what a click would take, so it is on top;
 * an error must not hide behind a selection; what is offered or faded gives way to every emphasis that names the
 * object for itself, and fading to the offer, which asks for the object.
 */
const PRIORITY: Readonly<Record<Emphasis, number>> = { faded: 1, offered: 2, selected: 3, error: 4, hover: 5 };

/** Sets the emphasis of `key` unless it already has one of higher priority. */
function raise<K>(map: Map<K, Emphasis>, key: K, emphasis: Emphasis): void {
  const current = map.get(key);
  if (current === undefined || PRIORITY[emphasis] > PRIORITY[current]) {
    map.set(key, emphasis);
  }
}

/** The emphasis of each object, resolved over all sets. */
export interface ResolvedEmphasis {
  readonly names: ReadonlyMap<NameId, Emphasis>;
  readonly basePlanes: ReadonlyMap<BasePlane, Emphasis>;
}

/**
 * The emphasis of every object named in the sets; an object in several sets gets the one of highest priority (hover,
 * then error, selected, offered and faded).
 *
 * # Cost
 * O(n) for n names in all sets.
 */
export function resolveEmphasis(sets: readonly EmphasisSet[]): ResolvedEmphasis {
  const names = new Map<NameId, Emphasis>();
  const basePlanes = new Map<BasePlane, Emphasis>();
  for (const set of sets) {
    for (const name of set.names) {
      raise(names, name, set.emphasis);
    }
    for (const plane of set.basePlanes ?? []) {
      raise(basePlanes, plane, set.emphasis);
    }
  }
  return { names, basePlanes };
}

/** The code of a name's emphasis, [`EMPHASIS_NONE`] if it has none. */
export function codeOf<K>(map: ReadonlyMap<K, Emphasis>, key: K): number {
  const emphasis = map.get(key);
  return emphasis === undefined ? EMPHASIS_NONE : emphasisCode(emphasis);
}
