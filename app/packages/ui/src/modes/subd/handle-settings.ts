// What the user sets for the handle on the selection of a cage and keeps from one drag to the next: the space of the
// handle, and how softly it moves (how far around the selection the cage follows, and how the influence falls off). The
// handle, the page and the tool Transform have these settings in common: the tool starts with them, and a change in the
// tool changes them. They are kept across reloads, read back with a check of every field.
import type { Revived, SubdSoftSelection } from '@purrametric/protocol';
import type { SubdValue } from '@purrametric/store';

import { numberOf, textOf, type Values } from './tool';
import { DEFAULT_REACH, DEFAULT_RINGS, FALLOFFS, REACHES, RINGS_MAX, softOf, SPACES } from './tools-shape';

/** The space of the handle, as the tool Transform names it. */
export type HandleSpace = (typeof SPACES)[number];

/**
 * How softly the handle moves: how much of the cage around the selection follows it. The amount is a number of rings of
 * edges or a length along the edges, as `reach` says; 0 is not at all, and the amount of the other kind is kept for when
 * the user goes back to it.
 */
export interface Softness {
  readonly reach: (typeof REACHES)[number];
  /** The rings that follow, a whole number from 0 to `RINGS_MAX`. */
  readonly rings: number;
  /** The length along the edges of the cage within which it follows, in millimetres, at least 0. */
  readonly length: number;
  readonly falloff: (typeof FALLOFFS)[number];
}

/** The settings of the handle. */
export interface HandleSettings {
  readonly space: HandleSpace;
  readonly softness: Softness;
}

/** The settings before the user changed any: along the normal of the surface, and nothing follows. */
export const DEFAULT_HANDLE_SETTINGS: HandleSettings = {
  space: 'normal',
  softness: { reach: 'rings', rings: 0, length: 0, falloff: 'smooth' },
};

/** The name the settings are stored under. */
export const HANDLE_SETTINGS_KEY = 'purrametric.subdHandle';

/** Whether anything around the selection follows the handle. */
export function isSoft({ reach, rings, length }: Softness): boolean {
  return (reach === 'rings' ? rings : length) > 0;
}

/** The value of a list that `value` is, or the one of `fallback` for any other value. */
function oneOf<T extends string>(list: readonly T[], value: unknown, fallback: T): T {
  return list.find((candidate) => candidate === value) ?? fallback;
}

/** An object with fields of any kind, or one without fields for what is no object. */
function fieldsOf(value: unknown): Readonly<Record<string, unknown>> {
  return typeof value === 'object' && value !== null ? { ...value } : {};
}

/**
 * The settings a stored text holds; a setting that is missing or invalid is its default.
 *
 * # Preconditions
 * None.
 */
export function parseHandleSettings(text: string | null): HandleSettings {
  let stored: unknown = null;
  try {
    stored = text === null ? null : JSON.parse(text);
  } catch {
    // No settings: what is stored is not ours.
  }
  const { space, softness } = fieldsOf(stored);
  const { reach, rings, length, falloff } = fieldsOf(softness);
  const defaults = DEFAULT_HANDLE_SETTINGS;
  const isRings = typeof rings === 'number' && Number.isInteger(rings) && rings >= 0 && rings <= RINGS_MAX;
  const isLength = typeof length === 'number' && Number.isFinite(length) && length >= 0;
  return {
    space: oneOf(SPACES, space, defaults.space),
    softness: {
      reach: oneOf(REACHES, reach, defaults.softness.reach),
      rings: isRings ? rings : defaults.softness.rings,
      length: isLength ? length : defaults.softness.length,
      falloff: oneOf(FALLOFFS, falloff, defaults.softness.falloff),
    },
  };
}

/**
 * The values of the tool Transform that stand for the settings. The tool has a switch for the soft selection and takes no
 * amount of 0: an amount that is 0 is the one its page starts with, for when the switch is turned on.
 *
 * # Preconditions
 * None.
 */
export function valuesOfSettings({ space, softness }: HandleSettings): Values {
  return {
    space,
    soft: isSoft(softness),
    reach: softness.reach,
    rings: softness.rings > 0 ? softness.rings : DEFAULT_RINGS,
    reachLength: softness.length > 0 ? softness.length : DEFAULT_REACH,
    falloff: softness.falloff,
  };
}

/**
 * The settings the values of the tool Transform stand for: the inverse of `valuesOfSettings`, with both amounts 0 where
 * the soft selection is off.
 *
 * # Preconditions
 * `values` are values of the tool Transform.
 */
export function settingsOfValues(values: Values): HandleSettings {
  const soft = values['soft'] === true;
  const { space, softness } = DEFAULT_HANDLE_SETTINGS;
  return {
    space: oneOf(SPACES, textOf(values, 'space'), space),
    softness: {
      reach: oneOf(REACHES, textOf(values, 'reach'), softness.reach),
      rings: soft ? numberOf(values, 'rings') : 0,
      length: soft ? numberOf(values, 'reachLength') : 0,
      falloff: oneOf(FALLOFFS, textOf(values, 'falloff'), softness.falloff),
    },
  };
}

/**
 * The soft selection of the settings, as the kernel takes it; none where nothing follows.
 *
 * # Preconditions
 * None.
 */
export function softSelectionOf(settings: HandleSettings): Revived<SubdSoftSelection> | null {
  return softOf(valuesOfSettings(settings));
}

/**
 * Whether two values of the tool Transform stand for the same settings, so that a change of its other values is none of
 * the settings.
 *
 * # Preconditions
 * Both are values of the tool Transform.
 */
export function sameSettings(a: Values, b: Values): boolean {
  const keys: readonly string[] = Object.keys(valuesOfSettings(DEFAULT_HANDLE_SETTINGS));
  return keys.every((key): boolean => {
    const [x, y]: readonly (SubdValue | undefined)[] = [a[key], b[key]];
    return x === y;
  });
}
