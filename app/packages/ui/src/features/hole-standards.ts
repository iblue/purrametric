// The standard holes of the common metric screws, as presets of the page of a hole: tapped holes of the ISO metric
// coarse threads, clearance holes, counterbores for socket head cap screws and countersinks for countersunk screws. A
// preset only fills the measures of the hole; which preset a hole is follows from its measures (`presetOf`), so that a
// hole keeps no state of the page and a measure changed by hand makes it a custom hole.
//
// The numbers are those of the standards, in millimetres:
// - ISO 261 / ISO 262: the major diameter and the pitch of the coarse threads.
// - ISO 2306 (DIN 336): the tap drill of a coarse thread, the major diameter less about one pitch.
// - ISO 273: the clearance holes of the fine, medium and coarse series.
// - DIN 974-1 (row 1): the counterbores of socket head cap screws (ISO 4762), their diameter and depth.
// - DIN 74 form F: the countersinks of countersunk screws with hexagon socket (ISO 10642), 90°.
//
// Decision: tables of data in the UI, which only fill the measures the user could type; the kernel sees a hole of
// measures and, for a thread, its designation as a code. Rejected: the tables in the kernel, which would know screws
// without needing them for any geometry.
import type { HoleHead, Revived, Thread } from '@purrametric/protocol';

import { RIGHT_ANGLE } from './expression';
import type { ChoiceOption, CodeOption } from './fields';

type Head = Revived<HoleHead>;
type CosmeticThread = Revived<Thread>;

/** What a preset of a hole makes: a hole of its own measures, or one of the standard holes. */
export type HolePreset = 'custom' | 'tapped' | 'clearance' | 'counterbore' | 'countersink';

/** The series of a clearance hole (ISO 273): how much wider than the screw. */
export type ClearanceFit = 'fine' | 'medium' | 'coarse';

/** The clearance holes of a size, by series. */
type Clearances = Readonly<Record<ClearanceFit, number>>;

/** A counterbore of DIN 974-1: its diameter and its depth. */
interface CounterboreSize {
  readonly diameter: number;
  readonly depth: number;
}

/**
 * A size of the ISO metric coarse threads and what the standards give for it.
 *
 * Invariant: the tap drill lies below the major diameter, the clearance holes above it and widen from fine to coarse,
 * and a counterbore and a countersink are wider than the coarse clearance hole.
 */
export interface MetricSize {
  /** The designation of the thread, e.g. M6: a code of the standard, shown as it is. */
  readonly size: string;
  readonly majorDiameter: number;
  readonly pitch: number;
  readonly tapDrill: number;
  readonly clearance: Clearances;
  /** The counterbore for a socket head cap screw, none where DIN 974-1 gives none. */
  readonly counterbore: CounterboreSize | null;
  /** The diameter of the countersink for a countersunk screw, none where DIN 74 form F gives none. */
  readonly countersink: number | null;
}

/** The full angle of the countersinks of DIN 74 form F: that of the heads of ISO 10642. */
export const COUNTERSINK_ANGLE = RIGHT_ANGLE;

/** The sizes of the ISO metric coarse threads of the first and second choice from M1.6 to M24, ascending. */
export const METRIC_SIZES: readonly MetricSize[] = [
  {
    size: 'M1.6',
    majorDiameter: 1.6,
    pitch: 0.35,
    tapDrill: 1.25,
    clearance: { fine: 1.7, medium: 1.8, coarse: 2 },
    counterbore: null,
    countersink: null,
  },
  {
    size: 'M2',
    majorDiameter: 2,
    pitch: 0.4,
    tapDrill: 1.6,
    clearance: { fine: 2.2, medium: 2.4, coarse: 2.6 },
    counterbore: null,
    countersink: null,
  },
  {
    size: 'M2.5',
    majorDiameter: 2.5,
    pitch: 0.45,
    tapDrill: 2.05,
    clearance: { fine: 2.7, medium: 2.9, coarse: 3.1 },
    counterbore: null,
    countersink: null,
  },
  {
    size: 'M3',
    majorDiameter: 3,
    pitch: 0.5,
    tapDrill: 2.5,
    clearance: { fine: 3.2, medium: 3.4, coarse: 3.6 },
    counterbore: { diameter: 6.5, depth: 3.4 },
    countersink: 6.9,
  },
  {
    size: 'M4',
    majorDiameter: 4,
    pitch: 0.7,
    tapDrill: 3.3,
    clearance: { fine: 4.3, medium: 4.5, coarse: 4.8 },
    counterbore: { diameter: 8, depth: 4.4 },
    countersink: 9.2,
  },
  {
    size: 'M5',
    majorDiameter: 5,
    pitch: 0.8,
    tapDrill: 4.2,
    clearance: { fine: 5.3, medium: 5.5, coarse: 5.8 },
    counterbore: { diameter: 10, depth: 5.4 },
    countersink: 11.5,
  },
  {
    size: 'M6',
    majorDiameter: 6,
    pitch: 1,
    tapDrill: 5,
    clearance: { fine: 6.4, medium: 6.6, coarse: 7 },
    counterbore: { diameter: 11, depth: 6.4 },
    countersink: 13.7,
  },
  {
    size: 'M8',
    majorDiameter: 8,
    pitch: 1.25,
    tapDrill: 6.8,
    clearance: { fine: 8.4, medium: 9, coarse: 10 },
    counterbore: { diameter: 15, depth: 8.6 },
    countersink: 18.3,
  },
  {
    size: 'M10',
    majorDiameter: 10,
    pitch: 1.5,
    tapDrill: 8.5,
    clearance: { fine: 10.5, medium: 11, coarse: 12 },
    counterbore: { diameter: 18, depth: 10.6 },
    countersink: 22.7,
  },
  {
    size: 'M12',
    majorDiameter: 12,
    pitch: 1.75,
    tapDrill: 10.2,
    clearance: { fine: 13, medium: 13.5, coarse: 14.5 },
    counterbore: { diameter: 20, depth: 12.6 },
    countersink: 27.2,
  },
  {
    size: 'M14',
    majorDiameter: 14,
    pitch: 2,
    tapDrill: 12,
    clearance: { fine: 15, medium: 15.5, coarse: 16.5 },
    counterbore: null,
    countersink: null,
  },
  {
    size: 'M16',
    majorDiameter: 16,
    pitch: 2,
    tapDrill: 14,
    clearance: { fine: 17, medium: 17.5, coarse: 18.5 },
    counterbore: { diameter: 26, depth: 16.6 },
    countersink: 34,
  },
  {
    size: 'M20',
    majorDiameter: 20,
    pitch: 2.5,
    tapDrill: 17.5,
    clearance: { fine: 21, medium: 22, coarse: 24 },
    counterbore: { diameter: 33, depth: 20.6 },
    countersink: 40.7,
  },
  {
    size: 'M24',
    majorDiameter: 24,
    pitch: 3,
    tapDrill: 21,
    clearance: { fine: 25, medium: 26, coarse: 28 },
    counterbore: { diameter: 40, depth: 24.8 },
    countersink: null,
  },
];

/** The size a preset starts with when the user turns it on: M6, the most common one. */
export const DEFAULT_SIZE = 'M6';

/** The series of clearance hole a preset starts with: medium, the one DIN 974-1 and DIN 74 build on. */
export const DEFAULT_FIT: ClearanceFit = 'medium';

/** The presets as the page offers them. */
export const PRESET_OPTIONS: readonly ChoiceOption<HolePreset>[] = [
  { value: 'custom', label: 'hole.preset.custom' },
  { value: 'tapped', label: 'hole.preset.tapped' },
  { value: 'clearance', label: 'hole.preset.clearance' },
  { value: 'counterbore', label: 'hole.preset.counterbore' },
  { value: 'countersink', label: 'hole.preset.countersink' },
];

/** The series of clearance holes as the page offers them. */
export const FIT_OPTIONS: readonly ChoiceOption<ClearanceFit>[] = [
  { value: 'fine', label: 'hole.fit.fine' },
  { value: 'medium', label: 'hole.fit.medium' },
  { value: 'coarse', label: 'hole.fit.coarse' },
];

/** Whether a preset is a hole for a screw that passes through it, whose bore is a clearance hole of a series. */
export function hasFit(preset: HolePreset): boolean {
  return preset === 'clearance' || preset === 'counterbore' || preset === 'countersink';
}

/** The sizes a standard preset offers: those its standard gives. */
export function sizesOf(preset: Exclude<HolePreset, 'custom'>): readonly MetricSize[] {
  switch (preset) {
    case 'tapped':
    case 'clearance':
      return METRIC_SIZES;
    case 'counterbore':
      return METRIC_SIZES.filter((size) => size.counterbore !== null);
    case 'countersink':
      return METRIC_SIZES.filter((size) => size.countersink !== null);
  }
}

/** The sizes of a preset as options of a choice, by their designation. */
export function sizeOptions(preset: Exclude<HolePreset, 'custom'>): readonly CodeOption<string>[] {
  return sizesOf(preset).map((size) => ({ value: size.size, code: size.size }));
}

/** A standard hole: its preset, its size and, for a hole a screw passes through, the series of its clearance hole. */
export interface StandardHole {
  readonly preset: Exclude<HolePreset, 'custom'>;
  readonly size: string;
  readonly fit: ClearanceFit;
}

/** What a standard hole sets of a hole: its diameter, its head and its thread. */
export interface PresetMeasures {
  readonly diameter: number;
  readonly head: Head;
  readonly thread: CosmeticThread | null;
}

/**
 * The size of a preset by its designation, or its default size ([`DEFAULT_SIZE`]) if the preset does not give it (e.g.
 * M2 for a counterbore), or else its first.
 *
 * # Preconditions
 * None.
 *
 * # Errors
 * Throws if the tables break their invariant: a preset without its default size.
 */
export function sizeOf(preset: Exclude<HolePreset, 'custom'>, designation: string): MetricSize {
  const sizes = sizesOf(preset);
  const found = sizes.find((size) => size.size === designation) ?? sizes.find((size) => size.size === DEFAULT_SIZE);
  if (found === undefined) {
    throw new Error(`the preset ${preset} has the size ${DEFAULT_SIZE}`);
  }
  return found;
}

/**
 * The measures of a standard hole. A tapped hole has the tap drill as its bore and the thread of its size, which keeps
 * the extent of `thread` if the hole had one; the other presets have the clearance hole of their series and no thread.
 *
 * # Preconditions
 * None; a size the preset does not give takes its default ([`sizeOf`]).
 *
 * # Errors
 * Throws if the tables break their invariant: a size of the counterbores or the countersinks without one.
 */
export function presetMeasures(standard: StandardHole, thread: CosmeticThread | null): PresetMeasures {
  const size = sizeOf(standard.preset, standard.size);
  const clearance = size.clearance[standard.fit];
  switch (standard.preset) {
    case 'tapped':
      return {
        diameter: size.tapDrill,
        head: { type: 'plain' },
        thread: {
          majorDiameter: size.majorDiameter,
          pitch: size.pitch,
          extent: thread?.extent ?? { type: 'full' },
          designation: { standard: 'Iso', size: size.size, engagement: null },
        },
      };
    case 'clearance':
      return { diameter: clearance, head: { type: 'plain' }, thread: null };
    case 'counterbore': {
      const counterbore = size.counterbore;
      if (counterbore === null) {
        throw new Error(`the counterbore preset offers only sizes with a counterbore, not ${size.size}`);
      }
      return {
        diameter: clearance,
        head: { type: 'counterbore', diameter: counterbore.diameter, depth: counterbore.depth },
        thread: null,
      };
    }
    case 'countersink': {
      const countersink = size.countersink;
      if (countersink === null) {
        throw new Error(`the countersink preset offers only sizes with a countersink, not ${size.size}`);
      }
      return {
        diameter: clearance,
        head: { type: 'countersink', diameter: countersink, angle: COUNTERSINK_ANGLE },
        thread: null,
      };
    }
  }
}

/**
 * Which standard hole the measures are, if any: a tapped hole with the tap drill and the thread of its size (whatever
 * the extent of the thread), or a hole without a thread whose bore is a clearance hole of a series and whose head is
 * none, the counterbore or the countersink of its size. Null for every other hole, also one whose measure was changed
 * by hand.
 *
 * # Cost
 * O(sizes · series).
 */
export function presetOf(measures: PresetMeasures): StandardHole | null {
  const { diameter, head, thread } = measures;
  for (const size of METRIC_SIZES) {
    if (thread !== null) {
      const tapped =
        head.type === 'plain' &&
        diameter === size.tapDrill &&
        thread.majorDiameter === size.majorDiameter &&
        thread.pitch === size.pitch &&
        thread.designation?.standard === 'Iso' &&
        thread.designation.size === size.size;
      if (tapped) return { preset: 'tapped', size: size.size, fit: DEFAULT_FIT };
      continue;
    }
    for (const fit of FIT_OPTIONS.map((option) => option.value)) {
      if (diameter !== size.clearance[fit]) continue;
      switch (head.type) {
        case 'plain':
          return { preset: 'clearance', size: size.size, fit };
        case 'counterbore':
          if (head.diameter === size.counterbore?.diameter && head.depth === size.counterbore.depth) {
            return { preset: 'counterbore', size: size.size, fit };
          }
          break;
        case 'countersink':
          if (head.diameter === size.countersink && head.angle === COUNTERSINK_ANGLE) {
            return { preset: 'countersink', size: size.size, fit };
          }
          break;
      }
    }
  }
  return null;
}
