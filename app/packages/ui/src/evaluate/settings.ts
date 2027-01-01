// The settings of the Evaluate tools that the user keeps across reloads: the zebra stripes, the contour lines, the
// draft analysis, the curvature comb, the curvature map, the continuity check and the X-Ray. They are read back with a
// check of every field, so that a stored value of an older version or a hand-edited one falls back to the default
// instead of reaching the kernel.
import type { ContinuityLevel, IsolineDirections } from '@purrametric/protocol';
import {
  CONTOUR_INK,
  type CurvatureQuantity,
  DEFAULT_LIGHTING,
  type Lighting,
  LIGHTING_RANGES,
  type Rendering,
  type Vec3,
  type ZebraMode,
} from '@purrametric/viewer/api';

import { RIGHT_ANGLE, wireValue } from '../features/expression';
import type { ChoiceOption } from '../features/fields';
import type { MessageKey } from '../i18n/i18n';

/** A range of whole numbers a setting may take, both ends included. */
export interface CountRange {
  readonly min: number;
  readonly max: number;
}

/** The zebra stripes (see `ZebraAnalysis`). */
export interface ZebraSettings {
  /** What the stripes stand still against: the world, the view, or the model (isophotes against `light`). */
  readonly mode: ZebraMode;
  /** The number of stripes over half a turn. */
  readonly stripes: number;
  /** The share of a stripe that is dark, in (0, 1). */
  readonly width: number;
  /** Whether the mirrored stripes are turned a quarter. */
  readonly turned: boolean;
  /** The light of the isophotes, a unit vector in world coordinates. */
  readonly light: Vec3;
}

/** The contour lines (see `ContourAnalysis`). */
export interface ContourSettings {
  /** Whether the heights run along `direction` or towards the viewer. */
  readonly along: 'direction' | 'view';
  /** The direction of the heights, a unit vector in world coordinates. */
  readonly direction: Vec3;
  /** Whether the distance follows the size of the model; otherwise it is `distance`. */
  readonly auto: boolean;
  /** The distance between two lines the user set, in millimetres. */
  readonly distance: number;
  /** The height of the first line, in millimetres from the world origin. */
  readonly offset: number;
  /** Whether every `every`-th line is stronger. */
  readonly strong: boolean;
  readonly every: number;
  /** The width of a line in CSS pixels. */
  readonly width: number;
  /** Whether the lines are dark or light by the colour of the face; otherwise they have the colour `color`. */
  readonly autoColor: boolean;
  /** The colour of the lines the user set, packed 0xRRGGBB. */
  readonly color: number;
  /** Whether bands coloured by the height lie under the lines, instead of the colours of the faces. */
  readonly banded: boolean;
}

/** The draft analysis. */
export interface DraftSettings {
  /** The pull direction, a unit vector in world coordinates. */
  readonly pull: Vec3;
  /** The least draft angle, in radians, above 0 and below a right angle. */
  readonly angle: number;
}

/** The curvature comb. */
export interface CombSettings {
  /** The teeth per curve. */
  readonly density: number;
  /** The factor on the length of the teeth. */
  readonly scale: number;
  /** Whether the teeth point the other way. */
  readonly flipped: boolean;
  /** Whether the smallest radius is labelled at its tooth. */
  readonly label: boolean;
  /** The isolines of faces: along u, along v, or both. */
  readonly directions: IsolineDirections;
  /** The isolines per direction on a face. */
  readonly lines: number;
}

/** A fixed range of a curvature quantity, in its unit. */
export interface FixedRange {
  readonly min: number;
  readonly max: number;
}

/** The curvature map. */
export interface CurvatureSettings {
  readonly quantity: CurvatureQuantity;
  /** Whether the range is the kernel's automatic one; otherwise the quantity's fixed range. */
  readonly auto: boolean;
  /** The fixed range of each quantity, once the user set one. */
  readonly fixed: Readonly<Partial<Record<CurvatureQuantity, FixedRange>>>;
  /** Whether only the selected faces are coloured, the others grey. */
  readonly onlySelected: boolean;
  /** Whether the ramp is cut into bands. */
  readonly banded: boolean;
}

/** The tolerances of the continuity check, in the units of the wire: mm, radians, and two relative values. */
export interface ContinuityTolerances {
  readonly gap: number;
  readonly angle: number;
  readonly curvature: number;
  readonly rate: number;
}

/** The continuity check. */
export interface ContinuitySettings {
  /** Whether every smooth edge of the model is checked, or the selected edges and those of the selected faces. */
  readonly whole: boolean;
  /** The level the edges must reach. */
  readonly required: ContinuityLevel;
  readonly tolerances: ContinuityTolerances;
  /** The segments per edge between the samples. */
  readonly segments: number;
  /** Whether the deviations are plotted along the edges. */
  readonly plot: boolean;
  /** The factor on the length of the plotted bars. */
  readonly plotScale: number;
}

/** What the X-Ray draws in the 3D view beside its panel. */
export interface XraySettings {
  /** The control points of a NURBS Surface or a NURBS Curve, joined to their net. */
  readonly net: boolean;
  /** The mesh the display shows of the object. */
  readonly mesh: boolean;
}

/** How the 3D view renders the part: with the looks of its appearance or plain, in which light, and how fully. */
export interface DisplaySettings {
  /** Whether faces are shown in the looks of the part's appearance; plain otherwise. */
  readonly materials: boolean;
  readonly lighting: Lighting;
  /** The full studio rendering of the faces, or the basic one for a weak or emulated GPU (see `Rendering`). */
  readonly rendering: Rendering;
}

/** The settings of all Evaluate tools and of the rendering that are kept. */
export interface EvaluateSettings {
  readonly display: DisplaySettings;
  readonly zebra: ZebraSettings;
  readonly contours: ContourSettings;
  readonly draft: DraftSettings;
  readonly comb: CombSettings;
  readonly curvature: CurvatureSettings;
  readonly continuity: ContinuitySettings;
  readonly xray: XraySettings;
}

/** The stripes over half a turn: from a few broad ones to so many that they only show the finest waves. */
export const STRIPES: CountRange = { min: 4, max: 64 };

/** The dark share of a stripe, as a range of percent: below and above, the stripes become hair lines. */
export const STRIPE_WIDTH_PERCENT: CountRange = { min: 10, max: 90 };

/** The widths of a contour line in CSS pixels: from the thinnest that is not grey to one that is seen from afar. */
export const CONTOUR_WIDTH = { min: 1, max: 5 } as const;

/** Every how many contour lines one may be stronger: from every other one to one in twenty. */
export const CONTOUR_EVERY: CountRange = { min: 2, max: 20 };

/** The teeth per curve: few enough to see the shape of the comb, many enough to catch a short span. */
export const COMB_DENSITY: CountRange = { min: 10, max: 300 };

/** The isolines per direction on a face. */
export const COMB_LINES: CountRange = { min: 1, max: 30 };

/** The segments per edge of the continuity check: from a coarse look to a fine scan of long edges. */
export const CONTINUITY_SEGMENTS: CountRange = { min: 4, max: 400 };

/** The least and largest factor on the length of comb teeth and plotted bars: a hundredfold either way. */
export const SCALE_LIMITS = { min: 0.1, max: 10 } as const;

/** The world's z axis, the pull direction of most moulds and the default light of isophotes. */
const UP: Vec3 = [0, 0, 1];

/** The settings until the user changes them. */
export const DEFAULT_EVALUATE_SETTINGS: EvaluateSettings = {
  display: { materials: true, lighting: DEFAULT_LIGHTING, rendering: 'full' },
  zebra: { mode: 'world', stripes: 24, width: 0.5, turned: false, light: UP },
  contours: {
    along: 'direction',
    direction: UP,
    auto: true,
    distance: 1,
    offset: 0,
    strong: true,
    every: 5,
    width: 1.25,
    autoColor: true,
    color: CONTOUR_INK,
    banded: false,
  },
  draft: { pull: UP, angle: wireValue('angle', 1) },
  comb: { density: 50, scale: 1, flipped: false, label: true, directions: 'both', lines: 5 },
  curvature: { quantity: 'gaussian', auto: true, fixed: {}, onlySelected: false, banded: false },
  continuity: {
    whole: true,
    required: 'G2',
    // A hundredth of a millimetre, a tenth of a degree, 5 % and 10 %: the usual tolerances of class-A checks.
    tolerances: { gap: 0.01, angle: wireValue('angle', 0.1), curvature: 0.05, rate: 0.1 },
    segments: 48,
    plot: false,
    plotScale: 1,
  },
  xray: { net: true, mesh: false },
};

/** The key under which the settings are stored. */
export const EVALUATE_SETTINGS_KEY = 'purrametric.evaluate';

/** Whether a value is an object (not an array, not none), whose fields may be read. */
export function isRecord(value: unknown): value is Readonly<Record<string, unknown>> {
  return typeof value === 'object' && value !== null && !Array.isArray(value);
}

/** A whole number in a range, else none. */
function count(value: unknown, range: CountRange): number | null {
  return typeof value === 'number' && Number.isInteger(value) && value >= range.min && value <= range.max
    ? value
    : null;
}

/** A finite number above `low` and below `high`, else none. */
function between(value: unknown, low: number, high: number): number | null {
  return typeof value === 'number' && Number.isFinite(value) && value > low && value < high ? value : null;
}

/** A number in a closed range, else none. */
function within(value: unknown, low: number, high: number): number | null {
  return typeof value === 'number' && Number.isFinite(value) && value >= low && value <= high ? value : null;
}

/** A boolean, else none. */
function flag(value: unknown): boolean | null {
  return typeof value === 'boolean' ? value : null;
}

/** One of `options`, else none. */
function oneOf<T extends string>(value: unknown, options: readonly T[]): T | null {
  return options.find((option) => option === value) ?? null;
}

/** A direction of three finite numbers, not all zero, else none. */
function direction(value: unknown): Vec3 | null {
  if (!Array.isArray(value) || value.length !== 3) {
    return null;
  }
  const [x, y, z]: unknown[] = value;
  return typeof x === 'number' &&
    typeof y === 'number' &&
    typeof z === 'number' &&
    [x, y, z].every(Number.isFinite) &&
    (x !== 0 || y !== 0 || z !== 0)
    ? [x, y, z]
    : null;
}

/** A fixed range with `min` below `max`, else none. */
function fixedRange(value: unknown): FixedRange | null {
  if (!isRecord(value)) {
    return null;
  }
  const min = within(value.min, -Number.MAX_VALUE, Number.MAX_VALUE);
  const max = within(value.max, -Number.MAX_VALUE, Number.MAX_VALUE);
  return min !== null && max !== null && min < max ? { min, max } : null;
}

/** The quantities of the curvature map. */
export const CURVATURE_QUANTITIES: readonly CurvatureQuantity[] = ['gaussian', 'mean', 'max', 'min', 'radius'];

/** The levels of continuity, lowest first. */
export const CONTINUITY_LEVELS: readonly ContinuityLevel[] = ['G0', 'G1', 'G2', 'G3'];

/** The name of each level of continuity with what it holds (e.g. `G1 – tangent`), as a choice of it shows it. */
export const CONTINUITY_NAMES: Readonly<Record<ContinuityLevel, MessageKey>> = {
  G0: 'continuity.name.G0',
  G1: 'continuity.name.G1',
  G2: 'continuity.name.G2',
  G3: 'continuity.name.G3',
};

/** The options of a choice of a level of continuity, lowest first. */
export const CONTINUITY_OPTIONS: readonly ChoiceOption<ContinuityLevel>[] = CONTINUITY_LEVELS.map((value) => ({
  value,
  label: CONTINUITY_NAMES[value],
}));

/** The renderings of the faces a stored setting may name. */
const RENDERINGS: readonly Rendering[] = ['full', 'basic'];

/** The packed 0xRRGGBB colours. */
const PACKED_COLORS: CountRange = { min: 0, max: 0xffffff };

/** The stored display settings, each field checked; a number of the lighting must lie in its range. */
function displayOf(stored: unknown): DisplaySettings {
  const d = DEFAULT_EVALUATE_SETTINGS.display;
  const s = isRecord(stored) ? stored : {};
  const l = isRecord(s.lighting) ? s.lighting : {};
  const r = LIGHTING_RANGES;
  const lit = d.lighting;
  return {
    materials: flag(s.materials) ?? d.materials,
    rendering: oneOf(s.rendering, RENDERINGS) ?? d.rendering,
    lighting: {
      exposure: within(l.exposure, r.exposure.min, r.exposure.max) ?? lit.exposure,
      keyAzimuth: within(l.keyAzimuth, r.keyAzimuth.min, r.keyAzimuth.max) ?? lit.keyAzimuth,
      keyElevation: within(l.keyElevation, r.keyElevation.min, r.keyElevation.max) ?? lit.keyElevation,
      keyStrength: within(l.keyStrength, r.keyStrength.min, r.keyStrength.max) ?? lit.keyStrength,
      environment: within(l.environment, r.environment.min, r.environment.max) ?? lit.environment,
      shadows: flag(l.shadows) ?? lit.shadows,
      ambientOcclusion: flag(l.ambientOcclusion) ?? lit.ambientOcclusion,
    },
  };
}

/** The stored zebra settings, each field checked. */
function zebraOf(stored: unknown): ZebraSettings {
  const d = DEFAULT_EVALUATE_SETTINGS.zebra;
  const s = isRecord(stored) ? stored : {};
  return {
    mode: oneOf(s.mode, ['world', 'view', 'isophote'] as const) ?? d.mode,
    stripes: count(s.stripes, STRIPES) ?? d.stripes,
    width: between(s.width, 0, 1) ?? d.width,
    turned: flag(s.turned) ?? d.turned,
    light: direction(s.light) ?? d.light,
  };
}

/** The stored settings of the contour lines, each field checked. */
function contoursOf(stored: unknown): ContourSettings {
  const d = DEFAULT_EVALUATE_SETTINGS.contours;
  const s = isRecord(stored) ? stored : {};
  return {
    along: oneOf(s.along, ['direction', 'view'] as const) ?? d.along,
    direction: direction(s.direction) ?? d.direction,
    auto: flag(s.auto) ?? d.auto,
    distance: positive(s.distance, d.distance),
    offset: within(s.offset, -Number.MAX_VALUE, Number.MAX_VALUE) ?? d.offset,
    strong: flag(s.strong) ?? d.strong,
    every: count(s.every, CONTOUR_EVERY) ?? d.every,
    width: within(s.width, CONTOUR_WIDTH.min, CONTOUR_WIDTH.max) ?? d.width,
    autoColor: flag(s.autoColor) ?? d.autoColor,
    color: count(s.color, PACKED_COLORS) ?? d.color,
    banded: flag(s.banded) ?? d.banded,
  };
}

/** The stored draft settings, each field checked. */
function draftOf(stored: unknown): DraftSettings {
  const d = DEFAULT_EVALUATE_SETTINGS.draft;
  const s = isRecord(stored) ? stored : {};
  return {
    pull: direction(s.pull) ?? d.pull,
    angle: between(s.angle, 0, RIGHT_ANGLE) ?? d.angle,
  };
}

/** The stored comb settings, each field checked. */
function combOf(stored: unknown): CombSettings {
  const d = DEFAULT_EVALUATE_SETTINGS.comb;
  const s = isRecord(stored) ? stored : {};
  return {
    density: count(s.density, COMB_DENSITY) ?? d.density,
    scale: within(s.scale, SCALE_LIMITS.min, SCALE_LIMITS.max) ?? d.scale,
    flipped: flag(s.flipped) ?? d.flipped,
    label: flag(s.label) ?? d.label,
    directions: oneOf(s.directions, ['u', 'v', 'both'] as const) ?? d.directions,
    lines: count(s.lines, COMB_LINES) ?? d.lines,
  };
}

/** The stored curvature settings, each field checked. */
function curvatureOf(stored: unknown): CurvatureSettings {
  const d = DEFAULT_EVALUATE_SETTINGS.curvature;
  const s = isRecord(stored) ? stored : {};
  const fixed: Partial<Record<CurvatureQuantity, FixedRange>> = {};
  if (isRecord(s.fixed)) {
    for (const quantity of CURVATURE_QUANTITIES) {
      const range = fixedRange(s.fixed[quantity]);
      if (range !== null) {
        fixed[quantity] = range;
      }
    }
  }
  return {
    quantity: oneOf(s.quantity, CURVATURE_QUANTITIES) ?? d.quantity,
    auto: flag(s.auto) ?? d.auto,
    fixed,
    onlySelected: flag(s.onlySelected) ?? d.onlySelected,
    banded: flag(s.banded) ?? d.banded,
  };
}

/** A positive finite number, else `fallback`. */
function positive(value: unknown, fallback: number): number {
  return between(value, 0, Number.POSITIVE_INFINITY) ?? fallback;
}

/** The stored continuity settings, each field checked; a tolerance must be positive. */
function continuityOf(stored: unknown): ContinuitySettings {
  const d = DEFAULT_EVALUATE_SETTINGS.continuity;
  const s = isRecord(stored) ? stored : {};
  const t = isRecord(s.tolerances) ? s.tolerances : {};
  return {
    whole: flag(s.whole) ?? d.whole,
    required: oneOf(s.required, CONTINUITY_LEVELS) ?? d.required,
    tolerances: {
      gap: positive(t.gap, d.tolerances.gap),
      angle: positive(t.angle, d.tolerances.angle),
      curvature: positive(t.curvature, d.tolerances.curvature),
      rate: positive(t.rate, d.tolerances.rate),
    },
    segments: count(s.segments, CONTINUITY_SEGMENTS) ?? d.segments,
    plot: flag(s.plot) ?? d.plot,
    plotScale: within(s.plotScale, SCALE_LIMITS.min, SCALE_LIMITS.max) ?? d.plotScale,
  };
}

/** The stored settings of the X-Ray, each field checked. */
function xrayOf(stored: unknown): XraySettings {
  const d = DEFAULT_EVALUATE_SETTINGS.xray;
  const s = isRecord(stored) ? stored : {};
  return { net: flag(s.net) ?? d.net, mesh: flag(s.mesh) ?? d.mesh };
}

/**
 * The settings as stored in `text`; every field missing or invalid takes its default, none stored all defaults.
 *
 * # Preconditions
 * None.
 */
export function parseEvaluateSettings(text: string | null): EvaluateSettings {
  let parsed: unknown = null;
  try {
    parsed = text === null ? null : JSON.parse(text);
  } catch {
    // Not JSON: as if nothing were stored.
  }
  const s = isRecord(parsed) ? parsed : {};
  return {
    display: displayOf(s.display),
    zebra: zebraOf(s.zebra),
    contours: contoursOf(s.contours),
    draft: draftOf(s.draft),
    comb: combOf(s.comb),
    curvature: curvatureOf(s.curvature),
    continuity: continuityOf(s.continuity),
    xray: xrayOf(s.xray),
  };
}
