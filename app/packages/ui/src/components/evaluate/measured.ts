// How the tools of the Evaluate tab name the kinds of Surfaces and Curves and write the values the kernel measured or
// holds: with the unit, in the user's language, each quantity with its fixed decimals.
import type { CurveKind, SurfaceKind } from '@purrametric/protocol';

import { displayValue, type ExpressionUnit } from '../../features/expression';
import { UNIT_LABELS } from '../../features/fields';
import type { Locale, MessageKey, Translate } from '../../i18n/i18n';

/** What a value of the kernel measures: a quantity the user can also enter, or an area. */
export type MeasuredUnit = ExpressionUnit | 'area';

/** The labels of the kinds of surfaces. */
export const SURFACE_LABELS: Readonly<Record<SurfaceKind, MessageKey>> = {
  plane: 'measure.surface.plane',
  cylinder: 'measure.surface.cylinder',
  cone: 'measure.surface.cone',
  sphere: 'measure.surface.sphere',
  torus: 'measure.surface.torus',
  subd: 'measure.surface.subd',
  nurbs: 'measure.surface.nurbs',
  extrusion: 'measure.surface.extrusion',
  blend: 'measure.surface.blend',
  sweep: 'measure.surface.sweep',
  loft: 'measure.surface.loft',
  guidedLoft: 'measure.surface.guidedLoft',
  offset: 'measure.surface.offset',
};

/** The labels of the kinds of curves. */
export const CURVE_LABELS: Readonly<Record<CurveKind, MessageKey>> = {
  line: 'measure.curve.line',
  circle: 'measure.curve.circle',
  ellipse: 'measure.curve.ellipse',
  nurbs: 'measure.curve.nurbs',
  onSurface: 'measure.curve.onSurface',
};

/**
 * The decimals of measured values in their units: a thousandth of a millimetre for lengths and points (the usual
 * resolution of a drawing), a hundredth of a degree for angles, a hundredth of a square millimetre for areas, a
 * thousandth of a factor and of a number of revolutions.
 */
export const DECIMALS: Readonly<Record<MeasuredUnit, number>> = {
  length: 3,
  angle: 2,
  area: 2,
  density: 3,
  curvature: 4,
  gaussianCurvature: 6,
  percent: 1,
  factor: 3,
  revolutions: 3,
};

/** The decimals of the components of a unit vector (a normal, an axis, a direction): four, as a cosine reads. */
const DIRECTION_DECIMALS = 4;

/** Formats values of the kernel for reading, in the language of the user. */
export interface MeasureFormat {
  /** A value on the wire with its unit, with the fixed decimals of the unit. */
  readonly number: (value: number, unit: MeasuredUnit) => string;
  /** The coordinates of a point, in millimetres. */
  readonly point: (value: readonly number[]) => string;
  /** The components of a unit vector. */
  readonly vector: (value: readonly number[]) => string;
  /** A bare number with a fixed number of decimals. */
  readonly fixed: (value: number, decimals: number) => string;
}

/**
 * The formats of measured values in `locale`, each value with its fixed decimals.
 *
 * # Preconditions
 * None.
 */
export function measureFormat(locale: Locale, t: Translate): MeasureFormat {
  const fixed = (value: number, decimals: number) =>
    // Without a sign where the value rounds to zero, so that a component of a normal reads 0, not -0.
    new Intl.NumberFormat(locale, {
      minimumFractionDigits: decimals,
      maximumFractionDigits: decimals,
      signDisplay: 'negative',
    }).format(value);
  const number = (value: number, unit: MeasuredUnit) =>
    unit === 'area'
      ? `${fixed(value, DECIMALS.area)} ${t('unit.mm2')}`
      : `${fixed(displayValue(unit, value), DECIMALS[unit])} ${t(UNIT_LABELS[unit])}`;
  const point = (value: readonly number[]) => value.map((c) => fixed(c, DECIMALS.length)).join(' · ');
  const vector = (value: readonly number[]) => value.map((c) => fixed(c, DIRECTION_DECIMALS)).join(' · ');
  return { number, point, vector, fixed };
}
