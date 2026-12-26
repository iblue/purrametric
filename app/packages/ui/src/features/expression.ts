// The numbers the user types into a field: the quantity of a field and the unit it is entered and shown in, the
// conversions between that unit and the value on the wire, and the ranges a field accepts. What the user types is a
// plain number in the unit of the field, or an expression of the kernel's language (with units, functions and the
// variables of the part), which the kernel evaluates: the UI has no evaluator of its own. A length is entered in
// millimetres, an angle in degrees; a density is a plain number of grams per cubic centimetre and takes no unit, its
// wire value is in grams per cubic millimetre. Curvatures (1/mm), Gaussian curvatures (1/mm²), percentages, factors
// and numbers of revolutions are plain numbers too; a percentage is sent as a share.
import type { ErrorView, NumberKindView, Revived } from '@purrametric/protocol';
import type { MessageKey } from '../i18n/i18n';

/**
 * Whether a number is a length, an angle, a density, a curvature, a Gaussian curvature, a percentage, a factor or a
 * number of revolutions: the unit it is entered and shown in. A density is entered and shown in g/cm³, sent in g/mm³.
 * Curvatures are entered as they are sent, in 1/mm and 1/mm²; a percentage is entered in percent and sent as a share; a
 * factor and a number of revolutions (of a helix, not necessarily whole) are entered as they are sent.
 */
export type ExpressionUnit =
  'length' | 'angle' | 'density' | 'curvature' | 'gaussianCurvature' | 'percent' | 'factor' | 'revolutions';

/** Percent per share. */
export const PERCENT_PER_SHARE = 100;

/** Millimetres per centimetre. */
const MM_PER_CM = 10;

/** Cubic millimetres per cubic centimetre, for densities entered in g/cm³ and sent in g/mm³. */
const MM3_PER_CM3 = MM_PER_CM ** 3;

/** Radians per degree. */
export const RADIANS_PER_DEGREE = Math.PI / 180;

/**
 * A wire value in its input unit: degrees for angles, millimetres for lengths, g/cm³ for densities (g/mm³ on the wire).
 *
 * # Preconditions
 * None.
 */
export function displayValue(unit: ExpressionUnit, value: number): number {
  switch (unit) {
    case 'density':
      return value * MM3_PER_CM3;
    case 'angle':
      return value / RADIANS_PER_DEGREE;
    case 'percent':
      return value * PERCENT_PER_SHARE;
    case 'length':
    case 'curvature':
    case 'gaussianCurvature':
    case 'factor':
    case 'revolutions':
      return value;
  }
}

/**
 * The wire value of an entered value: radians for angles, millimetres for lengths, g/mm³ for densities.
 *
 * # Preconditions
 * None.
 */
export function wireValue(unit: ExpressionUnit, entered: number): number {
  switch (unit) {
    case 'density':
      return entered / MM3_PER_CM3;
    case 'angle':
      return entered * RADIANS_PER_DEGREE;
    case 'percent':
      return entered / PERCENT_PER_SHARE;
    case 'length':
    case 'curvature':
    case 'gaussianCurvature':
    case 'factor':
    case 'revolutions':
      return entered;
  }
}

/**
 * Which values a field accepts: `positive` only values greater than 0 (a length, a radius, the angle of a turn),
 * `nonNegative` 0 and greater values (the distance of a construction plane from its base and its angle about its line,
 * where 0 gives the plane it is measured from and a button turns it to the other side), `any` every finite value, 0
 * and negative ones too (e.g. the twist of a sweep, which turns either way and through any number of turns), `acute`
 * an angle above 0 and below a right angle (the angle of a chamfer), `belowHalfTurn` an angle above 0 and below a half
 * turn (the full angle of a cone, e.g. of a countersink, or the angle between two lines of a sketch), `upToHalfTurn` an
 * angle above 0 up to a half turn (the full angle of a drill point, a flat bottom at a half turn), `belowFullTurn` an angle above 0 and below a full turn (the opening angle of an arc), `share` a share from 0 to the
 * whole, 1 on the wire (where a construction point lies along its curve), `fraction` a share strictly between 0 and the
 * whole (the rho of a conic), `shareBelowWhole` a share from 0 up to below the whole (where a control place of a fillet
 * lies along its edge: 0 is a place inside a ring edge, the start of its range, and the vertex of an edge that has one,
 * which the kernel refuses there). Whether a value of the range is valid for the model is the kernel's decision.
 */
export type ValueRange =
  | 'positive'
  | 'nonNegative'
  | 'any'
  | 'acute'
  | 'belowHalfTurn'
  | 'upToHalfTurn'
  | 'belowFullTurn'
  | 'share'
  | 'fraction'
  | 'shareBelowWhole';

/** A right angle on the wire: the end of the `acute` range, by the definition of an acute angle. */
export const RIGHT_ANGLE = Math.PI / 2;

/** A half turn on the wire: the end of the `belowHalfTurn` and `upToHalfTurn` ranges, where a cone flattens. */
export const HALF_TURN = Math.PI;

/** A full turn on the wire: the end of the `belowFullTurn` range, and as far as a revolution can turn. */
export const FULL_TURN = 2 * Math.PI;

/**
 * The kind of number the kernel evaluates an entry of a field of `unit` as: a length or an angle, which take the
 * units of their quantity and store millimetres and radians; a percentage, stored as a share; every other quantity a
 * plain number the UI converts itself (see `evaluatedWireValue`).
 *
 * # Preconditions
 * None.
 */
export function numberKind(unit: ExpressionUnit): NumberKindView {
  switch (unit) {
    case 'length':
      return 'length';
    case 'angle':
      return 'angle';
    case 'percent':
      return 'percent';
    case 'density':
    case 'curvature':
    case 'gaussianCurvature':
    case 'factor':
    case 'revolutions':
      return 'plain';
  }
}

/**
 * The unit of a field of a number of the kernel's kind `kind`, e.g. of a number of a seed feature of a pattern; a
 * count is shown as a plain number.
 *
 * # Preconditions
 * None.
 */
export function unitOfKind(kind: NumberKindView): ExpressionUnit {
  switch (kind) {
    case 'length':
      return 'length';
    case 'angle':
      return 'angle';
    case 'percent':
      return 'percent';
    case 'plain':
    case 'count':
      return 'factor';
  }
}

/**
 * The value on the wire of the kernel's evaluation `value` of an entry of a field of `unit` (see `numberKind`): as the
 * number stores it for a length, an angle and a percentage; converted from the unit of the field for a plain number.
 *
 * # Preconditions
 * `value` is the kernel's answer for an entry evaluated as `numberKind(unit)`.
 */
export function evaluatedWireValue(unit: ExpressionUnit, value: number): number {
  return numberKind(unit) === 'plain' ? wireValue(unit, value) : value;
}

/** A plain number as the user types it: digits with a decimal point or comma, an optional leading minus. */
const PLAIN_NUMBER = /^\s*-?(?:\d+(?:[.,]\d*)?|[.,]\d+)\s*$/;

/**
 * The number `text` is if it is a plain number in the unit of its field (digits with a decimal point or comma, an
 * optional leading minus); none if it is more, an expression the kernel evaluates, or nothing.
 *
 * # Preconditions
 * None.
 */
export function plainNumber(text: string): number | null {
  return PLAIN_NUMBER.test(text) ? Number(text.trim().replace(',', '.')) : null;
}

/** The ends of a range of values on the wire, and whether each end belongs to it; an end at infinity never does. */
interface Bounds {
  readonly low: number;
  readonly lowIncluded: boolean;
  readonly high: number;
  readonly highIncluded: boolean;
}

/** The ends of every range (see `ValueRange`). */
const BOUNDS: Readonly<Record<ValueRange, Bounds>> = {
  positive: { low: 0, lowIncluded: false, high: Infinity, highIncluded: false },
  nonNegative: { low: 0, lowIncluded: true, high: Infinity, highIncluded: false },
  any: { low: -Infinity, lowIncluded: false, high: Infinity, highIncluded: false },
  acute: { low: 0, lowIncluded: false, high: RIGHT_ANGLE, highIncluded: false },
  belowHalfTurn: { low: 0, lowIncluded: false, high: HALF_TURN, highIncluded: false },
  upToHalfTurn: { low: 0, lowIncluded: false, high: HALF_TURN, highIncluded: true },
  belowFullTurn: { low: 0, lowIncluded: false, high: FULL_TURN, highIncluded: false },
  share: { low: 0, lowIncluded: true, high: 1, highIncluded: true },
  fraction: { low: 0, lowIncluded: false, high: 1, highIncluded: false },
  shareBelowWhole: { low: 0, lowIncluded: true, high: 1, highIncluded: false },
};

/**
 * Whether a value on the wire lies in `range` (see `ValueRange`). No range holds an infinite value or one that is no
 * number, e.g. that of a text of more digits than a number holds.
 *
 * # Preconditions
 * None.
 */
export function withinRange(range: ValueRange, value: number): boolean {
  const { low, lowIncluded, high, highIncluded } = BOUNDS[range];
  return (lowIncluded ? value >= low : value > low) && (highIncluded ? value <= high : value < high);
}

/** What a field says of an entry outside its range: the text and the ends it names, on the wire. */
export interface RangeRefusal {
  readonly key: MessageKey;
  readonly low: number;
  readonly high: number;
}

/**
 * What a field of `range` says of an entry it does not take. The text names only ends that are finite.
 *
 * # Preconditions
 * None.
 */
export function rangeRefusal(range: ValueRange): RangeRefusal {
  const { low, lowIncluded, high, highIncluded } = BOUNDS[range];
  const key = !Number.isFinite(low)
    ? 'entry.number'
    : !Number.isFinite(high)
      ? lowIncluded
        ? 'entry.from'
        : 'entry.above'
      : lowIncluded
        ? highIncluded
          ? 'entry.fromTo'
          : 'entry.fromBelow'
        : highIncluded
          ? 'entry.aboveTo'
          : 'entry.aboveBelow';
  return { key, low, high };
}

/**
 * The value on the wire of a plain number `text` typed into a field of `unit`, if it lies in `range`; none for a
 * text that is no plain number (see `plainNumber`) or a value outside the range.
 *
 * # Preconditions
 * None.
 */
export function plainWireValue(text: string, unit: ExpressionUnit, range: ValueRange): number | null {
  const entered = plainNumber(text);
  if (entered === null) {
    return null;
  }
  const value = wireValue(unit, entered);
  return withinRange(range, value) ? value : null;
}

/** The families of the kernel's codes of an error of an expression whose first number is where it lies in the text. */
const PLACED_ERRORS = ['Expression.Syntax', 'Expression.Quantities', 'Expression.NoValue'];

/**
 * Where in `text` the kernel's error of the expression `text` lies, as the units of the string from the first to before
 * the last, for a selection: a name that is no variable over its length, a syntax error, an operation on quantities
 * that do not combine or without a value at its character; none for an error of the whole expression (e.g. a quantity
 * the number does not take, a count that is not whole). The kernel counts characters as typed, which this converts.
 *
 * # Preconditions
 * `error` is the kernel's answer for `text`.
 */
export function errorPlace(error: Revived<ErrorView>, text: string): readonly [number, number] | null {
  const [at, length] = error.numbers;
  if (at === undefined) {
    return null;
  }
  const placed =
    error.code === 'Expression.UnknownName' && length !== undefined
      ? length
      : PLACED_ERRORS.some((family) => error.code === family || error.code.startsWith(`${family}.`))
        ? 1
        : null;
  if (placed === null) {
    return null;
  }
  const characters = Array.from(text);
  const units = (count: number) => characters.slice(0, count).join('').length;
  return [units(at), units(at + placed)];
}

/**
 * The text a field shows for editing an expression a number follows: `=` and the expression, as the user types it.
 *
 * # Preconditions
 * None.
 */
export function drivenText(expression: string): string {
  return expression.trimStart().startsWith('=') ? expression : `=${expression}`;
}
