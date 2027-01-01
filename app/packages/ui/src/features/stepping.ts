// Changing a length or an angle of a feature in steps: a whole millimetre or a whole degree per notch of the wheel over
// its field or its mark in the 3D view, and the values a drag of the mark snaps to. Every value stays within what the
// field accepts (`ValueRange`): a positive value above 0, a value that is not negative at 0 or above, and an angle of
// either at most a full turn; an acute angle and one below a half or a full turn a step from either end; a share from 0
// to the whole, a fraction a step from either end, and a share below the whole from 0 to a step below it; a value of
// any sign as it is.
import {
  type ExpressionUnit,
  FULL_TURN,
  HALF_TURN,
  RADIANS_PER_DEGREE,
  RIGHT_ANGLE,
  type ValueRange,
  wireValue,
} from './expression';

/** A density step in g/cm³: one decimal place across common material densities. */
const DENSITY_STEP = 0.1;

/**
 * A curvature step in 1/mm: a hundredth, the curvature of a radius of 100 mm, small against the curvatures of fillets
 * and holes and large against those of gently curved shells.
 */
const CURVATURE_STEP = 0.01;

/** A step of the Gaussian curvature in 1/mm²: the square of the curvature step. */
const GAUSSIAN_CURVATURE_STEP = CURVATURE_STEP ** 2;

/** A step of a percentage: one percent. */
const PERCENT_STEP = 1;

/** A step of a factor: a tenth, the finest step by which a scaling of a part is usually given. */
const FACTOR_STEP = 0.1;

/** A step of a number of revolutions: a quarter turn, which ends a helix at each of the four sides of its axis. */
const REVOLUTIONS_STEP = 0.25;

/**
 * The step of each kind of value, on the wire: one millimetre, one degree (in radians), a tenth of a gram per cubic
 * centimetre (the densities of the usual materials lie between 1 and 20, a digit apart after the point), a hundredth
 * of 1/mm for curvatures, its square for Gaussian curvatures, one percent, a tenth of a factor, a quarter of a
 * revolution.
 */
export const VALUE_STEPS: Readonly<Record<ExpressionUnit, number>> = {
  length: 1,
  angle: RADIANS_PER_DEGREE,
  density: wireValue('density', DENSITY_STEP),
  curvature: CURVATURE_STEP,
  gaussianCurvature: GAUSSIAN_CURVATURE_STEP,
  percent: wireValue('percent', PERCENT_STEP),
  factor: FACTOR_STEP,
  revolutions: REVOLUTIONS_STEP,
};

/**
 * Below this share of a step, a value counts as lying on the grid of the steps: rounding to whole degrees in radians
 * leaves errors of the order of 1e-16, far below it, while no value the user types or drags is that close off a step.
 */
const ON_GRID_SHARE = 1e-9;

/**
 * A value within what a field of `range` accepts: a positive one at least one step (the smallest value a step down or a
 * drag reaches), one that is not negative at least 0, and an angle of either at most a full turn; an acute one and one
 * below a half or a full turn at least a step from both of their ends; one up to a half turn at least a step and at most
 * the half turn; a share from 0 to the whole; a fraction inside
 * the whole at least a step from both of its ends; a share below the whole from 0 up to a step below the whole; one of
 * any sign as it is.
 *
 * # Preconditions
 * None.
 */
export function bounded(unit: ExpressionUnit, value: number, range: ValueRange): number {
  switch (range) {
    case 'positive': {
      const lowest = Math.max(value, VALUE_STEPS[unit]);
      return unit === 'angle' ? Math.min(lowest, FULL_TURN) : lowest;
    }
    case 'nonNegative': {
      const lowest = Math.max(value, 0);
      return unit === 'angle' ? Math.min(lowest, FULL_TURN) : lowest;
    }
    case 'any':
      return value;
    case 'acute':
      return Math.min(Math.max(value, VALUE_STEPS[unit]), RIGHT_ANGLE - VALUE_STEPS[unit]);
    case 'belowHalfTurn':
      return Math.min(Math.max(value, VALUE_STEPS[unit]), HALF_TURN - VALUE_STEPS[unit]);
    case 'upToHalfTurn':
      return Math.min(Math.max(value, VALUE_STEPS[unit]), HALF_TURN);
    case 'belowFullTurn':
      return Math.min(Math.max(value, VALUE_STEPS[unit]), FULL_TURN - VALUE_STEPS[unit]);
    case 'share':
      return Math.min(Math.max(value, 0), 1);
    case 'fraction':
      return Math.min(Math.max(value, VALUE_STEPS[unit]), 1 - VALUE_STEPS[unit]);
    case 'shareBelowWhole':
      return Math.min(Math.max(value, 0), 1 - VALUE_STEPS[unit]);
  }
}

/**
 * The value `steps` steps on from `value` (down for a negative count), on the grid of the steps: a value between two
 * steps goes to the next one in the direction of the steps, so that 10.3 mm goes to 11 mm up and to 10 mm down.
 * Bounded as `bounded` says; a step down from the lowest value of the range stays there.
 *
 * # Preconditions
 * `steps` is a whole number.
 */
export function stepped(unit: ExpressionUnit, value: number, steps: number, range: ValueRange): number {
  const step = VALUE_STEPS[unit];
  const position = value / step;
  const nearest = Math.round(position);
  const onGrid = Math.abs(position - nearest) < ON_GRID_SHARE;
  const start = onGrid ? nearest : steps > 0 ? Math.floor(position) : Math.ceil(position);
  return bounded(unit, (start + steps) * step, range);
}

/**
 * The whole number of steps of `step` nearest to `value`.
 *
 * # Preconditions
 * `step` is above 0.
 */
export function onSteps(value: number, step: number): number {
  return Math.round(value / step) * step;
}

/**
 * The value a drag of a mark reaches at `value`: the nearest step, bounded as `bounded` says.
 *
 * # Preconditions
 * None.
 */
export function snapped(unit: ExpressionUnit, value: number, range: ValueRange): number {
  return bounded(unit, onSteps(value, VALUE_STEPS[unit]), range);
}

/**
 * How far the wheel must turn for one step, in CSS pixels of `WheelEvent.deltaY`: half of the 100 pixels a notch of a
 * mouse wheel scrolls in the browsers, so that every notch makes one step even where the browser scales it down, while
 * a touchpad, which sends many small deltas, makes a step per half notch of scrolling.
 */
export const WHEEL_STEP_PIXELS = 50;

/**
 * The pixels of a line, for wheels that count in lines (`DOM_DELTA_LINE`, e.g. Firefox with a mouse wheel, three lines
 * per notch): a notch makes one step.
 */
export const WHEEL_LINE_PIXELS = 20;

/** The pixels of a page, for wheels that count in pages (`DOM_DELTA_PAGE`): a page makes one step. */
export const WHEEL_PAGE_PIXELS = WHEEL_STEP_PIXELS;

/** `WheelEvent.deltaMode` for deltas in lines and in pages. */
const DOM_DELTA_LINE = 1;
const DOM_DELTA_PAGE = 2;

/** What a wheel event tells of the turn of the wheel. */
export interface WheelTurn {
  readonly deltaY: number;
  readonly deltaMode: number;
}

/**
 * Turns wheel events into steps. It sums the turn of the wheel and makes a step once the sum reaches
 * `WHEEL_STEP_PIXELS`, at most one per event, then starts the sum again; turning the wheel away from the user (up) is
 * a step up.
 *
 * Invariant: the sum lies below one step in either direction between events.
 */
export class WheelSteps {
  private sum = 0;

  /**
   * The steps of one wheel event: 1 up, −1 down, or 0 while the turn is too small for a step.
   *
   * # Preconditions
   * None.
   */
  steps(turn: WheelTurn): number {
    const scale =
      turn.deltaMode === DOM_DELTA_LINE ? WHEEL_LINE_PIXELS : turn.deltaMode === DOM_DELTA_PAGE ? WHEEL_PAGE_PIXELS : 1;
    // Turned the other way, the sum of the previous direction no longer counts.
    if (Math.sign(turn.deltaY) !== Math.sign(this.sum)) {
      this.sum = 0;
    }
    this.sum += turn.deltaY * scale;
    if (Math.abs(this.sum) < WHEEL_STEP_PIXELS) {
      return 0;
    }
    const steps = this.sum < 0 ? 1 : -1;
    this.sum = 0;
    return steps;
  }
}
