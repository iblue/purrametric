// The badges of the sketch: the small square marks of constraints next to what they constrain, and of the relations a
// snap implies next to the pointer. Each shows the symbol of its kind as a drawing, not as a character of a font, so
// that every symbol has the same size and stroke on every system (e.g. tangent a circle on a line, fix a pin on the
// ground).
//
// The coordinates of the symbols are the artwork, on a grid of `BADGE_GRID` units centred on the badge; the sizes the
// badges share are the constants below.
import type { ScreenBox } from './screen-index';
import type { ViewConstraint } from './sketch-model';
import type { Inference } from './snap';

/** The symbols a badge shows. */
export type BadgeSymbol =
  | 'horizontal'
  | 'vertical'
  | 'depth'
  | 'parallel'
  | 'perpendicular'
  | 'collinear'
  | 'tangent'
  | 'curvatureContinuous'
  | 'g3'
  | 'concentric'
  | 'equal'
  | 'midpoint'
  | 'symmetric'
  | 'pointOnCurve'
  | 'fix'
  | 'onPlane'
  | 'angle';

/** Side of a badge in CSS pixels: large enough to read its symbol and to pick it, small beside the geometry. */
export const BADGE_SIZE = 16;

/** Radius of the corners of a badge, in CSS pixels. */
export const BADGE_CORNER = 3;

/** Width of the outline of a badge, in CSS pixels: a hairline that sets it off from the geometry behind it. */
export const BADGE_OUTLINE = 1;

/** Width of the strokes of a symbol, in CSS pixels. */
export const BADGE_STROKE = 1.5;

/** Side of the grid the symbols are drawn on, in units; one unit is `BADGE_SIZE / BADGE_GRID` pixels. */
export const BADGE_GRID = 16;

/** Radius of the dots of a symbol (a point), in units of the grid. */
const DOT = 1.6;

/** A part of a symbol, in units of the grid, the origin at the centre of the badge and y pointing down. */
type Mark =
  | { readonly type: 'line'; readonly from: readonly [number, number]; readonly to: readonly [number, number] }
  | { readonly type: 'circle'; readonly at: readonly [number, number]; readonly radius: number }
  | { readonly type: 'dot'; readonly at: readonly [number, number] }
  | {
      readonly type: 'arc';
      readonly at: readonly [number, number];
      readonly radius: number;
      /** The angles it runs between, counterclockwise on the screen (y down), in radians. */
      readonly from: number;
      readonly to: number;
    }
  /** A line drawn dashed, e.g. the axis of a symmetry. */
  | { readonly type: 'dashed'; readonly from: readonly [number, number]; readonly to: readonly [number, number] };

/** Dash pattern of dashed marks, in units of the grid. */
const MARK_DASH: readonly number[] = [2, 1.5];

/** The drawings of the symbols. */
/** The letter G in straight strokes, in the left half of a badge: open at the upper right, its bar inward. */
const LETTER_G: readonly Mark[] = [
  { type: 'line', from: [-2, -4.5], to: [-7, -4.5] },
  { type: 'line', from: [-7, -4.5], to: [-7, 4.5] },
  { type: 'line', from: [-7, 4.5], to: [-2, 4.5] },
  { type: 'line', from: [-2, 4.5], to: [-2, 0] },
  { type: 'line', from: [-2, 0], to: [-4.5, 0] },
];

/** The digit 2 in straight strokes, in the right half of a badge. */
const DIGIT_TWO: readonly Mark[] = [
  { type: 'line', from: [1, -4.5], to: [6, -4.5] },
  { type: 'line', from: [6, -4.5], to: [6, 0] },
  { type: 'line', from: [6, 0], to: [1, 0] },
  { type: 'line', from: [1, 0], to: [1, 4.5] },
  { type: 'line', from: [1, 4.5], to: [6, 4.5] },
];

/** The digit 3 in straight strokes, in the right half of a badge. */
const DIGIT_THREE: readonly Mark[] = [
  { type: 'line', from: [1, -4.5], to: [6, -4.5] },
  { type: 'line', from: [6, -4.5], to: [6, 4.5] },
  { type: 'line', from: [2, 0], to: [6, 0] },
  { type: 'line', from: [1, 4.5], to: [6, 4.5] },
];

const SYMBOLS: Readonly<Record<BadgeSymbol, readonly Mark[]>> = {
  horizontal: [{ type: 'line', from: [-5, 0], to: [5, 0] }],
  vertical: [{ type: 'line', from: [0, -5], to: [0, 5] }],
  // The z axis as an oblique view draws it, with the end of an arrow pointing to it.
  onPlane: [
    { type: 'line', from: [-6, 4], to: [2, 4] },
    { type: 'line', from: [2, 4], to: [6, -2] },
    { type: 'line', from: [6, -2], to: [-2, -2] },
    { type: 'line', from: [-2, -2], to: [-6, 4] },
    { type: 'dot', at: [0, 1] },
  ],
  depth: [
    { type: 'line', from: [-4, 4], to: [4, -4] },
    { type: 'line', from: [4, -4], to: [0, -4] },
    { type: 'line', from: [4, -4], to: [4, 0] },
  ],
  parallel: [
    { type: 'line', from: [-5, 4], to: [-1, -4] },
    { type: 'line', from: [1, 4], to: [5, -4] },
  ],
  perpendicular: [
    { type: 'line', from: [0, -5], to: [0, 4] },
    { type: 'line', from: [-5, 4], to: [5, 4] },
  ],
  collinear: [
    { type: 'line', from: [-6, 4], to: [-1.5, 1] },
    { type: 'line', from: [1.5, -1], to: [6, -4] },
  ],
  tangent: [
    { type: 'circle', at: [0, -1.5], radius: 3.5 },
    { type: 'line', from: [-6, 2], to: [6, 2] },
  ],
  // The letters G2 and G3 in straight strokes, as the orders of continuity are written.
  curvatureContinuous: [...LETTER_G, ...DIGIT_TWO],
  g3: [...LETTER_G, ...DIGIT_THREE],
  concentric: [
    { type: 'circle', at: [0, 0], radius: 5 },
    { type: 'circle', at: [0, 0], radius: 2 },
  ],
  equal: [
    { type: 'line', from: [-4, -2], to: [4, -2] },
    { type: 'line', from: [-4, 2], to: [4, 2] },
  ],
  midpoint: [
    { type: 'line', from: [-6, 2], to: [6, 2] },
    { type: 'line', from: [0, -5], to: [0, -1] },
    { type: 'dot', at: [0, 2] },
  ],
  symmetric: [
    { type: 'dashed', from: [0, -6], to: [0, 6] },
    { type: 'dot', at: [-4, 0] },
    { type: 'dot', at: [4, 0] },
  ],
  pointOnCurve: [
    { type: 'arc', at: [0, 9], radius: 9, from: (5 * Math.PI) / 4, to: (7 * Math.PI) / 4 },
    { type: 'dot', at: [0, 0] },
  ],
  fix: [
    { type: 'line', from: [0, -5], to: [0, 1] },
    { type: 'dot', at: [0, -5] },
    { type: 'line', from: [-5, 1], to: [5, 1] },
    { type: 'line', from: [-3, 1], to: [-5, 4] },
    { type: 'line', from: [1, 1], to: [-1, 4] },
    { type: 'line', from: [5, 1], to: [3, 4] },
  ],
  angle: [
    { type: 'line', from: [-5, 4], to: [6, 4] },
    { type: 'line', from: [-5, 4], to: [3, -5] },
    // The arc runs from the slanted leg, from (-5, 4) to (3, -5), to the horizontal one.
    { type: 'arc', at: [-5, 4], radius: 6, from: Math.atan2(-9, 8), to: 0 },
  ],
};

/** The symbol of a geometric constraint, or none for a dimension, which shows its value instead. */
export function constraintSymbol(constraint: ViewConstraint): BadgeSymbol | null {
  switch (constraint.type) {
    case 'horizontalLine':
    case 'horizontalPoints':
      return 'horizontal';
    case 'verticalLine':
    case 'verticalPoints':
      return 'vertical';
    case 'depthLine':
    case 'depthPoints':
      return 'depth';
    case 'pointOnPlane':
    case 'lineOnPlane':
      return 'onPlane';
    case 'equalLength':
    case 'equalDistance':
    case 'equalRadius':
      return 'equal';
    case 'parallel':
    case 'perpendicular':
    case 'collinear':
    case 'tangent':
    case 'curvatureContinuous':
    case 'g3':
    case 'concentric':
    case 'midpoint':
    case 'symmetric':
    case 'pointOnCurve':
    case 'fix':
      return constraint.type;
    case 'pointPointDistance':
    case 'pointLineDistance':
    case 'lineLineDistance':
    case 'horizontalDistance':
    case 'verticalDistance':
    case 'depthDistance':
    case 'angle':
    case 'radius':
    case 'diameter':
    case 'arcAngle':
    case 'distanceRatio':
    case 'curveFraction':
    case 'rho':
      return null;
  }
}

/**
 * The symbol of a relation a snap implies: how a line lies (an inference), an alignment along an axis, or the path
 * from the end of a curve (straight on: collinear; along the tangent: tangent). Every such relation has its symbol.
 */
export function inferenceSymbol(kind: Inference['kind'] | 'collinear'): BadgeSymbol {
  return kind;
}

/** Colours of a badge. */
export interface BadgeColors {
  /** The symbol and the outline. */
  readonly ink: string;
  /** The fill behind the symbol. */
  readonly paper: string;
}

/**
 * Draws a badge with a symbol into a box of `BADGE_SIZE`: a rounded square filled in the paper colour and outlined
 * in the ink, the symbol stroked in the ink.
 *
 * # Preconditions
 * `box` is `BADGE_SIZE` wide and high.
 *
 * # Cost
 * O(marks of the symbol) draw calls, no allocation.
 */
export function drawBadge(
  context: CanvasRenderingContext2D,
  symbol: BadgeSymbol,
  box: ScreenBox,
  colors: BadgeColors,
): void {
  const unit = BADGE_SIZE / BADGE_GRID;
  const cx = (box.left + box.right) / 2;
  const cy = (box.top + box.bottom) / 2;
  context.save();
  context.beginPath();
  context.roundRect(box.left, box.top, BADGE_SIZE, BADGE_SIZE, BADGE_CORNER);
  context.fillStyle = colors.paper;
  context.fill();
  context.lineWidth = BADGE_OUTLINE;
  context.strokeStyle = colors.ink;
  context.stroke();
  context.lineWidth = BADGE_STROKE;
  context.lineCap = 'round';
  context.fillStyle = colors.ink;
  const x = (u: number) => cx + u * unit;
  const y = (u: number) => cy + u * unit;
  for (const mark of SYMBOLS[symbol]) {
    context.beginPath();
    context.setLineDash(mark.type === 'dashed' ? MARK_DASH.map((dash) => dash * unit) : []);
    switch (mark.type) {
      case 'line':
      case 'dashed':
        context.moveTo(x(mark.from[0]), y(mark.from[1]));
        context.lineTo(x(mark.to[0]), y(mark.to[1]));
        context.stroke();
        break;
      case 'circle':
        context.arc(x(mark.at[0]), y(mark.at[1]), mark.radius * unit, 0, 2 * Math.PI);
        context.stroke();
        break;
      case 'arc':
        context.arc(x(mark.at[0]), y(mark.at[1]), mark.radius * unit, mark.from, mark.to);
        context.stroke();
        break;
      case 'dot':
        context.arc(x(mark.at[0]), y(mark.at[1]), DOT * unit, 0, 2 * Math.PI);
        context.fill();
        break;
    }
  }
  context.restore();
}
