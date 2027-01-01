// The knob and the ring the user clicks or drags in the 3D view: the handle of a mark of a number, of a connector of a
// loft, of a control point; the marker of an instance of a pattern, a ring where it is skipped. Their sizes and colours
// are alike wherever they are drawn.
import { emphasisCssColor, type ScreenPoint, type Theme } from '@purrametric/viewer/api';

import { DIMENSION_COLORS } from './sketch/dimension-painter';

/** The colour of a mark in a theme: that of a dimension being placed, set apart from the model and its emphasis. */
export function markColor(theme: Theme): string {
  return DIMENSION_COLORS[theme].preview;
}

/** The colour of a mark under the pointer or being dragged: that of the emphasis of hovering. */
export const MARK_HOVER_COLOR = emphasisCssColor('hover');

/** The colour of a picked control point of a net: that of the selection. */
export const PICKED_COLOR = emphasisCssColor('selected');

/**
 * The colour of a control point of a net that is neither picked nor under the pointer: dark, so that it reads on lines
 * of any colour and on a light model, and apart from the blue of the selection and the orange of the hover. On a dark
 * background its light rim shows it (see [`bareNetPointColor`] for what has none).
 */
export const NET_POINT_COLOR = '#22262e';

/**
 * The colours of [`bareNetPointColor`]: on a dark background a slate of middle lightness, which reads on it and on the
 * light model before it.
 */
const BARE_NET_POINT_COLORS: Readonly<Record<Theme, string>> = { light: NET_POINT_COLOR, dark: '#8d99aa' };

/** The colour in a theme of a mark of a control point as [`NET_POINT_COLOR`], for one drawn without a light rim. */
export function bareNetPointColor(theme: Theme): string {
  return BARE_NET_POINT_COLORS[theme];
}

/** The width of the line or the arc of a mark, in CSS pixels: as thin as a dimension's, not to hide the model. */
export const MARK_LINE_WIDTH = 1.5;

/** The radius of the knob of a mark, in CSS pixels: large enough to grab, small enough not to hide the model. */
export const KNOB_RADIUS_PX = 5;

/** The width of the light rim of a knob, in CSS pixels, so that the knob stands out on a face of its colour. */
export const KNOB_RIM_WIDTH = 1.5;

/** The colour of the rim of a knob. */
export const KNOB_RIM_COLOR = '#ffffff';

/** How far from the centre of a knob the pointer grabs it, in CSS pixels: the knob and a margin for a shaky hand. */
export const KNOB_HIT_PX = 9;

/**
 * Draws a knob at `at` in `color` with a light rim, the handle the user grabs: of a mark, or of a connector of a loft.
 *
 * # Preconditions
 * None.
 */
export function paintKnob(context: CanvasRenderingContext2D, at: ScreenPoint, color: string): void {
  context.save();
  context.fillStyle = color;
  context.beginPath();
  context.arc(at.x, at.y, KNOB_RADIUS_PX, 0, 2 * Math.PI);
  context.fill();
  context.strokeStyle = KNOB_RIM_COLOR;
  context.lineWidth = KNOB_RIM_WIDTH;
  context.stroke();
  context.restore();
}

/**
 * Draws a ring of the size of a knob at `at` in `color` with a light rim: the marker of what is left out, e.g. a
 * skipped instance of a pattern.
 *
 * # Preconditions
 * None.
 */
export function paintRing(context: CanvasRenderingContext2D, at: ScreenPoint, color: string): void {
  context.save();
  context.beginPath();
  context.arc(at.x, at.y, KNOB_RADIUS_PX, 0, 2 * Math.PI);
  context.strokeStyle = KNOB_RIM_COLOR;
  context.lineWidth = MARK_LINE_WIDTH + 2 * KNOB_RIM_WIDTH;
  context.stroke();
  context.strokeStyle = color;
  context.lineWidth = MARK_LINE_WIDTH;
  context.stroke();
  context.restore();
}
