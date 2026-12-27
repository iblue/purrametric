// The casing of the lines of the open sketch: a line in the opposite tone under each, a little wider, so that a line
// reads both on the background of the view and on the Faces of the model, which are light in every theme. Lines that
// are dark, those of the light theme, read on both by themselves and have none.
import type { OverlayContext, Theme } from '@purrametric/viewer/api';

/**
 * The colour of the casing by theme, none where lines have no casing: translucent, so that it darkens a light Face
 * enough for a light line on it and hardly shows on the dark background.
 */
export const CASING_COLORS: Readonly<Record<Theme, string | null>> = {
  light: null,
  dark: 'rgba(18, 23, 30, 0.6)',
};

/** How far the casing reaches beyond its line on each side, in CSS pixels: the least that is seen as a rim. */
export const CASING_RIM = 1;

/**
 * Draws the casing of lines `width` CSS pixels wide: calls `draw`, which draws the lines in the style set on the
 * context, once in the style of the casing. In a theme whose lines have no casing it draws nothing. The casings of
 * lines that cross are drawn before all of the lines, or the casing of one would cut the other.
 *
 * # Preconditions
 * `draw` sets neither the colours nor the width of the context.
 *
 * # Cost
 * That of `draw`.
 */
export function paintCasing(
  { context, theme }: Pick<OverlayContext, 'context' | 'theme'>,
  width: number,
  draw: () => void,
): void {
  const color = CASING_COLORS[theme];
  if (color === null) {
    return;
  }
  context.save();
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = width + 2 * CASING_RIM;
  draw();
  context.restore();
}
