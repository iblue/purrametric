// The widths of the bar of the command toolbar. The bar sets them as CSS variables, so that the style and the check
// that every tab fits (see `barWidth`) take them from here.
import type { CommandPanel } from '../commands/panel';

declare module 'react' {
  interface CSSProperties {
    '--cm-button-width'?: string;
    '--cm-segment-width'?: string;
    '--cm-panel-padding'?: string;
    '--cm-panel-line'?: string;
    '--cm-bar-padding'?: string;
  }
}

/**
 * The width of a promoted button, in CSS pixels: the widest at which the tab with the most buttons, 16 in six panels,
 * still fits the guaranteed window. A label has two lines of 71 pixels, 11 to 12 letters in the widest of the fonts
 * the page may fall back to; a command whose name needs more has a short label and its name in the search of commands.
 */
export const BUTTON_WIDTH = 75;

/** The width of one segment of a segmented control, in CSS pixels: an icon of 20 pixels and the room to press it. */
export const SEGMENT_WIDTH = 36;

/** The space of a panel on each side of its commands, in CSS pixels. */
export const PANEL_PADDING = 4;

/** The width of the line after a panel that sets it off from the next, in CSS pixels. */
export const PANEL_LINE_WIDTH = 1;

/** The space of the bar on each side of its panels, in CSS pixels. */
export const BAR_PADDING = 6;

/** The window width, in CSS pixels, down to which every tab shows all its panels without the bar scrolling. */
export const GUARANTEED_WINDOW_WIDTH = 1280;

/**
 * The width of a character of the name of a panel, in CSS pixels: what a letter of the font of 11 pixels takes in the
 * widest of the fonts the page may fall back to, counting wide capitals.
 */
export const LABEL_CHARACTER_WIDTH = 6.8;

/**
 * The width beside the name of a panel, in CSS pixels: the arrow of 6 pixels, the space before it and the padding of
 * the name on both sides.
 */
export const LABEL_ARROW_WIDTH = 10;

/** The CSS variables the bar's style reads its widths from. */
export const BAR_VARIABLES = {
  '--cm-button-width': `${BUTTON_WIDTH}px`,
  '--cm-segment-width': `${SEGMENT_WIDTH}px`,
  '--cm-panel-padding': `${PANEL_PADDING}px`,
  '--cm-panel-line': `${PANEL_LINE_WIDTH}px`,
  '--cm-bar-padding': `${BAR_PADDING}px`,
} as const;

/**
 * The width a panel takes on the bar, in CSS pixels: its commands as buttons or segments, the space on both sides and
 * the line after it. The name of the panel never widens it (it is cut short instead, see `labelFits`).
 *
 * # Preconditions
 * None.
 */
export function panelWidth(entry: CommandPanel): number {
  const slot = entry.look === 'segmented' ? SEGMENT_WIDTH : BUTTON_WIDTH;
  return entry.promoted.length * slot + 2 * PANEL_PADDING + PANEL_LINE_WIDTH;
}

/**
 * The width of the bar of a tab, in CSS pixels: its panels side by side and the space at both ends.
 *
 * # Preconditions
 * None.
 */
export function barWidth(panels: readonly CommandPanel[]): number {
  return 2 * BAR_PADDING + panels.reduce((sum, entry) => sum + panelWidth(entry), 0);
}

/**
 * Whether the name of a panel, at the most `LABEL_CHARACTER_WIDTH` per character, fits under the commands of its panel
 * beside its arrow.
 *
 * # Preconditions
 * None.
 */
export function labelFits(entry: CommandPanel, name: string): boolean {
  return (
    name.length * LABEL_CHARACTER_WIDTH + LABEL_ARROW_WIDTH <= panelWidth(entry) - 2 * PANEL_PADDING - PANEL_LINE_WIDTH
  );
}
