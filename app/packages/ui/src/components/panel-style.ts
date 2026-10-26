// The style of a panel the user can resize: the size it was dragged to, as a custom property of the style, which reads
// it with its default as fallback and ignores it where the layout stacks the panels (narrow screens).
import type { CSSProperties } from 'react';

declare module 'react' {
  interface CSSProperties {
    readonly '--left-width'?: string;
    readonly '--source-height'?: string;
  }
}

/**
 * The style that gives a panel the size the user dragged it to, or none while the style's default applies.
 *
 * # Preconditions
 * `size`, if given, is positive.
 */
export function panelStyle(
  property: '--left-width' | '--source-height',
  size: number | null,
): CSSProperties | undefined {
  return size === null ? undefined : { [property]: `${size}px` };
}
