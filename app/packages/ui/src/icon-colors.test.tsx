import type { Theme, Vec3 } from '@purrametric/viewer/api';
import { contrast, LINE_CONTRAST, luminance } from '@purrametric/viewer/testing/contrast';
import { describe, expect, it } from 'vitest';

// The suffix `?raw` makes the import the text of the file, whose default export the plugin cannot see.
// oxlint-disable-next-line import/default
import styles from './styles.css?raw';

/** The grounds the icons lie on: the panels and the toolbar. */
const GROUNDS = ['--panel', '--panel-2'] as const;

/** The faces of a body, from the top over the left to the right one: of what exists and of what a command makes. */
const BODIES = [
  ['--icon-grey-light', '--icon-grey-mid', '--icon-grey-dark'],
  ['--icon-accent-light', '--icon-accent-mid', '--icon-accent-dark'],
] as const;

/** The colours of outlines, each with the faces it bounds or crosses. */
const OUTLINES = [
  { line: '--icon-ink', faces: BODIES.flat() },
  { line: '--icon-accent', faces: ['--icon-grey-light', '--icon-accent-light'] },
  { line: '--icon-reference', faces: ['--icon-grey-light'] },
  { line: '--icon-ghost-line', faces: ['--icon-ghost-light', '--icon-ghost-mid'] },
] as const;

/** The colour a variable of the style has in a theme. */
function variable(name: string, theme: Theme): Vec3 {
  const channels = '#([0-9a-f]{2})([0-9a-f]{2})([0-9a-f]{2})';
  const value = new RegExp(`${name}: light-dark\\(${channels}, ${channels}\\);`).exec(styles);
  if (!value) {
    throw new Error(`the style gives ${name} a colour in each theme`);
  }
  const start = theme === 'light' ? 1 : 4;
  const [r = 0, g = 0, b = 0] = value.slice(start, start + 3).map((channel) => Number.parseInt(channel, 16) / 255);
  return [r, g, b];
}

describe.each(['light', 'dark'] as const)('the colours of the icons in the %s theme', (theme) => {
  it.each(OUTLINES)('let $line stand out from the ground and from the faces it bounds', ({ line, faces }) => {
    for (const beside of [...GROUNDS, ...faces]) {
      const ratio = contrast(variable(line, theme), variable(beside, theme));
      expect(ratio, `${line} beside ${beside}`).toBeGreaterThanOrEqual(LINE_CONTRAST);
    }
  });

  it('keep the light on a body: the top the lightest, the right the darkest', () => {
    for (const body of BODIES) {
      const lightness = body.map((face) => luminance(variable(face, theme)));
      expect(lightness).toEqual(lightness.toSorted((a, b) => b - a));
    }
  });
});
