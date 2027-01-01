// Tests that what the UI draws over the 3D view in colours of its own is found on the dark background of the view.
import { parseCssHexColor, type Vec3 } from '@purrametric/viewer/api';
import { contrast, LINE_CONTRAST } from '@purrametric/viewer/testing/contrast';
import { describe, expect, it } from 'vitest';

import { GUIDE_STYLES } from './features/optimization/guides';
import { NEEDLE_COLORS } from './modes/freeform-paint';
import { bareNetPointColor, markColor } from './modes/knob';
import { NET_COLORS } from './modes/xray-net';
// The suffix `?raw` makes the import the text of the file, whose default export the plugin cannot see.
// oxlint-disable-next-line import/default
import styles from './styles.css?raw';

/** The components of a colour `#rrggbb`. */
function components(css: string): Vec3 {
  const packed = parseCssHexColor(css);
  if (packed === null) {
    throw new Error(`${css} is a colour in hexadecimal digits`);
  }
  return [(packed >> 16) / 255, ((packed >> 8) & 255) / 255, (packed & 255) / 255];
}

/** The ends of the gradient behind the model in the dark theme. */
const BACKGROUND = ['--vp-top', '--vp-bottom'].map((name) => {
  const dark = new RegExp(`${name}: light-dark\\(#[0-9a-f]{6}, (#[0-9a-f]{6})\\);`).exec(styles)?.[1];
  return components(dark ?? '');
});

const { marks, wire } = GUIDE_STYLES.dark;

describe('the marks over the view in the dark theme', () => {
  it.each<readonly [string, Vec3]>([
    ['a mark', components(markColor('dark'))],
    ['a control point without a rim', components(bareNetPointColor('dark'))],
    ['the lines of a net along U', components(NET_COLORS.dark.u)],
    ['the lines of a net along V', components(NET_COLORS.dark.v)],
    ['the needles', components(NEEDLE_COLORS.dark)],
    ...Object.entries({ ...marks, wire }).map(([name, { color }]): readonly [string, Vec3] => [
      `the guide ${name}`,
      [color[0], color[1], color[2]],
    ]),
  ])('show %s on the background', (_, color) => {
    for (const ground of BACKGROUND) {
      expect(contrast(color, ground)).toBeGreaterThanOrEqual(LINE_CONTRAST);
    }
  });
});
