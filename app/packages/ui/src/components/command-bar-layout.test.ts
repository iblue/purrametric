// The widths of the bar of the command toolbar, and the guarantee that every tab fits a window of the guaranteed width
// without the bar scrolling.
import { describe, expect, it } from 'vitest';

import { MAX_PROMOTED } from '../commands/panel';
import { COMMAND_TAB_PANELS } from '../commands/registry';
import { DICTIONARIES, type Locale } from '../i18n/i18n';
import type { CommandTab } from '../ui-store';
import {
  BAR_PADDING,
  BUTTON_WIDTH,
  barWidth,
  GUARANTEED_WINDOW_WIDTH,
  labelFits,
  PANEL_LINE_WIDTH,
  PANEL_PADDING,
  panelWidth,
  SEGMENT_WIDTH,
} from './command-bar-layout';

const TABS = [
  'features',
  'surfaces',
  'subd',
  'sketch',
  'evaluate',
  'assembly',
  'debug',
] as const satisfies readonly CommandTab[];

describe('panelWidth and barWidth', () => {
  it('count a button per promoted command of a panel, its space on both sides and the line after it', () => {
    const [first] = COMMAND_TAB_PANELS.features;
    const buttons = first?.promoted.length ?? 0;
    expect(buttons).toBeGreaterThan(0);
    expect(first && panelWidth(first)).toBe(buttons * BUTTON_WIDTH + 2 * PANEL_PADDING + PANEL_LINE_WIDTH);
  });

  it('count a segment instead of a button in a segmented control', () => {
    const display = COMMAND_TAB_PANELS.subd.find((entry) => entry.look === 'segmented');
    expect(display && panelWidth(display)).toBe(
      (display?.promoted.length ?? 0) * SEGMENT_WIDTH + 2 * PANEL_PADDING + PANEL_LINE_WIDTH,
    );
    expect(SEGMENT_WIDTH).toBeLessThan(BUTTON_WIDTH);
  });

  it('add the widths of the panels of a bar and the space at its ends', () => {
    const panels = COMMAND_TAB_PANELS.sketch;
    expect(barWidth(panels)).toBe(2 * BAR_PADDING + panels.reduce((sum, entry) => sum + panelWidth(entry), 0));
    expect(barWidth([])).toBe(2 * BAR_PADDING);
  });
});

describe('labelFits', () => {
  it('holds a short name under one button and refuses a long one, which would be cut short', () => {
    const [first] = COMMAND_TAB_PANELS.features;
    expect(first?.promoted).toHaveLength(1);
    expect(first && labelFits(first, 'Sketch')).toBe(true);
    expect(first && labelFits(first, 'Konstruktionsgeometrie')).toBe(false);
  });

  it('holds a longer name under a panel of more buttons', () => {
    const wide = COMMAND_TAB_PANELS.features.find((entry) => entry.promoted.length === MAX_PROMOTED);
    expect(wide && labelFits(wide, 'Konstruktionsgeometrie')).toBe(true);
  });
});

describe('the bar of every tab', () => {
  it.each(TABS)('fits the %s tab in a window of the guaranteed width without scrolling', (tab) => {
    expect(barWidth(COMMAND_TAB_PANELS[tab])).toBeLessThanOrEqual(GUARANTEED_WINDOW_WIDTH);
  });

  it('gives no panel more than the width of the most it may promote', () => {
    const widest = MAX_PROMOTED * BUTTON_WIDTH + 2 * PANEL_PADDING + PANEL_LINE_WIDTH;
    for (const tab of TABS) {
      for (const entry of COMMAND_TAB_PANELS[tab]) {
        expect(panelWidth(entry)).toBeLessThanOrEqual(widest);
      }
    }
  });

  it.each(['en', 'de'] as const satisfies readonly Locale[])(
    'gives every panel a name in %s that fits under its commands',
    (locale) => {
      const tooLong = TABS.flatMap((tab) =>
        COMMAND_TAB_PANELS[tab]
          .filter((entry) => !labelFits(entry, DICTIONARIES[locale][entry.label]))
          .map((entry) => `${tab}/${entry.id}: ${DICTIONARIES[locale][entry.label]}`),
      );
      expect(tooLong).toEqual([]);
    },
  );
});
