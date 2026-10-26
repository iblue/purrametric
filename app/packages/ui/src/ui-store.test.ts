import { describe, expect, it } from 'vitest';

import {
  createUiStore,
  DEFAULT_PANELS,
  initialPanelSizes,
  PANEL_KEYS,
  type Preferences,
  resizePanel,
} from './ui-store';

/** Preferences in memory. */
class MemoryPreferences implements Preferences {
  readonly items = new Map<string, string>();
  getItem(key: string): string | null {
    return this.items.get(key) ?? null;
  }
  setItem(key: string, value: string): void {
    this.items.set(key, value);
  }
}

describe('panel sizes', () => {
  it('start from the style without stored sizes, and from a stored positive size', () => {
    const preferences = new MemoryPreferences();
    expect(initialPanelSizes(null)).toEqual(DEFAULT_PANELS);
    expect(initialPanelSizes(preferences)).toEqual(DEFAULT_PANELS);
    preferences.setItem(PANEL_KEYS.leftWidth, '320');
    preferences.setItem(PANEL_KEYS.sourceHeight, 'tall');
    expect(initialPanelSizes(preferences)).toEqual({ leftWidth: 320, sourceHeight: null });
    preferences.setItem(PANEL_KEYS.leftWidth, '-5');
    expect(initialPanelSizes(preferences).leftWidth).toBeNull();
  });

  it('count a storage that throws as empty', () => {
    const throwing: Preferences = {
      getItem: () => {
        throw new Error('disabled');
      },
      setItem: () => {
        throw new Error('disabled');
      },
    };
    expect(initialPanelSizes(throwing)).toEqual(DEFAULT_PANELS);
    const ui = createUiStore('en');
    resizePanel(ui, throwing, 'sourceHeight', 240);
    expect(ui.getState().panels).toEqual({ leftWidth: null, sourceHeight: 240 });
  });

  it('keep a resized panel in the state and across reloads', () => {
    const preferences = new MemoryPreferences();
    const ui = createUiStore('en', initialPanelSizes(preferences));
    resizePanel(ui, preferences, 'leftWidth', 350);
    expect(ui.getState().panels.leftWidth).toBe(350);
    expect(initialPanelSizes(preferences).leftWidth).toBe(350);
  });
});
