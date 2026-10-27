import { describe, expect, it } from 'vitest';

import {
  createUiStore,
  DEFAULT_PANELS,
  initialLocale,
  initialPanelSizes,
  LOCALE_KEY,
  PANEL_KEYS,
  type Preferences,
  resizePanel,
} from './ui-store';

/** Preferences in memory. */
class MemoryPreferences implements Preferences {
  readonly items = new Map<string, string>();
  read(key: string): string | null {
    return this.items.get(key) ?? null;
  }
  write(key: string, value: string): boolean {
    this.items.set(key, value);
    return true;
  }
}

describe('panel sizes', () => {
  it('start from the style without stored sizes, and from a stored positive size', () => {
    const preferences = new MemoryPreferences();
    expect(initialPanelSizes(null)).toEqual(DEFAULT_PANELS);
    expect(initialPanelSizes(preferences)).toEqual(DEFAULT_PANELS);
    preferences.write(PANEL_KEYS.leftWidth, '320');
    preferences.write(PANEL_KEYS.sourceHeight, 'tall');
    expect(initialPanelSizes(preferences)).toEqual({ leftWidth: 320, sourceHeight: null });
    preferences.write(PANEL_KEYS.leftWidth, '-5');
    expect(initialPanelSizes(preferences).leftWidth).toBeNull();
  });

  it('count a storage that keeps nothing as empty, and keep a size in the state without it', () => {
    const refusing: Preferences = { read: () => null, write: () => false };
    expect(initialPanelSizes(refusing)).toEqual(DEFAULT_PANELS);
    const ui = createUiStore('en');
    resizePanel(ui, refusing, 'sourceHeight', 240);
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

describe('initialLocale', () => {
  it('takes the stored language if it is one of ours, else the one the browser prefers', () => {
    const preferences = new MemoryPreferences();
    expect(initialLocale(null, ['en-US'])).toBe('en');
    expect(initialLocale(preferences, ['fr', 'de-AT'])).toBe('de');
    preferences.write(LOCALE_KEY, 'en');
    expect(initialLocale(preferences, ['de'])).toBe('en');
    preferences.write(LOCALE_KEY, 'fr');
    expect(initialLocale(preferences, ['de'])).toBe('de');
  });
});
