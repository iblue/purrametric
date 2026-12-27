// @vitest-environment jsdom
import { describe, expect, it } from 'vitest';

import { MemoryPreferences } from './components/shell.fixture';
import { applyTheme, initialThemeChoice, shownTheme, THEME_CHOICES, THEME_KEY } from './theme';

describe('initialThemeChoice', () => {
  it('is the stored choice', () => {
    const preferences = new MemoryPreferences();
    for (const choice of THEME_CHOICES) {
      preferences.write(THEME_KEY, choice);
      expect(initialThemeChoice(preferences)).toBe(choice);
    }
  });

  it("is the system's without a storage, without a stored choice and for one that is none of ours", () => {
    const preferences = new MemoryPreferences();
    expect(initialThemeChoice(null)).toBe('system');
    expect(initialThemeChoice(preferences)).toBe('system');
    preferences.write(THEME_KEY, 'sepia');
    expect(initialThemeChoice(preferences)).toBe('system');
  });
});

describe('shownTheme', () => {
  it("is the chosen theme whatever the system asks for, and the system's where that is the choice", () => {
    for (const systemTheme of ['light', 'dark'] as const) {
      expect(shownTheme({ themeChoice: 'light', systemTheme })).toBe('light');
      expect(shownTheme({ themeChoice: 'dark', systemTheme })).toBe('dark');
      expect(shownTheme({ themeChoice: 'system', systemTheme })).toBe(systemTheme);
    }
  });
});

describe('applyTheme', () => {
  it("names the theme on the document's element, in the place of the one before", () => {
    applyTheme(document, 'dark');
    expect(document.documentElement.getAttribute('data-theme')).toBe('dark');
    applyTheme(document, 'light');
    expect(document.documentElement.getAttribute('data-theme')).toBe('light');
  });
});
