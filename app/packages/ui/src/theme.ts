// The theme of the application: what the user chose (a theme, or that of the system), where the choice is kept, and the
// theme shown for it. The style takes its colours from the attribute of the document's element (`applyTheme`), the 3D
// view and what is drawn over it from the theme itself.
import type { Theme } from '@purrametric/viewer/api';

import type { Preferences, UiState } from './ui-store';

/** The theme as the user chooses it: one of the themes, or the one the user's system asks for, as it changes. */
export type ThemeChoice = 'system' | Theme;

/** Every choice, in the order the title bar offers them. */
export const THEME_CHOICES: readonly ThemeChoice[] = ['system', 'light', 'dark'];

/** The key under which the choice is stored. */
export const THEME_KEY = 'purrametric.theme';

/**
 * The stored choice, or that of the system if none of ours is stored.
 *
 * # Preconditions
 * None.
 */
export function initialThemeChoice(preferences: Preferences | null): ThemeChoice {
  const stored = preferences?.read(THEME_KEY) ?? null;
  return THEME_CHOICES.find((choice) => choice === stored) ?? 'system';
}

/**
 * The theme the application shows: the one the user chose, or the one the system asks for if the choice is the system's.
 *
 * # Preconditions
 * None.
 */
export function shownTheme(state: Pick<UiState, 'themeChoice' | 'systemTheme'>): Theme {
  return state.themeChoice === 'system' ? state.systemTheme : state.themeChoice;
}

/**
 * Shows the document in `theme`: the style reads the attribute `data-theme` of the document's element.
 *
 * # Preconditions
 * None.
 */
export function applyTheme(document: Document, theme: Theme): void {
  document.documentElement.dataset.theme = theme;
}
