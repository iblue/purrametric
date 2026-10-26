// What every component of the UI reaches through React's context: the application (store and flows), the UI's own
// state, and the factory of the 3D view, with hooks to read them.
import { type App, type AppState, nameText, type NameVocabulary } from '@purrametric/store';
import type { NameId } from '@purrametric/protocol';
import type { Viewer, ViewerCanvases } from '@purrametric/viewer/api';
import { createContext, type ReactNode, useContext, useMemo } from 'react';
import { useStore } from 'zustand';
import type { StoreApi } from 'zustand/vanilla';

import type { UiEnvironment } from './commands/command';
import { type MessageKey, type MessageParams, type Translate, translate } from './i18n/i18n';
import { nameVocabulary } from './i18n/vocabulary';
import type { UiState } from './ui-store';

/** What the components share. */
export interface UiContextValue {
  readonly app: App;
  readonly ui: StoreApi<UiState>;
  /** Creates the 3D view on its canvases, or none where no viewer is available. */
  readonly createViewer: ViewerFactory | null;
  /** Files and questions of the browser. */
  readonly environment: UiEnvironment;
}

/**
 * Creates the 3D view on its canvases, or returns none if the browser cannot run it (e.g. without WebGL 2). The
 * composition adapts the viewer's own factory to it, so that the UI needs nothing of the viewer but its interface.
 */
export type ViewerFactory = (canvases: ViewerCanvases) => Viewer | null;

const UiContext = createContext<UiContextValue | null>(null);

/** Properties of the provider. */
export interface UiProviderProps extends UiContextValue {
  readonly children: ReactNode;
}

/** Makes the application and the UI's state available to the components below. */
export function UiProvider({ app, ui, createViewer, environment, children }: UiProviderProps) {
  const value = useMemo(() => ({ app, ui, createViewer, environment }), [app, ui, createViewer, environment]);
  return <UiContext.Provider value={value}>{children}</UiContext.Provider>;
}

/**
 * The shared values.
 *
 * # Preconditions
 * Called in a component below `UiProvider`.
 */
export function useUiContext(): UiContextValue {
  const value = useContext(UiContext);
  if (!value) {
    throw new Error('useUiContext outside of UiProvider');
  }
  return value;
}

/** A value of the application's state; the component renders again when it changes. */
export function useAppState<T>(selector: (state: AppState) => T): T {
  return useStore(useUiContext().app.store, selector);
}

/** A value of the UI's state; the component renders again when it changes. */
export function useUi<T>(selector: (state: UiState) => T): T {
  return useStore(useUiContext().ui, selector);
}

/** The translation into the chosen language. */
export function useTranslate(): Translate {
  const locale = useUi((state) => state.locale);
  return useMemo(() => (key: MessageKey, params?: MessageParams) => translate(locale, key, params), [locale]);
}

/** The words of names in the chosen language. */
export function useVocabulary(): NameVocabulary {
  const locale = useUi((state) => state.locale);
  return useMemo(() => nameVocabulary(locale), [locale]);
}

/** The text of names in the chosen language, from the session's name table. */
export function useNameText(): (name: NameId) => string {
  const names = useAppState((state) => state.names);
  const vocabulary = useVocabulary();
  return useMemo(() => (name: NameId) => nameText(names, name, vocabulary), [names, vocabulary]);
}
