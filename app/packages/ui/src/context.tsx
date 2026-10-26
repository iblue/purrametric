// What every component of the UI reaches through React's context: the application (store and flows), the UI's own
// state, the factory of the 3D view, the debugger of the kernel, its part tests and the bug reports, with hooks to read
// them.
import {
  type App,
  type AppState,
  type BugReporter,
  type BugReporterState,
  type Debugger,
  type DebuggerState,
  nameText,
  type NameVocabulary,
  type PartTests,
  type PartTestsState,
} from '@purrametric/store';
import type { NameId } from '@purrametric/protocol';
import type { Viewer, ViewerCanvases } from '@purrametric/viewer/api';
import { createContext, type ReactNode, useCallback, useContext, useMemo, useSyncExternalStore } from 'react';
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
  /** The debugger of the native kernel, or none where the build offers none (production). */
  readonly debugger: Debugger | null;
  /** The part tests of the kernel, or none where the build offers none (production). */
  readonly partTests: PartTests | null;
  /** The bug reports, or none where the build offers none (production). */
  readonly bugReporter: BugReporter | null;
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
export function UiProvider({
  app,
  ui,
  createViewer,
  environment,
  debugger: debug,
  partTests,
  bugReporter,
  children,
}: UiProviderProps) {
  const value = useMemo(
    () => ({ app, ui, createViewer, environment, debugger: debug, partTests, bugReporter }),
    [app, ui, createViewer, environment, debug, partTests, bugReporter],
  );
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

/** The state of the debugger, or none without one; the component renders again when it changes. */
export function useDebugState(): DebuggerState | null {
  const debug = useUiContext().debugger;
  const subscribe = useCallback(
    (listener: () => void) => (debug === null ? () => undefined : debug.store.subscribe(listener)),
    [debug],
  );
  return useSyncExternalStore(subscribe, () => debug?.store.getState() ?? null);
}

/** The state of the part tests, or none without them; the component renders again when it changes. */
export function usePartTestsState(): PartTestsState | null {
  const tests = useUiContext().partTests;
  const subscribe = useCallback(
    (listener: () => void) => (tests === null ? () => undefined : tests.store.subscribe(listener)),
    [tests],
  );
  return useSyncExternalStore(subscribe, () => tests?.store.getState() ?? null);
}

/** The state of the bug reports, or none without them; the component renders again when it changes. */
export function useBugReporterState(): BugReporterState | null {
  const reporter = useUiContext().bugReporter;
  const subscribe = useCallback(
    (listener: () => void) => (reporter === null ? () => undefined : reporter.store.subscribe(listener)),
    [reporter],
  );
  return useSyncExternalStore(subscribe, () => reporter?.store.getState() ?? null);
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
