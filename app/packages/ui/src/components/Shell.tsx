// The frame of the application: title bar, command toolbar, the left column with tree and feature settings, the 3D
// view, and the status bar. It knows no single feature or command, only the registries.
import type { App } from '@purrametric/store';
import type { CreateViewer } from '@purrametric/viewer/api';
import { useEffect, useState } from 'react';
import type { StoreApi } from 'zustand/vanilla';

import type { UiEnvironment } from '../commands/command';
import { UiProvider, useUi } from '../context';
import { createUiStore, initialLocale, type Preferences, type UiState } from '../ui-store';
import { CommandToolbar } from './CommandToolbar';
import { ContextMenu } from './ContextMenu';
import { LeftPanel } from './LeftPanel';
import { StatusBar } from './StatusBar';
import { TitleBar } from './TitleBar';
import { Viewport } from './Viewport';

/** Keeps the language of the document (for screen readers and hyphenation) at the chosen one. */
function DocumentLanguage() {
  const locale = useUi((state) => state.locale);
  useEffect(() => {
    document.documentElement.lang = locale;
  }, [locale]);
  return null;
}

/** Properties of the frame. */
export interface ShellProps {
  readonly app: App;
  /** Creates the 3D view, or none while no viewer is available. */
  readonly createViewer: CreateViewer | null;
  readonly environment: UiEnvironment;
  /** Where preferences such as the language are kept, or none. */
  readonly preferences: Preferences | null;
  /** The languages the browser prefers, most preferred first. */
  readonly languages: readonly string[];
}

/** The frame. It starts the application's connection to the kernel when it mounts. */
export function Shell({ app, createViewer, environment, preferences, languages }: ShellProps) {
  const [ui] = useState<StoreApi<UiState>>(() => createUiStore(initialLocale(preferences, languages)));
  useEffect(() => {
    void app.actions.start();
  }, [app]);
  return (
    <UiProvider app={app} ui={ui} createViewer={createViewer} environment={environment}>
      <DocumentLanguage />
      <div className="app">
        <TitleBar preferences={preferences} />
        <CommandToolbar />
        <main className="main">
          <LeftPanel />
          <Viewport />
        </main>
        <StatusBar />
        <ContextMenu />
      </div>
    </UiProvider>
  );
}
