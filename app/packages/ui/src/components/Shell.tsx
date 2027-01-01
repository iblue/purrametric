// The frame of the application: title bar, command toolbar, the left column with tree and feature settings (or the
// debugger's stack and variables), the 3D view with the source below it on the Debug tab, and the status bar. The left
// column and the source can be resized with the bars beside them. It knows no single feature or command, only the
// registries.
import type { App, BugReporter, Debugger, PartTests } from '@purrametric/store';
import { type ReactNode, useEffect, useLayoutEffect, useState } from 'react';
import type { StoreApi } from 'zustand/vanilla';

import type { AppBuild } from '../build-info';
import type { UiEnvironment } from '../commands/command';
import { UiProvider, useAppState, useTranslate, useUi, useUiContext, type ViewerFactory } from '../context';
import { answerPicks } from '../features/pages';
import { draftPicks } from '../features/picks';
import { startSketches } from '../modes/sketch/sketch-start';
import { applyTheme, initialThemeChoice, shownTheme } from '../theme';
import { currentView, keepView, recallView, restoreView } from '../view-memory';
import {
  createUiStore,
  initialLocale,
  initialEvaluateSettings,
  initialHandleSettings,
  initialStlSettings,
  initialPanelSizes,
  initialRecentCommands,
  keepEvaluateSettings,
  keepHandleSettings,
  keepStlSettings,
  keepRecentCommands,
  type PanelSizes,
  type Preferences,
  resizePanel,
  type UiState,
} from '../ui-store';
import { BugReportDialog } from './BugReportDialog';
import { CommandToolbar } from './CommandToolbar';
import { ContextMenu } from './ContextMenu';
import { PartDialogs } from './PartDialogs';
import { LeftPanel } from './LeftPanel';
import { SourcePanel } from './SourcePanel';
import { Splitter } from './Splitter';
import { StatusBar } from './StatusBar';
import { TitleBar } from './TitleBar';
import { VersionDialog } from './VersionDialog';
import { Viewport } from './Viewport';

/** Keeps the language of the document (for screen readers and hyphenation) at the chosen one. */
function DocumentLanguage() {
  const locale = useUi((state) => state.locale);
  useEffect(() => {
    document.documentElement.lang = locale;
  }, [locale]);
  return null;
}

/**
 * Keeps the document in the theme shown. Before the browser paints, so that no frame shows the application in another
 * theme than the one after it.
 */
function DocumentTheme() {
  const theme = useUi(shownTheme);
  useLayoutEffect(() => applyTheme(document, theme), [theme]);
  return null;
}

/**
 * Asks the kernel what it makes of the objects picked on the page of a feature whenever they change, also while the
 * page is hidden behind the tree (see `answerPicks`).
 */
function AnsweredPicks() {
  const { app } = useUiContext();
  const picks = useAppState(draftPicks);
  useEffect(() => {
    void answerPicks(app, picks);
  }, [app, picks]);
  return null;
}

/** The element of the whole application, which carries the motion of the UI's state for the style (see `--motion`). */
function Frame({ children }: { readonly children: ReactNode }) {
  const motion = useUi((state) => state.motion);
  return (
    <div className="app" data-motion={motion}>
      {children}
    </div>
  );
}

/** Properties of the frame. */
export interface ShellProps {
  readonly app: App;
  /** Creates the 3D view, or none where the build has no viewer. */
  readonly createViewer: ViewerFactory | null;
  readonly environment: UiEnvironment;
  /** Where preferences such as the language are kept, or none. */
  readonly preferences: Preferences | null;
  /** The languages the browser prefers, most preferred first. */
  readonly languages: readonly string[];
  /** The debugger of the native kernel, or none where the build offers none. */
  readonly debugger: Debugger | null;
  /** The part tests of the kernel, or none where the build offers none. */
  readonly partTests: PartTests | null;
  /** The bug reports, or none where the build offers none. */
  readonly bugReporter: BugReporter | null;
  /** Where the page keeps where the user was across a reload, for this tab only (e.g. `sessionStorage`), or none. */
  readonly memory: Preferences | null;
  /** The build of the application, which the dialog Version shows. */
  readonly build: AppBuild;
}

/** The narrowest left column, in CSS pixels: the names of the tree and the frames of the debugger stay legible. */
export const LEFT_MIN_WIDTH = 200;

/** The lowest source panel, in CSS pixels: the field for the path and a few lines. */
export const SOURCE_MIN_HEIGHT = 120;

/** The bar that resizes a panel; the size stays across reloads. */
function PanelSplitter({
  panel,
  preferences,
}: {
  readonly panel: keyof PanelSizes;
  readonly preferences: Preferences | null;
}) {
  const t = useTranslate();
  const { ui } = useUiContext();
  const size = useUi((state) => state.panels[panel]);
  const left = panel === 'leftWidth';
  return (
    <Splitter
      orientation={left ? 'vertical' : 'horizontal'}
      panel={left ? 'before' : 'after'}
      min={left ? LEFT_MIN_WIDTH : SOURCE_MIN_HEIGHT}
      size={size}
      label={t(left ? 'layout.leftWidth' : 'layout.sourceHeight')}
      onResize={(resized) => resizePanel(ui, preferences, panel, resized)}
    />
  );
}

/** The 3D view, and below it on the Debug tab the source. The view stays mounted when the tab changes. */
function Center({ preferences }: { readonly preferences: Preferences | null }) {
  const debugging = useUi((state) => state.commandTab === 'debug');
  return (
    <div className="center">
      <Viewport />
      {debugging && <PanelSplitter panel="sourceHeight" preferences={preferences} />}
      {debugging && <SourcePanel />}
    </div>
  );
}

/**
 * The events that are an action of the user, whatever input it comes from: a press of the pointer, a click (also one
 * without a press, by a screen reader), a key, a turn of the wheel, a text entered without a key, a file dropped. The
 * bare motion of the pointer is none.
 */
const USER_ACTIONS = ['pointerdown', 'click', 'keydown', 'wheel', 'input', 'drop'] as const;

/** The frame. It starts the application's connection to the kernel, and the debugger, when it mounts. */
export function Shell({
  app,
  createViewer,
  environment,
  preferences,
  languages,
  debugger: debug,
  partTests,
  bugReporter,
  memory,
  build,
}: ShellProps) {
  const [recalled] = useState(() => recallView(memory));
  const [ui] = useState<StoreApi<UiState>>(() =>
    createUiStore(initialLocale(preferences, languages), {
      panels: initialPanelSizes(preferences),
      recalled,
      evaluateSettings: initialEvaluateSettings(preferences),
      recentCommands: initialRecentCommands(preferences),
      stlSettings: initialStlSettings(preferences),
      handleSettings: initialHandleSettings(preferences),
      motion: environment.motion(),
      themeChoice: initialThemeChoice(preferences),
      systemTheme: environment.systemTheme(),
    }),
  );
  useEffect(() => environment.onMotionChange((motion) => ui.setState({ motion })), [environment, ui]);
  useEffect(() => environment.onSystemThemeChange((systemTheme) => ui.setState({ systemTheme })), [environment, ui]);
  useEffect(() => keepEvaluateSettings(ui, preferences), [ui, preferences]);
  useEffect(() => keepRecentCommands(ui, preferences), [ui, preferences]);
  useEffect(() => keepStlSettings(ui, preferences), [ui, preferences]);
  useEffect(() => keepHandleSettings(ui, preferences), [ui, preferences]);
  useEffect(() => startSketches(app, ui), [app, ui]);
  useEffect(() => {
    void app.actions.start().then(() => restoreView(app, ui, recalled));
  }, [app, ui, recalled]);
  useEffect(() => {
    // Heard on the way down, so that the store knows of the action before anything it does.
    const acted = () => app.actions.userActed();
    const options = { capture: true, passive: true };
    USER_ACTIONS.forEach((type) => window.addEventListener(type, acted, options));
    return () => USER_ACTIONS.forEach((type) => window.removeEventListener(type, acted, options));
  }, [app]);
  useEffect(() => {
    // Kept when the page goes away, e.g. reloaded by the development server after an edit.
    const keep = () => keepView(memory, currentView(ui.getState(), app));
    window.addEventListener('pagehide', keep);
    return () => window.removeEventListener('pagehide', keep);
  }, [app, ui, memory]);
  useEffect(() => {
    void debug?.actions.start();
  }, [debug]);
  return (
    <UiProvider
      app={app}
      ui={ui}
      createViewer={createViewer}
      environment={environment}
      debugger={debug}
      partTests={partTests}
      bugReporter={bugReporter}
    >
      <DocumentLanguage />
      <DocumentTheme />
      <AnsweredPicks />
      <Frame>
        <TitleBar preferences={preferences} />
        <CommandToolbar />
        <main className="main">
          <LeftPanel />
          <PanelSplitter panel="leftWidth" preferences={preferences} />
          <Center preferences={preferences} />
        </main>
        <StatusBar />
        <ContextMenu />
        <BugReportDialog />
        <PartDialogs />
        <VersionDialog build={build} />
      </Frame>
    </UiProvider>
  );
}
