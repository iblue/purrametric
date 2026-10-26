// Commands in components: the context they are checked and run in, from the current state.
import { useStore } from 'zustand';

import type { CommandContext } from '../commands/command';
import { useDebugState, usePartTestsState, useTranslate, useUiContext } from '../context';

/**
 * The context of the commands; the component renders again whenever the state changes, so that enabled and active
 * flags stay current.
 *
 * # Preconditions
 * Called in a component below `UiProvider`.
 */
export function useCommandContext(): CommandContext {
  const { app, ui, environment, debugger: debug, partTests, bugReporter } = useUiContext();
  const state = useStore(app.store);
  const uiState = useStore(ui);
  const debugState = useDebugState();
  const testsState = usePartTestsState();
  const t = useTranslate();
  return {
    app,
    ui,
    state,
    uiState,
    viewer: uiState.viewer,
    environment,
    t,
    debug: debug === null || debugState === null ? null : { debugger: debug, state: debugState },
    partTests: partTests === null || testsState === null ? null : { partTests, state: testsState },
    bugReporter,
  };
}
