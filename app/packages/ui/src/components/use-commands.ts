// Commands in components: the context they are checked and run in, from the current state, and the values a component
// shows of them (e.g. whether a command is enabled), which render it again only when they change.
import { useCallback, useRef, useSyncExternalStore } from 'react';
import { useStore } from 'zustand';

import type { CommandContext } from '../commands/command';
import { currentCommandContext } from '../commands/current-context';
import { useDebugState, usePartTestsState, useTranslate, useUiContext } from '../context';

/**
 * The context of the commands; the component renders again whenever the state changes, so that enabled and active
 * flags stay current. A component that shows only some values of it takes them with `useCommandValue` instead.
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

/**
 * Makes the context of the commands as the stores are at the call, e.g. to run a command on a click with the state
 * of that moment. The function stays the same across renders.
 *
 * # Preconditions
 * Called in a component below `UiProvider`.
 */
export function useCurrentCommandContext(): () => CommandContext {
  const { app, ui, environment, debugger: debug, partTests, bugReporter } = useUiContext();
  return useCallback(
    () => currentCommandContext(app, ui, environment, debug, partTests, bugReporter),
    [app, ui, environment, debug, partTests, bugReporter],
  );
}

/**
 * A value derived from the context of the commands, e.g. whether a command is enabled. The component renders again
 * only when a change of one of the states the context is made of (the application's, the UI's, the debugger's and the
 * part tests') changes the value, as `equal` compares it; a change that leaves it equal renders nothing.
 *
 * # Preconditions
 * Called in a component below `UiProvider`. `derive` reads only the context and `equal` is an equivalence.
 *
 * # Cost
 * `derive` once per change of any of the states and once per render of the component, each on a context made for it.
 */
export function useCommandValue<T>(derive: (context: CommandContext) => T, equal: (a: T, b: T) => boolean): T {
  const { app, ui, debugger: debug, partTests } = useUiContext();
  const current = useCurrentCommandContext();
  const subscribe = useCallback(
    (listener: () => void) => {
      const ends = [app.store, ui, debug?.store, partTests?.store].map((store) => store?.subscribe(listener));
      return () => ends.forEach((end) => end?.());
    },
    [app, ui, debug, partTests],
  );
  // The value last returned, which is returned again while the derived value equals it: the store only renders when
  // the snapshot is another one.
  const shown = useRef<{ readonly value: T } | null>(null);
  const snapshot = () => {
    const value = derive(current());
    if (shown.current === null || !equal(shown.current.value, value)) {
      shown.current = { value };
    }
    return shown.current.value;
  };
  return useSyncExternalStore(subscribe, snapshot);
}
