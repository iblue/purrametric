// Commands in components: the context they are checked and run in, from the current state.
import { useStore } from 'zustand';

import type { CommandContext } from '../commands/command';
import { useTranslate, useUiContext } from '../context';

/**
 * The context of the commands; the component renders again whenever the state changes, so that enabled and active
 * flags stay current.
 *
 * # Preconditions
 * Called in a component below `UiProvider`.
 */
export function useCommandContext(): CommandContext {
  const { app, ui, environment } = useUiContext();
  const state = useStore(app.store);
  const uiState = useStore(ui);
  const t = useTranslate();
  return { app, ui, state, uiState, viewer: uiState.viewer, environment, t };
}
