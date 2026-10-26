// The context of the commands outside of rendering, e.g. for keyboard shortcuts, read from the stores at the moment
// of the call.
import type { App, BugReporter, Debugger, PartTests } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import { type MessageKey, type MessageParams, translate } from '../i18n/i18n';
import type { UiState } from '../ui-store';
import { type CommandContext, type KeyPress, matches, type UiEnvironment } from './command';
import { COMMANDS } from './registry';

/**
 * The commands' context as the stores are now.
 *
 * # Preconditions
 * None.
 */
export function currentCommandContext(
  app: App,
  ui: StoreApi<UiState>,
  environment: UiEnvironment,
  debug: Debugger | null,
  partTests: PartTests | null,
  bugReporter: BugReporter | null,
): CommandContext {
  const uiState = ui.getState();
  return {
    app,
    ui,
    state: app.store.getState(),
    uiState,
    viewer: uiState.viewer,
    environment,
    t: (key: MessageKey, params?: MessageParams) => translate(uiState.locale, key, params),
    debug: debug === null ? null : { debugger: debug, state: debug.store.getState() },
    partTests: partTests === null ? null : { partTests, state: partTests.store.getState() },
    bugReporter,
  };
}

/**
 * Runs the first enabled command whose shortcut a key press is.
 *
 * # Errors
 * Returns false if no enabled command has the shortcut.
 */
export function runShortcut(press: KeyPress, context: CommandContext): boolean {
  const command = COMMANDS.find(
    (candidate) => candidate.shortcut && matches(candidate.shortcut, press) && candidate.enabled(context),
  );
  if (!command) {
    return false;
  }
  command.run(context);
  return true;
}
