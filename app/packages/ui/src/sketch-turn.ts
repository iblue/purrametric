// The order of what the user does in an open sketch: everything that reads or changes the sketch or its selection takes its
// turn after what the user did before it, however slow the kernel answers.
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from './ui-store';

/**
 * Does `act` after everything the user did before it in the open sketch, or at once without one (see
 * `UiState.sketchTurn`). Everything that reads or changes the open sketch or its selection goes through here, but for the
 * tools, whose clicks and keys take their turns themselves: commands (see `command`) and the controls of the pages.
 */
export function inTurn(ui: StoreApi<UiState>, act: () => void): void {
  const { sketchTurn } = ui.getState();
  if (sketchTurn === null) {
    act();
  } else {
    sketchTurn(act);
  }
}
