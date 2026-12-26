// The settings of the sketcher that belong to one sketch: every sketch opens with them at their start, however it was
// opened (from the tree, by a new sketch feature, restored after the kernel came back).
import type { App } from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../../ui-store';

/** The settings a sketch opens with: selecting, drawing real geometry, a Surface Sketch on its Faces. */
const START = { sketchTool: 'select', construction: false, unwrapped: null } as const satisfies Partial<UiState>;

/**
 * Sets the sketcher to its start whenever a sketch opens, until the returned function is called.
 *
 * # Preconditions
 * None.
 */
export function startSketches(app: App, ui: StoreApi<UiState>): () => void {
  return app.store.subscribe(({ mode }, { mode: before }) => {
    if (mode.kind === 'sketch' && (before.kind !== 'sketch' || before.feature !== mode.feature)) {
      ui.setState(START);
    }
  });
}
