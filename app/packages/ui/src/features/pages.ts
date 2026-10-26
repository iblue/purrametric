// Opening a feature's page and changing its draft, with the module of the feature's kind deciding about the preview
// and the first active selection field.
import type { NameId } from '@purrametric/protocol';
import type { App, Spec } from '@purrametric/store';
import type { PickHit, PickKind } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../ui-store';
import { withFeature } from './registry';

/**
 * Opens the page of a feature: a new one (`target` none) or an existing one, with the first selection field active.
 *
 * # Preconditions
 * No page or sketch is open.
 */
export function openFeaturePage(app: App, ui: StoreApi<UiState>, spec: Spec, target: NameId | null): void {
  withFeature(spec, (module, typed) => {
    ui.setState({ activeField: module.fields(typed)[0]?.id ?? null });
    app.actions.beginFeature(typed, target, module.previewable(typed));
  });
}

/**
 * Changes the draft of the open page and previews it if the module can.
 *
 * # Preconditions
 * A page is open with a draft of the same kind.
 */
export function changeDraft(app: App, spec: Spec): void {
  withFeature(spec, (module, typed) => app.actions.updateDraft(typed, module.previewable(typed)));
}

/**
 * Passes a pick of the 3D view to the active field of the open page.
 *
 * # Errors
 * Returns false if no field is active or the picked object does not fit it.
 */
export function pickIntoDraft(app: App, ui: StoreApi<UiState>, hit: PickHit): boolean {
  const state = app.store.getState();
  const { mode } = state;
  const active = ui.getState().activeField;
  if (mode.kind !== 'editFeature' || active === null) {
    return false;
  }
  return withFeature(mode.draft.spec, (module, typed) => {
    const field = module.fields(typed).find((candidate) => candidate.id === active);
    const next = field?.pick(typed, hit, state) ?? null;
    if (!next) {
      return false;
    }
    app.actions.updateDraft(next, module.previewable(next));
    return true;
  });
}

/**
 * What the 3D view lets the user pick on the open page: the kinds of the active field.
 *
 * # Preconditions
 * None; without a page or an active field, nothing.
 */
export function pickableOnPage(app: App, ui: StoreApi<UiState>): readonly PickKind[] {
  const { mode } = app.store.getState();
  const active = ui.getState().activeField;
  if (mode.kind !== 'editFeature' || active === null) {
    return [];
  }
  return withFeature(
    mode.draft.spec,
    (module, typed) => module.fields(typed).find((field) => field.id === active)?.kinds ?? [],
  );
}
