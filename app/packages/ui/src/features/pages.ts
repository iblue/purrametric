// Opening a feature's page and changing its draft, with the module of the feature's kind deciding about the preview
// and the first active selection field.
import type { NameId } from '@purrametric/protocol';
import type { App, FeatureDraft, Spec } from '@purrametric/store';
import type { PickKind } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../ui-store';
import type { PickedObject } from './feature-module';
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
 * Changes the draft of the open page, and the fields it awaits if `awaiting` is given, and previews it if the module
 * can.
 *
 * # Preconditions
 * A page is open with a draft of the same kind.
 */
export function changeDraft(app: App, spec: Spec, awaiting?: readonly string[]): void {
  withFeature(spec, (module, typed) => app.actions.updateDraft(typed, module.previewable(typed), awaiting));
}

/**
 * Whether a draft can be applied: it awaits no field, and the module of its kind takes its parameters as complete.
 *
 * # Preconditions
 * None.
 */
export function draftComplete(draft: FeatureDraft): boolean {
  return draft.awaiting.length === 0 && withFeature(draft.spec, (module, spec) => module.complete(spec));
}

/**
 * Passes an object picked in the 3D view or in the tree to the active field of the open page; the draft no longer
 * awaits the field then.
 *
 * # Errors
 * Returns false if no field is active or the picked object does not fit it.
 */
export function pickIntoDraft(app: App, ui: StoreApi<UiState>, hit: PickedObject): boolean {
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
    // The pick fills the field, so that the draft no longer awaits it.
    app.actions.updateDraft(
      next,
      module.previewable(next),
      mode.draft.awaiting.filter((id) => id !== active),
    );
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
