// Opening a feature's page and changing its draft, with the module of the feature's kind deciding about the preview
// and the first active selection field.
import type { NameId } from '@purrametric/protocol';
import {
  type App,
  type DraftPicks,
  type FeatureDraft,
  isDecided,
  solvedDraft,
  type Mode,
  type PreviewMode,
  type Spec,
} from '@purrametric/store';
import type { ModelPickKind, PickKind } from '@purrametric/viewer/api';
import type { StoreApi } from 'zustand/vanilla';

import type { UiState } from '../ui-store';
import {
  fieldAfterPick,
  type FeatureKind,
  type FeatureModule,
  itemName,
  type PickedObject,
  type SpecOf,
} from './feature-module';
import { changePicks, PICKS_FIELD } from './picks';
import { withFeature } from './registry';

/** The display mode of a page for the parameters `spec`, by the module of their kind. */
function defaultPreview(spec: Spec): PreviewMode {
  return withFeature(spec, (module, typed) => module.defaultPreview(typed));
}

/**
 * Passes the parameters `spec` to the draft of the open page, and the fields it awaits if `awaiting` is given, to be
 * previewed if the module can; where the kernel decides the module's changes, the change stands only if it previews it
 * (see `FeatureModule.kernelDecides`).
 *
 * # Preconditions
 * A page is open with a draft of the same kind.
 */
function sendDraft(app: App, spec: Spec, awaiting?: readonly string[]): void {
  withFeature(spec, (module, typed) =>
    module.kernelDecides
      ? app.actions.tryDraft(typed, module.previewable(typed), awaiting)
      : app.actions.updateDraft(typed, module.previewable(typed), awaiting),
  );
}

/**
 * Changes the draft of the open page, and the fields it awaits if `awaiting` is given, and previews it if the module
 * can. Where the change gives the parameters another display mode (see `FeatureModule.defaultPreview`), e.g. sheets
 * instead of solids, the page takes that mode; a mode the user chose stays while the change keeps the default.
 *
 * # Preconditions
 * A page is open with a draft of the same kind.
 */
export function changeDraft(app: App, spec: Spec, awaiting?: readonly string[]): void {
  const { mode } = app.store.getState();
  const before = mode.kind === 'editFeature' ? defaultPreview(mode.draft.spec) : null;
  sendDraft(app, spec, awaiting);
  const now = defaultPreview(spec);
  if (before !== null && before !== now) {
    app.actions.setPreviewMode(now);
  }
}

/**
 * Whether a draft can be applied: it is decided (see `isDecided` of the store), and the module of its kind takes its
 * parameters as complete.
 *
 * # Preconditions
 * None.
 */
export function draftComplete(draft: FeatureDraft): boolean {
  return (
    isDecided(draft) &&
    withFeature(
      draft.spec,
      (module, spec) => module.complete(spec) && (module.requiresResult !== true || solvedDraft(draft)),
    )
  );
}

/** Whether `spec` holds the parameters of a feature of `module`'s kind. */
function isOfModule<K extends FeatureKind>(module: FeatureModule<K>, spec: Spec): spec is SpecOf<K> {
  return spec.type === module.kind;
}

/**
 * Asks the kernel what it makes of `picks`, the picked objects of the open page, if they have no answer yet, and puts the
 * parameters meant first into the draft, with what the user set before (see `FeatureFromPicks.adopted`); the parameters
 * stay where it makes none. Nothing for a page without picks (none), and for an answer the user has picked past.
 *
 * # Preconditions
 * None.
 */
export async function answerPicks(app: App, picks: DraftPicks | null): Promise<void> {
  const { mode } = app.store.getState();
  if (mode.kind !== 'editFeature' || picks === null || picks.offered !== null) {
    return;
  }
  const { spec, target } = mode.draft;
  await withFeature(spec, async (module) => {
    const { fromPicks } = module;
    const offered = fromPicks === undefined ? null : await fromPicks.ask(app, target, picks.objects);
    const { mode: now } = app.store.getState();
    if (fromPicks === undefined || offered === null || now.kind !== 'editFeature' || now.draft.picks !== picks) {
      return;
    }
    const current = now.draft.spec;
    const [first] = offered;
    const next = first !== undefined && isOfModule(module, current) ? fromPicks.adopted(current, first) : current;
    app.actions.updateDraft(next, true, undefined, { objects: picks.objects, offered });
  });
}

/**
 * Passes an object picked in the 3D view or in the tree to the active field of the open page; the draft no longer
 * awaits the field then, and the next vacant field takes the next pick (see `fieldAfterPick`). On the list of picks of
 * the page the object joins them, or leaves them if it is in the list.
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
  const { picks } = mode.draft;
  return withFeature(mode.draft.spec, (module, typed) => {
    if (picks && active === PICKS_FIELD) {
      const objects = module.fromPicks?.field.pick(picks.objects, hit, state) ?? null;
      if (objects === null || module.fromPicks === undefined) {
        return false;
      }
      changePicks(app, module.fromPicks, typed, objects);
      return true;
    }
    const field = module.fields(typed).find((candidate) => candidate.id === active);
    const next = field?.pick(typed, hit, state) ?? null;
    if (!next) {
      return false;
    }
    // The pick fills the field, so that the draft no longer awaits it.
    sendDraft(
      app,
      next,
      mode.draft.awaiting.filter((id) => id !== active),
    );
    ui.setState({ activeField: fieldAfterPick(module.fields(next), next, active, module.complete(next)) });
    return true;
  });
}

/**
 * Whether the active field of the open page takes `hit` as a pick (see `pickIntoDraft`), so that the 3D view offers
 * nothing under the pointer that a click would leave out, e.g. a round face where a plane is asked for.
 *
 * # Preconditions
 * None; without a page or an active field, nothing fits.
 */
export function fitsActiveField(app: App, ui: StoreApi<UiState>, hit: PickedObject): boolean {
  const state = app.store.getState();
  const { mode } = state;
  const active = ui.getState().activeField;
  if (mode.kind !== 'editFeature' || active === null) {
    return false;
  }
  const { picks } = mode.draft;
  return withFeature(mode.draft.spec, (module, typed) =>
    picks && active === PICKS_FIELD
      ? (module.fromPicks?.field.pick(picks.objects, hit, state) ?? null) !== null
      : (module
          .fields(typed)
          .find((candidate) => candidate.id === active)
          ?.pick(typed, hit, state) ?? null) !== null,
  );
}

/**
 * Passes the objects `names` of the kind `kind`, e.g. a chain the kernel found, into the active field of the open page:
 * each the field does not hold yet, as if picked (a pick toggles, so one it holds would leave it). The draft no longer
 * awaits the field then.
 *
 * # Errors
 * Returns false if no field is active or none of the objects fits it.
 */
export function addIntoDraft(app: App, ui: StoreApi<UiState>, kind: ModelPickKind, names: readonly NameId[]): boolean {
  const state = app.store.getState();
  const { mode } = state;
  const active = ui.getState().activeField;
  if (mode.kind !== 'editFeature' || active === null) {
    return false;
  }
  return withFeature(mode.draft.spec, (module, typed) => {
    const field = module.fields(typed).find((candidate) => candidate.id === active);
    if (!field) {
      return false;
    }
    let next = typed;
    let changed = false;
    for (const name of names) {
      const held = field.items(next).some((item) => itemName(item) === name);
      const picked = held ? null : field.pick(next, { kind, name }, state);
      if (picked) {
        next = picked;
        changed = true;
      }
    }
    if (changed) {
      sendDraft(
        app,
        next,
        mode.draft.awaiting.filter((id) => id !== active),
      );
    }
    return changed;
  });
}

/**
 * What the 3D view lets the user pick on the open page: the kinds of the active field.
 *
 * # Preconditions
 * None; without a page or an active field, nothing.
 */
export function pickableOnPage(app: App, ui: StoreApi<UiState>): readonly PickKind[] {
  return pickableIn(app.store.getState().mode, ui.getState().activeField);
}

/**
 * What the 3D view lets the user pick in the mode `mode` with the active field `active`: the kinds of that field of
 * the open page, or of its list of picks.
 *
 * # Preconditions
 * None; without a page or an active field, nothing.
 */
export function pickableIn(mode: Mode, active: string | null): readonly PickKind[] {
  if (mode.kind !== 'editFeature' || active === null) {
    return [];
  }
  const listed = Boolean(mode.draft.picks) && active === PICKS_FIELD;
  return withFeature(
    mode.draft.spec,
    (module, typed) =>
      (listed ? module.fromPicks?.field : module.fields(typed).find((field) => field.id === active))?.kinds ?? [],
  );
}
