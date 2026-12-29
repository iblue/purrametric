// The list of a page that takes objects in any order, of which the kernel makes the parameters (see `DraftPicks` of the
// store): what a pick puts into it, and what of the selection it starts with. The page of a feature opts in with
// `FeatureModule.fromPicks`.
import type { NameId } from '@purrametric/protocol';
import {
  type App,
  type AppState,
  type DraftPick,
  type DraftPicks,
  inputView,
  type Spec,
  viewObjects,
} from '@purrametric/store';
import type { PickKind } from '@purrametric/viewer/api';

import {
  isViewKind,
  type FeatureFromPicks,
  type PickedItem,
  type PickedObject,
  type SpecField,
} from './feature-module';

/** The id of the list as a selection field of its page (see `UiState.activeField`). */
export const PICKS_FIELD = 'picks';

/** Whether `a` and `b` are the same object. */
function samePick(a: DraftPick, b: DraftPick): boolean {
  switch (a.type) {
    case 'base':
      return b.type === 'base' && a.plane === b.plane;
    case 'origin':
      return b.type === 'origin';
    case 'on':
      return b.type === 'on' && a.reference === b.reference;
  }
}

/** The object of an item of a selection field as an object of the list. */
export function pickOfItem(item: PickedItem): DraftPick {
  switch (item.kind) {
    case 'basePlane':
      return { type: 'base', plane: item.plane };
    case 'origin':
      return { type: 'origin' };
    case 'name':
      return { type: 'on', reference: item.name };
  }
}

/** The object of the list as the item a field shows. */
export function itemOfPick(pick: DraftPick): PickedItem {
  switch (pick.type) {
    case 'base':
      return { kind: 'basePlane', plane: pick.plane };
    case 'origin':
      return { kind: 'origin' };
    case 'on':
      return { kind: 'name', name: pick.reference };
  }
}

/**
 * The object of the list as picked in the input of the page, with the kind it has there; none for a name the input does
 * not show.
 *
 * # Cost
 * O(1) once the view is indexed; O(construction points) for one of them.
 */
export function pickedObject(state: AppState, pick: DraftPick): PickedObject | null {
  if (pick.type !== 'on') {
    return pick.type === 'origin' ? { kind: 'origin' } : { kind: 'basePlane', plane: pick.plane };
  }
  const view = inputView(state);
  const name = pick.reference;
  const kind = viewObjects(view).get(name)?.kind;
  if (kind !== undefined) {
    return { kind, name };
  }
  return view.points.some((point) => point.name === name) ? { kind: 'point', name } : null;
}

/** The objects without repetition, each at its first place. */
export function eachOnce(objects: readonly DraftPick[]): readonly DraftPick[] {
  return objects.filter((pick, i) => !objects.slice(0, i).some((before) => samePick(before, pick)));
}

/** The objects without `pick`. */
function without(objects: readonly DraftPick[], pick: DraftPick): readonly DraftPick[] {
  return objects.filter((held) => !samePick(held, pick));
}

/**
 * The list as a selection field with the texts and the kinds of `texts`, on the objects themselves: a pick adds an
 * object, or takes it out if it is in the list.
 *
 * # Preconditions
 * None.
 */
export function picksField(
  texts: Pick<SpecField<readonly DraftPick[]>, 'label' | 'hint' | 'kinds'>,
): SpecField<readonly DraftPick[]> {
  return {
    ...texts,
    id: PICKS_FIELD,
    items: (objects) => objects.map(itemOfPick),
    pick(objects, hit) {
      if (!isViewKind(hit.kind) || !texts.kinds.includes(hit.kind)) {
        return null;
      }
      const item: PickedItem =
        hit.kind === 'basePlane' || hit.kind === 'origin' ? hit : { kind: 'name', name: hit.name };
      const pick = pickOfItem(item);
      const rest = without(objects, pick);
      return rest.length < objects.length ? rest : [...objects, pick];
    },
    remove: (objects, item) => without(objects, pickOfItem(item)),
    renamed: (objects, rename) =>
      objects.map((pick) => (pick.type === 'on' ? { type: 'on', reference: rename(pick.reference) } : pick)),
  };
}

/**
 * The selected objects of the input that a list of the kinds `kinds` takes, in the order of the selection: what the
 * page of a new feature starts with.
 *
 * # Preconditions
 * None.
 */
export function selectedPicks(state: AppState, kinds: readonly PickKind[]): readonly DraftPick[] {
  return state.selection
    .map((reference): DraftPick => ({ type: 'on', reference }))
    .filter((pick) => {
      const kind = pickedObject(state, pick)?.kind;
      return kind !== undefined && isViewKind(kind) && kinds.includes(kind);
    });
}

/** The picks of the open page, none where it has no list. */
export function draftPicks({ mode }: Pick<AppState, 'mode'>): DraftPicks | null {
  return mode.kind === 'editFeature' ? (mode.draft.picks ?? null) : null;
}

/** The names among the objects. */
export function pickNames(objects: readonly DraftPick[]): readonly NameId[] {
  return objects.flatMap((pick) => (pick.type === 'on' ? [pick.reference] : []));
}

/**
 * Puts the objects `objects` into the list of the open page, whose parameters are `spec`. The kernel is asked next what
 * it makes of them (see `answerPicks`), and the parameters stand until it answered; without objects they become those of
 * a new feature without any.
 *
 * # Preconditions
 * A page of the kind of `spec` is open.
 */
export function changePicks<S extends Spec>(
  app: App,
  fromPicks: FeatureFromPicks<S>,
  spec: S,
  objects: readonly DraftPick[],
): void {
  if (objects.length === 0) {
    app.actions.updateDraft(fromPicks.adopted(spec, fromPicks.withoutPicks), true, [], { objects, offered: [] });
  } else {
    app.actions.updateDraft(spec, true, [], { objects, offered: null });
  }
}
