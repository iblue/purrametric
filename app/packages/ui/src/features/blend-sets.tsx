// What the pages of the fillet and the chamfer share: sets of edges and faces, each a selection field and a button that
// removes it, a button that adds one, and the targets of a new feature. A set of either kind only differs in its measure.
import type { NameId } from '@purrametric/protocol';
import { inputView, type AppState, viewObjects } from '@purrametric/store';

import { useTranslate, useUiContext } from '../context';
import type { MessageKey } from '../i18n/i18n';
import { Icon } from '../icons';
import { nameListField, type PickedObject, type SpecField } from './feature-module';

/** A set of targets with whatever else it measures. */
export interface TargetSet {
  readonly targets: readonly NameId[];
}

/** Parameters with sets of targets. */
export interface WithSets<S extends TargetSet> {
  readonly sets: readonly S[];
}

/**
 * The id of the selection field of a set.
 *
 * # Preconditions
 * None.
 */
export function setFieldId(index: number): string {
  return `set:${index}`;
}

/**
 * The parameters with one set changed.
 *
 * # Preconditions
 * None; an index without a set changes nothing.
 */
export function withSet<S extends TargetSet, F extends WithSets<S>>(spec: F, index: number, set: S): F {
  return { ...spec, sets: spec.sets.map((existing, i) => (i === index ? set : existing)) };
}

/**
 * The selection field of the set at an index, for edges and faces whose edges are taken.
 *
 * # Preconditions
 * None; a set the parameters no longer have holds nothing.
 */
export function setField<S extends TargetSet, F extends WithSets<S>>(
  index: number,
  texts: { readonly label: MessageKey; readonly hint: MessageKey },
): SpecField<F> {
  return nameListField<F>(
    { id: setFieldId(index), ...texts, kinds: ['edge', 'face'] },
    (spec) => spec.sets[index]?.targets ?? [],
    (spec, targets) => {
      const set = spec.sets[index];
      return set ? withSet<S, F>(spec, index, { ...set, targets }) : spec;
    },
  );
}

/**
 * The targets of a new feature: `on` if it is an edge (e.g. what a context menu was opened on), else the selected edges
 * and faces.
 *
 * # Preconditions
 * None.
 */
export function newTargets(state: AppState, on: PickedObject | null): readonly NameId[] {
  if (on?.kind === 'edge') {
    return [on.name];
  }
  const objects = viewObjects(inputView(state));
  return state.selection.filter((name) => {
    const kind = objects.get(name)?.kind;
    return kind === 'face' || kind === 'edge';
  });
}

/** Properties of the button that removes a set. */
export interface RemoveSetProps {
  readonly label: MessageKey;
  /** The index of the set. */
  readonly index: number;
  /** The parameters without the set. */
  readonly remove: () => void;
}

/**
 * The button that removes a set; the field of the first set takes over. The expressions typed for the numbers of the
 * set go with it, and those of the later sets follow their sets to their new indices.
 */
export function RemoveSetButton({ label, index, remove }: RemoveSetProps) {
  const t = useTranslate();
  const { app, ui } = useUiContext();
  return (
    <div className="pm-buttons">
      <button
        className="pm-btn"
        onClick={() => {
          ui.setState({ activeField: setFieldId(0) });
          app.actions.removeNumbers('set', index);
          remove();
        }}
      >
        <Icon name="trash" />
        {t(label)}
      </button>
    </div>
  );
}

/** Properties of the button that adds a set. */
export interface AddSetProps {
  readonly label: MessageKey;
  /** The index of the new set, whose field takes over. */
  readonly index: number;
  readonly add: () => void;
}

/** The button that adds a set; its field takes over. */
export function AddSetButton({ label, index, add }: AddSetProps) {
  const t = useTranslate();
  const { ui } = useUiContext();
  return (
    <div className="pm-buttons">
      <button
        className="pm-btn"
        onClick={() => {
          ui.setState({ activeField: setFieldId(index) });
          add();
        }}
      >
        {t(label)}
      </button>
    </div>
  );
}
