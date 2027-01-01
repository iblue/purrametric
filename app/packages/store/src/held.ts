// What the application holds of the model by name, and how it gets it back in a new session. The numbers of names are
// the session's: after a reload of the page or a restart of the kernel a new session numbers the same names otherwise.
// So what the application holds (the selection, the open sketch, the draft of an open page) is kept together with the
// nodes of its names, and the new session gives their numbers in it (`resync`); the kernel decides which name is which.
// The names in the draft of a feature come from the feature's fields in the UI (`SpecNames`).
import type { DriverView, NameId, NameNode, Revived } from '@purrametric/protocol';

import type { DraftPick, PreviewMode, Spec } from './mode';
import type { NameTable } from './names';

/** What the mode holds by name. */
export type HeldMode =
  | { readonly kind: 'model' }
  | { readonly kind: 'sketch'; readonly feature: NameId }
  | { readonly kind: 'subd'; readonly feature: NameId; readonly thickness?: true }
  | {
      readonly kind: 'editFeature';
      readonly spec: Spec;
      readonly target: NameId | null;
      /** The selection fields the draft awaits (see `FeatureDraft.awaiting`). */
      readonly awaiting: readonly string[];
      /** Whether the feature module can preview the held parameters. */
      readonly preview: boolean;
      /** The mode of the open edit; absent in previously saved UI state, which opens with Ghost. */
      readonly previewMode?: PreviewMode;
      /**
       * The expressions of the numbers of the draft (see `FeatureDraft.expressions`); absent in previously saved UI
       * state, which opens with the drivers of the edited feature.
       */
      readonly expressions?: readonly Revived<DriverView>[];
      /**
       * Set where the session ended on the preview of the held parameters or on applying them: the page opens again
       * without asking for the preview, until the user acts (see `PreviewState`).
       */
      readonly previewLost?: true;
      /**
       * The objects picked for the draft where the kernel makes its parameters of them (see `FeatureDraft.picks`), which
       * a new session asks for again; absent for every other page.
       */
      readonly picks?: readonly DraftPick[];
    };

/**
 * What the application holds by name, with the nodes of every name in it.
 *
 * Invariant: `nodes` hold every name of `mode` and `selection` and every name they embed. Established by `heldNames`.
 */
export interface Held {
  readonly mode: HeldMode;
  readonly selection: readonly NameId[];
  readonly nodes: readonly Revived<NameNode>[];
}

/**
 * The names in the parameters of features, which the store cannot read itself: only the feature of a kind knows its
 * fields. Defined here, implemented by the registry of features of the UI.
 */
export interface SpecNames {
  /** The names the parameters refer to, each once. */
  names(spec: Spec): readonly NameId[];
  /**
   * The parameters with every name replaced by `rename`.
   *
   * # Preconditions
   * `rename` knows every name of `names(spec)`.
   */
  renamed(spec: Spec, rename: (name: NameId) => NameId): Spec;
}

/** The names a mode holds. */
function modeNames(mode: HeldMode, specs: SpecNames): NameId[] {
  switch (mode.kind) {
    case 'model':
      return [];
    case 'sketch':
    case 'subd':
      return [mode.feature];
    case 'editFeature':
      return [
        ...(mode.target === null ? [] : [mode.target]),
        ...specs.names(mode.spec),
        ...(mode.picks ?? []).flatMap((pick) => (pick.type === 'on' ? [pick.reference] : [])),
      ];
  }
}

/** The names a body of a node embeds. */
function embedded(body: Revived<NameNode>['body']): NameId[] {
  switch (body.type) {
    case 'numbered':
      return body.owner === null ? [] : [body.owner];
    case 'created':
      return [body.creator, ...body.sources];
    case 'edge':
      return [...body.faces];
    case 'vertex':
      return [...body.around];
    case 'merged':
      return [...body.parts];
    case 'linked':
      return [body.base, body.link.feature, ...body.link.evidence.names];
  }
}

/**
 * What the application holds, with the nodes of its names from `table`. A name the table does not hold is left out
 * of the selection; a mode that names one is held as the model.
 *
 * # Cost
 * O(nodes of the held names), each once.
 */
export function heldNames(mode: HeldMode, selection: readonly NameId[], table: NameTable, specs: SpecNames): Held {
  const nodes = new Map<NameId, Revived<NameNode>>();
  const collect = (id: NameId): boolean => {
    if (nodes.has(id)) {
      return true;
    }
    const body = table.get(id);
    if (body === undefined) {
      return false;
    }
    nodes.set(id, { id, body });
    return embedded(body).every(collect);
  };
  const kept = modeNames(mode, specs).every(collect) ? mode : { kind: 'model' as const };
  if (kept.kind === 'model') {
    nodes.clear();
  }
  return { mode: kept, selection: selection.filter(collect), nodes: [...nodes.values()] };
}

/** Every name a held state holds, each once, in a fixed order: the mode's, then the selection. */
export function heldIds(held: Held, specs: SpecNames): NameId[] {
  return [...new Set([...modeNames(held.mode, specs), ...held.selection])];
}

/**
 * The held state with every name replaced by `rename`.
 *
 * # Preconditions
 * `rename` knows every name of `heldIds(held, specs)`.
 */
export function renamedHeld(held: Held, rename: (name: NameId) => NameId, specs: SpecNames): Held {
  const mode: HeldMode =
    held.mode.kind === 'sketch' || held.mode.kind === 'subd'
      ? { ...held.mode, feature: rename(held.mode.feature) }
      : held.mode.kind === 'editFeature'
        ? {
            ...held.mode,
            spec: specs.renamed(held.mode.spec, rename),
            target: held.mode.target === null ? null : rename(held.mode.target),
            ...(held.mode.picks && {
              picks: held.mode.picks.map((pick) =>
                pick.type === 'on' ? { ...pick, reference: rename(pick.reference) } : pick,
              ),
            }),
          }
        : held.mode;
  return { mode, selection: held.selection.map(rename), nodes: [] };
}
