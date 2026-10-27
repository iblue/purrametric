// What a feature consists of in the UI: its definition (icon, label, the parameters of a new one), the page of the
// feature settings, the selection fields that take picks from the 3D view, and when it can be previewed. The frame
// knows no single feature, only the registry.
import type { BasePlane, NameId } from '@purrametric/protocol';
import type { AppState, Spec } from '@purrametric/store';
import type { ModelPickKind, PickKind } from '@purrametric/viewer/api';
import type { ComponentType } from 'react';

import type { MessageKey } from '../i18n/i18n';
import type { IconName } from '../icons';

/** The kinds of features. */
export type FeatureKind = Spec['type'];

/** The parameters of one kind of feature. */
export type SpecOf<K extends FeatureKind> = Extract<Spec, { readonly type: K }>;

/** An item of a selection field: a named object of the model, or a base plane. */
export type PickedItem =
  { readonly kind: 'name'; readonly name: NameId } | { readonly kind: 'basePlane'; readonly plane: BasePlane };

/**
 * An object picked for a selection field, in the 3D view or in the feature tree: a named object of the model with its
 * kind, or a base plane. Where it was hit does not count; a hit of the viewer is one.
 */
export type PickedObject =
  { readonly kind: ModelPickKind; readonly name: NameId } | { readonly kind: 'basePlane'; readonly plane: BasePlane };

/** A field of a page that takes objects picked in the 3D view. */
export interface SelectionField<K extends FeatureKind> {
  /** Unique on its page; the UI keeps the id of the active field. */
  readonly id: string;
  readonly label: MessageKey;
  /** What to pick, shown while the field is empty. */
  readonly hint: MessageKey;
  /** What the 3D view lets the user pick while the field is active. */
  readonly kinds: readonly PickKind[];
  /** The items in the field. */
  items(spec: SpecOf<K>): readonly PickedItem[];
  /**
   * The parameters with a picked object added, or removed if it is in the field already; none if the object does not
   * fit the field.
   */
  pick(spec: SpecOf<K>, hit: PickedObject, state: AppState): SpecOf<K> | null;
  /** The parameters without an item. */
  remove(spec: SpecOf<K>, item: PickedItem): SpecOf<K>;
  /**
   * The parameters with every name of the field replaced by `rename`, e.g. by the numbers of a new session.
   *
   * # Preconditions
   * `rename` knows every name of the field's items.
   */
  renamed(spec: SpecOf<K>, rename: (name: NameId) => NameId): SpecOf<K>;
}

/** Properties of a feature's page. */
export interface FeaturePageProps<K extends FeatureKind> {
  readonly spec: SpecOf<K>;
  /** The ids of the selection fields the draft awaits (see `FeatureDraft.awaiting` of the store). */
  readonly awaiting: readonly string[];
  /**
   * Changes the draft; the page passes the complete new parameters, and the fields the draft awaits if they change
   * (else they stay as they are).
   */
  readonly change: (spec: SpecOf<K>, awaiting?: readonly string[]) => void;
}

/** A feature in the UI. */
export interface FeatureModule<K extends FeatureKind> {
  readonly kind: K;
  readonly icon: IconName;
  /** The name of the kind, e.g. as the title of a new feature's page. */
  readonly label: MessageKey;
  /** The selection fields of the page for the parameters, in the order the page shows them. */
  fields(spec: SpecOf<K>): readonly SelectionField<K>[];
  /** Whether the kernel can preview the parameters. */
  previewable(spec: SpecOf<K>): boolean;
  /**
   * Whether the parameters are complete, so that the page can be confirmed once the draft awaits no field (see
   * `draftComplete`).
   */
  complete(spec: SpecOf<K>): boolean;
  readonly Page: ComponentType<FeaturePageProps<K>>;
}

/** The items for a list of names. */
export function nameItems(names: readonly NameId[]): readonly PickedItem[] {
  return names.map((name) => ({ kind: 'name', name }));
}

/** The name an item stands for, or none for a base plane. */
export function itemName(item: PickedItem): NameId | null {
  return item.kind === 'name' ? item.name : null;
}

/** A list of names with one toggled: removed if it is in it, else appended. */
export function toggled(names: readonly NameId[], name: NameId): readonly NameId[] {
  return names.includes(name) ? names.filter((other) => other !== name) : [...names, name];
}
