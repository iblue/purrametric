// What a feature consists of in the UI: its definition (icon, label, the parameters of a new one), the page of the
// feature settings, the selection fields that take picks from the 3D view, when it can be previewed, its commands, how
// it is placed on an object of the model and how an existing one opens. The frame knows no single feature, only the
// registry.
import type { BasePlane, NameId } from '@purrametric/protocol';
import type { App, AppState, Spec } from '@purrametric/store';
import type { ModelPickKind, PickKind } from '@purrametric/viewer/api';
import type { ComponentType } from 'react';
import type { StoreApi } from 'zustand/vanilla';

import type { Command } from '../commands/command';
import type { MessageKey } from '../i18n/i18n';
import type { IconName } from '../icons';
import type { UiState } from '../ui-store';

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

/**
 * A field of a page that takes objects picked in the 3D view, on parameters of type `S`. Generic in the parameters
 * rather than in the kind, so that a field shared by several kinds is written once for what they have in common (e.g.
 * the regions of every feature with a tool body, see `regionsField`).
 */
export interface SpecField<S> {
  /** Unique on its page; the UI keeps the id of the active field. */
  readonly id: string;
  readonly label: MessageKey;
  /** What to pick, shown while the field is empty. */
  readonly hint: MessageKey;
  /** What the 3D view lets the user pick while the field is active. */
  readonly kinds: readonly PickKind[];
  /** The items in the field. */
  items(spec: S): readonly PickedItem[];
  /**
   * The parameters with a picked object added, or removed if it is in the field already; none if the object does not
   * fit the field.
   */
  pick(spec: S, hit: PickedObject, state: AppState): S | null;
  /** The parameters without an item. */
  remove(spec: S, item: PickedItem): S;
  /**
   * The parameters with every name of the field replaced by `rename`, e.g. by the numbers of a new session.
   *
   * # Preconditions
   * `rename` knows every name of the field's items.
   */
  renamed(spec: S, rename: (name: NameId) => NameId): S;
}

/** A selection field of a page of features of kind `K`. */
export type SelectionField<K extends FeatureKind> = SpecField<SpecOf<K>>;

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
  /** Its commands: those that create a feature of the kind, and those that act on one (e.g. hide a sketch). */
  readonly commands: readonly Command[];
  /** The ids of its commands on the Features tab of the command toolbar, in order. */
  readonly toolbar: readonly string[];
  /** The ids of its commands in the context menu of a feature in the tree; the menu shows the enabled ones. */
  readonly treeMenu: readonly string[];
  /** How a feature of the kind is placed on an object of the model, or none if it is not placed on one. */
  readonly placement: FeaturePlacement<K> | null;
  /**
   * Opens an existing feature of the kind for editing, e.g. on a double click in the tree; none if it opens on its
   * page (see `openPage`).
   */
  readonly open: ((app: App, ui: StoreApi<UiState>, feature: NameId) => void) | null;
}

/** How a feature is placed on an object of the model, e.g. a sketch on a plane or a planar face. */
export interface FeaturePlacement<K extends FeatureKind> {
  /** The command that starts the feature on the object the context menu of the 3D view was opened on. */
  readonly command: string;
  /** The parameters of a new feature placed on `on`, or none if it cannot be placed there (e.g. on a curved face). */
  spec(state: AppState, on: PickedObject): SpecOf<K> | null;
}

/**
 * Opens the page of a feature of `module`'s kind: a new one (`target` none) or an existing one, with the first
 * selection field active, and previews the draft if the module can.
 *
 * # Preconditions
 * No page or sketch is open.
 */
export function openPage<K extends FeatureKind>(
  app: App,
  ui: StoreApi<UiState>,
  module: FeatureModule<K>,
  spec: SpecOf<K>,
  target: NameId | null,
): void {
  ui.setState({ activeField: module.fields(spec)[0]?.id ?? null });
  app.actions.beginFeature(spec, target, module.previewable(spec));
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
