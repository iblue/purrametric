// What a feature consists of in the UI: its definition (icon, label, the parameters of a new one), the page of the
// feature settings, the selection fields that take picks from the 3D view, the lengths and angles the 3D view shows as
// marks to drag, the markers it shows to click, the manipulator whose handles move it, when it can be previewed, its
// commands, how it is placed on an object of the model and how an existing one opens. The frame knows no single
// feature, only the registry.
import type { BasePlane, FeatureParameter, FeatureView, NameId, Revived } from '@purrametric/protocol';
import {
  inputView,
  type App,
  type AppState,
  bodyOfFace,
  type DraftPick,
  type FeatureDraft,
  type PreviewMode,
  type Spec,
  toggled,
  viewObjects,
} from '@purrametric/store';
import type { ModelPickKind, PickKind, Vec3 } from '@purrametric/viewer/api';
import type { ComponentType } from 'react';
import type { StoreApi } from 'zustand/vanilla';

import type { Command } from '../commands/command';
import type { ExpressionUnit, ValueRange } from './expression';
import type { MessageKey } from '../i18n/i18n';
import type { IconName } from '../icons';
import type { AxisIndex, Handle, Vec } from '../modes/manipulator';
import type { FeatureTab, UiState } from '../ui-store';

/** The kinds of features. */
export type FeatureKind = Spec['type'];

/** The parameters of one kind of feature. */
export type SpecOf<K extends FeatureKind> = Extract<Spec, { readonly type: K }>;

/** An item of a selection field: a named object of the model, a base plane, or the origin of the world. */
export type PickedItem =
  | { readonly kind: 'name'; readonly name: NameId }
  | { readonly kind: 'basePlane'; readonly plane: BasePlane }
  | { readonly kind: 'origin' };

/**
 * An object picked for a selection field, in the 3D view or in the feature tree: a named object of the model with its
 * kind, a base plane, the origin of the world, or a feature by its row in the tree. A row of a Body also identifies the entire Body. A hit of the viewer is one; of a
 * named object it keeps the point where the 3D view hit it, in world coordinates, which a field that places something
 * there takes (the origin of a Surface Sketch). An object picked elsewhere (in the tree, by a command) has none.
 */
export type PickedObject =
  | { readonly kind: ModelPickKind; readonly name: NameId; readonly point?: Vec3 }
  | { readonly kind: 'basePlane'; readonly plane: BasePlane }
  | { readonly kind: 'origin' }
  | { readonly kind: 'body'; readonly name: NameId }
  | { readonly kind: 'feature'; readonly name: NameId };

/**
 * Whether a selection kind may come from the viewer. Entire Bodies and features have their own rows in the tree.
 *
 * # Preconditions
 * None.
 */
export function isViewKind(kind: PickedObject['kind']): kind is Extract<PickedObject['kind'], PickKind> {
  return kind !== 'feature' && kind !== 'body';
}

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
   * fit the field. A field that always holds one item replaces it instead.
   */
  pick(spec: S, hit: PickedObject, state: AppState): S | null;
  /**
   * Whether the field holds nothing the user picked: it is empty, or holds what stands there until a pick replaces it
   * (e.g. the origin). The page shows such an item as a proposal, and after a pick into another field of the page the
   * next vacant one takes the next pick (see `fieldAfterPick`). Absent on a page whose fields the user activates.
   */
  vacant?(spec: S): boolean;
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

/** What a selection box shows of a field and changes in it (see `SelectionBox`), however the field takes its picks. */
export type ListedField<S> = Pick<SpecField<S>, 'id' | 'label' | 'hint' | 'items' | 'vacant' | 'remove'>;

/**
 * The lengths or the angles of parameters of type `S` that the 3D view shows as marks to drag, by the names the kernel
 * gives them when it tells where they lie (`FeatureParameter`, with the preview).
 */
export interface FeatureMeasures<S> {
  /** Whether a number on the wire is a length or an angle. */
  unit(parameter: Revived<FeatureParameter>): ExpressionUnit;
  /** Which values a number takes: only positive ones (a length, a turn) or any (e.g. a twist, either way). */
  range(parameter: Revived<FeatureParameter>): ValueRange;
  /** The value of a number on the wire, or none if the parameters do not have it now (e.g. an end up to a vertex). */
  value(spec: S, parameter: Revived<FeatureParameter>): number | null;
  /**
   * The parameters with a number set to `value`, on the wire.
   *
   * # Preconditions
   * `value(spec, parameter)` is not none; `value` lies in `range(parameter)`.
   */
  withValue(spec: S, parameter: Revived<FeatureParameter>, value: number): S;
}

/**
 * How a marker of a page shows in the 3D view: a knob, a ring of the size of a knob (e.g. an instance of a pattern that
 * is made, and one that is skipped), or a tag with a short text in a box (e.g. the continuity of a piece of a
 * boundary).
 */
export type MarkerLook = { readonly kind: 'knob' } | { readonly kind: 'ring' } | TagLook;

/**
 * The look of a tag: its text with the numbers and the texts (by their keys) it holds, and whether it warns, which it
 * does in a colour of its own.
 */
export interface TagLook {
  readonly kind: 'tag';
  readonly text: MessageKey;
  readonly values?: Readonly<Record<string, number | { readonly key: MessageKey }>>;
  readonly warns?: boolean;
}

/**
 * A marker a feature's page shows in the 3D view for the user to click, on parameters of type `S`: where it stands, as
 * the kernel reports it, how it looks, and what a click on it makes of the parameters.
 */
export interface FeatureMarker<S> {
  /** Tells the marker from the others of the page, the same while the parameters change (e.g. which one is hovered). */
  readonly key: string;
  /** Where it stands, in world coordinates. */
  readonly position: Vec3;
  readonly look: MarkerLook;
  /**
   * The object of the model the marker stands for, which the view emphasizes as hovered while the pointer is on the
   * marker, and whose hover elsewhere (e.g. in a list of the page) emphasizes the marker; none if it stands for none.
   */
  readonly object: NameId | null;
  /** The parameters after a click on the marker. */
  readonly clicked: S;
}

/**
 * The manipulator a feature's page shows in the 3D view, on parameters of type `S`: arrows and squares that shift, arcs
 * that turn and boxes that scale, standing at the frame the kernel reports with the preview. A drag of a handle changes
 * the parameters as they were when the drag began; what the motion does to the model the kernel decides.
 */
export interface FeatureManipulator<S> {
  /**
   * The numbers of the parameters a drag of `handle` changes, as `FeatureModule.numbers` names them, or none if the
   * manipulator of these parameters does not have the handle. A handle one of whose numbers follows an expression of
   * variables is not shown either: a drag does not move such a number.
   */
  numbers(spec: S, handle: Handle): readonly Revived<FeatureParameter>[] | null;
  /**
   * The parameters after a drag of an arrow or a square by `shift`, in mm along each axis of the manipulator's frame.
   *
   * # Preconditions
   * `spec` has the arrow or the square (see `numbers`); the components of `shift` along the other axes are 0.
   */
  shifted(spec: S, shift: Vec): S;
  /**
   * The parameters after a drag of the arc about the axis `axis` of the manipulator's frame by `angle` radians,
   * counter-clockwise looking against the axis.
   *
   * # Preconditions
   * `spec` has the arc (see `numbers`).
   */
  turned(spec: S, axis: AxisIndex, angle: number): S;
  /**
   * The parameters after a drag of the box at the centre by the factor `factor`, above 0.
   *
   * # Preconditions
   * `spec` has the box (see `numbers`).
   */
  scaled(spec: S, factor: number): S;
}

/**
 * How a page lets the kernel make the parameters of type `S` of objects picked in any order (see `DraftPicks` of the
 * store), instead of asking which object fills which field.
 */
export interface FeatureFromPicks<S> {
  /** The list that takes the objects. */
  readonly field: SpecField<readonly DraftPick[]>;
  /** The parameters while no object is picked: complete, so that a new feature can be confirmed as it opens. */
  readonly withoutPicks: S;
  /**
   * Asks the kernel for the parameters it can make of `objects` for the feature `target` (none for a new one), those
   * meant first in front; none if it did not answer.
   */
  ask(app: App, target: NameId | null, objects: readonly DraftPick[]): Promise<readonly S[] | null>;
  /** The parameters `made` with what the user set in `before` and both have, e.g. a distance typed before a pick. */
  adopted(before: S, made: S): S;
}

/** A selection field of a page of features of kind `K`. */
export type SelectionField<K extends FeatureKind> = SpecField<SpecOf<K>>;

/** Properties of a feature's page. */
export interface FeaturePageProps<K extends FeatureKind> {
  readonly spec: SpecOf<K>;
  /** The ids of the selection fields the draft awaits (see `FeatureDraft.awaiting` of the store). */
  readonly awaiting: readonly string[];
  /** The code of the error with which the kernel failed the previewed feature, or none: a field may show it is at fault. */
  readonly failure: string | null;
  /**
   * Changes the draft; the page passes the complete new parameters, and the fields the draft awaits if they change
   * (else they stay as they are).
   */
  readonly change: (spec: SpecOf<K>, awaiting?: readonly string[]) => void;
}

/** The tabs of a feature that works with solids and with sheets. */
export const ON_BOTH_TABS: readonly FeatureTab[] = ['features', 'surfaces'];

/** The tab of a feature that works with solids only. */
export const ON_FEATURES_TAB: readonly FeatureTab[] = ['features'];

/** The tab of a feature that works with sheets only. */
export const ON_SURFACES_TAB: readonly FeatureTab[] = ['surfaces'];

/**
 * The groups of features on the tabs of features of the command toolbar, in the order a tab lists them, each as the
 * name it is known by. A tab lists the groups that have a feature on it, each as a panel (see `FEATURE_GROUP_PANELS`).
 *
 * - `sketches`: what draws the curves other features are built on (a sketch, a 3D sketch, a sketch on Faces).
 * - `reference`: the construction geometry other features refer to (a plane, a point, a helix).
 * - `shapes`: what builds or cuts a body or a sheet from a profile, a path or a hole position.
 * - `boundaries`: the sheets that are built from boundaries.
 * - `modify`: what changes a body or a sheet as a whole (the fillet and chamfer of edges, a shell, the offset, extension,
 *   trim, knit or thickness of sheets).
 * - `copies`: what copies or moves bodies.
 * - `combine`: what combines bodies or takes parts of them away (a boolean, the deletion of Faces or bodies, a split
 *   line).
 */
export const FEATURE_GROUP_ORDER = [
  'sketches',
  'reference',
  'shapes',
  'boundaries',
  'modify',
  'copies',
  'combine',
  'design',
] as const;

/** The group a feature is listed in on the tabs of features (see `FEATURE_GROUP_ORDER`). */
export type FeatureGroup = (typeof FEATURE_GROUP_ORDER)[number];

/** How a group of features stands as a panel on the tabs of features. */
export interface FeatureGroupPanel {
  /** The name the panel stands under. */
  readonly label: MessageKey;
  /**
   * The commands the panel promotes to buttons, in order. A tab promotes those of them that are on it: a group whose
   * features differ between the tabs names those of both, so that each tab promotes at most as many as a panel may.
   */
  readonly promoted: readonly string[];
}

/** The panel of each group of features. */
export const FEATURE_GROUP_PANELS: { readonly [G in FeatureGroup]: FeatureGroupPanel } = {
  sketches: { label: 'panel.sketch', promoted: ['sketch'] },
  reference: { label: 'panel.reference', promoted: ['plane'] },
  shapes: { label: 'panel.create', promoted: ['extrude', 'revolve', 'sweep'] },
  boundaries: { label: 'panel.boundary', promoted: ['planarSurface', 'meowNurbs'] },
  modify: { label: 'panel.modify', promoted: ['fillet', 'chamfer', 'hollow', 'trimSurface', 'knit', 'thicken'] },
  copies: { label: 'panel.copies', promoted: ['mirror', 'linearPattern', 'circularPattern'] },
  design: { label: 'panel.design', promoted: ['optimizeTopology'] },
  combine: { label: 'panel.combine', promoted: ['boolean', 'deleteFace'] },
};

/** No numbers: one array, so that every module without numbers gives the same value. */
const NO_NUMBERS: readonly Revived<FeatureParameter>[] = [];

/** The numbers of the parameters of a feature that has none to type (see `FeatureModule.numbers`). */
export function noNumbers(): readonly Revived<FeatureParameter>[] {
  return NO_NUMBERS;
}

/** A feature in the UI. */
export interface FeatureModule<K extends FeatureKind> {
  readonly kind: K;
  readonly icon: IconName;
  /** The name of the kind, e.g. as the title of a new feature's page. */
  readonly label: MessageKey;
  /**
   * The numbers the parameters have, each a field of the page, as the kernel numbers them (`FeatureParameter`): the
   * draft keeps the expressions typed for these only.
   */
  numbers(spec: SpecOf<K>): readonly Revived<FeatureParameter>[];
  /** The selection fields of the page for the parameters, in the order the page shows them. */
  fields(spec: SpecOf<K>): readonly SelectionField<K>[];
  /** Whether the kernel can preview the parameters. */
  previewable(spec: SpecOf<K>): boolean;
  /**
   * Whether the page offers the preview modes: whether the feature has a result to show in them at all, once its
   * parameters are complete. Independent of the parameters, so that the page does not jump while they change.
   */
  readonly previewModes: boolean;
  /** A manually computed feature needs its successful preview before confirmation. */
  readonly requiresResult?: boolean;
  /** Temporary visibility while picking or comparing a result. Does not change saved Body preferences. */
  readonly hiddenBodies?: (
    spec: SpecOf<K>,
    draft: FeatureDraft,
    activeField: string | null,
    inputs: readonly NameId[],
    hidden: ReadonlySet<NameId>,
  ) => ReadonlySet<NameId>;
  /**
   * Whether the kernel decides a change of the parameters: it stands only if the kernel previews it, and otherwise the
   * page keeps the parameters it had and shows why (see `tryDraft` of the store). For parameters the UI cannot check,
   * e.g. Faces of a Surface Sketch that must lie flat together.
   */
  readonly kernelDecides: boolean;
  /**
   * The objects of the model the page works on, e.g. the Faces of a Surface Sketch: the 3D view shows them as they are
   * and fades the rest of the model. None to show the model as it is.
   */
  readonly focus: ((spec: SpecOf<K>) => readonly NameId[]) | null;
  /**
   * Whether the parameters are complete, so that the page can be confirmed once the draft awaits no field (see
   * `draftComplete`).
   */
  complete(spec: SpecOf<K>): boolean;
  readonly Page: ComponentType<FeaturePageProps<K>>;
  /** Additional editable details nested beneath this feature in the history. */
  readonly TreeDetails?: ComponentType<{
    readonly feature: Revived<FeatureView>;
    readonly depth: number;
    readonly edit: (section: string, field: string | null) => void;
  }>;
  /**
   * How the kernel makes the parameters of objects picked in any order; absent for a feature whose page asks for each
   * object in a field of its own.
   */
  readonly fromPicks?: FeatureFromPicks<SpecOf<K>>;
  /**
   * What a kind says that gives faces of the input a new surface under their old names, so that the way from such a face
   * leads to it and not only to the feature that made the face (see `lastReshaping`); absent for every other kind.
   */
  readonly reshapes?: {
    /** The faces a feature with the parameters `spec` reshapes. */
    faces(spec: SpecOf<K>): readonly NameId[];
    /** The ids of its commands in the context menu of a face it reshaped. */
    readonly menu: readonly string[];
  };
  /** Its lengths or angles that the 3D view shows as marks to drag, or none if it has no such numbers. */
  readonly measures: FeatureMeasures<SpecOf<K>> | null;
  /**
   * The markers its page shows in the 3D view for the parameters `spec` of the draft in `state`, or none if it shows
   * none (see `FeatureMarker`).
   */
  readonly markers: ((state: AppState, spec: SpecOf<K>) => readonly FeatureMarker<SpecOf<K>>[]) | null;
  /** The manipulator its page shows in the 3D view, or none if it has no motion to drag (see `FeatureManipulator`). */
  readonly manipulator: FeatureManipulator<SpecOf<K>> | null;
  /** Its commands: those that create a feature of the kind, and those that act on one (e.g. hide a sketch). */
  readonly commands: readonly Command[];
  /**
   * The display mode a page of the feature opens in for the parameters, and takes again when a change of the
   * parameters changes it: the proposal as a ghost over the input for most (see `ghostPreview`), in full for
   * parameters that build sheets, which change no body of the input, and for a feature that only takes away (see
   * `fullPreview`).
   */
  defaultPreview(spec: SpecOf<K>): PreviewMode;
  /** The ids of its commands on the tabs of the command toolbar that list them (see `tabs`), in order. */
  readonly toolbar: readonly string[];
  /**
   * The group its commands are listed in on those tabs, or none if it is on no tab. Within a group the features follow
   * the order of `FEATURES`; the groups follow the order of `FEATURE_GROUP_ORDER`.
   */
  readonly group: FeatureGroup | null;
  /**
   * The tabs of features of the command toolbar that list its commands: the Features tab for what builds or changes
   * solids, the Surfaces tab for what builds sheets, acts on them, or is what they are built on (a sketch, a plane).
   * See `ON_BOTH_TABS`, `ON_FEATURES_TAB` and `ON_SURFACES_TAB`.
   */
  readonly tabs: readonly FeatureTab[];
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
 * selection field active and in the display mode of the module for the parameters, and previews the draft if the
 * module can. With `picks` the page has the list of `FeatureModule.fromPicks`, active and holding them, and `spec`
 * stands until the kernel made parameters of them.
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
  picks?: readonly DraftPick[],
): void {
  const list = picks === undefined ? undefined : module.fromPicks?.field;
  ui.setState({ activeField: (list ?? module.fields(spec)[0])?.id ?? null, offered: [], featureSection: null });
  const preview = module.defaultPreview(spec);
  app.actions.beginFeature(spec, target, module.previewable(spec), [], preview, undefined, picks);
}

/**
 * The field of `fields` that takes the next pick after one filled the field `active` and gave the parameters `spec`:
 * the next vacant one below it, else, while the parameters are not `complete`, the first vacant one, else the same. A
 * field that does not tell whether it is vacant (see `SpecField.vacant`) keeps the picks, and so does one the pick
 * emptied (a repeated one).
 *
 * # Preconditions
 * None.
 */
export function fieldAfterPick<S>(fields: readonly SpecField<S>[], spec: S, active: string, complete: boolean): string {
  const at = fields.findIndex((field) => field.id === active);
  const vacant = (field: SpecField<S>) => field.vacant?.(spec) ?? false;
  const filled = fields[at];
  if (filled?.vacant === undefined || filled.items(spec).length === 0) {
    return active;
  }
  const next = fields.slice(at + 1).find(vacant) ?? (complete ? undefined : fields.find(vacant));
  return next?.id ?? active;
}

/**
 * The display mode of a feature whose proposal always shows as a ghost over the input (see
 * `FeatureModule.defaultPreview`).
 *
 * # Preconditions
 * None.
 */
export function ghostPreview(): PreviewMode {
  return 'ghost';
}

/**
 * The display mode of a feature whose proposal always shows in full (see `FeatureModule.defaultPreview`): one that
 * only takes away, and so has no new faces a ghost could show over the input.
 *
 * # Preconditions
 * None.
 */
export function fullPreview(): PreviewMode {
  return 'full';
}

/** The items for a list of names. */
export function nameItems(names: readonly NameId[]): readonly PickedItem[] {
  return names.map((name) => ({ kind: 'name', name }));
}

/** The name an item stands for, or none for a base plane and the origin. */
export function itemName(item: PickedItem): NameId | null {
  return item.kind === 'name' ? item.name : null;
}

/** The name of a picked object of one of `kinds`, or none for any other object, a base plane and the origin. */
function namedOfKinds(kinds: readonly PickKind[]): (hit: PickedObject) => NameId | null {
  return (hit) =>
    hit.kind !== 'basePlane' && hit.kind !== 'origin' && isViewKind(hit.kind) && kinds.includes(hit.kind)
      ? hit.name
      : null;
}

/**
 * The picked Body, or the Body of a picked Face. Picks outside the current input have no Body.
 *
 * # Preconditions
 * None.
 */
export function pickedBody(hit: PickedObject, state: AppState): NameId | null {
  if (hit.kind === 'body') return inputView(state).bodies.find((body) => body.name === hit.name)?.name ?? null;
  return hit.kind === 'face' ? bodyOfFace(inputView(state), hit.name) : null;
}

/**
 * The solid selected in the tree or picked by one of its Faces. Other objects have none.
 *
 * # Preconditions
 * None.
 */
export function pickedSolid(hit: PickedObject, state: AppState): NameId | null {
  const body = pickedBody(hit, state);
  const solid = inputView(state).bodies.find((candidate) => candidate.name === body)?.solid;
  return solid === true ? body : null;
}

/**
 * The selected Bodies and the Bodies of selected Faces, each once in selection order. If `solid` is given,
 * only Bodies of that kind qualify. Objects absent from the feature input are ignored.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(Bodies + selection) time and space.
 */
export function selectedBodies(state: AppState, solid?: boolean): NameId[] {
  const view = inputView(state);
  const ofKind = new Set(
    view.bodies.filter((body) => solid === undefined || body.solid === solid).map((body) => body.name),
  );
  const selected = new Set<NameId>();
  for (const name of state.selection) {
    const body = bodyOfFace(view, name) ?? name;
    if (ofKind.has(body)) selected.add(body);
  }
  return [...selected];
}

/**
 * The selected faces of the input, of any body, in the order of the selection: those a new feature that works on faces
 * of solids and of sheets starts with (a delete face, a pipe cut).
 *
 * # Preconditions
 * None.
 */
export function selectedFaces(state: AppState): NameId[] {
  const { faces } = inputView(state);
  return state.selection.filter((name) => faces.has(name));
}

/**
 * The last feature in effect that gave the face `name` its surface under its old name, where `facesOf` says which faces
 * a feature with given parameters reshapes; none if no feature did. A face cut from another one later has the surface of
 * that one, so the names it extends count as well.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(features · faces they reshape + links of the name).
 */
export function lastReshaping(
  state: Pick<AppState, 'part' | 'names'>,
  name: NameId,
  facesOf: (spec: Spec) => readonly NameId[],
): Revived<FeatureView> | null {
  const names = new Set<NameId>();
  for (let next: NameId | null = name; next !== null && !names.has(next);) {
    names.add(next);
    const body = state.names.get(next);
    next = body?.type === 'linked' ? body.base : null;
  }
  const inEffect = state.part?.features.slice(0, state.part.rollback).filter((feature) => !feature.suppressed) ?? [];
  return inEffect.findLast((feature) => facesOf(feature.spec).some((face) => names.has(face))) ?? null;
}

/**
 * The selected edges of the input, of any body, in the order of the selection: those a new feature that works on edges
 * of solids and of sheets starts with (an extend surface, a pipe cut).
 *
 * # Preconditions
 * None.
 */
export function selectedEdges(state: AppState): NameId[] {
  const objects = viewObjects(inputView(state));
  return state.selection.filter((name) => objects.get(name)?.kind === 'edge');
}

/**
 * The kinds of objects a field takes that is bounded or guided by curves piece by piece (a fill, a planar surface):
 * pieces of curves of sketches, where points of the sketch cut the curve under the pointer, else the curve; pieces of
 * edges of bodies, where points of sketches cut the edge under the pointer, else the edge; and construction curves.
 */
export const CURVE_OR_PIECE_KINDS = ['sketchPiece', 'sketchCurve', 'edgePiece', 'edge', 'curve'] as const;

/**
 * The selected curves of sketches, edges and pieces of either of the input, in the order of the selection: those a new
 * feature starts with whose field takes `CURVE_OR_PIECE_KINDS`.
 *
 * # Preconditions
 * None.
 */
export function selectedCurvesOrPieces(state: AppState): NameId[] {
  const objects = viewObjects(inputView(state));
  return state.selection.filter((name) => {
    const kind = objects.get(name)?.kind;
    return kind === 'sketchCurve' || kind === 'sketchPiece' || kind === 'edge' || kind === 'edgePiece';
  });
}

/**
 * The selected faces of solids of the input, in the order of the selection: those a new feature that changes faces of
 * solids starts with.
 *
 * # Preconditions
 * None.
 */
export function selectedSolidFaces(state: AppState): NameId[] {
  const view = inputView(state);
  return state.selection.filter((name) => view.faces.has(name) && pickedSolid({ kind: 'face', name }, state) !== null);
}

/**
 * The selected edges of solids of the input, in the order of the selection: those a new feature along edges of solids
 * starts with (a lip).
 *
 * # Preconditions
 * None.
 */
export function selectedSolidEdges(state: AppState): NameId[] {
  const view = inputView(state);
  const objects = viewObjects(view);
  const solids = new Set(view.bodies.filter((body) => body.solid).map((body) => body.name));
  return state.selection.filter((name) => {
    const object = objects.get(name);
    return object?.kind === 'edge' && [...object.bodies].some((body) => solids.has(body));
  });
}

/**
 * The bodies a new feature that copies bodies starts with (a mirror, a pattern): the selected ones (see
 * `selectedBodies`), or the one body of the part if none is selected.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * As `selectedBodies`.
 */
export function startingBodies(state: AppState): readonly NameId[] {
  const selected = selectedBodies(state);
  const { bodies } = inputView(state);
  const [only] = bodies;
  return selected.length === 0 && bodies.length === 1 && only !== undefined ? [only.name] : selected;
}

/**
 * The selection field of a list of names, on parameters of type `S` that hold it where `get` and `set` say. Picking
 * toggles the name `accept` makes of a hit (by default the name of an object of one of the field's kinds); a hit it
 * makes no name of does not fit the field.
 *
 * # Preconditions
 * `set` stores the list so that `get` returns it.
 */
export function nameListField<S>(
  texts: Pick<SpecField<S>, 'id' | 'label' | 'hint' | 'kinds'>,
  get: (spec: S) => readonly NameId[],
  set: (spec: S, names: readonly NameId[]) => S,
  accept: (hit: PickedObject, spec: S, state: AppState) => NameId | null = namedOfKinds(texts.kinds),
): SpecField<S> {
  return {
    ...texts,
    items: (spec) => nameItems(get(spec)),
    pick(spec, hit, state) {
      const name = accept(hit, spec, state);
      return name === null ? null : set(spec, toggled(get(spec), name));
    },
    remove: (spec, item) =>
      item.kind === 'name'
        ? set(
            spec,
            get(spec).filter((name) => name !== item.name),
          )
        : spec,
    renamed: (spec, rename) => set(spec, get(spec).map(rename)),
  };
}

/**
 * The selection field of one optional name, on parameters of type `S` that hold it where `get` and `set` say. Picking
 * the name `accept` makes of a hit (by default the name of an object of one of the field's kinds) replaces the name, or
 * clears it if it is the same; a hit it makes no name of does not fit the field.
 *
 * # Preconditions
 * `set` stores the name so that `get` returns it.
 */
export function optionalNameField<S>(
  texts: Pick<SpecField<S>, 'id' | 'label' | 'hint' | 'kinds'>,
  get: (spec: S) => NameId | null,
  set: (spec: S, name: NameId | null) => S,
  accept: (hit: PickedObject, spec: S, state: AppState) => NameId | null = namedOfKinds(texts.kinds),
): SpecField<S> {
  return {
    ...texts,
    items(spec) {
      const name = get(spec);
      return name === null ? [] : nameItems([name]);
    },
    pick(spec, hit, state) {
      const name = accept(hit, spec, state);
      return name === null ? null : set(spec, get(spec) === name ? null : name);
    },
    remove: (spec) => set(spec, null),
    renamed(spec, rename) {
      const name = get(spec);
      return name === null ? spec : set(spec, rename(name));
    },
  };
}
