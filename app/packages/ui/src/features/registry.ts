// The registry of features: one module per kind. Everything that handles a feature of any kind goes through
// `withFeature`, which pairs the parameters with the module of their kind, or through the lists and questions here,
// which collect what the modules declare: their commands, where they are placed, how an existing one opens.
import type { BasePlane, FeatureView, NameId, Revived } from '@purrametric/protocol';
import {
  type App,
  type AppState,
  type FeatureDraft,
  type Mode,
  featureOfObject,
  type Spec,
  type SpecNames,
  type SpecNumbers,
} from '@purrametric/store';
import type { StoreApi } from 'zustand/vanilla';

import type { Command } from '../commands/command';
import { type CommandPanel, panel } from '../commands/panel';
import type { FeatureTab, UiState } from '../ui-store';
import { BOOLEAN_FEATURE } from './boolean-feature';
import { CHAMFER_FEATURE } from './chamfer-feature';
import { CIRCULAR_PATTERN_FEATURE } from './circular-pattern-feature';
import { CUT_WITH_SURFACE_FEATURE } from './cut-with-surface-feature';
import { OPTIMIZE_TOPOLOGY_FEATURE } from './optimization';
import { DELETE_BODY_FEATURE } from './delete-body-feature';
import { DELETE_FACE_FEATURE } from './delete-face-feature';
import { DRAFT_FEATURE } from './draft-feature';
import { EDIT_CURVE_FEATURE } from './edit-curve-feature';
import { ENCLOSE_FEATURE } from './enclose-feature';
import { EXTEND_SURFACE_FEATURE } from './extend-surface-feature';
import { FREEFORM_FEATURE } from './freeform-feature';
import { OFFSET_SURFACE_FEATURE } from './offset-surface-feature';
import { EXTRUDE_FEATURE } from './extrude-feature';
import {
  FEATURE_GROUP_ORDER,
  FEATURE_GROUP_PANELS,
  type FeatureKind,
  type FeatureModule,
  itemName,
  lastReshaping,
  openPage,
  type PickedObject,
  type SpecOf,
} from './feature-module';
import { pickNames } from './picks';
import { FILLET_FEATURE } from './fillet-feature';
import { HELIX_FEATURE } from './helix-feature';
import { HOLE_FEATURE } from './hole-feature';
import { HOLLOW_FEATURE } from './hollow-feature';
import { IMPORT_FEATURE } from './import-feature';
import { KNIT_FEATURE } from './knit-feature';
import { THICKEN_FEATURE } from './thicken-feature';
import { LINEAR_PATTERN_FEATURE } from './linear-pattern-feature';
import { LOFT_FEATURE } from './loft-feature';
import { MEOW_NURBS_FEATURE } from './meownurbs-feature';
import { MIRROR_FEATURE } from './mirror-feature';
import { LIP_FEATURE } from './lip-feature';
import { MOVE_FACE_FEATURE } from './move-face-feature';
import { MUTUAL_TRIM_FEATURE } from './mutual-trim-feature';
import { PIPE_CUT_FEATURE } from './pipe-cut-feature';
import { PLANAR_SURFACE_FEATURE } from './planar-surface-feature';
import { PLANE_FEATURE } from './plane-feature';
import { POINT_FEATURE } from './point-feature';
import { PROJECT_CURVE_FEATURE } from './project-curve-feature';
import { REVOLVE_FEATURE } from './revolve-feature';
import { RIB_FEATURE } from './rib-feature';
import { SKETCH_FEATURE } from './sketch-feature';
import { SPLIT_LINE_FEATURE } from './split-line-feature';
import { SPATIAL_SKETCH_FEATURE } from './spatial-sketch-feature';
import { SUBD_FEATURE } from './subd-feature';
import { SURFACE_SKETCH_FEATURE } from './surface-sketch-feature';
import { SWEEP_FEATURE } from './sweep-feature';
import { TRANSFORM_FEATURE } from './transform-feature';
import { TRANSFORM_SKETCH_FEATURE } from './transform-sketch-feature';
import { TRIM_SURFACE_FEATURE } from './trim-surface-feature';
import { UNKNIT_FEATURE } from './unknit-feature';

/**
 * The module of every kind: a kind missing here is a type error, so no feature drops out of the command toolbar and the
 * menus. The order is that of the groups of `FEATURE_GROUP_ORDER`, and within a group the order its features are listed
 * in on the tabs of features.
 */
export const FEATURES: { readonly [K in FeatureKind]: FeatureModule<K> } = {
  sketch: SKETCH_FEATURE,
  spatialSketch: SPATIAL_SKETCH_FEATURE,
  surfaceSketch: SURFACE_SKETCH_FEATURE,
  transformSketch: TRANSFORM_SKETCH_FEATURE,
  plane: PLANE_FEATURE,
  point: POINT_FEATURE,
  helix: HELIX_FEATURE,
  projectCurve: PROJECT_CURVE_FEATURE,
  editCurve: EDIT_CURVE_FEATURE,
  extrude: EXTRUDE_FEATURE,
  revolve: REVOLVE_FEATURE,
  sweep: SWEEP_FEATURE,
  loft: LOFT_FEATURE,
  hole: HOLE_FEATURE,
  rib: RIB_FEATURE,
  planarSurface: PLANAR_SURFACE_FEATURE,
  meowNurbs: MEOW_NURBS_FEATURE,
  fillet: FILLET_FEATURE,
  chamfer: CHAMFER_FEATURE,
  hollow: HOLLOW_FEATURE,
  moveFace: MOVE_FACE_FEATURE,
  draft: DRAFT_FEATURE,
  lip: LIP_FEATURE,
  pipeCut: PIPE_CUT_FEATURE,
  offsetSurface: OFFSET_SURFACE_FEATURE,
  extendSurface: EXTEND_SURFACE_FEATURE,
  freeform: FREEFORM_FEATURE,
  trimSurface: TRIM_SURFACE_FEATURE,
  mutualTrim: MUTUAL_TRIM_FEATURE,
  enclose: ENCLOSE_FEATURE,
  knit: KNIT_FEATURE,
  unknit: UNKNIT_FEATURE,
  thicken: THICKEN_FEATURE,
  mirror: MIRROR_FEATURE,
  linearPattern: LINEAR_PATTERN_FEATURE,
  circularPattern: CIRCULAR_PATTERN_FEATURE,
  transform: TRANSFORM_FEATURE,
  boolean: BOOLEAN_FEATURE,
  cutWithSurface: CUT_WITH_SURFACE_FEATURE,
  deleteFace: DELETE_FACE_FEATURE,
  deleteBody: DELETE_BODY_FEATURE,
  optimizeTopology: OPTIMIZE_TOPOLOGY_FEATURE,
  splitLine: SPLIT_LINE_FEATURE,
  subd: SUBD_FEATURE,
  import: IMPORT_FEATURE,
};

/** Works with parameters of any kind and the module of their kind. */
export type WithFeature<R> = <K extends FeatureKind>(module: FeatureModule<K>, spec: SpecOf<K>) => R;

/**
 * Calls `apply` with the parameters and the module of their kind.
 *
 * # Preconditions
 * None.
 */
export function withFeature<R>(spec: Spec, apply: WithFeature<R>): R {
  switch (spec.type) {
    case 'sketch':
      return apply(FEATURES.sketch, spec);
    case 'spatialSketch':
      return apply(FEATURES.spatialSketch, spec);
    case 'surfaceSketch':
      return apply(FEATURES.surfaceSketch, spec);
    case 'transformSketch':
      return apply(FEATURES.transformSketch, spec);
    case 'extrude':
      return apply(FEATURES.extrude, spec);
    case 'revolve':
      return apply(FEATURES.revolve, spec);
    case 'sweep':
      return apply(FEATURES.sweep, spec);
    case 'loft':
      return apply(FEATURES.loft, spec);
    case 'boolean':
      return apply(FEATURES.boolean, spec);
    case 'fillet':
      return apply(FEATURES.fillet, spec);
    case 'chamfer':
      return apply(FEATURES.chamfer, spec);
    case 'hole':
      return apply(FEATURES.hole, spec);
    case 'rib':
      return apply(FEATURES.rib, spec);
    case 'hollow':
      return apply(FEATURES.hollow, spec);
    case 'moveFace':
      return apply(FEATURES.moveFace, spec);
    case 'lip':
      return apply(FEATURES.lip, spec);
    case 'pipeCut':
      return apply(FEATURES.pipeCut, spec);
    case 'draft':
      return apply(FEATURES.draft, spec);
    case 'plane':
      return apply(FEATURES.plane, spec);
    case 'point':
      return apply(FEATURES.point, spec);
    case 'helix':
      return apply(FEATURES.helix, spec);
    case 'projectCurve':
      return apply(FEATURES.projectCurve, spec);
    case 'editCurve':
      return apply(FEATURES.editCurve, spec);
    case 'mirror':
      return apply(FEATURES.mirror, spec);
    case 'linearPattern':
      return apply(FEATURES.linearPattern, spec);
    case 'circularPattern':
      return apply(FEATURES.circularPattern, spec);
    case 'deleteFace':
      return apply(FEATURES.deleteFace, spec);
    case 'optimizeTopology':
      return apply(FEATURES.optimizeTopology, spec);
    case 'deleteBody':
      return apply(FEATURES.deleteBody, spec);
    case 'cutWithSurface':
      return apply(FEATURES.cutWithSurface, spec);
    case 'mutualTrim':
      return apply(FEATURES.mutualTrim, spec);
    case 'enclose':
      return apply(FEATURES.enclose, spec);
    case 'trimSurface':
      return apply(FEATURES.trimSurface, spec);
    case 'extendSurface':
      return apply(FEATURES.extendSurface, spec);
    case 'offsetSurface':
      return apply(FEATURES.offsetSurface, spec);
    case 'planarSurface':
      return apply(FEATURES.planarSurface, spec);
    case 'meowNurbs':
      return apply(FEATURES.meowNurbs, spec);
    case 'freeform':
      return apply(FEATURES.freeform, spec);
    case 'knit':
      return apply(FEATURES.knit, spec);
    case 'unknit':
      return apply(FEATURES.unknit, spec);
    case 'thicken':
      return apply(FEATURES.thicken, spec);
    case 'transform':
      return apply(FEATURES.transform, spec);
    case 'splitLine':
      return apply(FEATURES.splitLine, spec);
    case 'subd':
      return apply(FEATURES.subd, spec);
    case 'import':
      return apply(FEATURES.import, spec);
  }
}

/**
 * The names in the parameters of features, read and replaced through the fields of their kind: every name of a draft
 * is in a selection field of its page.
 */
export const SPEC_NAMES: SpecNames = {
  names: (spec) =>
    withFeature(spec, (module, typed) => [
      ...new Set(
        module
          .fields(typed)
          .flatMap((field) => field.items(typed))
          .map(itemName)
          .filter((name): name is NameId => name !== null),
      ),
    ]),
  renamed: (spec, rename) =>
    withFeature(spec, (module, typed) =>
      module.fields(typed).reduce((renamed, field) => field.renamed(renamed, rename), typed),
    ),
};

/** The numbers the parameters of features have, by the module of their kind (see `FeatureModule.numbers`). */
export const SPEC_NUMBERS: SpecNumbers = (spec) => withFeature(spec, (module, typed) => module.numbers(typed));

/** A module of any kind. */
type AnyFeatureModule = { readonly [K in FeatureKind]: FeatureModule<K> }[FeatureKind];

/** The modules in the order of `FEATURES`. */
const MODULES: readonly AnyFeatureModule[] = Object.values(FEATURES);

/** The commands of every feature. */
export const FEATURE_COMMANDS: readonly Command[] = MODULES.flatMap((module) => module.commands);

/**
 * The panels of a tab of features of the command toolbar (see `FeatureModule.tabs`), in the order of
 * `FEATURE_GROUP_ORDER`: a panel for each group that has a feature on the tab, with the commands of those features,
 * and of its promoted commands those that are on the tab.
 *
 * # Preconditions
 * Every group with a feature on the tab promotes at least one command that is on it.
 */
export function featurePanels(tab: FeatureTab): readonly CommandPanel[] {
  const modules = MODULES.filter((module) => module.tabs.includes(tab));
  return FEATURE_GROUP_ORDER.flatMap((group) => {
    const commands = modules.filter((module) => module.group === group).flatMap((module) => module.toolbar);
    if (commands.length === 0) {
      return [];
    }
    const { label, promoted } = FEATURE_GROUP_PANELS[group];
    return [
      panel({ id: group, label, sections: [commands], promoted: promoted.filter((id) => commands.includes(id)) }),
    ];
  });
}

/**
 * The commands that start a feature placed on `on`, e.g. a sketch or a construction plane on a base plane, a planar
 * face or a construction plane, in the order of the modules; none if no feature is placed on it.
 *
 * # Preconditions
 * None.
 */
export function placementCommands(state: AppState, on: PickedObject): readonly string[] {
  return MODULES.flatMap((module) =>
    module.placement !== null && module.placement.spec(state, on) !== null ? [module.placement.command] : [],
  );
}

/**
 * The objects of the model a page of the parameters `spec` works on, which the 3D view shows as they are while it
 * fades the rest of the model; none to show the model as it is (see `FeatureModule.focus`).
 *
 * # Preconditions
 * None.
 */
export function focusOf(spec: Spec): readonly NameId[] | null {
  return withFeature(spec, (module, typed) => (module.focus === null ? null : module.focus(typed)));
}

/**
 * Opens the page of a feature of any kind: a new one (`target` none) or an existing one (see `openPage`).
 *
 * # Preconditions
 * No page or sketch is open.
 */
export function openFeaturePage(app: App, ui: StoreApi<UiState>, spec: Spec, target: NameId | null): void {
  withFeature(spec, (module, typed) => openPage(app, ui, module, typed, target));
}

/**
 * Opens the page of the first feature placed on `on` (e.g. a new sketch on a base plane double-clicked in the tree);
 * nothing if no feature is placed on it.
 *
 * # Preconditions
 * No page or sketch is open.
 */
export function openPlacedOn(app: App, ui: StoreApi<UiState>, on: PickedObject): void {
  const state = app.store.getState();
  for (const module of MODULES) {
    const spec = module.placement?.spec(state, on) ?? null;
    if (spec !== null) {
      openFeaturePage(app, ui, spec, null);
      return;
    }
  }
}

/**
 * Opens an existing feature for editing as its module says (e.g. a sketch in the sketcher), else on its page.
 *
 * # Preconditions
 * No page or sketch is open.
 */
export function openFeature(app: App, ui: StoreApi<UiState>, feature: Revived<FeatureView>): void {
  withFeature(feature.spec, (module, spec) => {
    if (module.open === null) {
      openPage(app, ui, module, spec, feature.name);
    } else {
      module.open(app, ui, feature.name);
    }
  });
}

/**
 * The last feature in effect that reshaped the face `name` as the modules say (see `FeatureModule.reshapes`), with the
 * commands of its module for such a face; none if no feature did.
 */
function reshaping(state: AppState, name: NameId) {
  const feature = lastReshaping(state, name, (spec) =>
    withFeature(spec, (module, typed) => module.reshapes?.faces(typed) ?? []),
  );
  return feature === null
    ? null
    : { feature, menu: withFeature(feature.spec, (module) => module.reshapes?.menu ?? []) };
}

/**
 * The feature a double click on the object `name` of the model opens: the one that reshaped the face last, else the one
 * the object stands for (see `featureOfObject`); none if there is neither.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * As `lastReshaping`.
 */
export function shapingFeature(state: AppState, name: NameId): Revived<FeatureView> | null {
  return reshaping(state, name)?.feature ?? featureOfObject(state, name)?.feature ?? null;
}

/**
 * The commands for the features of the face `name` in its context menu: those of the feature that reshaped it last, then
 * the one that opens the feature that made it; none if there is neither.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * As `lastReshaping`.
 */
export function faceMenu(state: AppState, name: NameId): readonly string[] {
  return [...(reshaping(state, name)?.menu ?? []), ...(featureOfObject(state, name) === null ? [] : ['editFeature'])];
}

/**
 * The names of the objects on the page of `draft`, which the 3D view shows as selected: those picked in any order (see
 * `DraftPicks` of the store) while there are any, else those of its fields.
 *
 * # Preconditions
 * None.
 */
export function draftNames({ picks, spec }: FeatureDraft): readonly NameId[] {
  return picks && picks.objects.length > 0 ? pickNames(picks.objects) : SPEC_NAMES.names(spec);
}

/**
 * The base planes on the page of `draft`, as `draftNames` has the names.
 *
 * # Preconditions
 * None.
 */
export function draftBasePlanes({ picks, spec }: FeatureDraft): readonly BasePlane[] {
  return picks && picks.objects.length > 0
    ? picks.objects.flatMap((pick) => (pick.type === 'base' ? [pick.plane] : []))
    : fieldBasePlanes(spec);
}

/**
 * The base planes among the objects of the fields of a draft, e.g. the plane a new sketch is placed on, so that the 3D
 * view shows them as selected.
 *
 * # Preconditions
 * None.
 */
export function fieldBasePlanes(spec: Spec): readonly BasePlane[] {
  return withFeature(spec, (module, typed) =>
    module
      .fields(typed)
      .flatMap((field) => field.items(typed))
      .flatMap((item) => (item.kind === 'basePlane' ? [item.plane] : [])),
  );
}

/** The current page's temporary visibility, falling back to the user's Body preferences. */
export function pageVisibility(
  mode: Mode,
  field: string | null,
  inputs: readonly NameId[],
  hidden: ReadonlySet<NameId>,
): ReadonlySet<NameId> {
  if (mode.kind !== 'editFeature') return hidden;
  const { draft } = mode;
  return withFeature(draft.spec, (module, spec) => module.hiddenBodies?.(spec, draft, field, inputs, hidden) ?? hidden);
}
