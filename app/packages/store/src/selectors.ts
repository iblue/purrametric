// Questions the UI asks of the state, answered from what the kernel reported, without any geometry.
import type {
  BasePlaneView,
  ComposedView,
  ErrorView,
  FeatureView,
  NameId,
  Revived,
  SketchView,
  ViewKind,
} from '@purrametric/protocol';

import type { DocumentKind } from '@purrametric/kernel-client';

import type { AppState, Connection } from './app-store';
import type { Mode, PreviewAnswer, PreviewState } from './mode';
import { sketchOfRegion } from './views';

/**
 * The answer to a draft's preview that the page shows: the current one, or while a new preview is pending, the
 * previous one. None while no answer came, or after the preview ended.
 *
 * # Preconditions
 * None.
 */
export function shownAnswer(preview: PreviewState): PreviewAnswer | null {
  switch (preview.status) {
    case 'none':
    case 'lost':
      return null;
    case 'pending':
      return preview.previous;
    case 'shown':
    case 'refused':
      return preview;
  }
}

/**
 * The opaque, pickable view: the visible input before the edited feature in Ghost and None and while the user compares
 * the two, its immediate result in Full once available. An open sketch uses its input; the model uses the applied part at rollback.
 *
 * # Preconditions
 * None.
 */
export function activeView(mode: Mode): ViewKind {
  if (
    mode.kind === 'editFeature' &&
    mode.draft.previewMode === 'full' &&
    mode.draft.compared !== true &&
    shownAnswer(mode.draft.preview)?.status === 'shown'
  ) {
    return 'Preview';
  }
  if (mode.kind === 'editFeature') {
    return mode.draft.reference;
  }
  if (mode.kind === 'sketch' || mode.kind === 'subd') {
    return 'Base';
  }
  return 'Main';
}

/**
 * The errors the 3D view marks, each by its objects and its place: those of the features the user looks at. While a
 * feature is edited that is the feature, with the error of its preview as the page shows it: the failure of the
 * previewed feature, or the refusal of the preview where it names objects; in the model it is every failed feature
 * that is hovered or selected (its row in the tree), in the order of the part. None while a sketch, a cage or a page
 * of the assembly is open.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(features + selected names) in the model, O(1) otherwise.
 */
export function markedErrors(
  state: Pick<AppState, 'mode' | 'part' | 'hover' | 'selection'>,
): readonly Revived<ErrorView>[] {
  const { mode } = state;
  switch (mode.kind) {
    case 'editFeature': {
      const answer = shownAnswer(mode.draft.preview);
      if (answer?.status === 'refused') {
        return answer.error.type === 'refused' ? [answer.error.error] : [];
      }
      const status = answer?.status === 'shown' ? answer.feature?.status : undefined;
      return status?.type === 'failed' ? [status.error] : [];
    }
    case 'model': {
      const lookedAt = new Set(state.hover === null ? state.selection : [...state.selection, state.hover]);
      return (state.part?.features ?? []).flatMap((feature) =>
        lookedAt.has(feature.name) && feature.status.type === 'failed' ? [feature.status.error] : [],
      );
    }
    case 'sketch':
    case 'subd':
    case 'assembly':
      return [];
  }
}

/**
 * Visible source geometry for selection: the original input during a feature edit, otherwise the active model.
 * It never contains preview-only edges or faces, including when Full is displayed. Cost: O(1).
 */
export function inputView(state: Pick<AppState, 'mode' | 'views'>): ComposedView {
  return state.views[state.mode.kind === 'editFeature' ? state.mode.draft.reference : activeView(state.mode)];
}

const NO_BASE_PLANES: readonly Revived<BasePlaneView>[] = [];

/**
 * The base planes the kernel reported in its handshake, or none while no session is open.
 *
 * # Preconditions
 * None.
 */
export function basePlanesOf(connection: Connection): readonly Revived<BasePlaneView>[] {
  return connection.status === 'ready' ? connection.basePlanes : NO_BASE_PLANES;
}

/** How far the constraints determine the open sketch. */
export type SketchStatus = 'under' | 'full';

/**
 * The status of a sketch: fully defined if every point and entity is, under-defined otherwise. A sketch is never
 * over-constrained: the kernel refuses an operation whose constraints contradict each other.
 *
 * # Cost
 * O(points + entities).
 */
export function sketchStatus(sketch: Revived<SketchView>): SketchStatus {
  const defined = sketch.points.every((point) => point.defined) && sketch.entities.every((entity) => entity.defined);
  return defined ? 'full' : 'under';
}

/**
 * Whether a name is an object of a sketch: its origin, a point, an entity, a constraint, a derivation or a region.
 *
 * # Cost
 * O(objects of the sketch).
 */
export function sketchHolds(sketch: Revived<SketchView>, name: NameId): boolean {
  return (
    sketch.origin === name ||
    [sketch.points, sketch.entities, sketch.constraints, sketch.derivations, sketch.regions].some((objects) =>
      objects.some((object) => object.name === name),
    )
  );
}

/**
 * The bodies a feature can act on, by name, in the part's order: those of the model the open page of a feature builds
 * on (see `inputView`), which holds no body the edited feature or a later one creates; without such a page those of
 * the applied part.
 *
 * # Cost
 * O(bodies).
 */
export function bodyNames(state: Pick<AppState, 'mode' | 'views'>): readonly NameId[] {
  return inputView(state).bodies.map((body) => body.name);
}

/**
 * The solids a feature can act on, by name, in the part's order: the bodies of `bodyNames` that the kernel reports as
 * solid.
 *
 * # Cost
 * O(bodies).
 */
export function solidNames(state: Pick<AppState, 'mode' | 'views'>): readonly NameId[] {
  return inputView(state)
    .bodies.filter((body) => body.solid)
    .map((body) => body.name);
}

/** A feature of the part with its position in the feature list. */
export interface PlacedFeature {
  readonly feature: Revived<FeatureView>;
  readonly index: number;
}

/**
 * The feature an object of the model stands for, with its position: a feature by its own name, a Face by the feature
 * the kernel attributes it to. None for any other object, and for a Face without a unique creator.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(features) time and constant space.
 */
export function featureOfObject(state: Pick<AppState, 'mode' | 'views' | 'part'>, name: NameId): PlacedFeature | null {
  return placed(state.part, inputView(state).faces.get(name)?.feature ?? name);
}

/** The feature `name` of the part with its position, or none if the part has no such feature. */
function placed(part: AppState['part'], name: NameId): PlacedFeature | null {
  const index = part?.features.findIndex((feature) => feature.name === name) ?? -1;
  const feature = part?.features[index];
  return feature ? { feature, index } : null;
}

/**
 * The feature and its position for a single selection. With `featureOrFace`, a Face can also identify the feature it
 * stands for (see `featureOfObject`).
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(features) time and constant space.
 */
export function selectedFeature(
  state: AppState,
  source: 'feature' | 'featureOrFace' = 'feature',
): PlacedFeature | null {
  const [name] = state.selection;
  if (state.selection.length !== 1 || name === undefined) {
    return null;
  }
  return source === 'featureOrFace' ? featureOfObject(state, name) : placed(state.part, name);
}

/**
 * The selected features, in the order of the feature list, if nothing but features is selected; else none.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(features · selected names).
 */
export function selectedFeatures(state: Pick<AppState, 'part' | 'selection'>): readonly Revived<FeatureView>[] {
  const features = (state.part?.features ?? []).filter((feature) => state.selection.includes(feature.name));
  return features.length === state.selection.length ? features : [];
}

/**
 * The feature `name` of the part, followed back through Transform Sketches whose result lies where their source lies
 * to the feature that decides where it lies: a sketch feature, or a copy placed on its own. None if the part has no
 * feature on the way.
 *
 * # Cost
 * O(features) per Transform Sketch on the way.
 */
function placingFeature(features: readonly Revived<FeatureView>[], name: NameId): Revived<FeatureView> | null {
  // A feature refers only to features before it, so that the walk ends.
  let index = features.findIndex((feature) => feature.name === name);
  while (index >= 0) {
    const feature = features[index];
    if (feature === undefined) {
      return null;
    }
    const { spec } = feature;
    if (spec.type !== 'transformSketch' || spec.placement.type !== 'source') {
      return feature;
    }
    const { source } = spec;
    const before = features.findIndex((candidate) => candidate.name === source);
    index = before < index ? before : -1;
  }
  return null;
}

/**
 * Whether the sketch of the feature `name` of the part lies in space: a 3D sketch, or a copy of one in space or where
 * its source lies. A copy of it lies in space or where it lies; a sketch in a plane is copied onto a plane or Faces, or
 * where it lies.
 *
 * # Cost
 * O(features) per Transform Sketch on the way.
 */
export function liesInSpace(features: readonly Revived<FeatureView>[], name: NameId): boolean {
  const spec = placingFeature(features, name)?.spec;
  return spec?.type === 'spatialSketch' || (spec?.type === 'transformSketch' && spec.placement.type === 'space');
}

/**
 * Whether the sketch of the feature `name` of the part lies on Faces: a Surface Sketch, or a copy on Faces or of one
 * where it lies. Such a sketch lies where its Faces are: it is not moved.
 *
 * # Cost
 * O(features) per Transform Sketch on the way.
 */
export function liesOnFaces(features: readonly Revived<FeatureView>[], name: NameId): boolean {
  const spec = placingFeature(features, name)?.spec;
  return spec?.type === 'surfaceSketch' || (spec?.type === 'transformSketch' && spec.placement.type === 'faces');
}

/**
 * The sketch on Faces the region `region` of the sketches the input view shows belongs to (see `sketchOfRegion` and
 * `liesOnFaces`): a Surface Sketch, or a copy on Faces; none for a region of a sketch in a plane, and for a name that
 * is no region.
 *
 * # Cost
 * O(regions of the view's sketches + features).
 */
export function surfaceSketchOfRegion(state: Pick<AppState, 'mode' | 'views' | 'part'>, region: NameId): NameId | null {
  const sketch = sketchOfRegion(inputView(state), region);
  return sketch !== null && liesOnFaces(state.part?.features ?? [], sketch) ? sketch : null;
}

/** Whether the kernel can take requests and the part is there. */
export function isReady(state: AppState): boolean {
  return state.connection.status === 'ready' && state.part !== null;
}

/**
 * Whether the kernel can take requests and the session holds a document: a part, an assembly, or both while a part of
 * the assembly is edited in context.
 */
export function documentReady(state: AppState): boolean {
  return state.connection.status === 'ready' && (state.part !== null || state.assembly !== null);
}

/**
 * The kind of the document the session holds: an assembly while the store holds one (also while a part of it is edited
 * in context, as the assembly is what is saved), else a part.
 *
 * # Preconditions
 * None.
 */
export function openDocumentKind(state: AppState): DocumentKind {
  return state.assembly === null ? 'part' : 'assembly';
}

/**
 * The history of the document the user works on: that of the part while one is open (also one edited in context, whose
 * history the kernel reports for the steps made in the edit), else that of the assembly; none without a document.
 */
function documentHistory(
  state: Pick<AppState, 'part' | 'assembly'>,
): { readonly canUndo: boolean; readonly canRedo: boolean } | null {
  return state.part ?? state.assembly?.view ?? null;
}

/** Whether the document the user works on has a step to undo (see `documentHistory`). */
export function canUndoDocument(state: Pick<AppState, 'part' | 'assembly'>): boolean {
  return documentHistory(state)?.canUndo ?? false;
}

/** Whether the document the user works on has a step to redo (see `documentHistory`). */
export function canRedoDocument(state: Pick<AppState, 'part' | 'assembly'>): boolean {
  return documentHistory(state)?.canRedo ?? false;
}
