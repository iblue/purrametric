// Questions the UI asks of the state, answered from what the kernel reported, without any geometry.
import type { BasePlaneView, FeatureView, NameId, Revived, SketchView, ViewKind } from '@purrametric/protocol';

import type { AppState, Connection } from './app-store';
import type { Mode, PreviewAnswer, PreviewState } from './mode';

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
      return null;
    case 'pending':
      return preview.previous;
    case 'shown':
    case 'refused':
      return preview;
  }
}

/**
 * The view the 3D view shows in a mode: the preview while the page shows one the kernel made of the draft (also while
 * the next one is pending), the part before the open sketch's feature (the base view, which the kernel sends when the
 * sketch opens) while a sketch is open, the applied part otherwise.
 *
 * # Preconditions
 * None.
 */
export function activeView(mode: Mode): ViewKind {
  if (mode.kind === 'editFeature' && shownAnswer(mode.draft.preview)?.status === 'shown') {
    return 'Preview';
  }
  if (mode.kind === 'sketch') {
    return 'Base';
  }
  return 'Main';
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
 * The bodies of the applied part, by name, in the part's order.
 *
 * # Cost
 * O(bodies).
 */
export function bodyNames(state: AppState): readonly NameId[] {
  return state.views.Main.bodies.map((body) => body.name);
}

/** A feature of the part with its position in the feature list. */
export interface PlacedFeature {
  readonly feature: Revived<FeatureView>;
  readonly index: number;
}

/**
 * The selected feature with its position, if exactly one object is selected and it is a feature of the part.
 *
 * # Cost
 * O(features).
 */
export function selectedFeature(state: AppState): PlacedFeature | null {
  const [name] = state.selection;
  if (state.selection.length !== 1 || name === undefined || !state.part) {
    return null;
  }
  const index = state.part.features.findIndex((feature) => feature.name === name);
  const feature = state.part.features[index];
  return feature ? { feature, index } : null;
}

/** Whether the kernel can take requests and the part is there. */
export function isReady(state: AppState): boolean {
  return state.connection.status === 'ready' && state.part !== null;
}
