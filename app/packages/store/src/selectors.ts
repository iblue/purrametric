// Questions the UI asks of the state, answered from what the kernel reported, without any geometry.
import type { NameId, Revived, SketchView, ViewKind } from '@purrametric/protocol';

import type { AppState } from './app-store';
import type { Mode } from './mode';

/** Which views the 3D view shows: one active, and one as a ghost behind it, or none. */
export interface ViewChoice {
  readonly active: ViewKind;
  readonly ghost: ViewKind | null;
}

/**
 * The views to show in a mode: the preview while the kernel previews a draft, the part before the open sketch's
 * feature (the base view, which the kernel sends when the sketch opens) while a sketch is open, the applied part
 * otherwise.
 *
 * # Preconditions
 * None.
 */
export function viewChoice(mode: Mode): ViewChoice {
  if (mode.kind === 'editFeature' && mode.draft.preview.status === 'shown') {
    return { active: 'Preview', ghost: null };
  }
  if (mode.kind === 'sketch') {
    return { active: 'Base', ghost: null };
  }
  return { active: 'Main', ghost: null };
}

/** How far the constraints determine the open sketch. */
export type SketchStatus = 'under' | 'full' | 'over';

/**
 * The status of a sketch: over-constrained if the kernel found contradicting constraints, fully defined if every
 * point and entity is, under-defined otherwise.
 *
 * # Cost
 * O(points + entities).
 */
export function sketchStatus(sketch: Revived<SketchView>): SketchStatus {
  if (sketch.conflicting.length > 0) {
    return 'over';
  }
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

/** Whether the kernel can take requests and the part is there. */
export function isReady(state: AppState): boolean {
  return state.connection.status === 'ready' && state.part !== null;
}
