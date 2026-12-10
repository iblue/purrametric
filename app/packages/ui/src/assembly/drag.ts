// Dragging a component of the assembly that is the model with the left button: a press on a placement grabs the point
// under the pointer, in the coordinates of the occurrence's definition; once the pointer has moved `DRAG_THRESHOLD`
// pixels, every move sends the ray under the pointer, and the kernel pulls the grabbed point towards it as far as the
// component's mates allow, the rest of its mechanism moving along; the release ends the drag as one step of the
// history. A press without such a move stays a click. The kernel places every component; the drag only names the
// point and the ray.
import type { NameId } from '@purrametric/protocol';
import { type App, modelAssembly, occurrenceAt, rootComponent } from '@purrametric/store';
import type { PickHit, ScreenPoint, Vec3, Viewer } from '@purrametric/viewer/api';

import { placedOccurrence } from './shown';

/** How far the pointer moves after a press on a component, in CSS pixels, before the press is a drag. */
export const DRAG_THRESHOLD = 4;

/** A press on a component that may become a drag. */
interface Grab {
  /** The occurrence pressed on. */
  readonly path: readonly NameId[];
  /** The point pressed on, in the coordinates of the occurrence's definition. */
  readonly grab: Vec3;
  /** Where the press was on screen. */
  readonly at: ScreenPoint;
  /** Whether the pointer moved far enough for a drag, which the kernel has been told of. */
  readonly dragging: boolean;
}

/** The drag of a component: what the controller of the model passes on to it. */
export interface ComponentDrag {
  /** Takes a press of the left button on `hit`: a grab if it is a component that may move. */
  press(hit: PickHit | null, at: ScreenPoint): void;
  /** Follows the pointer; returns whether a drag has the pointer, so that nothing else follows it meanwhile. */
  move(at: ScreenPoint): boolean;
  /** Ends a drag, as one step, or forgets the press. */
  release(): void;
}

/**
 * The occurrence a press on `hit` grabs and the point grabbed: a placement whose component of the root is placed by
 * the user and not fixed (an instance of a pattern and a mirror image follow their seeds, a fixed component stays),
 * while the assembly is the model; none otherwise.
 *
 * # Preconditions
 * The viewer shows `shownAssembly` of the assembly the store holds.
 */
export function grabbedBy(
  app: App,
  hit: PickHit | null,
): { readonly path: readonly NameId[]; readonly grab: Vec3 } | null {
  const assembly = modelAssembly(app.store.getState().assembly);
  if (assembly === null || hit?.kind !== 'placement') {
    return null;
  }
  const occurrence = placedOccurrence(assembly, hit.placement);
  const member = occurrence === null ? null : occurrenceAt(assembly.view, [rootComponent(occurrence)]);
  if (occurrence === null || member === null || member.origin.type !== 'component' || member.fixed) {
    return null;
  }
  return { path: occurrence.path, grab: hit.local };
}

/**
 * The drag of the components of the assembly that is the model.
 *
 * # Preconditions
 * None.
 */
export function componentDrag(app: App, viewer: Viewer): ComponentDrag {
  let grab: Grab | null = null;
  return {
    press(hit, at) {
      const grabbed = grabbedBy(app, hit);
      grab = grabbed === null ? null : { ...grabbed, at, dragging: false };
    },
    move(at) {
      if (grab === null) {
        return false;
      }
      if (!grab.dragging && Math.hypot(at.x - grab.at.x, at.y - grab.at.y) < DRAG_THRESHOLD) {
        return false;
      }
      grab = { ...grab, dragging: true };
      const ray = viewer.rayAt(at);
      void app.actions.placeRequest(
        { type: 'drag', path: grab.path, grab: grab.grab, origin: ray.origin, direction: ray.direction },
        'drag',
      );
      return true;
    },
    release() {
      if (grab?.dragging === true) {
        void app.actions.assemblyRequest({ type: 'endDrag', quality: null });
      }
      grab = null;
    },
  };
}
