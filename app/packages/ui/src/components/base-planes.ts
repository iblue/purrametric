// Which base planes the 3D view shows: all of them where they are needed (the part has no body yet, the active field
// of a page takes a base plane, or the user asked to see them always), otherwise only the plane hovered (e.g. its row
// in the feature tree) and those the fields of the open page hold, so that the planes do not lie over the model.
import type { BasePlane } from '@purrametric/protocol';

/** What decides which base planes are shown. */
export interface BasePlaneVisibility {
  /** Whether the user asked to see the base planes always. */
  readonly always: boolean;
  /** Whether the part has a body. */
  readonly hasBody: boolean;
  /** Whether the active field of the open page takes a base plane. */
  readonly pickable: boolean;
  /** The plane hovered, or none. */
  readonly hovered: BasePlane | null;
  /** The planes the fields of the open page hold. */
  readonly held: readonly BasePlane[];
}

/**
 * The base planes among `planes` that the 3D view shows (see the module), in their order.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(planes · held).
 */
export function shownBasePlanes<P extends { readonly plane: BasePlane }>(
  planes: readonly P[],
  visibility: BasePlaneVisibility,
): readonly P[] {
  const { always, hasBody, pickable, hovered, held } = visibility;
  if (always || !hasBody || pickable) {
    return planes;
  }
  return planes.filter(({ plane }) => plane === hovered || held.includes(plane));
}
