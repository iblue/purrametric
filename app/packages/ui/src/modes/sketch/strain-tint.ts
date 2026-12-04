// The strain tint of an open Surface Sketch: what the kernel reports of how much the flat changes the Faces, as the
// analysis the viewer colours the laid Faces with, and when the tint is offered and shown.
import type { LaidFacesView, Revived, SurfaceSketchView } from '@purrametric/protocol';
import type { StrainAnalysis, StrainQuantity } from '@purrametric/viewer/api';

import type { Unwrapped } from '../../ui-store';

/**
 * The largest change of `quantity` the flat of `surface` makes, which the tint shows fully: the largest relative change
 * of a length, or the largest change of an angle in radians; none where the flat does not change the quantity (every
 * Face unrolled, or the change is nothing), so that there is nothing to show.
 *
 * # Preconditions
 * None.
 */
export function largestChange(surface: Revived<SurfaceSketchView>, quantity: StrainQuantity): number | null {
  const largest = quantity === 'length' ? surface.largestStrain : surface.largestAngleChange;
  return largest !== null && largest > 0 ? largest : null;
}

/**
 * Whether the flat of `surface` changes what a strain tint shows, so that the tint is offered: it changes lengths, i.e.
 * not every Face is unrolled. Without a Surface Sketch the tint is not offered.
 *
 * # Preconditions
 * None.
 */
export function flatChangesSomething(surface: Revived<SurfaceSketchView> | null | undefined): boolean {
  return surface != null && surface.largestStrain !== null;
}

/**
 * The strain tint the viewer shows: the Faces of `laid` coloured by the changes the kernel gave at their corners, scaled
 * to the largest change of the quantity the user chose `strain` (see `Unwrapped`) while the Faces are at rest in the
 * flat; none otherwise (not chosen, not at rest in the flat, or nothing changes). The arrays of the changes are shared
 * with `laid`, so that the same flat gives the same values and the viewer uploads them once.
 *
 * # Preconditions
 * None.
 *
 * # Cost
 * O(Faces).
 */
export function strainAnalysis(
  unwrapped: Unwrapped | null,
  surface: Revived<SurfaceSketchView> | null | undefined,
  laid: Revived<LaidFacesView> | null | undefined,
): StrainAnalysis | null {
  if (unwrapped?.shown.kind !== 'flat' || unwrapped.strain === null || !surface || !laid) {
    return null;
  }
  const largest = largestChange(surface, unwrapped.strain);
  if (largest === null) {
    return null;
  }
  return {
    kind: 'strain',
    quantity: unwrapped.strain,
    largest,
    values: new Map(laid.faces.map((face) => [face.face, face.changes])),
  };
}
