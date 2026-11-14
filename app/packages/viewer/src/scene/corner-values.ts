// The values of a face analysis per point of the faces' meshes (the principal curvatures), laid out per corner record
// of a view, as the corner records repeat a point once per triangle that has it.
import type { NameId } from '@purrametric/protocol';

import { element } from '../bug';
import type { ViewGeometry } from './view-geometry';

/** Values per point of a face's mesh: the principal curvatures k1 and k2. */
export const POINT_VALUES = 2;

/** Floats per corner: the values of its point and 1 where the face has values (0 and 0 otherwise). */
export const CORNER_VALUES = POINT_VALUES + 1;

/**
 * The values of every corner record of a view's faces, in the order of the corner records (see `assembleViewGeometry`):
 * the values of the corner's point and 1, or zeros for a face without values or with values that do not match its mesh
 * (two per point).
 *
 * # Cost
 * O(c) for c corners: one allocation of 12 bytes per corner.
 */
export function expandCornerValues(
  geometry: ViewGeometry,
  values: ReadonlyMap<NameId, Float32Array>,
): Float32Array<ArrayBuffer> {
  const out = new Float32Array(geometry.cornerCount * CORNER_VALUES);
  let corner = 0;
  for (const face of geometry.faces) {
    const points = face.positions.length / 3;
    const own = values.get(face.name);
    const matching = own !== undefined && own.length === points * POINT_VALUES ? own : null;
    for (let i = 0; i < face.triangles.length; i++) {
      if (matching !== null) {
        const point = element(face.triangles, i);
        out[corner * CORNER_VALUES] = element(matching, point * POINT_VALUES);
        out[corner * CORNER_VALUES + 1] = element(matching, point * POINT_VALUES + 1);
        out[corner * CORNER_VALUES + 2] = 1;
      }
      corner++;
    }
  }
  return out;
}
