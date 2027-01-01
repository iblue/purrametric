// Which meshes the 3D view shows while a map of the kernel (curvatures, normals) colours them, and which of its values
// belong to them. The values of a map lie on the triangles of the meshes the kernel held when it answered: drawn on
// others they would be wrong, and without values a face has no colour. So after a zoom, which brings the same faces in
// finer meshes, the view keeps the meshes the shown map is of until the map of the finer ones is there, and takes both in
// one step.
import type { ComposedView, ModelViews, NameId } from '@purrametric/protocol';
import type { EvaluationKind, ShownAnswer } from '@purrametric/store';
import type { FaceValues } from '@purrametric/viewer/api';

/** The kinds of evaluations that are maps over the meshes of a view. */
export type MapKind = Extract<EvaluationKind, 'curvatureMap' | 'normalMap' | 'optimizationMap'>;

/** The last answer of either map. */
export type ShownMap = { readonly [K in MapKind]: ShownAnswer<K> }[MapKind];

/** The mesh of a face in a composed view. */
type Mesh = ComposedView['faces'] extends ReadonlyMap<NameId, infer M> ? M : never;

/**
 * The views to show while the map `shown` colours the faces: those the map is of where the current ones hold the same
 * objects in the same shape, only in other meshes; the current ones else, as after a change of the model.
 *
 * # Preconditions
 * `shape` is the number of the shape of `current` (`AppState.viewsShape`).
 */
export function viewsOfMap(current: ModelViews, shape: number, shown: ShownMap | null): ModelViews {
  return shown !== null && shown.viewsShape === shape ? shown.views : current;
}

/** Whether two lists hold the same numbers. */
function sameNumbers(a: ArrayLike<number>, b: ArrayLike<number>): boolean {
  if (a.length !== b.length) {
    return false;
  }
  for (let i = 0; i < a.length; i++) {
    if (a[i] !== b[i]) {
      return false;
    }
  }
  return true;
}

/** Whether two meshes have the same triangles at the same points. */
function sameTriangles(a: Mesh, b: Mesh): boolean {
  return a === b || (sameNumbers(a.triangles, b.triangles) && sameNumbers(a.positions, b.positions));
}

/**
 * The values of a map by face, of the faces that `view` shows in the meshes the map is of (`mapped`): a face that changed
 * since has none.
 *
 * # Cost
 * O(faces of the map), and O(points and triangles) for a face whose mesh came again.
 */
export function valuesOnMeshes(
  faces: readonly (FaceValues & { readonly face: NameId })[],
  mapped: ComposedView,
  view: ComposedView,
): ReadonlyMap<NameId, FaceValues> {
  const values = new Map<NameId, FaceValues>();
  for (const own of faces) {
    const before = mapped.faces.get(own.face);
    const now = view.faces.get(own.face);
    if (before !== undefined && now !== undefined && sameTriangles(before, now)) {
      values.set(own.face, own);
    }
  }
  return values;
}
