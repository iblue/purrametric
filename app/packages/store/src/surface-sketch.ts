// The Faces of an open Surface Sketch laid into its flat, as the store keeps them: the kernel sends them once, with the
// reply that opens the sketch, because they do not change while it is open.
import type { FrameView, LaidFaceView, LaidFacesView, Revived, SketchView } from '@purrametric/protocol';

/** The flat of an open Surface Sketch: its Faces laid into it, and the frame in whose plane z = 0 the flat lies. */
export interface OpenFlat {
  readonly laid: Revived<LaidFacesView>;
  /** The frame of the sketch, which does not change while it is open. */
  readonly frame: Revived<FrameView>;
}

/**
 * The flat of the reply `sketch` that opened a sketch, the arrays of its laid Faces copied, so that they hold nothing
 * of the envelope they came in, which is freed once the next reply replaces the sketch; none for a sketch that does
 * not lie on Faces.
 *
 * # Cost
 * O(size of the laid Faces) for the copies.
 */
export function keptFlat(sketch: Revived<SketchView>): OpenFlat | null {
  const laid = sketch.surface?.laid;
  if (!laid) {
    return null;
  }
  return { laid: copied(laid), frame: sketch.frame };
}

/** The laid Faces `laid` with copies of their arrays. */
function copied(laid: Revived<LaidFacesView>): Revived<LaidFacesView> {
  return {
    faces: laid.faces.map((face): Revived<LaidFaceView> => ({
      face: face.face,
      flat: face.flat.slice(),
      positions: face.positions.slice(),
      normals: face.normals.slice(),
      sideNormals: face.sideNormals.slice(),
      triangles: face.triangles.slice(),
      outline: face.outline.map((chain) => chain.slice()),
      changes: face.changes.slice(),
    })),
    joins: laid.joins.map((join) => join.slice()),
    ends: laid.ends.map((end) => end.slice()),
  };
}
