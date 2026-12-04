// The flat of an open Surface Sketch as the view shows it unwrapped: the Faces of its main turn as faces of the model
// view, lying in the plane of the sketch, and the turns of the flat as motions of that plane.
import {
  type BodyView,
  type ComposedView,
  EMPTY_VIEW,
  type FaceMesh,
  type FrameView,
  type LaidFacesView,
  type LookView,
  type NameId,
  type Revived,
  type SketchView,
  type TurnView,
} from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { frameToWorld } from '@purrametric/viewer/api';

import type { Planar } from './planar';

/**
 * The view of the model while a Surface Sketch is open unwrapped: the Faces of `base` that `laid` lays into the flat,
 * at their places in the flat in the plane z = 0 of `frame`, facing along its z axis, in their looks; nothing else of
 * the model, which is hidden. A Face that `base` does not show (its body is hidden) is not shown either. The Faces keep
 * their names, bodies and features, so that they are emphasized and picked as the Faces they are; their edges are left
 * to the overlay of the sketch, which draws the boundary, the joins and the cuts.
 *
 * # Cost
 * O(corners + triangles) of the laid Faces: their points are carried into the world anew.
 */
export function flatView(base: ComposedView, laid: Revived<LaidFacesView>, frame: Revived<FrameView>): ComposedView {
  const faces = new Map<NameId, Revived<FaceMesh>>();
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  for (const face of laid.faces) {
    const shown = base.faces.get(face.face);
    if (!shown) {
      continue;
    }
    const corners = face.flat.length / 2;
    const positions = new Float32Array(3 * corners);
    for (let i = 0; i < corners; i += 1) {
      const point = frameToWorld(frame, [face.flat[2 * i] ?? 0, face.flat[2 * i + 1] ?? 0, 0]);
      positions.set(point, 3 * i);
      for (let axis = 0; axis < 3; axis += 1) {
        min[axis] = Math.min(min[axis] ?? Infinity, point[axis] ?? 0);
        max[axis] = Math.max(max[axis] ?? -Infinity, point[axis] ?? 0);
      }
    }
    faces.set(face.face, {
      face: face.face,
      body: shown.body,
      feature: shown.feature,
      planar: shown.planar,
      positions,
      // The flat is a plane: one normal at every corner and on every side.
      normals: repeated(frame.z, corners),
      sideNormals: repeated(frame.z, face.triangles.length / 3),
      triangles: face.triangles,
      edges: [],
      vertices: [],
    });
  }
  const bodies = base.bodies.flatMap((body): Revived<BodyView>[] => {
    const held = body.faces.filter((face) => faces.has(face));
    return held.length === 0 ? [] : [{ ...body, faces: held }];
  });
  const looks = new Map<NameId, Revived<LookView>>([...base.looks].filter(([face]) => faces.has(face)));
  const bounds =
    faces.size === 0
      ? null
      : {
          min: [min[0] ?? 0, min[1] ?? 0, min[2] ?? 0] as [number, number, number],
          max: [max[0] ?? 0, max[1] ?? 0, max[2] ?? 0] as [number, number, number],
        };
  return { ...EMPTY_VIEW, bodies, faces, looks, bounds };
}

/** `count` copies of the vector `v` one after the other. */
function repeated(v: readonly [number, number, number], count: number): Float32Array<ArrayBuffer> {
  const values = new Float32Array(3 * count);
  for (let i = 0; i < count; i += 1) {
    values.set(v, 3 * i);
  }
  return values;
}

/** The main turn of the flat, which every sketch has and a sketch in a plane has alone: it moves nothing. */
export const MAIN_TURN: Revived<TurnView> = { turn: 0, motion: [1, 0, 0, 0], label: null, clip: null };

/**
 * The turns of the flat of `sketch` that are shown, the main turn first; the main turn alone for a sketch in a plane.
 * Everything that finds objects on the screen lists them in this order, so that where a copy lies on an object, the
 * object is found as itself.
 *
 * # Cost
 * O(turns shown).
 */
export function turnsShown(sketch: Revived<SketchView>): readonly Revived<TurnView>[] {
  return (sketch.surface?.turns ?? [MAIN_TURN]).toSorted((a, b) => Number(b.turn === 0) - Number(a.turn === 0));
}

/**
 * The point `p` of the flat on the turn `turn`: moved by its motion Rᵏ, which carries the main turn onto it. The
 * kernel decided the motion; this applies it, as a projection applies the frame.
 */
export function onTurn(turn: Revived<TurnView>, p: SketchPosition): SketchPosition {
  const [c, s, x, y] = turn.motion;
  return [c * p[0] - s * p[1] + x, s * p[0] + c * p[1] + y, p[2]];
}

/** The point `p` of the turn `turn` moved back onto the main turn: by R⁻ᵏ, the inverse of `onTurn`. */
export function offTurn(turn: Revived<TurnView>, p: SketchPosition): SketchPosition {
  const [c, s, x, y] = turn.motion;
  const [dx, dy] = [p[0] - x, p[1] - y];
  return [c * dx + s * dy, -s * dx + c * dy, p[2]];
}

/** The direction `d` of the main turn as it runs on the turn `turn`: turned by the rotation of its motion. */
export function turnedDirection(turn: Revived<TurnView>, d: Planar): Planar {
  const [c, s] = turn.motion;
  return [c * d[0] - s * d[1], s * d[0] + c * d[1]];
}
