// The flat of an open Surface Sketch as the view shows it unwrapped: the Faces of its main turn as faces of the model
// view, lying in the plane of the sketch, and the turns of the flat as motions of that plane; and the Faces as the view
// shows them wrapped and on their way between.
import {
  type BodyView,
  type ComposedView,
  EMPTY_VIEW,
  type FaceMesh,
  type FrameView,
  type LaidFacesView,
  type LookView,
  type NameId,
  type RegionView,
  type Revived,
  type SketchView,
  type TurnView,
  type UnwrapStageView,
} from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import { frameToWorld } from '@purrametric/viewer/api';

import type { Unwrapped } from '../../ui-store';
import type { Planar } from './planar';

/**
 * The view of the model while a Surface Sketch is open unwrapped: the Faces of `base` that `laid` lays into the flat,
 * at their places in the flat in the plane z = 0 of `frame`, facing along its z axis, in their looks; nothing else of
 * the model, which is hidden. A Face that `base` does not show (its body is hidden) is not shown either. The Faces keep
 * their names, bodies and features, so that they are emphasized and picked as the Faces they are; their edges are left
 * to the overlay of the sketch, which draws the boundary, the joins, the ends of the main turn and the cut.
 *
 * # Cost
 * O(corners + triangles) of the laid Faces: their points are carried into the world anew.
 */
export function flatView(base: ComposedView, laid: Revived<LaidFacesView>, frame: Revived<FrameView>): ComposedView {
  return laidFacesView(base, laid, (face) => {
    const corners = face.flat.length / 2;
    const positions = new Float32Array(3 * corners);
    for (let i = 0; i < corners; i += 1) {
      positions.set(frameToWorld(frame, [face.flat[2 * i] ?? 0, face.flat[2 * i + 1] ?? 0, 0]), 3 * i);
    }
    // The flat is a plane: one normal at every corner and on every side, three sides per triangle.
    return { positions, normals: repeated(frame.z, corners), sideNormals: repeated(frame.z, face.triangles.length) };
  });
}

/**
 * The view of the model while the Faces of a Surface Sketch move between the model and the flat (Unwrap and Wrap): as
 * `flatView`, the Faces of `base` that `laid` lays into the flat and nothing else, but where the kernel puts them at
 * the stage `stage`, with its normals. A Face the stage does not give is not shown.
 *
 * # Cost
 * O(Faces): the buffers of the stage are shared.
 */
export function stagedView(
  base: ComposedView,
  laid: Revived<LaidFacesView>,
  stage: Revived<UnwrapStageView>,
): ComposedView {
  return laidFacesView(base, laid, (_, place) => stage.faces[place] ?? null);
}

/** The points and the normals of the triangles of a laid Face as a view shows them (see `FaceMesh`). */
interface LaidMesh {
  readonly positions: Float32Array<ArrayBuffer>;
  readonly normals: Float32Array<ArrayBuffer>;
  readonly sideNormals: Float32Array<ArrayBuffer>;
}

/**
 * The view of the Faces of `base` that `laid` lays into the flat, with their triangles at the points and normals that
 * `meshOf` gives the Face at its place among them (none: not shown), and nothing else of the model; a Face that `base`
 * does not show is not shown either. The Faces keep their names, bodies, features and looks; their edges are left to
 * the overlay of the sketch.
 *
 * # Cost
 * O(corners) for the bounds, and what `meshOf` costs.
 */
function laidFacesView(
  base: ComposedView,
  laid: Revived<LaidFacesView>,
  meshOf: (face: Revived<LaidFacesView>['faces'][number], place: number) => LaidMesh | null,
): ComposedView {
  const faces = new Map<NameId, Revived<FaceMesh>>();
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  laid.faces.forEach((face, place) => {
    const shown = base.faces.get(face.face);
    const mesh = shown && meshOf(face, place);
    if (!shown || !mesh) {
      return;
    }
    for (let i = 0; i + 2 < mesh.positions.length; i += 3) {
      for (let axis = 0; axis < 3; axis += 1) {
        const value = mesh.positions[i + axis] ?? 0;
        min[axis] = Math.min(min[axis] ?? Infinity, value);
        max[axis] = Math.max(max[axis] ?? -Infinity, value);
      }
    }
    faces.set(face.face, {
      face: face.face,
      body: shown.body,
      feature: shown.feature,
      planar: shown.planar,
      positions: mesh.positions,
      normals: mesh.normals,
      sideNormals: mesh.sideNormals,
      triangles: face.triangles,
      edges: [],
      vertices: [],
    });
  });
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

/**
 * The view of the model while a Surface Sketch is open wrapped: `base`, in which every Face that `laid` lays into the
 * flat has the laid mesh in place of its own triangles. The laid mesh is the mesh of the Face cut where the main turn
 * ends, at the points the Face has there, so the Face looks as it is; the triangle the pointer hits is then one of the
 * laid mesh, at whose corners the kernel gives the places in the flat, and what the sketch draws on the laid mesh lies
 * on the triangles shown. Each Face keeps its edges and its vertices: their points follow those of the laid mesh, at
 * indices past them. The rest of the model is shown as it is.
 *
 * # Cost
 * O(points + triangles) of the laid Faces, copied into new buffers; the other Faces are shared with `base`.
 */
export function wrappedView(base: ComposedView, laid: Revived<LaidFacesView>): ComposedView {
  const faces = new Map(base.faces);
  for (const face of laid.faces) {
    const shown = base.faces.get(face.face);
    if (!shown) {
      continue;
    }
    const corners = face.positions.length / 3;
    faces.set(face.face, {
      ...shown,
      positions: joined(face.positions, shown.positions),
      normals: joined(face.normals, shown.normals),
      sideNormals: face.sideNormals,
      triangles: face.triangles,
      edges: shown.edges.map((edge) => ({ ...edge, indices: edge.indices.map((index) => index + corners) })),
      vertices: shown.vertices.map(({ vertex, index }) => ({ vertex, index: index + corners })),
    });
  }
  return { ...base, faces };
}

/**
 * `view` with the regions of the open Surface Sketch `sketch` on its Faces, at the points that `positionsOf` gives the
 * corners of the Face at each place among `laid` (on the Faces wrapped, at a stage on the way): every corner of a
 * region at the sum of the points of the corners of its triangle of a laid Face, each times its weight (see
 * `LaidRegionView`), so that the regions lie on the triangles the view shows. A triangle on a Face that `view` does
 * not show, or that `positionsOf` gives no points, is left out. The regions come as a sketch of the view, which draws
 * them as it draws the regions of the sketches of the model, over the Faces and hidden by what lies in front.
 *
 * # Cost
 * O(corners + triangles) of the regions.
 */
export function withRegions(
  view: ComposedView,
  sketch: Revived<SketchView>,
  laid: Revived<LaidFacesView>,
  positionsOf: (place: number) => Float32Array | null,
): ComposedView {
  const regions = sketch.regions.flatMap((region): Revived<RegionView>[] => {
    const on = region.laid;
    if (!on) {
      return [];
    }
    const corners = on.weights.length / 3;
    const positions = new Float32Array(3 * corners);
    const shown = Array.from({ length: corners }, () => false);
    for (let c = 0; c < corners; c += 1) {
      const place = on.triangles[2 * c] ?? 0;
      const triangle = on.triangles[2 * c + 1] ?? 0;
      const face = laid.faces[place];
      const at = face && view.faces.has(face.face) ? positionsOf(place) : null;
      if (!face || !at) {
        continue;
      }
      shown[c] = true;
      for (let k = 0; k < 3; k += 1) {
        const corner = face.triangles[3 * triangle + k] ?? 0;
        const weight = on.weights[3 * c + k] ?? 0;
        for (let axis = 0; axis < 3; axis += 1) {
          positions[3 * c + axis] = (positions[3 * c + axis] ?? 0) + weight * (at[3 * corner + axis] ?? 0);
        }
      }
    }
    const kept: number[] = [];
    for (let i = 0; i + 2 < region.triangles.length; i += 3) {
      const triangle = [region.triangles[i] ?? 0, region.triangles[i + 1] ?? 0, region.triangles[i + 2] ?? 0];
      if (triangle.every((corner) => shown[corner])) {
        kept.push(...triangle);
      }
    }
    return [{ ...region, positions, triangles: new Uint32Array(kept) }];
  });
  if (regions.length === 0) {
    return view;
  }
  const display = {
    feature: sketch.feature,
    frame: sketch.frame,
    curves: [],
    regions,
    points: [],
    regionGaps: [],
    pieces: [],
  };
  return { ...view, sketches: [...view.sketches, display] };
}

/**
 * Where the view shows the Faces of an open Surface Sketch that is `unwrapped` (see `Unwrapped`): wrapped on the model,
 * in the flat, or at the stage the kernel gave last while they move; before the first stage, where they set out from.
 * The same stage is the same object, so that the view is made anew only when what it shows changes.
 */
export function facesOfSurfaceSketch(unwrapped: Unwrapped | null): 'wrapped' | 'flat' | Revived<UnwrapStageView> {
  if (unwrapped === null) {
    return 'wrapped';
  }
  const { shown } = unwrapped;
  if (shown.kind === 'flat') {
    return 'flat';
  }
  return shown.stage ?? (shown.toward === 'flat' ? 'wrapped' : 'flat');
}

/** The values of `a` followed by those of `b`. */
function joined(a: Float32Array, b: Float32Array): Float32Array<ArrayBuffer> {
  const values = new Float32Array(a.length + b.length);
  values.set(a);
  values.set(b, a.length);
  return values;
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

/**
 * Of the turns `turns`, the one on which the copy of the point `q` of the main turn lies nearest the place `place` of
 * the flat; the first of equal ones, and the main turn without turns. The pointer on the Faces goes to the turn nearest
 * where it was, and what it finds there is the copy nearest it.
 *
 * # Cost
 * O(turns).
 */
export function nearestTurn(
  turns: readonly Revived<TurnView>[],
  q: SketchPosition,
  place: SketchPosition,
): Revived<TurnView> {
  let best = MAIN_TURN;
  let distance = Infinity;
  for (const turn of turns) {
    const [x, y] = onTurn(turn, q);
    const d = (x - place[0]) ** 2 + (y - place[1]) ** 2;
    if (d < distance) {
      best = turn;
      distance = d;
    }
  }
  return best;
}

/** The direction `d` of the main turn as it runs on the turn `turn`: turned by the rotation of its motion. */
export function turnedDirection(turn: Revived<TurnView>, d: Planar): Planar {
  const [c, s] = turn.motion;
  return [c * d[0] - s * d[1], s * d[0] + c * d[1]];
}
