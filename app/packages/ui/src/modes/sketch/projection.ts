// How the painters put the open sketch on the screen. In its plane (a sketch in a plane, a 3D sketch, a Surface Sketch
// unwrapped) a point of the sketch goes where the frame puts it, and every turn of the flat shows a copy of the sketch.
// A Surface Sketch wrapped lies on its Faces: a point goes where the laid mesh has it on the Faces (see `Wrapping`), a
// straight piece runs through every triangle it crosses, and what the Faces hide is not drawn. All copies of an object
// lie alike on the Faces there; each point of it is listed as the copy whose place in the flat lies nearest the
// pointer's, so that what the pointer finds is the copy on the turn it went to. While the Faces move between the model
// and the flat (Unwrap and Wrap), each turn lies where the stage puts it, and every object is drawn as itself, on the
// turn it lies on.
import type { Revived, TurnView } from '@purrametric/protocol';
import type { SketchPosition } from '@purrametric/store';
import type { ScreenPoint, Vec3 } from '@purrametric/viewer/api';

import { nearestTurn, offTurn, onTurn } from './flat';
import { RUN_GAP, type WrappedPoint, type Wrapping } from './wrap';

/** Where a painter draws: a point of the sketch, and a path that runs straight in the sketch between its points. */
export interface SketchDrawing {
  /** A point of the sketch on the screen; none where it is not drawn (behind the camera, off the Faces, hidden). */
  point(position: SketchPosition): ScreenPoint | null;
  /**
   * A path through points of the sketch, straight between them in the sketch, on the screen: in a plane the points
   * themselves, on the Faces also every point where it crosses a side of the mesh; none where the path breaks.
   */
  path(positions: readonly SketchPosition[]): readonly (ScreenPoint | null)[];
}

/** One copy of polylines of the sketch as it is drawn and listed for the pointer. */
export interface DrawnCopy {
  /** The turn of the copy: 0 for the object itself, k for its copy k turns on (see `ScreenCurve.turn`). */
  readonly turn: number;
  /** Its points on the screen; none where it breaks. */
  readonly screen: readonly (ScreenPoint | null)[];
  /** Its points in the sketch, of the copy, one per entry of `screen`; none at a break or where not known. */
  readonly positions: readonly (SketchPosition | null)[];
  /** The polygon on the screen it is drawn and found within; none where it is drawn whole. */
  readonly clip: readonly ScreenPoint[] | null;
}

/** One copy of a point of the sketch as it is drawn and listed for the pointer. */
export interface DrawnPoint {
  /** The turn of the copy, as for `DrawnCopy`. */
  readonly turn: number;
  /** Where it is drawn; none where it is not. */
  readonly screen: ScreenPoint | null;
  /** Where the copy lies in the sketch. */
  readonly position: SketchPosition;
  /** The polygon on the screen it is found within; none where it is found everywhere. */
  readonly clip: readonly ScreenPoint[] | null;
}

/** How the painter puts the open sketch on the screen. */
export interface SketchProjection extends SketchDrawing {
  /**
   * Whether the sketch is drawn in its plane, which then shows what lies in the plane with it: the grid, the regions,
   * and for a Surface Sketch the turns of its flat with their Faces. Wrapped, the model shows the Faces.
   */
  readonly inPlane: boolean;
  /** The copies of polylines of the sketch (one object, e.g. the contours of a text) as drawn and listed. */
  copies(polylines: readonly (readonly SketchPosition[])[]): readonly DrawnCopy[];
  /** The copies of a point of the sketch as drawn and listed. */
  pointCopies(position: SketchPosition): readonly DrawnPoint[];
  /**
   * Where a point the kernel offers on the turn `turn` at `seen` (see `SnapPointView`) is found by the pointer; none
   * where it is not.
   */
  offered(seen: SketchPosition, turn: number): ScreenPoint | null;
}

/** Puts a point of the sketch on the screen by the frame of the sketch. */
export type Project = (position: SketchPosition) => ScreenPoint | null;

/**
 * The sketch in its plane, put on the screen by `project`, with a copy on each turn of `turns` (the main turn first,
 * see `turnsShown`) drawn within the turn's clip.
 *
 * # Cost
 * O(turns) projections for the clips; then O(points · turns) per copy asked for.
 */
export function planeProjection(project: Project, turns: readonly Revived<TurnView>[]): SketchProjection {
  const clips = new Map(turns.map((turn) => [turn.turn, clipOnScreen(turn, project)]));
  return {
    inPlane: true,
    point: project,
    path: (positions) => positions.map(project),
    copies: (polylines) =>
      turns.map((turn) => {
        const screen: (ScreenPoint | null)[] = [];
        const positions: (SketchPosition | null)[] = [];
        for (const polyline of polylines) {
          if (screen.length > 0) {
            screen.push(null);
            positions.push(null);
          }
          for (const position of polyline) {
            const copy = onTurn(turn, position);
            screen.push(project(copy));
            positions.push(copy);
          }
        }
        return { turn: turn.turn, screen, positions, clip: clips.get(turn.turn) ?? null };
      }),
    pointCopies: (position) =>
      turns.map((turn) => {
        const copy = onTurn(turn, position);
        return { turn: turn.turn, screen: project(copy), position: copy, clip: clips.get(turn.turn) ?? null };
      }),
    offered: (seen, turn) => {
      const screen = project(seen);
      const clip = clips.get(turn);
      return screen && clip !== undefined && (clip === null || insidePolygon(clip, screen)) ? screen : null;
    },
  };
}

/** What the view does with points on the Faces: where it shows them, and whether faces hide them. */
export interface FacesOnScreen {
  /** A point in world coordinates on the screen; none behind the camera. */
  project(point: Vec3): ScreenPoint | null;
  /** Whether faces of the view lie in front of a point in world coordinates. */
  occluded(point: Vec3): boolean;
}

/**
 * A Surface Sketch wrapped on its Faces `wrapping`, with the turns `turns` shown (the main turn first) and the pointer
 * at `place` in the flat, whose nearest copy every point is listed as; `screen` shows the Faces. Without a place (while
 * the Faces move, see `Wrapping.staged`) every object is drawn and listed as itself, on the turn it lies on.
 *
 * # Cost
 * Per point asked for: O(turns) lookups in the grid of the laid mesh, an occlusion test and a projection; per straight
 * piece of a path: O(turns · cells and triangles it crosses).
 */
export function wrappedProjection(
  wrapping: Wrapping,
  turns: readonly Revived<TurnView>[],
  place: SketchPosition | null,
  screen: FacesOnScreen,
): SketchProjection {
  const clips = new Map(turns.map((turn) => [turn.turn, turn.clip?.map(([x, y]) => ({ x, y })) ?? null]));
  /** Whether the point `x` of the flat lies in the part of the flat the turn `turn` is drawn in. */
  const within = (turn: Revived<TurnView>, x: SketchPosition) => {
    const clip = clips.get(turn.turn) ?? null;
    return clip === null || insidePolygon(clip, { x: x[0], y: x[1] });
  };
  /** The turn the point `x` of the flat lies on, its place on the main turn and on the Faces; none off the Faces. */
  const holding = (x: SketchPosition) => {
    for (const turn of turns) {
      if (!within(turn, x)) {
        continue;
      }
      const q = offTurn(turn, x);
      const point = wrapping.onFaces([q[0], q[1]], turn.turn);
      if (point !== null) {
        return { turn, q, point };
      }
    }
    return null;
  };
  /**
   * The turn on which the copy of the point `q` of the main turn is listed, `turn` being the turn it lies on: that
   * nearest the pointer, or its own without a place of the pointer.
   */
  const nearest = (q: SketchPosition, turn: Revived<TurnView>) =>
    place === null ? turn : nearestTurn(turns, q, place);
  const shown = (point: Vec3) => (screen.occluded(point) ? null : screen.project(point));
  /**
   * The straight piece from `a` to `b` of the flat on the Faces: its runs on every turn it crosses, each point with
   * the turn it lies on, in order along the piece; a run ends where the piece leaves the Faces.
   */
  const piece = (a: SketchPosition, b: SketchPosition) => {
    const runs: { readonly turn: Revived<TurnView>; readonly points: WrappedPoint[] }[] = [];
    for (const turn of turns) {
      for (const run of wrapping.runs(xy(offTurn(turn, a)), xy(offTurn(turn, b)), turn.turn)) {
        let kept: WrappedPoint[] = [];
        for (const point of run) {
          if (within(turn, lerp(a, b, point.t))) {
            kept.push(point);
          } else if (kept.length > 0) {
            runs.push({ turn, points: kept });
            kept = [];
          }
        }
        if (kept.length > 0) {
          runs.push({ turn, points: kept });
        }
      }
    }
    return runs.toSorted((r, s) => (r.points[0]?.t ?? 0) - (s.points[0]?.t ?? 0));
  };
  /**
   * Walks a path of the flat on the Faces: `visit` gets every point with the turn it lies on, and `broken` every break,
   * where the path leaves the Faces.
   */
  const walk = (
    positions: readonly SketchPosition[],
    visit: (x: SketchPosition, turn: Revived<TurnView>, point: Vec3) => void,
    broken: () => void,
  ) => {
    let end: { readonly segment: number; readonly t: number } | null = null;
    const step = (segment: number, a: SketchPosition, b: SketchPosition) => {
      for (const whole of piece(a, b)) {
        // Runs on two turns meet at the cut of the main turn, where each reaches a little past the other (see
        // `RUN_GAP`): the points up to where the last run ended are left to it, so that the path goes on along the
        // piece and each point lies on one turn.
        const from = end?.segment === segment ? end.t : -Infinity;
        const run = { turn: whole.turn, points: whole.points.filter((point) => point.t > from) };
        const start = whole.points[0];
        if (start === undefined || run.points.length === 0) {
          continue;
        }
        // The run goes on from the last point unless the path left the Faces in between: within the piece, or between
        // the end of the piece before and the start of this one.
        const joined =
          end !== null &&
          (end.segment === segment
            ? start.t - end.t <= RUN_GAP
            : end.segment === segment - 1 && end.t >= 1 - RUN_GAP && start.t <= RUN_GAP);
        if (end !== null && !joined) {
          broken();
        }
        for (const point of run.points) {
          visit(lerp(a, b, point.t), run.turn, point.point);
        }
        const last = run.points.at(-1);
        end = last === undefined ? end : { segment, t: last.t };
      }
    };
    if (positions.length === 1) {
      const [only] = positions;
      if (only !== undefined) {
        step(0, only, only);
      }
      return;
    }
    for (let i = 1; i < positions.length; i += 1) {
      const [a, b] = [positions[i - 1], positions[i]];
      if (a !== undefined && b !== undefined) {
        step(i, a, b);
      }
    }
  };
  return {
    inPlane: false,
    point: (position) => {
      const held = holding(position);
      return held === null ? null : shown(held.point);
    },
    path: (positions) => {
      const drawn: (ScreenPoint | null)[] = [];
      walk(
        positions,
        (_, __, point) => drawn.push(shown(point)),
        () => drawn.push(null),
      );
      return drawn;
    },
    copies: (polylines) => {
      const copies: DrawnCopy[] = [];
      let current: { turn: number; screen: (ScreenPoint | null)[]; positions: (SketchPosition | null)[] } | null = null;
      const close = () => {
        if (current !== null && current.screen.some((at) => at !== null)) {
          copies.push({ ...current, clip: null });
        }
        current = null;
      };
      for (const polyline of polylines) {
        close();
        walk(
          polyline,
          (x, turn, point) => {
            const q = offTurn(turn, x);
            const to = nearest(q, turn);
            const copy = to.turn - turn.turn;
            const at = shown(point);
            if (current !== null && current.turn !== copy) {
              // The copy changes half a turn from the pointer: the old one runs on to the point, which it does not
              // list, so that the curve is drawn whole.
              current.screen.push(at);
              current.positions.push(null);
              close();
            }
            current ??= { turn: copy, screen: [], positions: [] };
            current.screen.push(at);
            current.positions.push(at === null ? null : onTurn(to, q));
          },
          () => {
            current?.screen.push(null);
            current?.positions.push(null);
          },
        );
      }
      close();
      return copies;
    },
    pointCopies: (position) => {
      const held = holding(position);
      if (held === null) {
        return [];
      }
      const to = nearest(held.q, held.turn);
      return [{ turn: to.turn - held.turn.turn, screen: shown(held.point), position: onTurn(to, held.q), clip: null }];
    },
    offered: (seen) => {
      const held = holding(seen);
      // Of the copies the kernel offers, the one nearest the pointer, which lies on the turn nearest it.
      return held !== null && nearest(held.q, held.turn).turn === held.turn.turn ? shown(held.point) : null;
    },
  };
}

/** The clip of a turn of the flat on the screen; none where the turn is shown in the whole plane or the clip is not seen. */
export function clipOnScreen(turn: Revived<TurnView>, project: Project): readonly ScreenPoint[] | null {
  if (!turn.clip) {
    return null;
  }
  const corners = turn.clip.map(([x, y]) => project([x, y, 0]));
  return corners.every((corner): corner is ScreenPoint => corner !== null) ? corners : null;
}

/**
 * Whether the point `at` lies inside the polygon `polygon`, by the crossings of a ray to +x: on the screen, or in the
 * flat with its coordinates as x and y.
 */
export function insidePolygon(polygon: readonly ScreenPoint[], at: ScreenPoint): boolean {
  let inside = false;
  for (let i = 0, j = polygon.length - 1; i < polygon.length; j = i, i += 1) {
    const a = polygon[i];
    const b = polygon[j];
    if (a && b && a.y > at.y !== b.y > at.y && at.x < a.x + ((at.y - a.y) / (b.y - a.y)) * (b.x - a.x)) {
      inside = !inside;
    }
  }
  return inside;
}

/** The point a share `t` of the way from `a` to `b`. */
function lerp(a: SketchPosition, b: SketchPosition, t: number): SketchPosition {
  return [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])];
}

/** The x and y of a point of the flat. */
function xy(p: SketchPosition): readonly [number, number] {
  return [p[0], p[1]];
}
