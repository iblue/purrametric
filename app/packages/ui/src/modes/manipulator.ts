// The manipulator of the 3D view, as screen work: its handles (three arrows, three squares, three arcs, three boxes and
// the centre box) at a pivot, where they lie on the screen for the frame of the space, which handle is under the
// pointer, and the amount a drag of a handle stands for. The amount is computed from screen positions alone (the travel
// along the projected axis, in the projected plane, around the projected centre, the ratio of distances from the
// projected centre); the kernel applies the motion, the UI never moves a vertex or a component. The selection of a cage
// and the picked control points of a net have every handle (see `offeredHandles`); the assembly uses those of a rigid
// motion (arrows, squares, arcs). How a drag of a handle is read as a motion is in `draggedMotion`.
import type { ScreenPoint } from '@purrametric/viewer/api';

/** A point or a direction in world coordinates, in millimetres. */
export type Vec = readonly [number, number, number];

/**
 * The frame of a space: the pivot and the three unit axes of the space in world coordinates, right-handed; at right
 * angles, but for the two along the rows of a net, which run as the rows do.
 */
export interface ManipulatorFrame {
  readonly origin: Vec;
  readonly axes: readonly [Vec, Vec, Vec];
}

/** The index of an axis of a frame. */
export type AxisIndex = 0 | 1 | 2;

/** The axes of a frame in order. */
export const AXIS_INDICES: readonly AxisIndex[] = [0, 1, 2];

/** The handles of the manipulator. */
export type Handle =
  /** An arrow: moves along an axis. */
  | { readonly kind: 'move'; readonly axis: AxisIndex }
  /** A square: moves in the plane of two axes. */
  | { readonly kind: 'plane'; readonly axes: readonly [AxisIndex, AxisIndex] }
  /** An arc: turns about an axis. */
  | { readonly kind: 'turn'; readonly axis: AxisIndex }
  /** A box on an axis: scales along it. */
  | { readonly kind: 'scale'; readonly axis: AxisIndex }
  /** The box at the centre: scales along every axis alike. */
  | { readonly kind: 'scaleAll' };

/** The length of an arrow on the screen, in CSS pixels: long enough to grab, short against the model. */
export const HANDLE_LENGTH_PX = 90;

/** The distance of a scaling box from the centre, as a share of the length of an arrow: between the squares and the arcs. */
export const SCALE_BOX_AT = 0.62;

/** The corner of a plane square nearest the centre and the one farthest from it, as shares of the length of an arrow. */
export const SQUARE_FROM = 0.22;
export const SQUARE_TO = 0.42;

/** The radius of an arc, as a share of the length of an arrow: beyond the squares and the scaling boxes, inside the tips. */
export const ARC_RADIUS = 0.82;

/** The half width of a scaling box and of the centre box, in CSS pixels. */
export const BOX_HALF_PX = 5;

/**
 * How far from the centre the centre box stands where it is moved aside, in CSS pixels: as far as the outer corners of the
 * squares, so that it is clear of what lies at the centre and near enough to belong to the handle.
 */
export const ASIDE_PX = SQUARE_TO * HANDLE_LENGTH_PX;

/** How far from a line or an arc the pointer still takes it, in CSS pixels. */
export const HIT_PX = 7;

/**
 * Below this length on the screen an axis of the handle counts as seen end on, in CSS pixels: a pixel of the pointer
 * would move the selection by more than a handle's length, so its handles do not take the pointer. A seventh of the
 * length of an arrow.
 */
export const MIN_AXIS_PX = 13;

/** The segments an arc is drawn and hit in: a quarter circle in as many steps. */
export const ARC_STEPS = 16;

/**
 * The smallest factor of a drag that scales, but for one along an axis that may flatten: below a hundredth the selection
 * would collapse into its centre, which no scaling is for.
 */
export const MIN_SCALE = 0.01;

/**
 * Below this length of a distance on the screen, in CSS pixels, a drag that scales gives no factor: the pointer was
 * grabbed at the centre, where the ratio of distances is no measure.
 */
export const MIN_GRAB_PX = 4;

/**
 * The angle between two directions of a plane seen on the screen below which the plane counts as seen edge on, in
 * degrees: a drag in it would move the selection by more than a handle's length per pixel.
 */
export const MIN_EDGE_ON_DEGREES = 10;

/** What the manipulator needs of the 3D view: where a point of the world is seen. */
export type Projection = (point: Vec) => ScreenPoint | null;

/** The point at `at` along axis `axis` of the frame from its origin, `length` mm out. */
function along(frame: ManipulatorFrame, axis: AxisIndex, length: number): Vec {
  const direction = frame.axes[axis];
  return [
    frame.origin[0] + direction[0] * length,
    frame.origin[1] + direction[1] * length,
    frame.origin[2] + direction[2] * length,
  ];
}

/** The point with the coordinates `(a, b)` mm along two axes of the frame. */
function inPlane(frame: ManipulatorFrame, axes: readonly [AxisIndex, AxisIndex], a: number, b: number): Vec {
  const [u, v] = [frame.axes[axes[0]], frame.axes[axes[1]]];
  return [
    frame.origin[0] + u[0] * a + v[0] * b,
    frame.origin[1] + u[1] * a + v[1] * b,
    frame.origin[2] + u[2] * a + v[2] * b,
  ];
}

/** The two axes other than each axis, in cyclic order. */
const OTHER_AXES: Readonly<Record<AxisIndex, readonly [AxisIndex, AxisIndex]>> = {
  0: [1, 2],
  1: [2, 0],
  2: [0, 1],
};

/** The two axes other than `axis`, in cyclic order. */
export function otherAxes(axis: AxisIndex): readonly [AxisIndex, AxisIndex] {
  return OTHER_AXES[axis];
}

/** The axis that is neither of two axes. */
export function remainingAxis(axes: readonly [AxisIndex, AxisIndex]): AxisIndex {
  return AXIS_INDICES.find((axis) => axis !== axes[0] && axis !== axes[1]) ?? 0;
}

/** The points of a list if every one is seen, else none: a handle partly behind the camera is not drawn. */
function allSeen(points: readonly (ScreenPoint | null)[]): ScreenPoint[] | null {
  const seen: ScreenPoint[] = [];
  for (const point of points) {
    if (point === null) {
      return null;
    }
    seen.push(point);
  }
  return seen;
}

/**
 * The handles in the order they are tried when two lie at the same distance from the pointer: the centre box, the
 * scaling boxes, the squares, the arrows, the arcs. The pointer takes the handle nearest to it; this order only decides
 * a tie.
 */
export function handles(): readonly Handle[] {
  return [
    { kind: 'scaleAll' },
    ...AXIS_INDICES.map((axis): Handle => ({ kind: 'scale', axis })),
    ...AXIS_INDICES.map((axis): Handle => ({ kind: 'plane', axes: otherAxes(axis) })),
    ...AXIS_INDICES.map((axis): Handle => ({ kind: 'move', axis })),
    ...AXIS_INDICES.map((axis): Handle => ({ kind: 'turn', axis })),
  ];
}

/** The size of one CSS pixel in world units that places the handles: they are `HANDLE_LENGTH_PX` pixels long. */
export function handleLength(pixel: number): number {
  return HANDLE_LENGTH_PX * pixel;
}

/** The screen positions of a handle, as polylines to draw, or none where the handle is not seen (behind the camera). */
export interface ShownHandle {
  readonly handle: Handle;
  /** The path of the handle on the screen: a segment for an arrow, the corners for a square, a polyline for an arc. */
  readonly path: readonly ScreenPoint[];
  /** For an arrow, a scaling box and the centre box: the position of the box or the tip. */
  readonly at: ScreenPoint | null;
}

/**
 * Where the handles lie on the screen for a frame, `pixel` the size of a CSS pixel in world units. A handle of an axis
 * seen nearly end on (shorter than `MIN_AXIS_PX`) or of a plane seen nearly edge on is left out.
 *
 * # Cost
 * O(handles · `ARC_STEPS`) projections.
 */
export function shownHandles(project: Projection, frame: ManipulatorFrame, pixel: number): readonly ShownHandle[] {
  const size = handleLength(pixel);
  const origin = project(frame.origin);
  if (origin === null) {
    return [];
  }
  const lengths = AXIS_INDICES.map((axis) => {
    const tip = project(along(frame, axis, size));
    return tip === null ? 0 : Math.hypot(tip.x - origin.x, tip.y - origin.y);
  });
  const seen = (axis: AxisIndex) => (lengths[axis] ?? 0) >= MIN_AXIS_PX;
  const shown: ShownHandle[] = [];
  for (const handle of handles()) {
    switch (handle.kind) {
      case 'scaleAll':
        shown.push({ handle, path: [origin], at: origin });
        break;
      case 'scale': {
        const at = project(along(frame, handle.axis, size * SCALE_BOX_AT));
        if (seen(handle.axis) && at !== null) {
          shown.push({ handle, path: [at], at });
        }
        break;
      }
      case 'move': {
        const tip = project(along(frame, handle.axis, size));
        if (seen(handle.axis) && tip !== null) {
          shown.push({ handle, path: [origin, tip], at: tip });
        }
        break;
      }
      case 'plane': {
        const corners = [
          [SQUARE_FROM, SQUARE_FROM],
          [SQUARE_TO, SQUARE_FROM],
          [SQUARE_TO, SQUARE_TO],
          [SQUARE_FROM, SQUARE_TO],
        ].map(([a, b]) => project(inPlane(frame, handle.axes, (a ?? 0) * size, (b ?? 0) * size)));
        const path = allSeen(corners);
        if (seen(handle.axes[0]) && seen(handle.axes[1]) && path !== null) {
          shown.push({ handle, path, at: null });
        }
        break;
      }
      case 'turn': {
        const [u, v] = otherAxes(handle.axis);
        const points: (ScreenPoint | null)[] = [];
        for (let i = 0; i <= ARC_STEPS; i++) {
          const turn = ((Math.PI / 2) * i) / ARC_STEPS;
          points.push(
            project(inPlane(frame, [u, v], Math.cos(turn) * ARC_RADIUS * size, Math.sin(turn) * ARC_RADIUS * size)),
          );
        }
        const path = allSeen(points);
        if (seen(u) && seen(v) && path !== null) {
          shown.push({ handle, path, at: null });
        }
        break;
      }
    }
  }
  return shown;
}

/**
 * The handles with the centre box moved aside, away from the arrows: for a manipulator on something that is dragged itself
 * at the centre, which the box would cover. It stands opposite to the mean direction of the arrows shown, below the centre
 * where they have none.
 *
 * # Preconditions
 * `shown` are the handles of one frame.
 */
export function centreBoxAside(shown: readonly ShownHandle[]): readonly ShownHandle[] {
  let [x, y] = [0, 0];
  for (const { handle, path } of shown) {
    const [from, tip] = path;
    if (handle.kind === 'move' && from !== undefined && tip !== undefined) {
      x -= tip.x - from.x;
      y -= tip.y - from.y;
    }
  }
  const length = Math.hypot(x, y);
  const [dx, dy] = length === 0 ? [0, ASIDE_PX] : [(x / length) * ASIDE_PX, (y / length) * ASIDE_PX];
  return shown.map((entry) => {
    if (entry.handle.kind !== 'scaleAll' || entry.at === null) {
      return entry;
    }
    const at = { x: entry.at.x + dx, y: entry.at.y + dy };
    return { handle: entry.handle, path: [at], at };
  });
}

/**
 * The handles that shift: the arrows and the squares.
 *
 * # Preconditions
 * None.
 */
export function shifting(shown: readonly ShownHandle[]): readonly ShownHandle[] {
  return shown.filter(({ handle }) => handle.kind === 'move' || handle.kind === 'plane');
}

/**
 * The handles for a frame that stands on what is itself dragged at the centre: all of them, the box that scales along
 * every axis beside the centre; or, where nothing would turn or be scaled (`turns` false: a single point about itself),
 * those that shift.
 *
 * # Preconditions
 * As `shownHandles`.
 */
export function offeredHandles(
  project: Projection,
  frame: ManipulatorFrame,
  pixel: number,
  turns: boolean,
): readonly ShownHandle[] {
  const shown = shownHandles(project, frame, pixel);
  return turns ? centreBoxAside(shown) : shifting(shown);
}

/**
 * The handle of `shown` under the pointer at `p` (see `handleAt`); none within `radius` CSS pixels of the origin of the
 * frame, where the arrows meet and a press is on what the handles stand on.
 *
 * # Preconditions
 * `shown` are handles of `frame` under `project`.
 */
export function handleBesideCentre(
  project: Projection,
  frame: ManipulatorFrame,
  shown: readonly ShownHandle[],
  p: ScreenPoint,
  radius: number,
): Handle | null {
  const origin = project(frame.origin);
  return origin === null || Math.hypot(p.x - origin.x, p.y - origin.y) <= radius ? null : handleAt(shown, p);
}

/**
 * The distance of a point from a segment on the screen.
 *
 * # Preconditions
 * None.
 */
export function distanceToSegment(p: ScreenPoint, a: ScreenPoint, b: ScreenPoint): number {
  const [dx, dy] = [b.x - a.x, b.y - a.y];
  const squared = dx * dx + dy * dy;
  const t = squared === 0 ? 0 : Math.min(1, Math.max(0, ((p.x - a.x) * dx + (p.y - a.y) * dy) / squared));
  return Math.hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

/** Whether a point lies inside a convex polygon on the screen. */
function inside(p: ScreenPoint, polygon: readonly ScreenPoint[]): boolean {
  let sign = 0;
  for (let i = 0; i < polygon.length; i++) {
    const a = polygon[i];
    const b = polygon[(i + 1) % polygon.length];
    if (a === undefined || b === undefined) {
      continue;
    }
    const cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    if (cross !== 0) {
      const side = Math.sign(cross);
      if (sign !== 0 && side !== sign) {
        return false;
      }
      sign = side;
    }
  }
  return true;
}

/**
 * How far a point is from a handle as drawn: from the line of an arrow or the polyline of an arc, and 0 inside a square
 * or a box, which are areas. None where the handle takes the pointer nowhere near (beyond `HIT_PX`, outside an area).
 */
export function distanceTo(shown: ShownHandle, p: ScreenPoint): number | null {
  const { handle, path, at } = shown;
  switch (handle.kind) {
    case 'scaleAll':
    case 'scale': {
      if (at === null) {
        return null;
      }
      return Math.max(Math.abs(p.x - at.x), Math.abs(p.y - at.y)) <= BOX_HALF_PX + 1 ? 0 : null;
    }
    case 'plane':
      return inside(p, path) ? 0 : null;
    case 'move':
    case 'turn': {
      let nearest = Infinity;
      for (let i = 0; i + 1 < path.length; i++) {
        const a = path[i];
        const b = path[i + 1];
        if (a !== undefined && b !== undefined) {
          nearest = Math.min(nearest, distanceToSegment(p, a, b));
        }
      }
      return nearest <= HIT_PX ? nearest : null;
    }
  }
}

/**
 * Whether two handles are the same: of the same kind, on the same axis or in the plane of the same two axes. No handle
 * is the same as none, not even as no handle.
 *
 * # Preconditions
 * None.
 */
export function sameHandle(a: Handle | null, b: Handle | null): boolean {
  if (a === null || b === null) {
    return false;
  }
  switch (a.kind) {
    case 'scaleAll':
      return b.kind === 'scaleAll';
    case 'plane':
      return b.kind === 'plane' && a.axes[0] === b.axes[0] && a.axes[1] === b.axes[1];
    case 'move':
    case 'turn':
    case 'scale':
      return (b.kind === 'move' || b.kind === 'turn' || b.kind === 'scale') && b.kind === a.kind && b.axis === a.axis;
  }
}

/**
 * The handle under the pointer: the nearest of those it is on or near, the first in the order of `handles` at equal
 * distance; none if it is on none.
 */
export function handleAt(shown: readonly ShownHandle[], p: ScreenPoint): Handle | null {
  let best: { readonly handle: Handle; readonly distance: number } | null = null;
  for (const candidate of shown) {
    const distance = distanceTo(candidate, p);
    if (distance !== null && (best === null || distance < best.distance)) {
      best = { handle: candidate.handle, distance };
    }
  }
  return best?.handle ?? null;
}

/** The difference of two screen positions, `a − b`. */
function delta(a: ScreenPoint, b: ScreenPoint): ScreenPoint {
  return { x: a.x - b.x, y: a.y - b.y };
}

/**
 * The travel of a drag along an axis, in mm: the displacement of the pointer from `grab` to `at` projected onto the
 * screen vector `axis` of one millimetre of the axis.
 *
 * # Preconditions
 * `axis` is not the zero vector (an axis seen end on has no handle).
 */
export function moveAlong(axis: ScreenPoint, grab: ScreenPoint, at: ScreenPoint): number {
  const moved = delta(at, grab);
  return (moved.x * axis.x + moved.y * axis.y) / (axis.x * axis.x + axis.y * axis.y);
}

/**
 * The travel of a drag in the plane of two axes, in mm along each: the displacement of the pointer, solved for the
 * screen vectors `a` and `b` of one millimetre of each axis; none if the plane is seen edge on (the vectors are parallel).
 */
export function moveInPlane(
  a: ScreenPoint,
  b: ScreenPoint,
  grab: ScreenPoint,
  at: ScreenPoint,
): readonly [number, number] | null {
  const determinant = a.x * b.y - a.y * b.x;
  const scale = Math.hypot(a.x, a.y) * Math.hypot(b.x, b.y);
  if (scale === 0 || Math.abs(determinant) < scale * Math.sin((MIN_EDGE_ON_DEGREES * Math.PI) / 180)) {
    return null;
  }
  const moved = delta(at, grab);
  return [(moved.x * b.y - moved.y * b.x) / determinant, (a.x * moved.y - a.y * moved.x) / determinant];
}

/** The angle of a position about a centre as seen on the screen, counter-clockwise as the eye sees it, in radians. */
export function screenAngle(centre: ScreenPoint, p: ScreenPoint): number {
  return Math.atan2(centre.y - p.y, p.x - centre.x);
}

/** The turn from one screen angle to another, the shorter way round: in (−π, π]. */
export function turnBetween(from: number, to: number): number {
  const full = 2 * Math.PI;
  const turn = (to - from) % full;
  if (turn > Math.PI) {
    return turn - full;
  }
  return turn <= -Math.PI ? turn + full : turn;
}

/**
 * The angle of a turn about an axis by a step of the pointer about the projected centre, in radians, counter-clockwise
 * looking against the axis: the visual turn if the axis points toward the viewer, the opposite one if it points away.
 *
 * # Preconditions
 * `facing` is the dot product of the axis with the direction toward the viewer.
 */
export function turnAbout(centre: ScreenPoint, from: ScreenPoint, to: ScreenPoint, facing: number): number {
  const turn = turnBetween(screenAngle(centre, from), screenAngle(centre, to));
  return facing < 0 ? -turn : turn;
}

/** How much an axis points toward the viewer: the dot product of the axis with the direction toward the viewer. */
export function towardViewer(axis: Vec, viewDirection: Vec): number {
  return -(axis[0] * viewDirection[0] + axis[1] * viewDirection[1] + axis[2] * viewDirection[2]);
}

/**
 * The factor of a drag that scales along an axis: the position of the pointer along the screen axis from the centre,
 * as a ratio of where it was grabbed; none if it was grabbed at the centre (within `MIN_GRAB_PX`), at least `least`.
 *
 * # Preconditions
 * `axis` is the screen vector of the axis, not the zero vector.
 */
export function scaleAlong(
  axis: ScreenPoint,
  centre: ScreenPoint,
  grab: ScreenPoint,
  at: ScreenPoint,
  least: number = MIN_SCALE,
): number | null {
  const length = Math.hypot(axis.x, axis.y);
  const unit = { x: axis.x / length, y: axis.y / length };
  const before = (grab.x - centre.x) * unit.x + (grab.y - centre.y) * unit.y;
  const now = (at.x - centre.x) * unit.x + (at.y - centre.y) * unit.y;
  return Math.abs(before) < MIN_GRAB_PX ? null : Math.max(least, now / before);
}

/**
 * The factor of a drag that scales every axis alike: the distance of the pointer from the centre, as a ratio of where it
 * was grabbed; none if it was grabbed at the centre (within `MIN_GRAB_PX`), at least `MIN_SCALE`.
 */
export function scaleAbout(centre: ScreenPoint, grab: ScreenPoint, at: ScreenPoint): number | null {
  const before = Math.hypot(grab.x - centre.x, grab.y - centre.y);
  const now = Math.hypot(at.x - centre.x, at.y - centre.y);
  return before < MIN_GRAB_PX ? null : Math.max(MIN_SCALE, now / before);
}

/** The vector `v` rotated by the unit quaternion `q` (x, y, z, w). */
function rotated(q: readonly [number, number, number, number], v: Vec): Vec {
  const [qx, qy, qz, qw] = q;
  // t = 2 (u × v), v' = v + w t + u × t, for the vector part u of q.
  const tx = 2 * (qy * v[2] - qz * v[1]);
  const ty = 2 * (qz * v[0] - qx * v[2]);
  const tz = 2 * (qx * v[1] - qy * v[0]);
  return [
    v[0] + qw * tx + (qy * tz - qz * ty),
    v[1] + qw * ty + (qz * tx - qx * tz),
    v[2] + qw * tz + (qx * ty - qy * tx),
  ];
}

/**
 * The axes of the space View for the orientation of the camera (see `CameraState`): to the right, up, and toward the
 * viewer, in world coordinates; a right-handed frame, so that a turn about the axis toward the viewer is the turn the eye
 * sees counter-clockwise.
 *
 * # Preconditions
 * `orientation` is a unit quaternion.
 */
export function viewAxes(orientation: readonly [number, number, number, number]): readonly [Vec, Vec, Vec] {
  return [rotated(orientation, [1, 0, 0]), rotated(orientation, [0, 1, 0]), rotated(orientation, [0, 0, 1])];
}

/** The axes of the space World. */
export const WORLD_FRAME_AXES: readonly [Vec, Vec, Vec] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

/**
 * The shift a drag of an arrow or a square stands for: the travel of the pointer from `grab` to `at` in mm along each
 * axis of `frame` the handle moves along (see `moveAlong`, `moveInPlane`), carried by the directions `axes` that stand
 * for those axes (those of the frame, or others where the motion is read in another space). None for a handle that does
 * not move, where the origin or a tip of an axis lies behind the camera, and for a square whose plane is seen edge on.
 *
 * # Preconditions
 * An arrow is one `shownHandles` shows for `frame` under `project`: its axis is not seen end on.
 */
export function shiftOf(
  project: Projection,
  frame: ManipulatorFrame,
  handle: Handle,
  axes: readonly [Vec, Vec, Vec],
  grab: ScreenPoint,
  at: ScreenPoint,
): Vec | null {
  switch (handle.kind) {
    case 'move': {
      const perMillimetre = screenPerMillimetre(project, frame, handle.axis);
      if (perMillimetre === null) {
        return null;
      }
      const mm = moveAlong(perMillimetre, grab, at);
      const direction = axes[handle.axis];
      return [direction[0] * mm, direction[1] * mm, direction[2] * mm];
    }
    case 'plane': {
      const [a, b] = handle.axes;
      const [screenA, screenB] = [screenPerMillimetre(project, frame, a), screenPerMillimetre(project, frame, b)];
      const moved = screenA === null || screenB === null ? null : moveInPlane(screenA, screenB, grab, at);
      if (moved === null) {
        return null;
      }
      const [u, v] = [axes[a], axes[b]];
      return [u[0] * moved[0] + v[0] * moved[1], u[1] * moved[0] + v[1] * moved[1], u[2] * moved[0] + v[2] * moved[1]];
    }
    case 'turn':
    case 'scale':
    case 'scaleAll':
      return null;
  }
}

/** The screen vector of one millimetre along an axis of the frame at the origin, or none if it is not seen. */
export function screenPerMillimetre(project: Projection, frame: ManipulatorFrame, axis: AxisIndex): ScreenPoint | null {
  const origin = project(frame.origin);
  const tip = project(along(frame, axis, 1));
  return origin === null || tip === null ? null : delta(tip, origin);
}
