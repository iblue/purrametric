// The drag of a handle of the manipulator, one reading for all that stands on it: the selection of a cage, the picked
// control points of a net, a feature whose parameters hold a motion. From the way of the pointer on the screen it makes
// the motion the drag stands for, in the axes of the frame the handle stands in, and the one number of that motion, which
// the user can read and type in place of what the drag reached. What the motion moves, and how, is not its matter: the
// kernel applies it.
import type { ScreenPoint, Viewer } from '@purrametric/viewer/api';

import type { ExpressionUnit, ValueRange } from '../features/expression';
import type { MessageKey } from '../i18n/i18n';
import {
  type AxisIndex,
  type Handle,
  type ManipulatorFrame,
  MIN_SCALE,
  type Projection,
  scaleAbout,
  scaleAlong,
  screenPerMillimetre,
  shiftOf,
  towardViewer,
  turnAbout,
  type Vec,
  WORLD_FRAME_AXES,
} from './manipulator';

/** What a drag of a handle stands for, in the frame of the manipulator. */
export type DraggedMotion =
  /** A shift, in mm along each axis of the frame. */
  | { readonly kind: 'shift'; readonly shift: Vec }
  /** A turn about an axis of the frame through its origin, in radians, counter-clockwise looking against the axis. */
  | { readonly kind: 'turn'; readonly axis: AxisIndex; readonly angle: number }
  /** A scaling about the origin of the frame, along one of its axes or, with none, along all of them alike. */
  | { readonly kind: 'scale'; readonly axis: AxisIndex | null; readonly factor: number };

/** What the reading of a drag needs of it. */
export interface HandleDrag {
  readonly handle: Handle;
  /** The frame at the start, which the drag is read in while it lasts, also where the handles have gone on since. */
  readonly frame: ManipulatorFrame;
  /** Where the pointer grabbed the handle. */
  readonly grab: ScreenPoint;
  /** Where the pointer was at the last step, and the turn up to there, in radians. */
  readonly last: ScreenPoint;
  readonly turn: number;
}

/** What a drag needs of the 3D view: where a point is seen, and from where. */
export type HandleView = Pick<Viewer, 'project' | 'viewDirection'>;

/**
 * The drag with the pointer at `at`: what it stands for from its start, and the drag as it goes on from there (a turn
 * adds up step by step, so that it can go round more than once). No motion for a square whose plane is seen edge on,
 * where the centre lies behind the camera, and for a box grabbed at the centre.
 *
 * # Parameters
 * - `least`: the smallest factor a scaling along one axis reaches; 0 where the axis can be flattened.
 *
 * # Preconditions
 * The handle of the drag is one `shownHandles` shows for its frame under `view`.
 */
export function draggedMotion<D extends HandleDrag>(
  view: HandleView,
  drag: D,
  at: ScreenPoint,
  least: number = MIN_SCALE,
): { readonly motion: DraggedMotion | null; readonly drag: D } {
  const { handle, frame } = drag;
  const project: Projection = (point) => view.project(point);
  if (handle.kind === 'move' || handle.kind === 'plane') {
    // Carried by the unit axes, the travel along each axis of the frame is the shift in the frame's coordinates.
    const shift = shiftOf(project, frame, handle, WORLD_FRAME_AXES, drag.grab, at);
    return { motion: shift === null ? null : { kind: 'shift', shift }, drag };
  }
  const centre = project(frame.origin);
  if (centre === null) {
    return { motion: null, drag };
  }
  if (handle.kind === 'turn') {
    // The sense of the turn on the screen follows the axis as it is drawn.
    const facing = towardViewer(frame.axes[handle.axis], view.viewDirection());
    const turn = drag.turn + turnAbout(centre, drag.last, at, facing);
    return { motion: { kind: 'turn', axis: handle.axis, angle: turn }, drag: { ...drag, last: at, turn } };
  }
  const axis = handle.kind === 'scale' ? handle.axis : null;
  const along = axis === null ? null : screenPerMillimetre(project, frame, axis);
  if (axis !== null && along === null) {
    return { motion: null, drag };
  }
  const factor = along === null ? scaleAbout(centre, drag.grab, at) : scaleAlong(along, centre, drag.grab, at, least);
  return { motion: factor === null ? null : { kind: 'scale', axis, factor }, drag };
}

/** What the number of a motion is: its name at the handle, its unit, and the values that can be typed for it. */
export interface MotionNumber {
  readonly label: MessageKey;
  readonly unit: ExpressionUnit;
  readonly range: ValueRange;
}

/**
 * The numbers of the motions: `along` for a shift along an arrow, which has a sign; `within` for one in the plane of a
 * square, which goes where it was dragged and of which only the size is a number; `turn`; `scale`; and `flatten` for a
 * scaling along an axis that can be brought to nothing.
 */
export const MOTION_NUMBERS = {
  along: { label: 'handle.moved', unit: 'length', range: 'any' },
  within: { label: 'handle.moved', unit: 'length', range: 'nonNegative' },
  turn: { label: 'handle.turned', unit: 'angle', range: 'any' },
  scale: { label: 'handle.scaled', unit: 'factor', range: 'positive' },
  flatten: { label: 'handle.scaled', unit: 'factor', range: 'nonNegative' },
} as const satisfies Readonly<Record<string, MotionNumber>>;

/** The length of a vector. */
export function lengthOf(v: Vec): number {
  return Math.hypot(v[0], v[1], v[2]);
}

/**
 * The number of `motion`, which a drag of `handle` made: what it is, and its value on the wire (millimetres, radians, a
 * factor).
 *
 * # Preconditions
 * A drag of `handle` makes motions of the kind of `motion`.
 */
export function numberOfMotion(
  handle: Handle,
  motion: DraggedMotion,
  flattens: boolean,
): MotionNumber & { readonly value: number } {
  switch (motion.kind) {
    case 'shift':
      return handle.kind === 'move'
        ? { ...MOTION_NUMBERS.along, value: motion.shift[handle.axis] }
        : { ...MOTION_NUMBERS.within, value: lengthOf(motion.shift) };
    case 'turn':
      return { ...MOTION_NUMBERS.turn, value: motion.angle };
    case 'scale': {
      const number = flattens && motion.axis !== null ? MOTION_NUMBERS.flatten : MOTION_NUMBERS.scale;
      return { ...number, value: motion.factor };
    }
  }
}

/**
 * The same motion with another number: along the same direction, about the same axis. A shift in a plane that went
 * nowhere has no direction and stays.
 *
 * # Preconditions
 * As `numberOfMotion`; `value` lies in the range of the number.
 */
export function withNumber(handle: Handle, motion: DraggedMotion, value: number): DraggedMotion {
  switch (motion.kind) {
    case 'shift': {
      const size = handle.kind === 'move' ? motion.shift[handle.axis] : lengthOf(motion.shift);
      if (handle.kind === 'move') {
        const along = (axis: AxisIndex) => (axis === handle.axis ? value : 0);
        return { kind: 'shift', shift: [along(0), along(1), along(2)] };
      }
      const [x, y, z] = motion.shift;
      const share = size === 0 ? 0 : value / size;
      return { kind: 'shift', shift: [x * share, y * share, z * share] };
    }
    case 'turn':
      return { ...motion, angle: value };
    case 'scale':
      return { ...motion, factor: value };
  }
}

/**
 * Whether a motion moves nothing: a shift by nothing, a turn by nothing, a scaling by 1.
 *
 * # Preconditions
 * None.
 */
export function isStill(motion: DraggedMotion): boolean {
  switch (motion.kind) {
    case 'shift':
      return motion.shift.every((way) => way === 0);
    case 'turn':
      return motion.angle === 0;
    case 'scale':
      return motion.factor === 1;
  }
}
